#!/usr/bin/python
# -*- coding: utf-8 -*-
"""ROS1 dashboard backend with a JSON-lines protocol for local or SSH clients."""
from __future__ import division, print_function
import base64
import errno
import fcntl
import glob
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
import traceback
import zlib
import numpy as np
import yaml
from map_store import MAP_DIR, REGION_DIR, migrate_legacy_maps
try:
    import Queue as queue
except ImportError:
    import queue

import rosgraph
import rosnode
import rospy
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped, PoseStamped
from sensor_msgs.msg import CompressedImage, LaserScan
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from std_msgs.msg import Empty, String
from std_srvs.srv import Empty as EmptyService
from visualization_msgs.msg import MarkerArray
import tf

# 板端把 patrol_integration 里的模块装到 car_patrol/scripts；bridge 进程
# 需要同一份，才能用和雷达/地图完全一致的距离场做定位校验。
SCRIPTS_DIR = '/home/xtark/car_patrol/scripts'
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)
from yaw_refine_core import MapGrid
from localisation_check import (AmbiguousLocalisation, beam_endpoints, agreement,
                                find_stationary_pose, range_fit, verify,
                                acceptable, summary, START_MIN_OK)
from scan_region import (load_region, map_digest, region_for_map,
                         save_region)

PREFIX = 'CARAPP '
MAX_FORWARD = 0.10
MAX_REVERSE = 0.05
MAX_TURN = 0.50
LEASE_SECONDS = 0.30
# 只有对齐工作行且前方有充足净空时才使用较快的直线速度。
AUTO_SPEED = 0.12
AUTO_SCAN_SPEED = 0.16
AUTO_TURN = 0.45
# 判停只在车头正前方 15cm（与 dashboard_point.launch 的默认值保持一致）。
# 10 cm 实测余量不足：0.12 m/s 下从发现到停住还要前进 3~4 cm。
AUTO_STOP_GAP = 0.15
# 全图定位会抽奖：AMCL 可能给一个"自信但错误"的位姿（sigma 合格、朝向偏
# 60 度）。启动时最多重新定位 3 次，每次都要求激光与地图吻合；3 次都不行
# 就停下来拒绝起步，而不是让车带着错位姿跑。
LOCALISATION_ATTEMPTS = 3
LOCALISATION_TIMEOUT = 30.0
LOCALISATION_SIGMA_XY = 0.20
LOCALISATION_SIGMA_YAW = 0.35
LOCALISATION_SEED_MIN_OK = 0.58
LOCALISATION_SEED_MAX_BAD = 0.22
MAP_LAUNCH = '/home/xtark/tarkbot/ros_ws/src/tarkbot_slam/launch/includes/tarkbot_hector.launch'
MAP_LOG = '/home/xtark/.ros/car_dashboard/hector_mapping.log'
MAP_PID = '/home/xtark/.ros/car_dashboard/hector_mapping.pid'
POINT_LOG = '/home/xtark/.ros/car_dashboard/point_navigation.log'
POINT_PID = '/home/xtark/.ros/car_dashboard/point_navigation.pid'
POINT_LAUNCH = '/home/xtark/car_dashboard/dashboard_point.launch'
OFFLINE_OWNER_PARAM = '/car_dashboard/offline_scan_owner'
CONTROLLER_LOCK = '/home/xtark/.ros/car_dashboard/controller.lock'


def finite(value):
    return not (math.isnan(value) or math.isinf(value))


class Bridge(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.frames = queue.Queue(maxsize=32)
        self.command = (0.0, 0.0)
        self.command_at = 0.0
        self.scan_at = 0.0
        self.odom_at = 0.0
        self.odom_motion_at = 0.0
        self.camera_at = 0.0
        self.camera_busy = False
        self.camera_suspended = False
        self.scan_sent_at = 0.0
        self.camera_sent_at = 0.0
        self.map_sent_at = 0.0
        self.amcl_sent_at = 0.0
        self.amcl_last_at = 0.0
        self.nomotion_at = 0.0
        self.auto_output = [0.0, 0.0, 0.0]
        self.route_checked_at = 0.0
        self.patrol_seen_at = 0.0
        self.driver_ready = False
        self.other_publishers = []
        self.input_open = True
        self.last_input_at = time.time()
        self.mapping_process = None
        self.map_busy = False
        self.autosave_slot = 0
        # 上一轮控制台异常结束（关窗口/断网）时，dashboard_point.launch 的
        # roslaunch 会变成孤儿进程：里面是旧代码、旧 AMCL 位姿和旧任务状态。
        # 如果沿用，界面会"一进来就显示 AMCL 已校准"，而且新部署的节点根本
        # 没加载。所以新会话开始时先把残留栈停干净，再从零启动。
        self.stale_cleaned = False
        offline_owned = self.offline_scan_owned()
        if self.point_launch_pids() and not offline_owned:
            self.stale_cleaned = self.kill_point_stack(wait=6.0)
        self.auto_mode = offline_owned or self.node_exists('/dashboard_point_mission')
        # 定位校验（激光-地图一致性）用到的缓存与线程状态。
        self.map_raw = None
        self.map_grid = None
        self.map_signature = None
        self.scan_frame = None
        self.amcl_fix = None
        self.localisation_state = 'IDLE'
        self.localisation_generation = 0
        self.localisation_thread = None
        self.auto_busy = False
        self.relocalize_active = False
        self.auto_process = None
        self.pub = None if self.auto_mode else rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.heartbeat_pub = rospy.Publisher('/car_dashboard/heartbeat', Empty, queue_size=1)
        self.goal_pub = rospy.Publisher('/car_dashboard/goal', PoseStamped, queue_size=1)
        self.pause_pub = rospy.Publisher('/car_dashboard/pause', Empty, queue_size=1)
        self.resume_pub = rospy.Publisher('/car_dashboard/resume', Empty, queue_size=1)
        self.relocalize_pub = rospy.Publisher('/car_dashboard/relocalize_request',
                                              String, queue_size=1)
        self.initial_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped,
                                                queue_size=1)
        self.coverage_cmd_pub = rospy.Publisher('/car_dashboard/coverage_cmd',
                                                String, queue_size=1)
        self.coverage_home_pub = rospy.Publisher('/car_dashboard/coverage_home',
                                                 PoseStamped, queue_size=1, latch=True)
        self.yaw_request_pub = rospy.Publisher('/car_dashboard/yaw_calibrate_request',
                                               String, queue_size=1)
        self.tf_listener = tf.TransformListener()
        rospy.Subscriber('/scan', LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber('/odom', Odometry, self.on_odom, queue_size=1)
        rospy.Subscriber('/map', OccupancyGrid, self.on_map, queue_size=1, buff_size=2**24)
        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self.on_amcl, queue_size=1)
        rospy.Subscriber('/car_patrol/route', Path, self.on_route, queue_size=1)
        rospy.Subscriber('/car_patrol/target', PoseStamped, self.on_target, queue_size=1)
        rospy.Subscriber('/car_patrol/lanes', MarkerArray, self.on_lanes, queue_size=1)
        rospy.Subscriber('/car_patrol/status', String, self.on_patrol_status, queue_size=1)
        rospy.Subscriber('/car_dashboard/mission_status', String,
                         self.on_mission_status, queue_size=1)
        rospy.Subscriber('/car_dashboard/point_nav_status', String,
                         self.on_point_nav_status, queue_size=1)
        rospy.Subscriber('/car_dashboard/route_obstacles', String,
                         self.on_route_obstacles, queue_size=1)
        rospy.Subscriber('/car_patrol/depth_state', String,
                         self.on_depth_state, queue_size=1)
        rospy.Subscriber('/car_dashboard/relocalize_status', String,
                         self.on_relocalize_status, queue_size=1)
        rospy.Subscriber('/car_dashboard/coverage_status', String,
                         self.on_coverage_status, queue_size=1)
        rospy.Subscriber('/car_dashboard/yaw_calibrate_status', String,
                         self.on_yaw_status, queue_size=1)
        rospy.Subscriber('/car_patrol/gate', String, self.on_gate_status, queue_size=1)
        rospy.Subscriber('/car_patrol/actuator_state', String,
                         self.on_actuator_status, queue_size=1)
        rospy.Subscriber('/camera/rgb/image_raw/compressed', CompressedImage,
                         self.on_camera, queue_size=1, buff_size=2**22)
        rospy.on_shutdown(self.stop)
        writer = threading.Thread(target=self.write_loop)
        writer.daemon = True
        writer.start()
        reader = threading.Thread(target=self.read_loop)
        reader.daemon = True
        reader.start()
        wifi = threading.Thread(target=self.wifi_loop)
        wifi.daemon = True
        wifi.start()
        localization = threading.Thread(target=self.localization_loop)
        localization.daemon = True
        localization.start()
        self.emit({'type': 'hello', 'message': 'ROS bridge ready',
                   'auto_mode': self.auto_mode, 'offline_owned': offline_owned,
                   'stale_cleaned': self.stale_cleaned})
        if self.mapping_running():
            self.emit({'type': 'map_status', 'running': True,
                       'message': '已恢复上次建图会话；可以继续扫描或保存地图'})
        autosave = threading.Thread(target=self.mapping_autosave_loop)
        autosave.daemon = True
        autosave.start()

    def mapping_launch_pid(self):
        try:
            with open(MAP_PID) as source:
                pid = int(source.read().strip())
            with open('/proc/%d/cmdline' % pid, 'rb') as source:
                command = source.read().replace(b'\x00', b' ').decode('utf-8', 'replace')
            if 'roslaunch' in command and MAP_LAUNCH in command:
                return pid
        except (OSError, ValueError):
            pass
        return None

    def mapping_running(self):
        return ((self.mapping_process is not None and
                 self.mapping_process.poll() is None) or
                self.node_exists('/hector_mapping'))

    def mapping_autosave_loop(self):
        # 两个轮换槽；即使一次写入中断，另一份仍可打开。
        while not rospy.is_shutdown():
            time.sleep(30)
            if rospy.is_shutdown() or not self.mapping_running():
                continue
            with self.lock:
                if self.map_busy:
                    continue
                self.map_busy = True
            try:
                slot = self.autosave_slot
                stem = os.path.join(MAP_DIR, 'room_autosave_%s' % ('A' if slot == 0 else 'B'))
                with open(os.devnull, 'wb') as quiet:
                    result = subprocess.call(
                        ['/usr/bin/timeout', '20',
                         '/opt/ros/melodic/lib/map_server/map_saver', '-f', stem],
                        cwd=MAP_DIR, stdout=quiet, stderr=subprocess.STDOUT)
                if result == 0 and os.path.isfile(stem + '.yaml'):
                    self.autosave_slot = 1 - slot
            except Exception as exc:
                self.emit({'type': 'warning', 'message': '建图自动备份失败：' + str(exc)[:100]})
            finally:
                with self.lock:
                    self.map_busy = False

    def node_exists(self, name):
        try:
            state = rosgraph.Master(rospy.get_name()).getSystemState()
            registered = any(name in names for group in state for _, names in group)
            # ROS Master 会保留异常退出节点的注册记录。只检查名字会把
            # 幽灵 AMCL/任务节点当成活节点，跳过启动或提前宣告成功。
            return registered and rosnode.rosnode_ping(name, max_count=1,
                                                        verbose=False)
        except Exception:
            return False

    def offline_scan_owned(self):
        try:
            pid = int(rospy.get_param(OFFLINE_OWNER_PARAM, 0))
            if pid <= 0:
                return False
            with open('/proc/%d/cmdline' % pid, 'rb') as source:
                return b'/home/xtark/car_patrol/scripts/dashboard_coverage_mission.py' in \
                    source.read().split(b'\0')
        except Exception:
            return False

    def point_launch_pids(self):
        """列出所有还活着的 dashboard_point.launch roslaunch 进程。"""
        pids = []
        try:
            entries = os.listdir('/proc')
        except OSError:
            return pids
        for entry in entries:
            if not entry.isdigit():
                continue
            try:
                with open('/proc/%s/cmdline' % entry, 'rb') as source:
                    command = source.read()
            except (IOError, OSError):
                continue
            if b'dashboard_point.launch' in command and b'roslaunch' in command:
                pids.append(int(entry))
        return pids

    def kill_point_stack(self, wait=6.0):
        """停掉残留的扫描栈，等节点真正消失。返回是否已清干净。"""
        pids = self.point_launch_pids()
        if not pids:
            return True
        for pid in pids:
            try:
                if os.getpgid(pid) == pid:
                    os.killpg(pid, signal.SIGINT)
                else:
                    os.kill(pid, signal.SIGINT)
            except OSError:
                pass
        deadline = time.time() + max(0.0, wait)
        while time.time() < deadline:
            if not self.point_launch_pids():
                break
            time.sleep(.2)
        alive = self.point_launch_pids()
        if not alive:
            # 进程真没了才删 PID 文件；否则留给 stop_auto 再试一次。
            try:
                os.remove(POINT_PID)
            except OSError:
                pass
        return not alive

    def localization_loop(self):
        while not rospy.is_shutdown():
            now = time.time()
            if self.auto_mode and now-self.scan_at <= 1.0 and \
                    not any(abs(value) > .001 for value in self.auto_output) and \
                    now-self.amcl_last_at > 0.8 and now-self.nomotion_at > 0.8:
                self.nomotion_at = now
                try:
                    rospy.ServiceProxy('/request_nomotion_update',
                                       EmptyService)()
                except Exception:
                    pass
            time.sleep(.25)

# ---- 定位校验：激光-地图一致性 -------------------------------------------------
# 为什么不能只看 sigma：全图定位会在空旷房间里收敛到"自信但错误"的位姿。
# 2026-11-25 实测：新图上锁定的起点朝向偏 60 度，sigma_xy/sigma_yaw 却都合格，
# 结果是路线整条偏掉、车乱走。这里加一条与 sigma 无关的硬判据。
    def map_matcher(self):
        raw = self.map_raw
        if raw is None:
            return None
        values, resolution, ox, oy, yaw = raw
        signature = (values.shape, round(resolution, 6), round(ox, 6), round(oy, 6),
                     yaw, int((values >= 21).sum()))
        try:
            if self.map_signature != signature or self.map_grid is None:
                self.map_grid = MapGrid(values, resolution, (ox, oy, yaw))
                self.map_signature = signature
        except (ValueError, TypeError):
            self.map_grid = None
            self.map_signature = None
        return self.map_grid

    def localisation_fit(self):
        """当前 AMCL 位姿与当前一帧雷达/地图的吻合度；数据不新鲜就返回 None。"""
        raw, fix, frame = self.map_raw, self.amcl_fix, self.scan_frame
        if raw is None or fix is None or frame is None:
            return None
        ranges, angle_min, angle_increment, range_min, range_max, scan_at, _ = frame
        if time.time() - scan_at > 1.0 or time.time() - fix[5] > 1.5:
            return None
        grid = self.map_matcher()
        if grid is None:
            return None
        fit = range_fit(grid, ranges, angle_min, angle_increment, fix[:3])
        if fit is None:
            return None
        try:
            points = beam_endpoints(ranges, angle_min, angle_increment,
                                    range_min, range_max, stride=2)
            weak = agreement(grid, points, (fix[0], fix[1], fix[2]))
            if weak:
                fit['hit'] = weak['hit']
                fit['miss'] = weak['miss']
        except Exception:
            pass
        fit['sigma_xy'] = fix[3]
        fit['sigma_yaw'] = fix[4]
        fit['pose'] = (fix[0], fix[1], fix[2])
        fit['sample_at'] = (fix[5], scan_at)
        return fit

    def await_localisation_fit(self, timeout, generation, seed):
        """等 AMCL 收敛（sigma 达标）后连取 3 次稳定样本，返回吻合度。"""
        deadline = time.time() + timeout
        stable = 0
        last = None
        while time.time() < deadline:
            if generation != self.localisation_generation or \
                    rospy.is_shutdown() or not self.auto_mode:
                return None
            try:
                fit = self.localisation_fit()
            except Exception as exc:
                self.emit({'type': 'warning',
                           'message': '定位校验取样失败：' + str(exc)[:100]})
                fit = None
            if fit is not None and fit['sigma_xy'] <= LOCALISATION_SIGMA_XY and \
                    fit['sigma_yaw'] <= LOCALISATION_SIGMA_YAW:
                x, y, yaw = fit['pose']
                dx = math.hypot(x-seed[0], y-seed[1])
                dyaw = abs((yaw-seed[2]+math.pi)%(2.*math.pi)-math.pi)
                if (dx > .18 or dyaw > .22 or
                        not acceptable(fit, LOCALISATION_SEED_MIN_OK, LOCALISATION_SEED_MAX_BAD)):
                    stable = 0
                    time.sleep(.25)
                    continue
                if last is not None and (fit['sample_at'][0] <= last['sample_at'][0] or
                                         fit['sample_at'][1] <= last['sample_at'][1]):
                    time.sleep(.25)
                    continue
                fit['drift_xy'], fit['drift_yaw'] = dx, dyaw
                stable += 1
                last = fit
                if stable >= 3:
                    return last
            else:
                stable = 0
            time.sleep(.25)
        return None

    def cancel_localisation(self):
        self.localisation_generation += 1
        self.localisation_state = 'IDLE'

    def start_localisation_check(self, map_name, hint):
        self.cancel_localisation()
        generation = self.localisation_generation
        worker = threading.Thread(target=self.localisation_loop,
                                  args=(generation, map_name, hint))
        worker.daemon = True
        self.localisation_thread = worker
        worker.start()

    def try_localisation_seed(self, map_name, generation, hint):
        """Obtain a stationary pose candidate, then check it against fresh scans."""
        deadline = time.time() + 4.
        while time.time() < deadline and generation == self.localisation_generation:
            frame, grid = self.scan_frame, self.map_matcher()
            if frame is not None and grid is not None and time.time()-frame[5] <= 1.:
                break
            time.sleep(.15)
        else:
            return False
        if hint is None:
            self.emit({'type': 'auto_status', 'message': '正在用多帧雷达对照地图，自动确定位置和朝向…'})
            frames = []
            previous_stamp = None
            started = time.time()
            next_sample = started
            deadline = started + 5.
            while time.time() < deadline and generation == self.localisation_generation:
                now = time.time()
                frame = self.scan_frame
                if self.odom_motion_at > started or not 0 <= now-self.odom_at <= .8:
                    frames = []
                    started = now
                elif now >= next_sample and frame is not None and now-frame[5] <= .8:
                    if frame[6] != previous_stamp:
                        if frames and (len(frame[0]), frame[1:5]) != (
                                len(frames[0][0]), frames[0][1:5]):
                            frames = []
                        frames.append(frame)
                        previous_stamp = frame[6]
                        next_sample = now + .20
                        if len(frames) == 6:
                            break
                time.sleep(.08)
            if len(frames) < 6 or generation != self.localisation_generation:
                return None
            fit = find_stationary_pose(grid, frame[0], frame[1], frame[2],
                                       frame[3], frame[4], frames=[f[0] for f in frames])
            if self.odom_motion_at > started:
                return None
            if fit:
                x, y, yaw = fit['pose']
                rospy.loginfo('Automatic pose on %s: (%.3f, %.3f, %.1f deg), sector error %.1f cm',
                              map_name, x, y, math.degrees(yaw), 100.*fit['sector_error'])
        else:
            fit = verify(grid, frame[0], frame[1], frame[2], hint,
                         xy_window=.30, yaw_window=math.radians(26.))
            if not acceptable(fit, LOCALISATION_SEED_MIN_OK, LOCALISATION_SEED_MAX_BAD):
                raise AmbiguousLocalisation('The selected pose does not match the lidar')
        if fit is None:
            return False
        pose = fit['pose']
        seed = dict(zip(('x', 'y', 'yaw'), pose))
        deadline = time.time() + 4.
        previous_scan = None
        matched = 0
        while time.time() < deadline and generation == self.localisation_generation \
                and self.auto_mode and not rospy.is_shutdown():
            frame = self.scan_frame
            grid = self.map_matcher()
            if frame is not None and frame is not previous_scan and grid is not None \
                    and time.time() - frame[5] <= 1.:
                previous_scan = frame
                fit = range_fit(grid, frame[0], frame[1], frame[2], pose)
                if not acceptable(fit, LOCALISATION_SEED_MIN_OK, LOCALISATION_SEED_MAX_BAD):
                    return False
                matched += 1
                if matched == 3:
                    rospy.loginfo('Localisation seed %s: %.1f%% matched, %.1f%% contradicted',
                                  map_name, 100. * fit['ok'], 100. * fit['bad'])
                    self.amcl_fix = None
                    self.publish_initial_pose(seed)
                    return pose
            time.sleep(.15)
        return False

    def localisation_loop(self, generation, map_name, hint):
        try:
            for attempt in range(1, LOCALISATION_ATTEMPTS + 1):
                if generation != self.localisation_generation:
                    return
                self.localisation_state = 'CHECKING'
                self.emit({'type': 'localisation', 'state': 'CHECKING',
                           'attempt': attempt, 'attempts': LOCALISATION_ATTEMPTS,
                           'min_ok': START_MIN_OK})
                seeded = self.try_localisation_seed(map_name, generation, hint)
                if generation != self.localisation_generation:
                    return
                if not seeded:
                    raise AmbiguousLocalisation('Stationary scans could not confirm a pose')
                self.emit({'type': 'auto_status', 'message':
                           '多帧雷达已确定候选车位，正在等待 AMCL 复核…'})
                # A seeded attempt must also be verified at AMCL's own pose,
                # so a nearby high score cannot accept a jump away from the seed.
                fit = self.await_localisation_fit(LOCALISATION_TIMEOUT, generation, seeded)
                if generation != self.localisation_generation:
                    return
                if fit is None:
                    self.emit({'type': 'auto_status', 'message':
                               '定位校验 %d/%d：等待 AMCL 收敛超时（样本不足或 sigma 未达标），重试…'
                               % (attempt, LOCALISATION_ATTEMPTS)})
                    continue
                ok = acceptable(fit)
                self.emit({'type': 'localisation',
                           'state': 'VERIFIED' if ok else 'REJECTED',
                           'attempt': attempt, 'attempts': LOCALISATION_ATTEMPTS,
                           'ok': round(fit['ok'], 3), 'bad': round(fit['bad'], 3),
                           'hit': round(fit.get('hit', 0.), 3),
                           'miss': round(fit.get('miss', 1.), 3),
                           'median': round(fit['median'], 3), 'beams': fit['beams'],
                           'drift_xy': round(fit.get('drift_xy', 0.), 3),
                           'drift_yaw': round(fit.get('drift_yaw', 0.), 3),
                           'sigma_xy': round(fit['sigma_xy'], 3),
                           'sigma_yaw': round(fit['sigma_yaw'], 3),
                           'pose': [round(v, 3) for v in fit['pose']]})
                if ok:
                    self.localisation_state = 'VERIFIED'
                    self.emit({'type': 'auto_status', 'message':
                               '定位校验通过：' + summary(fit) +
                               '；AMCL 位姿与最优吻合解差 %.2f m / %.0f°，'
                               '可以点「全屋扫描开始」' % (
                                   fit.get('drift_xy', 0.),
                                   math.degrees(fit.get('drift_yaw', 0.)))})
                    return
                self.emit({'type': 'auto_status', 'message':
                           '定位校验未通过（' + summary(fit) +
                           '），重新全图定位…'})
            self.localisation_state = 'FAILED'
            self.emit({'type': 'localisation', 'state': 'FAILED',
                       'attempt': LOCALISATION_ATTEMPTS,
                       'attempts': LOCALISATION_ATTEMPTS})
            self.emit({'type': 'warning', 'message':
                       '定位连续 %d 次与地图不符，已拒绝起步：请确认地图与房间一致，'
                       '或把车挪到特征更明显的位置后重新点「全屋扫描预览」。'
                       % LOCALISATION_ATTEMPTS})
            # 等 auto_busy 放开再收栈，否则 stop_auto 会提前返回、把错误位姿留着。
            for _ in range(40):
                if not self.auto_busy:
                    break
                time.sleep(.1)
            self.cancel_localisation()
            if self.auto_mode:
                self.stop_auto()
            self.emit({'type': 'auto_status', 'auto_mode': False, 'message':
                       '定位校验失败（%d 次都不合格），已退出自动模式并保持停车'
                       % LOCALISATION_ATTEMPTS})
        except AmbiguousLocalisation as exc:
            if generation != self.localisation_generation:
                return
            rospy.logwarn('Localisation needs a confirmed pose on %s: %s', map_name, exc)
            self.localisation_state = 'FAILED'
            self.emit({'type': 'localisation', 'state': 'FAILED'})
            message = ('多帧雷达暂时无法确认唯一车位，已保持停车'
                       if hint is None else
                       '校准点或车头方向与实时雷达不符，请核对实际车位和朝向后重试')
            for _ in range(40):
                if not self.auto_busy:
                    break
                time.sleep(.1)
            self.stop_auto()
            self.emit({'type': 'auto_status', 'auto_mode': False, 'message': message})
        except Exception as exc:
            self.localisation_state = 'FAILED'
            traceback.print_exc(file=sys.stderr)
            self.emit({'type': 'warning',
                       'message': '定位校验异常：' + str(exc)[:120]})
        finally:
            self.localisation_thread = None

    def wifi_loop(self):
        while not rospy.is_shutdown():
            try:
                output = None
                for executable in ('/sbin/iwconfig', '/usr/sbin/iwconfig', '/usr/bin/iwconfig'):
                    if os.path.isfile(executable):
                        output = subprocess.check_output([executable, 'wlan0'])
                        break
                if output is None:
                    raise RuntimeError('iwconfig unavailable')
                if not isinstance(output, str):
                    output = output.decode('utf-8', 'replace')
                ssid = re.search(r'ESSID:"([^"]+)"', output)
                signal = re.search(r'Signal level=(-?\d+)\s*dBm', output)
                access_point = re.search(r'Access Point:\s*([0-9A-Fa-f:]{17})', output)
                name = ssid.group(1).strip() if ssid else ''
                if not name:
                    profile = subprocess.check_output(
                        ['/usr/bin/nmcli', '-t', '-f', 'ACTIVE,SSID', 'device', 'wifi'])
                    if not isinstance(profile, str):
                        profile = profile.decode('utf-8', 'replace')
                    for row in profile.splitlines():
                        if row.startswith('yes:'):
                            name = row[4:].replace('\\:', ':').strip()
                            break
                self.emit({'type': 'wifi', 'ssid': name,
                           'dbm': int(signal.group(1)) if signal else None,
                           'link_confirmed': bool(ssid and access_point)})
            except Exception:
                self.emit({'type': 'wifi', 'ssid': '', 'dbm': None,
                           'link_confirmed': False})
            time.sleep(8)

    def emit(self, payload):
        line = PREFIX + json.dumps(payload, separators=(',', ':'))
        if payload.get('type') in ('map_image', 'map_list', 'map_status',
                                   'scan_checkpoint', 'coverage_status'):
            # 地图保存结果不能被高频雷达/建图帧挤掉。
            try:
                self.frames.put(line, timeout=5)
            except queue.Full:
                pass
            return
        try:
            self.frames.put_nowait(line)
        except queue.Full:
            try:
                self.frames.get_nowait()
            except queue.Empty:
                pass
            try:
                self.frames.put_nowait(line)
            except queue.Full:
                pass

    def write_loop(self):
        while not rospy.is_shutdown():
            try:
                line = self.frames.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                sys.stdout.write(line + '\n')
                sys.stdout.flush()
            except (IOError, OSError):
                rospy.signal_shutdown('SSH output closed')
                return

    def read_loop(self):
        while not rospy.is_shutdown():
            line = sys.stdin.readline()
            if not line:
                with self.lock:
                    self.input_open = False
                    self.command = (0.0, 0.0)
                rospy.signal_shutdown('SSH input closed')
                return
            with self.lock:
                self.last_input_at = time.time()
            try:
                data = json.loads(line)
                kind = data.get('type')
                if kind == 'heartbeat':
                    if self.auto_mode:
                        self.heartbeat_pub.publish(Empty())
                    continue
                if kind == 'auto_start':
                    worker = threading.Thread(target=self.start_auto,
                                               args=(data.get('name'), data.get('pose_hint'),
                                                     data.get('region')))
                    worker.daemon = True
                    worker.start()
                    continue
                if kind == 'auto_stop':
                    worker = threading.Thread(target=self.stop_auto)
                    worker.daemon = True
                    worker.start()
                    continue
                if kind == 'initial_pose':
                    self.publish_initial_pose(data)
                    continue
                if kind == 'point_goal':
                    self.publish_point_goal(data)
                    continue
                if kind == 'point_pause':
                    if self.auto_mode:
                        self.pause_pub.publish(Empty())
                    continue
                if kind == 'point_resume':
                    if self.auto_mode and not self.relocalize_active:
                        self.resume_pub.publish(Empty())
                    continue
                if kind == 'relocalize_start':
                    if self.auto_mode:
                        request = {'floor_clear': data.get('floor_clear') is True}
                        self.relocalize_pub.publish(String(json.dumps(request)))
                    continue
                if kind == 'coverage_cmd':
                    if self.auto_mode:
                        cmd = data.get('cmd')
                        # 开始/继续扫描必须同时解除任务层暂停。只发 coverage
                        # 的话目标会被压在任务层，界面就会一直停在 1/27。
                        if cmd in ('start', 'resume'):
                            self.resume_pub.publish(Empty())
                        self.coverage_cmd_pub.publish(String(json.dumps(
                            {'cmd': cmd, 'id': data.get('id'), 'name': data.get('name')})))
                    continue
                if kind == 'coverage_home':
                    if self.auto_mode:
                        self.send_coverage_home(data)
                    continue
                if kind == 'yaw_calibrate':
                    if self.auto_mode:
                        rough = data.get('rough_pose')
                        if rough and len(rough) >= 3:
                            self.yaw_request_pub.publish(String(json.dumps(
                                {'rough_pose': [float(v) for v in rough[:3]]})))
                    continue
                if kind in ('camera_start', 'camera_stop'):
                    self.request_camera(kind == 'camera_stop')
                    continue
                if data.get('type') == 'map_list':
                    self.emit({'type': 'map_list', 'names': self.available_maps()})
                    self.report_scan_checkpoint()
                    continue
                if data.get('type') == 'plan_preview':
                    worker = threading.Thread(target=self.plan_preview_action,
                        args=(data.get('name'), data.get('start'), data.get('goal'),
                              data.get('request_id')))
                    worker.daemon = True
                    worker.start()
                    continue
                if data.get('type') in ('map_start', 'map_stop', 'map_save', 'map_view'):
                    action = data['type']
                    worker = threading.Thread(target=self.map_action,
                        args=(action, data.get('name')))
                    worker.daemon = True
                    worker.start()
                    continue
                if data.get('type') == 'patrol_check':
                    worker = threading.Thread(target=self.patrol_check)
                    worker.daemon = True
                    worker.start()
                    continue
                if data.get('type') != 'cmd' or self.auto_mode:
                    continue
                linear = float(data.get('linear', 0.0))
                angular = float(data.get('angular', 0.0))
                if not finite(linear) or not finite(angular):
                    continue
                linear = max(-MAX_REVERSE, min(MAX_FORWARD, linear))
                angular = max(-MAX_TURN, min(MAX_TURN, angular))
                with self.lock:
                    self.command = (linear, angular)
                    self.command_at = time.time()
            except (TypeError, ValueError, KeyError):
                continue

    def publish_initial_pose(self, data):
        if not self.auto_mode:
            self.emit({'type': 'auto_status', 'message': '请先启动自动模式'})
            return
        try:
            x, y, yaw = (float(data[key]) for key in ('x', 'y', 'yaw'))
            if not all(finite(v) for v in (x, y, yaw)):
                raise ValueError('坐标无效')
            message = PoseWithCovarianceStamped()
            message.header.frame_id = 'map'
            message.header.stamp = rospy.Time.now()
            message.pose.pose.position.x = x
            message.pose.pose.position.y = y
            message.pose.pose.orientation.z = math.sin(yaw/2)
            message.pose.pose.orientation.w = math.cos(yaw/2)
            message.pose.covariance[0] = .0025
            message.pose.covariance[7] = .0025
            message.pose.covariance[35] = .04
            self.initial_pose_pub.publish(message)
            self.emit({'type': 'auto_status', 'message': '已发送初始位置；请核对 AMCL 定位'})
        except (TypeError, ValueError, KeyError) as exc:
            self.emit({'type': 'auto_status', 'message': '初始位置无效：' + str(exc)})

    def publish_point_goal(self, data):
        if not self.auto_mode or self.relocalize_active:
            self.emit({'type': 'auto_status', 'message': '请先启动自动模式'})
            return
        try:
            x, y = float(data['x']), float(data['y'])
            if not finite(x) or not finite(y):
                raise ValueError('目标坐标无效')
            message = PoseStamped()
            message.header.frame_id = 'map'
            message.header.stamp = rospy.Time.now()
            message.pose.position.x, message.pose.position.y = x, y
            message.pose.orientation.w = 1.0
            self.goal_pub.publish(message)
            self.emit({'type': 'auto_status', 'message': '目标已提交；等待定位、雷达和安全检查'})
        except (TypeError, ValueError, KeyError) as exc:
            self.emit({'type': 'auto_status', 'message': '目标无效：' + str(exc)})

    def request_camera(self, stop):
        with self.lock:
            if self.camera_busy or self.auto_busy or (stop and self.auto_mode):
                self.emit({'type': 'camera_status', 'state': 'error',
                           'message': '相机正在使用或操作中，请稍候或先退出自动模式'})
                return
            self.camera_busy = True
            if not stop:
                self.camera_suspended = False
        worker = threading.Thread(target=self.camera_action, args=(stop,))
        worker.daemon = True
        worker.start()

    def camera_action(self, stop):
        try:
            process = subprocess.Popen(
                ['/bin/bash', '/home/xtark/car_dashboard/start_camera.sh',
                 'stop' if stop else 'start'], stdin=subprocess.PIPE,
                stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            _, error = process.communicate()
            if process.returncode:
                raise RuntimeError(error.strip() or '请查看小车相机日志')
            with self.lock:
                if stop:
                    self.camera_suspended = True
                    self.camera_at = 0.0
                self.emit({'type': 'camera_status', 'state': 'off' if stop else 'ready'})
        except Exception as exc:
            self.emit({'type': 'camera_status', 'state': 'error', 'message':
                       ('关闭相机失败：' if stop else '启用相机失败：') + str(exc)})
        finally:
            with self.lock:
                self.camera_busy = False

    def start_auto(self, name, pose_hint=None, polygon=None):
        with self.lock:
            if self.auto_busy:
                return
            if self.camera_busy:
                self.emit({'type': 'auto_status', 'auto_mode': self.auto_mode,
                           'message': '相机操作进行中，请稍候再启动自动模式'})
                return
            self.auto_busy = True
            self.camera_suspended = False
        process = None
        old_pub = None
        try:
            if pose_hint is not None:
                if not isinstance(pose_hint, (list, tuple)) or len(pose_hint) != 3:
                    raise ValueError('invalid initial AMCL pose')
                pose_hint = tuple(float(value) for value in pose_hint)
                if not all(finite(value) for value in pose_hint):
                    raise ValueError('invalid initial AMCL pose')
            if self.auto_mode and self.node_exists('/dashboard_point_mission'):
                self.emit({'type': 'auto_status', 'auto_mode': True,
                           'message': '自动模式已启动，等待起点和终点'})
                return
            if self.mapping_process is not None and self.mapping_process.poll() is None:
                raise RuntimeError('请先停止建图')
            if self.node_exists('/hector_mapping') or self.node_exists('/map_server'):
                raise RuntimeError('已有地图节点正在运行，请先停止其他导航程序')
            for _ in range(30):
                if self.driver_ready and time.time()-self.scan_at <= 1.0:
                    break
                self.audit_route(time.time())
                time.sleep(.2)
            if not self.driver_ready or time.time()-self.scan_at > 1.0:
                raise RuntimeError('底盘或雷达未就绪')
            if self.other_publishers:
                raise RuntimeError('其他程序正在控制底盘：' + ','.join(self.other_publishers))
            camera = subprocess.Popen(
                ['/bin/bash', '/home/xtark/car_dashboard/start_camera.sh'],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.PIPE)
            for _ in range(100):
                if camera.poll() is not None:
                    break
                time.sleep(.2)
            if camera.poll() is None:
                camera.terminate()
                raise RuntimeError('相机启动超时：视觉小鸡判停需要摄像头画面')
            if camera.returncode != 0:
                raise RuntimeError('相机启动失败：视觉小鸡判停需要摄像头画面，'
                                   '查看 /home/xtark/.ros/car_dashboard/camera.log')
            source = self.resolve_map(name)
            scripts = '/home/xtark/car_patrol/scripts'
            if scripts not in sys.path:
                sys.path.insert(0, scripts)
            from map_tools import cropped_map
            cropped, _, _ = cropped_map(source,
                os.path.expanduser('~/.ros/car_dashboard/maps'))
            if polygon is not None:
                # Windows 控制台里还未保存的红色画笔范围随启动一起下发，
                # 避免路线按整张地图规划、跑到用户画的边界外面。
                try:
                    save_region(
                        os.path.join(REGION_DIR, name + '_scan_region.json'),
                        name, polygon,
                        map_digest(name, MAP_DIR)
                        if name.startswith('room_autosave_') else None)
                except (IOError, OSError, ValueError, TypeError) as exc:
                    raise RuntimeError('保存扫描范围失败：' + str(exc)[:80])
            region = region_for_map(name, MAP_DIR, REGION_DIR)
            if name == 'room_20261121_090833' and not os.path.isfile(region):
                raise RuntimeError('本地图的玻璃门扫描边界配置丢失，已拒绝启动')
            if not os.path.isfile(region):
                region = ''
            for _ in range(8):
                if self.pub is not None:
                    self.pub.publish(Twist())
                time.sleep(.05)
            with self.lock:
                self.command = (0.0, 0.0)
                self.map_raw = None
                self.map_grid = None
                self.map_signature = None
                self.amcl_fix = None
                self.auto_mode = True
                old_pub, self.pub = self.pub, None
            if old_pub is not None:
                old_pub.unregister()
            with open(POINT_LOG, 'ab') as log, open('/dev/null', 'r') as source_input:
                process = subprocess.Popen(
                    ['/bin/bash', '/home/xtark/car_patrol/ros1.sh', 'roslaunch',
                     POINT_LAUNCH, 'map_path:='+cropped,
                     'region_path:='+region, 'scan_map_name:='+name,
                     'speed:=%.2f' % AUTO_SPEED,
                     'scan_speed:=%.2f' % AUTO_SCAN_SPEED,
                     'turn_speed:=%.2f' % AUTO_TURN,
                     'stop_gap:=%.2f' % AUTO_STOP_GAP, 'clear_seconds:=1.5',
                     'min_height:=0.06', 'min_ahead:=0.12'],
                    stdin=source_input, stdout=log, stderr=subprocess.STDOUT,
                    preexec_fn=os.setsid, close_fds=True)
            self.auto_process = process
            with open(POINT_PID, 'w') as target:
                target.write(str(process.pid))
            required = ('/dashboard_point_mission', '/dashboard_watchdog',
                        '/dashboard_chicken_vision',
                        '/dashboard_point_navigator', '/patrol_velocity_gate',
                        '/dashboard_coverage_mission', '/dashboard_yaw_calibrator',
                        '/map_server', '/amcl')
            for _ in range(120):
                if process.poll() is not None:
                    raise RuntimeError('巡航节点启动失败，请查看 ' + POINT_LOG)
                if all(self.node_exists(node) for node in required):
                    # 不再无条件相信全图定位：先做激光-地图校验，不合格就重试。
                    self.emit({'type': 'auto_status', 'auto_mode': True,
                               'message': '自动模式已启动且停车；正在校验 AMCL 定位与地图是否吻合'})
                    self.start_localisation_check(name, pose_hint)
                    return
                time.sleep(.25)
            raise RuntimeError('巡航节点启动超时，请查看 ' + POINT_LOG)
        except Exception as exc:
            if process is not None and process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGINT)
                except OSError:
                    pass
            with self.lock:
                self.auto_mode = False
                if self.pub is None:
                    self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
            self.emit({'type': 'auto_status', 'auto_mode': False,
                       'message': '自动模式启动失败：' + str(exc)[:150]})
        finally:
            with self.lock:
                self.auto_busy = False

    def stop_auto(self):
        # 先把还在等待收敛的校验线程作废，避免它稍后又拉起一次全图定位。
        self.cancel_localisation()
        with self.lock:
            if self.auto_busy:
                return
            self.auto_busy = True
        try:
            if not self.auto_mode:
                # 板端已经在手动模式：也要回传确认，否则 Windows 端
                # 点「退出」后 auto_busy 永远等不到 auto_status 而卡死。
                self.emit({'type': 'auto_status', 'auto_mode': False,
                           'message': '当前已是手动模式，无需退出'})
                return
            self.pause_pub.publish(Empty())
            self.coverage_cmd_pub.publish(String(json.dumps({'cmd': 'pause'})))
            time.sleep(.4)
            # 优先按 PID 文件停；文件丢了就按进程名找，避免永远退不出自动模式。
            self.kill_point_stack(wait=4.0)
            for _ in range(10):
                if not self.node_exists('/dashboard_watchdog'):
                    break
                time.sleep(.1)
            if self.node_exists('/dashboard_watchdog'):
                raise RuntimeError('自动速度节点尚未退出，保持手动控制锁定')
            with self.lock:
                self.auto_mode = False
                self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
                self.command = (0.0, 0.0)
            self.emit({'type': 'auto_status', 'auto_mode': False,
                       'message': '已退出自动模式并保持停车'})
        except Exception as exc:
            self.emit({'type': 'auto_status', 'auto_mode': True,
                       'message': '退出自动模式失败：' + str(exc)[:150]})
        finally:
            with self.lock:
                self.auto_busy = False

    def map_action(self, action, name=None):
        with self.lock:
            if self.map_busy:
                self.emit({'type': 'map_status', 'message': '地图操作正在进行，请稍候'})
                return
            self.map_busy = True
        try:
            if action == 'map_start':
                self.start_mapping()
            elif action == 'map_stop':
                self.stop_mapping()
            elif action == 'map_save':
                self.save_mapping()
            elif action == 'map_view':
                self.view_mapping(name)
        except Exception as exc:
            self.emit({'type': 'map_status', 'message': '地图操作失败：' + str(exc)[:150]})
        finally:
            with self.lock:
                self.map_busy = False

    def start_mapping(self):
        if self.mapping_running():
            self.emit({'type': 'map_status', 'running': True,
                       'message': '已接续正在运行的建图，可以缓慢遥控小车'})
            return
        publishers, subscribers, _ = rosgraph.Master(rospy.get_name()).getSystemState()
        publishers, subscribers = dict(publishers), dict(subscribers)
        if '/tarkbot_robot' not in subscribers.get('/cmd_vel', []):
            raise RuntimeError('底盘未就绪')
        if '/laser_filter' not in publishers.get('/scan', []):
            raise RuntimeError('雷达未就绪')
        active = set()
        for _, names in rosgraph.Master(rospy.get_name()).getSystemState()[0]:
            active.update(names)
        for name in ('/hector_mapping', '/slam_gmapping', '/amcl', '/map_server',
                     '/patrol_supervisor'):
            if name in active:
                raise RuntimeError('检测到已有地图/定位节点 ' + name + '，请先检查当前模式')
        with self.lock:
            self.command = (0.0, 0.0)
        directory = os.path.dirname(MAP_LOG)
        if not os.path.isdir(directory):
            os.makedirs(directory)
        with open(MAP_LOG, 'ab') as log:
            self.mapping_process = subprocess.Popen(
                ['/opt/ros/melodic/bin/roslaunch', MAP_LAUNCH],
                stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT,
                preexec_fn=os.setsid, close_fds=True)
        with open(MAP_PID, 'w') as pid_file:
            pid_file.write(str(self.mapping_process.pid))
        for _ in range(30):
            if self.mapping_process.poll() is not None:
                raise RuntimeError('Hector 启动失败，请查看 ' + MAP_LOG)
            try:
                state = rosgraph.Master(rospy.get_name()).getSystemState()
                if '/hector_mapping' in [n for _, names in state[0] for n in names]:
                    self.emit({'type': 'map_status', 'running': True,
                               'message': '建图中：请低速遥控走遍房间，完成后点“保存地图”'})
                    return
            except Exception:
                pass
            time.sleep(0.2)
        raise RuntimeError('Hector 未就绪，请查看 ' + MAP_LOG)

    def stop_mapping(self):
        with self.lock:
            self.command = (0.0, 0.0)
        pid = self.mapping_launch_pid()
        if not self.mapping_running():
            self.mapping_process = None
            self.emit({'type': 'map_status', 'running': False,
                       'message': '建图未运行；已发送停车指令'})
            return
        if pid is not None:
            os.killpg(pid, signal.SIGINT)
        else:
            subprocess.call(['/opt/ros/melodic/bin/rosnode', 'kill', '/hector_mapping'])
        for _ in range(30):
            if not self.node_exists('/hector_mapping'):
                break
            time.sleep(0.1)
        if pid is not None and self.node_exists('/hector_mapping'):
            os.killpg(pid, signal.SIGTERM)
        try:
            os.remove(MAP_PID)
        except OSError:
            pass
        self.mapping_process = None
        self.emit({'type': 'map_status', 'running': False,
                   'message': '已停止建图；已保存的地图仍可查看'})

    def latest_map(self):
        files = glob.glob(os.path.join(MAP_DIR, 'room_*.yaml'))
        if files:
            return max(files, key=os.path.getmtime)
        legacy = os.path.join(MAP_DIR, 'hector_test.yaml')
        if os.path.isfile(legacy):
            return legacy
        raise RuntimeError('未找到可用的房间地图')

    def report_scan_checkpoint(self):
        scripts = '/home/xtark/car_patrol/scripts'
        if scripts not in sys.path:
            sys.path.insert(0, scripts)
        try:
            from scan_checkpoint import PATH, read_checkpoint, summary
            saved = summary(read_checkpoint(PATH))
            self.emit({'type': 'scan_checkpoint', 'data': saved})
        except (ImportError, IOError, ValueError, KeyError):
            self.emit({'type': 'scan_checkpoint', 'data': None,
                       'error': '无法读取板端保存的扫描进度'})

    def available_maps(self):
        names = []
        if os.path.isfile(os.path.join(MAP_DIR, 'hector_test.yaml')):
            names.append('hector_test')
        names.extend(os.path.basename(path)[:-5] for path in
                     sorted(glob.glob(os.path.join(MAP_DIR, 'room_*.yaml'))))
        return names

    def resolve_map(self, name):
        if name not in self.available_maps():
            raise RuntimeError('所选地图不存在')
        return os.path.join(MAP_DIR, name + '.yaml')

    def send_map(self, yaml_path, saved=False):
        if not os.path.isfile(yaml_path):
            raise RuntimeError('未找到地图文件')
        with open(yaml_path, 'r') as source:
            yaml_text = source.read(4096)
        metadata = yaml.safe_load(yaml_text)
        match = re.search(r'^image:\s*(.+?)\s*$', yaml_text, re.M)
        if not match:
            raise RuntimeError('地图 YAML 缺少 image 字段')
        image_path = match.group(1).strip("'\"")
        if not os.path.isabs(image_path):
            image_path = os.path.join(os.path.dirname(yaml_path), image_path)
        image_path = os.path.realpath(image_path)
        if not image_path.startswith(os.path.realpath(MAP_DIR) + os.sep):
            raise RuntimeError('地图图像位置不在桌面地图目录内')
        size = os.path.getsize(image_path)
        if size <= 0 or size > 25 * 1024 * 1024:
            raise RuntimeError('地图图像大小异常')
        with open(image_path, 'rb') as source:
            image = source.read()
        name = os.path.basename(yaml_path)[:-5]
        region_path = region_for_map(name, MAP_DIR, REGION_DIR)
        polygon = None
        if region_path:
            try:
                polygon = load_region(region_path, name)
            except (IOError, ValueError, TypeError) as exc:
                rospy.logwarn('Could not read scan polygon %s: %s', name, exc)
        self.emit({'type': 'map_image', 'name': name, 'scan_polygon': polygon,
                   'saved': saved,
                   'yaml': yaml_text,
                   'origin': metadata.get('origin'),
                   'resolution': metadata.get('resolution'),
                   'pgm_zlib': base64.b64encode(zlib.compress(image, 6)).decode('ascii')})

    def view_mapping(self, name=None):
        self.send_map(self.resolve_map(name) if name else self.latest_map())

    def plan_preview_action(self, name, start, goal, request_id=None):
        try:
            if not isinstance(start, list) or not isinstance(goal, list) or \
                    len(start) != 2 or len(goal) != 2:
                raise ValueError('请在地图上选择起点和终点')
            from preview_planner import plan_preview
            path, message = plan_preview(self.resolve_map(name), start, goal)
            self.emit({'type': 'plan_preview', 'name': name, 'points': path,
                       'message': message, 'request_id': request_id})
        except Exception as exc:
            self.emit({'type': 'plan_preview', 'name': name, 'points': [],
                       'message': '规划失败：' + str(exc)[:150],
                       'request_id': request_id})

    def patrol_check(self):
        try:
            path = self.latest_map()
            self.emit({'type': 'patrol_check', 'map': path,
                       'ready': False,
                       'message': '找到 %s；自动行驶前仍需验证定位和避障安全链路' %
                           os.path.basename(path)})
        except Exception as exc:
            self.emit({'type': 'patrol_check', 'ready': False,
                       'message': str(exc)[:150]})

    def save_mapping(self):
        if not self.mapping_running():
            raise RuntimeError('请先点击“开始建图”')
        with self.lock:
            self.command = (0.0, 0.0)
        name = time.strftime('room_%Y%m%d_%H%M%S')
        stem = os.path.join(MAP_DIR, name)
        if os.path.exists(stem + '.yaml'):
            raise RuntimeError('同名地图已存在，请稍后重试')
        process = subprocess.Popen(
            ['/opt/ros/melodic/lib/map_server/map_saver', '-f', stem],
            cwd=MAP_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        for _ in range(200):
            if process.poll() is not None:
                break
            time.sleep(0.1)
        if process.poll() is None:
            process.terminate()
            raise RuntimeError('保存超时：请确认 /map 正在更新')
        output = process.communicate()[0]
        if process.returncode != 0 or not os.path.isfile(stem + '.pgm') or not os.path.isfile(stem + '.yaml'):
            raise RuntimeError(u'保存失败：' + output[-180:].decode('utf-8', 'replace'))
        self.send_map(stem + '.yaml', saved=True)
        self.emit({'type': 'map_list', 'names': self.available_maps()})
        self.emit({'type': 'map_status', 'running': True,
                   'saved_name': name,
                   'message': '地图已保存：' + name + '；可以继续建图或点“停止建图”'})

    def on_scan(self, msg):
        now = time.time()
        with self.lock:
            self.scan_at = now
            # 定位校验要用完整一帧（含角度参数），不能只留降采样后的点云。
            self.scan_frame = (tuple(msg.ranges), float(msg.angle_min),
                               float(msg.angle_increment), float(msg.range_min),
                               float(msg.range_max), now, msg.header.stamp.to_sec())
            if now - self.scan_sent_at < 0.12:
                return
            self.scan_sent_at = now
        points = []
        count = len(msg.ranges)
        stride = max(1, count // 400)
        maximum = min(float(msg.range_max), 8.0)
        for index in range(0, count, stride):
            distance = float(msg.ranges[index])
            if not finite(distance) or distance < msg.range_min or distance > maximum:
                continue
            angle = msg.angle_min + index * msg.angle_increment
            points.append([round(distance * math.cos(angle), 3),
                           round(distance * math.sin(angle), 3)])
        self.emit({'type': 'scan', 'points': points, 'range_max': maximum,
                   'stamp': now})

    def on_map(self, msg):
        now = time.time()
        # 先用完整栅格（不裁剪、不降采样）留一份给定位校验：
        # 校验必须和 AMCL 用同一张地图、同一个 origin。
        try:
            raw_width, raw_height = int(msg.info.width), int(msg.info.height)
            if 0 < raw_width * raw_height <= 16 * 1024 * 1024:
                try:
                    raw = np.frombuffer(msg.data, dtype=np.int8)
                except (AttributeError, TypeError, ValueError):
                    raw = np.asarray(msg.data, dtype=np.int8)
                if raw.size == raw_width * raw_height:
                    self.map_raw = (
                        raw.astype(np.int16, copy=True).reshape((raw_height, raw_width)),
                        float(msg.info.resolution),
                        float(msg.info.origin.position.x),
                        float(msg.info.origin.position.y),
                        tf.transformations.euler_from_quaternion(
                            [msg.info.origin.orientation.x, msg.info.origin.orientation.y,
                             msg.info.origin.orientation.z, msg.info.origin.orientation.w])[2])
        except (AttributeError, TypeError, ValueError):
            pass
        with self.lock:
            if now - self.map_sent_at < 1.0:
                return
            self.map_sent_at = now
        try:
            width, height = int(msg.info.width), int(msg.info.height)
            if width <= 0 or height <= 0 or width * height > 16 * 1024 * 1024:
                return
            try:
                values = np.frombuffer(msg.data, dtype=np.int8).reshape((height, width))
            except (AttributeError, TypeError, ValueError):
                values = np.asarray(msg.data, dtype=np.int8).reshape((height, width))
            known = values >= 0
            rows, cols = np.nonzero(known)
            if len(rows) == 0:
                return
            margin = 30
            x0, x1 = max(0, int(cols.min())-margin), min(width, int(cols.max())+margin+1)
            y0, y1 = max(0, int(rows.min())-margin), min(height, int(rows.max())+margin+1)
            crop = values[y0:y1, x0:x1]
            pixels = np.empty(crop.shape, dtype=np.uint8)
            pixels.fill(205)
            pixels[(crop >= 0) & (crop < 20)] = 254
            pixels[crop >= 65] = 0
            pixels[(crop >= 20) & (crop < 65)] = 140
            pixels = np.flipud(pixels)
            stride = max(1, int(math.ceil(max(pixels.shape) / 900.0)))
            pixels = np.ascontiguousarray(pixels[::stride, ::stride])
            robot = None
            try:
                position, rotation = self.tf_listener.lookupTransform(
                    '/map', '/base_footprint', rospy.Time(0))
                rx = (position[0] - msg.info.origin.position.x) / msg.info.resolution
                ry = (position[1] - msg.info.origin.position.y) / msg.info.resolution
                yaw = tf.transformations.euler_from_quaternion(rotation)[2]
                robot = [round((rx-x0)/stride, 1),
                         round((y1-1-ry)/stride, 1), round(yaw, 3)]
            except (tf.Exception, ValueError, ZeroDivisionError):
                pass
            self.emit({'type': 'map_live', 'width': int(pixels.shape[1]),
                       'height': int(pixels.shape[0]),
                       'pixels_zlib': base64.b64encode(zlib.compress(pixels.tostring(), 4)).decode('ascii'),
                       'robot': robot, 'known_m2': round(len(rows) * msg.info.resolution**2, 2),
                       'resolution': msg.info.resolution,
                       'meta': [msg.info.origin.position.x, msg.info.origin.position.y,
                                msg.info.resolution, x0, y1, stride],
                       'source': '建图中' if self.mapping_process is not None and
                           self.mapping_process.poll() is None else 'ROS 地图'})
        except Exception as exc:
            self.emit({'type': 'warning', 'message': 'Live map: ' + str(exc)[:120]})

    def on_amcl(self, msg):
        now = time.time()
        pose = msg.pose.pose
        covariance = msg.pose.covariance
        quaternion = pose.orientation
        if not all(finite(v) for v in (pose.position.x, pose.position.y,
                                       quaternion.x, quaternion.y, quaternion.z, quaternion.w,
                                       covariance[0], covariance[7], covariance[35])):
            self.amcl_fix = None
            return
        self.amcl_last_at = now
        yaw = math.atan2(2*(quaternion.w*quaternion.z +
                            quaternion.x*quaternion.y),
                         1-2*(quaternion.y*quaternion.y +
                              quaternion.z*quaternion.z))
        # 校验要每一帧都记（节流只影响推给界面的频率）。
        self.amcl_fix = (float(pose.position.x), float(pose.position.y), float(yaw),
                         math.sqrt(max(0., float(covariance[0]), float(covariance[7]))),
                         math.sqrt(max(0., float(covariance[35]))), now)
        if now-self.amcl_sent_at < 1.0:
            return
        self.amcl_sent_at = now
        stamp_age = (rospy.Time.now()-msg.header.stamp).to_sec()
        self.emit({'type': 'amcl', 'x': round(pose.position.x, 3),
                   'y': round(pose.position.y, 3),
                   'yaw': round(yaw, 4), 'stamp_age': round(stamp_age, 2),
                   'sigma_xy': round(math.sqrt(max(0, covariance[0], covariance[7])), 3),
                   'sigma_yaw': round(math.sqrt(max(0, covariance[35])), 3)})

    def on_odom(self, msg):
        now = time.time()
        self.odom_at = now
        velocity = msg.twist.twist
        if not all(finite(v) for v in (velocity.linear.x, velocity.linear.y, velocity.angular.z)) or \
                math.hypot(velocity.linear.x, velocity.linear.y) > .015 or \
                abs(velocity.angular.z) > .05:
            self.odom_motion_at = now

    def on_route(self, msg):
        poses = msg.poses
        stride = max(1, len(poses)//600)
        points = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)]
                  for p in poses[::stride]]
        self.emit({'type': 'route', 'points': points})

    def on_target(self, msg):
        point = msg.pose.position
        self.emit({'type': 'target', 'point': [round(point.x, 3), round(point.y, 3)]})

    def on_lanes(self, msg):
        segments = []
        for marker in msg.markers:
            if marker.type != 5:
                continue
            points = marker.points
            for index in range(0, min(len(points)-1, 1000), 2):
                a, b = points[index], points[index+1]
                segments.append([[round(a.x, 3), round(a.y, 3)],
                                 [round(b.x, 3), round(b.y, 3)]])
        self.emit({'type': 'lanes', 'segments': segments})

    def on_patrol_status(self, msg):
        self.patrol_seen_at = time.time()
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = {'state': msg.data[:150]}
        self.emit({'type': 'patrol_status', 'data': data})

    def on_mission_status(self, msg):
        try:
            data = json.loads(msg.data)
            self.emit({'type': 'mission_status', 'data': data})
        except (TypeError, ValueError):
            pass

    def on_point_nav_status(self, msg):
        try:
            self.emit({'type': 'point_nav_status', 'data': json.loads(msg.data)})
        except (TypeError, ValueError):
            pass

    def on_route_obstacles(self, msg):
        try:
            self.emit({'type': 'route_obstacles', 'data': json.loads(msg.data)})
        except (TypeError, ValueError):
            pass

    def on_depth_state(self, msg):
        try:
            self.emit({'type': 'depth_state', 'data': json.loads(msg.data)})
        except (TypeError, ValueError):
            pass

    def on_relocalize_status(self, msg):
        try:
            value = json.loads(msg.data)
            self.relocalize_active = bool(value.get('active'))
            self.emit({'type': 'relocalize_status', 'data': value})
        except (TypeError, ValueError):
            pass

    def on_coverage_status(self, msg):
        try:
            value = json.loads(msg.data)
            self.emit({'type': 'coverage_status', 'data': value})
        except (TypeError, ValueError):
            pass

    def on_yaw_status(self, msg):
        try:
            value = json.loads(msg.data)
            self.emit({'type': 'yaw_status', 'data': value})
        except (TypeError, ValueError):
            pass

    def send_coverage_home(self, data):
        """把校准后的起点位置作为 home 锁定到覆盖节点。"""
        pose = data.get('pose') or {}
        if not pose or len(pose) < 3:
            return
        try:
            x, y, yaw = [float(v) for v in pose[:3]]
        except (TypeError, ValueError):
            return
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rospy.Time.now()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.orientation.w = math.cos(yaw / 2)
        self.coverage_home_pub.publish(msg)

    def on_gate_status(self, msg):
        try:
            data = json.loads(msg.data)
            self.emit({'type': 'gate_status', 'healthy': bool(data.get('healthy')),
                       'reason': data.get('reason', 'unknown'),
                       'map_state': data.get('map_state'),
                       'map_pose': data.get('map_pose'),
                       'motion_pose_verified': bool(data.get('motion_pose_verified')),
                       'chicken_visible': bool(data.get('chicken_visible', False)),
                       'localisation_mode': data.get('localisation_mode', 'UNKNOWN')})
        except (TypeError, ValueError):
            pass

    def on_actuator_status(self, msg):
        try:
            data = json.loads(msg.data)
            self.auto_output = data.get('output', [0.0, 0.0, 0.0])
            self.emit({'type': 'actuator_status', 'data': data})
        except (TypeError, ValueError):
            pass

    def on_camera(self, msg):
        now = time.time()
        with self.lock:
            if self.camera_suspended:
                return
            self.camera_at = now
            if now - self.camera_sent_at < 0.50:
                return
            self.camera_sent_at = now
        try:
            if 'jpeg' in msg.format.lower():
                jpeg = msg.data
            else:
                import cv2
                import numpy as np
                encoded = np.frombuffer(msg.data, dtype=np.uint8)
                frame = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
                if frame is None:
                    return
                ok, jpg = cv2.imencode('.jpg', frame,
                                       [int(cv2.IMWRITE_JPEG_QUALITY), 65])
                if not ok:
                    return
                jpeg = jpg.tostring()
            data = base64.b64encode(jpeg).decode('ascii')
            with self.lock:
                if not self.camera_suspended:
                    self.emit({'type': 'camera', 'jpeg': data, 'stamp': now})
        except Exception as exc:
            self.emit({'type': 'warning', 'message': 'Camera decode: ' + str(exc)})

    def audit_route(self, now):
        if now - self.route_checked_at < 1.0:
            return
        self.route_checked_at = now
        try:
            publishers, subscribers, _ = rosgraph.Master(rospy.get_name()).getSystemState()
            publishers = dict(publishers)
            subscribers = dict(subscribers)
            others = [name for name in publishers.get('/cmd_vel', [])
                      if name != rospy.get_name()]
            driver = '/tarkbot_robot' in subscribers.get('/cmd_vel', [])
        except Exception:
            others = ['ROS master unavailable']
            driver = False
        with self.lock:
            self.other_publishers = others
            self.driver_ready = driver

    def stop(self):
        # 断开/退出时让校验线程立刻作废，别在后台继续发 global_localization。
        self.localisation_generation += 1
        if self.auto_mode and self.offline_scan_owned():
            return
        # SSH 断开只停车，Hector 在独立进程组继续保留地图。
        # 重连后新 bridge 可重新接管同一次建图。
        # 先让任务层停车，再发几帧零速度；自动模式下 gate 才是 /cmd_vel 的
        # 发布者，所以 pub 为 None 时临时建一个。
        try:
            self.pause_pub.publish(Empty())
        except Exception:
            pass
        publisher = self.pub
        if publisher is None:
            try:
                publisher = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
            except Exception:
                publisher = None
        if publisher is not None:
            zero = Twist()
            for _ in range(12):
                try:
                    publisher.publish(zero)
                except Exception:
                    pass
                time.sleep(0.05)
        # 控制台关闭后不要留下孤儿 roslaunch：下次会话会沿用旧代码和旧定位。
        self.kill_point_stack(wait=3.0)

    def run(self):
        rate = rospy.Rate(20)
        last_status = 0.0
        while not rospy.is_shutdown():
            now = time.time()
            with self.lock:
                input_age = now - self.last_input_at
            if input_age > 5.0:
                rospy.signal_shutdown('dashboard input heartbeat lost')
                return
            if not self.auto_mode:
                self.audit_route(now)
            with self.lock:
                linear, angular = self.command
                fresh_command = now - self.command_at <= LEASE_SECONDS
                fresh_scan = now - self.scan_at <= 1.0
                odom_age = now-self.odom_at if self.odom_at else None
                fresh_odom = odom_age is not None and odom_age <= 1.0
                auto_mode = self.auto_mode
                publisher = self.pub
                ready = not auto_mode and self.driver_ready and \
                    not self.other_publishers and fresh_scan and fresh_odom
                camera_age = now - self.camera_at if self.camera_at else None
                scan_age = now - self.scan_at if self.scan_at else None
                others = list(self.other_publishers)
            message = Twist()
            if ready and fresh_command:
                message.linear.x = linear
                message.angular.z = angular
            with self.lock:
                if publisher is not None and self.pub is publisher and not self.auto_mode:
                    publisher.publish(message)
            if now - last_status >= 0.5:
                last_status = now
                self.emit({'type': 'status', 'control_ready': ready,
                           'auto_mode': auto_mode,
                           'driver_ready': self.driver_ready,
                           'scan_age': scan_age, 'odom_age': odom_age,
                           'camera_age': camera_age,
                           'other_publishers': others,
                           'output': [message.linear.x, message.angular.z]})
            rate.sleep()


def main():
    with open(CONTROLLER_LOCK, 'a') as owner:
        fcntl.fcntl(owner, fcntl.F_SETFD, fcntl.FD_CLOEXEC)
        try:
            fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except IOError as exc:
            if exc.errno not in (errno.EACCES, errno.EAGAIN):
                raise
            print(PREFIX + json.dumps({'type': 'error', 'code': 'CONTROL_BUSY',
                'message': u'小车已有控制台连接，请先断开另一端'}))
            return
        errors = migrate_legacy_maps()
        if errors:
            print(PREFIX + json.dumps({'type': 'warning', 'message':
                u'部分旧地图暂未迁移：' + u', '.join(errors)}))
        rospy.init_node('codex_car_bridge', disable_signals=True)
        Bridge().run()


if __name__ == '__main__':
    main()
