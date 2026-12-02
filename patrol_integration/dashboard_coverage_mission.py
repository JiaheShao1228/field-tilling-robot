#!/usr/bin/python
# -*- coding: utf-8 -*-
"""全屋覆盖任务编排：生成弓字形工作行 -> 逐条下发目标 -> 走完回起点。

本节点不发布任何速度、也不抢 /car_patrol/motion_mode：
它只向 /car_dashboard/goal 发单目标，安全链(mission -> navigator ->
gate -> watchdog)完全复用，单一 /cmd_vel 出口不变。
"""
from __future__ import division
import base64
import json
import math
import os
import threading
import time
import uuid

import numpy as np
import rospy
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Empty, Int8, String
from visualization_msgs.msg import Marker, MarkerArray

from coverage_core import CoverageGrid, safe_sigma
from patrol_core import (make_lanes, Scheduler, configure_working_region,
                         finish_targets)
from scan_region import load_region
from scan_entry import choose_scan_entry
from point_route_core import COVERAGE_GOAL_OFFSET, FixedGrid
from scan_checkpoint import (PATH, VERSION, fingerprint, read_checkpoint,
                             summary, write_checkpoint)
from offline_scan import OWNER_PARAM, PC_LEASE, PERMISSION_TOPIC, fresh

clock = getattr(time, 'monotonic', time.time)
MISSION_STATUS_LEASE = .8
OFFLINE_PREPARE_TIMEOUT = 90.
VISION_WAIT_CODES = ('CHICKEN_DETECTED', 'CHICKEN_CLEARING',
                     'CHICKEN_CAMERA_STALE', 'CHICKEN_REAR_BLOCKED',
                     'CHICKEN_BACKING_OFF')


class CoverageMission(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.map = None            # (occupancy, resolution, origin)
        self.grid = None
        self.lanes = []
        self.scheduler = None
        self.home = None           # (x, y, yaw) AMCL 校准后的真实起点
        self.launch_pose = None    # 进入扫描范围之前的车位
        self.entry_required = False
        self.entry_path = []
        self.return_path = []
        self.latest_pose = None
        self.last_coverage_pose = None
        self.last_coverage_report = 0.
        self.route = []            # [(x, y, yaw), ...] 工作行终点 + 最后 home
        self.index = 0
        self.mop_up_rounds = 0
        self.phase = 'IDLE'
        self.phase_before_pause = 'RUNNING'
        self.detail = '等待开始全屋扫描'
        self.sent_at = 0.
        self.travel_elapsed = self.travel_tick_at = 0.
        self.failure_stop_requested = False
        self.arrived_at = 0.
        self.last_state = ''
        self.mission_data = {}
        self.mission_at = None
        self.last_goal_key = None
        self.goal_token = None
        self.active_work_row = None
        self.deferred_rows = []
        self.travel_timeout = float(rospy.get_param('~travel_timeout', 240.))
        # 黄色目标的视觉等待和跳段由扫描任务处理。
        self.obstacle_wait = max(5., float(
            rospy.get_param('~obstacle_skip_seconds', 5.)))
        # 0 表示不限制：障碍多就一路跳过，最后仍按覆盖率门槛判定，不中途报错。
        self.skipped = 0
        self.obstacle_blocked_at = None
        self.spacing = float(rospy.get_param('~lane_spacing', 0.35))
        self.clearance = float(rospy.get_param('~lane_clearance', 0.24))
        self.coverage_radius = float(rospy.get_param('~coverage_radius', 0.119))
        # 验收门槛：实测覆盖率达到这个比例即算完成（当前只要 80%）。
        self.coverage_target = min(1.0, max(0.0, float(
            rospy.get_param('~coverage_target', .80))))
        self.map_name = rospy.get_param('~scan_map_name', '')
        self.region_path = rospy.get_param('~region_path', '')
        self.region_polygon = load_region(self.region_path, self.map_name)
        self.checkpoint_path = rospy.get_param('~checkpoint_path', PATH)
        self.checkpoint = None
        self.checkpoint_error = ''
        self.checkpoint_owned = False
        self.restore_id = None
        self.restore_error = ''
        try:
            self.checkpoint = summary(read_checkpoint(self.checkpoint_path))
        except (IOError, ValueError, KeyError):
            self.checkpoint_error = '无法读取上次扫描进度'
        self.heartbeat_at = 0.
        self.offline_prepare_until = 0.
        self.offline_arm_until = 0.
        self.offline_started = 0.
        self.offline_report_until = 0.
        self.offline_error = ''
        self.offline_timeout = max(1., float(rospy.get_param('~offline_timeout', 3600.)))
        self.stationary_at = 0.

        self.goal_pub = rospy.Publisher('/car_dashboard/goal', PoseStamped, queue_size=1)
        # 开始扫描时顺带解除任务层的人工暂停，避免"路线已发、车却不动"。
        self.resume_pub = rospy.Publisher('/car_dashboard/resume', Empty, queue_size=1)
        self.pause_pub = rospy.Publisher('/car_dashboard/pause', Empty, queue_size=1)
        self.abort_pub = rospy.Publisher('/car_dashboard/coverage_abort', Empty,
                                         queue_size=1)
        self.offline_pub = rospy.Publisher(PERMISSION_TOPIC, Empty, queue_size=1)
        self.beep_pub = rospy.Publisher('/beep', Int8, queue_size=1)
        self.lanes_pub = rospy.Publisher('/car_patrol/lanes', MarkerArray,
                                        queue_size=1, latch=True)
        self.status_pub = rospy.Publisher('/car_dashboard/coverage_status',
                                         String, queue_size=1, latch=True)
        rospy.Subscriber('/map', OccupancyGrid, self.on_map, queue_size=1)
        self.verify_motion_pose = rospy.get_param('~verify_motion_pose', False)
        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped,
                         self.on_amcl, queue_size=1)
        if self.verify_motion_pose:
            rospy.Subscriber('/car_patrol/safety_context', String,
                             self.on_checked_pose, queue_size=1)
        rospy.Subscriber('/car_dashboard/mission_status', String,
                         self.on_mission, queue_size=1)
        rospy.Subscriber('/car_dashboard/coverage_home', PoseStamped,
                         self.on_home, queue_size=1)
        rospy.Subscriber('/car_dashboard/coverage_cmd', String,
                         self.on_cmd, queue_size=1)
        rospy.Subscriber('/car_dashboard/heartbeat', Empty,
                         self.on_heartbeat, queue_size=1)
        rospy.Subscriber('/car_patrol/actuator_state', String,
                         self.on_actuator, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(.1), self.tick)
        rospy.on_shutdown(self.shutdown)
        self.status()

    # ---- 回调 ----
    def on_heartbeat(self, _):
        with self.lock:
            self.heartbeat_at = clock()

    def on_actuator(self, msg):
        try:
            value = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.stationary_at = clock() if value.get('stationary') else 0.

    def on_map(self, msg):
        info = msg.info
        q = info.origin.orientation
        yaw = 2 * math.atan2(q.z, q.w)
        try:
            occ = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        except ValueError:
            return
        with self.lock:
            self.map = (occ, info.resolution, (info.origin.position.x,
                                               info.origin.position.y, yaw))

    def on_home(self, msg):
        """接收校准后锁定的起点 (x, y, yaw)。"""
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = 2 * math.atan2(q.z, q.w)
        if not all(not math.isnan(v) and not math.isinf(v)
                   for v in (p.x, p.y, yaw)):
            return
        with self.lock:
            new_home = (float(p.x), float(p.y), float(yaw))
            # 路线一旦生成，起点=终点就已固定在旧 home 上。此时再接受新的
            # home 会让界面把"起/终点"画到路线外，最后一段还会判 HOME_MISMATCH。
            # 只有还没生成路线（IDLE/FAILED/COMPLETE）时才允许改 home。
            if (self.route and
                    self.phase in ('PREPARED', 'RUNNING', 'RETURNING', 'PAUSED')
                    and self.home is not None):
                yaw_change = abs((new_home[2]-self.home[2]+math.pi) %
                                 (2*math.pi)-math.pi)
                if (math.hypot(new_home[0]-self.home[0],
                               new_home[1]-self.home[1]) > 1e-6 or
                        yaw_change > 1e-6):
                    return
            self.home = new_home
            self.launch_pose = None
            self.entry_required = False
            self.entry_path = []
            self.return_path = []
            self.detail = '已锁定起点 (%.2f, %.2f)' % (p.x, p.y)
            self.status()

    def on_amcl(self, msg):
        if getattr(self, 'verify_motion_pose', False):
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        cov = msg.pose.covariance
        age = (rospy.Time.now()-msg.header.stamp).to_sec()
        # 协方差可能是微负值；不能直接 sqrt（会抛 math domain error，
        # 把整条定位回调打挂并刷爆日志）。
        sigma_xy = safe_sigma(max(cov[0], cov[7]))
        sigma_yaw = safe_sigma(cov[35])
        if (age < -.2 or age > 1.5 or sigma_xy is None or sigma_yaw is None or
                sigma_xy > .20 or sigma_yaw > .35):
            return
        yaw = 2.*math.atan2(q.z, q.w)
        current = (float(p.x), float(p.y), yaw)
        if not all(not math.isnan(v) and not math.isinf(v) for v in current):
            return
        self.record_pose(current)

    def on_checked_pose(self, msg):
        try:
            context = json.loads(msg.data)
            pose = context.get('pose')
            if context.get('healthy') and isinstance(pose, list) and len(pose) == 3:
                current = tuple(float(v) for v in pose)
                if all(not math.isnan(v) and not math.isinf(v) for v in current):
                    self.record_pose(current)
                    return
        except (ValueError, TypeError):
            pass
        with self.lock:
            self.latest_pose = None
            self.last_coverage_pose = None

    def record_pose(self, current):
        with self.lock:
            now = clock()
            self.latest_pose = (current, now)
            if self.phase not in ('RUNNING', 'RETURNING') or self.grid is None:
                self.last_coverage_pose = None
                return
            if self.entry_required and self.phase == 'RUNNING' and self.index == 0:
                # 进圈阶段不计入覆盖率；到达入口后才开始蛇形扫描。
                self.last_coverage_pose = None
                return
            previous = self.last_coverage_pose
            if previous is not None:
                distance = math.hypot(current[0]-previous[0],
                                      current[1]-previous[1])
                if distance <= .20:
                    for step in range(1, max(2, int(math.ceil(distance/.025))+1)):
                        t = step/float(max(1, int(math.ceil(distance/.025))))
                        self.grid.mark(previous[0]+t*(current[0]-previous[0]),
                                       previous[1]+t*(current[1]-previous[1]))
            self.grid.mark(current[0], current[1])
            self.last_coverage_pose = current
            if now-self.last_coverage_report >= 1.0:
                self.last_coverage_report = now
                self.status()

    def on_mission(self, msg):
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            now = clock()
            self.mission_at = now
            self.mission_data = data
            self.last_state = data.get('state', '')
            key = self.goal_key_current()
            same_goal = (key is not None and key == self.last_goal_key and
                         data.get('goal_token') == self.goal_token)
            if (self.sent_at > 0 and same_goal and data.get('completed') and
                    self.last_state == 'ARRIVED'):
                self.arrived_at = now

    def on_cmd(self, msg):
        try:
            data = json.loads(msg.data)
            cmd = data.get('cmd')
        except (TypeError, ValueError):
            data = {}
            cmd = msg.data
        if cmd == 'prepare':
            self.prepare()
        elif cmd == 'start':
            self.start()
        elif cmd == 'offline':
            self.arm_offline()
        elif cmd == 'prepare_offline':
            self.request_offline_preparation(data.get('name'))
        elif cmd == 'pause':
            self.pause()
        elif cmd == 'resume':
            self.resume()
        elif cmd == 'abort_home':
            self.abort_home()
        elif cmd == 'reset':
            self.reset()
        elif cmd in ('check_saved', 'continue_saved'):
            self.restore_progress(data.get('id'), start=(cmd == 'continue_saved'))

    # ---- 任务编排 ----
    def request_offline_preparation(self, map_name):
        with self.lock:
            self.offline_error = ''
            if not map_name or map_name != self.map_name:
                self.offline_error = '板端当前地图与选定的离线扫描地图不一致'
            elif self.phase != 'IDLE' or self.offline_prepare_until:
                self.offline_error = '已有路线或扫描任务，请退出自动模式后重试'
            else:
                self.offline_prepare_until = clock() + OFFLINE_PREPARE_TIMEOUT
                self.detail = '离线扫描等待 AMCL 定位、相机和安全链路就绪'
            self.status()

    def offline_ready(self, now):
        return (self.latest_pose is not None and fresh(self.latest_pose[1], now, 1.5) and
                fresh(self.heartbeat_at, now, PC_LEASE) and
                fresh(self.mission_at or 0., now, MISSION_STATUS_LEASE) and
                self.mission_data.get('gate_ok') and not self.mission_data.get('wanted') and
                self.mission_data.get('gate_reason') not in
                ('BRAKE_CHICKEN_VISION', 'WAIT_CHICKEN_CLEAR', 'WAIT_CHICKEN_CAMERA') and
                fresh(self.stationary_at, now, .5))

    def prepare_offline(self, now):
        if (now > self.offline_prepare_until or
                (self.heartbeat_at and now - self.heartbeat_at > 2.)):
            self.clear_offline()
            self.offline_error = '离线扫描准备超时，未接管任务'
            self.status()
        elif (self.map is not None and self.offline_ready(now) and
              self.latest_pose[1] >= self.offline_prepare_until - OFFLINE_PREPARE_TIMEOUT):
            if self.phase == 'IDLE':
                self.home = self.latest_pose[0]
                self.launch_pose = None
                self.prepare()
            if self.phase == 'PREPARED' and self.offline_ready(clock()):
                self.offline_prepare_until = 0.
                self.arm_offline()

    def arm_offline(self):
        with self.lock:
            now = clock()
            self.offline_error = ''
            if (self.phase != 'PREPARED' or not self.route or
                    not fresh(self.heartbeat_at, now, PC_LEASE)):
                self.offline_error = '请先预览并确认全屋扫描路线'
            elif not self.offline_ready(now):
                self.offline_error = '请等定位、相机和底盘就绪并确认停车'
            else:
                try:
                    rospy.set_param(OWNER_PARAM, os.getpid())
                    self.offline_arm_until = now + 10.
                except Exception:
                    self.offline_error = '板端离线扫描授权失败'
            self.status()

    def clear_offline(self):
        self.offline_prepare_until = 0.
        self.offline_arm_until = self.offline_started = self.offline_report_until = 0.
        try:
            if rospy.get_param(OWNER_PARAM, 0) == os.getpid():
                rospy.delete_param(OWNER_PARAM)
        except Exception:
            pass

    def beep_at_home(self):
        try:
            self.beep_pub.publish(Int8(data=1))
            time.sleep(.35)
        finally:
            self.beep_pub.publish(Int8(data=0))
            with self.lock:
                self.clear_offline()
                self.status()

    def make_coverage_grid(self, entry):
        occ, res, origin = self.map
        grid = CoverageGrid(occ, res, origin, start_xy=entry[:2],
                            clearance=self.clearance,
                            coverage_radius=self.coverage_radius,
                            spacing=self.spacing, polygon=self.region_polygon,
                            near_boundary_start=True)
        configure_working_region(grid, self.clearance)
        return grid

    def checkpoint_fingerprint(self):
        return fingerprint(self.map, self.region_polygon,
                           (self.spacing, self.clearance, self.coverage_radius,
                            self.coverage_target))

    def save_progress(self):
        if not self.map_name or self.phase != 'RUNNING' or self.index >= len(self.route):
            return
        data = dict(version=VERSION, id=uuid.uuid4().hex,
                    map_name=self.map_name, fingerprint=self.checkpoint_fingerprint(),
                    saved_at=int(time.time()), coverage=round(self.grid.ratio, 3),
                    index=self.index, total=len(self.route),
                    route=self.route, home=self.home, launch=self.launch_pose,
                    entry_required=self.entry_required, entry_path=self.entry_path,
                    return_path=self.return_path, skipped=self.skipped,
                    mop_up_rounds=self.mop_up_rounds, deferred_rows=self.deferred_rows,
                    visited_shape=self.grid.visited.shape,
                    visited=base64.b64encode(np.packbits(self.grid.visited)).decode('ascii'))
        try:
            write_checkpoint(self.checkpoint_path, data)
            self.checkpoint = summary(data)
            self.checkpoint_owned = True
            self.checkpoint_error = ''
        except (IOError, OSError, ValueError) as exc:
            rospy.logwarn_throttle(5, 'Scan checkpoint write failed: %s', exc)
            self.checkpoint_error = '扫描进度保存失败，保留最近一次成功保存的进度'

    def restore_progress(self, expected_id, start=False):
        with self.lock:
            if self.phase in ('RUNNING', 'RETURNING', 'PAUSED'):
                self.restore_error = '已有扫描任务，请先退出自动模式'
                self.status()
                return
            self.restore_error = ''
            try:
                if start and (self.phase != 'RESTORED' or expected_id != self.restore_id):
                    raise ValueError('请先核对上次扫描进度')
                data = read_checkpoint(self.checkpoint_path)
                if not data or not expected_id or data['id'] != expected_id:
                    raise ValueError('保存的扫描进度已变更，请重新核对')
                if self.map is None or data['map_name'] != self.map_name:
                    raise ValueError('当前地图与上次扫描不一致，请退出自动模式后重新核对')
                region_file = self.region_path or os.path.expanduser(
                    '~/car_patrol/config/%s_scan_region.json' % self.map_name)
                region_on_disk = load_region(
                    region_file if os.path.isfile(region_file) else '', self.map_name)
                if (region_on_disk != self.region_polygon or
                        data['fingerprint'] != self.checkpoint_fingerprint()):
                    raise ValueError('地图内容、扫描范围或规划设置已变更，请重新扫描')
                if self.latest_pose is None or not 0 <= clock()-self.latest_pose[1] <= 1.5:
                    raise ValueError('AMCL 位姿未就绪，请等待定位后重试')
                current = self.latest_pose[0]
                route = [tuple(float(v) for v in pose) for pose in data['route']]
                home = tuple(float(v) for v in data['home'])
                index = data['index']
                if (len(route) != data['total'] or not 0 <= index < len(route) or
                        route[-1] != home or not np.isfinite(route).all() or
                        any(len(pose) != 3 for pose in route)):
                    raise ValueError('保存的路线无效')
                grid = self.make_coverage_grid(home)
                if tuple(data['visited_shape']) != grid.visited.shape:
                    raise ValueError('保存的覆盖格尺寸与当前地图不一致')
                visited = np.frombuffer(base64.b64decode(data['visited']), dtype=np.uint8)
                if visited.size != (grid.visited.size + 7) // 8:
                    raise ValueError('保存的覆盖格数据无效')
                grid.visited[:] = np.unpackbits(visited)[:grid.visited.size].reshape(grid.visited.shape)
                entering = data['entry_required'] and index == 0
                occ, res, origin = self.map
                planner = FixedGrid(occ, res, origin,
                                    region_polygon=None if entering else self.region_polygon)
                cell = planner.cell(current)
                if not planner.inside(cell) or not planner.free[cell]:
                    raise ValueError('当前车位不在可通行的扫描范围内，核对定位后重试')
                path, _ = planner.plan(current, route[index],
                                       exact_goal=index == len(route)-1)
                if not path:
                    raise ValueError('当前位置到剩余路线无安全通路')
                lanes = make_lanes(grid, spacing=self.spacing, phase=1, axis='horizontal')
                saved = summary(data)
                launch, entry_path, return_path = (
                    data['launch'], data['entry_path'], data['return_path'])
                skipped, mop_up_rounds = int(data['skipped']), int(data['mop_up_rounds'])
                deferred = np.asarray(data.get('deferred_rows', []), dtype=float)
                if deferred.size and (deferred.ndim != 3 or
                                      deferred.shape[1:] != (2, 2) or
                                      not np.isfinite(deferred).all()):
                    raise ValueError('保存的待补扫工作行无效')
                if start and clock() - self.heartbeat_at > .65:
                    raise ValueError('Windows 心跳已过期，请重新连接')
                if clock()-self.latest_pose[1] > 1.5:
                    raise ValueError('AMCL 位姿已过期，请重试')
            except (IOError, OSError, ValueError, KeyError, IndexError, TypeError) as exc:
                self.restore_error = str(exc)
                self.status()
                return
            self.grid = grid
            self.lanes = lanes
            self.scheduler = Scheduler(lanes)
            self.route, self.index, self.home = route, index, home
            self.launch_pose = launch
            self.entry_required = data['entry_required']
            self.entry_path = entry_path
            self.return_path = return_path
            self.skipped = skipped
            self.mop_up_rounds = mop_up_rounds
            self.active_work_row = None
            self.deferred_rows = [tuple(map(tuple, row)) for row in deferred.tolist()]
            self.checkpoint = saved
            self.restore_id = expected_id
            self.phase = 'RUNNING' if start else 'RESTORED'
            self.detail = ('已从当前车位继续上次扫描' if start else
                           '已核对地图、扫描范围和当前车位，等待确认继续')
            self.failure_stop_requested = False
            self.sent_at = 0.
            self.last_coverage_pose = None
            if start:
                self.checkpoint_owned = True
            self.publish_lanes()
            self.status()

    def prepare(self):
        with self.lock:
            if self.map is None:
                self.fail('NO_MAP', '还没有地图，请先建图并载入')
                return
            if self.home is None:
                self.fail('NO_HOME', '还没有锁定扫描起点，请先点「全屋扫描预览」由 AMCL 锁定起点')
                return
            try:
                occ, res, origin = self.map
                self.launch_pose = tuple(self.launch_pose or self.home)
                if self.region_polygon:
                    entry, entry_path = choose_scan_entry(
                        occ, res, origin, self.launch_pose, self.region_polygon)
                    self.entry_required = math.hypot(
                        entry[0] - self.launch_pose[0],
                        entry[1] - self.launch_pose[1]) > .02
                    self.entry_path = entry_path if self.entry_required else []
                else:
                    entry = self.launch_pose
                    self.entry_required = False
                    self.entry_path = []
                grid = self.make_coverage_grid(entry)
                lanes = make_lanes(grid, spacing=self.spacing, phase=1,
                                   axis='horizontal')
                scheduler = Scheduler(lanes)
            except Exception as exc:
                self.fail('LANES_ERROR', str(exc)[:100])
                return
            self.grid = grid
            self.home = entry  # 完成预览后才公布最终进圈位姿
            self.lanes = lanes
            self.scheduler = scheduler
            self.phase = 'PREPARED'
            self.restore_id = None
            self.restore_error = ''
            self.failure_stop_requested = False
            self.index = 0
            self.mop_up_rounds = 0
            self.active_work_row = None
            self.deferred_rows = []
            self.skipped = 0
            self.route = []
            self.publish_lanes()
            # 预览阶段就把工作行展开成完整弓字路线 + 回起点闭环，
            # 这样 coverage_status 带上 route，界面能立刻画出路线。
            # 这里必须兜住异常：build_route 抛错会让界面一直停在
            # "正在生成扫描路线"，必须显式失败并给出原因。
            try:
                self.build_route()
            except Exception as exc:
                self.fail('ROUTE_ERROR', '路线生成失败：' + str(exc)[:80])
                return
            note = ''
            if getattr(grid, 'start_snap_distance', 0.) > .005:
                note = '（起点按扫描边界吸附 %.2f m，AMCL 可能有偏差）' % \
                    grid.start_snap_distance
            self.detail = ('已规划进圈路线；' if self.entry_required else '') + \
                '已生成 %d 条工作行、%d 段扫描路线%s，等待开始' % (
                    len(lanes), len(self.route), note)
            self.status()

    def build_route(self):
        """把所有工作行终点按顺序展开，最后追加 home，形成闭环。"""
        with self.lock:
            if self.scheduler is None or self.home is None:
                return
            route = []
            pose = self.home
            if self.entry_required:
                route.append(tuple(self.home))  # 进圈目标，扫描计数从下一段开始
            self.scheduler.reset()
            while True:
                item = self.scheduler.choose(pose, clock(), grid=self.grid)
                if item is None:
                    break
                start, end = item['start'], item['end']
                # 先到工作行起点，再完整走到终点；只发终点会跨过整行。
                route.append((float(start[0]), float(start[1]), float(item['yaw'])))
                route.append((float(end[0]), float(end[1]), float(item['yaw'])))
                self.scheduler.complete(item['lane'])
                pose = end
            for x, y in finish_targets(self.grid, route, self.home,
                                       target=self.coverage_target):
                previous = route[-1] if route else self.home
                yaw = math.atan2(y-previous[1], x-previous[0])
                route.append((float(x), float(y), yaw))
            route.append(tuple(self.home))  # A* 回到起点并恢复出发朝向
            self.return_path = []
            if self.region_polygon and len(route) > 1:
                occ, res, origin = self.map
                region_grid = FixedGrid(occ, res, origin,
                                        region_polygon=self.region_polygon)
                path, reason = region_grid.plan(route[-2], self.home,
                                                exact_goal=True)
                if not path:
                    raise ValueError('无法在红圈内返回进圈点：' + reason)
                self.return_path = path
            self.route = route
            self.index = 0

    def start(self, offline=False):
        # 路线已在 prepare 阶段构建；这里只在为空时兜底构建，避免重复计算。
        if not self.route:
            try:
                self.build_route()
            except Exception as exc:
                self.fail('ROUTE_ERROR', '路线生成失败：' + str(exc)[:80])
                return
        with self.lock:
            if self.phase == 'RESTORED' or self.offline_prepare_until or self.offline_arm_until:
                return
            if not self.route:
                self.fail('EMPTY_ROUTE', '没有可行驶的工作行')
                return
            self.phase = 'RUNNING'
            self.failure_stop_requested = False
            self.detail = '开始扫描：共 %d 段' % len(self.route)
            self.sent_at = 0.
            self.skipped = 0
            self.checkpoint_owned = False
            self.restore_id = None
            self.restore_error = ''
            self.save_progress()
            # 开始扫描是明确的"继续"意图：先解除任务层可能残留的人工暂停，
            # 否则目标发下去也会被压住，表现为一直停在 1/27。
            if not offline:
                self.resume_pub.publish(Empty())
            self.status()

    def pause(self):
        with self.lock:
            if self.offline_prepare_until or self.offline_arm_until or self.offline_started:
                self.clear_offline()
                self.pause_pub.publish(Empty())
            if self.phase not in ('RUNNING', 'RETURNING', 'PAUSED'):
                self.status()
                return
            if self.phase != 'PAUSED':
                self.phase_before_pause = self.phase
            self.phase = 'PAUSED'
            self.last_coverage_pose = None
            self.detail = '已暂停，小车保持停车'
            self.status()

    def resume(self):
        with self.lock:
            if self.phase != 'PAUSED':
                return
            self.phase = self.phase_before_pause
            self.last_coverage_pose = None
            self.sent_at = 0.
            self.detail = '继续扫描'
            self.status()

    def abort_home(self):
        """中止扫描并回到进圈点；尚未进圈则保持停车。"""
        with self.lock:
            if self.home is None:
                self.fail('NO_HOME', '没有起点，无法返回')
                return
            if self.entry_required and self.index == 0:
                self.pause_pub.publish(Empty())
                self.phase_before_pause = 'RUNNING'
                self.phase = 'PAUSED'
                self.detail = '尚未进入红圈，已停车；暂不执行返回进圈点'
                self.status()
                return
            self.phase = 'RETURNING'
            self.route = [tuple(self.home)]
            self.return_path = []
            self.index = 0
            self.sent_at = 0.
            self.detail = '中止扫描，返回扫描起点'
            self.status()

    def reset(self):
        with self.lock:
            self.clear_offline()
            self.phase = 'IDLE'
            self.restore_id = None
            self.restore_error = ''
            self.failure_stop_requested = False
            self.route = []
            self.index = 0
            self.scheduler = None
            self.launch_pose = None
            self.entry_required = False
            self.entry_path = []
            self.return_path = []
            self.skipped = 0
            self.detail = '已复位'
            self.active_work_row = None
            self.deferred_rows = []
            self.status()

    def fail(self, code, detail):
        with self.lock:
            if self.phase in ('RUNNING', 'RETURNING', 'PAUSED'):
                self.failure_stop_requested = True
                self.abort_pub.publish(Empty())
            self.clear_offline()
            self.phase = 'FAILED'
            self.detail = code + ': ' + detail
            self.status()

    # ---- 工具 ----
    def work_row_for_goal(self, pose):
        heading = np.array((math.cos(pose[2]), math.sin(pose[2])))
        closest = None
        # An older checkpoint can differ from regenerated lanes by one cell.
        best = self.grid.resolution*1.25
        for lane in self.lanes:
            a, b = np.asarray((lane['a'], lane['b']), dtype=float)
            delta = b-a
            length = np.linalg.norm(delta)
            if length <= 0:
                continue
            direction = delta/length
            alignment = np.dot(heading, direction)
            if abs(alignment) < .7:
                continue
            offset = np.asarray(pose[:2])-a
            along = np.clip(np.dot(offset, direction), 0., length)
            distance = np.linalg.norm(offset-along*direction)
            if distance < best:
                closest = (tuple(a), tuple(b)) if alignment > 0 else (tuple(b), tuple(a))
                best = distance
        return closest

    def deferred_coverage_mask(self):
        grid = self.grid
        required = np.zeros_like(grid.eligible)
        height, width = required.shape
        for start, end in self.deferred_rows:
            steps = max(2, int(math.ceil(math.hypot(end[0]-start[0], end[1]-start[1]) /
                                        (grid.resolution*.5)))+1)
            for x, y in np.linspace(start, end, steps):
                row, col = grid.to_cell(x, y)
                if not (0 <= row < height and 0 <= col < width and grid.reachable[row, col]):
                    continue
                for dy, dx in grid.cover_offsets:
                    yy, xx = row+dy, col+dx
                    if 0 <= yy < height and 0 <= xx < width:
                        required[yy, xx] = True
        return required & grid.eligible & ~grid.visited

    def send_goal(self, pose, exact=False, transit=False):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rospy.Time.now()
        msg.pose.position.x, msg.pose.position.y = pose[0], pose[1]
        # z 标记扫描任务及其进圈/返航目标类型，不表示高度。
        msg.pose.position.z = COVERAGE_GOAL_OFFSET + (
            2. if transit else (1. if exact else 0.))
        msg.pose.orientation.z = math.sin(pose[2] / 2)
        msg.pose.orientation.w = math.cos(pose[2] / 2)
        self.active_work_row = None if exact or transit else self.work_row_for_goal(pose)
        self.goal_token = str(msg.header.stamp.to_nsec())
        self.goal_pub.publish(msg)
        self.last_goal_key = (round(pose[0], 2), round(pose[1], 2))
        self.arrived_at = 0.

    def goal_key_current(self):
        goal = self.mission_data.get('goal')
        return tuple(round(float(v), 2) for v in goal) if goal else None

    def publish_lanes(self):
        if not self.lanes:
            return
        markers = MarkerArray()
        for lane in self.lanes:
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = rospy.Time.now()
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.id = int(lane['id'])
            m.scale.x = 0.03
            m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.5, 1.0, 0.8
            for point in (lane['a'], lane['b']):
                p = Point()
                p.x, p.y, p.z = point[0], point[1], 0.05
                m.points.append(p)
            markers.markers.append(m)
        self.lanes_pub.publish(markers)

    def status(self):
        with self.lock:
            ratio = self.grid.ratio if self.grid is not None else 0.0
            last = self.route[self.index - 1] if self.route and self.index > 0 else None
            self.status_pub.publish(String(json.dumps(dict(
                phase=self.phase, detail=self.detail, active=self.phase == 'RUNNING',
                offline_armed=bool(self.offline_arm_until),
                offline_preparing=bool(self.offline_prepare_until),
                offline_active=bool(self.offline_started),
                offline_error=self.offline_error,
                checkpoint=self.checkpoint, checkpoint_error=self.checkpoint_error,
                restore_id=self.restore_id, restore_error=self.restore_error,
                scan_map_name=self.map_name,
                restore_polygon=self.region_polygon if self.restore_id else None,
                failure_stop_requested=self.phase == 'FAILED' and self.failure_stop_requested,
                lanes=len(self.lanes), total_segments=len(self.route),
                current_segment=self.index, coverage=round(ratio, 3),
                coverage_target=round(self.coverage_target, 3),
                current_goal=list(last) if last else None,
                home=list(self.home) if self.home else None,
                launch=list(self.launch_pose) if self.launch_pose else None,
                entry_path=[list(p) for p in self.entry_path],
                return_path=[list(p) for p in self.return_path],
                entry_required=self.entry_required,
                skipped=self.skipped,
                work_row=self.active_work_row,
                work_row_goal_token=self.goal_token if self.active_work_row else None,
                obstacle_skip_seconds=round(self.obstacle_wait, 1),
                # 完整弓字路线(含末尾 home=终点)，供界面在地图上预览
                route=[list(p) for p in self.route] if self.route else []))))

    # ---- 主循环 ----
    def tick(self, _):
        with self.lock:
            now = clock()
            if self.offline_prepare_until:
                self.prepare_offline(now)
            if self.offline_arm_until:
                if self.phase != 'PREPARED' or now > self.offline_arm_until:
                    self.clear_offline()
                    self.offline_error = '离线接管超时或路线已变更'
                    self.status()
                elif not fresh(self.heartbeat_at, now, PC_LEASE):
                    self.offline_arm_until = 0.
                    self.offline_started = now
                    self.start(offline=True)
            if self.offline_report_until:
                if (fresh(self.stationary_at, now, .5) and
                        self.stationary_at >= self.offline_report_until - 4.):
                    self.offline_report_until = 0.
                    worker = threading.Thread(target=self.beep_at_home)
                    worker.daemon = True
                    worker.start()
                elif now > self.offline_report_until:
                    self.clear_offline()
            if self.phase != 'RUNNING' and self.phase != 'RETURNING':
                return
            if self.offline_started:
                if now - self.offline_started > self.offline_timeout:
                    self.fail('OFFLINE_TIMEOUT', '离线扫描超时，已停车并保留已保存进度')
                    return
                self.offline_pub.publish(Empty())
            if self.index >= len(self.route):
                if self.home is None or self.latest_pose is None or \
                        now-self.latest_pose[1] > 1.5:
                    self.fail('HOME_UNVERIFIED', '缺少新鲜的 AMCL 车位，无法确认回到起点')
                    return
                pose = self.latest_pose[0]
                error = math.hypot(pose[0]-self.home[0], pose[1]-self.home[1])
                yaw_error = abs((pose[2]-self.home[2]+math.pi)%(2*math.pi)-math.pi)
                if error > .10 or yaw_error > .16:
                    self.fail('HOME_MISMATCH', '回扫描起点误差 %.2f m / %.0f°' %
                              (error, math.degrees(yaw_error)))
                    return
                if self.phase == 'RUNNING' and self.checkpoint_owned:
                    try:
                        os.unlink(self.checkpoint_path)
                        self.checkpoint = None
                        self.checkpoint_error = ''
                    except OSError as exc:
                        rospy.logwarn('Could not clear finished scan checkpoint: %s', exc)
                        self.checkpoint_error = '扫描已结束，但无法清除已保存的旧进度'
                deferred_missing = (self.phase == 'RUNNING' and self.deferred_rows and
                                    self.deferred_coverage_mask().any())
                self.phase = ('COMPLETE' if self.grid.ratio >= self.coverage_target and
                              not deferred_missing else 'INCOMPLETE')
                if self.offline_started:
                    self.offline_started = 0.
                    self.offline_report_until = now + 4.
                self.detail = ('已回扫描起点；实际覆盖 %.1f%%（目标 %.0f%%），位置误差 %.2f m，朝向误差 %.0f°' %
                               (self.grid.ratio*100., self.coverage_target*100.,
                                error, math.degrees(yaw_error)))
                if deferred_missing:
                    self.detail += '；绕行留下的区域仍有漏扫'
                self.status()
                return
            if (self.phase == 'RUNNING' and self.sent_at == 0 and
                    self.index == len(self.route)-1 and self.grid is not None and
                    (self.deferred_rows or self.grid.ratio < self.coverage_target) and
                    self.mop_up_rounds < 2 and
                    self.latest_pose is not None and now-self.latest_pose[1] <= 1.5):
                current = self.latest_pose[0]
                fill = []
                try:
                    if self.deferred_rows:
                        missing = self.deferred_coverage_mask()
                        if missing.any():
                            fill = finish_targets(self.grid, [], current,
                                                  initial_visited=self.grid.visited,
                                                  required=missing)
                    detail = '补扫绕行留下的区域，追加 %d 个补扫点'
                    if not fill and self.grid.ratio < self.coverage_target:
                        fill = finish_targets(self.grid, [], current,
                                              initial_visited=self.grid.visited,
                                              target=self.coverage_target)
                        detail = '实测覆盖未达目标，追加 %d 个补扫点'
                except Exception:
                    rospy.logwarn('Could not compute coverage mop-up targets')
                if fill:
                    previous = current
                    additions = []
                    for x,y in fill:
                        additions.append((x,y,math.atan2(y-previous[1],x-previous[0])))
                        previous = (x,y)
                    self.route[self.index:self.index] = additions
                    self.mop_up_rounds += 1
                    self.detail = detail % len(fill)
                    self.save_progress()
                    self.status()
                    return
            target = self.route[self.index]
            # 等待上一个目标到达（不能用固定时间：低速+避障会很久）
            if self.sent_at > 0:
                key_ok = (self.goal_key_current() == self.last_goal_key and
                          self.mission_data.get('goal_token') == self.goal_token)
                arrived = self.arrived_at >= self.sent_at and key_ok
                if arrived:
                    if self.mission_data.get('coverage_rejoined') and self.active_work_row:
                        row = tuple(sorted(self.active_work_row))
                        if row not in self.deferred_rows:
                            self.deferred_rows.append(row)
                        self.detail = '已绕回工作行，漏扫部分将在返航前补扫'
                    self.active_work_row = None
                    self.index += 1
                    self.sent_at = 0.
                    self.save_progress()
                    self.status()
                    return
                # 任务层被人为暂停时，本节点却以为在行驶，会一直空等到
                # travel_timeout（240 秒）才报错，界面就"卡在 1/27"。
                # 4 秒内识别出来，切成暂停态，让「继续」按钮可用。
                if (self.mission_data.get('manual_pause') and
                        now - self.sent_at >= 4.):
                    self.clear_offline()
                    self.phase_before_pause = self.phase
                    self.phase = 'PAUSED'
                    self.detail = '任务层处于暂停，点「继续」恢复扫描'
                    self.status()
                    return
                mission_fresh = (self.mission_at is not None and
                                 0 <= now-self.mission_at <= MISSION_STATUS_LEASE)
                elapsed = max(0., now - self.travel_tick_at)
                self.travel_tick_at = now
                # 相机等待、断网和传感器停车都保留当前目标，冻结路段计时。
                if mission_fresh and key_ok and (
                        (not self.offline_started and
                         not self.mission_data.get('network_ok', True)) or
                        not self.mission_data.get('gate_ok', True) or
                        self.mission_data.get('stop_code') in VISION_WAIT_CODES or
                        self.mission_data.get('stop_code') == 'LIDAR_BACKING_OFF'):
                    return
                stop_code = self.mission_data.get('stop_code')
                unavailable = bool(self.mission_data.get('detour_unavailable'))
                if stop_code == 'NO_SAFE_ROUTE':
                    # 导航器原地规划不出路径（起点被挡/终点被围）时不会报
                    # detour_unavailable，旧逻辑要空等 travel_timeout 240 s。
                    # 动作失败也落到这个码，同样按"绕不开"处理并跳段。
                    unavailable = True
                if (key_ok and mission_fresh and
                        stop_code in ('ROUTE_OBSTACLE_WAIT', 'NO_SAFE_ROUTE')):
                    # 导航器已经明确"绕不开"（侧移/倒车都没有安全空间）时，
                    # 再等 obstacle_skip_seconds 就跳过本段；否则一直等下去，
                    # 界面会永远停在 1/27。进圈 / 返航段不允许跳过。
                    if not unavailable:
                        self.obstacle_blocked_at = None
                        return
                    if getattr(self, 'obstacle_blocked_at', None) is None:
                        self.obstacle_blocked_at = now
                        return
                    if now - self.obstacle_blocked_at < self.obstacle_wait:
                        return
                    self.obstacle_blocked_at = None
                    protected = ((self.entry_required and self.index == 0) or
                                 self.index == len(self.route) - 1)
                    if protected:
                        self.detail = '障碍无法绕开，但进圈/返航段必须保留'
                        self.status()
                        return
                    skipped_index = self.index + 1
                    self.index += 1
                    self.skipped += 1
                    self.sent_at = 0.
                    self.travel_elapsed = 0.
                    self.detail = '障碍无法绕开，跳过第 %d/%d 段' % (
                        skipped_index, len(self.route))
                    self.save_progress()
                    self.status()
                    return
                self.travel_elapsed += elapsed
                if self.travel_elapsed > self.travel_timeout:
                    self.fail('TRAVEL_TIMEOUT', '第 %d/%d 段超时' %
                              (self.index + 1, len(self.route)))
                    return
                return
            # 发送下一段目标
            at_home = self.index == len(self.route) - 1
            entering = self.entry_required and self.index == 0
            self.send_goal(target, exact=at_home, transit=entering)
            self.sent_at = self.travel_tick_at = now
            self.travel_elapsed = 0.
            is_home = at_home
            self.detail = ('进入红圈 %d/%d' if entering else
                           '返回进圈点 %d/%d' if is_home else '扫描 %d/%d') % \
                (self.index + 1, len(self.route))
            self.status()

    def shutdown(self):
        self.beep_pub.publish(Int8(data=0))
        self.clear_offline()


if __name__ == '__main__':
    rospy.init_node('dashboard_coverage_mission')
    CoverageMission()
    rospy.spin()
