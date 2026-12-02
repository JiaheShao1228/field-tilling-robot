#!/usr/bin/python
# -*- coding: utf-8 -*-
"""原地确定起点：用户在地图上点个大概位置，系统在附近小范围安全吸附到
最准且不贴墙的位置，并原地扫描找到车头朝向，然后通过 /initialpose 喂给 AMCL。

  - 点得准 → 吸附量≈0；点得不太准 → 自动吸到附近最匹配的安全位置；
  - 点到墙上/附近无安全位置 → 明确失败，提示用户重选，绝不硬算；
  - 全程不发任何底盘速度指令，不会像旧 L1/L2/L3 那样摆动或算飞。
"""
from __future__ import division
import json
import math
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String

from yaw_refine_core import (MapGrid, scan_to_points, refine_pose_anchored,
                             refine_confidence, wrap)

clock = getattr(time, 'monotonic', time.time)


class YawCalibrator(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.grid = None
        self.scan = None
        self.scan_at = 0.
        self.heartbeat_at = 0.
        self.amcl = None
        self.amcl_at = 0.
        self.phase = 'IDLE'
        self.detail = '等待校准请求'
        self.result_pose = None
        self.confidence = None
        self.yaw_window = math.radians(float(rospy.get_param('~yaw_window_deg', 180)))
        self.pose_pub = rospy.Publisher('/initialpose',
                                        PoseWithCovarianceStamped, queue_size=1)
        self.status_pub = rospy.Publisher('/car_dashboard/yaw_calibrate_status',
                                          String, queue_size=1, latch=True)
        self.home_pub = rospy.Publisher('/car_dashboard/coverage_home',
                                        PoseStamped, queue_size=1, latch=True)
        rospy.Subscriber('/map', OccupancyGrid, self.on_map, queue_size=1)
        rospy.Subscriber('/scan', LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped,
                         self.on_amcl, queue_size=1)
        rospy.Subscriber('/car_dashboard/heartbeat', Empty,
                         self.on_heartbeat, queue_size=1)
        rospy.Subscriber('/car_dashboard/yaw_calibrate_request', String,
                         self.on_request, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(.1), self.tick)
        rospy.on_shutdown(self.shutdown)
        self.status()

    # ---- 回调 ----
    def on_map(self, msg):
        info = msg.info
        q = info.origin.orientation
        yaw = 2*math.atan2(q.z, q.w)
        try:
            grid = MapGrid(np.asarray(msg.data, dtype=np.int16).reshape(
                info.height, info.width), info.resolution,
                (info.origin.position.x, info.origin.position.y, yaw))
        except ValueError:
            return
        with self.lock:
            self.grid = grid

    def on_scan(self, msg):
        with self.lock:
            self.scan, self.scan_at = msg, clock()

    def on_amcl(self, msg):
        with self.lock:
            self.amcl, self.amcl_at = msg, clock()

    def on_heartbeat(self, _):
        with self.lock:
            self.heartbeat_at = clock()

    def on_request(self, msg):
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError):
            data = {}
        rough = data.get('rough_pose')
        if not rough or len(rough) < 3:
            self.fail('NO_ROUGH_POSE', '缺少起点位置')
            return
        with self.lock:
            if self.phase == 'SCANNING':
                return
            self.phase = 'SCANNING'
            self.detail = '正在原地确定车头朝向'
            # 用户点的粗略位置，吸附函数会在此基础上小范围找最准安全点。
            self.result_pose = [float(v) for v in rough[:3]]
            self.rough_pose = [float(v) for v in rough[:3]]
            self.confidence = None
            self.status()

    # ---- 工具 ----
    def fail(self, code, detail):
        with self.lock:
            self.phase = 'FAILED'
            self.detail = code + ': ' + detail
            self.status()

    def status(self):
        with self.lock:
            self.status_pub.publish(String(json.dumps(dict(
                phase=self.phase, detail=self.detail,
                result_pose=self.result_pose,
                confidence=self.confidence,
                active=self.phase == 'SCANNING'))))

    def publish_pose(self, pose):
        """把“用户点的位置 + 找到的朝向”发布为 /initialpose。"""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rospy.Time.now()
        msg.pose.pose.position.x = pose[0]
        msg.pose.pose.position.y = pose[1]
        msg.pose.pose.orientation.z = math.sin(pose[2]/2)
        msg.pose.pose.orientation.w = math.cos(pose[2]/2)
        msg.pose.covariance[0] = .05**2
        msg.pose.covariance[7] = .05**2
        msg.pose.covariance[35] = .10**2
        self.pose_pub.publish(msg)

    def lock_home(self):
        """home 锁在用户点的位置 + 找到的朝向，不再用 AMCL 位姿覆盖。"""
        pose = list(self.result_pose) if self.result_pose else None
        if pose is None:
            return
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rospy.Time.now()
        msg.pose.position.x, msg.pose.position.y = pose[0], pose[1]
        msg.pose.orientation.z = math.sin(pose[2] / 2)
        msg.pose.orientation.w = math.cos(pose[2] / 2)
        self.home_pub.publish(msg)
        self.home_pose = pose

    # ---- 主循环 ----
    def tick(self, _):
        with self.lock:
            if self.phase != 'SCANNING':
                return
            if self.grid is None or self.scan is None:
                self.detail = '等待地图或雷达数据'
                return
            scan = self.scan
            if not -.2 <= (rospy.Time.now()-scan.header.stamp).to_sec() <= .8:
                self.detail = '等待新鲜雷达数据'
                return
            points = scan_to_points(scan.ranges, scan.angle_min,
                                    scan.angle_increment, scan.range_min,
                                    scan.range_max, stride=2)
            # 在用户点的点附近小范围安全吸附 + 原地定朝向（位置最多微调 ±35cm，
            # 且强制整车离墙，绝不吸进障碍；点到墙上则返回 no_safe_pose 让 UI 提示重选）。
            result = refine_pose_anchored(self.grid, points, self.rough_pose,
                                          yaw_window=self.yaw_window)
            if result.get('no_safe_pose'):
                self.fail('NO_SAFE_POSE', '起点附近没有安全空位，请把点选到房间空处')
                return
            ok, reason = refine_confidence(result)
            if not ok:
                self.fail(reason, '起点定位未找到可信结果')
                return
            self.result_pose = list(result['best_pose'])
            self.confidence = round(result['score'], 3)
            self.publish_pose(self.result_pose)
            self.lock_home()
            self.phase = 'DONE'
            self.detail = ('起点已安全吸附并锁定' if result.get('snapped')
                           else '起点已确认并锁定')
            self.status()

    def shutdown(self):
        pass


if __name__ == '__main__':
    rospy.init_node('dashboard_yaw_calibrator')
    YawCalibrator()
    rospy.spin()
