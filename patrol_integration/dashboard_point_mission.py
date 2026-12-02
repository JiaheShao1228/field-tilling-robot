#!/usr/bin/python
# -*- coding: utf-8 -*-
"""One map goal with network-held motion permission. Never publishes motor speed."""
from __future__ import division
import json
import math
import threading
import time

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import Empty, String
from offline_scan import LOCAL_LEASE, PC_LEASE, PERMISSION_TOPIC, fresh
from point_route_core import COVERAGE_GOAL_OFFSET, COVERAGE_REJOIN_RESULT

clock = getattr(time, 'monotonic', time.time)
HEARTBEAT_LEASE = PC_LEASE
GATE_LEASE = .8
MOVING = (GoalStatus.PENDING, GoalStatus.ACTIVE,
          GoalStatus.PREEMPTING, GoalStatus.RECALLING)
VISION_STOP_CODES = {
    'BRAKE_CHICKEN_VISION': 'CHICKEN_DETECTED',
    'WAIT_CHICKEN_CLEAR': 'CHICKEN_CLEARING',
    'WAIT_CHICKEN_CAMERA': 'CHICKEN_CAMERA_STALE',
    'WAIT_CHICKEN_REAR': 'CHICKEN_REAR_BLOCKED',
}


class PointMission(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
        self.goal = None
        self.goal_token = None
        self.wanted = False
        self.sent = False
        self.heartbeat_at = self.gate_at = 0.
        self.offline_at = 0.
        self.gate = {}
        self.manual_pause = False
        self.completed = False
        self.coverage_rejoined = False
        self.nav_status = {}
        self.nav_status_at = 0.
        self.state = 'PAUSED: choose start and goal'
        self.mode_pub = rospy.Publisher('/car_patrol/motion_mode', String,
                                         queue_size=1)
        self.status_pub = rospy.Publisher('/car_dashboard/mission_status', String,
                                           queue_size=1, latch=True)
        rospy.Subscriber('/car_dashboard/heartbeat', Empty, self.on_heartbeat,
                         queue_size=1)
        rospy.Subscriber(PERMISSION_TOPIC, Empty, self.on_offline_permission,
                         queue_size=1)
        rospy.Subscriber('/car_dashboard/goal', PoseStamped, self.on_goal,
                         queue_size=1)
        rospy.Subscriber('/car_dashboard/pause', Empty, self.on_pause,
                         queue_size=1)
        rospy.Subscriber('/car_dashboard/coverage_abort', Empty,
                         self.on_coverage_abort, queue_size=1)
        rospy.Subscriber('/car_dashboard/resume', Empty, self.on_resume,
                         queue_size=1)
        rospy.Subscriber('/car_patrol/gate', String, self.on_gate,
                         queue_size=1)
        rospy.Subscriber('/car_dashboard/point_nav_status', String,
                         self.on_nav_status, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(.1), self.tick)
        rospy.on_shutdown(self.shutdown)

    def on_heartbeat(self, _):
        with self.lock:
            self.heartbeat_at = clock()

    def on_offline_permission(self, msg):
        if msg._connection_header.get('callerid') == '/dashboard_coverage_mission':
            with self.lock:
                self.offline_at = clock()

    def on_gate(self, msg):
        try:
            value = json.loads(msg.data)
            with self.lock:
                self.gate, self.gate_at = value, clock()
        except (TypeError, ValueError):
            pass

    def on_nav_status(self, msg):
        try:
            value = json.loads(msg.data)
            with self.lock:
                self.nav_status, self.nav_status_at = value, clock()
        except (TypeError, ValueError):
            pass

    def on_goal(self, pose):
        p = pose.pose.position
        q = pose.pose.orientation
        values = (p.x, p.y, q.z, q.w)
        if pose.header.frame_id.lstrip('/') != 'map' or not all(
                not math.isnan(v) and not math.isinf(v) for v in values):
            return
        with self.lock:
            if self.sent:
                self.client.cancel_goal()
            self.goal = pose
            self.goal_token = str(pose.header.stamp.to_nsec())
            self.wanted = True
            self.manual_pause = False
            self.completed = False
            self.coverage_rejoined = False
            self.sent = False
            self.state = 'WAIT_READY: checking network, localisation and sensors'

    def on_pause(self, _):
        with self.lock:
            if self.state == 'COVERAGE_ABORTED':
                return
            self.wanted = False
            self.manual_pause = True
            if self.sent:
                self.client.cancel_goal()
            self.sent = False
            self.state = 'PAUSED_BY_USER'
            self.mode_pub.publish(String('STOP'))

    def on_resume(self, _):
        with self.lock:
            # 恢复请求同时清掉残留的人工暂停标记：预览/开始前如果上一次
            # 暂停没被处理，界面会一直显示「人工暂停」并误导操作。
            self.manual_pause = False
            if self.goal is None or self.completed:
                if self.state != 'COVERAGE_ABORTED':
                    self.state = 'IDLE: waiting for goal'
                return
            self.wanted = True
            self.sent = False
            self.state = 'WAIT_READY: planning from current AMCL pose'

    def on_coverage_abort(self, _):
        with self.lock:
            was_sent = self.sent
            self.goal = None
            self.goal_token = None
            self.wanted = self.sent = self.completed = self.manual_pause = False
            self.coverage_rejoined = False
            self.state = 'COVERAGE_ABORTED'
            self.mode_pub.publish(String('STOP'))
            if was_sent:
                self.client.cancel_goal()

    def tick(self, _):
        with self.lock:
            now = clock()
            network_ok = fresh(self.heartbeat_at, now, HEARTBEAT_LEASE)
            offline = fresh(self.offline_at, now, LOCAL_LEASE)
            gate_ok = bool(self.gate.get('healthy')) and \
                0 <= now-self.gate_at <= GATE_LEASE
            mode = 'STOP'
            gate_reason = self.gate.get('reason', 'no gate')
            marker = (getattr(self.goal.pose.position, 'z', 0.)
                      if self.goal is not None else 0.)
            coverage_goal = COVERAGE_GOAL_OFFSET <= marker <= COVERAGE_GOAL_OFFSET+2.
            route_obstacle_present = False
            detour_pending = detour_unavailable = False
            stop_code = 'USER_PAUSED' if self.manual_pause else 'READY_NO_GOAL'
            if self.state == 'ARRIVED':
                stop_code = 'GOAL_REACHED'
            elif self.state == 'COVERAGE_ABORTED':
                stop_code = 'SCAN_FAILED'
            if self.wanted and self.goal is not None:
                if not network_ok and not offline:
                    self.state = 'WAIT_NETWORK: stopped; resumes after reconnection'
                    stop_code = 'NETWORK_LOST'
                elif not gate_ok:
                    self.state = 'WAIT_SENSORS: ' + str(self.gate.get('reason', 'no gate'))
                    stop_code = ('LOCALIZATION_UNCERTAIN' if
                                 self.gate.get('reason') == 'WAIT_MAP_LOCALISATION'
                                 or self.gate.get('map_state') not in ('READY', 'READY_STALE')
                                 else 'SENSOR_STALE')
                elif not self.sent:
                    if self.client.wait_for_server(rospy.Duration(.01)):
                        request = MoveBaseGoal()
                        request.target_pose = self.goal
                        self.client.send_goal(request)
                        self.sent = True
                        self.state = 'NAVIGATING'
                        mode = 'NAV'
                        stop_code = 'MOVING'
                    else:
                        self.state = 'WAIT_NAVIGATOR'
                        stop_code = 'NAVIGATOR_UNAVAILABLE'
                elif gate_reason in VISION_STOP_CODES and not coverage_goal:
                    stop_code = VISION_STOP_CODES[gate_reason]
                    self.state = stop_code + ': waiting'
                else:
                    action_state = self.client.get_state()
                    if action_state in MOVING:
                        mode = 'NAV'
                        goal = self.goal.pose.position
                        nav_goal = self.nav_status.get('goal')
                        nav_fresh = now-self.nav_status_at <= .5
                        if nav_fresh and nav_goal and tuple(nav_goal[:2]) == (goal.x, goal.y):
                            detour_pending = bool(self.nav_status.get('detour_pending'))
                            detour_unavailable = bool(self.nav_status.get('detour_unavailable'))
                        phase = self.nav_status.get('phase') if nav_fresh else None
                        if gate_reason == 'PASS_CHICKEN_BACKOFF':
                            self.state = stop_code = 'CHICKEN_BACKING_OFF'
                        elif gate_reason == 'PASS_LIDAR_BACKOFF':
                            self.state = stop_code = 'LIDAR_BACKING_OFF'
                        elif phase == 'OBSTACLE_WAIT':
                            remaining = self.nav_status.get('countdown')
                            route_obstacle_present = (
                                self.nav_status.get('obstacle_present', True) or
                                gate_reason in ('BRAKE_OBSTACLE', 'BRAKE_MAP_OBSTACLE'))
                            self.state = 'ROUTE_OBSTACLE_WAIT'
                            if not route_obstacle_present and remaining is not None:
                                self.state += ': clear in %.1f s' % remaining
                            stop_code = 'ROUTE_OBSTACLE_WAIT'
                        elif phase == 'NO_SAFE_ROUTE':
                            self.state = 'NO_SAFE_ROUTE: remain stopped'
                            stop_code = 'NO_SAFE_ROUTE'
                        elif phase in ('REPLANNING', 'PLANNING'):
                            self.state = 'REPLANNING_FROM_CURRENT_POSE'
                            stop_code = 'ROUTE_REPLANNING'
                        elif gate_reason in ('BRAKE_OBSTACLE', 'BRAKE_MAP_OBSTACLE'):
                            # 门控可能看到被导航器过滤的贴墙雷达点。
                            # 仅对明确报出的障碍计时，清障确认和其他刹车原因单独处理。
                            route_obstacle_present = True
                            self.state = 'ROUTE_OBSTACLE_WAIT: ' + gate_reason
                            stop_code = 'ROUTE_OBSTACLE_WAIT'
                        else:
                            self.state = 'NAVIGATING'
                            stop_code = 'MOVING'
                    elif action_state == GoalStatus.SUCCEEDED:
                        self.wanted = False
                        self.completed = True
                        self.coverage_rejoined = (
                            coverage_goal and
                            self.client.get_goal_status_text() == COVERAGE_REJOIN_RESULT)
                        self.state = 'ARRIVED'
                        stop_code = 'GOAL_REACHED'
                    else:
                        self.wanted = False
                        self.state = 'STOP_NAVIGATION_FAILED_%d' % action_state
                        stop_code = 'NO_SAFE_ROUTE'
            if mode == 'NAV' and gate_reason in VISION_STOP_CODES:
                # The gate still stops forward motion. A scan goal stays armed
                # so its navigator can request a checked chicken backoff.
                if not coverage_goal:
                    mode = 'STOP'
                stop_code = VISION_STOP_CODES[gate_reason]
                self.state = stop_code + ': waiting'
            self.mode_pub.publish(String(mode))
            self.status_pub.publish(String(json.dumps(dict(
                state=self.state, wanted=self.wanted, network_ok=network_ok,
                offline=offline,
                gate_ok=gate_ok, gate_reason=gate_reason,
                route_obstacle_present=route_obstacle_present,
                detour_pending=detour_pending, detour_unavailable=detour_unavailable,
                stop_code=stop_code, manual_pause=self.manual_pause,
                completed=self.completed,
                coverage_rejoined=self.coverage_rejoined,
                goal_token=self.goal_token,
                goal=[self.goal.pose.position.x, self.goal.pose.position.y]
                    if self.goal else None, motion_mode=mode))))

    def shutdown(self):
        for _ in range(5):
            self.mode_pub.publish(String('STOP'))
            time.sleep(.03)


if __name__ == '__main__':
    rospy.init_node('dashboard_point_mission')
    PointMission()
    rospy.spin()
