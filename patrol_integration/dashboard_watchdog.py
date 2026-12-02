#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Last ROS speed relay for dashboard point navigation; zero on lost PC heartbeat."""
from __future__ import division
import json
import math
import threading
import time

import rosgraph
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from actuator_watchdog import relay_decision
from gate_core import CHICKEN_BACKOFF_SPEED, monotonic_time
from recovery_safety import scan_clear_for_spin
from offline_scan import LOCAL_LEASE, PC_LEASE, PERMISSION_TOPIC, fresh

clock = monotonic_time
HEARTBEAT_LEASE = PC_LEASE


def guarded_decision(command, command_at, now, route_ready, audit_at,
                     heartbeat_at, speed, turn, offline_at=0.,
                     chicken_backoff_at=None, backoff_reason='PASS_CHICKEN_BACKOFF'):
    offline = fresh(offline_at, now, LOCAL_LEASE)
    if not offline and not fresh(heartbeat_at, now, HEARTBEAT_LEASE):
        return (0., 0., 0.), 'STOP_PC_HEARTBEAT'
    if offline:
        speed, turn = min(speed, .05), min(turn, .30)
    if abs(command[1]) > .001:
        return (0., 0., 0.), 'STOP_LATERAL_COMMAND'
    reversing = command[0] < -.001
    if reversing:
        if (chicken_backoff_at is None or
                not 0 <= now-chicken_backoff_at <= .18 or
                not 0 <= now-command_at <= .18 or
                command[0] < -CHICKEN_BACKOFF_SPEED-1e-8 or
                command[1] != 0. or command[2] != 0. or
                backoff_reason not in ('PASS_CHICKEN_BACKOFF','PASS_LIDAR_BACKOFF')):
            return (0., 0., 0.), 'STOP_REVERSE_UNVERIFIED'
        # The generic relay caps ordinary reverse commands at .05 m/s.
        # Apply its route, freshness and speed checks to the magnitude of a
        # reverse command that the obstacle gate has explicitly verified.
        command = (-command[0], 0., 0.)
    out, reason = relay_decision(command, command_at, now, route_ready,
                                 audit_at, speed, turn)
    if reversing and reason == 'PASS':
        return (-out[0], 0., 0.), backoff_reason
    return out, reason


class DashboardWatchdog(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.command = (0., 0., 0.)
        self.command_at = self.audit_at = self.heartbeat_at = 0.
        self.chicken_backoff_at = None
        self.backoff_reason = None
        self.offline_at = 0.
        self.route = False
        self.recovery_route = False
        self.recovery_command = (0., 0., 0.)
        self.recovery_command_at = self.recovery_status_at = self.scan_at = 0.
        self.recovery_status = {}
        self.mission_wanted = False
        self.mission_at = 0.
        self.scan = None
        self.odom_stamp = 0.
        self.raw_odom_at = 0.
        self.stationary_since = None
        self.speed = float(rospy.get_param('~speed', .05))
        self.turn = float(rospy.get_param('~turn_speed', .30))
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.state = rospy.Publisher('/car_patrol/actuator_state', String,
                                     queue_size=1, latch=True)
        rospy.Subscriber('/car_patrol/gated_cmd_vel', Twist, self.on_command,
                         queue_size=1)
        rospy.Subscriber('/car_patrol/gate', String, self.on_gate, queue_size=1)
        rospy.Subscriber('/car_dashboard/heartbeat', Empty, self.on_heartbeat,
                         queue_size=1)
        rospy.Subscriber(PERMISSION_TOPIC, Empty, self.on_offline_permission,
                         queue_size=1)
        rospy.Subscriber('/car_dashboard/relocalize_cmd', Twist,
                         self.on_recovery_command, queue_size=1)
        rospy.Subscriber('/car_dashboard/relocalize_status', String,
                         self.on_recovery_status, queue_size=1)
        rospy.Subscriber('/scan', LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber('/tarkbot_odom_raw', Odometry, self.on_odom, queue_size=1)
        # 底盘用 use_pose_ekf:=false 启动时 /tarkbot_odom_raw 没有发布者，
        # 只订 raw 会让 odom_fresh 永远 False（actuator_state 里实测
        # odom_fresh:false），门控因此一直 WAIT_SENSOR_DATA 不走车。
        rospy.Subscriber('/odom', Odometry, self.on_odom_fallback, queue_size=1)
        rospy.Subscriber('/car_dashboard/mission_status', String,
                         self.on_mission_status, queue_size=1)
        self.audit_timer = rospy.Timer(rospy.Duration(1.), self.audit)
        self.timer = rospy.Timer(rospy.Duration(.05), self.tick)
        rospy.on_shutdown(self.shutdown)

    def on_command(self, msg):
        with self.lock:
            command = (msg.linear.x, msg.linear.y, msg.angular.z)
            stop_now = self.command != (0., 0., 0.) and command == (0., 0., 0.)
            self.command = command
            self.command_at = clock()
            if stop_now:
                self.pub.publish(Twist())

    def on_gate(self, msg):
        if msg._connection_header.get('callerid') != '/patrol_velocity_gate':
            return
        try:
            status = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.backoff_reason = status.get('reason')
            self.chicken_backoff_at = (clock() if
                self.backoff_reason in ('PASS_CHICKEN_BACKOFF','PASS_LIDAR_BACKOFF') else None)

    def on_heartbeat(self, _):
        with self.lock:
            self.heartbeat_at = clock()

    def on_offline_permission(self, msg):
        if msg._connection_header.get('callerid') == '/dashboard_coverage_mission':
            with self.lock:
                self.offline_at = clock()

    def on_recovery_command(self, msg):
        with self.lock:
            self.recovery_command = (msg.linear.x, msg.linear.y, msg.angular.z)
            self.recovery_command_at = clock()

    def on_recovery_status(self, msg):
        try:
            value = json.loads(msg.data)
            with self.lock:
                self.recovery_status, self.recovery_status_at = value, clock()
        except (TypeError, ValueError):
            pass

    def on_scan(self, msg):
        with self.lock:
            self.scan, self.scan_at = msg, clock()

    def on_odom(self, msg):
        self.raw_odom_at = clock()
        self.apply_odom(msg)

    def on_odom_fallback(self, msg):
        if clock() - self.raw_odom_at <= .5:
            return
        self.apply_odom(msg)

    def apply_odom(self, msg):
        stamp = msg.header.stamp.to_sec()
        if stamp <= 0 or not -.2 <= rospy.Time.now().to_sec() - stamp <= .5:
            return
        twist = msg.twist.twist
        still = (math.hypot(twist.linear.x, twist.linear.y) <= .01 and
                 abs(twist.angular.z) <= .03)
        with self.lock:
            if stamp <= self.odom_stamp:
                return
            if not still:
                self.stationary_since = None
            elif self.stationary_since is None or stamp - self.odom_stamp > .5:
                self.stationary_since = stamp
            self.odom_stamp = stamp

    def on_mission_status(self, msg):
        try:
            value = json.loads(msg.data)
            with self.lock:
                self.mission_wanted = bool(value.get('wanted'))
                self.mission_at = clock()
        except (TypeError, ValueError):
            pass

    def audit(self, _):
        try:
            pubs, subs, _ = rosgraph.Master(rospy.get_name()).getSystemState()
            pubs, subs = dict(pubs), dict(subs)
            navigation = pubs.get('/car_patrol/nav_cmd_vel', [])
            gate = pubs.get('/car_patrol/gated_cmd_vel', [])
            speed_publishers = pubs.get('/cmd_vel', [])
            ready = (navigation == ['/dashboard_point_navigator'] and
                     gate == ['/patrol_velocity_gate'] and
                     speed_publishers == [rospy.get_name()] and
                     '/tarkbot_robot' in subs.get('/cmd_vel', []))
            recovery_ready = (
                pubs.get('/car_dashboard/relocalize_cmd', []) ==
                ['/dashboard_relocalizer'] and
                pubs.get('/car_dashboard/relocalize_status', []) ==
                ['/dashboard_relocalizer'])
        except Exception:
            ready = False
            recovery_ready = False
        with self.lock:
            self.route, self.audit_at = ready, clock()
            self.recovery_route = recovery_ready

    def tick(self, _):
        with self.lock:
            now = clock()
            offline_at = self.offline_at
            offline = fresh(offline_at, now, LOCAL_LEASE)
            out, reason = guarded_decision(
                self.command, self.command_at, now, self.route, self.audit_at,
                self.heartbeat_at, self.speed, self.turn, offline_at,
                getattr(self, 'chicken_backoff_at', None),
                getattr(self, 'backoff_reason', None))
            if self.recovery_status.get('phase') == 'TURNING' and \
                    now-self.recovery_status_at <= .35:
                out = (0., 0., 0.)
                if offline or reason == 'STOP_PC_HEARTBEAT':
                    reason = 'LOCALIZATION_ROTATION_UNSAFE' if offline else reason
                elif self.mission_wanted or now-self.mission_at > .5 or \
                        not self.route or not self.recovery_route or \
                        now-self.audit_at > 1.6:
                    reason = 'LOCALIZATION_ROTATION_UNSAFE'
                elif self.scan is None or now-self.scan_at > .35 or \
                        not -.2 <= (rospy.Time.now()-self.scan.header.stamp).to_sec() <= .5:
                    reason = 'SENSOR_STALE'
                else:
                    clear, detail = scan_clear_for_spin(
                        self.scan.ranges, self.scan.angle_min,
                        self.scan.angle_increment, self.scan.range_min,
                        self.scan.range_max)
                    requested = self.recovery_command
                    if not clear:
                        reason = 'LOCALIZATION_ROTATION_UNSAFE: ' + detail
                    elif now-self.recovery_command_at > .2 or \
                            abs(requested[0]) > .001 or abs(requested[1]) > .001 or \
                            not 0 < requested[2] <= .20:
                        reason = 'LOCALIZATION_ROTATION_UNSAFE: command'
                    else:
                        out = (0., 0., requested[2])
                        reason = 'LOCALIZATION_RECOVERING'
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = out
            self.pub.publish(msg)
            odom_fresh = self.odom_stamp > 0 and \
                -.2 <= rospy.Time.now().to_sec() - self.odom_stamp <= .5
            stationary = (out == (0., 0., 0.) and odom_fresh and
                          self.stationary_since is not None and
                          self.odom_stamp - self.stationary_since >= .3)
            self.state.publish(String(json.dumps(dict(
                route_ready=self.route and now-self.audit_at <= 1.6,
                network_ok=fresh(self.heartbeat_at, now, HEARTBEAT_LEASE),
                offline=offline,
                reason=reason, output=out, stationary=stationary,
                odom_fresh=odom_fresh))))

    def shutdown(self):
        for _ in range(10):
            self.pub.publish(Twist())
            time.sleep(.03)


if __name__ == '__main__':
    rospy.init_node('dashboard_watchdog')
    DashboardWatchdog()
    rospy.spin()
