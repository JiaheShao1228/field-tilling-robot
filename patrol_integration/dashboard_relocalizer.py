#!/usr/bin/python
# -*- coding: utf-8 -*-
"""At most one guarded, segmented turn to help AMCL recover."""
from __future__ import division
import json
import math
import threading
import time

import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String

from recovery_safety import scan_clear_for_spin, wrapped_delta

clock = getattr(time, 'monotonic', time.time)
HEARTBEAT_LEASE = .65
SCAN_LEASE = .35
ODOM_LEASE = .4
TURN_SPEED = .20
TURN_LIMIT = 2*math.pi
SEGMENT = math.pi/4


class Relocalizer(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.phase = 'IDLE'
        self.code = 'READY'
        self.detail = 'No localization turn requested'
        self.request_at = self.heartbeat_at = self.scan_at = 0.
        self.odom_at = self.amcl_at = self.gate_at = 0.
        self.mission_at = 0.
        self.scan = None
        self.odom_yaw = self.previous_yaw = None
        self.odom_stamp = rospy.Time(0)
        self.progress = 0.
        self.segment_end = SEGMENT
        self.settle_until = 0.
        self.good_since = 0.
        self.last_progress_at = 0.
        self.amcl = None
        self.gate = {}
        self.mission_wanted = False
        self.cmd_pub = rospy.Publisher('/car_dashboard/relocalize_cmd', Twist,
                                       queue_size=1)
        self.status_pub = rospy.Publisher('/car_dashboard/relocalize_status',
                                          String, queue_size=1, latch=True)
        rospy.Subscriber('/car_dashboard/relocalize_request', String,
                         self.on_request, queue_size=1)
        rospy.Subscriber('/car_dashboard/pause', Empty, self.on_cancel,
                         queue_size=1)
        rospy.Subscriber('/car_dashboard/heartbeat', Empty, self.on_heartbeat,
                         queue_size=1)
        rospy.Subscriber('/scan', LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber('/odom', Odometry, self.on_odom, queue_size=1)
        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped,
                         self.on_amcl, queue_size=1)
        rospy.Subscriber('/car_patrol/gate', String, self.on_gate,
                         queue_size=1)
        rospy.Subscriber('/car_dashboard/mission_status', String,
                         self.on_mission, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(.1), self.tick)
        rospy.on_shutdown(self.shutdown)
        self.status()

    def status(self):
        self.status_pub.publish(String(json.dumps(dict(
            phase=self.phase, code=self.code, detail=self.detail,
            turned_degrees=round(math.degrees(self.progress), 1),
            active=self.phase in ('WAIT_READY', 'TURNING', 'SETTLING')))))

    def fail(self, code, detail):
        self.phase = 'FAILED'
        self.code = code
        self.detail = detail
        self.cmd_pub.publish(Twist())
        self.status()

    def on_request(self, msg):
        try:
            request = json.loads(msg.data)
        except (TypeError, ValueError):
            request = {}
        with self.lock:
            if self.phase in ('WAIT_READY', 'TURNING', 'SETTLING'):
                return
            if request.get('floor_clear') is not True:
                self.fail('LOCALIZATION_ROTATION_UNSAFE',
                          'Operator has not confirmed that the floor is clear')
                return
            self.request_at = clock()
            self.phase = 'WAIT_READY'
            self.code = 'LOCALIZATION_RECOVERING'
            self.detail = 'Checking scan, odometry and stopped mission'
            self.progress = 0.
            self.previous_yaw = None
            self.segment_end = SEGMENT
            self.good_since = 0.
            self.last_progress_at = self.request_at
            self.status()

    def on_cancel(self, _):
        with self.lock:
            if self.phase in ('WAIT_READY', 'TURNING', 'SETTLING'):
                self.fail('USER_PAUSED', 'Localization turn cancelled by user')

    def on_heartbeat(self, _):
        with self.lock:
            self.heartbeat_at = clock()

    def on_scan(self, msg):
        with self.lock:
            self.scan, self.scan_at = msg, clock()

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),
                         1-2*(q.y*q.y+q.z*q.z))
        with self.lock:
            self.odom_yaw, self.odom_at = yaw, clock()
            self.odom_stamp = msg.header.stamp

    def on_amcl(self, msg):
        with self.lock:
            self.amcl, self.amcl_at = msg, clock()

    def on_gate(self, msg):
        try:
            value = json.loads(msg.data)
            with self.lock:
                self.gate, self.gate_at = value, clock()
        except (TypeError, ValueError):
            pass

    def on_mission(self, msg):
        try:
            value = json.loads(msg.data)
            with self.lock:
                self.mission_wanted = bool(value.get('wanted'))
                self.mission_at = clock()
        except (TypeError, ValueError):
            pass

    def localization_good(self, now):
        if self.amcl is None or now-self.amcl_at > 2. or \
                not -.2 <= (rospy.Time.now()-self.amcl.header.stamp).to_sec() <= 1.5 or \
                not self.gate.get('healthy') or now-self.gate_at > .8 or \
                self.gate.get('map_state') not in ('READY', 'READY_STALE'):
            return False
        covariance = self.amcl.pose.covariance
        return (max(covariance[0], covariance[7]) <= .20**2 and
                covariance[35] <= .35**2)

    def tick(self, _):
        with self.lock:
            now = clock()
            command = Twist()
            if self.phase not in ('WAIT_READY', 'TURNING', 'SETTLING'):
                self.cmd_pub.publish(command)
                return
            if now-self.heartbeat_at > HEARTBEAT_LEASE:
                self.fail('NETWORK_LOST', 'PC heartbeat lost during localization turn')
                return
            if now-self.mission_at > .5:
                self.fail('SENSOR_STALE', 'Mission stop state is not fresh')
                return
            if self.mission_wanted:
                if now-self.request_at > 2.:
                    self.fail('LOCALIZATION_ROTATION_UNSAFE',
                              'Navigation goal has not stopped')
                self.cmd_pub.publish(command)
                return
            if self.scan is None or now-self.scan_at > SCAN_LEASE or \
                    not -.2 <= (rospy.Time.now()-self.scan.header.stamp).to_sec() <= .5 or \
                    self.odom_yaw is None or now-self.odom_at > ODOM_LEASE or \
                    not -.2 <= (rospy.Time.now()-self.odom_stamp).to_sec() <= .5:
                self.fail('SENSOR_STALE', 'Scan or odometry is not fresh')
                return
            clear, reason = scan_clear_for_spin(
                self.scan.ranges, self.scan.angle_min,
                self.scan.angle_increment, self.scan.range_min,
                self.scan.range_max)
            if not clear:
                self.fail('LOCALIZATION_ROTATION_UNSAFE', reason)
                return
            if self.previous_yaw is None:
                self.previous_yaw = self.odom_yaw
            else:
                delta = wrapped_delta(self.odom_yaw, self.previous_yaw)
                self.previous_yaw = self.odom_yaw
                if delta < -.04:
                    self.fail('LOCALIZATION_RECOVERY_FAILED',
                              'Odometry rotated in the wrong direction')
                    return
                if delta > 0:
                    self.progress += delta
                    self.last_progress_at = now
            if self.localization_good(now):
                if not self.good_since:
                    self.good_since = now
                elif now-self.good_since >= 1.5:
                    self.phase = 'SUCCEEDED'
                    self.code = 'LOCALIZATION_RECOVERED'
                    self.detail = 'AMCL and map safety gate are stable'
                    self.cmd_pub.publish(command)
                    self.status()
                    return
            else:
                self.good_since = 0.
            if now-self.request_at > 38. or self.progress >= TURN_LIMIT-.07:
                self.fail('LOCALIZATION_RECOVERY_FAILED',
                          'One turn completed without reliable localization')
                return
            if self.phase == 'WAIT_READY':
                self.phase = 'TURNING'
                self.last_progress_at = now
            if self.phase == 'TURNING':
                if now-self.last_progress_at > 3.:
                    self.fail('LOCALIZATION_RECOVERY_FAILED',
                              'Robot did not rotate as expected')
                    return
                if self.progress >= self.segment_end:
                    self.phase = 'SETTLING'
                    self.settle_until = now+.7
                else:
                    command.angular.z = TURN_SPEED
            elif self.phase == 'SETTLING' and now >= self.settle_until:
                self.segment_end = min(TURN_LIMIT, self.segment_end+SEGMENT)
                self.phase = 'TURNING'
                self.last_progress_at = now
            self.cmd_pub.publish(command)
            self.status()

    def shutdown(self):
        for _ in range(5):
            self.cmd_pub.publish(Twist())
            time.sleep(.03)


if __name__ == '__main__':
    rospy.init_node('dashboard_relocalizer')
    Relocalizer()
    rospy.spin()
