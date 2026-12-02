#!/usr/bin/python
"""Board-side guard checks; no motor-speed publisher is started."""
import sys
import threading
import math
import json

import rospy
from sensor_msgs.msg import LaserScan

sys.path.insert(0, '/home/xtark/car_patrol/scripts')
from dashboard_watchdog import guarded_decision
from dashboard_point_mission import PointMission, clock
from recovery_safety import scan_clear_for_spin
from dashboard_relocalizer import Relocalizer


def check():
    command = (.05, 0., .1)
    assert guarded_decision(command, 9.9, 10., True, 9.9, 0., .05, .3)[0] == (0., 0., 0.)
    assert guarded_decision(command, 9.9, 10., True, 9.9, 9.9, .05, .3)[0] == command
    assert guarded_decision(command, 9.9, 10.7, True, 10.6, 9.9, .05, .3)[0] == (0., 0., 0.)
    assert guarded_decision(command, 9.9, 10., False, 9.9, 9.9, .05, .3)[0] == (0., 0., 0.)
    assert guarded_decision((-.03, 0., 0.), 9.9, 10., True, 9.9,
                            9.9, .05, .3) == ((0., 0., 0.),
                                              'STOP_REVERSE_UNVERIFIED')
    class Sink(object):
        def __init__(self):
            self.messages = []
        def publish(self, message):
            self.messages.append(message)
    class Client(object):
        def get_state(self):
            return 1
        def cancel_goal(self):
            pass
    class Position(object):
        x = 1.
        y = 2.
    class Pose(object):
        position = Position()
    class Goal(object):
        pose = Pose()
    mission = PointMission.__new__(PointMission)
    mission.lock = threading.RLock()
    mission.client = Client()
    mission.goal = Goal()
    mission.wanted = True
    mission.sent = True
    mission.gate = {'healthy': True, 'reason': 'PASS'}
    mission.state = 'NAVIGATING'
    mission.manual_pause = False
    mission.completed = False
    mission.mode_pub = Sink()
    mission.status_pub = Sink()
    mission.gate_at = mission.heartbeat_at = clock()
    PointMission.tick(mission, None)
    assert mission.mode_pub.messages[-1].data == 'NAV'
    clear = [1.0]*72
    assert scan_clear_for_spin(clear, -6.2831853, 6.2831853/72,
                               .15, 16.)[0]
    blocked = clear[:]
    blocked[3] = .3
    assert not scan_clear_for_spin(blocked, -6.2831853, 6.2831853/72,
                                   .15, 16.)[0]
    assert not scan_clear_for_spin([float('inf')]*72, -6.2831853,
                                   6.2831853/72, .15, 16.)[0]
    mission.heartbeat_at = clock()-2.
    PointMission.tick(mission, None)
    assert mission.mode_pub.messages[-1].data == 'STOP' and mission.wanted
    mission.heartbeat_at = clock()
    PointMission.tick(mission, None)
    assert mission.mode_pub.messages[-1].data == 'NAV'
    PointMission.on_pause(mission, None)
    assert mission.goal is not None and not mission.wanted and mission.manual_pause
    PointMission.on_resume(mission, None)
    assert mission.goal is not None and mission.wanted and not mission.sent
    assert not mission.manual_pause
    rospy.init_node('dashboard_guard_test', anonymous=True, disable_signals=True)
    recovery = Relocalizer.__new__(Relocalizer)
    recovery.lock = threading.RLock()
    recovery.phase = 'TURNING'
    recovery.code = 'LOCALIZATION_RECOVERING'
    recovery.detail = ''
    recovery.progress = 2*math.pi-.04
    recovery.segment_end = 2*math.pi
    recovery.good_since = 0.
    recovery.last_progress_at = clock()
    recovery.request_at = clock()-5.
    recovery.heartbeat_at = recovery.mission_at = recovery.odom_at = \
        recovery.scan_at = clock()
    recovery.mission_wanted = False
    recovery.odom_yaw = recovery.previous_yaw = 0.
    recovery.odom_stamp = rospy.Time.now()
    recovery.amcl = None
    recovery.gate = {}
    recovery.cmd_pub = Sink()
    recovery.status_pub = Sink()
    recovery.scan = LaserScan()
    recovery.scan.header.stamp = rospy.Time.now()
    recovery.scan.angle_min = -2*math.pi
    recovery.scan.angle_increment = 2*math.pi/72
    recovery.scan.range_min = .15
    recovery.scan.range_max = 16.
    recovery.scan.ranges = [1.0]*72
    Relocalizer.tick(recovery, None)
    assert recovery.phase == 'FAILED'
    assert json.loads(recovery.status_pub.messages[-1].data)['code'] == \
        'LOCALIZATION_RECOVERY_FAILED'
    assert recovery.cmd_pub.messages[-1].angular.z == 0.
    print('dashboard watchdog decisions OK')


if __name__ == '__main__':
    check()
