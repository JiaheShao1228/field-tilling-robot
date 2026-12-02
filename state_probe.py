#!/usr/bin/python
# -*- coding: utf-8 -*-
"""One-shot probe: dump current value of key latched topics as JSON."""
import json
import math
import time
import rospy
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped

rospy.init_node('state_probe', anonymous=True)
data = {}


def on_str(name):
    def cb(m):
        data[name] = m.data
    return cb


def on_pose(name):
    def cb(m):
        pose = m.pose.pose if hasattr(m.pose, 'pose') else m.pose
        p = pose.position
        q = pose.orientation
        yaw = 2 * math.atan2(q.z, q.w)
        data[name] = {'x': round(p.x, 4), 'y': round(p.y, 4),
                      'yaw_deg': round(math.degrees(yaw), 2)}
    return cb


rospy.Subscriber('/car_dashboard/yaw_calibrate_status', String,
                 on_str('yaw_status'), queue_size=1)
rospy.Subscriber('/car_dashboard/coverage_status', String,
                 on_str('coverage_status'), queue_size=1)
rospy.Subscriber('/car_dashboard/coverage_home', PoseStamped,
                 on_pose('home'), queue_size=1)
rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped,
                 on_pose('amcl'), queue_size=1)

time.sleep(3)
print('PROBE_RESULT=' + json.dumps(data, ensure_ascii=True, sort_keys=True))
