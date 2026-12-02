#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Probe sensor/heartbeat freshness seen by calibrator."""
import json
import time
import rospy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Empty
from geometry_msgs.msg import PoseWithCovarianceStamped

rospy.init_node('sensor_probe', anonymous=True)
seen = {'scan': None, 'map': None, 'hb': None, 'amcl': None}
last = {'scan': 0., 'map': 0., 'hb': 0., 'amcl': 0.}


def mk(k):
    def cb(m):
        seen[k] = True
        last[k] = time.time()
    return cb


rospy.Subscriber('/scan', LaserScan, mk('scan'), queue_size=1)
rospy.Subscriber('/map', OccupancyGrid, mk('map'), queue_size=1)
rospy.Subscriber('/car_dashboard/heartbeat', Empty, mk('hb'), queue_size=1)
rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, mk('amcl'), queue_size=1)

time.sleep(3)
now = time.time()
out = {}
for k in seen:
    out[k] = {'rx': seen[k] is not None,
              'age': round(now - last[k], 2) if last[k] else None}
print('SENSOR_PROBE=' + json.dumps(out, sort_keys=True))
