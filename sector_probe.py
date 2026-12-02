#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Sample sector-clear check 15 times to see if UNOBSERVED is intermittent."""
import sys
import time

import rospy
from sensor_msgs.msg import LaserScan

sys.path.insert(0, '/home/xtark/car_patrol/scripts')
from recovery_safety import scan_clear_for_sector

rospy.init_node('sector_sample', anonymous=True)
box = {'scan': None}


def cb(m):
    box['scan'] = m


rospy.Subscriber('/scan', LaserScan, cb, queue_size=1)
time.sleep(1)
results = []
for i in range(15):
    time.sleep(0.2)
    s = box['scan']
    if s is None:
        continue
    clear, reason = scan_clear_for_sector(
        s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
    results.append('OK' if clear else reason)
from collections import Counter
print('SECTOR_SAMPLE ' + str(dict(Counter(results))))
