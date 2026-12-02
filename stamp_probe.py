#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Sample scan stamp delta repeatedly to confirm L1 freshness root cause."""
import time
import rospy
from sensor_msgs.msg import LaserScan

rospy.init_node('stamp_sample', anonymous=True)
box = {'msg': None}


def cb(m):
    box['msg'] = m


rospy.Subscriber('/scan', LaserScan, cb, queue_size=1)
time.sleep(1)
deltas = []
for i in range(12):
    time.sleep(0.4)
    m = box['msg']
    if m is not None:
        deltas.append((rospy.Time.now() - m.header.stamp).to_sec())
print('STAMP_SAMPLE deltas=' + ','.join('%.3f' % d for d in deltas))
print('STAMP_SAMPLE min=%.3f max=%.3f over_0.6=%d/%d' % (
    min(deltas) if deltas else -1, max(deltas) if deltas else -1,
    sum(1 for d in deltas if d > 0.6), len(deltas)))
