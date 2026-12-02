#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Compute scan stamp delta INSIDE the callback (authoritative)."""
import time
import rospy
from sensor_msgs.msg import LaserScan

rospy.init_node('stamp_live', anonymous=True)
deltas = []


def cb(m):
    d = (rospy.Time.now() - m.header.stamp).to_sec()
    deltas.append(d)


rospy.Subscriber('/scan', LaserScan, cb, queue_size=1)
time.sleep(6)
if deltas:
    over = [d for d in deltas if not (-0.2 <= d <= 0.6)]
    print('STAMP_LIVE n=%d min=%.3f max=%.3f mean=%.3f over_0.6=%d' % (
        len(deltas), min(deltas), max(deltas),
        sum(deltas) / len(deltas), len(over)))
    print('STAMP_LIVE last20=' + ','.join('%.2f' % d for d in deltas[-20:]))
else:
    print('STAMP_LIVE no scan')
