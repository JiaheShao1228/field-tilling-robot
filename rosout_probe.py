#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Dump rosout error/warn messages from yaw calibrator."""
import time
import rospy
from rosgraph_msgs.msg import Log

rospy.init_node('rosout_probe', anonymous=True)
hits = []


def cb(m):
    if 'calibrat' in m.name.lower() or 'yaw' in m.name.lower():
        if m.level >= Log.WARN:
            hits.append('%s [%s] %s' % (m.level, m.name, m.msg[:200]))


rospy.Subscriber('/rosout', Log, cb, queue_size=200)
time.sleep(3)
if hits:
    print('ROSOUT_HITS=' + str(len(hits)))
    for h in hits[-30:]:
        print('  ' + h)
else:
    print('ROSOUT_HITS=0 (no yaw/calibrator warn/error in 3s window)')
