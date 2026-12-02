#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Trigger yaw calibration and watch full L1->L2->DONE state flow."""
import json
import math
import sys
import time

import rospy
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped

rospy.init_node('calib_trigger', anonymous=True)

rough = [-1.403, -6.041, 1.2217304763960306]
if len(sys.argv) >= 4:
    rough = [float(sys.argv[1]), float(sys.argv[2]), math.radians(float(sys.argv[3]))]

req_pub = rospy.Publisher('/car_dashboard/yaw_calibrate_request',
                          String, queue_size=1)
box = {'yaw': None, 'amcl': None}


def on_yaw(m):
    box['yaw'] = m.data


def on_amcl(m):
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    yaw = math.degrees(2 * math.atan2(q.z, q.w))
    box['amcl'] = (round(p.x, 3), round(p.y, 3), round(yaw, 2))


rospy.Subscriber('/car_dashboard/yaw_calibrate_status', String, on_yaw, queue_size=1)
rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, on_amcl, queue_size=1)

def safe(x):
    try:
        if isinstance(x, unicode):
            return x.encode('ascii', 'replace')
        return str(x)
    except Exception:
        return '?'


time.sleep(2)
print('TRIGGER rough=%s amcl_before=%s' % (
    [round(v, 3) for v in rough], box['amcl']))
req_pub.publish(String(json.dumps({'rough_pose': rough})))
print('TRIGGER request sent')

start = time.time()
last_phase = None
while not rospy.is_shutdown() and time.time() - start < 60:
    time.sleep(0.5)
    if box['yaw']:
        try:
            d = json.loads(box['yaw'])
        except Exception:
            continue
        phase = d.get('phase')
        detail_s = safe(d.get('detail'))
        sig = (phase, detail_s, d.get('confidence'))
        if sig != last_phase:
            last_phase = sig
            line = '[%.1fs] phase=%s conf=%s detail=%s result=%s amcl=%s' % (
                time.time() - start, phase, d.get('confidence'),
                detail_s,
                [round(v, 3) for v in d['result_pose']] if d.get('result_pose') else None,
                box['amcl'])
            print(safe(line))
        if phase in ('DONE', 'FAILED'):
            print('FINAL phase=%s amcl=%s' % (phase, box['amcl']))
            break
