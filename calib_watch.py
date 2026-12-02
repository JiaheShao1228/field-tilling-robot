#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Watch current yaw calibration state flow (read-only, no request)."""
import json
import math
import time

import rospy
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped

rospy.init_node('calib_watch', anonymous=True)
box = {'yaw': None, 'amcl': None}


def ascii_safe(x):
    """转成纯 ascii 字节，彻底避开 Python2 stdout 的编码问题。"""
    try:
        if isinstance(x, unicode):
            return x.encode('ascii', 'replace')
        return str(x)
    except Exception:
        return '?'


def on_yaw(m):
    box['yaw'] = m.data


def on_amcl(m):
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    yaw = math.degrees(2 * math.atan2(q.z, q.w))
    box['amcl'] = (round(p.x, 3), round(p.y, 3), round(yaw, 2))


rospy.Subscriber('/car_dashboard/yaw_calibrate_status', String, on_yaw, queue_size=1)
rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, on_amcl, queue_size=1)

start = time.time()
last = None
while not rospy.is_shutdown() and time.time() - start < 50:
    time.sleep(0.5)
    if box['yaw']:
        try:
            d = json.loads(box['yaw'])
        except Exception:
            continue
        detail = d.get('detail')
        detail_s = ascii_safe(detail)
        sig = (d.get('phase'), detail_s, d.get('confidence'))
        if sig != last:
            last = sig
            res = d.get('result_pose')
            res_s = [round(v, 3) for v in res] if res else None
            line = '[%.1fs] phase=%s conf=%s detail=%s res=%s amcl=%s' % (
                time.time() - start, d.get('phase'), d.get('confidence'),
                detail_s, res_s, box['amcl'])
            print(ascii_safe(line))
        if d.get('phase') in ('DONE', 'FAILED'):
            print('FINAL phase=%s amcl=%s' % (d.get('phase'), box['amcl']))
            break
