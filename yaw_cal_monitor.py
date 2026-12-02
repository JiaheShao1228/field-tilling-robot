#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Read-only monitor: log calibration / relocalizer / gate state transitions.
Never publishes velocity or any command. Runs 180s then exits.
"""
from __future__ import division, print_function
import json
import time
import rospy
from std_msgs.msg import String

rospy.init_node('yaw_cal_monitor', anonymous=True)
state = {'yaw': None, 'reloc': None, 'gate': None,
         'yaw_at': 0.0, 'reloc_at': 0.0, 'gate_at': 0.0}


def mk(cb, key, tkey):
    def handler(msg):
        try:
            state[key] = json.loads(msg.data)
            state[tkey] = time.time()
        except (ValueError, TypeError):
            state[key] = msg.data
    return handler


rospy.Subscriber('/car_dashboard/yaw_calibrate_status', String,
                 mk(None, 'yaw', 'yaw_at'), queue_size=1)
rospy.Subscriber('/car_dashboard/relocalize_status', String,
                 mk(None, 'reloc', 'reloc_at'), queue_size=1)
rospy.Subscriber('/car_patrol/gate', String,
                 mk(None, 'gate', 'gate_at'), queue_size=1)


def safe(s):
    # Python2 stdout 是 ASCII，中文 detail 直接 print 会 UnicodeEncodeError。
    # 统一转成 utf-8 字节串再输出。
    try:
        if isinstance(s, unicode):
            return s.encode('utf-8', 'replace')
        return str(s)
    except Exception:
        return b'<unprintable>'


def brief(v):
    if not isinstance(v, dict):
        return safe(str(v)[:40])
    def f(x, n=28):
        if isinstance(x, unicode):
            return x[:n].encode('utf-8', 'replace')
        try:
            return str(x)[:n]
        except Exception:
            return b'?'
    return (b'phase=%s detail=%s conf=%s turned=%s reason=%s' % (
        f(v.get('phase')), f(v.get('detail')), f(v.get('confidence')),
        f(v.get('turned_degrees')), f(v.get('reason'))))


print('=== yaw calibration monitor start (180s) ===')
start = time.time()
last = 0.0
prev = {}
while not rospy.is_shutdown() and time.time() - start < 180:
    time.sleep(0.3)
    now = time.time()
    # 只在状态变化时打印，避免刷屏
    for key in ('yaw', 'reloc', 'gate'):
        sig = json.dumps(state[key], sort_keys=True) if state[key] else ''
        if sig != prev.get(key):
            prev[key] = sig
            print('[%.1fs] %-6s %s' % (now - start, key.upper(), brief(state[key])))
