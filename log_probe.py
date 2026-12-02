#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Read master.log + rosout logs for yaw calibrator errors (no shell pipes)."""
import os
import glob

paths = ['/home/xtark/.ros/log/latest/master.log']
paths += glob.glob('/home/xtark/.ros/log/latest/*calibrat*')
paths += glob.glob('/home/xtark/.ros/log/latest/*relocaliz*')

keywords = ('calibrat', 'traceback', 'error', 'exception',
            'refine', 'yaw', 'float', 'nan', 'index')
for p in paths:
    if not os.path.exists(p):
        continue
    print('=== FILE %s ===' % os.path.basename(p))
    try:
        lines = open(p, 'r').read().splitlines()
    except Exception as e:
        print('  READ_FAIL %s' % e)
        continue
    hits = [ln for ln in lines
            if any(k in ln.lower() for k in keywords)]
    if hits:
        for ln in hits[-25:]:
            print('  ' + ln[:220])
    else:
        print('  (no matching lines)')
