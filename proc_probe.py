#!/usr/bin/python
# -*- coding: utf-8 -*-
"""List roslaunch / dashboard processes via /proc (no shell pipes)."""
import os

for pid in sorted(os.listdir('/proc')):
    if not pid.isdigit():
        continue
    try:
        cmd = open('/proc/%s/cmdline' % pid, 'rb').read().replace('\x00', ' ').strip()
    except Exception:
        continue
    low = cmd.lower()
    if 'roslaunch' in low or 'dashboard_point.launch' in low or \
       'yaw_calibrat' in low:
        print('%s %s' % (pid, cmd[:200]))
