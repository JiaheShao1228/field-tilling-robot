#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Shadow L1: replicate calibrator L1 with real map+scan, print why it stalls."""
import json
import math
import sys
import time
import traceback

import numpy as np
import rospy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid

sys.path.insert(0, '/home/xtark/car_patrol/scripts')
from yaw_refine_core import MapGrid, scan_to_points, refine, refine_confidence

rospy.init_node('shadow_l1', anonymous=True)
box = {'map': None, 'scan': None}


def on_map(m):
    box['map'] = m


def on_scan(m):
    box['scan'] = m


rospy.Subscriber('/map', OccupancyGrid, on_map, queue_size=1)
rospy.Subscriber('/scan', LaserScan, on_scan, queue_size=1)
time.sleep(3)

m = box['map']
s = box['scan']
print('SHADOW rx map=%s scan=%s' % (m is not None, s is not None))
if m is None or s is None:
    print('SHADOW_ABORT missing data')
    sys.exit(0)

# build grid exactly like calibrator.on_map
try:
    q = m.info.origin.orientation
    yaw = 2 * math.atan2(q.z, q.w)
    arr = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
    t0 = time.time()
    grid = MapGrid(arr, m.info.resolution,
                   (m.info.origin.position.x, m.info.origin.position.y, yaw))
    print('SHADOW grid OK size=%dx%d build=%.2fs occ=%d' % (
        m.info.height, m.info.width, time.time() - t0,
        int(np.sum(grid.occupied))))
except Exception:
    print('SHADOW grid FAIL')
    traceback.print_exc()
    sys.exit(0)

rough = [-1.403, -6.041, 1.2217304763960306]
try:
    pts = scan_to_points(s.ranges, s.angle_min, s.angle_increment,
                         s.range_min, s.range_max, stride=2)
    print('SHADOW points=%d' % len(pts))
    t0 = time.time()
    result = refine(grid, pts, rough, yaw_window=math.radians(30))
    print('SHADOW refine=%.2fs score=%.4f used=%d pose=%s' % (
        time.time() - t0, result['score'], result['used'],
        [round(v, 3) for v in result['best_pose']]))
    ok, reason = refine_confidence(result)
    print('SHADOW confidence ok=%s reason=%s' % (ok, reason))
except Exception:
    print('SHADOW refine FAIL')
    traceback.print_exc()
