#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Test L1 score vs increasing xy search window around the rough point."""
import math
import sys
import time

import numpy as np
import rospy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid

sys.path.insert(0, '/home/xtark/car_patrol/scripts')
from yaw_refine_core import MapGrid, scan_to_points, refine, refine_confidence

rospy.init_node('window_test', anonymous=True)
box = {'map': None, 'scan': None}


def on_map(m):
    box['map'] = m


def on_scan(m):
    box['scan'] = m


rospy.Subscriber('/map', OccupancyGrid, on_map, queue_size=1)
rospy.Subscriber('/scan', LaserScan, on_scan, queue_size=1)
time.sleep(3)
m, s = box['map'], box['scan']
q = m.info.origin.orientation
yaw0 = 2 * math.atan2(q.z, q.w)
arr = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
grid = MapGrid(arr, m.info.resolution, (m.info.origin.position.x,
                                        m.info.origin.position.y, yaw0))
pts = scan_to_points(s.ranges, s.angle_min, s.angle_increment,
                     s.range_min, s.range_max, stride=2)
rough = [-1.403, -6.041, 1.2217304763960306]
print('WINDOW rough=%s pts=%d' % ([round(v,3) for v in rough], len(pts)))
for win in (0.10, 0.30, 0.60, 1.00):
    t0 = time.time()
    r = refine(grid, pts, rough, yaw_window=math.radians(30),
               xy_window=win, xy_step=0.03)
    ok, reason = refine_confidence(r)
    p = r['best_pose']
    print('WINDOW win=%.2f score=%.4f used=%d ok=%s/%s pose=(%.3f,%.3f,%.1fdeg) t=%.1fs' % (
        win, r['score'], r['used'], ok, reason,
        p[0], p[1], math.degrees(p[2]), time.time()-t0))
