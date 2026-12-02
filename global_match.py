#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Global scan match over whole map to find where the robot really is."""
import math
import sys
import time

import numpy as np
import rospy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid

sys.path.insert(0, '/home/xtark/car_patrol/scripts')
from yaw_refine_core import MapGrid, scan_to_points, score_pose

rospy.init_node('global_match', anonymous=True)
box = {'map': None, 'scan': None}


def on_map(m):
    box['map'] = m


def on_scan(m):
    box['scan'] = m


rospy.Subscriber('/map', OccupancyGrid, on_map, queue_size=1)
rospy.Subscriber('/scan', LaserScan, on_scan, queue_size=1)
time.sleep(3)
m, s = box['map'], box['scan']
if m is None or s is None:
    print('GLOBAL no data')
    sys.exit(0)

q = m.info.origin.orientation
yaw0 = 2 * math.atan2(q.z, q.w)
arr = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
grid = MapGrid(arr, m.info.resolution,
               (m.info.origin.position.x, m.info.origin.position.y, yaw0))
pts = scan_to_points(s.ranges, s.angle_min, s.angle_increment,
                     s.range_min, s.range_max, stride=3)
print('GLOBAL map=%.1fx%.1fm origin=(%.2f,%.2f) pts=%d' % (
    m.info.width*m.info.resolution, m.info.height*m.info.resolution,
    m.info.origin.position.x, m.info.origin.position.y, len(pts)))

# 全地图 0.3m 网格 + 15 度朝向粗搜，找最高分；保留 top5 看区分度
cell_step = max(1, int(0.3/m.info.resolution))
ox, oy = m.info.origin.position.x, m.info.origin.position.y
tops = []
yaws = [-math.pi + k*math.radians(15) for k in range(24)]
for gx in range(0, m.info.width, cell_step):
    for gy in range(0, m.info.height, cell_step):
        if grid.occupied[gy, gx]:
            continue
        wx = ox + gx*m.info.resolution
        wy = oy + gy*m.info.resolution
        local_best = (-1, 0)
        for yaw in yaws:
            sc, used = score_pose(grid, pts, (wx, wy, yaw), trim=0.2)
            if sc > local_best[0]:
                local_best = (sc, yaw)
        tops.append((local_best[0], round(wx,2), round(wy,2),
                     round(math.degrees(local_best[1]),1)))
tops.sort(reverse=True)
print('GLOBAL top5=' + str(tops[:5]))
