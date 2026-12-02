#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Read-only A* preview using the installed car_patrol planner and saved map."""
from __future__ import division
import os
import sys

import numpy as np
import yaml

PATROL_SCRIPTS = os.environ.get('CAR_PATROL_SCRIPTS',
                                '/home/xtark/car_patrol/scripts')
if PATROL_SCRIPTS not in sys.path:
    sys.path.insert(0, PATROL_SCRIPTS)

from map_tools import crop_pixels, read_pgm
from map_guard import KnownMap
from static_path_core import StaticRouter


def plan_preview(yaml_path, start, goal):
    with open(yaml_path, 'r') as source:
        meta = yaml.safe_load(source)
    image_path = meta['image']
    if not os.path.isabs(image_path):
        image_path = os.path.join(os.path.dirname(yaml_path), image_path)
    pixels = read_pgm(image_path)
    cropped, meta, _ = crop_pixels(pixels, meta)
    values = cropped.astype(np.float32) / 255.0
    if not meta.get('negate', 0):
        values = 1.0 - values
    occupancy = np.empty(cropped.shape, dtype=np.int8)
    occupancy.fill(-1)
    occupancy[values < float(meta.get('free_thresh', .196))] = 0
    occupancy[values > float(meta.get('occupied_thresh', .65))] = 100
    model = KnownMap(np.flipud(occupancy), float(meta['resolution']), meta['origin'])
    router = StaticRouter(model)
    points = [float(start[0]), float(start[1]), float(goal[0]), float(goal[1])]
    if not np.isfinite(points).all():
        return [], '坐标不是有效数字'
    origin = model.origin
    if abs(origin[2]) > 1e-6:
        return [], '暂不支持旋转地图预览'
    path, state = router.plan((points[0], points[1], 0.0),
                              (points[2], points[3], 0.0), .055, (), [True]*72)
    messages = {
        'PLANNED': '已规划', 'OUTSIDE_MAP': '起点或终点在地图外',
        'START_BUFFER_NO_CHECKED_EXIT': '起点太靠近墙或未知区域',
        'GOAL_BLOCKED': '终点太靠近障碍或未知区域',
        'NO_SAFE_MAP': '地图中没有足够的安全空地',
        'NO_CONNECTED_ROUTE': '两点之间没有连通的安全路线',
    }
    return [[round(x, 3), round(y, 3)] for x, y in path], messages.get(state, state)
