# -*- coding: utf-8 -*-
"""Select a reachable, body-clear entry point inside a painted scan region."""
from __future__ import division
import math

import numpy as np

from coverage_core import connected
from point_route_core import FixedGrid


def choose_scan_entry(occupancy, resolution, origin, launch_pose, polygon):
    """Return (entry_pose, A* ingress path); never treat glass-visible unknown as free."""
    full = FixedGrid(occupancy, resolution, origin)
    region = FixedGrid(occupancy, resolution, origin, region_polygon=polygon)
    start = full.cell(launch_pose)
    if not full.inside(start):
        raise ValueError('当前车位不在保存地图内')
    if not full.static_safe[start]:
        start = full.nearest_safe(start, full.static_safe)
        if start is None:
            raise ValueError('当前车位附近没有可通行区域')
    if region.static_safe[full.cell(launch_pose)]:
        return tuple(launch_pose), [tuple(launch_pose[:2])]
    reachable = connected(full.static_safe, start)
    candidates = np.argwhere(region.static_safe & reachable)
    if len(candidates) == 0:
        raise ValueError('红圈内没有从当前车位可到达的安全入口')
    distance = np.sum((candidates - np.asarray(full.cell(launch_pose))) ** 2,
                      axis=1)
    cell = tuple(int(v) for v in candidates[int(np.argmin(distance))])
    entry_xy = full.world(cell)
    path, reason = full.plan(launch_pose, entry_xy, exact_goal=True)
    if not path:
        raise ValueError('无法规划到红圈入口：' + reason)
    delta = math.hypot(entry_xy[0] - launch_pose[0],
                       entry_xy[1] - launch_pose[1])
    yaw = (math.atan2(entry_xy[1] - launch_pose[1],
                      entry_xy[0] - launch_pose[0]) if delta > .08
           else launch_pose[2])
    return (entry_xy[0], entry_xy[1], yaw), path
