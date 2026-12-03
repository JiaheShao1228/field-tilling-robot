#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Fixed occupancy map A* and temporary route-obstacle decisions.

This module is independent of the previous static navigator and never edits
the saved occupancy map. ROS transport and motor gating live elsewhere.
"""
from __future__ import division
import heapq
import math

import numpy as np
from coverage_core import connected as component
from coverage_core import inside_polygon


BODY_HALF_LENGTH = .130
BODY_HALF_WIDTH = .119
COVERAGE_GOAL_OFFSET = 3.
COVERAGE_REJOIN_RESULT = 'COVERAGE_REJOIN'
STOP_FROM_FRONT = .30
WAIT_SECONDS = 10.
GRID_MOVES = tuple((dy, dx, math.hypot(dx, dy)) for dy, dx in
                   ((0, 1), (0, -1), (1, 0), (-1, 0),
                    (1, 1), (1, -1), (-1, 1), (-1, -1)))


def wrap(value):
    return (value+math.pi) % (2*math.pi)-math.pi


def inflate(blocked, cells):
    """Inflate an occupancy grid by a circular radius in cells."""
    radius = int(math.ceil(cells))
    result = np.zeros(blocked.shape, dtype=bool)
    height, width = blocked.shape
    for dy in range(-radius, radius+1):
        for dx in range(-radius, radius+1):
            if dx*dx+dy*dy > cells*cells:
                continue
            sy0, sy1 = max(0, -dy), min(height, height-dy)
            sx0, sx1 = max(0, -dx), min(width, width-dx)
            result[sy0+dy:sy1+dy, sx0+dx:sx1+dx] |= \
                blocked[sy0:sy1, sx0:sx1]
    return result


class FixedGrid(object):
    def __init__(self, occupancy, resolution, origin, clearance=.055,
                 region_polygon=None):
        self.values = np.asarray(occupancy)
        self.resolution = float(resolution)
        self.origin = tuple(origin)
        if self.values.ndim != 2 or self.resolution <= 0:
            raise ValueError('invalid occupancy grid')
        self.free = (self.values >= 0) & (self.values <= 20)
        self.snap_radius = .60
        self.planned_goal = None
        if region_polygon:
            rows, cols = np.indices(self.values.shape)
            ox, oy, yaw = self.origin
            lx = (cols+.5)*self.resolution
            ly = (rows+.5)*self.resolution
            wx = ox+math.cos(yaw)*lx-math.sin(yaw)*ly
            wy = oy+math.sin(yaw)*lx+math.cos(yaw)*ly
            self.free &= inside_polygon(wx, wy, region_polygon)
        self.near_wall = inflate(~self.free, .10/self.resolution)
        body_radius = math.hypot(BODY_HALF_LENGTH+clearance,
                                 BODY_HALF_WIDTH+clearance)
        self.static_safe = ~inflate(~self.free,
                                    (body_radius+self.resolution*.71)/self.resolution)
        # A robot must also stay fully inside the known grid near its edges.
        rim = int(math.ceil(body_radius/self.resolution))+1
        self.static_safe[:rim, :] = False
        self.static_safe[-rim:, :] = False
        self.static_safe[:, :rim] = False
        self.static_safe[:, -rim:] = False

    def cell(self, xy):
        x, y = xy[:2]
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        return (int(math.floor((-s*(x-ox)+c*(y-oy))/self.resolution)),
                int(math.floor((c*(x-ox)+s*(y-oy))/self.resolution)))

    def nearest_safe(self, cell, safe, radius=None, allowed=None):
        """Nearest static-safe cell within ``radius`` metres, or None.

        AMCL may place the robot centre one or two 5 cm cells inside a mapped
        wall, so a strict start/goal check would refuse every plan. Snapping
        keeps that small offset local; the lidar gate still guards real motion.
        ``allowed`` limits candidates to a reachable component, so a goal
        hidden behind a wall is never snapped to the far side.
        """
        radius = self.snap_radius if radius is None else radius
        limit = int(math.ceil(radius/self.resolution))
        y0, x0 = cell
        best = None
        for dy in range(-limit, limit+1):
            y = y0+dy
            if not 0 <= y < safe.shape[0]:
                continue
            for dx in range(-limit, limit+1):
                x = x0+dx
                if not 0 <= x < safe.shape[1] or not safe[y, x]:
                    continue
                if allowed is not None and not allowed[y, x]:
                    continue
                distance = math.hypot(dy, dx)*self.resolution
                if distance <= radius and (best is None or distance < best[1]):
                    best = ((y, x), distance)
        return None if best is None else best[0]

    def world(self, cell):
        row, col = cell
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        x, y = (col+.5)*self.resolution, (row+.5)*self.resolution
        return (ox+c*x-s*y, oy+s*x+c*y)

    def inside(self, cell):
        return (0 <= cell[0] < self.free.shape[0] and
                0 <= cell[1] < self.free.shape[1])

    def dynamic(self, world_points):
        """Keep measured objects in known free space, away from mapped walls."""
        result = []
        seen = set()
        for value in world_points:
            if len(value) < 2 or not np.isfinite(value[:2]).all():
                continue
            cell = self.cell(value)
            if not self.inside(cell) or not self.free[cell] or self.near_wall[cell]:
                continue
            if cell not in seen:
                seen.add(cell)
                result.append((float(value[0]), float(value[1])))
        return result

    def safe_with(self, dynamic_points):
        obstacles = set()
        for point in dynamic_points:
            cell = self.cell(point)
            if self.inside(cell):
                obstacles.add(cell)
        safe = self.static_safe.copy()
        if not obstacles:
            return safe
        rows, cols = zip(*obstacles)
        padding = .22 / self.resolution
        radius = int(math.ceil(padding))
        height, width = safe.shape
        top, bottom = max(0, min(rows) - radius), min(height, max(rows) + radius + 1)
        left, right = max(0, min(cols) - radius), min(width, max(cols) + radius + 1)
        temporary = np.zeros((bottom - top, right - left), dtype=bool)
        temporary[np.asarray(rows) - top, np.asarray(cols) - left] = True
        # With the radius included on all sides, no inflated cells lie outside this crop.
        safe[top:bottom, left:right] &= ~inflate(temporary, padding)
        return safe

    def plan(self, start, goal, dynamic_points=(), exact_goal=False,
             strict_endpoints=False, first_step_free=None):
        self.planned_goal = None
        safe = self.safe_with(dynamic_points)
        first, last = self.cell(start), self.cell(goal)
        if not self.inside(first) or not self.inside(last):
            return [], 'OUTSIDE_MAP'
        snapped_start = False
        padded_start = False
        if not safe[first]:
            if strict_endpoints:
                # A checked swept departure may leave temporary padding.
                # The real position still has to satisfy the fixed map.
                if first_step_free is None or not self.static_safe[first] or first == last:
                    return [], 'START_OCCUPIED'
                padded_start = True
            else:
                snapped = self.nearest_safe(first, safe)
                if snapped is None:
                    return [], 'START_OCCUPIED'
                first, snapped_start = snapped, True
        if not safe[last]:
            if strict_endpoints:
                return [], 'GOAL_OCCUPIED'
            # 终点格净空不足时先吸附到最近安全格再规划路径；
            # 若 exact_goal=True（回起点），最终会再把真实坐标接回路径末尾，
            # 不会把终点改到吸附点上。
            reachable = component(safe, first)
            snapped = self.nearest_safe(last, safe, allowed=reachable)
            if snapped is None:
                return [], 'GOAL_OCCUPIED'
            last = snapped
        self.planned_goal = ((float(goal[0]), float(goal[1])) if exact_goal
                             else self.world(last))
        queue = [(0., first)]
        cost = {first: 0.}
        parent = {}
        done = set()
        height, width = safe.shape
        goal_row, goal_col = last
        while queue:
            _, current = heapq.heappop(queue)
            if current in done:
                continue
            done.add(current)
            if current == last:
                cells = [current]
                while current in parent:
                    current = parent[current]
                    cells.append(current)
                cells.reverse()
                path = [self.world(cell) for cell in cells]
                if snapped_start:
                    # 从真实车位先连到最近的安全格，避免路径从墙里跳出来。
                    path.insert(0, (float(start[0]), float(start[1])))
                elif padded_start:
                    path[0] = (float(start[0]), float(start[1]))
                if exact_goal:
                    # 精确终点：把真实目标坐标（不是格子中心）接到路径末尾。
                    end = (float(goal[0]), float(goal[1]))
                    if path[-1] != end:
                        path.append(end)
                return path, 'PLANNED'
            corners = self.static_safe if padded_start and current == first else safe
            row, col = current
            current_cost = cost[current]
            for dy, dx, step_cost in GRID_MOVES:
                next_row, next_col = row + dy, col + dx
                if not (0 <= next_row < height and 0 <= next_col < width
                        and safe[next_row, next_col]):
                    continue
                if dy and dx and (not corners[row, next_col] or not corners[next_row, col]):
                    continue
                nxt = (next_row, next_col)
                if current == first and first_step_free is not None and \
                        not first_step_free(self.world(nxt)):
                    continue
                new_cost = current_cost + step_cost
                if new_cost >= cost.get(nxt, float('inf')):
                    continue
                cost[nxt] = new_cost
                parent[nxt] = current
                heuristic = math.hypot(next_row - goal_row, next_col - goal_col)
                heapq.heappush(queue, (new_cost+heuristic, nxt))
        return [], 'NO_SAFE_ROUTE'


def route_obstacles(path, pose, dynamic_points, corridor=.21):
    """Only measured points in the remaining swept route get red markers."""
    if not path or len(path) < 2 or not dynamic_points:
        return [], None
    points = np.asarray(dynamic_points, dtype=float).reshape((-1, 2))
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    rel = points - np.asarray([x, y])
    ahead = c*rel[:, 0]+s*rel[:, 1]
    across = -s*rel[:, 0]+c*rel[:, 1]
    # 侧面和车尾的点不参与路径投影。
    lane = (ahead > 0.) & (np.abs(across) <= BODY_HALF_WIDTH+.03)
    if not np.any(lane):
        return [], None
    points, ahead = points[lane], ahead[lane]
    vertices = np.asarray(path, dtype=float).reshape((-1, 2))
    position = np.asarray([x, y], dtype=float)
    nearest = int(np.argmin(np.linalg.norm(vertices-position, axis=1)))
    vertices = vertices[max(0, nearest-1):]
    if len(vertices) < 2:
        return [], None
    starts, ends = vertices[:-1], vertices[1:]
    delta = ends-starts
    lengths = np.maximum(np.sum(delta*delta, axis=1), 1e-12)
    progress = np.clip(np.sum((points[:, None, :]-starts[None, :, :]) *
                              delta[None, :, :], axis=2)/lengths[None, :], 0, 1)
    projection = starts[None, :, :]+progress[:, :, None]*delta[None, :, :]
    distance = np.min(np.linalg.norm(points[:, None, :]-projection, axis=2), axis=1)
    on_path = distance <= corridor
    if not np.any(on_path):
        return [], None
    selected = points[on_path]
    # 从车头前缘算起；负数表示已经贴进车身。
    gap = ahead[on_path]-BODY_HALF_LENGTH
    return [tuple(point) for point in selected[:80]], float(np.min(gap))


class ObstacleClock(object):
    """Track blockage until consecutive clear observations confirm release."""

    def __init__(self, clear_seconds=1.5, wait=None):
        # wait 参数仅为兼容旧调用保留，不再用于触发绕行
        self.clear_seconds = float(clear_seconds)
        self.blocked_since = None
        self.clear_since = None

    def reset(self):
        self.blocked_since = None
        self.clear_since = None

    @property
    def expired(self):
        # 兼容旧代码里读取 expired 的地方：只等不绕后永不因超时绕行
        return False

    def update(self, near_route_obstacle, now, preserve_elapsed=False):
        if near_route_obstacle:
            if self.blocked_since is None:
                self.blocked_since = now
            elif self.clear_since is not None and not preserve_elapsed:
                unconfirmed = now - self.clear_since
                if unconfirmed >= self.clear_seconds:
                    self.blocked_since = now
                else:
                    # 短暂漏检不算挡路时间，也不抹掉之前的确认时间。
                    self.blocked_since += unconfirmed
            self.clear_since = None
            return 'WAIT', self.clear_seconds
        # 没有检测过路线障碍，就不需要等待“清障”；起步时应立即放行。
        if self.blocked_since is None:
            return 'CLEAR', 0.
        if self.clear_since is None:
            self.clear_since = now
        if now - self.clear_since >= self.clear_seconds:
            self.reset()
            return 'CLEAR', 0.
        return 'WAIT_CLEAR', max(0., self.clear_seconds - (now - self.clear_since))


def limit_step(previous, target, dt, accel=.30, alpha=1.5):
    """Limit one velocity command's change per tick (m/s per s, rad/s per s).

    Speeding up from 5 cm/s to 12 cm/s in one tick makes the wheels slip and
    the odometry drift; a 0.30 m/s^2 ramp takes ~0.4 s and keeps AMCL happy.
    """
    vx, wz = previous
    linear, angular = target
    step_v = max(0., accel) * max(0., dt)
    step_w = max(0., alpha) * max(0., dt)
    linear = min(max(linear, vx - step_v), vx + step_v)
    angular = min(max(angular, wz - step_w), wz + step_w)
    return linear, angular
