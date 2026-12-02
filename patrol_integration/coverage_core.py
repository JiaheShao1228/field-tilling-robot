# -*- coding: utf-8 -*-
"""Pure geometry/state logic. Compatible with Python 2.7 (ROS Melodic)."""
from __future__ import division
import math
from collections import deque
import numpy as np


def safe_sigma(value, tolerance=1e-6):
    """协方差对角线转标准差。

    AMCL 偶尔给出微负的协方差（数值噪声），直接 sqrt 会抛 ValueError，
    回调异常会让整个定位/覆盖更新停摆。这里把微负值按 0 处理，
    NaN 和明显负值返回 None，由调用方丢弃该帧。
    """
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    if math.isnan(value) or math.isinf(value):
        return None
    if value < 0.:
        if value < -tolerance:
            return None
        value = 0.
    return math.sqrt(value)


def disk_offsets(radius, resolution):
    n = int(math.ceil(radius / resolution))
    return [(dy, dx) for dy in range(-n, n + 1) for dx in range(-n, n + 1)
            if math.hypot(dx, dy) * resolution <= radius + 1e-9]


def dilate(mask, offsets):
    h, w = mask.shape
    result = np.zeros_like(mask, dtype=bool)
    for dy, dx in offsets:
        y0, y1 = max(0, -dy), min(h, h - dy)
        x0, x1 = max(0, -dx), min(w, w - dx)
        if y0 < y1 and x0 < x1:
            result[y0 + dy:y1 + dy, x0 + dx:x1 + dx] |= mask[y0:y1, x0:x1]
    return result


def connected(mask, seed):
    """4-connected component: do not allow diagonal corner cutting."""
    result = np.zeros_like(mask, dtype=bool)
    y, x = seed
    h, w = mask.shape
    if not (0 <= y < h and 0 <= x < w and mask[y, x]):
        raise ValueError('Robot must start inside the clearance-valid free region')
    result[y, x] = True
    queue = deque([(y, x)])
    while queue:
        y, x = queue.popleft()
        for yy, xx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
            if 0 <= yy < h and 0 <= xx < w and mask[yy, xx] and not result[yy, xx]:
                result[yy, xx] = True
                queue.append((yy, xx))
    return result


def nearest_cell(mask, cell, radius, resolution):
    """Nearest True cell to ``cell`` within ``radius`` metres, or None.

    AMCL can report the robot centre one or two 5 cm cells inside a mapped
    wall, or a few centimetres outside a hand-drawn scan boundary. Snapping
    the statistical seed keeps that small error from blocking the whole scan.
    """
    h, w = mask.shape
    y0, x0 = int(cell[0]), int(cell[1])
    if 0 <= y0 < h and 0 <= x0 < w and mask[y0, x0]:
        return (y0, x0), 0.
    limit = int(math.ceil(radius / resolution))
    best = None
    for dy in range(-limit, limit + 1):
        y = y0 + dy
        if not 0 <= y < h:
            continue
        for dx in range(-limit, limit + 1):
            x = x0 + dx
            if not 0 <= x < w or not mask[y, x]:
                continue
            distance = math.hypot(dy, dx) * resolution
            if distance <= radius and (best is None or distance < best[1]):
                best = ((y, x), distance)
    return best


def inside_polygon(x, y, polygon):
    result = np.zeros_like(x, dtype=bool)
    for i in range(len(polygon)):
        ax, ay = polygon[i - 1]
        bx, by = polygon[i]
        if ay == by:
            continue
        result ^= ((ay > y) != (by > y)) & (x < (bx - ax) * (y - ay) / (by - ay) + ax)
    return result


class CoverageGrid(object):
    def __init__(self, occupancy, resolution, origin, start_xy, clearance=0.23,
                 coverage_radius=0.119, spacing=0.15, polygon=None,
                 near_boundary_start=False, start_snap=0.60):
        self.resolution = float(resolution)
        self.origin = origin  # x, y, yaw; supports rotated occupancy grids
        self.full_shape = occupancy.shape
        self.occupancy = np.asarray(occupancy, dtype=np.int8).copy()
        free = (occupancy >= 0) & (occupancy <= 20)
        if polygon:
            if len(polygon) < 3:
                raise ValueError('boundary_polygon requires at least three vertices')
            yy, xx = np.indices(free.shape)
            wx, wy = self.to_world(yy, xx, offset=False)
            free &= inside_polygon(wx, wy, polygon)
        ys, xs = np.nonzero(free)
        if len(ys) == 0:
            raise ValueError('Map contains no known free space inside the boundary')
        self.y0, self.x0 = int(ys.min()), int(xs.min())
        self.free = free[self.y0:int(ys.max()) + 1, self.x0:int(xs.max()) + 1].copy()
        # Pad with blocked cells: map edges are never treated as open space.
        n = int(math.ceil(clearance / resolution)) + 1
        padded = np.pad(self.free, n, mode='constant', constant_values=False)
        blocked = dilate(~padded, disk_offsets(clearance, resolution))
        safe = ~blocked[n:-n, n:-n]
        actual_seed = self.to_cell(*start_xy)
        # AMCL 可能与手画边界差几厘米（甚至落在墙格里）。先在 start_snap
        # 范围内找最近的自由格作为统计锚点；找不到才报错。
        anchor = actual_seed
        h, w = self.free.shape
        if not (0 <= anchor[0] < h and 0 <= anchor[1] < w and
                self.free[anchor]):
            found = nearest_cell(self.free, actual_seed, start_snap,
                                 self.resolution)
            if found is None:
                raise ValueError(
                    '起点不在扫描边界内，且 %.2f m 内没有可通行格；请重新定位或检查边界'
                    % start_snap)
            anchor, self.start_snap_distance = found
        else:
            self.start_snap_distance = 0.
        self.operating = connected(self.free, anchor)
        seed = anchor
        if near_boundary_start and not safe[seed]:
            yy, xx = np.nonzero(safe & self.operating)
            if not len(yy):
                raise ValueError('No clearance-valid statistics region in this connected free space')
            distances = (yy-seed[0])**2 + (xx-seed[1])**2
            k = int(np.argmin(distances))
            if math.sqrt(float(distances[k]))*resolution > .50:
                raise ValueError('No clearance-valid statistics seed within 0.50 m; verify map/pose')
            seed = (int(yy[k]), int(xx[k]))
        self.reachable = connected(safe, seed)
        # This seed defines the counting component only. It never changes the
        # actual robot pose, odometry, TF or velocity commands.
        self.statistics_seed_xy = self.to_world(*seed)
        # Statistical target-centre clearance is not a runtime keepout fence.
        # TEB may legally take a closer-to-wall route within known free space.
        # Footprint collision avoidance remains with TEB and the laser gate.
        self.cover_offsets = disk_offsets(coverage_radius, resolution)
        # Denominator is floor reachable by the conservative circular body sweep,
        # not all known space and not merely the robot-centre cells.
        self.eligible = dilate(self.reachable, self.cover_offsets) & self.free
        self.visited = np.zeros_like(self.free, dtype=bool)
        self.total = int(self.eligible.sum())
        if self.total == 0:
            raise ValueError('No eligible floor area')
        # One representative per small tile; keep boundary and small components.
        stride = max(1, int(math.floor(spacing / resolution)))
        self.candidates = []
        h, w = self.free.shape
        for row, y in enumerate(range(0, h, stride)):
            columns = list(range(0, w, stride))
            if row % 2:
                columns.reverse()
            for x in columns:
                yy, xx = np.nonzero(self.reachable[y:y + stride, x:x + stride])
                if len(yy):
                    k = int(np.argmin((yy - (stride - 1) / 2.0) ** 2 +
                                      (xx - (stride - 1) / 2.0) ** 2))
                    self.candidates.append((y + int(yy[k]), x + int(xx[k])))

    def to_world(self, y, x, offset=True):
        ox, oy, yaw = self.origin
        if offset:
            y, x = y + self.y0, x + self.x0
        lx, ly = (x + 0.5) * self.resolution, (y + 0.5) * self.resolution
        return (ox + math.cos(yaw) * lx - math.sin(yaw) * ly,
                oy + math.sin(yaw) * lx + math.cos(yaw) * ly)

    def to_cell(self, x, y):
        ox, oy, yaw = self.origin
        dx, dy = x - ox, y - oy
        return (int(math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / self.resolution)) - self.y0,
                int(math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / self.resolution)) - self.x0)

    def contains_operating(self, x, y):
        y, x = self.to_cell(x, y)
        h, w = self.free.shape
        return bool(0 <= y < h and 0 <= x < w and self.operating[y, x])

    def path_within_operating(self, points):
        if not points:
            return False
        for i, point in enumerate(points):
            if not self.contains_operating(*point):
                return False
            if i:
                ax, ay = points[i - 1]
                bx, by = point
                steps = max(1, int(math.ceil(math.hypot(bx - ax, by - ay) / (self.resolution * 0.5))))
                for j in range(1, steps):
                    t = j / steps
                    if not self.contains_operating(ax + t * (bx - ax), ay + t * (by - ay)):
                        return False
        return True

    def mark(self, x, y):
        if not self.contains_operating(x, y):
            return False
        y, x = self.to_cell(x, y)
        h, w = self.free.shape
        for dy, dx in self.cover_offsets:
            yy, xx = y + dy, x + dx
            if 0 <= yy < h and 0 <= xx < w and self.eligible[yy, xx]:
                self.visited[yy, xx] = True
        return True

    @property
    def ratio(self):
        return float((self.visited & self.eligible).sum()) / self.total

    def next_candidate(self, xy, deferred, now):
        """Prefer nearby unvisited tiles; never count failed targets as visited."""
        y, x = self.to_cell(*xy)
        choices = []
        for index, (yy, xx) in enumerate(self.candidates):
            if self.visited[yy, xx] or deferred.get(index, 0) > now:
                continue
            # Mild serpentine ordering breaks distance ties without long jumps.
            score = math.hypot(yy - y, xx - x) + index * 1e-6
            choices.append((score, index, yy, xx))
        if not choices:
            # Fill uncovered boundary slivers using reachable, unvisited centres.
            yy, xx = np.nonzero(self.reachable & ~self.visited)
            if not len(yy):
                return None
            # All tiles temporarily deferred: wait instead of bypassing cooldown.
            if any(t > now for t in deferred.values()):
                return None
            k = int(np.argmin((yy - y) ** 2 + (xx - x) ** 2))
            cell = (int(yy[k]), int(xx[k]))
            self.candidates.append(cell)
            return len(self.candidates) - 1, self.to_world(*cell)
        _, index, yy, xx = min(choices)
        return index, self.to_world(yy, xx)


def swept_collision(points, vx, vy, omega, half_length, half_width,
                    margin, horizon=0.8):
    """Conservative sampled constant-body-velocity footprint check."""
    # The rectangle is expanded by margin plus half-step swept distance.
    points = np.asarray(points, dtype=float)
    if points.size == 0:
        return False
    steps = 12
    step_padding = (math.hypot(vx, vy) + abs(omega) * math.hypot(half_length, half_width)) * horizon / steps
    for i in range(steps + 1):
        t = horizon * i / steps
        theta = omega * t
        if abs(omega) < 1e-6:
            cx, cy = vx * t, vy * t
        else:
            cx = (vx * math.sin(theta) + vy * (math.cos(theta) - 1)) / omega
            cy = (vx * (1 - math.cos(theta)) + vy * math.sin(theta)) / omega
        c, s = math.cos(theta), math.sin(theta)
        dx, dy = points[:, 0] - cx, points[:, 1] - cy
        x, y = c * dx + s * dy, -s * dx + c * dy
        if np.any((np.abs(x) <= half_length + margin + step_padding) &
                  (np.abs(y) <= half_width + margin + step_padding)):
            return True
    return False


def skip_span(route, index, protect_last=True):
    """How many route targets to drop when the current one is blocked.

    The bow route stores each work lane as two consecutive targets (start,
    then end) with the same heading. If the lane start is blocked, driving to
    its end is pointless, so both targets are dropped. A lone end target, a
    mop-up point or the final home target drops only itself. The final home
    target is never skipped: returning to the start closes the loop.
    """
    if index < 0 or index >= len(route):
        return 0
    last = len(route) - (1 if protect_last else 0)
    if index >= last:
        return 0
    if index + 1 < last:
        first, second = route[index], route[index + 1]
        heading = abs((first[2] - second[2] + math.pi) % (2 * math.pi) - math.pi)
        distance = math.hypot(second[0] - first[0], second[1] - first[1])
        if heading < .15 and distance > .4:
            return 2
    return 1
