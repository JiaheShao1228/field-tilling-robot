#!/usr/bin/python
# -*- coding: utf-8 -*-
"""静止扫描匹配：给粗略朝向，用一帧雷达 + 静态地图精修 (x, y, yaw)。

纯 numpy，无 ROS 依赖，可离线单测。设计要点：
  1) 占据栅格距离场用两遍 chamfer 扫描生成，不依赖 scipy；
  2) 打分带截尾：鸡在动，最差 20% 光束会被丢弃，避免把匹配结果带偏；
  3) 先按 1 度粗搜 yaw，再在最优附近按 0.2 度精修，最后微调 x/y。
"""
from __future__ import division
import math

import numpy as np


def _finite(value):
    """Python 2.7 没有 math.isfinite，这里手工判断有限数。"""
    return value == value and abs(value) != float('inf')


def wrap(value):
    return (value + math.pi) % (2 * math.pi) - math.pi


def distance_field(occupied, free_value=20):
    """到最近占据格的距离（单位：格）。occupied 为 bool 数组。

    两遍 chamfer：先左上 -> 右下，再右下 -> 左上。障碍内部为 0。
    """
    blocked = np.asarray(occupied, dtype=bool)
    height, width = blocked.shape
    big = float(height + width + 1)
    dist = np.where(blocked, 0.0, big)
    diag = math.sqrt(2.0)
    for y in range(height):
        for x in range(width):
            if blocked[y, x]:
                continue
            best = dist[y, x]
            if y > 0:
                best = min(best, dist[y - 1, x] + 1.0)
            if x > 0:
                best = min(best, dist[y, x - 1] + 1.0)
            if y > 0 and x > 0:
                best = min(best, dist[y - 1, x - 1] + diag)
            if y > 0 and x < width - 1:
                best = min(best, dist[y - 1, x + 1] + diag)
            dist[y, x] = best
    for y in range(height - 1, -1, -1):
        for x in range(width - 1, -1, -1):
            if blocked[y, x]:
                continue
            best = dist[y, x]
            if y < height - 1:
                best = min(best, dist[y + 1, x] + 1.0)
            if x < width - 1:
                best = min(best, dist[y, x + 1] + 1.0)
            if y < height - 1 and x < width - 1:
                best = min(best, dist[y + 1, x + 1] + diag)
            if y < height - 1 and x > 0:
                best = min(best, dist[y + 1, x - 1] + diag)
            dist[y, x] = best
    return dist


class MapGrid(object):
    """占据地图 -> 世界/格坐标换算 + 距离场查询。"""

    def __init__(self, occupancy, resolution, origin, occupied_min=21):
        values = np.asarray(occupancy, dtype=np.int16)
        if values.ndim != 2 or float(resolution) <= 0:
            raise ValueError('invalid occupancy grid')
        self.values = values
        self.resolution = float(resolution)
        self.origin = tuple(float(v) for v in origin[:3])  # x, y, yaw
        self.occupied = values >= occupied_min
        self.dist = distance_field(self.occupied)
        self.height, self.width = values.shape

    def world_to_cell(self, xy):
        x, y = xy[:2]
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = x - ox, y - oy
        lx = c * dx + s * dy
        ly = -s * dx + c * dy
        return (lx / self.resolution, ly / self.resolution)

    def distance_at(self, xy):
        """点的世界坐标 -> 到最近占据格的距离（米）。越界返回 0。"""
        fx, fy = self.world_to_cell(xy)
        ix, iy = int(math.floor(fx)), int(math.floor(fy))
        if not (0 <= ix < self.width and 0 <= iy < self.height):
            return 0.0
        return float(self.dist[iy, ix]) * self.resolution

    def distance_batch(self, world):
        """批量版 distance_at：world 为 (N,2) 世界坐标，返回距离数组。

        用 numpy 花式索引替代逐点 Python 循环，避免大窗口搜索时卡死
        rospy 单线程回调队列（会导致心跳超时）。
        """
        world = np.asarray(world, dtype=float).reshape((-1, 2))
        if not len(world):
            return np.zeros(0, dtype=float)
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = world[:, 0] - ox, world[:, 1] - oy
        lx = c * dx + s * dy
        ly = -s * dx + c * dy
        fx, fy = lx / self.resolution, ly / self.resolution
        ix = np.floor(fx).astype(int)
        iy = np.floor(fy).astype(int)
        valid = (ix >= 0) & (ix < self.width) & (iy >= 0) & (iy < self.height)
        # 地图外没有可匹配的墙体。返回无穷远，使这些光束在
        # score_pose() 中得到 0 分；返回 0 会被误判为完美命中。
        out = np.full(len(ix), np.inf, dtype=float)
        if np.any(valid):
            out[valid] = self.dist[iy[valid], ix[valid]] * self.resolution
        return out


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max,
                   stride=1):
    """雷达极坐标 -> 车体坐标 (x=前, y=左)，过滤无效点。"""
    result = []
    for index in range(0, len(ranges), stride):
        value = ranges[index]
        if not _finite(value) or not range_min < value < range_max:
            continue
        angle = angle_min + index * angle_increment
        result.append((value * math.cos(angle), value * math.sin(angle)))
    return np.asarray(result, dtype=float).reshape((-1, 2))


def body_to_world(points, pose):
    x, y, yaw = pose[:3]
    c, s = math.cos(yaw), math.sin(yaw)
    if not len(points):
        return points
    # 行向量右乘 R(yaw).T：wx = c*px - s*py, wy = s*px + c*py
    world = points.dot(np.asarray([[c, s], [-s, c]]))
    world[:, 0] += x
    world[:, 1] += y
    return world


def score_pose(grid, points_body, pose, hit_cells=2.0, trim=0.20):
    """打分：光束落点离占据格越近越好。

    返回 (score, used_count)。score 为截尾后的平均接近度 (0~1)。
    去掉最差 trim 比例的光束，抗运动物体干扰。
    """
    if not len(points_body):
        return 0.0, 0
    world = body_to_world(points_body, pose)
    distance = grid.distance_batch(world)
    threshold = max(hit_cells * grid.resolution, 1e-6)
    # 命中占据格附近 -> 1；偏离越远越低；超出 1 m 记 0。
    closeness = np.where(distance <= 1.0,
                         np.maximum(0.0, 1.0 - distance / threshold), 0.0)
    values = closeness
    if trim > 0 and values.size >= 5:
        keep = max(1, int(round(values.size * (1.0 - trim))))
        # 去掉最差 trim 比例，只保留得分最高的 keep 个
        values = np.partition(values, values.size - keep)[values.size - keep:]
    return (float(np.mean(values)) if values.size else 0.0), int(values.size)


def refine(grid, points_body, rough_pose, yaw_window=math.radians(30),
           xy_window=0.10, coarse_step=math.radians(1),
           fine_step=math.radians(0.2), xy_step=0.02):
    """在粗略位姿附近搜索最优点位。

    rough_pose = (x, y, yaw)。返回 dict(best_pose, score, used, ...)。
    """
    rx, ry, ryaw = [float(v) for v in rough_pose[:3]]
    best = (-1.0, (rx, ry, ryaw), 0)

    def evaluate(pose):
        score, used = score_pose(grid, points_body, pose)
        return score, used

    # 1) yaw 粗搜（位置固定在点击点）
    steps = int(math.ceil(2 * yaw_window / coarse_step))
    for i in range(steps + 1):
        yaw = wrap(ryaw - yaw_window + i * coarse_step)
        score, used = evaluate((rx, ry, yaw))
        if score > best[0]:
            best = (score, (rx, ry, yaw), used)

    # 2) yaw 精修
    center_yaw = best[1][2]
    fine_steps = int(math.ceil(coarse_step / fine_step))
    for i in range(-fine_steps, fine_steps + 1):
        yaw = wrap(center_yaw + i * fine_step)
        score, used = evaluate((rx, ry, yaw))
        if score > best[0]:
            best = (score, (rx, ry, yaw), used)

    # 3) xy 微调（yaw 固定），3x3cm 网格
    bx, by, byaw = best[1]
    n = int(math.ceil(xy_window / xy_step))
    for ix in range(-n, n + 1):
        for iy in range(-n, n + 1):
            pose = (bx + ix * xy_step, by + iy * xy_step, byaw)
            score, used = evaluate(pose)
            if score > best[0]:
                best = (score, pose, used)

    # 4) 用微调后的 xy 再精修一次 yaw（交替优化收敛更快）
    bx, by, byaw = best[1]
    for i in range(-fine_steps, fine_steps + 1):
        yaw = wrap(byaw + i * fine_step)
        score, used = evaluate((bx, by, yaw))
        if score > best[0]:
            best = (score, (bx, by, yaw), used)

    return dict(best_pose=best[1], score=best[0], used=best[2],
                rough_pose=(rx, ry, ryaw))


def refine_yaw_only(grid, points_body, rough_pose, yaw_window=math.radians(180),
                    coarse_step=math.radians(1), fine_step=math.radians(0.2)):
    """只精修朝向，位置固定在 rough_pose 的 (x, y) 绝不移动。

    用于“起点位置已由用户在地图上点准、只需原地定车头朝向”的场景：
    不做 xy 微调，因此不会把起点算到障碍区（避免 LANES_ERROR），
    也不会让 home 偏离用户点的位置。
    """
    rx, ry, ryaw = [float(v) for v in rough_pose[:3]]
    best = (-1.0, (rx, ry, ryaw), 0)

    # 1) yaw 粗搜（位置固定，只转朝向）
    steps = int(math.ceil(2 * yaw_window / coarse_step))
    for i in range(steps + 1):
        yaw = wrap(ryaw - yaw_window + i * coarse_step)
        score, used = score_pose(grid, points_body, (rx, ry, yaw))
        if score > best[0]:
            best = (score, (rx, ry, yaw), used)

    # 2) yaw 精修
    center_yaw = best[1][2]
    fine_steps = int(math.ceil(coarse_step / fine_step))
    for i in range(-fine_steps, fine_steps + 1):
        yaw = wrap(center_yaw + i * fine_step)
        score, used = score_pose(grid, points_body, (rx, ry, yaw))
        if score > best[0]:
            best = (score, (rx, ry, yaw), used)

    return dict(best_pose=best[1], score=best[0], used=best[2],
                rough_pose=(rx, ry, ryaw))


def _cell_value(grid, xy):
    fx, fy = grid.world_to_cell(xy)
    ix, iy = int(math.floor(fx)), int(math.floor(fy))
    if 0 <= ix < grid.width and 0 <= iy < grid.height:
        return int(grid.values[iy, ix])
    return -1  # 越界当 unknown


def pose_has_clearance(grid, pose, robot_radius=0.13, min_clearance=0.12):
    """整车轮廓是否都在已知自由区、且离障碍足够远。

    越界或 unknown 一律视为不安全（避免吸附到地图外/未建图区）。
    """
    x, y, yaw = pose[:3]
    c, s = math.cos(yaw), math.sin(yaw)
    samples = [(0.0, 0.0)]
    for i in range(8):
        a = 2 * math.pi * i / 8.0
        samples.append((robot_radius * math.cos(a), robot_radius * math.sin(a)))
    for dx, dy in samples:
        wx = x + c * dx - s * dy
        wy = y + s * dx + c * dy
        if _cell_value(grid, (wx, wy)) < 0 or _cell_value(grid, (wx, wy)) > 20:
            return False
        if grid.distance_at((wx, wy)) < min_clearance:
            return False
    return True


def refine_pose_anchored(grid, points_body, rough_pose,
                         yaw_window=math.radians(180), xy_window=0.35,
                         xy_step=0.05, coarse_step=math.radians(1),
                         fine_step=math.radians(0.2),
                         robot_radius=0.13, min_clearance=0.12):
    """点击点附近小范围安全吸附：位置可微调 ±xy_window，但强制离障碍够远。

    点得准 → 吸附量≈0；点得不太准 → 自动吸到附近最匹配的安全位置；
    点到墙上/附近无可信安全位置 → 返回 best_pose=None，由上层提示重选。
    """
    rx, ry, ryaw = [float(v) for v in rough_pose[:3]]

    # 1) 先在点击点原地扫一圈，拿到朝向基准
    yaw_result = refine_yaw_only(grid, points_body, (rx, ry, ryaw),
                                 yaw_window=yaw_window,
                                 coarse_step=coarse_step, fine_step=fine_step)
    base_yaw = yaw_result['best_pose'][2]

    # 2) 在 ±xy_window 内搜位置，只保留“整车安全”的候选
    best = (-1.0, None, 0)
    n = int(math.ceil(xy_window / xy_step))
    for ix in range(-n, n + 1):
        for iy in range(-n, n + 1):
            dx, dy = ix * xy_step, iy * xy_step
            if math.hypot(dx, dy) > xy_window + 1e-9:
                continue
            pose = (rx + dx, ry + dy, base_yaw)
            if not pose_has_clearance(grid, pose, robot_radius, min_clearance):
                continue
            score, used = score_pose(grid, points_body, pose)
            if score > best[0]:
                best = (score, pose, used)

    if best[1] is None:
        return dict(best_pose=None, score=0.0, used=0,
                    rough_pose=(rx, ry, ryaw), snapped=False, no_safe_pose=True)

    # 3) 在吸附后的位置重扫一次朝向，并确认最终整车安全
    bx, by, _ = best[1]
    yaw2 = refine_yaw_only(grid, points_body, (bx, by, base_yaw),
                           yaw_window=yaw_window,
                           coarse_step=coarse_step, fine_step=fine_step)
    final = yaw2['best_pose']
    if pose_has_clearance(grid, final, robot_radius, min_clearance):
        score, used = score_pose(grid, points_body, final)
        if score > best[0]:
            best = (score, final, used)

    final_pose = best[1]
    snapped = (abs(final_pose[0] - rx) > 1e-6 or
               abs(final_pose[1] - ry) > 1e-6)
    return dict(best_pose=final_pose, score=best[0], used=best[2],
                rough_pose=(rx, ry, ryaw), snapped=snapped, no_safe_pose=False)


def refine_confidence(result, second_score=None, min_score=0.35,
                      min_used=25, min_margin=0.06):
    """判断匹配是否可信。返回 (ok, reason)。"""
    if result.get('used', 0) < min_used:
        return False, 'TOO_FEW_BEAMS'
    if result.get('score', 0) < min_score:
        return False, 'LOW_MATCH_SCORE'
    if second_score is not None and \
            result.get('score', 0) - second_score < min_margin:
        return False, 'AMBIGUOUS_SCENE'
    return True, 'OK'
