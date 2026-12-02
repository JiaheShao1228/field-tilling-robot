#!/usr/bin/python
# -*- coding: utf-8 -*-
"""激光-地图一致性校验：用第二道（与 sigma 无关的）判据拒绝错误位姿。

为什么需要它：AMCL 在空旷房间里做全图定位时会收敛到一个"自信但错误"的
位姿——协方差很小、能过 sigma 门限，但和雷达实测矛盾。2026-11-25 实测：
新地图上锁定的起点只有 13% 的射线能解释，sigma 却完全合格。

做法（两道判据，放行只看第二道）：
  1) agreement()：光束落点是否贴在地图障碍上。弱，只能做参考——
     实测在 6 个不同位姿上都能拿到 50%~98%，光靠它分不清真假。
  2) range_fit()：逐条射线比"地图上应该看到多远"和"实际看到多远"。
     同一个房间实测：真位姿 ok 79%，AMCL 锁错的那个 ok 13%。
     放行门槛 ok>=0.45 且 bad<=0.25。

纯 numpy，无 ROS 依赖，可离线单测。

注意：这两个判据都只能证明"这个位姿和地图自洽"，不能证明"这是唯一解"。
房间特征弱时地图上会有多个同样自洽的解（实测 6 个），所以校验通过不等于
位置唯一正确——这也是为什么还要用一次/amcl_pose 作为最终起点。
"""
from __future__ import division
import math

import numpy as np

from yaw_refine_core import MapGrid, body_to_world, wrap

# 落点在障碍 10 cm 内算"贴住了"；超过 30 cm 算"明显偏了"。
HIT_GAP = 0.10
MISS_GAP = 0.30
# 少于这么多有效光束时不下结论（宁可等，也不误判）。
MIN_BEAMS = 120
# 起点放行门槛（射线-距离判据）。实测样本：
#   真实位姿         ok 79%   bad 5%
#   近邻另一支解     ok 64%   bad 7%
#   AMCL 锁错的那个  ok 13%   bad 44%
# 取 ok>=0.45 / bad<=0.25，两侧余量都很大。
START_MIN_OK = 0.45
START_MAX_BAD = 0.25
# 逐条射线允许的距离误差 / 判为"明显矛盾"的误差（米）。
RAY_TOLERANCE = 0.15
RAY_BAD_GAP = 0.40
# 端点判据的老门槛，只给离线脚本/兼容用，不再作为放行依据。
START_MIN_HIT = 0.50
START_MAX_MISS = 0.22
# 太近的光束在底盘上/盲区里，不参与打分；太远的留给"打不到东西"。
MIN_RANGE = 0.10
MAX_RANGE = 3.60


class AmbiguousLocalisation(ValueError):
    pass


def beam_endpoints(ranges, angle_min, angle_increment, range_min, range_max,
                   stride=1):
    """雷达极坐标 -> 车体坐标点（x 前、y 左），按 stride 降采样。

    与 yaw_refine_core.scan_to_points 一致，但把"有效距离"的下限统一到
    MIN_RANGE，避免不同驱动把 range_min 设成 0 时把车体自身当成障碍。
    """
    low = max(float(range_min), MIN_RANGE)
    high = min(float(range_max), MAX_RANGE)
    points = []
    for index in range(0, len(ranges), stride):
        value = float(ranges[index])
        if math.isnan(value) or math.isinf(value):
            continue
        if value < low or value > high:
            continue
        angle = angle_min + index * angle_increment
        points.append((value * math.cos(angle), value * math.sin(angle)))
    return np.asarray(points, dtype=float).reshape((-1, 2))


def agreement(grid, endpoints, pose, hit_gap=HIT_GAP, miss_gap=MISS_GAP,
              min_beams=MIN_BEAMS):
    """位姿与地图的吻合度；光束太少返回 None（不下结论）。

    返回 dict(beams, hit, median, miss)：
      hit    落点在障碍 hit_gap 内的比例（越大越好，1.0 = 全部贴住）
      median 落点到最近障碍距离的中位数（米）
      miss   落点离障碍超过 miss_gap 的比例（越大越可疑）
    """
    if grid is None or endpoints is None or not len(endpoints):
        return None
    world = body_to_world(np.asarray(endpoints, dtype=float).reshape((-1, 2)),
                          pose)
    distance = grid.distance_batch(world)
    if distance is None or len(distance) < min_beams:
        return None
    return dict(beams=int(len(distance)),
                hit=float((distance <= hit_gap).mean()),
                median=float(np.median(distance)),
                miss=float((distance > miss_gap).mean()))


def range_fit(grid, ranges, angle_min, angle_increment, pose,
              stride=2, tolerance=RAY_TOLERANCE, bad_gap=RAY_BAD_GAP,
              min_beams=MIN_BEAMS, step=0.025):
    """逐条射线的"期望距离 vs 实测距离"判据（比端点判据强得多）。

    端点判据只要求"射线终点贴墙"，房间里很多位置都能满足，会出现一堆
    假峰（实测在 6 个不同位姿上都能拿到 50%~80%）。逐条比距离不会：
    它要求"每条射线在该位姿下应该看到多远"和"实际看到多远"一致。

    返回 dict(beams, ok, bad, median)；光束太少返回 None。
      ok      |期望-实测| <= tolerance 的比例（越大越好）
      bad     > bad_gap 的比例（越大越可疑）
      median  距离误差中位数（米）
    """
    if grid is None or ranges is None or not len(ranges):
        return None
    measured = np.asarray(ranges, dtype=float)
    index = np.arange(len(measured))
    angles = angle_min + index * angle_increment
    keep = (np.isfinite(measured) & (measured > MIN_RANGE) &
            (measured <= MAX_RANGE) & (index % stride == 0))
    if int(keep.sum()) < min_beams:
        return None
    measured = measured[keep]
    expected = expected_ranges(grid, angles[keep], pose, step=step)
    both_far = (expected > MAX_RANGE - 0.10) & (measured > MAX_RANGE - 0.35)
    diff = np.abs(expected - measured)
    diff[both_far] = 0.0
    return dict(beams=int(len(diff)),
                ok=float((diff <= tolerance).mean()),
                bad=float((diff > bad_gap).mean()),
                median=float(np.median(diff)))


def expected_ranges(grid, angles, pose, step=0.025, max_range=MAX_RANGE):
    """在地图上沿每条射线找第一个障碍，返回期望距离（米）；没打到记 9.9。"""
    angles = np.asarray(angles, dtype=float)
    count = int(round(max_range / step))
    samples = (np.arange(count) + 0.5) * step
    x, y, yaw = pose[0], pose[1], pose[2]
    world_angles = yaw + angles
    px = x + samples[:, None] * np.cos(world_angles)[None, :]
    py = y + samples[:, None] * np.sin(world_angles)[None, :]
    ox, oy, origin_yaw = grid.origin
    c, s = math.cos(origin_yaw), math.sin(origin_yaw)
    dx, dy = px - ox, py - oy
    ix = np.floor((c * dx + s * dy) / grid.resolution).astype(int)
    iy = np.floor((-s * dx + c * dy) / grid.resolution).astype(int)
    height, width = grid.occupied.shape
    inside = (ix >= 0) & (ix < width) & (iy >= 0) & (iy < height)
    hit = np.zeros(ix.shape, dtype=bool)
    hit[inside] = grid.occupied[iy[inside], ix[inside]]
    expected = np.full(len(angles), 9.9, dtype=float)
    reached = hit.any(axis=0)
    if reached.any():
        expected[reached] = samples[np.argmax(hit[:, reached], axis=0)]
    return expected


def verify(grid, ranges, angle_min, angle_increment, pose,
           xy_window=0.30, yaw_window=math.radians(20),
           xy_step=0.05, yaw_step=math.radians(2.0),
           min_ok=START_MIN_OK, min_bad=None, search_stride=8,
           search_min_beams=40):
    """判断 AMCL 的位姿能不能当作起点：在它附近做一次局部搜索。

    为什么不能只看单点绝对分数：地图墙只有 1 格（5 cm）厚，射线在掠射角上
    对几厘米/几度极其敏感。2026-11-25 实测同一个真实位置：
        (-0.35, 1.77, 135.5°)  ok 0.87
        (-0.32, 1.88, 132.5°)  ok 0.57   （AMCL 收敛点，其实就在旁边）
        (-0.47, 1.88, 138.8°)  ok 0.42
    用固定阈值 0.45 去卡，会把正确位姿误杀。改成"附近存在达标解"才是
    "AMCL 落在正确的吸引域里"，而 3 米外的错解附近怎么搜都达不到。

    返回 dict(ok, bad, median, beams, pose, drift_xy, drift_yaw, amcl_pose)；
    光束不足返回 None。
    """
    if grid is None or ranges is None or not len(ranges):
        return None
    center = (float(pose[0]), float(pose[1]), float(pose[2]))
    map_cos, map_sin = math.cos(grid.origin[2]), math.sin(grid.origin[2])
    best_score = [-2.0, -1.0]
    best_pose = [center]

    def consider(px, py, pyaw):
        """把候选夹在 AMCL 位姿的窗口内再打分，防止精修跑到别的峰上。"""
        dx = px - center[0]
        dy = py - center[1]
        radius = math.hypot(dx, dy)
        if radius > xy_window and radius > 1e-9:
            dx *= xy_window / radius
            dy *= xy_window / radius
        dyaw = max(-yaw_window, min(yaw_window, wrap(pyaw - center[2])))
        candidate = (center[0] + dx, center[1] + dy, center[2] + dyaw)
        fit = range_fit(grid, ranges, angle_min, angle_increment, candidate,
                        stride=search_stride, min_beams=search_min_beams)
        if fit is None:
            return
        score = (fit['ok'], -fit['bad'])
        if score > (best_score[0], best_score[1]):
            best_score[0], best_score[1] = score[0], score[1]
            best_pose[0] = candidate

    # 坐标下降两轮：先粗（2 度 / 5 cm），再细（1 度 / 2.5 cm）。
    for window_xy, step_xy_local, step_yaw in (
            (xy_window, xy_step, yaw_step),
            (min(xy_window, 0.10), xy_step / 2.0, yaw_step / 2.0)):
        for dyaw in np.arange(-yaw_window, yaw_window + 1e-9, step_yaw):
            consider(best_pose[0][0], best_pose[0][1], center[2] + dyaw)
        base = best_pose[0]
        for dxx in np.arange(-window_xy, window_xy + 1e-9, step_xy_local):
            for dyy in np.arange(-window_xy, window_xy + 1e-9, step_xy_local):
                consider(base[0]+map_cos*dxx-map_sin*dyy,
                         base[1]+map_sin*dxx+map_cos*dyy, base[2])
    if best_score[0] < -1.0:
        return None
    refined = best_pose[0]
    fit = range_fit(grid, ranges, angle_min, angle_increment, refined)
    if fit is None:
        return None
    fit['pose'] = refined
    fit['amcl_pose'] = center
    fit['drift_xy'] = math.hypot(refined[0] - center[0], refined[1] - center[1])
    fit['drift_yaw'] = abs(wrap(refined[2] - center[2]))
    fit['min_ok'] = min_ok
    return fit


def acceptable(fit, min_ok=START_MIN_OK, max_bad=START_MAX_BAD,
               min_hit=None, max_miss=None):
    """校验结论：够不够格放行。fit 为 None 一律不放行。

    优先用 range_fit 的 ok/bad；只有端点判据的 fit（老脚本）才退回 hit/miss。
    """
    if not fit:
        return False
    if 'ok' in fit and 'bad' in fit:
        return bool(fit['ok'] >= min_ok and fit['bad'] <= max_bad)
    if min_hit is None:
        min_hit = START_MIN_HIT
    if max_miss is None:
        max_miss = START_MAX_MISS
    return bool(fit['hit'] >= min_hit and fit['miss'] <= max_miss)


def stationary_ranges(frames, range_min, range_max):
    """Keep beams consistently seen during the stationary measurement."""
    samples = np.asarray(frames, dtype=float)
    valid = (np.isfinite(samples) &
             (samples >= max(range_min, MIN_RANGE)) &
             (samples <= min(range_max, MAX_RANGE)))
    supported = valid.sum(axis=0) >= int(math.ceil(.60 * len(samples)))
    stable = np.full(samples.shape[1], np.nan)
    values = np.where(valid[:, supported], samples[:, supported], np.nan)
    center = np.nanmedian(values, axis=0)
    spread = np.nanmedian(np.abs(values-center), axis=0)
    stable[supported] = np.where(spread <= .025, center, np.nan)
    return stable


def sector_errors(grid, ranges, angle_min, angle_increment, pose, stride=1):
    """Continuous range errors, with equal weight for observed 30-degree sectors."""
    measured = np.asarray(ranges, dtype=float)[::stride]
    angles = angle_min + np.arange(len(measured)) * stride * angle_increment
    keep = np.isfinite(measured) & (measured > MIN_RANGE) & (measured <= MAX_RANGE)
    angles, measured = angles[keep], measured[keep]
    sectors = ((angles+math.pi) % (2.*math.pi) * (6./math.pi)).astype(int)
    expected = expected_ranges(grid, angles, pose, step=.0125)
    errors = np.minimum(np.abs(measured-expected), .28)
    counts = np.bincount(sectors, minlength=12)
    sums = np.bincount(sectors, weights=errors, minlength=12)
    return np.where(counts >= max(3, 8//stride),
                    sums / np.maximum(counts, 1), np.nan)


def supported_winner(winner, alternative):
    """Independent directions must support the same candidate."""
    gains = alternative - winner
    gains = gains[np.isfinite(gains)]
    if len(gains) < 5 or gains.mean() < .012 or (gains >= .010).sum() < 3:
        return False
    # When several sectors disagree, the advantage must remain after dropping
    # the single most favourable sector.
    return (gains <= -.012).sum() <= 1 or np.sort(gains)[:-1].mean() >= .012


def refine_stationary_pose(grid, ranges, angle_min, angle_increment, pose):
    original = tuple(pose)
    c, s = math.cos(grid.origin[2]), math.sin(grid.origin[2])
    axes = ((c, s, 0.), (-s, c, 0.), (0., 0., 1.))

    def cost(candidate):
        col, row = np.floor(grid.world_to_cell(candidate)).astype(int)
        if (not 0 <= col < grid.width or not 0 <= row < grid.height or
                grid.values[row, col] != 0 or
                grid.dist[row, col]*grid.resolution <= .14):
            return float('inf')
        if (math.hypot(candidate[0]-original[0], candidate[1]-original[1]) > .15 or
                abs(wrap(candidate[2]-original[2])) > .16):
            return float('inf')
        errors = sector_errors(grid, ranges, angle_min, angle_increment,
                               candidate, stride=3)
        return np.nanmean(errors) if np.isfinite(errors).sum() >= 5 else float('inf')

    for linear, angular in ((.035,.04),(.025,.025),(.014,.014),(.008,.008)):
        for axis, step in zip(axes, (linear, linear, angular)):
            options = []
            for offset in (0, -1, 1, -2, 2):
                options.append(tuple(value + direction*offset*step
                                     for value, direction in zip(pose, axis)))
            pose = min(options, key=cost)
    return pose


def find_stationary_pose(grid, ranges, angle_min, angle_increment,
                         range_min, range_max, frames=None):
    """Propose a stopped pose only when the best region beats competing fits."""
    if frames is not None:
        ranges = stationary_ranges(frames, range_min, range_max)
    points = beam_endpoints(ranges, angle_min, angle_increment,
                            range_min, range_max, stride=8)
    if len(points) < 40:
        return None
    step = max(1, int(round(.13 / grid.resolution)))
    rows, cols = np.where((grid.values[::step, ::step] == 0) &
                          (grid.dist[::step, ::step] * grid.resolution > .14))
    cells = np.column_stack((cols * step, rows * step))
    if not len(cells) or len(cells) > 18000:
        return None
    scores = np.maximum(0., 1. - grid.dist * grid.resolution / .24)
    padded = np.pad(scores, ((0, 1), (0, 1)), mode='constant')
    offsets_x, offsets_y = points.T / grid.resolution
    yaw_step = math.radians(10.)
    ox, oy, origin_yaw = grid.origin
    candidates = []
    for heading in np.arange(-math.pi, math.pi, yaw_step):
        c, s = math.cos(heading), math.sin(heading)
        dx = np.rint(c * offsets_x - s * offsets_y).astype(int)
        dy = np.rint(s * offsets_x + c * offsets_y).astype(int)
        x = cells[:, 0, None] + dx
        y = cells[:, 1, None] + dy
        valid = (x >= 0) & (y >= 0) & (x < grid.width) & (y < grid.height)
        quick = padded[np.where(valid, y, grid.height),
                       np.where(valid, x, grid.width)].mean(axis=1)
        # Keep nearby cells suppressed separately for each heading.
        for _ in range(5):
            index = int(quick.argmax())
            if quick[index] < .24:
                break
            col, row = cells[index]
            u, v = (col + .5) * grid.resolution, (row + .5) * grid.resolution
            c0, s0 = math.cos(origin_yaw), math.sin(origin_yaw)
            pose = (ox + c0 * u - s0 * v, oy + s0 * u + c0 * v,
                    wrap(heading + origin_yaw))
            candidates.append((quick[index], pose))
            quick[np.sum((cells - cells[index]) ** 2, axis=1) <=
                  (.29 / grid.resolution) ** 2] = 0.
    refined = []
    tried = []
    for _, pose in sorted(candidates, reverse=True):
        if any(math.hypot(pose[0]-p[0], pose[1]-p[1]) < .30 and
               abs(wrap(pose[2]-p[2])) < math.radians(22.) for p in tried):
            continue
        tried.append(pose)
        fit = verify(grid, ranges, angle_min, angle_increment, pose,
                     xy_window=.19, yaw_window=math.radians(12.))
        if fit:
            cell = grid.world_to_cell(fit['pose'])
            x, y = [int(math.floor(v)) for v in cell]
            if (0 <= x < grid.width and 0 <= y < grid.height and
                    grid.values[y, x] == 0 and
                    grid.dist[y, x] * grid.resolution > .14):
                refined.append(fit)
        if len(tried) >= 8:
            break
    if not refined:
        return None
    strong = [fit for fit in refined if acceptable(fit, .60, .20)]
    if not strong:
        return None
    ranked = []
    for seed in strong:
        pose = refine_stationary_pose(grid, ranges, angle_min, angle_increment,
                                      seed['pose'])
        fit = range_fit(grid, ranges, angle_min, angle_increment, pose)
        errors = sector_errors(grid, ranges, angle_min, angle_increment, pose)
        if acceptable(fit, .60, .20) and np.isfinite(errors).sum() >= 5:
            fit['pose'] = pose
            ranked.append((np.nanmean(errors), errors, fit))
    if not ranked:
        return None
    ranked.sort(key=lambda candidate: candidate[0])
    error, sectors, best = ranked[0]
    for other_error, other_sectors, other in ranked[1:]:
        x, y, yaw = best['pose']
        a, b, angle = other['pose']
        if math.hypot(x-a, y-b) < .30 and abs(wrap(yaw-angle)) < .30:
            continue
        wins = 0
        for frame in () if frames is None else frames:
            first = sector_errors(grid, frame, angle_min, angle_increment, best['pose'])
            second = sector_errors(grid, frame, angle_min, angle_increment, other['pose'])
            wins += int(supported_winner(first, second))
        if not supported_winner(sectors, other_sectors) or (
                frames is not None and wins < int(math.ceil(.75*len(frames)))):
            raise AmbiguousLocalisation(
                'Competing poses: %.1f cm / %.1f cm sector errors' %
                (100.*error, 100.*other_error))
    best['sector_error'] = float(error)
    return best


def build_grid(occupancy, resolution, origin):
    """OccupancyGrid 数据 -> MapGrid（含距离场）。origin 为 (x, y, yaw)。"""
    return MapGrid(occupancy, resolution, origin)


def summary(fit):
    """给人看的一句话。"""
    if not fit:
        return '取样光束不足，暂不下结论'
    if 'ok' in fit and 'bad' in fit:
        return '激光与地图吻合 %d%%（明显矛盾 %d%%，中位距离差 %.2f m）' % (
            round(100.0 * fit['ok']), round(100.0 * fit['bad']), fit['median'])
    return '激光与地图吻合 %d%%（偏离 >30cm 的 %d%%，中位偏差 %.2f m）' % (
        round(100.0 * fit['hit']), round(100.0 * fit['miss']), fit['median'])
