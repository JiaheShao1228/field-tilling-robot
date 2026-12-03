import sys
import math
import unittest
import random
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent / 'patrol_integration'))
from yaw_refine_core import (MapGrid, distance_field, scan_to_points, body_to_world,
                             refine, refine_yaw_only, refine_pose_anchored,
                             refine_confidence, score_pose, wrap)


def make_room(width=5.0, height=4.0, resolution=0.05):
    """空房间，四周墙占据。返回 occupancy、resolution、origin。"""
    cols = int(width / resolution)
    rows = int(height / resolution)
    occ = np.zeros((rows, cols), dtype=np.int16)
    wall = max(2, int(0.10 / resolution))
    occ[:wall, :] = 100
    occ[-wall:, :] = 100
    occ[:, :wall] = 100
    occ[:, -wall:] = 100
    # 房间中放一个柱子，制造可辨识的方向特征
    cy, cx = rows // 2, cols // 3
    r = int(0.15 / resolution)
    yy, xx = np.ogrid[:rows, :cols]
    occ[(yy - cy) ** 2 + (xx - cx) ** 2 <= r * r] = 100
    return occ, resolution, (0.0, 0.0, 0.0)


def simulate_scan(grid, pose, max_range=4.0):
    """从给定 pose 发射均匀角度射线，命中占据格就返回距离。"""
    n = 360
    ang_min = -math.pi
    inc = 2 * math.pi / n
    ranges = []
    for i in range(n):
        a = ang_min + i * inc
        hit = max_range
        for d in np.arange(0.1, max_range, grid.resolution):
            wx = pose[0] + d * math.cos(pose[2] + a)
            wy = pose[1] + d * math.sin(pose[2] + a)
            if grid.distance_at((wx, wy)) <= grid.resolution * 0.5:
                hit = float(d)
                break
        ranges.append(hit)
    return ranges, ang_min, inc, 0.05, max_range


class YawRefineTest(unittest.TestCase):
    def test_distance_field_uses_both_sweeps_on_a_rectangular_grid(self):
        blocked = np.zeros((6, 9), dtype=bool)
        obstacles = [(0, 3), (2, 8), (5, 1)]
        for row, col in obstacles:
            blocked[row, col] = True
        rows, cols = np.indices(blocked.shape)
        expected = []
        for row, col in obstacles:
            dy, dx = np.abs(rows - row), np.abs(cols - col)
            diagonal = np.minimum(dx, dy)
            expected.append(np.maximum(dx, dy) - diagonal + math.sqrt(2) * diagonal)
        np.testing.assert_allclose(distance_field(blocked), np.min(expected, axis=0),
                                   rtol=0., atol=1.e-12)

    def test_outside_map_scan_endpoints_do_not_match(self):
        """地图外的雷达落点不能被当作墙体命中。"""
        occ, res, origin = make_room()
        grid = MapGrid(occ, res, origin)
        body = np.asarray([[0.0, 0.0]] * 30, dtype=float)
        score, used = score_pose(grid, body, (50.0, 50.0, 0.0))
        self.assertEqual(used, 24)
        self.assertEqual(score, 0.0)

    def test_recover_yaw_with_rough_error(self):
        occ, res, origin = make_room()
        grid = MapGrid(occ, res, origin)
        true_pose = (2.5, 2.0, math.radians(37))
        ranges, amin, inc, rmin, rmax = simulate_scan(grid, true_pose)
        body = scan_to_points(ranges, amin, inc, rmin, rmax, stride=2)
        rough = (2.5, 2.0, math.radians(20))  # 故意错 17 度
        result = refine(grid, body, rough)
        ok, reason = refine_confidence(result)
        self.assertTrue(ok, reason)
        err = abs(wrap(result['best_pose'][2] - true_pose[2]))
        self.assertLess(math.degrees(err), 3.0,
                        'yaw error too large: %.1f deg' % math.degrees(err))
        dist = math.hypot(result['best_pose'][0] - true_pose[0],
                          result['best_pose'][1] - true_pose[1])
        self.assertLess(dist, 0.10)

    def test_trim_rejects_chicken_noise(self):
        occ, res, origin = make_room()
        grid = MapGrid(occ, res, origin)
        true_pose = (2.5, 2.0, math.radians(-50))
        ranges, amin, inc, rmin, rmax = simulate_scan(grid, true_pose)
        body = scan_to_points(ranges, amin, inc, rmin, rmax, stride=2)
        # 注入 25% 的“鸡”噪声：近距离随机点
        rng = random.Random(11)
        noise = np.asarray([[rng.uniform(0.1, 0.6), rng.uniform(-0.5, 0.5)]
                            for _ in range(int(len(body) * 0.25))])
        dirty = np.vstack((body, noise))
        rough = (2.5, 2.0, math.radians(-35))
        result = refine(grid, dirty, rough)
        ok, reason = refine_confidence(result)
        self.assertTrue(ok, reason)
        err = abs(wrap(result['best_pose'][2] - true_pose[2]))
        self.assertLess(math.degrees(err), 5.0,
                        'noise pushed yaw off: %.1f deg' % math.degrees(err))

    def test_low_score_rejected(self):
        occ, res, origin = make_room()
        grid = MapGrid(occ, res, origin)
        body = np.asarray([[0.5, 0.0], [0.6, 0.1]])
        result = refine(grid, body, (2.5, 2.0, 0.0))
        ok, reason = refine_confidence(result)
        self.assertFalse(ok)
        self.assertEqual(reason, 'TOO_FEW_BEAMS')

    def test_yaw_only_keeps_position_locked(self):
        """原地扫朝向：只转朝向，(x, y) 必须和用户点的点完全一致。"""
        occ, res, origin = make_room()
        grid = MapGrid(occ, res, origin)
        true_pose = (2.5, 2.0, math.radians(-90))
        ranges, amin, inc, rmin, rmax = simulate_scan(grid, true_pose)
        body = scan_to_points(ranges, amin, inc, rmin, rmax, stride=2)
        # 用户点的位置精确，朝向粗给 0°
        rough = (2.5, 2.0, 0.0)
        result = refine_yaw_only(grid, body, rough,
                                 yaw_window=math.radians(180))
        ok, reason = refine_confidence(result)
        self.assertTrue(ok, reason)
        # 位置必须锁死，一点都不能动
        self.assertEqual(result['best_pose'][0], rough[0])
        self.assertEqual(result['best_pose'][1], rough[1])
        err = abs(wrap(result['best_pose'][2] - true_pose[2]))
        self.assertLess(math.degrees(err), 5.0,
                        'yaw error too large: %.1f deg' % math.degrees(err))

    def test_anchored_snaps_slightly_off_click(self):
        """点偏了十来厘米：应吸附回真实位置附近，且朝向对。"""
        occ, res, origin = make_room()
        grid = MapGrid(occ, res, origin)
        true_pose = (2.5, 2.0, math.radians(-50))
        ranges, amin, inc, rmin, rmax = simulate_scan(grid, true_pose)
        body = scan_to_points(ranges, amin, inc, rmin, rmax, stride=2)
        rough = (2.62, 1.90, 0.0)  # 点了偏约 14cm
        result = refine_pose_anchored(grid, body, rough,
                                      yaw_window=math.radians(180))
        ok, reason = refine_confidence(result)
        self.assertTrue(ok, reason)
        dist = math.hypot(result['best_pose'][0] - true_pose[0],
                          result['best_pose'][1] - true_pose[1])
        self.assertLess(dist, 0.12, 'snap too far: %.3f m' % dist)
        err = abs(wrap(result['best_pose'][2] - true_pose[2]))
        self.assertLess(math.degrees(err), 8.0)

    def test_anchored_rejects_click_on_wall(self):
        """点到墙上/地图外：附近无安全位置，必须明确失败，绝不硬算。"""
        occ, res, origin = make_room()
        grid = MapGrid(occ, res, origin)
        true_pose = (2.5, 2.0, math.radians(0))
        ranges, amin, inc, rmin, rmax = simulate_scan(grid, true_pose)
        body = scan_to_points(ranges, amin, inc, rmin, rmax, stride=2)
        # 直接点在角落墙里 (0.05, 0.05)，附近 35cm 全是墙
        rough = (0.05, 0.05, 0.0)
        result = refine_pose_anchored(grid, body, rough,
                                      yaw_window=math.radians(180))
        self.assertTrue(result.get('no_safe_pose'),
                        'click on wall must be rejected')


if __name__ == '__main__':
    unittest.main()
