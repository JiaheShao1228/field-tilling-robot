import sys
import math
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent / 'patrol_integration'))
from yaw_refine_core import MapGrid
from localisation_core import MotionLocalisation
from localisation_check import (agreement, acceptable, beam_endpoints,
                                range_fit, expected_ranges, verify, summary,
                                find_stationary_pose, AmbiguousLocalisation,
                                START_MIN_OK, START_MAX_BAD)


def make_room(width=5.0, height=4.0, resolution=0.05):
    """空房间 + 一根柱子（和 test_yaw_refine_core 同一套场景）。"""
    cols = int(width / resolution)
    rows = int(height / resolution)
    occ = np.zeros((rows, cols), dtype=np.int16)
    wall = max(2, int(0.10 / resolution))
    occ[:wall, :] = 100
    occ[-wall:, :] = 100
    occ[:, :wall] = 100
    occ[:, -wall:] = 100
    cy, cx = rows // 2, cols // 3
    r = int(0.15 / resolution)
    yy, xx = np.ogrid[:rows, :cols]
    occ[(yy - cy) ** 2 + (xx - cx) ** 2 <= r * r] = 100
    return occ, resolution, (0.0, 0.0, 0.0)


def simulate_scan(grid, pose, max_range=4.0, n=360):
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


def fit_at(grid, scan, pose, stride=2):
    ranges, amin, inc, rmin, rmax = scan
    points = beam_endpoints(ranges, amin, inc, rmin, rmax, stride=stride)
    return agreement(grid, points, pose)


def range_at(grid, scan, pose, stride=2):
    ranges, amin, inc, rmin, rmax = scan
    return range_fit(grid, ranges, amin, inc, pose, stride=stride)


class LocalisationCheckTest(unittest.TestCase):
    def setUp(self):
        occ, res, origin = make_room()
        self.grid = MapGrid(occ, res, origin)
        self.truth = (2.5, 2.0, math.radians(37))
        self.scan = simulate_scan(self.grid, self.truth)

    def test_true_pose_is_accepted(self):
        fit = fit_at(self.grid, self.scan, self.truth)
        self.assertIsNotNone(fit)
        self.assertGreater(fit['beams'], 100)
        self.assertTrue(acceptable(fit), fit)
        self.assertGreater(fit['hit'], 0.9)
        self.assertLess(fit['miss'], 0.05)

    def test_wrong_yaw_is_rejected(self):
        """朝向偏 60 度必须被拒——这正是 2026-11-25 真实故障的形态。"""
        bad = (self.truth[0], self.truth[1], self.truth[2] + math.radians(60))
        fit = fit_at(self.grid, self.scan, bad)
        self.assertIsNotNone(fit)
        self.assertFalse(acceptable(fit), fit)
        self.assertLess(fit['hit'], 0.5)

    # ---- 射线-距离判据（真正的放行依据） ----
    def test_range_fit_true_pose(self):
        fit = range_at(self.grid, self.scan, self.truth)
        self.assertIsNotNone(fit)
        self.assertGreater(fit['ok'], 0.85, fit)
        self.assertLess(fit['bad'], 0.05, fit)
        self.assertLess(fit['median'], 0.10, fit)
        self.assertTrue(acceptable(fit), fit)

    def test_range_fit_rejects_wrong_yaw(self):
        bad = (self.truth[0], self.truth[1], self.truth[2] + math.radians(60))
        fit = range_at(self.grid, self.scan, bad)
        self.assertIsNotNone(fit)
        self.assertFalse(acceptable(fit), fit)

    def test_range_fit_rejects_wrong_position(self):
        bad = (self.truth[0] + 1.0, self.truth[1] + 0.6, self.truth[2])
        fit = range_at(self.grid, self.scan, bad)
        self.assertIsNotNone(fit)
        self.assertFalse(acceptable(fit), fit)

    def test_expected_ranges_hit_wall(self):
        """右墙在 x=4.9，从 (4.4, 2.0) 朝正前，期望距离应接近 0.5。"""
        expected = expected_ranges(self.grid, np.asarray([0.0] * 3),
                                   (4.4, 2.0, 0.0))
        self.assertAlmostEqual(float(expected[0]), 0.5, delta=0.10)

    def test_range_fit_needs_enough_beams(self):
        scan = ([4.0] * 40, -math.pi, 0.01, 0.05, 4.0)
        self.assertIsNone(range_at(self.grid, scan, self.truth))

    def test_range_thresholds_have_margin(self):
        self.assertGreaterEqual(START_MIN_OK, 0.40)
        self.assertLessEqual(START_MIN_OK, 0.60)
        self.assertLessEqual(START_MAX_BAD, 0.30)

    # ---- verify()：AMCL 位姿附近有没有达标解 ----
    def test_verify_accepts_nearby_amcl_pose(self):
        """AMCL 停偏 25 cm / 6 度也要能通过（真实收敛点就是这样）。"""
        off = (self.truth[0] + 0.25, self.truth[1] - 0.05,
               self.truth[2] + math.radians(6))
        fit = verify(self.grid, self.scan[0], self.scan[1], self.scan[2], off)
        self.assertIsNotNone(fit, '搜索光束不足')
        self.assertTrue(acceptable(fit), fit)
        self.assertLessEqual(fit['drift_xy'], 0.30)
        self.assertGreater(fit['drift_xy'], 0.05)   # 确实被精修拉回来了

    def test_verify_rejects_pose_far_away(self):
        """3 米外的错位姿不能被"精修"救回来——窗口必须夹住。"""
        far = (self.truth[0] + 3.0, self.truth[1], self.truth[2])
        fit = verify(self.grid, self.scan[0], self.scan[1], self.scan[2], far)
        self.assertIsNotNone(fit)
        self.assertLessEqual(fit['drift_xy'], 0.30 + 1e-6)
        self.assertFalse(acceptable(fit), fit)

    def test_verify_never_moves_beyond_window(self):
        far = (self.truth[0], self.truth[1] + 2.0, self.truth[2] + math.pi)
        fit = verify(self.grid, self.scan[0], self.scan[1], self.scan[2], far)
        self.assertIsNotNone(fit)
        self.assertLessEqual(fit['drift_xy'], 0.30 + 1e-6)
        self.assertLessEqual(fit['drift_yaw'], math.radians(20) + 1e-6)

    def test_wrong_position_is_rejected(self):
        bad = (self.truth[0] + 1.5, self.truth[1] - 1.5, self.truth[2])
        fit = fit_at(self.grid, self.scan, bad)
        self.assertIsNotNone(fit)
        self.assertFalse(acceptable(fit), fit)

    def test_too_few_beams_gives_no_verdict(self):
        """光束太少时返回 None，不能当成'通过'也不能当成'失败'。"""
        scan = ([], -math.pi, 0.01, 0.05, 4.0)
        self.assertIsNone(fit_at(self.grid, scan, self.truth))
        self.assertFalse(acceptable(None))

    def test_outside_map_counts_as_miss(self):
        far = (50.0, 50.0, 0.0)
        fit = fit_at(self.grid, self.scan, far)
        self.assertIsNotNone(fit)
        self.assertEqual(fit['hit'], 0.0)
        self.assertEqual(fit['miss'], 1.0)
        self.assertFalse(acceptable(fit))

    def test_beam_endpoints_filter_invalid_ranges(self):
        ranges = [0.0, float('nan'), float('inf'), 0.05, 2.0, 9.9, 1.0]
        points = beam_endpoints(ranges, 0.0, 0.1, 0.05, 4.0)
        # 只留下 index 4（2.0 m，角 0.4 rad）和 index 6（1.0 m，角 0.6 rad）；
        # 0.0 / nan / inf / 0.05 / 9.9 都要被滤掉。
        self.assertEqual(len(points), 2)
        np.testing.assert_allclose(points[0], [2.0 * math.cos(0.4),
                                               2.0 * math.sin(0.4)], atol=1e-9)

    def test_summary_is_readable(self):
        fit = fit_at(self.grid, self.scan, self.truth)
        text = summary(fit)
        self.assertIn('%', text)
        self.assertIn('吻合', text)


class MotionLocalisationTest(unittest.TestCase):
    def setUp(self):
        self.check = MotionLocalisation()
        self.origin = (0., 0., 0.)
        self.good = {'ok': .90, 'bad': .03}
        for at in (0., .31, .62):
            self.check.update(self.origin, self.origin, at, at, self.good, True)
        self.assertTrue(self.check.ready)

    def test_jump_stops_before_a_new_scan_and_rejects_the_wrong_lock(self):
        moved = (.04, 0., .02)
        self.assertTrue(self.check.update(moved, moved, .62, .67, None, False))
        remote = (2., 0., .4)
        self.assertFalse(self.check.update(remote, moved, .62, .70, None, False))
        self.assertEqual(self.check.reason, 'AMCL_POSE_JUMP')
        for at in (1., 1.3, 1.6, 1.9):
            self.assertFalse(self.check.update(remote, moved, at, at, self.good, True))
        for at in (2., 2.31, 2.62):
            self.check.update(moved, moved, at, at, self.good, True)
        self.assertTrue(self.check.ready)

    def test_scan_mismatch_stops_after_three_distinct_scans(self):
        bad = {'ok': .38, 'bad': .36}
        for at in (.9, 1.1):
            self.assertTrue(self.check.update(self.origin, self.origin, at, at, bad, False))
            self.assertTrue(self.check.update(self.origin, self.origin, at, at+.03, bad, False))
        self.assertFalse(self.check.update(self.origin, self.origin, 1.4, 1.4, bad, False))
        self.assertEqual(self.check.reason, 'AMCL_SCAN_MISMATCH')


class AutomaticStationaryPoseTest(unittest.TestCase):
    def test_recovers_position_and_heading_in_rotated_map_frame(self):
        occupancy, resolution, origin = make_room(4.5, 3.5)
        base = MapGrid(occupancy, resolution, origin)
        truth = (1., .99, .41)
        scan = simulate_scan(base, truth, n=720)
        angle = .37
        rotated = MapGrid(occupancy, resolution, (2., -1., angle))
        x, y = truth[:2]
        expected = (2.+math.cos(angle)*x-math.sin(angle)*y,
                    -1.+math.sin(angle)*x+math.cos(angle)*y, truth[2]+angle)
        fit = find_stationary_pose(rotated, *scan, frames=[scan[0]]*6)
        self.assertLess(math.hypot(fit['pose'][0]-expected[0],
                                   fit['pose'][1]-expected[1]), .06)
        self.assertLess(abs(fit['pose'][2]-expected[2]), .06)

    def test_stays_ambiguous_in_symmetric_room(self):
        occupancy, resolution, origin = make_room(4.5, 3.5)
        occupancy[5:-5, 5:-5] = 0
        grid = MapGrid(occupancy, resolution, origin)
        scan = simulate_scan(grid, (1., .99, .41), n=720)
        with self.assertRaises(AmbiguousLocalisation):
            find_stationary_pose(grid, *scan, frames=[scan[0]]*6)


if __name__ == '__main__':
    unittest.main()
