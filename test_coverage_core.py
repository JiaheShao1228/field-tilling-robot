import sys
import math
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent / 'patrol_integration'))
from coverage_core import CoverageGrid, skip_span, safe_sigma
from patrol_core import make_lanes, Scheduler, configure_working_region, finish_targets


def make_room(width=6.0, height=4.0, resolution=0.05):
    cols, rows = int(width / resolution), int(height / resolution)
    occ = np.zeros((rows, cols), dtype=np.int16)
    wall = max(2, int(0.15 / resolution))
    occ[:wall, :] = 100
    occ[-wall:, :] = 100
    occ[:, :wall] = 100
    occ[:, -wall:] = 100
    return occ, resolution, (0.0, 0.0, 0.0)


def make_home_route(lanes, scheduler, home):
    """模拟 coverage_mission：逐条工作行走完后拼一条回起点目标。"""
    route = []
    pose = home
    while True:
        item = scheduler.choose(pose, 0.0)
        if item is None:
            break
        route.append(tuple(item['end']))
        scheduler.complete(item['lane'])
        pose = item['end']
    route.append(tuple(home[:2]))  # 最后回起点
    return route


class CoverageMissionTest(unittest.TestCase):
    def test_snake_uses_both_ends_and_fill_does_not_fake_progress(self):
        occ, res, origin = make_room(3.0, 2.0)
        grid = CoverageGrid(occ, res, origin, start_xy=(.8, .8),
                            clearance=.30, coverage_radius=.119, spacing=.20)
        configure_working_region(grid, .30)
        lanes = make_lanes(grid, spacing=.20, phase=1)
        scheduler = Scheduler(lanes)
        route = []
        pose = (.8, .8)
        while True:
            item = scheduler.choose(pose, 0.0)
            if item is None:
                break
            route.extend((item['start'], item['end']))
            scheduler.complete(item['lane'])
            pose = item['end']
        self.assertEqual(len(route), 2*len(lanes))
        self.assertGreater(len(route), 4)
        first_direction = route[1][0]-route[0][0]
        next_direction = route[3][0]-route[2][0]
        self.assertLess(first_direction*next_direction, 0)
        fill = finish_targets(grid, route, (.8, .8))
        self.assertGreaterEqual(len(fill), 0)
        self.assertEqual(grid.visited.sum(), 0)

    def test_lanes_generated_and_spacing(self):
        occ, res, origin = make_room()
        grid = CoverageGrid(occ, res, origin, start_xy=(1.0, 0.5),
                            clearance=0.24, coverage_radius=0.119, spacing=0.35)
        lanes = make_lanes(grid, spacing=0.35)
        self.assertGreater(len(lanes), 3, 'too few lanes')
        # 工作行应大致水平、行距约 0.35 m
        centers = sorted(set(round(lane['a'][1], 2) for lane in lanes))
        self.assertGreater(len(centers), 3)
        for lane in lanes:
            self.assertLess(abs(lane['a'][1] - lane['b'][1]), 0.05)

    def test_serpentine_order(self):
        occ, res, origin = make_room()
        grid = CoverageGrid(occ, res, origin, start_xy=(1.0, 0.5),
                            clearance=0.24, spacing=0.35)
        lanes = make_lanes(grid, spacing=0.35)
        scheduler = Scheduler(lanes)
        seen = []
        while True:
            item = scheduler.choose((1.0, 0.5), 0.0)
            if item is None:
                break
            seen.append(item['yaw'])
            scheduler.complete(item['lane'])
        # 相邻工作行方向应交替（yaw 相差约 pi）
        flips = 0
        for a, b in zip(seen, seen[1:]):
            if abs(abs(a - b) - math.pi) < 0.3:
                flips += 1
        self.assertGreater(flips, 0, 'expected serpentine direction flips')

    def test_home_is_last_waypoint(self):
        occ, res, origin = make_room()
        grid = CoverageGrid(occ, res, origin, start_xy=(1.0, 0.5),
                            clearance=0.24, spacing=0.35)
        lanes = make_lanes(grid, spacing=0.35)
        scheduler = Scheduler(lanes)
        home = (1.0, 0.5, 0.0)
        route = make_home_route(lanes, scheduler, home)
        self.assertEqual(len(route), len(lanes) + 1)
        self.assertAlmostEqual(route[-1][0], home[0], places=2)
        self.assertAlmostEqual(route[-1][1], home[1], places=2)

    def test_all_lanes_visited_before_home(self):
        occ, res, origin = make_room()
        grid = CoverageGrid(occ, res, origin, start_xy=(1.0, 0.5),
                            clearance=0.24, spacing=0.35)
        lanes = make_lanes(grid, spacing=0.35)
        scheduler = Scheduler(lanes)
        route = make_home_route(lanes, scheduler, (1.0, 0.5, 0.0))
        self.assertTrue(scheduler.pass_complete, 'scheduler did not finish')

    def test_start_just_outside_boundary_snaps_inside(self):
        # AMCL 可能把车心报在手画边界外几厘米：应吸附到最近的自由格，
        # 而不是整个预览报 LANES_ERROR。
        occ = np.zeros((80, 80), dtype=np.int8)
        polygon = [(.50, .50), (3.50, .50), (3.50, 3.50), (.50, 3.50)]
        grid = CoverageGrid(occ, .05, (0, 0, 0), start_xy=(.35, 2.0),
                            clearance=.25, spacing=.20, polygon=polygon,
                            near_boundary_start=True)
        self.assertGreater(grid.start_snap_distance, 0.)
        self.assertTrue(grid.contains_operating(2.0, 2.0))
        self.assertGreater(len(make_lanes(grid, spacing=.20)), 0)

    def test_start_far_outside_boundary_fails_clearly(self):
        occ = np.zeros((80, 80), dtype=np.int8)
        polygon = [(1.50, 1.50), (3.50, 1.50), (3.50, 3.50), (1.50, 3.50)]
        with self.assertRaises(ValueError):
            CoverageGrid(occ, .05, (0, 0, 0), start_xy=(.30, .30),
                         clearance=.25, spacing=.20, polygon=polygon,
                         near_boundary_start=True)

    def test_finish_targets_never_raises(self):
        # 补扫凑不齐时只能少补，不能抛错把预览卡死。
        occ, res, origin = make_room(3.0, 2.0)
        grid = CoverageGrid(occ, res, origin, start_xy=(.8, .8),
                            clearance=.30, coverage_radius=.119, spacing=.20)
        fill = finish_targets(grid, [], (.8, .8), max_targets=0, target=1.0)
        self.assertEqual(fill, [])

    def test_skip_span_drops_the_whole_blocked_lane(self):
        # 弓字路线：每条工作行是 起点+终点 两个同朝向目标，最后一个是 home。
        route = [(0., 0., 0.), (2., 0., 0.),
                 (2., 1., math.pi), (0., 1., math.pi),
                 (0., 0., 0.)]
        self.assertEqual(skip_span(route, 0), 2)   # 行起点被挡：整行都跳过
        self.assertEqual(skip_span(route, 1), 1)   # 行终点被挡：只跳该点
        self.assertEqual(skip_span(route, 2), 2)   # 第二条行起点：整行跳过
        self.assertEqual(skip_span(route, 3), 1)   # 行终点
        self.assertEqual(skip_span(route, 4), 0)   # 回起点永远不跳过

    def test_skip_span_keeps_mop_up_points_separate(self):
        # 补扫点间距很小，不应被当成一条完整工作行成对跳过。
        route = [(0., 0., 0.), (.2, 0., 0.), (.4, 0., 0.), (0., 0., 0.)]
        self.assertEqual(skip_span(route, 0), 1)
        self.assertEqual(skip_span(route, 1), 1)

    def test_skip_span_handles_edges(self):
        self.assertEqual(skip_span([], 0), 0)
        self.assertEqual(skip_span([(0., 0., 0.)], 0), 0)
        self.assertEqual(skip_span([(0., 0., 0.), (1., 0., 0.)], 5), 0)
        self.assertEqual(skip_span([(0., 0., 0.)], 0, protect_last=False), 1)


class CovarianceTest(unittest.TestCase):
    def test_micro_negative_is_clamped(self):
        # AMCL 偶尔给出 -4e-9 这类数值噪声，不能抛 math domain error。
        self.assertEqual(safe_sigma(-4e-9), 0.)
        self.assertAlmostEqual(safe_sigma(.0025), .05)

    def test_nan_and_large_negative_rejected(self):
        self.assertIsNone(safe_sigma(float('nan')))
        self.assertIsNone(safe_sigma(-.01))

    def test_bad_type_rejected(self):
        self.assertIsNone(safe_sigma(None))
        self.assertIsNone(safe_sigma('x'))


if __name__ == '__main__':
    unittest.main()
