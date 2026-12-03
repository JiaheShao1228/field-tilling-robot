import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent / 'patrol_integration'))
from point_route_core import (FixedGrid, ObstacleClock, inflate, limit_step,
                              route_obstacles)


class FixedPointRouteTest(unittest.TestCase):
    def setUp(self):
        self.map = np.zeros((80, 100), dtype=np.int8)
        self.grid = FixedGrid(self.map, .05, (0, 0, 0))

    def test_only_obstacle_on_remaining_route_is_marked(self):
        path, state = self.grid.plan((1, 2), (3, 2))
        self.assertEqual(state, 'PLANNED')
        marks, gap = route_obstacles(path, (1, 2, 0), [(1.40, 2), (1.4, 2.8)])
        self.assertEqual(len(marks), 1)
        self.assertAlmostEqual(gap, .27, delta=.04)

    def test_local_inflation_matches_full_map_near_edges_and_after_obstacle_leaves(self):
        instances = [[(0, 38), (0, 38), (3, 43)], [(43, 95), (45, 99)], []]
        for cells in instances:
            full_map = np.zeros_like(self.map, dtype=bool)
            for cell in cells:
                full_map[cell] = True
            points = [self.grid.world(cell) for cell in cells]
            expected = self.grid.static_safe & ~inflate(full_map, .22 / self.grid.resolution)
            np.testing.assert_array_equal(self.grid.safe_with(points), expected)

    def test_obstacle_waits_forever_without_detour(self):
        # 用户要求：地图外突然出现的障碍只停车等待，不绕行。
        original = self.map.copy()
        self.grid.plan((1, 2), (3, 2))
        wait = ObstacleClock(clear_seconds=1.5)
        self.assertEqual(wait.update(True, 10)[0], 'WAIT')
        self.assertEqual(wait.update(True, 19.9)[0], 'WAIT')
        # 等再久也不 REPLAN，永不追着会动的障碍绕行。
        self.assertEqual(wait.update(True, 100)[0], 'WAIT')
        np.testing.assert_array_equal(self.map, original)
        # 障碍消失后需连续 1.5 s 干净才恢复（迟滞）。
        self.assertEqual(wait.update(False, 101)[0], 'WAIT_CLEAR')
        self.assertEqual(wait.update(False, 102.5)[0], 'CLEAR')

    def test_no_safe_route_stays_stopped(self):
        blocked = self.map.copy()
        blocked[:, 45:55] = 100
        grid = FixedGrid(blocked, .05, (0, 0, 0))
        path, state = grid.plan((1, 2), (4, 2))
        self.assertFalse(path)
        self.assertEqual(state, 'NO_SAFE_ROUTE')

    def test_swept_departure_can_leave_temporary_padding_only(self):
        start, goal = (1.025, 2.025), (3.025, 2.025)
        obstacle = (1.225, 2.025)
        self.assertEqual(self.grid.plan(start, goal, [obstacle],
                                       strict_endpoints=True)[1], 'START_OCCUPIED')
        self.assertFalse(self.grid.plan(start, goal, [obstacle], strict_endpoints=True,
                                        first_step_free=lambda point: False)[0])
        path, reason = self.grid.plan(start, goal, [obstacle], strict_endpoints=True,
                                      first_step_free=lambda point: point[0]<start[0])
        self.assertEqual(reason, 'PLANNED')
        self.assertEqual(path[0], start)
        self.assertLess(path[1][0], start[0])
        self.assertTrue(self.grid.safe_with([obstacle])[self.grid.cell(path[1])])
        self.map[40, 20] = 100
        blocked = FixedGrid(self.map, .05, (0, 0, 0))
        self.assertEqual(blocked.plan(start, goal, [obstacle], strict_endpoints=True,
                                      first_step_free=lambda point: True)[1], 'START_OCCUPIED')

    def test_virtual_scan_boundary_blocks_glass_visible_goal(self):
        original = self.map.copy()
        region = [(0.2, .2), (2.6, .2), (2.6, 3.8), (.2, 3.8)]
        grid = FixedGrid(self.map, .05, (0, 0, 0), region_polygon=region)
        path, state = grid.plan((1.0, 2.0), (3.2, 2.0))
        self.assertFalse(path)
        self.assertEqual(state, 'GOAL_OCCUPIED')
        np.testing.assert_array_equal(self.map, original)

    def test_start_one_cell_inside_wall_snaps_and_plans(self):
        # AMCL 车位偏进墙格一格时仍应能规划，并从真实车位接出路径。
        self.map[38:42, 18:22] = 100
        grid = FixedGrid(self.map, .05, (0, 0, 0))
        path, state = grid.plan((.95, 2.0), (3.0, 2.0))
        self.assertEqual(state, 'PLANNED')
        self.assertTrue(path)
        self.assertAlmostEqual(path[0][0], .95, places=2)
        self.assertAlmostEqual(path[0][1], 2.0, places=2)

    def test_goal_one_cell_inside_wall_snaps_and_plans(self):
        self.map[38:42, 58:62] = 100
        grid = FixedGrid(self.map, .05, (0, 0, 0))
        path, state = grid.plan((1.0, 2.0), (3.0, 2.0))
        self.assertEqual(state, 'PLANNED')
        self.assertTrue(path)
        # 终点被吸附到可达的安全格，不会停在墙里。
        self.assertTrue(grid.static_safe[grid.cell(path[-1])])

    def test_exact_goal_keeps_real_return_point(self):
        # 回起点段必须落在原始坐标上，不能被吸附到 60cm 内的安全格。
        self.map[38:42, 58:62] = 100
        grid = FixedGrid(self.map, .05, (0, 0, 0))
        goal = (3.0, 2.0)
        path, state = grid.plan((1.0, 2.0), goal, exact_goal=True)
        self.assertEqual(state, 'PLANNED')
        self.assertTrue(path)
        self.assertAlmostEqual(grid.planned_goal[0], goal[0], places=6)
        self.assertAlmostEqual(grid.planned_goal[1], goal[1], places=6)
        self.assertAlmostEqual(path[-1][0], goal[0], places=6)
        self.assertAlmostEqual(path[-1][1], goal[1], places=6)

    def test_goal_behind_wall_is_not_snapped_to_the_other_side(self):
        walled = self.map.copy()
        walled[:, 58:62] = 100
        grid = FixedGrid(walled, .05, (0, 0, 0))
        path, state = grid.plan((1.0, 2.0), (3.0, 2.0))
        self.assertEqual(state, 'PLANNED')
        # 路径只能在墙的起点一侧结束，不会穿到墙后。
        self.assertTrue(all(point[0] < 2.9 for point in path))
        self.assertLess(grid.planned_goal[0], 2.9)


class SpeedRampTest(unittest.TestCase):
    def test_ramps_instead_of_jumping_to_top_speed(self):
        # 0.30 m/s^2、10 Hz：每拍最多 +0.03 m/s，不会从 0 直接跳到 0.12。
        command = (0., 0.)
        steps = []
        for _ in range(10):
            command = limit_step(command, (0.12, 0.45), .1)
            steps.append(round(command[0], 3))
        self.assertEqual(steps[:4], [0.03, 0.06, 0.09, 0.12])
        self.assertEqual(command[0], 0.12)
        self.assertLessEqual(command[1], .45)

    def test_ramps_down_symmetrically(self):
        command = limit_step((0.12, 0.45), (0., 0.), .1)
        self.assertAlmostEqual(command[0], 0.09, places=6)
        self.assertAlmostEqual(command[1], 0.30, places=6)

    def test_handles_zero_and_silly_dt(self):
        self.assertEqual(limit_step((0., 0.), (0.12, 0.45), 0.), (0., 0.))
        self.assertEqual(limit_step((0., 0.), (0.12, 0.45), -.5), (0., 0.))
        linear, angular = limit_step((0., 0.), (0.12, 0.45), 5.)
        self.assertEqual((linear, angular), (0.12, 0.45))


if __name__ == '__main__':
    unittest.main()
