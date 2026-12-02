import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent / 'patrol_integration'))
from point_route_core import ObstacleClock


class ObstacleClockTest(unittest.TestCase):
    def test_no_obstacle_allows_immediate_start_and_stays_clear(self):
        clock = ObstacleClock(clear_seconds=1.5)
        for moment in (0.0, 0.1, 1.5, 3.0):
            self.assertEqual(clock.update(False, moment)[0], 'CLEAR')

    def test_waits_for_obstacle(self):
        clock = ObstacleClock(clear_seconds=1.5)
        state, _ = clock.update(True, 10.0)
        self.assertEqual(state, 'WAIT')
        state, _ = clock.update(True, 25.0)  # 即使等很久也不绕行
        self.assertEqual(state, 'WAIT')

    def test_no_replan_ever(self):
        clock = ObstacleClock(clear_seconds=1.5)
        for t in range(100):
            state, _ = clock.update(True, 10.0 + t)
            self.assertNotEqual(state, 'REPLAN')

    def test_clear_hysteresis(self):
        clock = ObstacleClock(clear_seconds=1.5)
        clock.update(True, 10.0)
        # 障碍在 11.0 首次消失，计时从 11.0 开始
        state, remain = clock.update(False, 11.0)
        self.assertEqual(state, 'WAIT_CLEAR')
        self.assertAlmostEqual(remain, 1.5, places=1)
        # 11.0 + 1.0 = 12.0，还不够
        state, remain = clock.update(False, 12.0)
        self.assertEqual(state, 'WAIT_CLEAR')
        self.assertAlmostEqual(remain, 0.5, places=1)
        # 11.0 + 1.5 = 12.5 才恢复
        state, _ = clock.update(False, 12.5)
        self.assertEqual(state, 'CLEAR')
        self.assertEqual(clock.update(False, 12.6)[0], 'CLEAR')

    def test_obstacle_reappears_resets_clear(self):
        clock = ObstacleClock(clear_seconds=1.5)
        clock.update(True, 10.0)
        clock.update(False, 11.0)  # 开始计时
        state, _ = clock.update(True, 11.5)  # 障碍又出现
        self.assertEqual(state, 'WAIT')
        state, _ = clock.update(False, 12.0)  # 重新从 12.0 计时
        self.assertEqual(state, 'WAIT_CLEAR')
        state, _ = clock.update(False, 13.5)  # 12.0 + 1.5
        self.assertEqual(state, 'CLEAR')


    def test_brief_observation_gaps_do_not_reset_detour_wait(self):
        clock = ObstacleClock(clear_seconds=1.5)
        clock.update(True, 10.0)
        clock.update(False, 14.0)
        clock.update(True, 14.2)
        clock.update(False, 14.8)
        clock.update(True, 14.9)
        self.assertAlmostEqual(15.3 - clock.blocked_since, 5.0)
        clock.update(False, 16.0)
        self.assertEqual(clock.update(False, 17.5)[0], 'CLEAR')
        clock.update(True, 18.0)
        self.assertEqual(clock.blocked_since, 18.0)


if __name__ == '__main__':
    unittest.main()
