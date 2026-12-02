"""刹车距离回归测试：用车头前缘距离表达，避免把 horizon(秒) 误读成米。"""
import sys
import math
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent / 'patrol_integration'))
from gate_core import emergency_command
from map_guard import HazardMemory, KnownMap

BODY_HALF_LENGTH = .130
CMD = (0.05, 0.0, 0.0)
MEASURED = (0.0, 0.0, 0.0)
OBSERVED = [True] * 72
AGE = 0.1
SPEED = 0.05
TURN = 0.30


def first_brake_distance(fn, lo=0.01, hi=0.60, step=0.005):
    """从远到近扫一个障碍，返回首次触发刹车的距离(米)。"""
    pos = np.arange(hi, lo, -step)
    for d in np.arange(hi, lo, -step):
        _, reason = fn(float(d))
        if reason.startswith('BRAKE'):
            return float(d)
    return 0.0


class BrakeDistanceTest(unittest.TestCase):
    def test_neighbouring_clear_returns_confirm_missing_centre_ray(self):
        memory = HazardMemory()
        ranges = np.full(360, np.inf)
        ranges[[359, 1]] = .8

        def update(stamp, points=()):
            memory.update(points, (0., 0.), 0., ranges, 0.,
                          math.pi/180., .08, 8., scan_stamp=stamp)

        update(1.0, [(0.26, 0.)])
        update(1.1)
        update(1.1)
        self.assertEqual(len(memory.points), 1)
        update(1.2)
        self.assertEqual(len(memory.points), 0)

    def test_uncertain_or_nearby_returns_keep_the_obstacle(self):
        for centre, flank in ((np.inf, np.inf), (np.inf, .21),
                              (-np.inf, .8), (.25, .8)):
            with self.subTest(centre=centre, flank=flank):
                memory = HazardMemory()
                ranges = np.full(360, np.inf)
                ranges[359], ranges[0], ranges[1] = .8, centre, flank
                for stamp, points in ((1.0, [(0.26, 0.)]), (1.1, ()), (1.2, ())):
                    memory.update(points, (0., 0.), 0., ranges, 0.,
                                  math.pi/180., .08, 8., scan_stamp=stamp)
                self.assertEqual(len(memory.points), 1)

    def test_radar_brake_distance_is_close(self):
        # 车头前缘 0.130 + 前向 0.15 = 从雷达中心约 0.28 m 处开始刹车。
        def radar(d):
            return emergency_command(np.array([[d, 0.0]]), CMD, MEASURED,
                                     OBSERVED, AGE, SPEED, TURN)
        dist = first_brake_distance(radar)
        self.assertTrue(0.27 <= dist <= 0.29,
                        'radar brake distance unexpected: %.3f' % dist)

    def test_automatic_scan_radar_gap_matches_launch_parameter(self):
        # 自动扫描显式传入 stop_gap=15 cm；高障碍在阈值外可前进，进入后停车。
        for gap, should_brake in ((.16, False), (.15, True), (.14, True)):
            _, reason = emergency_command(
                np.array([[BODY_HALF_LENGTH + gap, 0.0]]), CMD, MEASURED,
                OBSERVED, AGE, SPEED, TURN, stop_gap=.15)
            self.assertEqual(reason.startswith('BRAKE'), should_brake)

    def test_side_and_rear_obstacles_never_brake(self):
        # 侧面、后面贴得再近也不影响前进；只有车头正前方 15cm 才算。
        for point in ((0.10, 0.20), (0.10, -0.20), (-0.14, 0.0),
                      (-0.05, 0.0), (0.0, 0.135)):
            out, reason = emergency_command(
                np.array([point]), CMD, MEASURED, OBSERVED, AGE, SPEED, TURN)
            self.assertFalse(reason.startswith('BRAKE'),
                             'point %s should not brake, got %s' %
                             (point, reason))

    def test_chicken_stops_at_stop_gap_front_edge(self):
        for gap in (0.10, 0.15, 0.20):
            def chicken(d):
                return emergency_command(np.empty((0, 2)), CMD, MEASURED,
                                         OBSERVED, AGE, SPEED, TURN,
                                         depth_points=np.array([[d, 0.0]]),
                                         stop_gap=gap)
            dist = first_brake_distance(chicken)
            expected = BODY_HALF_LENGTH + gap
            self.assertAlmostEqual(dist, expected, delta=0.02,
                                   msg='gap %.2f: got %.3f want %.3f' %
                                   (gap, dist, expected))

    def test_chicken_corner_does_not_brake(self):
        # 深度点在车侧很远处，不在车头走廊内，不应触发小鸡刹车。
        out, reason = emergency_command(
            np.empty((0, 2)), CMD, MEASURED, OBSERVED, AGE, SPEED, TURN,
            depth_points=np.array([[0.20, 0.9]]), stop_gap=0.15)
        self.assertFalse(reason.startswith('BRAKE'))

    def test_stop_gap_none_keeps_legacy_behavior(self):
        # 不传 stop_gap 时必须与历史版本完全一致（无深度刹车）。
        out, reason = emergency_command(
            np.empty((0, 2)), CMD, MEASURED, OBSERVED, AGE, SPEED, TURN,
            depth_points=np.array([[0.20, 0.0]]), stop_gap=None)
        self.assertEqual(reason, 'PASS')

    def test_map_wall_brake_distance(self):
        res, half = 0.05, 3.0
        n = int(2 * half / res)
        base = np.zeros((n, n), dtype=np.int8)
        def wall(d):
            m = base.copy()
            col = int((d + half) / res)
            m[:, col:col + 3] = 100
            km = KnownMap(m, res, (-half, -half, 0.0))
            return km.filter_motion((0., 0., 0.), CMD, MEASURED, AGE, .055)
        dist = first_brake_distance(wall)
        self.assertTrue(0.17 <= dist <= 0.23,
                        'map wall brake distance unexpected: %.3f' % dist)

    def test_chicken_brake_with_map_context(self):
        # 实车路径：有地图 context 时 checked_command 也必须让深度点触发刹车。
        from map_guard import checked_command
        res, half = 0.05, 3.0
        n = int(2 * half / res)
        km = KnownMap(np.zeros((n, n), dtype=np.int8), res, (-half, -half, 0.0))
        ctx = dict(map=km, pose=(0., 0., 0.), margin=.055,
                   observed=[True] * 72, speed_limit=SPEED)
        out, reason, _ = checked_command(
            [], CMD, MEASURED, OBSERVED, AGE, SPEED, TURN, ctx,
            depth_points=np.array([[0.23, 0.0]]), stop_gap=0.15)
        self.assertEqual(reason, 'BRAKE_CHICKEN')


if __name__ == '__main__':
    unittest.main()
