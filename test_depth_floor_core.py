import sys
import unittest
import random
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent / 'patrol_integration'))
from depth_floor_core import FloorTracker, fit_floor, raised_points


class LowObstacleTest(unittest.TestCase):
    def test_raised_object_above_measured_floor(self):
        pitch = np.deg2rad(26)
        normal = np.array([0., -np.cos(pitch), -np.sin(pitch)])
        height = .25
        rng = random.Random(5)
        z = np.asarray([rng.uniform(.55, 1.4) for _ in range(1000)])
        x = np.asarray([rng.uniform(-.5, .5) for _ in range(1000)])
        y = -(height+normal[2]*z)/normal[1]
        floor = np.column_stack((x, y, z))
        floor += np.asarray([[rng.gauss(0, .002) for _ in range(3)]
                             for _ in range(1000)])
        ball = floor[:80].copy()
        ball[:, 0] = [rng.uniform(-.05, .05) for _ in range(len(ball))]
        ball[:, 2] = [rng.uniform(.65, .75) for _ in range(len(ball))]
        ball[:, 1] = -(height+normal[2]*ball[:, 2]) / normal[1]
        ball += normal*.12
        points = np.vstack((floor, ball))
        fit = fit_floor(points)
        self.assertIsNotNone(fit)
        tracker = FloorTracker()
        for _ in range(7):
            plane = tracker.update(fit)
        self.assertIsNotNone(plane)
        obstacles = raised_points(points, plane, (.115, 0))
        self.assertGreater(len(obstacles), 20)
        self.assertTrue(np.all(obstacles[:, 2] >= .08))


if __name__ == '__main__':
    unittest.main()
