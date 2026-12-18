import math
import unittest

import numpy as np

from kvadro.tracking import PathTracker, limit_change, nearest_in_direction, speed_profile

L_PATH = [(0, 0), (2, 0), (2, 2)]


class TrackerTest(unittest.TestCase):
    def test_projection_and_progress_only_grows(self):
        t = PathTracker(L_PATH)
        s, d = t.project(1.0, 0.1)
        self.assertAlmostEqual(s, 1.0)
        self.assertAlmostEqual(d, 0.1)
        s, _ = t.project(0.2, 0.0)
        self.assertAlmostEqual(s, 1.0)

    def test_point_at_clamps(self):
        t = PathTracker(L_PATH)
        self.assertEqual(t.total, 4.0)
        self.assertTrue(np.allclose(t.point_at(3.0), (2, 1)))
        self.assertTrue(np.allclose(t.point_at(-1), (0, 0)))
        self.assertTrue(np.allclose(t.point_at(10), (2, 2)))
        self.assertTrue(np.allclose(t.goal, (2, 2)))

    def test_bend(self):
        t = PathTracker(L_PATH)
        self.assertGreater(t.bend_ahead(1.7, 1.5), 1.4)
        self.assertAlmostEqual(t.bend_ahead(0.0, 0.5), 0.0)
        self.assertEqual(PathTracker([(0, 0), (0, 0), (1, 0)]).bend_ahead(0.0), 0.0)

    def test_duplicate_points(self):
        t = PathTracker([(0, 0), (0, 0), (1, 0)])
        self.assertTrue(np.allclose(t.point_at(0.0), (0, 0)))
        s, _ = t.project(0.5, 0.0)
        self.assertAlmostEqual(s, 0.5)


class SpeedTest(unittest.TestCase):
    def test_never_above_limit(self):
        for rem in (0.1, 0.5, 1, 5, 50):
            for bend in (0, 0.5, 1.5, 3.1):
                self.assertLessEqual(speed_profile(rem, bend, 0.8, 0.1, 0.5), 0.8 + 1e-9)

    def test_slows_near_end_and_in_turns(self):
        self.assertAlmostEqual(speed_profile(10, 0, 0.8, 0.1, 0.5), 0.8)
        self.assertLess(speed_profile(0.3, 0, 0.8, 0.1, 0.5), 0.8)
        self.assertLess(speed_profile(10, math.pi / 2, 0.8, 0.1, 0.5), 0.5)
        self.assertEqual(speed_profile(0.01, 0, 0.8, 0.1, 0.5), 0.0)
        self.assertEqual(speed_profile(10, math.pi, 0.8, 0.1, 0.5), 0.2)

    def test_limit_change(self):
        out = limit_change((0, 0), (1, 0), 0.1)
        self.assertTrue(np.allclose(out, (0.1, 0)))
        self.assertTrue(np.allclose(limit_change((0, 0), (0.05, 0), 0.1), (0.05, 0)))


class LidarConeTest(unittest.TestCase):
    def test_nearest_in_cone(self):
        n = 360
        ranges = [5.0] * n
        ranges[180] = 0.5
        ranges[270] = 0.3
        args = (-math.pi, 2 * math.pi / n)
        self.assertAlmostEqual(nearest_in_direction(ranges, *args, 0.0, 0.0, 0.2), 0.5)
        self.assertAlmostEqual(nearest_in_direction(ranges, *args, 0.0, math.pi / 2, 0.2), 0.3)
        self.assertAlmostEqual(nearest_in_direction(ranges, *args, math.pi / 2, math.pi / 2, 0.2),
                               0.5)

    def test_empty_cone(self):
        self.assertEqual(nearest_in_direction([float("inf")] * 4, 0, 0.1, 0, 0, 0.5), math.inf)


if __name__ == "__main__":
    unittest.main()
