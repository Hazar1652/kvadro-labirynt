import unittest

import numpy as np

from kvadro.gridmap import GridGeometry
from kvadro.planning import Planner, PlanSettings, first_blocked
from kvadro.smoothing import count_turns, path_length, smooth, thin

STAIRS = [(i // 2 * 0.1 + (i % 2) * 0.1, i // 2 * 0.1) for i in range(21)]


def everywhere(x, y):
    return True


class SmoothTest(unittest.TestCase):
    def test_off_keeps_points(self):
        pts, passes = smooth(STAIRS, everywhere, "off")
        self.assertEqual(passes, 0)
        self.assertTrue(np.allclose(pts, STAIRS))

    def test_once_is_single_pass_and_endpoints_fixed(self):
        pts, passes = smooth(STAIRS, everywhere, "once")
        self.assertEqual(passes, 1)
        self.assertTrue(np.allclose(pts[0], STAIRS[0]))
        self.assertTrue(np.allclose(pts[-1], STAIRS[-1]))
        self.assertFalse(np.allclose(pts, STAIRS))

    def test_full_converges_and_shortens(self):
        once, _ = smooth(STAIRS, everywhere, "once")
        full, passes = smooth(STAIRS, everywhere, "full")
        self.assertGreater(passes, 1)
        self.assertLess(path_length(full), path_length(once))
        self.assertLess(path_length(once), path_length(STAIRS))
        self.assertLess(count_turns(full), count_turns(STAIRS))

    def test_forbidden_points_do_not_move(self):
        pts, _ = smooth(STAIRS, lambda x, y: False, "full")
        self.assertTrue(np.allclose(pts, STAIRS))

    def test_short_path_and_bad_mode(self):
        pts, passes = smooth([(0, 0), (1, 1)], everywhere, "full")
        self.assertEqual(passes, 0)
        with self.assertRaises(ValueError):
            smooth(STAIRS, everywhere, "twice")


class PolylineTest(unittest.TestCase):
    def test_thin_removes_collinear(self):
        line = [(0, 0), (1, 0), (2, 0), (2, 1)]
        self.assertEqual(len(thin(line, 0.01)), 3)
        self.assertEqual(len(thin([(0, 0), (0, 0), (0, 0)], 0.01)), 2)

    def test_length_and_turns(self):
        self.assertAlmostEqual(path_length([(0, 0), (3, 4)]), 5.0)
        self.assertEqual(path_length([(1, 1)]), 0.0)
        self.assertEqual(count_turns([(0, 0), (1, 0), (1, 1), (2, 1)]), 2)
        self.assertEqual(count_turns([(0, 0), (1, 0)]), 0)


def corridor_map():
    geo = GridGeometry(0, 0, 0.05, 200, 200)
    cells = np.zeros((200, 200), dtype=np.int8)
    cells[:160, 98:102] = 100
    return geo, cells


class PlannerTest(unittest.TestCase):
    def test_plan_around_wall_keeps_clearance(self):
        geo, cells = corridor_map()
        plan = Planner(PlanSettings()).plan(cells, geo, (2.0, 2.0), (8.0, 2.0))
        self.assertTrue(plan.search.found)
        self.assertGreater(plan.length, 12.0)
        self.assertGreater(plan.points[:, 1].max(), 8.0)
        near_wall = np.abs(plan.points[:, 0] - 5.0)[plan.points[:, 1] < 7.9]
        self.assertGreaterEqual(near_wall.min(), 0.5)
        self.assertEqual(plan.search.transitions()[1], 0)

    def test_goal_close_to_wall_is_reachable(self):
        geo, cells = corridor_map()
        plan = Planner(PlanSettings()).plan(cells, geo, (2.0, 2.0), (4.55, 2.0))
        self.assertTrue(plan.search.found)
        self.assertTrue(np.allclose(plan.points[-1], (4.55, 2.0)))

    def test_no_path(self):
        geo, cells = corridor_map()
        cells[:, 98:102] = 100
        plan = Planner(PlanSettings()).plan(cells, geo, (2.0, 2.0), (8.0, 2.0))
        self.assertFalse(plan.search.found)
        self.assertEqual(len(plan.points), 0)

    def test_unknown_algorithm(self):
        with self.assertRaises(ValueError):
            Planner(PlanSettings(algorithm="Z"))

    def test_first_blocked(self):
        geo, cells = corridor_map()
        path = [(2.0, 2.0), (8.0, 2.0)]
        hit = first_blocked(path, cells, geo, margin=0.25)
        self.assertAlmostEqual(hit, 2.65, delta=0.05)
        self.assertIsNone(first_blocked(path, cells, geo, margin=0.25, ahead=2.0))
        self.assertIsNone(first_blocked([(1, 9), (9, 9)], cells, geo, margin=0.25))
        self.assertIsNone(first_blocked(path, cells, geo, 0.25, skip=4.0, ahead=1.0))


if __name__ == "__main__":
    unittest.main()
