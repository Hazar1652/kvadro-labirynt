import math
import unittest

import numpy as np

from kvadro.search import ALGORITHMS, find_path, manhattan, octile, zero


def open_grid(h=10, w=10):
    return np.ones((h, w), dtype=bool)


class HeuristicTest(unittest.TestCase):
    def test_values(self):
        self.assertEqual(manhattan((0, 0), (3, 4)), 7)
        self.assertAlmostEqual(octile((0, 0), (3, 4)), 4 + (math.sqrt(2) - 1) * 3)
        self.assertEqual(zero((0, 0), (9, 9)), 0.0)

    def test_variant_three_is_four_connected_astar(self):
        algo = ALGORITHMS["A"]
        self.assertEqual(len(algo.moves), 4)
        self.assertIs(algo.heuristic, manhattan)
        self.assertEqual(algo.weight, 1.0)


class FindPathTest(unittest.TestCase):
    def test_straight_line(self):
        res = find_path(open_grid(), (0, 0), (0, 5))
        self.assertTrue(res.found)
        self.assertEqual(res.cells[0], (0, 0))
        self.assertEqual(res.cells[-1], (0, 5))
        self.assertEqual(res.cost, 5)

    def test_four_neighbours_never_go_diagonal(self):
        res = find_path(open_grid(), (0, 0), (6, 6))
        self.assertEqual(res.cost, 12)
        self.assertEqual(res.transitions(), (12, 0))

    def test_goes_around_wall(self):
        grid = open_grid()
        grid[0:9, 5] = False
        res = find_path(grid, (0, 0), (0, 9))
        self.assertTrue(res.found)
        self.assertTrue(all(grid[c] for c in res.cells))
        self.assertGreater(res.cost, 9)

    def test_no_path_when_closed(self):
        grid = open_grid()
        grid[:, 5] = False
        res = find_path(grid, (0, 0), (0, 9))
        self.assertFalse(res.found)
        self.assertGreater(res.expanded, 0)

    def test_start_or_goal_blocked_or_outside(self):
        grid = open_grid()
        grid[3, 3] = False
        self.assertFalse(find_path(grid, (3, 3), (0, 0)).found)
        self.assertFalse(find_path(grid, (0, 0), (3, 3)).found)
        self.assertFalse(find_path(grid, (0, 0), (20, 0)).found)

    def test_start_equals_goal(self):
        res = find_path(open_grid(), (2, 2), (2, 2))
        self.assertEqual(res.cells, [(2, 2)])
        self.assertEqual(res.cost, 0)

    def test_extra_cost_pushes_path_away(self):
        extra = np.zeros((5, 9))
        extra[2, 1:8] = 10.0
        res = find_path(open_grid(5, 9), (2, 0), (2, 8), extra_cost=extra)
        self.assertNotIn((2, 4), res.cells)

    def test_diagonal_cannot_cut_corner(self):
        grid = open_grid(3, 3)
        grid[0, 1] = False
        grid[1, 0] = False
        res = find_path(grid, (0, 0), (1, 1), ALGORITHMS["B"])
        self.assertFalse(res.found)

    def test_dijkstra_expands_more_than_astar(self):
        a = find_path(open_grid(30, 30), (0, 0), (29, 29), ALGORITHMS["B"])
        d = find_path(open_grid(30, 30), (0, 0), (29, 29), ALGORITHMS["D"])
        self.assertAlmostEqual(a.cost, d.cost)
        self.assertGreater(d.expanded, a.expanded)


if __name__ == "__main__":
    unittest.main()
