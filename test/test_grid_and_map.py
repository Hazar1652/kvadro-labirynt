import math
import unittest

import numpy as np

from kvadro import gridmap
from kvadro.gridmap import GridGeometry, coarsen, disk_offsets, inflate, relax_around
from kvadro.occupancy import LogOddsMap


class GeometryTest(unittest.TestCase):
    def setUp(self):
        self.g = GridGeometry(-1.0, -2.0, 0.1, 40, 30)

    def test_cell_and_back(self):
        r, c = self.g.cell_of(0.05, 0.05)
        self.assertEqual((r, c), (20, 10))
        x, y = self.g.center_of(r, c)
        self.assertAlmostEqual(x, 0.05)
        self.assertAlmostEqual(y, 0.05)

    def test_negative_side_uses_floor(self):
        self.assertEqual(self.g.cell_of(-1.05, -2.01), (-1, -1))
        self.assertFalse(self.g.contains(-1, -1))
        self.assertTrue(self.g.contains(29, 39))
        self.assertFalse(self.g.contains(30, 0))

    def test_coarser(self):
        c = self.g.coarser(2)
        self.assertEqual((c.width, c.height, c.resolution), (20, 15, 0.2))


class MaskTest(unittest.TestCase):
    def test_coarsen_rules(self):
        cells = np.array([[0, 0, -1, -1],
                          [0, 100, -1, -1],
                          [0, 0, -1, 0],
                          [0, 0, -1, -1]], dtype=np.int8)
        out = coarsen(cells, 2)
        self.assertEqual(out[0, 0], gridmap.OCCUPIED)
        self.assertEqual(out[0, 1], gridmap.UNKNOWN)
        self.assertEqual(out[1, 1], 0)
        self.assertTrue((coarsen(cells, 1) == cells).all())

    def test_disk(self):
        self.assertEqual(len(disk_offsets(0)), 1)
        self.assertEqual(len(disk_offsets(1)), 5)

    def test_inflate_radius(self):
        m = np.zeros((11, 11), dtype=bool)
        m[5, 5] = True
        out = inflate(m, 3)
        self.assertTrue(out[5, 8])
        self.assertFalse(out[5, 9])
        self.assertFalse(out[8, 8])
        self.assertTrue((inflate(np.zeros((3, 3), bool), 2) == False).all())

    def test_relax_only_near_centers(self):
        strict = np.ones((10, 10), dtype=bool)
        loose = np.zeros((10, 10), dtype=bool)
        out = relax_around(strict, loose, [(0, 0)], 2)
        self.assertFalse(out[0, 0])
        self.assertFalse(out[2, 0])
        self.assertTrue(out[3, 3])


class LogOddsTest(unittest.TestCase):
    def make(self):
        return LogOddsMap(GridGeometry(-5, -5, 0.1, 100, 100))

    def scan_with_wall(self, distance, n=360):
        return [distance] * n, -math.pi, 2 * math.pi / n

    def test_unknown_before_scan(self):
        self.assertTrue((self.make().cells() == gridmap.UNKNOWN).all())

    def test_wall_ring_and_free_inside(self):
        m = self.make()
        ranges, a0, da = self.scan_with_wall(2.0)
        m.add_scan(0.0, 0.0, 0.0, ranges, a0, da, 0.1, 10.0)
        cells = m.cells()
        g = m.geo
        self.assertEqual(cells[g.cell_of(2.0, 0.0)], gridmap.OCCUPIED)
        self.assertEqual(cells[g.cell_of(1.0, 0.0)], 0)
        self.assertEqual(cells[g.cell_of(0.0, -1.0)], 0)
        self.assertEqual(cells[g.cell_of(3.0, 0.0)], gridmap.UNKNOWN)

    def test_no_echo_clears_up_to_use_range(self):
        m = self.make()
        m.add_scan(0.0, 0.0, 0.0, [math.inf] * 8, -math.pi, math.pi / 4, 0.1, 10.0, use_range=3.0)
        cells = m.cells()
        self.assertEqual(cells[m.geo.cell_of(2.5, 0.0)], 0)
        self.assertEqual((cells == gridmap.OCCUPIED).sum(), 0)

    def test_obstacle_appears_and_then_cleared(self):
        m = self.make()
        far, a0, da = self.scan_with_wall(3.0)
        for _ in range(5):
            m.add_scan(0, 0, 0, far, a0, da, 0.1, 10.0)
        cell = m.geo.cell_of(1.0, 0.0)
        self.assertEqual(m.cells()[cell], 0)
        near, _, _ = self.scan_with_wall(1.0)
        for _ in range(4):
            m.add_scan(0, 0, 0, near, a0, da, 0.1, 10.0)
        self.assertEqual(m.cells()[cell], gridmap.OCCUPIED)

    def test_yaw_rotates_beams(self):
        m = self.make()
        m.add_scan(0, 0, math.pi / 2, [1.5], 0.0, 0.1, 0.1, 10.0)
        self.assertEqual(m.cells()[m.geo.cell_of(0.0, 1.5)], gridmap.OCCUPIED)

    def test_short_and_nan_ranges_ignored(self):
        m = self.make()
        m.add_scan(0, 0, 0, [0.01, float("nan")], 0.0, 0.5, 0.1, 10.0)
        self.assertEqual((m.cells() == gridmap.OCCUPIED).sum(), 0)


if __name__ == "__main__":
    unittest.main()
