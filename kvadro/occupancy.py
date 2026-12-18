import numpy as np

from .gridmap import OCCUPIED, UNKNOWN


class LogOddsMap:
    def __init__(self, geometry, hit=0.9, miss=-0.35, low=-2.0, high=3.5, threshold=0.4):
        self.geo = geometry
        self.hit, self.miss = hit, miss
        self.low, self.high = low, high
        self.threshold = threshold
        self.logodds = np.zeros((geometry.height, geometry.width), dtype=np.float32)
        self.seen = np.zeros((geometry.height, geometry.width), dtype=bool)
        self.scans = 0

    def _flat(self, xs, ys):
        g = self.geo
        cols = np.floor((xs - g.origin_x) / g.resolution).astype(np.int64)
        rows = np.floor((ys - g.origin_y) / g.resolution).astype(np.int64)
        ok = (rows >= 0) & (rows < g.height) & (cols >= 0) & (cols < g.width)
        return np.unique(rows[ok] * g.width + cols[ok])

    def add_scan(self, x, y, yaw, ranges, angle_min, angle_step, range_min, range_max,
                 use_range=8.0, every=1):
        r = np.asarray(ranges, dtype=np.float64)[::every]
        angles = yaw + angle_min + angle_step * every * np.arange(r.size)
        valid = np.isfinite(r) & (r >= range_min)
        no_echo = ~np.isfinite(r) | (r >= range_max - 1e-3)
        reach = np.where(no_echo, use_range, np.minimum(r, use_range))
        reach[~valid & ~no_echo] = 0.0
        hit = valid & ~no_echo & (r <= use_range)

        step = self.geo.resolution * 0.5
        d = np.arange(0.0, use_range, step)
        inside = d[None, :] < (reach[:, None] - step)
        dx, dy = np.cos(angles), np.sin(angles)
        fx = (x + dx[:, None] * d[None, :])[inside]
        fy = (y + dy[:, None] * d[None, :])[inside]
        free = self._flat(fx, fy)
        occ = self._flat(x + dx[hit] * r[hit], y + dy[hit] * r[hit])
        free = np.setdiff1d(free, occ, assume_unique=True)

        flat = self.logodds.reshape(-1)
        seen = self.seen.reshape(-1)
        flat[free] = np.maximum(flat[free] + self.miss, self.low)
        flat[occ] = np.minimum(flat[occ] + self.hit, self.high)
        seen[free] = True
        seen[occ] = True
        self.scans += 1

    def cells(self):
        out = np.full(self.logodds.shape, UNKNOWN, dtype=np.int8)
        out[self.seen] = 0
        out[self.logodds > self.threshold] = OCCUPIED
        return out
