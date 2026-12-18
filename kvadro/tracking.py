import math

import numpy as np


class PathTracker:
    def __init__(self, points, lookahead=0.6):
        self.pts = np.asarray(points, dtype=float)
        seg = np.diff(self.pts, axis=0)
        self.seg_len = np.hypot(seg[:, 0], seg[:, 1])
        self.along = np.concatenate([[0.0], np.cumsum(self.seg_len)])
        self.lookahead = lookahead
        self.progress = 0.0

    @property
    def total(self):
        return float(self.along[-1])

    @property
    def goal(self):
        return self.pts[-1]

    def project(self, x, y, window=2.0):
        best_s, best_d = self.progress, math.inf
        for i in range(len(self.seg_len)):
            if self.along[i] > self.progress + window:
                break
            if self.along[i + 1] < self.progress - 0.3 or self.seg_len[i] < 1e-9:
                continue
            a = self.pts[i]
            u = (self.pts[i + 1] - a) / self.seg_len[i]
            t = min(max(float(np.dot([x - a[0], y - a[1]], u)), 0.0), self.seg_len[i])
            px, py = a + u * t
            d = math.hypot(x - px, y - py)
            if d < best_d:
                best_d, best_s = d, self.along[i] + t
        self.progress = max(self.progress, best_s)
        return self.progress, best_d

    def point_at(self, s):
        s = min(max(s, 0.0), self.total)
        i = int(np.searchsorted(self.along, s, side="right")) - 1
        i = min(i, len(self.seg_len) - 1)
        if self.seg_len[i] < 1e-9:
            return self.pts[i].copy()
        t = (s - self.along[i]) / self.seg_len[i]
        return self.pts[i] + t * (self.pts[i + 1] - self.pts[i])

    def bend_ahead(self, s, distance=1.0):
        a, b, c = self.point_at(s), self.point_at(s + 0.25), self.point_at(s + distance)
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        if np.allclose(a, b) or np.allclose(b, c):
            return 0.0
        return abs((h2 - h1 + math.pi) % (2 * math.pi) - math.pi)


def speed_profile(remaining, bend, v_max, v_min, decel, bend_slowdown=0.6):
    if remaining <= 0.05:
        return 0.0
    v = min(v_max, math.sqrt(2.0 * decel * remaining))
    v *= max(0.25, 1.0 - bend_slowdown * bend / (math.pi / 2))
    return max(v_min, v)


def limit_change(previous, wanted, max_step):
    delta = np.asarray(wanted, dtype=float) - np.asarray(previous, dtype=float)
    norm = math.hypot(*delta)
    if norm <= max_step:
        return np.asarray(wanted, dtype=float)
    return np.asarray(previous, dtype=float) + delta * (max_step / norm)


def nearest_in_direction(ranges, angle_min, angle_step, scan_yaw, direction, half_cone,
                         range_min=0.12):
    r = np.asarray(ranges, dtype=float)
    angles = scan_yaw + angle_min + angle_step * np.arange(r.size)
    off = np.abs((angles - direction + math.pi) % (2 * math.pi) - math.pi)
    sel = (off <= half_cone) & np.isfinite(r) & (r >= range_min)
    return float(r[sel].min()) if sel.any() else math.inf
