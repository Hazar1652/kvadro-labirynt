import time
from dataclasses import dataclass

import numpy as np

from . import gridmap, search, smoothing


@dataclass
class PlanSettings:
    algorithm: str = "A"
    clearance: float = 0.5
    end_clearance: float = 0.3
    end_radius: float = 0.8
    factor: int = 2
    unknown_cost: float = 2.0
    smoothing: str = "full"


@dataclass
class Plan:
    points: np.ndarray
    search: search.SearchResult
    length: float
    turns: int
    passes: int
    total_ms: float


class Planner:
    def __init__(self, settings: PlanSettings):
        self.s = settings
        if settings.algorithm not in search.ALGORITHMS:
            raise ValueError(f"невідомий алгоритм {settings.algorithm}")
        self.algorithm = search.ALGORITHMS[settings.algorithm]

    def masks(self, cells, geo):
        coarse = gridmap.coarsen(cells, self.s.factor)
        cgeo = geo.coarser(self.s.factor)
        walls = coarse == gridmap.OCCUPIED
        res = cgeo.resolution
        return (cgeo, gridmap.inflate(walls, self.s.clearance / res),
                gridmap.inflate(walls, self.s.end_clearance / res), coarse == gridmap.UNKNOWN)

    def plan(self, cells, geo, start, goal):
        t0 = time.perf_counter()
        cgeo, blocked, near_blocked, unknown = self.masks(cells, geo)
        s_cell, g_cell = cgeo.cell_of(*start), cgeo.cell_of(*goal)
        blocked = gridmap.relax_around(blocked, near_blocked, [s_cell, g_cell],
                                       self.s.end_radius / cgeo.resolution)
        extra = unknown.astype(float) * self.s.unknown_cost
        found = search.find_path(~blocked, s_cell, g_cell, self.algorithm, extra)
        if not found.found:
            return Plan(np.empty((0, 2)), found, 0.0, 0, 0, (time.perf_counter() - t0) * 1e3)

        def free(x, y):
            r, c = cgeo.cell_of(x, y)
            return cgeo.contains(r, c) and not blocked[r, c]

        raw = [cgeo.center_of(r, c) for r, c in found.cells]
        raw[0], raw[-1] = tuple(start), tuple(goal)
        pts, passes = smoothing.smooth(raw, free, self.s.smoothing)
        return Plan(pts, found, smoothing.path_length(pts), smoothing.count_turns(pts),
                    passes, (time.perf_counter() - t0) * 1e3)


def first_blocked(points, cells, geo, margin, skip=0.0, ahead=3.0):
    walls = cells >= 50
    near = gridmap.inflate(walls, margin / geo.resolution)
    pts = np.asarray(points, dtype=float)
    s = 0.0
    for i in range(1, len(pts)):
        a, b = pts[i - 1], pts[i]
        seg = float(np.hypot(*(b - a)))
        n = max(1, int(seg / (geo.resolution * 0.5)))
        for k in range(1, n + 1):
            d = s + seg * k / n
            if d < skip:
                continue
            if d > skip + ahead:
                return None
            x, y = a + (b - a) * k / n
            r, c = geo.cell_of(x, y)
            if geo.contains(r, c) and near[r, c]:
                return d
        s += seg
    return None
