import math

import numpy as np

MODES = ("off", "once", "full")


def smooth(points, is_free, mode="full", data=0.1, smooth_w=0.4, tolerance=1e-3, limit=1000):
    if mode not in MODES:
        raise ValueError(f"невідомий режим згладжування: {mode}")
    original = np.asarray(points, dtype=float)
    path = original.copy()
    if mode == "off" or len(path) < 3:
        return path, 0
    passes = 0
    while passes < (1 if mode == "once" else limit):
        inner = path[1:-1]
        moved = (inner + data * (original[1:-1] - inner)
                 + smooth_w * (path[:-2] + path[2:] - 2.0 * inner))
        allowed = np.array([is_free(x, y) for x, y in moved])
        shift = np.where(allowed[:, None], moved - inner, 0.0)
        path[1:-1] = inner + shift
        passes += 1
        if np.abs(shift).max(initial=0.0) < tolerance:
            break
    return path, passes


def thin(points, epsilon):
    pts = np.asarray(points, dtype=float)
    if len(pts) < 3:
        return pts
    keep = np.zeros(len(pts), dtype=bool)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        chord = pts[b] - pts[a]
        rel = pts[a + 1:b] - pts[a]
        norm = math.hypot(*chord)
        if norm < 1e-12:
            dist = np.hypot(rel[:, 0], rel[:, 1])
        else:
            dist = np.abs(chord[0] * rel[:, 1] - chord[1] * rel[:, 0]) / norm
        i = int(np.argmax(dist))
        if dist[i] > epsilon:
            keep[a + 1 + i] = True
            stack += [(a, a + 1 + i), (a + 1 + i, b)]
    return pts[keep]


def path_length(points):
    pts = np.asarray(points, dtype=float)
    if len(pts) < 2:
        return 0.0
    return float(np.hypot(*np.diff(pts, axis=0).T).sum())


def count_turns(points, epsilon=0.04, min_angle_deg=10.0):
    pts = thin(points, epsilon)
    if len(pts) < 3:
        return 0
    seg = np.diff(pts, axis=0)
    heading = np.arctan2(seg[:, 1], seg[:, 0])
    change = np.abs((np.diff(heading) + math.pi) % (2 * math.pi) - math.pi)
    return int((change > math.radians(min_angle_deg)).sum())
