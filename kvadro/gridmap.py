import math

import numpy as np

OCCUPIED = 100
UNKNOWN = -1


class GridGeometry:

    def __init__(self, origin_x, origin_y, resolution, width, height):
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.resolution = float(resolution)
        self.width = int(width)
        self.height = int(height)

    def cell_of(self, x, y):
        return (math.floor((y - self.origin_y) / self.resolution),
                math.floor((x - self.origin_x) / self.resolution))

    def center_of(self, row, col):
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def contains(self, row, col):
        return 0 <= row < self.height and 0 <= col < self.width

    def coarser(self, factor):
        return GridGeometry(self.origin_x, self.origin_y, self.resolution * factor,
                            self.width // factor, self.height // factor)


def coarsen(cells, factor):
    if factor == 1:
        return np.array(cells, dtype=np.int16)
    h = cells.shape[0] // factor * factor
    w = cells.shape[1] // factor * factor
    blocks = np.asarray(cells[:h, :w], dtype=np.int16).reshape(h // factor, factor, w // factor, factor)
    out = np.zeros((h // factor, w // factor), dtype=np.int16)
    out[(blocks == UNKNOWN).all(axis=(1, 3))] = UNKNOWN
    out[(blocks >= 50).any(axis=(1, 3))] = OCCUPIED
    return out


def disk_offsets(radius_cells):
    r = int(math.ceil(radius_cells))
    rows, cols = np.mgrid[-r:r + 1, -r:r + 1]
    inside = rows ** 2 + cols ** 2 <= radius_cells ** 2 + 1e-9
    return np.stack([rows[inside], cols[inside]], axis=1)


def inflate(mask, radius_cells):
    out = mask.copy()
    rows, cols = np.nonzero(mask)
    if rows.size == 0 or radius_cells <= 0:
        return out
    h, w = mask.shape
    for dr, dc in disk_offsets(radius_cells):
        r, c = rows + dr, cols + dc
        ok = (r >= 0) & (r < h) & (c >= 0) & (c < w)
        out[r[ok], c[ok]] = True
    return out


def relax_around(blocked, relaxed, centers, radius_cells):
    out = blocked.copy()
    h, w = blocked.shape
    rows, cols = np.mgrid[0:h, 0:w]
    for r0, c0 in centers:
        near = (rows - r0) ** 2 + (cols - c0) ** 2 <= radius_cells ** 2
        out[near] = relaxed[near]
    return out
