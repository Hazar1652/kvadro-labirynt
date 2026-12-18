import heapq
import math
import time
from dataclasses import dataclass, field

FOUR = ((0, 1), (1, 0), (0, -1), (-1, 0))
EIGHT = FOUR + ((1, 1), (1, -1), (-1, 1), (-1, -1))
SQRT2 = math.sqrt(2.0)


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def octile(a, b):
    dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dr, dc) + (SQRT2 - 1.0) * min(dr, dc)


def zero(a, b):
    return 0.0


@dataclass(frozen=True)
class Algorithm:
    code: str
    moves: tuple
    heuristic: object
    weight: float


ALGORITHMS = {
    "A": Algorithm("A", FOUR, manhattan, 1.0),
    "B": Algorithm("B", EIGHT, octile, 1.0),
    "C": Algorithm("C", EIGHT, octile, 1.5),
    "D": Algorithm("D", EIGHT, zero, 0.0),
}


@dataclass
class SearchResult:
    cells: list = field(default_factory=list)
    expanded: int = 0
    cost: float = math.inf
    elapsed_ms: float = 0.0

    @property
    def found(self):
        return bool(self.cells)

    def transitions(self):
        straight = diagonal = 0
        for (r0, c0), (r1, c1) in zip(self.cells, self.cells[1:]):
            if r0 != r1 and c0 != c1:
                diagonal += 1
            else:
                straight += 1
        return straight, diagonal


def find_path(passable, start, goal, algorithm=ALGORITHMS["A"], extra_cost=None):
    t0 = time.perf_counter()
    h, w = passable.shape

    def ok(cell):
        return 0 <= cell[0] < h and 0 <= cell[1] < w and passable[cell]

    if not ok(start) or not ok(goal):
        return SearchResult(elapsed_ms=(time.perf_counter() - t0) * 1e3)

    best = {start: 0.0}
    came_from = {start: None}
    done = set()
    queue = [(algorithm.weight * algorithm.heuristic(start, goal), 0.0, start)]
    expanded = 0
    while queue:
        _, _, cell = heapq.heappop(queue)
        if cell in done:
            continue
        done.add(cell)
        expanded += 1
        if cell == goal:
            break
        g = best[cell]
        for dr, dc in algorithm.moves:
            nxt = (cell[0] + dr, cell[1] + dc)
            if nxt in done or not ok(nxt):
                continue
            step = 1.0
            if dr and dc:
                if not (passable[cell[0] + dr, cell[1]] and passable[cell[0], cell[1] + dc]):
                    continue
                step = SQRT2
            if extra_cost is not None:
                step += extra_cost[nxt]
            cost = g + step
            if cost < best.get(nxt, math.inf):
                best[nxt] = cost
                came_from[nxt] = cell
                h_val = algorithm.heuristic(nxt, goal)
                heapq.heappush(queue, (cost + algorithm.weight * h_val, h_val, nxt))

    result = SearchResult(expanded=expanded)
    if goal in came_from:
        cell, path = goal, []
        while cell is not None:
            path.append(cell)
            cell = came_from[cell]
        result.cells = path[::-1]
        result.cost = best[goal]
    result.elapsed_ms = (time.perf_counter() - t0) * 1e3
    return result
