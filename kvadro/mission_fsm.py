import math
from enum import Enum


class Phase(Enum):
    WAITING = "waiting"
    TAKEOFF = "takeoff"
    PLANNING = "planning"
    FLYING = "flying"
    SETTLING = "settling"
    LANDING = "landing"
    DONE = "done"
    ABORTED = "aborted"


TRANSITIONS = {
    (Phase.WAITING, "ready"): Phase.TAKEOFF,
    (Phase.TAKEOFF, "airborne"): Phase.PLANNING,
    (Phase.PLANNING, "path"): Phase.FLYING,
    (Phase.FLYING, "path_lost"): Phase.PLANNING,
    (Phase.FLYING, "inside"): Phase.SETTLING,
    (Phase.SETTLING, "outside"): Phase.FLYING,
    (Phase.SETTLING, "next"): Phase.PLANNING,
    (Phase.SETTLING, "last"): Phase.LANDING,
    (Phase.LANDING, "landed"): Phase.DONE,
    (Phase.ABORTED, "landed"): Phase.ABORTED,
}
FINAL = (Phase.DONE, Phase.ABORTED)


class MissionFsm:
    def __init__(self):
        self.phase = Phase.WAITING
        self.history = [Phase.WAITING]

    def fire(self, event):
        if event == "fault":
            if self.phase in FINAL:
                return None
            new = Phase.ABORTED
        else:
            new = TRANSITIONS.get((self.phase, event))
            if new is None or new == self.phase:
                return None
        self.phase = new
        self.history.append(new)
        return new

    @property
    def finished(self):
        return self.phase in FINAL


class Waypoints:

    def __init__(self, targets, tolerance):
        self.targets = [tuple(t) for t in targets]
        self.tolerance = tolerance
        self.index = 0
        self.results = []

    @property
    def current(self):
        return self.targets[self.index]

    @property
    def is_last(self):
        return self.index == len(self.targets) - 1

    def error(self, x, y):
        tx, ty = self.current
        return math.hypot(x - tx, y - ty)

    def inside(self, x, y):
        return self.error(x, y) <= self.tolerance

    def record(self, x, y, t):
        self.results.append({"point": self.index + 1, "target": list(self.current),
                             "actual": [round(x, 3), round(y, 3)],
                             "error": round(self.error(x, y), 3), "time": round(t, 2)})

    def advance(self):
        self.index += 1
