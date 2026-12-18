import math
import os
import tempfile
import unittest

from kvadro.metrics import summarize, travelled
from kvadro.mission_fsm import MissionFsm, Phase, Waypoints
from kvadro.route import read_route, to_world


class FsmTest(unittest.TestCase):
    def test_full_mission(self):
        fsm = MissionFsm()
        for event in ("ready", "airborne", "path", "inside", "next", "path", "inside", "last",
                      "landed"):
            self.assertIsNotNone(fsm.fire(event), event)
        self.assertEqual(fsm.phase, Phase.DONE)
        self.assertTrue(fsm.finished)

    def test_ignored_events(self):
        fsm = MissionFsm()
        self.assertIsNone(fsm.fire("path"))
        self.assertIsNone(fsm.fire("nonsense"))
        self.assertEqual(fsm.history, [Phase.WAITING])

    def test_replan_and_drift(self):
        fsm = MissionFsm()
        for e in ("ready", "airborne", "path", "path_lost"):
            fsm.fire(e)
        self.assertEqual(fsm.phase, Phase.PLANNING)
        fsm.fire("path")
        fsm.fire("inside")
        fsm.fire("outside")
        self.assertEqual(fsm.phase, Phase.FLYING)

    def test_fault_from_any_state_once(self):
        fsm = MissionFsm()
        fsm.fire("ready")
        self.assertEqual(fsm.fire("fault"), Phase.ABORTED)
        self.assertIsNone(fsm.fire("fault"))
        self.assertIsNone(fsm.fire("landed"))


class WaypointsTest(unittest.TestCase):
    def test_errors_and_order(self):
        w = Waypoints([(1, 0), (2, 0)], 0.2)
        self.assertTrue(w.inside(1.1, 0.1))
        self.assertFalse(w.inside(1.3, 0))
        w.record(1.1, 0.0, 5.0)
        self.assertAlmostEqual(w.results[0]["error"], 0.1)
        self.assertFalse(w.is_last)
        w.advance()
        self.assertTrue(w.is_last)
        self.assertEqual(w.current, (2, 0))


class RouteTest(unittest.TestCase):
    def write(self, text):
        fd, path = tempfile.mkstemp(suffix=".csv")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
        self.addCleanup(os.remove, path)
        return path

    def test_read_with_comments(self):
        path = self.write("# коментар\ndx,dy\n1,2\n3,4\n5,6\n7,8\n")
        self.assertEqual(read_route(path), [(1, 2), (3, 4), (5, 6), (7, 8)])

    def test_too_short(self):
        with self.assertRaises(ValueError):
            read_route(self.write("dx,dy\n1,2\n"))

    def test_project_route_file(self):
        here = os.path.dirname(__file__)
        pts = read_route(os.path.join(here, "..", "config", "routes", "R03.csv"))
        self.assertEqual(pts[1], (6.4, 0.5))
        self.assertEqual(len(pts), 5)
        _, fixes = read_route(os.path.join(here, "..", "config", "routes", "R03.csv"), with_fixes=True)
        self.assertEqual(fixes, [(2, (7.0, 0.5), (6.4, 0.5))])

    def test_to_world_subtracts_offsets(self):
        self.assertEqual(to_world([(1.0, 0.5), (-2.0, 0.0)], 10.0, 20.0), [(9.0, 19.5), (12.0, 20.0)])


class MetricsTest(unittest.TestCase):
    def test_summary(self):
        track = [(0, 0, 0, 0, 0), (1, 1, 0, 1.5, 0.5), (2, 1, 1, 1.5, 0.5), (9, 5, 5, 0, 0)]
        events = [{"event": "takeoff_request", "bag_t": 0.5},
                  {"event": "airborne", "bag_t": 0.9},
                  {"event": "finished", "bag_t": 3.0, "success": True,
                   "points": [{"error": 0.05}, {"error": 0.15}]}]
        plans = [{"reason": "goal", "found": True, "length": 4.0, "total_ms": 10.0,
                  "expanded": 100, "straight": 40, "diagonal": 0, "turns": 3, "passes": 7},
                 {"reason": "map", "found": True, "length": 5.0, "total_ms": 20.0,
                  "expanded": 120, "straight": 50, "diagonal": 0, "turns": 4, "passes": 8},
                 {"reason": "retry", "found": False}]
        s = summarize(track, events, plans, [(0.5, 9.0), (1.5, 0.7), (2.5, math.inf)])
        self.assertTrue(s["success"])
        self.assertEqual(s["planned_length"], 4.0)
        self.assertEqual(s["replans"], 1)
        self.assertEqual(s["planning_ms_total"], 30.0)
        self.assertEqual(s["mission_time"], 2.5)
        self.assertEqual(s["min_distance"], 0.7)
        self.assertEqual(s["max_error"], 0.15)
        self.assertAlmostEqual(s["travelled"], 1.0)

    def test_empty_log(self):
        s = summarize([], [], [], [])
        self.assertFalse(s["success"])
        self.assertIsNone(s["min_distance"])
        self.assertIsNone(s["planning_ms_mean"])
        self.assertEqual(travelled([], 0, 1), 0.0)


if __name__ == "__main__":
    unittest.main()
