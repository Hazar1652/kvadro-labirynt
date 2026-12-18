#!/usr/bin/env python3
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from kvadro.metrics import summarize


def read_bag(folder):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        yield topic, deserialize_message(raw, types[topic]), stamp * 1e-9


def export(run):
    run = Path(run)
    track, events, plans, paths, clearance = [], [], [], [], []
    last_map = None
    t0 = None
    for topic, msg, t in read_bag(run / "bag"):
        t0 = t if t0 is None else t0
        rel = round(t - t0, 3)
        if topic == "/kv/odom":
            p, v = msg.pose.pose.position, msg.twist.twist.linear
            track.append((rel, round(p.x, 3), round(p.y, 3), round(p.z, 3),
                          round(math.hypot(v.x, v.y), 3)))
        elif topic in ("/kv/event", "/kv/plan_info", "/kv/obstacle", "/kv/scene", "/kv/alarm"):
            item = json.loads(msg.data)
            item.update(topic=topic.split("/")[-1], bag_t=rel)
            (plans if topic == "/kv/plan_info" else events).append(item)
        elif topic == "/kv/path":
            paths.append({"bag_t": rel, "points": [[round(ps.pose.position.x, 3),
                                                     round(ps.pose.position.y, 3)]
                                                    for ps in msg.poses]})
        elif topic == "/kv/clearance":
            clearance.append((rel, msg.data))
        elif topic == "/kv/map":
            last_map = msg

    with open(run / "track.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "z", "speed"])
        w.writerows(track)
    for name, rows in (("events.jsonl", events), ("plans.jsonl", plans)):
        with open(run / name, "w", encoding="utf-8") as f:
            f.writelines(json.dumps(r, ensure_ascii=False) + "\n" for r in rows)
    with open(run / "paths.json", "w") as f:
        json.dump(paths, f)
    np.savetxt(run / "clearance.csv", np.array(clearance or [(0, np.nan)]), delimiter=",",
               header="t,min_range", comments="", fmt="%.3f")
    if last_map is not None:
        i = last_map.info
        np.savez_compressed(run / "map.npz",
                            cells=np.asarray(last_map.data, np.int8).reshape(i.height, i.width),
                            origin=[i.origin.position.x, i.origin.position.y],
                            resolution=i.resolution)
    summary = summarize(track, events, plans, clearance)
    summary["run"] = run.name
    summary["bag_t0"] = t0
    with open(run / "summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=1)
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == "__main__":
    for folder in sys.argv[1:]:
        export(folder)
