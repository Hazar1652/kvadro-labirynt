#!/usr/bin/env python3
import csv
import json
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({"font.family": "DejaVu Serif", "axes.facecolor": "#f4efe6",
                     "axes.spines.top": False, "savefig.dpi": 150, "savefig.bbox": "tight"})

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from kvadro import gridmap, smoothing
from kvadro.gridmap import GridGeometry
from kvadro.planning import Planner, PlanSettings

PASSES = [0, 1, 2, 3, 5, 8, 12, 20, 30, 50, 80, 120]


def legs(run):
    events = [json.loads(x) for x in (run / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    air = next(e for e in events if e.get("event") == "airborne")
    pts = [tuple(air["start"])] + [tuple(t) for t in air["targets"]]
    return list(zip(pts, pts[1:]))


def main(run, docs):
    run, docs = Path(run), Path(docs)
    m = np.load(run / "map.npz")
    cells = m["cells"]
    geo = GridGeometry(*m["origin"], float(m["resolution"]), cells.shape[1], cells.shape[0])
    planner = Planner(PlanSettings(smoothing="off"))
    raw = []
    for start, goal in legs(run):
        plan = planner.plan(cells, geo, start, goal)
        cgeo, blocked, near, _ = planner.masks(cells, geo)
        blocked = gridmap.relax_around(blocked, near, [cgeo.cell_of(*start), cgeo.cell_of(*goal)],
                                       0.8 / cgeo.resolution)

        def free(x, y, cgeo=cgeo, blocked=blocked):
            r, c = cgeo.cell_of(x, y)
            return cgeo.contains(r, c) and not blocked[r, c]
        raw.append((plan.points, free))

    rows = []
    for n in PASSES:
        length = turns = 0.0
        for pts, free in raw:
            out = pts if n == 0 else smoothing.smooth(pts, free, "full", limit=n)[0]
            length += smoothing.path_length(out)
            turns += smoothing.count_turns(out)
        rows.append((n, round(length, 2), int(turns)))
    conv = [smoothing.smooth(pts, free, "full") for pts, free in raw]
    rows.append(("до зупинки", round(sum(smoothing.path_length(p) for p, _ in conv), 2),
                 sum(smoothing.count_turns(p) for p, _ in conv)))
    passes = [k for _, k in conv]

    with open(docs / "smoothing_sweep.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow(["passes", "length", "turns"])
        w.writerows(rows)
        w.writerow(["passes_per_leg", *passes])

    num = [r for r in rows if isinstance(r[0], int)]
    fig, ax = plt.subplots(figsize=(7.5, 3.4))
    ax.plot([r[0] for r in num], [r[1] for r in num], "o-", color="#1f4d3a")
    ax.set_xscale("symlog", linthresh=1)
    ax.set_xlabel("кількість проходів згладжування")
    ax.set_ylabel("довжина маршруту, м", color="#1f4d3a")
    ax2 = ax.twinx()
    ax2.plot([r[0] for r in num], [r[2] for r in num], "s--", color="#b5452b")
    ax2.set_ylabel("повороти, шт.", color="#b5452b")
    ax2.grid(False)
    for k in sorted(set(passes)):
        ax.axvline(k, color="0.6", lw=0.6, ls=":")
    fig.savefig(docs / "figures" / "smoothing_sweep.png")
    print(rows, passes)


if __name__ == "__main__":
    main(*sys.argv[1:3])
