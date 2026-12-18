#!/usr/bin/env python3
import csv
import json
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from matplotlib.collections import LineCollection

PAPER, WALL, UNKNOWN, INK = "#f4efe6", "#3a332c", "#ddd5c6", "#2b2622"
plt.rcParams.update({"font.family": "DejaVu Serif", "font.size": 10, "axes.grid": False,
                     "axes.facecolor": PAPER, "axes.edgecolor": INK, "axes.linewidth": 0.8,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "savefig.dpi": 150, "savefig.bbox": "tight"})
STUDY = [("smooth_off", "вимкнене"), ("smooth_once", "одна ітерація"),
         ("base", "до припинення змін")]
COLUMNS = ["run", "success", "points_reached", "planned_length", "travelled", "planning_ms_total",
           "expanded", "straight", "diagonal", "turns", "replans", "mission_time",
           "min_distance", "max_error", "mean_error"]


def load(run):
    def jsonl(name):
        p = run / name
        return [json.loads(x) for x in p.read_text(encoding="utf-8").splitlines()] if p.exists() else []
    track = np.genfromtxt(run / "track.csv", delimiter=",", names=True)
    m = np.load(run / "map.npz")
    return {"summary": json.loads((run / "summary.json").read_text(encoding="utf-8")),
            "track": track, "events": jsonl("events.jsonl"), "plans": jsonl("plans.jsonl"),
            "paths": json.loads((run / "paths.json").read_text()),
            "cells": m["cells"], "origin": m["origin"], "res": float(m["resolution"])}


def draw_map(ax, d, box=None):
    from matplotlib.colors import ListedColormap
    cells = d["cells"]
    img = np.ones(cells.shape)
    img[cells < 0] = 0
    img[cells >= 50] = 2
    h, w = cells.shape
    ox, oy = d["origin"]
    ax.imshow(img, cmap=ListedColormap([UNKNOWN, PAPER, WALL]), vmin=0, vmax=2, origin="lower",
              interpolation="nearest", extent=[ox, ox + w * d["res"], oy, oy + h * d["res"]])
    if box:
        ax.set_xlim(box[0], box[1])
        ax.set_ylim(box[2], box[3])
    ax.set_aspect("equal")
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")


def targets_of(d):
    e = next((e for e in d["events"] if e.get("event") == "airborne"), None)
    return np.array(e["targets"]) if e else np.empty((0, 2))


def draw_points(ax, d):
    for i, (x, y) in enumerate(targets_of(d), 1):
        ax.text(x, y, str(i), ha="center", va="center", fontsize=8, color="white", weight="bold",
                bbox=dict(boxstyle="square,pad=0.25", fc="#b5452b", ec="white", lw=0.8), zorder=6)


def obstacles(d):
    out = []
    for e in d["events"]:
        if e.get("topic") == "scene" and e.get("kind") == "static":
            out += [("static", p) for p in e["points"]]
        if e.get("topic") == "scene" and e.get("kind") == "dynamic":
            out.append(("dynamic", e["point"]))
    return out


def square_box(d, margin=1.2):
    tr, t = d["track"], targets_of(d)
    xs = np.concatenate([tr["x"], t[:, 0] if len(t) else []])
    ys = np.concatenate([tr["y"], t[:, 1] if len(t) else []])
    cx, cy = (xs.min() + xs.max()) / 2, (ys.min() + ys.max()) / 2
    h = max(xs.max() - xs.min(), ys.max() - ys.min()) / 2 + margin
    return (cx - h, cx + h, cy - h, cy + h)


def speed_line(ax, tr, v_max=0.8):
    pts = np.column_stack([tr["x"], tr["y"]])
    segs = np.stack([pts[:-1], pts[1:]], axis=1)
    lc = LineCollection(segs, cmap="viridis", norm=plt.Normalize(0, v_max), lw=2.2, zorder=4)
    lc.set_array(tr["speed"][1:])
    ax.add_collection(lc)
    return lc


def fig_route(d, out, title):
    fig, ax = plt.subplots(figsize=(7.6, 6.6))
    draw_map(ax, d, square_box(d))
    for p in d["paths"]:
        pts = np.array(p["points"])
        if len(pts) > 1:
            ax.plot(pts[:, 0], pts[:, 1], ":", color="#7d756b", lw=0.9, zorder=3)
    tr = d["track"]
    lc = speed_line(ax, tr)
    for kind, (x, y) in obstacles(d):
        ax.add_patch(plt.Circle((x, y), 0.2, fc="none", ec="#b5452b" if kind == "dynamic" else INK,
                                hatch="////", lw=1.2, zorder=5))
        ax.annotate("D" if kind == "dynamic" else "S", (x, y), xytext=(0, 9), textcoords="offset points",
                    ha="center", fontsize=8, style="italic")
    draw_points(ax, d)
    ax.plot(tr["x"][0], tr["y"][0], marker="*", ms=13, color=INK, zorder=6)
    cb = fig.colorbar(lc, ax=ax, shrink=0.75, pad=0.02)
    cb.set_label("швидкість, м/с")
    ax.set_title(title, loc="left", fontsize=11, style="italic")
    fig.savefig(out)
    plt.close(fig)


def fig_speed(d, out, v_max=0.8):
    tr = d["track"]
    fig, ax = plt.subplots(figsize=(8, 2.8))
    ax.fill_between(tr["t"], tr["speed"], color="#9cc5a1", lw=0)
    ax.plot(tr["t"], tr["speed"], color="#1f4d3a", lw=0.8)
    ax.axhline(v_max, color="#b5452b", lw=0.8)
    ax.text(tr["t"][0], v_max + 0.02, f"межа {v_max:g} м/с".replace(".", ","), color="#b5452b", fontsize=8)
    for e in d["events"]:
        if e.get("event") == "reached":
            ax.plot(e["bag_t"], v_max * 1.13, "v", color=INK, ms=6)
            ax.text(e["bag_t"], v_max * 1.2, str(e["point"]), ha="center", fontsize=8)
    ax.set_xlabel("час журналу, с")
    ax.set_ylabel("v, м/с")
    ax.set_ylim(0, v_max * 1.3)
    fig.savefig(out)
    plt.close(fig)


def fig_study(runs, out_paths, out_bars):
    have = [(name, label, runs[name]) for name, label in STUDY if name in runs]
    if not have:
        return
    fig, ax = plt.subplots(figsize=(6.4, 6.0))
    legs = [[p for p in d["paths"] if len(p["points"]) > 1] for _, _, d in have]
    k = max(range(min(map(len, legs))), key=lambda i: len(legs[0][i]["points"]))
    ref = np.vstack([np.array(leg[k]["points"]) for leg in legs])
    m = 0.6
    span = max(np.ptp(ref[:, 0]), np.ptp(ref[:, 1])) / 2 + m
    cx, cy = ref[:, 0].mean(), ref[:, 1].mean()
    draw_map(ax, have[-1][2], (cx - span, cx + span, cy - span, cy + span))
    styles = [("#b5452b", "-", 1.0), ("#c9a227", "-", 1.6), ("#1f4d3a", "-", 2.4)]
    for (name, label, d), leg, (c, ls, lw) in zip(have, legs, styles):
        pts = np.array(leg[k]["points"])
        ax.plot(pts[:, 0], pts[:, 1], ls, color=c, lw=lw, label=label)
    ax.legend(loc="best", fontsize=8, framealpha=0.9)
    fig.savefig(out_paths)
    plt.close(fig)

    keys = [("planned_length", "довжина плану, м", "%.1f"), ("turns", "повороти", "%d"),
            ("travelled", "пройдено, м", "%.1f"), ("mission_time", "час місії, с", "%.1f")]
    fig, axes = plt.subplots(len(keys), 1, figsize=(7.2, 4.6), sharey=True)
    colors = ["#b5452b", "#c9a227", "#1f4d3a"]
    for ax, (key, title, fmt) in zip(axes, keys):
        vals = [d["summary"][key] for _, _, d in have]
        y = np.arange(len(have))
        ax.hlines(y, 0, vals, color="#bdb3a3", lw=2)
        ax.scatter(vals, y, color=colors, s=46, zorder=3)
        for v, yy in zip(vals, y):
            ax.text(v, yy, "  " + (fmt % v).replace(".", ","), va="center", fontsize=8)
        ax.set_yticks(y, [label for _, label, _ in have], fontsize=8)
        ax.set_xlim(0, max(vals) * 1.18)
        ax.set_ylim(-0.6, len(have) - 0.4)
        ax.set_title(title, loc="left", fontsize=9, style="italic")
        ax.tick_params(axis="x", labelsize=7)
    fig.tight_layout()
    fig.savefig(out_bars)
    plt.close(fig)


def fig_errors(runs, out):
    fig, ax = plt.subplots(figsize=(7, 3.2))
    names = [n for n in ("base", "obstacles", "smooth_off", "smooth_once") if n in runs]
    width = 0.8 / max(len(names), 1)
    for i, n in enumerate(names):
        err = runs[n]["summary"]["errors"]
        ax.bar(np.arange(1, len(err) + 1) + (i - len(names) / 2 + 0.5) * width,
               np.array(err) * 100, width, label=n)
    ax.axhline(20, color="tab:red", ls="--", lw=1, label="допуск 20 см")
    ax.set_xlabel("контрольна точка")
    ax.set_ylabel("похибка, см")
    ax.legend(fontsize=7, ncol=3)
    fig.savefig(out)
    plt.close(fig)


def main(results, docs):
    results, docs = Path(results), Path(docs)
    figs = docs / "figures"
    figs.mkdir(parents=True, exist_ok=True)
    runs = {p.name: load(p) for p in sorted(results.iterdir())
            if (p / "summary.json").exists() and (p / "map.npz").exists()}
    with open(docs / "results.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow(COLUMNS)
        for name, d in runs.items():
            w.writerow([name if c == "run" else d["summary"].get(c) for c in COLUMNS])
    if "base" in runs:
        fig_route(runs["base"], figs / "route_base.png", "Т2: маршрут R03 без перешкод")
        fig_speed(runs["base"], figs / "speed_base.png")
    if "obstacles" in runs:
        fig_route(runs["obstacles"], figs / "route_obstacles.png",
                  "Т3-Т4: статична і динамічна перешкоди")
    fig_study(runs, figs / "study_paths.png", figs / "study_bars.png")
    fig_errors(runs, figs / "errors.png")
    print("готово:", ", ".join(runs))


if __name__ == "__main__":
    main(*sys.argv[1:3])
