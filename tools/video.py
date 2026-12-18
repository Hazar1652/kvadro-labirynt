#!/usr/bin/env python3
import argparse
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from matplotlib import colormaps, font_manager
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
from report import load, obstacles, square_box, targets_of

SRC = 720
PX_PER_M = 31.2
OUT = 900
PHASES = {"waiting": "підготовка", "takeoff": "зліт", "planning": "планування",
          "flying": "політ", "settling": "зупинка в точці", "landing": "посадка",
          "done": "завершено", "aborted": "аварійна посадка"}
PAPER, INK, BRICK, GREEN = (244, 239, 230), (43, 38, 34), (181, 69, 43), (31, 77, 58)


def font(size, bold=False):
    name = font_manager.findfont(font_manager.FontProperties(family="DejaVu Serif",
                                                             weight="bold" if bold else "normal"))
    return ImageFont.truetype(name, size)


def frames_of(video):
    proc = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-i", str(video), "-f", "rawvideo",
                             "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)
    while True:
        raw = proc.stdout.read(SRC * SRC * 3)
        if len(raw) < SRC * SRC * 3:
            break
        yield np.rot90(np.frombuffer(raw, np.uint8).reshape(SRC, SRC, 3), -1)
    proc.wait()


class View:

    def __init__(self, box):
        x0, x1, y0, y1 = box
        self.k = OUT / (x1 - x0)
        self.x0, self.y1 = x0, y1
        c = SRC / 2
        self.crop = (int(c + x0 * PX_PER_M), int(c - y1 * PX_PER_M),
                     int(c + x1 * PX_PER_M), int(c - y0 * PX_PER_M))

    def px(self, x, y):
        return (x - self.x0) * self.k, (self.y1 - y) * self.k

    def image(self, frame):
        return Image.fromarray(np.ascontiguousarray(frame)).crop(self.crop).resize((OUT, OUT), Image.LANCZOS)


def phase_at(events, t):
    ph = "waiting"
    for e in events:
        if e.get("event") == "phase" and e["bag_t"] <= t:
            ph = e["to"]
    return PHASES.get(ph, ph)


def toasts(d):
    out = []
    for e in d["events"]:
        if e.get("event") == "reached":
            out.append((e["bag_t"], f"точку {e['point']} зараховано, похибка {e['error'] * 100:.1f} см"))
        elif e.get("topic") == "scene" and e.get("kind") == "dynamic":
            out.append((e["bag_t"], "на шляху з'явилась перешкода"))
        elif e.get("event") == "finished":
            out.append((e["bag_t"], "посадка, місію завершено"))
    for p in d["plans"]:
        if p.get("reason") in ("map", "lidar"):
            out.append((p["bag_t"], "шлях перекрито - новий маршрут"))
    return sorted(out)


def card(title, lines):
    im = Image.new("RGB", (OUT, OUT), PAPER)
    dr = ImageDraw.Draw(im)
    dr.rectangle([60, 300, 66, 600], fill=BRICK)
    dr.text((90, 300), title, font=font(40, True), fill=INK)
    for i, ln in enumerate(lines):
        dr.text((92, 380 + 44 * i), ln, font=font(26), fill=INK)
    return im


def dotted(dr, view, pts, step=0.18):
    cum = np.cumsum(np.hypot(*np.diff(pts, axis=0).T))
    for dd in np.arange(0, cum[-1], step):
        i = min(int(np.searchsorted(cum, dd)), len(pts) - 2)
        seg = cum[i] - (cum[i - 1] if i else 0.0)
        u = (dd - (cum[i] - seg)) / max(seg, 1e-9)
        x, y = view.px(*(pts[i] + (pts[i + 1] - pts[i]) * u))
        dr.ellipse([x - 2.5, y - 2.5, x + 2.5, y + 2.5], fill=(255, 255, 255, 230), outline=(40, 40, 40, 200))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("out")
    ap.add_argument("title")
    ap.add_argument("--speed", type=float, default=3.0)
    a = ap.parse_args()
    run = Path(a.run)
    d = load(run)
    s = d["summary"]
    stamps = np.genfromtxt(run / "overhead_frames.csv", delimiter=",", names=True)["stamp"] - s["bag_t0"]
    live = stamps[stamps > stamps[0]]
    fps = a.speed * (len(live) - 1) / (live[-1] - live[0])
    tr, ev = d["track"], d["events"]
    paths = [(p["bag_t"], np.array(p["points"])) for p in d["paths"]]
    targets = targets_of(d)
    reached = {e["point"]: e["bag_t"] for e in ev if e.get("event") == "reached"}
    obst = obstacles(d)
    spawn = {k: next(e["bag_t"] for e in ev if e.get("topic") == "scene" and e.get("kind") == k)
             for k, _ in obst}
    msgs = toasts(d)
    view = View(square_box(d, 1.6))
    cmap = colormaps["viridis"]
    f_hud, f_big, f_small = font(20), font(24, True), font(16)

    out = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                            "-s", f"{OUT}x{OUT}", "-r", f"{fps:.3f}", "-i", "-", "-c:v", "libx264",
                            "-pix_fmt", "yuv420p", "-crf", "22", a.out], stdin=subprocess.PIPE)
    intro = card(a.title, ["квадрокоптер Iris, маршрут R03, алгоритм A*",
                           f"вид згори, прискорення ×{a.speed:g}"])
    for _ in range(int(fps * 2.5)):
        out.stdin.write(intro.tobytes())

    for frame, t in zip(frames_of(run / "overhead.mp4"), stamps):
        if t <= 0:
            continue
        im = view.image(frame).convert("RGBA")
        lay = Image.new("RGBA", im.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(lay)
        cur = [p for bt, p in paths if bt <= t]
        if cur and len(cur[-1]) > 1:
            dotted(dr, view, cur[-1])
        for i, (x, y) in enumerate(targets, 1):
            px, py = view.px(x, y)
            colour = GREEN if reached.get(i, 1e9) <= t else BRICK
            dr.rectangle([px - 13, py - 13, px + 13, py + 13], fill=colour + (235,),
                         outline=(255, 255, 255, 255), width=2)
            dr.text((px, py), str(i), font=f_small, fill="white", anchor="mm")
        for kind, (x, y) in obst:
            if spawn[kind] > t:
                continue
            px, py = view.px(x, y)
            age = t - spawn[kind]
            if kind == "dynamic" and age < 1.5:
                r = 14 + age * 40
                dr.ellipse([px - r, py - r, px + r, py + r], outline=BRICK + (int(255 * (1 - age / 1.5)),), width=4)
            dr.ellipse([px - 16, py - 16, px + 16, py + 16],
                       outline=(BRICK if kind == "dynamic" else INK) + (255,), width=3)
        k = (tr["t"] <= t) & (tr["t"] > t - 4.0)
        for x, y, v, tt in zip(tr["x"][k], tr["y"][k], tr["speed"][k], tr["t"][k]):
            px, py = view.px(x, y)
            fade = 1 - (t - tt) / 4.0
            r = 2 + 4 * fade
            c = tuple(int(255 * q) for q in cmap(min(v / 0.8, 1.0))[:3])
            dr.ellipse([px - r, py - r, px + r, py + r], fill=c + (int(90 + 165 * fade),))
        i_now = min(int(np.searchsorted(tr["t"], t)), len(tr["t"]) - 1)
        v_now = float(tr["speed"][i_now])
        dr.rounded_rectangle([18, 18, 470, 128], 12, fill=(244, 239, 230, 215))
        dr.text((34, 28), a.title, font=f_big, fill=INK)
        dr.text((34, 64), f"{phase_at(ev, t)}   t = {t:5.1f} с   v = {v_now:.2f} м/с".replace(".", ","),
                font=f_hud, fill=INK)
        for i in range(len(targets)):
            colour = GREEN if reached.get(i + 1, 1e9) <= t else (200, 190, 175)
            dr.rectangle([34 + i * 84, 100, 34 + i * 84 + 74, 112], fill=colour + (255,))
        live_msg = [m for tm, m in msgs if 0 <= t - tm < 2.5]
        if live_msg:
            w = dr.textlength(live_msg[-1], font=f_hud) + 40
            dr.rounded_rectangle([(OUT - w) / 2, OUT - 74, (OUT + w) / 2, OUT - 30], 10, fill=(43, 38, 34, 225))
            dr.text((OUT / 2, OUT - 52), live_msg[-1], font=f_hud, fill="white", anchor="mm")
        out.stdin.write(Image.alpha_composite(im, lay).convert("RGB").tobytes())

    err = max(s["errors"]) * 100 if s["errors"] else float("nan")
    outro = card("Підсумок", [f"точок: {s['points_reached']} з 5, похибка до {err:.1f} см".replace(".", ","),
                              f"час місії {s['mission_time']:.1f} с, пройдено {s['travelled']:.1f} м".replace(".", ","),
                              f"перебудов шляху: {s['replans']}",
                              "посадка" if s["success"] else "місію перервано"])
    for _ in range(int(fps * 3)):
        out.stdin.write(outro.tobytes())
    out.stdin.close()
    out.wait()
    print(json.dumps({"video": a.out, "fps": round(fps, 2)}))


if __name__ == "__main__":
    main()
