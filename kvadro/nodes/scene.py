import math
import subprocess

import numpy as np
import yaml
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String

from ..tracking import PathTracker
from .common import LATCHED, as_json, from_json, spin

PILLAR = ("<?xml version='1.0'?><sdf version='1.9'><model name='{name}'><static>true</static>"
          "<pose>{x} {y} {h2} 0 0 0</pose><link name='body'>"
          "<collision name='c'><geometry><cylinder><radius>{r}</radius><length>{h}</length>"
          "</cylinder></geometry></collision><visual name='v'><geometry><cylinder>"
          "<radius>{r}</radius><length>{h}</length></cylinder></geometry><material>"
          "<diffuse>{color}</diffuse><ambient>{color}</ambient></material></visual>"
          "</link></model></sdf>")


def pillar_request(name, x, y, radius, height, color):
    sdf = PILLAR.format(name=name, x=x, y=y, r=radius, h=height, h2=height / 2, color=color)
    return f'sdf: "{sdf}" name: "{name}"'


class Scene(Node):
    def __init__(self):
        super().__init__("scene")
        self.p = {x.name: x.value for x in self.declare_parameters("", [
            ("scene_file", ""), ("world", "maze"), ("dynamic_at", "")])}
        with open(self.p["scene_file"], encoding="utf-8") as f:
            self.scene = yaml.safe_load(f) or {}
        self.radius = float(self.scene.get("radius", 0.2))
        self.static = [tuple(map(float, xy)) for xy in self.scene.get("static", [])]
        self.dynamic = self.scene.get("dynamic")
        if self.p["dynamic_at"]:
            x, y = map(float, self.p["dynamic_at"].split(","))
            self.dynamic = dict(self.dynamic or {"leg": 1, "after": 1.0}, at=[x, y])
        self.placed_static = False
        self.placed_dynamic = False
        self.leg = 0
        self.leg_start = None
        self.flown = 0.0
        self.last_xy = None
        self.path = None
        self.events = self.create_publisher(String, "/kv/scene", LATCHED)
        self.create_subscription(String, "/kv/event", self.on_event, 50)
        self.create_subscription(Odometry, "/kv/odom", self.on_odom, 20)
        self.create_subscription(Path, "/kv/path", self.on_path, LATCHED)
        self.create_timer(1.0, self.place_static)

    def spawn(self, name, x, y, color):
        req = pillar_request(name, round(x, 3), round(y, 3), self.radius, 3.0, color)
        cmd = ["gz", "service", "-s", f"/world/{self.p['world']}/create",
               "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
               "--timeout", "3000", "--req", req]
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        ok = "data: true" in out.stdout
        if not ok:
            self.get_logger().warn(f"{name} не створено: {out.stdout.strip()} {out.stderr.strip()}")
        return ok

    def place_static(self):
        if self.placed_static:
            return
        if all(self.spawn(f"static_{i}", x, y, "0.9 0.6 0.1 1")
               for i, (x, y) in enumerate(self.static)):
            self.placed_static = True
            self.events.publish(as_json(kind="static", points=self.static, radius=self.radius))
            if self.static:
                self.get_logger().info(f"статичні перешкоди: {self.static}")

    def on_event(self, msg):
        e = from_json(msg)
        if e.get("event") == "leg":
            self.leg = e["index"]
            self.flown = 0.0

    def on_path(self, msg):
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.path = pts if len(pts) >= 2 else None

    def on_odom(self, msg):
        xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.last_xy is not None:
            self.flown += math.dist(xy, self.last_xy)
        self.last_xy = xy
        d = self.dynamic
        if not d or self.placed_dynamic or self.leg != int(d.get("leg", 1)):
            return
        if self.flown < float(d.get("after", 1.0)):
            return
        if "at" in d:
            x, y = d["at"]
        else:
            if self.path is None:
                return
            spot = self.spot_on_path(xy, float(d.get("ahead", 2.0)))
            if spot is None:
                return
            x, y = spot
        if self.spawn("dynamic_0", x, y, "0.85 0.1 0.1 1"):
            self.placed_dynamic = True
            self.get_logger().info(f"динамічна перешкода ({x:.2f}; {y:.2f})")
            self.events.publish(as_json(kind="dynamic", point=[round(x, 3), round(y, 3)],
                                        leg=self.leg, flown=round(self.flown, 2)))

    def spot_on_path(self, xy, ahead):
        tracker = PathTracker(self.path)
        s, _ = tracker.project(*xy, window=tracker.total)
        if tracker.total - (s + ahead) < 0.8:
            return None
        return tuple(float(v) for v in np.round(tracker.point_at(s + ahead), 3))


def main():
    return spin(Scene)
