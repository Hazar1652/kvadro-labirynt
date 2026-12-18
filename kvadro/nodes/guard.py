import math

import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

from .common import LATCHED, SENSOR, as_json, from_json, spin


class Guard(Node):
    def __init__(self):
        super().__init__("guard")
        self.p = {x.name: x.value for x in self.declare_parameters("", [
            ("odom_timeout", 1.0), ("scan_timeout", 1.5), ("map_timeout", 5.0),
            ("critical_distance", 0.25), ("critical_count", 3), ("self_hit", 0.1)])}
        self.seen = {"odom": None, "scan": None, "map": None}
        self.flying = False
        self.close_hits = 0
        self.raised = False
        self.alarm_pub = self.create_publisher(String, "/kv/alarm", LATCHED)
        self.clear_pub = self.create_publisher(Float32, "/kv/clearance", 10)
        self.create_subscription(Odometry, "/kv/odom", lambda m: self.touch("odom"), 20)
        self.create_subscription(OccupancyGrid, "/kv/map", lambda m: self.touch("map"), LATCHED)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR)
        self.create_subscription(String, "/kv/fc", self.on_fc, 10)
        self.create_timer(0.2, self.check)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def touch(self, key):
        self.seen[key] = self.now()

    def on_fc(self, msg):
        self.flying = bool(from_json(msg).get("streaming"))

    def on_scan(self, msg):
        self.touch("scan")
        r = np.asarray(msg.ranges, dtype=float)
        r = r[np.isfinite(r) & (r > self.p["self_hit"])]
        nearest = float(r.min()) if r.size else math.inf
        self.clear_pub.publish(Float32(data=nearest))
        if self.flying and nearest < self.p["critical_distance"]:
            self.close_hits += 1
            if self.close_hits >= self.p["critical_count"]:
                self.raise_alarm("critical_distance", distance=round(nearest, 3))
        else:
            self.close_hits = 0

    def check(self):
        if not self.flying:
            return
        now = self.now()
        for key in ("odom", "scan", "map"):
            last = self.seen[key]
            if last is None or now - last > self.p[f"{key}_timeout"]:
                self.raise_alarm(f"{key}_timeout")
                return

    def raise_alarm(self, reason, **extra):
        if self.raised:
            return
        self.raised = True
        self.get_logger().error(f"тривога: {reason} {extra}")
        self.alarm_pub.publish(as_json(reason=reason, **extra))


def main():
    return spin(Guard)
