import math

import numpy as np
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from ..tracking import PathTracker, limit_change, nearest_in_direction, speed_profile
from .common import LATCHED, SENSOR, as_json, spin, yaw_of


class Follower(Node):
    def __init__(self):
        super().__init__("follower")
        self.p = {x.name: x.value for x in self.declare_parameters("", [
            ("max_speed", 0.8), ("min_speed", 0.1), ("lookahead", 0.45), ("bend_window", 1.5), ("start_radius", 0.8), ("start_speed", 0.3), ("decel", 0.5),
            ("accel", 0.8), ("bend_slowdown", 0.75), ("final_zone", 0.5), ("final_gain", 1.2),
            ("rate", 20.0), ("stop_distance", 0.35), ("stop_cone_deg", 12.0),
            ("lidar_yaw", 0.0)])}
        self.tracker = None
        self.enabled = False
        self.pose = self.yaw = None
        self.scan = None
        self.velocity = np.zeros(2)
        self.stopped_for_obstacle = False
        self.cmd_pub = self.create_publisher(Twist, "/kv/cmd_vel", 10)
        self.obstacle_pub = self.create_publisher(String, "/kv/obstacle", 10)
        self.create_subscription(Path, "/kv/path", self.on_path, LATCHED)
        self.create_subscription(Odometry, "/kv/odom", self.on_odom, 20)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR)
        self.create_subscription(Bool, "/kv/follow", self.on_enable, LATCHED)
        self.create_timer(1.0 / self.p["rate"], self.step)

    def on_path(self, msg):
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.tracker = PathTracker(pts, self.p["lookahead"]) if len(pts) >= 2 else None
        self.stopped_for_obstacle = False

    def on_odom(self, msg):
        self.pose = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y])
        self.yaw = yaw_of(msg.pose.pose.orientation)

    def on_scan(self, msg):
        self.scan = msg

    def on_enable(self, msg):
        self.enabled = msg.data
        if not msg.data:
            self.send(np.zeros(2), force=True)

    def send(self, v, force=False):
        self.velocity = v if force else limit_change(self.velocity, v,
                                                     self.p["accel"] / self.p["rate"])
        cmd = Twist()
        cmd.linear.x, cmd.linear.y = float(self.velocity[0]), float(self.velocity[1])
        self.cmd_pub.publish(cmd)

    def step(self):
        if not self.enabled or self.pose is None:
            return
        if self.tracker is None:
            self.send(np.zeros(2))
            return
        p = self.p
        s, _ = self.tracker.project(*self.pose)
        goal = self.tracker.goal
        to_goal = goal - self.pose
        dist_goal = math.hypot(*to_goal)
        remaining = max(self.tracker.total - s, dist_goal)
        if remaining < p["final_zone"]:
            v = to_goal * p["final_gain"]
            speed = math.hypot(*v)
            cap = min(p["max_speed"], math.sqrt(2 * p["decel"] * dist_goal))
            if speed > cap > 0:
                v *= cap / speed
        else:
            carrot = self.tracker.point_at(s + p["lookahead"])
            direction = carrot - self.pose
            norm = math.hypot(*direction)
            speed = speed_profile(remaining, self.tracker.bend_ahead(s, p["bend_window"]), p["max_speed"],
                                  p["min_speed"], p["decel"], p["bend_slowdown"])
            if math.dist(self.pose, self.tracker.point_at(0.0)) < p["start_radius"]:
                speed = min(speed, p["start_speed"])
            v = direction / norm * speed if norm > 1e-6 else np.zeros(2)

        if self.blocked(v, remaining):
            self.send(np.zeros(2), force=True)
            return
        self.send(v)

    def blocked(self, v, remaining):
        speed = math.hypot(*v)
        if self.scan is None or self.yaw is None or speed < 0.05:
            return False
        s = self.scan
        nearest = nearest_in_direction(s.ranges, s.angle_min, s.angle_increment,
                                       self.yaw + self.p["lidar_yaw"], math.atan2(v[1], v[0]),
                                       math.radians(self.p["stop_cone_deg"]))
        if nearest >= min(self.p["stop_distance"], remaining + 0.15):
            return False
        if not self.stopped_for_obstacle:
            self.stopped_for_obstacle = True
            self.get_logger().warn(f"перешкода попереду на {nearest:.2f} м, стоп")
            self.obstacle_pub.publish(as_json(distance=round(nearest, 3),
                                              x=round(float(self.pose[0]), 3),
                                              y=round(float(self.pose[1]), 3)))
        return True


def main():
    return spin(Follower)
