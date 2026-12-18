import math

import numpy as np
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String

from ..gridmap import GridGeometry
from ..planning import Planner, PlanSettings, first_blocked
from .common import LATCHED, as_json, from_json, spin


class PlannerNode(Node):
    def __init__(self):
        super().__init__("planner")
        p = {x.name: x.value for x in self.declare_parameters("", [
            ("algorithm", "A"), ("clearance", 0.5), ("end_clearance", 0.3), ("end_radius", 0.8),
            ("factor", 2), ("unknown_cost", 2.0), ("smoothing", "full"),
            ("check_period", 0.5), ("check_ahead", 3.0), ("check_skip", 0.4), ("block_margin", 0.4),
            ("retry_period", 1.0)])}
        self.p = p
        self.core = Planner(PlanSettings(p["algorithm"], p["clearance"], p["end_clearance"],
                                         p["end_radius"], p["factor"], p["unknown_cost"],
                                         p["smoothing"]))
        self.cells = self.geo = None
        self.pose = None
        self.goal = None
        self.path = None
        self.plan_id = 0
        self.last_try = -math.inf
        self.path_pub = self.create_publisher(Path, "/kv/path", LATCHED)
        self.info_pub = self.create_publisher(String, "/kv/plan_info", 10)
        self.create_subscription(OccupancyGrid, "/kv/map", self.on_map, LATCHED)
        self.create_subscription(Odometry, "/kv/odom", self.on_odom, 20)
        self.create_subscription(PointStamped, "/kv/goal", self.on_goal, LATCHED)
        self.create_subscription(String, "/kv/obstacle", self.on_obstacle, 10)
        self.create_timer(p["check_period"], self.check)
        self.get_logger().info(f"алгоритм {p['algorithm']}, відступ {p['clearance']} м, "
                               f"згладжування {p['smoothing']}")

    def on_map(self, msg):
        i = msg.info
        self.geo = GridGeometry(i.origin.position.x, i.origin.position.y, i.resolution,
                                i.width, i.height)
        self.cells = np.asarray(msg.data, dtype=np.int8).reshape(i.height, i.width)

    def on_odom(self, msg):
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def on_goal(self, msg):
        self.goal = (msg.point.x, msg.point.y)
        self.drop_path()
        self.replan("goal")

    def on_obstacle(self, msg):
        if self.path is not None:
            self.drop_path()
            self.replan("lidar", **from_json(msg))

    def drop_path(self):
        self.path = None
        empty = Path()
        empty.header.frame_id = "map"
        empty.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(empty)

    def replan(self, reason, **extra):
        if self.goal is None or self.cells is None or self.pose is None:
            return
        self.last_try = self.get_clock().now().nanoseconds * 1e-9
        plan = self.core.plan(self.cells, self.geo, self.pose, self.goal)
        found = plan.search.found
        straight, diagonal = plan.search.transitions()
        self.plan_id += 1
        self.info_pub.publish(as_json(
            id=self.plan_id, reason=reason, found=found, goal=list(self.goal),
            start=[round(v, 3) for v in self.pose], expanded=plan.search.expanded,
            search_ms=round(plan.search.elapsed_ms, 1), total_ms=round(plan.total_ms, 1),
            straight=straight, diagonal=diagonal, length=round(plan.length, 3),
            turns=plan.turns, passes=plan.passes, smoothing=self.p["smoothing"], **extra))
        if not found:
            self.get_logger().warn(f"шлях до {self.goal} не знайдено ({reason})")
            return
        self.path = plan.points
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in plan.points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)
        self.get_logger().info(f"шлях #{self.plan_id} ({reason}): {plan.length:.2f} м, "
                               f"{plan.search.expanded} клітин, {plan.total_ms:.0f} мс")

    def check(self):
        if self.goal is None or self.pose is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.path is None:
            if now - self.last_try >= self.p["retry_period"]:
                self.replan("retry")
            return
        pts = self.path
        i = int(np.argmin(np.hypot(pts[:, 0] - self.pose[0], pts[:, 1] - self.pose[1])))
        ahead = np.vstack([[self.pose], pts[i + 1:]]) if i + 1 < len(pts) else None
        if ahead is None or len(ahead) < 2:
            return
        hit = first_blocked(ahead, self.cells, self.geo, self.p["block_margin"],
                            skip=self.p["check_skip"], ahead=self.p["check_ahead"])
        if hit is None:
            return
        seg = np.hypot(*np.diff(ahead, axis=0).T)
        k = min(int(np.searchsorted(np.cumsum(seg), hit)), len(ahead) - 1)
        near_end = min(math.dist(ahead[k], self.path[0]), math.dist(ahead[k], self.goal))
        if near_end > self.p["end_radius"]:
            self.get_logger().warn(f"шлях перекрито через {hit:.2f} м, перебудова")
            self.drop_path()
            self.replan("map", blocked_at=round(hit, 2))


def main():
    return spin(PlannerNode)
