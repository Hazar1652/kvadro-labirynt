import math

from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from ..mission_fsm import MissionFsm, Phase, Waypoints
from ..route import read_route, to_world
from .common import LATCHED, SENSOR, as_json, from_json, spin, yaw_of


class Mission(Node):
    def __init__(self):
        super().__init__("mission")
        self.p = {x.name: x.value for x in self.declare_parameters("", [
            ("route_file", ""), ("tolerance", 0.2), ("settle_time", 0.8), ("settle_speed", 0.15),
            ("ready_timeout", 300.0), ("takeoff_timeout", 120.0), ("plan_timeout", 20.0),
            ("leg_timeout", 240.0), ("mission_timeout", 900.0), ("land_timeout", 60.0)])}
        self.offsets, self.fixes = read_route(self.p["route_file"], with_fixes=True)
        self.fsm = MissionFsm()
        self.points = None
        self.odom = None
        self.fc = {}
        self.have = {"scan": False, "map": False}
        self.has_path = False
        self.alarm = None
        self.t_start = self.t_phase = None
        self.t_leg = None
        self.t_air = None
        self.inside_since = None
        self.requested = False

        self.goal_pub = self.create_publisher(PointStamped, "/kv/goal", LATCHED)
        self.follow_pub = self.create_publisher(Bool, "/kv/follow", LATCHED)
        self.event_pub = self.create_publisher(String, "/kv/event", 50)
        self.create_subscription(Odometry, "/kv/odom", self.on_odom, 20)
        self.create_subscription(String, "/kv/fc", lambda m: setattr(self, "fc", from_json(m)), 10)
        self.create_subscription(LaserScan, "/scan", lambda m: self.have.update(scan=True), SENSOR)
        self.create_subscription(OccupancyGrid, "/kv/map",
                                 lambda m: self.have.update(map=True), LATCHED)
        self.create_subscription(Path, "/kv/path", self.on_path, LATCHED)
        self.create_subscription(String, "/kv/alarm", self.on_alarm, LATCHED)
        self.takeoff_cli = self.create_client(Trigger, "/kv/takeoff")
        self.land_cli = self.create_client(Trigger, "/kv/land")
        self.create_timer(0.1, self.tick)
        self.event("start", route=self.offsets, fixes=[[i, list(a), list(b)] for i, a, b in self.fixes])

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        p, v = msg.pose.pose, msg.twist.twist.linear
        self.odom = (p.position.x, p.position.y, p.position.z, yaw_of(p.orientation),
                     math.hypot(v.x, v.y))

    def on_path(self, msg):
        self.has_path = len(msg.poses) >= 2

    def on_alarm(self, msg):
        self.alarm = from_json(msg)

    def event(self, name, **data):
        t = round(self.now() - (self.t_start or self.now()), 2)
        self.event_pub.publish(as_json(event=name, t=t, phase=self.fsm.phase.value, **data))

    def go(self, event):
        new = self.fsm.fire(event)
        if new is not None:
            self.t_phase = self.now()
            self.get_logger().info(f"-> {new.value} ({event})")
            self.event("phase", to=new.value, cause=event)
        return new

    def abort(self, reason):
        if self.fsm.finished:
            return
        self.get_logger().error(f"аварійне завершення: {reason}")
        self.event("abort", reason=reason)
        self.follow_pub.publish(Bool(data=False))
        self.go("fault")
        self.call(self.land_cli)

    def call(self, client):
        if client.service_is_ready():
            client.call_async(Trigger.Request())
            return True
        return False

    def publish_goal(self):
        x, y = self.points.current
        msg = PointStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.point.x, msg.point.y = x, y
        self.has_path = False
        self.goal_pub.publish(msg)
        self.t_leg = self.now()
        self.event("leg", index=self.points.index + 1, target=[x, y])

    def tick(self):
        now = self.now()
        if now == 0.0:
            return
        if self.t_start is None:
            self.t_start = self.t_phase = now
        in_phase = now - self.t_phase
        phase = self.fsm.phase
        if self.alarm and not self.fsm.finished:
            self.abort(self.alarm.get("reason", "alarm"))
            return
        if phase not in (Phase.WAITING, Phase.DONE, Phase.ABORTED) and self.fc.get("link"):
            if self.t_air and not self.fc.get("armed") and phase != Phase.LANDING:
                self.abort("unexpected_disarm")
                return
        if not self.fsm.finished and now - self.t_start > self.p["mission_timeout"]:
            self.abort("mission_timeout")
            return
        getattr(self, "on_" + phase.value)(in_phase)

    def on_waiting(self, waited):
        ready = {"autopilot": bool(self.fc.get("link")), "navigation": bool(self.fc.get("nav_ok")),
                 "odom": self.odom is not None,
                 "scan": self.have["scan"], "map": self.have["map"],
                 "services": self.takeoff_cli.service_is_ready() and self.land_cli.service_is_ready()}
        if all(ready.values()):
            self.event("ready", checks=list(ready))
            self.go("ready")
        elif waited > self.p["ready_timeout"]:
            missing = [k for k, ok in ready.items() if not ok]
            self.event("not_ready", missing=missing)
            self.abort("ready_timeout")

    def on_takeoff(self, elapsed):
        if not self.requested and not self.fc.get("busy"):
            self.requested = self.call(self.takeoff_cli)
            if self.requested:
                self.event("takeoff_request")
        if self.fc.get("streaming") and self.fc.get("home"):
            x, y, yaw = self.fc["home"]
            self.points = Waypoints(to_world(self.offsets, x, y), self.p["tolerance"])
            self.t_air = self.now()
            self.event("airborne", alt=self.fc.get("alt"), start=[x, y], yaw=yaw,
                       targets=[[round(a, 3), round(b, 3)] for a, b in self.points.targets])
            self.follow_pub.publish(Bool(data=True))
            self.go("airborne")
            self.publish_goal()
        elif self.requested and not self.fc.get("busy") and elapsed > 5.0 and not self.fc.get("armed"):
            self.abort("takeoff_failed: " + self.fc.get("text", ""))
        elif elapsed > self.p["takeoff_timeout"]:
            self.abort("takeoff_timeout")

    def on_planning(self, elapsed):
        if self.has_path:
            self.go("path")
        elif elapsed > self.p["plan_timeout"]:
            self.abort("no_path")

    def on_flying(self, _elapsed):
        x, y = self.odom[0], self.odom[1]
        if not self.has_path:
            self.go("path_lost")
        elif self.points.inside(x, y):
            self.inside_since = self.now()
            self.go("inside")
        elif self.now() - self.t_leg > self.p["leg_timeout"]:
            self.abort("leg_timeout")

    def on_settling(self, _elapsed):
        x, y, _, _, speed = self.odom
        if not self.points.inside(x, y):
            self.go("outside")
            return
        if speed > self.p["settle_speed"]:
            self.inside_since = self.now()
            return
        if self.now() - self.inside_since < self.p["settle_time"]:
            return
        self.points.record(x, y, self.now() - self.t_start)
        self.event("reached", **self.points.results[-1],
                   leg_time=round(self.now() - self.t_leg, 2))
        if self.points.is_last:
            self.follow_pub.publish(Bool(data=False))
            self.call(self.land_cli)
            self.go("last")
        else:
            self.points.advance()
            self.go("next")
            self.publish_goal()

    def on_landing(self, elapsed):
        if self.fc.get("link") and not self.fc.get("armed"):
            self.go("landed")
        elif elapsed > self.p["land_timeout"]:
            self.abort("land_timeout")

    def on_done(self, elapsed):
        self.finish(elapsed, success=True)

    def on_aborted(self, elapsed):
        if self.fc.get("armed") and elapsed < self.p["land_timeout"]:
            return
        self.finish(elapsed, success=False)

    def finish(self, elapsed, success):
        if elapsed < 1.0:
            return
        flight = round(self.now() - self.t_air, 2) if self.t_air else None
        self.event("finished", success=success, flight_time=flight,
                   points=self.points.results if self.points else [])
        self.get_logger().info(f"місію завершено, успіх: {success}, політ {flight} с")
        raise SystemExit(0 if success else 1)


def main():
    return spin(Mission)
