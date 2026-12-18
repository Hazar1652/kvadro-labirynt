import math

from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from ..gridmap import GridGeometry
from ..occupancy import LogOddsMap
from .common import LATCHED, SENSOR, spin, tilt_of, yaw_of


class Mapper(Node):
    def __init__(self):
        super().__init__("mapper")
        p = {x.name: x.value for x in self.declare_parameters("", [
            ("origin_x", -12.0), ("origin_y", -12.0), ("size", 24.0), ("resolution", 0.05),
            ("use_range", 8.0), ("beam_step", 2), ("lidar_yaw", 0.0), ("period", 0.5), ("max_tilt_deg", 6.0)])}
        n = int(round(p["size"] / p["resolution"]))
        self.geo = GridGeometry(p["origin_x"], p["origin_y"], p["resolution"], n, n)
        self.grid = LogOddsMap(self.geo)
        self.p = p
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.no_pose = 0
        self.tilted = 0
        self.pub = self.create_publisher(OccupancyGrid, "/kv/map", LATCHED)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR)
        self.create_timer(p["period"], self.publish)

    def on_scan(self, scan):
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", Time())
        except TransformException:
            self.no_pose += 1
            if self.no_pose % 50 == 1:
                self.get_logger().warn("немає TF map->base_link, скан пропущено")
            return
        t = tf.transform
        if tilt_of(t.rotation) > math.radians(self.p["max_tilt_deg"]):
            self.tilted += 1
            return
        self.grid.add_scan(t.translation.x, t.translation.y,
                           yaw_of(t.rotation) + self.p["lidar_yaw"], scan.ranges,
                           scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
                           self.p["use_range"], self.p["beam_step"])

    def publish(self):
        if self.grid.scans == 0:
            return
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        info = msg.info
        info.resolution = self.geo.resolution
        info.width, info.height = self.geo.width, self.geo.height
        info.origin.position.x, info.origin.position.y = self.geo.origin_x, self.geo.origin_y
        info.origin.orientation.w = 1.0
        msg.data = self.grid.cells().reshape(-1).tolist()
        self.pub.publish(msg)


def main():
    return spin(Mapper)
