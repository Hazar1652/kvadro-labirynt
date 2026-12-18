import math
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from pymavlink import mavutil
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from .common import as_json, set_yaw, spin

MAV = mavutil.mavlink
VELOCITY_MASK = (MAV.POSITION_TARGET_TYPEMASK_X_IGNORE | MAV.POSITION_TARGET_TYPEMASK_Y_IGNORE
                 | MAV.POSITION_TARGET_TYPEMASK_Z_IGNORE | MAV.POSITION_TARGET_TYPEMASK_AX_IGNORE
                 | MAV.POSITION_TARGET_TYPEMASK_AY_IGNORE | MAV.POSITION_TARGET_TYPEMASK_AZ_IGNORE
                 | MAV.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)


class MavLink(Node):
    def __init__(self):
        super().__init__("mav_link")
        p = self.declare_parameters("", [
            ("url", "tcp:127.0.0.1:5760"), ("altitude", 1.5), ("rate", 20.0),
            ("cmd_timeout", 0.5), ("alt_gain", 0.8), ("alt_rate_max", 0.5),
            ("arm_timeout", 240.0), ("silence_land", 5.0)])
        self.cfg = {x.name: x.value for x in p}
        self.conn = None
        self.send_lock = threading.Lock()
        self.ned = None
        self.yaw_ned = None
        self.roll = self.pitch = 0.0
        self.hold_yaw = None
        self.armed, self.mode, self.text = False, "", ""
        self.gps_fix, self.ekf_flags = 0, 0
        self.origin = False
        self.last_request = 0.0
        self.streaming = False
        self.busy = False
        self.home = None
        self.cmd, self.cmd_time = (0.0, 0.0), 0.0
        self.alive = True

        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.ap_time = None
        self.odom_pub = self.create_publisher(Odometry, "/kv/odom", 20)
        self.fc_pub = self.create_publisher(type(as_json()), "/kv/fc", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, "/kv/cmd_vel", self.on_cmd, 10)
        self.create_service(Trigger, "/kv/takeoff", self.on_takeoff)
        self.create_service(Trigger, "/kv/land", self.on_land)
        self.create_timer(1.0 / self.cfg["rate"], self.stream)
        self.create_timer(0.5, self.report)
        threading.Thread(target=self.reader, daemon=True).start()

    def reader(self):
        while self.alive and self.conn is None:
            try:
                link = mavutil.mavlink_connection(self.cfg["url"], source_system=254)
                if link.wait_heartbeat(timeout=5) is None:
                    link.close()
                    continue
                self.conn = link
            except OSError:
                time.sleep(1.0)
        if not self.alive:
            return
        self.get_logger().info(f"зв'язок з автопілотом {self.cfg['url']}")
        while self.alive:
            self.request_streams()
            msg = self.conn.recv_match(blocking=True, timeout=0.5)
            if msg is None:
                continue
            kind = msg.get_type()
            if kind == "LOCAL_POSITION_NED":
                self.ned = (msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz)
                self.publish_odom()
            elif kind == "ATTITUDE":
                self.yaw_ned = msg.yaw
                self.roll, self.pitch = msg.roll, msg.pitch
                self.tick_clock(msg.time_boot_ms)
            elif kind == "HEARTBEAT" and msg.type != MAV.MAV_TYPE_GCS:
                self.armed = bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)
                self.mode = self.conn.flightmode
            elif kind == "GPS_GLOBAL_ORIGIN":
                self.origin = True
            elif kind == "GPS_RAW_INT":
                self.gps_fix = msg.fix_type
            elif kind == "EKF_STATUS_REPORT":
                self.ekf_flags = msg.flags
            elif kind == "STATUSTEXT":
                self.text = msg.text
                self.get_logger().info(f"AP: {msg.text}")

    def tick_clock(self, ms):
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = ms // 1000, (ms % 1000) * 1_000_000
        if self.ap_time is None or ms > self.ap_time:
            self.ap_time = ms
            self.clock_pub.publish(clock)

    def stamp(self):
        ms = self.ap_time or 0
        t = Clock().clock
        t.sec, t.nanosec = ms // 1000, (ms % 1000) * 1_000_000
        return t

    def publish_odom(self):
        if self.yaw_ned is None:
            return
        n, e, d, vn, ve, vd = self.ned
        yaw = math.pi / 2 - self.yaw_ned
        odom = Odometry()
        odom.header.stamp = self.stamp()
        odom.header.frame_id, odom.child_frame_id = "map", "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = e, n
        odom.pose.pose.position.z = -d
        set_yaw(odom.pose.pose.orientation, yaw, self.roll, -self.pitch)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = ve, vn
        odom.twist.twist.linear.z = -vd
        self.odom_pub.publish(odom)
        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = "base_link"
        tf.transform.translation.x, tf.transform.translation.y = e, n
        tf.transform.translation.z = -d
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)

    def request_streams(self):
        now = time.monotonic()
        if now - self.last_request < 5.0:
            return
        self.last_request = now
        for msg_id, hz in ((MAV.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 25),
                           (MAV.MAVLINK_MSG_ID_ATTITUDE, 25),
                           (MAV.MAVLINK_MSG_ID_GPS_RAW_INT, 2),
                           (MAV.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 2)):
            self.command(MAV.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)
        if not self.origin:
            self.command(MAV.MAV_CMD_REQUEST_MESSAGE, MAV.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN)

    def command(self, cmd, *params):
        values = list(params) + [0.0] * (7 - len(params))
        with self.send_lock:
            self.conn.mav.command_long_send(self.conn.target_system, self.conn.target_component,
                                            cmd, 0, *values)

    def wait(self, check, timeout, step=0.1):
        end = time.monotonic() + timeout
        while time.monotonic() < end and self.alive:
            if check():
                return True
            time.sleep(step)
        return False

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.linear.y)
        self.cmd_time = time.monotonic()

    def stream(self):
        if not (self.streaming and self.conn and self.ned):
            return
        vx, vy = self.cmd
        silence = time.monotonic() - self.cmd_time
        if silence > self.cfg["silence_land"]:
            self.get_logger().error(f"немає команд {silence:.0f} с, посадка")
            self.streaming = False
            self.conn.set_mode("LAND")
            return
        if silence > self.cfg["cmd_timeout"]:
            vx = vy = 0.0
        up = self.cfg["alt_gain"] * (self.cfg["altitude"] + self.ned[2])
        up = max(-self.cfg["alt_rate_max"], min(self.cfg["alt_rate_max"], up))
        with self.send_lock:
            self.conn.mav.set_position_target_local_ned_send(
                0, self.conn.target_system, self.conn.target_component, MAV.MAV_FRAME_LOCAL_NED,
                VELOCITY_MASK, 0, 0, 0, vy, vx, -up, 0, 0, 0, self.hold_yaw, 0)

    def on_takeoff(self, _req, res):
        res.success = self.conn is not None and self.ned is not None and not self.busy
        res.message = "зліт розпочато" if res.success else "автопілот не готовий"
        if res.success:
            self.busy = True
            threading.Thread(target=self.takeoff, daemon=True).start()
        return res

    def takeoff(self):
        log = self.get_logger()
        try:
            self.conn.set_mode("GUIDED")
            if not self.wait(lambda: self.mode == "GUIDED", 10):
                self.text = "не вдалося ввімкнути GUIDED"
                return
            end = time.monotonic() + self.cfg["arm_timeout"]
            climbing = False
            while not climbing and time.monotonic() < end and self.alive:
                while not self.armed and time.monotonic() < end and self.alive:
                    self.command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                    self.wait(lambda: self.armed, 3)
                if not self.armed:
                    break
                self.hold_yaw = self.yaw_ned
                self.home = [round(self.ned[1], 3), round(self.ned[0], 3),
                             round(math.pi / 2 - self.yaw_ned, 4)]
                self.command(MAV.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, self.cfg["altitude"])
                climbing = self.wait(lambda: -self.ned[2] > 0.3, 10)
            if not climbing:
                self.text = "зліт не виконано"
                return
            if self.wait(lambda: -self.ned[2] > 0.9 * self.cfg["altitude"], 40):
                self.cmd, self.cmd_time = (0.0, 0.0), time.monotonic()
                self.streaming = True
                log.info("висоту набрано, приймаю команди швидкості")
            else:
                self.text = "висоту не набрано за 40 с"
        finally:
            self.busy = False

    def on_land(self, _req, res):
        self.streaming = False
        res.success = self.conn is not None
        if res.success:
            self.conn.set_mode("LAND")
        res.message = "посадка" if res.success else "немає зв'язку"
        return res

    def report(self):
        alt = -self.ned[2] if self.ned else None
        nav_ok = (self.gps_fix >= 3 and self.origin
                  and bool(self.ekf_flags & MAV.EKF_POS_HORIZ_ABS))
        self.fc_pub.publish(as_json(link=self.conn is not None, mode=self.mode, armed=self.armed,
                                    alt=alt, streaming=self.streaming, busy=self.busy,
                                    home=self.home, nav_ok=nav_ok, text=self.text))

    def close(self):
        self.alive = False
        self.streaming = False


def main():
    return spin(MavLink)
