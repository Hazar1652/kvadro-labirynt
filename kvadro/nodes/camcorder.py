import subprocess

from rclpy.node import Node
from sensor_msgs.msg import Image

from .common import SENSOR, spin


class Camcorder(Node):
    def __init__(self):
        super().__init__("camcorder")
        self.p = {x.name: x.value for x in self.declare_parameters("", [
            ("file", "overhead.mp4"), ("fps", 10)])}
        self.ffmpeg = None
        self.stamps = open(self.p["file"].rsplit(".", 1)[0] + "_frames.csv", "w")
        self.stamps.write("frame,stamp\n")
        self.frames = 0
        self.create_subscription(Image, "/overhead", self.on_image, SENSOR)

    def on_image(self, img):
        if self.ffmpeg is None:
            self.ffmpeg = subprocess.Popen(
                ["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                 "-s", f"{img.width}x{img.height}", "-r", str(self.p["fps"]), "-i", "-",
                 "-c:v", "libx264", "-preset", "veryfast", "-pix_fmt", "yuv420p",
                 self.p["file"]], stdin=subprocess.PIPE)
        try:
            self.ffmpeg.stdin.write(bytes(img.data))
        except BrokenPipeError:
            return
        self.stamps.write(f"{self.frames},{self.get_clock().now().nanoseconds * 1e-9:.3f}\n")
        self.frames += 1

    def close(self):
        if self.ffmpeg:
            self.ffmpeg.stdin.close()
            self.ffmpeg.wait(timeout=20)
        self.stamps.close()


def main():
    return spin(Camcorder)
