"""Receipt-only device liveness, never a source-time/physical safety certificate."""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan


class DeviceGuard(Node):
    def __init__(self):
        super().__init__("hardware_device_guard")
        self.started = time.monotonic()
        self.latest = {}
        self.scan = self.create_subscription(LaserScan, "hardware/raw_scan", lambda _: self.seen("scan"), qos_profile_sensor_data)
        self.color = self.create_subscription(Image, "camera/color/image_raw", lambda _: self.seen("color"), qos_profile_sensor_data)
        self.depth = self.create_subscription(Image, "camera/aligned_depth_to_color/image_raw", lambda _: self.seen("depth"), qos_profile_sensor_data)
        self.timer = self.create_timer(.1, self.check)

    def seen(self, name):
        self.latest[name] = time.monotonic()

    def check(self):
        now = time.monotonic()
        if now-self.started < 10:
            return
        for name, timeout in (("scan", .75), ("color", .5), ("depth", .5)):
            if name not in self.latest or now-self.latest[name] > timeout:
                raise RuntimeError("required hardware stream missing/stale (receipt only): " + name)


def main():
    rclpy.init()
    node = DeviceGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
