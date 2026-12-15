"""Test aid: virtual cans published on /trash/target, to test the tree without detector + localiser.

Launched instead of them with `fake_cans:=true`. A can in the "camera" field (range + field of view) is
published in `odom` (allowed by the behaviour, and what #13 will produce). A can on /trash/picked disappears.
"""

import math
import signal

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from trash_behaviour.geometry import normalize, yaw_from_quaternion


class FakeCans(Node):
    def __init__(self):
        super().__init__("fake_cans", automatically_declare_parameters_from_overrides=True)
        flat = list(self.param("cans"))  # [x1, y1, x2, y2, ...] in odom (start = 0, 0)
        self.cans = [(flat[i], flat[i + 1]) for i in range(0, len(flat) - 1, 2)]
        self.pose = None
        self.pub = self.create_publisher(PoseStamped, self.param("target_topic"), 1)
        self.create_subscription(Odometry, self.param("odom_topic"), self.on_odom, 1)
        self.create_subscription(PoseStamped, self.param("picked_topic"), self.on_picked, 1)
        self.create_timer(0.2, self.publish)
        self.get_logger().info(f"{len(self.cans)} virtual cans: {self.cans}")

    def param(self, name):
        return self.get_parameter(name).value

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))

    def on_picked(self, msg):
        picked = (msg.pose.position.x, msg.pose.position.y)
        before = len(self.cans)
        self.cans = [c for c in self.cans if math.hypot(c[0] - picked[0], c[1] - picked[1]) > 0.3]
        if len(self.cans) < before:
            self.get_logger().info(f"can removed, {len(self.cans)} left")

    def publish(self):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        half_fov = math.radians(self.param("fov_deg")) / 2
        visible = [
            (math.hypot(cx - x, cy - y), cx, cy)
            for cx, cy in self.cans
            if math.hypot(cx - x, cy - y) <= self.param("camera_range") and abs(normalize(math.atan2(cy - y, cx - x) - yaw)) <= half_fov
        ]
        if not visible:
            return
        _, cx, cy = min(visible)
        msg = PoseStamped()
        msg.header.frame_id = "odom"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = cx, cy
        msg.pose.orientation.w = 1.0
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeCans()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
