"""Sim only: a battery on battery_state (the Gazebo TB3 has none). Never on the real robot, it publishes its own.

Drains with the distance driven (odom), charges while /trash/charging is true.
"""

import math
import signal

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool


class FakeBattery(Node):
    def __init__(self):
        super().__init__("fake_battery", automatically_declare_parameters_from_overrides=True)
        self.level = self.param("initial")
        self.charging = False
        self.last_xy = None
        self.last_t = None
        self.pub = self.create_publisher(BatteryState, self.param("battery_topic"), 1)
        self.create_subscription(Odometry, self.param("odom_topic"), self.on_odom, 1)
        self.create_subscription(Bool, self.param("charging_topic"), self.on_charging, 1)
        self.create_timer(0.2, self.publish)

    def param(self, name):
        return self.get_parameter(name).value

    def on_odom(self, msg):
        xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.last_xy is not None and not self.charging:
            self.level -= math.hypot(xy[0] - self.last_xy[0], xy[1] - self.last_xy[1]) * self.param("drain_per_meter")
        self.last_xy = xy

    def on_charging(self, msg):
        if msg.data != self.charging:
            self.get_logger().info("charging" if msg.data else "charge stopped")
        self.charging = msg.data

    def publish(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.charging and self.last_t is not None:
            self.level += (t - self.last_t) * self.param("charge_rate")
        self.last_t = t
        self.level = max(0.0, min(1.0, self.level))
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = self.level
        msg.voltage = 11.0 + 1.6 * self.level
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeBattery()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
