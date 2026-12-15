"""scan → /trash/safety/blocked (std_msgs/Bool), the tree's "Is obstacle not in my direction ?".

Hysteresis: blocked under stop_distance in a narrow cone, clear again only over clear_distance in a wider one.
With one threshold the robot turns just enough to put the obstacle on the cone's edge, then skims along it.
The lidar plane is ~0.18 m high: cans are not obstacles (architecture.md).
"""

import math
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from trash_behaviour.lidar import closest_ahead


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__("obstacle_detector", automatically_declare_parameters_from_overrides=True)
        self.blocked = False
        self.pub = self.create_publisher(Bool, self.param("blocked_topic"), 1)
        self.create_subscription(LaserScan, self.param("scan_topic"), self.on_scan, 1)

    def param(self, name):
        return self.get_parameter(name).value

    def on_scan(self, msg):
        if self.blocked:
            self.blocked = closest_ahead(msg, math.radians(self.param("clear_half_angle_deg"))) < self.param("clear_distance")
        else:
            self.blocked = closest_ahead(msg, math.radians(self.param("stop_half_angle_deg"))) < self.param("stop_distance")
        self.pub.publish(Bool(data=self.blocked))


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
