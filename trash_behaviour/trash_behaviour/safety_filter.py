"""Safety filter, outside the tree (#16): /trash/cmd_vel_raw → cmd_vel. "Lidar safety stop always overrides
the behaviour" (PROJECT_PLAN §7).

- Reads scan itself, not /trash/safety/blocked: it still stops the robot if obstacle_detector or the tree dies.
- Forward motion is cut when something is closer than stop_distance ahead. Turning stays allowed (Run away).
- Speeds clamped to the Burger's limits.
- Watchdog: no command for `watchdog` seconds (tree stopped, crashed) → zero velocity. A scan older than that
  counts as blocked: no lidar, no driving forward.
"""

import math
import signal

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from trash_behaviour.lidar import closest_ahead


class SafetyFilter(Node):
    def __init__(self):
        super().__init__("safety_filter", automatically_declare_parameters_from_overrides=True)
        self.closest = math.inf
        self.scan_time = None
        self.cmd_time = None
        self.stopped = True
        self.pub = self.create_publisher(Twist, self.param("cmd_out_topic"), 1)
        self.create_subscription(Twist, self.param("cmd_in_topic"), self.on_cmd, 1)
        self.create_subscription(LaserScan, self.param("scan_topic"), self.on_scan, 1)
        self.create_timer(0.1, self.watchdog)

    def param(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, msg):
        self.closest = closest_ahead(msg, math.radians(self.param("half_angle_deg")))
        self.scan_time = self.now()

    def forward_allowed(self):
        fresh = self.scan_time is not None and self.now() - self.scan_time < self.param("watchdog")
        return fresh and self.closest >= self.param("stop_distance")

    def on_cmd(self, msg):
        out = Twist()
        out.linear.x = max(-self.param("max_linear"), min(self.param("max_linear"), msg.linear.x))
        out.angular.z = max(-self.param("max_angular"), min(self.param("max_angular"), msg.angular.z))
        if out.linear.x > 0.0 and not self.forward_allowed():
            out.linear.x = 0.0
        self.pub.publish(out)
        self.cmd_time = self.now()
        self.stopped = False

    def watchdog(self):
        if self.stopped or self.cmd_time is None:
            return
        if self.now() - self.cmd_time > self.param("watchdog"):
            self.pub.publish(Twist())
            self.stopped = True
            self.get_logger().warn("no command from the behaviour: robot stopped")


def main():
    rclpy.init()
    node = SafetyFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
