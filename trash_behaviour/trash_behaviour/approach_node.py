"""Baseline behaviour (ADR 0004) as a small FSM: SEARCH -> APPROACH -> ARRIVED. Lidar stop overrides.

Plain Enum + next_state(): the lab's turtlebot3_fsm is a node with int states, nothing to reuse. The behaviour tree is #18-#19.
Target in the camera optical frame (x right, z forward) until #13 moves it to odom.
"""

import math
import signal
from enum import Enum, auto

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

GAINS = ("search_turn", "k_turn", "k_drive", "max_drive", "stop_dist", "arrive_tol", "safety_dist")


def front_min(scan: LaserScan, cone: float) -> float:
    """Closest valid lidar range within +-cone rad of straight ahead (angle 0), inf if none."""
    r = np.asarray(scan.ranges, dtype=float)
    a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    a = (a + math.pi) % (2 * math.pi) - math.pi  # this lidar scans 0..2pi, so wrap to -pi..pi
    ok = np.isfinite(r) & (r >= scan.range_min) & (np.abs(a) <= cone)
    return float(r[ok].min()) if ok.any() else math.inf


class State(Enum):
    SEARCH = auto()
    APPROACH = auto()
    ARRIVED = auto()


def next_state(state: State, target, p: dict) -> State:
    """target = (x, z) or None. ARRIVED holds while the target stays in view, so it doesn't flicker at stop_dist."""
    if target is None:
        return State.SEARCH
    if state is State.ARRIVED or target[1] <= p["stop_dist"] + p["arrive_tol"]:
        return State.ARRIVED
    return State.APPROACH


def command(state: State, target, ahead: float, p: dict) -> tuple[float, float]:
    """-> (linear m/s, angular rad/s) for this state. target = (x, z) in metres, ahead = front_min()."""
    if state is State.SEARCH:
        return 0.0, p["search_turn"]  # turn on the spot
    if state is State.ARRIVED:
        return 0.0, 0.0
    x, z = target
    angular = -p["k_turn"] * math.atan2(x, z)  # target on the right (x > 0) -> turn right (negative z)
    linear = min(max(p["k_drive"] * (z - p["stop_dist"]), 0.0), p["max_drive"])
    if ahead < p["safety_dist"]:
        linear = 0.0  # safety stop wins over everything
    return linear, angular


class ApproachNode(Node):
    def __init__(self):
        super().__init__("trash_behaviour", automatically_declare_parameters_from_overrides=True)
        self.p = {name: self.param(name) for name in GAINS}
        self.cone = self.param("front_cone")
        self.timeout = self.param("target_timeout")
        self.target, self.target_time, self.ahead = None, None, math.inf
        self.state = State.SEARCH
        self.pub = self.create_publisher(Twist, self.param("cmd_vel_topic"), 1)
        self.create_subscription(PoseStamped, self.param("target_topic"), self.on_target, 1)
        self.create_subscription(LaserScan, self.param("scan_topic"), self.on_scan, 1)
        self.create_timer(1.0 / self.param("rate"), self.tick)

    def param(self, name):
        return self.get_parameter(name).value  # raises if config/approach.yaml lacks it

    def on_target(self, msg: PoseStamped):
        self.target = (msg.pose.position.x, msg.pose.position.z)
        self.target_time = self.get_clock().now()

    def on_scan(self, msg: LaserScan):
        self.ahead = front_min(msg, self.cone)

    def tick(self):
        fresh = self.target_time is not None and (self.get_clock().now() - self.target_time).nanoseconds < self.timeout * 1e9
        target = self.target if fresh else None
        new = next_state(self.state, target, self.p)
        if new is not self.state:
            self.get_logger().info(f"{self.state.name} -> {new.name}")
            self.state = new
        linear, angular = command(self.state, target, self.ahead, self.p)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = linear, angular
        self.pub.publish(cmd)


def main():
    # No rclpy SIGINT handler: it shuts the context down before the stop command below can go out
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ApproachNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C comes twice (terminal + launch): let cleanup finish
        node.pub.publish(Twist())  # leave the robot stopped
        node.destroy_node()
        rclpy.try_shutdown()
