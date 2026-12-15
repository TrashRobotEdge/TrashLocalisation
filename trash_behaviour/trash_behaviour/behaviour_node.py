"""The behaviour tree node: copies the sensors into the blackboard and ticks the tree (default 10 Hz).

Publishes on /trash/cmd_vel_raw, never on cmd_vel: safety_filter sits in between (#16).
"""

import math
import signal

import py_trees
import rclpy
from py_trees.common import Access
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from trash_behaviour.geometry import update_target
from trash_behaviour.ros_robot import RosRobot
from trash_behaviour.tree import TreeConfig, create_tree


class BehaviourNode(Node):
    def __init__(self):
        super().__init__("trash_behaviour", automatically_declare_parameters_from_overrides=True)
        self.robot = RosRobot(self, self.param)
        cfg = TreeConfig(
            epsilon=self.param("battery_low"),
            battery_full=self.param("battery_full"),
            home_tolerance=self.param("home_tolerance"),
            can_approach_distance=self.param("can_approach_distance"),
            pickup_s=self.param("pickup_s"),
            turn_away_s=self.param("turn_away_s"),
        )
        self.bb = py_trees.blackboard.Client(name="Sensors")
        for key in ("position", "battery", "obstacle_ahead", "can_pose"):
            self.bb.register_key(key, access=Access.WRITE)
        self.bb.can_pose = None
        self.tree = py_trees.trees.BehaviourTree(create_tree(self.robot, cfg))
        self.get_logger().info("\n" + py_trees.display.unicode_tree(self.tree.root))
        self.last_tip = None
        self.create_timer(self.param("tick_period"), self.tick)

    def param(self, name):
        return self.get_parameter(name).value  # raises if config/behaviour.yaml lacks it

    def tick(self):
        if not self.robot.odom_ok:
            self.get_logger().info("waiting for odom", throttle_duration_sec=2.0)
            return
        if self.robot.battery is None:
            self.get_logger().warn("no battery_state: battery assumed full", throttle_duration_sec=10.0)

        self.bb.position = self.robot.position()
        self.bb.battery = self.robot.battery if self.robot.battery is not None else 1.0
        self.bb.obstacle_ahead = self.robot.blocked
        # Lock a can within max_target_range, then refine it with closer looks at the same can until Pick up
        self.bb.can_pose = update_target(
            self.bb.can_pose,
            self.robot.visible_can(),
            self.robot.position(),
            self.param("max_target_range"),
            math.radians(self.param("refine_bearing_deg")),
            self.param("refine_radius"),
        )

        self.tree.tick()

        tip = self.tree.tip()
        name = tip.name if tip else None
        if name != self.last_tip:
            self.get_logger().info(f"battery={self.bb.battery:4.0%}  pos=({self.robot.x:5.2f},{self.robot.y:5.2f})  -> {name}")
            self.last_tip = name


def main():
    rclpy.init()
    node = BehaviourNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C comes twice (terminal + launch): let cleanup finish
        if rclpy.ok():  # after a launch SIGINT the context is already gone; safety_filter's watchdog stops the robot then
            node.robot.stop()
        node.destroy_node()
        rclpy.try_shutdown()
