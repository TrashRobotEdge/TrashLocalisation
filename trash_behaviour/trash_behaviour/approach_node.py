"""Baseline behaviour (ADR 0004) as a small FSM: SWEEP the floor -> APPROACH a can -> PICKUP -> RESUME the lane. Lidar stop overrides.

Plain Enum + next_state(): the lab's turtlebot3_fsm is a node with int states, nothing to reuse. The behaviour tree is #18-#19.
Target in the camera optical frame (x right, z forward) until #13 moves it to odom.
"""

import math
import signal
from enum import Enum, auto

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

GAINS = ("sweep_drive", "max_turn", "turn_first", "goal_tol", "k_turn", "k_drive", "max_drive", "stop_dist", "arrive_tol", "safety_dist")


def front_min(scan: LaserScan, cone: float) -> float:
    """Closest valid lidar range within +-cone rad of straight ahead (angle 0), inf if none."""
    r = np.asarray(scan.ranges, dtype=float)
    a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    a = (a + math.pi) % (2 * math.pi) - math.pi  # this lidar scans 0..2pi, so wrap to -pi..pi
    ok = np.isfinite(r) & (r >= scan.range_min) & (np.abs(a) <= cone)
    return float(r[ok].min()) if ok.any() else math.inf


class State(Enum):
    SWEEP = auto()
    APPROACH = auto()
    PICKUP = auto()
    RESUME = auto()
    DONE = auto()


def lane_points(surface_x: float, surface_y: float, lane_width: float) -> list[tuple[float, float]]:
    """Odom waypoints of the sweep, then home. The robot starts at (0, 0), lane_width / 2 from the two near walls:
    lane 1 along +x, the next lanes towards +y, alternating direction."""
    x_end = surface_x - lane_width  # the same half lane from the far wall
    lanes = math.ceil(surface_y / lane_width - 1e-9)
    points = []
    for k in range(lanes):
        x = x_end if k % 2 == 0 else 0.0
        points.append((x, k * lane_width))
        if k < lanes - 1:
            points.append((x, (k + 1) * lane_width))
    return points + [(0.0, 0.0)]


def near(pose, goal, tol: float) -> bool:
    return math.hypot(goal[0] - pose[0], goal[1] - pose[1]) <= tol


def next_state(state: State, target, finished: bool, p: dict) -> State:
    """target = (x, z) or None. finished = this state's job is done: the sweep visited every point (home included),
    the pickup wait is over, or the robot is back on its lane. RESUME ignores targets: a can left in view isn't re-picked."""
    if state is State.SWEEP:
        return State.DONE if finished else State.APPROACH if target else State.SWEEP
    if state is State.APPROACH:
        if target is None:
            return State.RESUME
        return State.PICKUP if target[1] <= p["stop_dist"] + p["arrive_tol"] else State.APPROACH
    if state is State.PICKUP:
        return State.RESUME if finished else State.PICKUP
    if state is State.RESUME:
        return State.SWEEP if finished else State.RESUME
    return state


def go_to(pose, goal, p: dict) -> tuple[float, float]:
    """(x, y, yaw) in odom -> (linear, angular) towards goal: turn first, then drive."""
    error = math.atan2(goal[1] - pose[1], goal[0] - pose[0]) - pose[2]
    error = (error + math.pi) % (2 * math.pi) - math.pi
    angular = max(-p["max_turn"], min(p["k_turn"] * error, p["max_turn"]))
    return (p["sweep_drive"] if abs(error) < p["turn_first"] else 0.0), angular


def command(state: State, target, ahead: float, pose, goal, p: dict) -> tuple[float, float]:
    """-> (linear m/s, angular rad/s) for this state. target = (x, z) in metres,
    ahead = front_min(), goal = the point to drive to (SWEEP, RESUME)."""
    if state is State.APPROACH:
        x, z = target
        linear = min(max(p["k_drive"] * (z - p["stop_dist"]), 0.0), p["max_drive"])
        angular = -p["k_turn"] * math.atan2(x, z)  # target on the right (x > 0) -> turn right (negative z)
    elif state in (State.SWEEP, State.RESUME):
        linear, angular = go_to(pose, goal, p)
    else:
        return 0.0, 0.0
    if ahead < p["safety_dist"]:
        linear = 0.0  # safety stop wins over everything
    return linear, angular


class ApproachNode(Node):
    def __init__(self):
        super().__init__("trash_behaviour", automatically_declare_parameters_from_overrides=True)
        self.p = {name: self.param(name) for name in GAINS}
        self.cone = self.param("front_cone")
        self.timeout = self.param("target_timeout")
        self.pickup_s = self.param("pickup_s") + self.param("pickup_margin")
        self.target, self.target_time, self.ahead = None, None, math.inf
        self.state, self.pose = State.SWEEP, None
        self.points = lane_points(self.param("surface_x"), self.param("surface_y"), self.param("lane_width"))
        self.next_point = 0
        self.resume_point, self.pickup_start = None, None
        self.create_subscription(Odometry, self.param("odom_topic"), self.on_odom, 1)
        self.pub = self.create_publisher(Twist, self.param("cmd_vel_topic"), 1)
        self.create_subscription(PoseStamped, self.param("target_topic"), self.on_target, 1)
        self.create_subscription(LaserScan, self.param("scan_topic"), self.on_scan, 1)
        self.create_timer(1.0 / self.param("rate"), self.tick)

    def param(self, name):
        return self.get_parameter(name).value  # raises if config/approach.yaml lacks it

    def on_target(self, msg: PoseStamped):
        self.target = (msg.pose.position.x, msg.pose.position.z)
        self.target_time = self.get_clock().now()

    def on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def on_scan(self, msg: LaserScan):
        self.ahead = front_min(msg, self.cone)

    def tick(self):
        if self.pose is None:
            return  # no odometry yet
        fresh = self.target_time is not None and (self.get_clock().now() - self.target_time).nanoseconds < self.timeout * 1e9
        target = self.target if fresh else None
        now = self.get_clock().now()
        if self.state is State.SWEEP and near(self.pose, self.points[self.next_point], self.p["goal_tol"]):
            self.next_point += 1
        finished = {
            State.SWEEP: self.next_point >= len(self.points),
            State.PICKUP: self.pickup_start is not None and (now - self.pickup_start).nanoseconds >= self.pickup_s * 1e9,
            State.RESUME: self.resume_point is not None and near(self.pose, self.resume_point, self.p["goal_tol"]),
        }.get(self.state, False)
        new = next_state(self.state, target, finished, self.p)
        if new is not self.state:
            self.get_logger().info(f"{self.state.name} -> {new.name}")
            if new is State.APPROACH and self.state is State.SWEEP:
                self.resume_point = self.pose[:2]  # the lane point where it left
            if new is State.PICKUP:
                self.pickup_start = now
            self.state = new
        goal = self.resume_point if self.state is State.RESUME else self.points[min(self.next_point, len(self.points) - 1)]
        linear, angular = command(self.state, target, self.ahead, self.pose, goal, self.p)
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
