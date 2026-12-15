"""The robot as the tree sees it: ROS subscriptions in, Twist commands out.

/trash/target arrives as in ADR 0003: a PoseStamped in the depth optical frame (x right, y down, z forward).
The tree needs it in `odom` (it drives with odometry), so it is converted here until #13 moves it to `odom`:
- target_transform "manual" (default): camera assumed on the robot's centre line, `camera_x_offset` ahead of
  base_link, looking forward. Needs no TF, so it doesn't depend on the open frame question (#12).
- target_transform "tf": tf2 lookup odom ← the message's frame.
A target already in `odom` (after #13, or fake_cans) is used as is.
"""

import math
import random

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool

from trash_behaviour.geometry import normalize, optical_to_odom, rotate, yaw_from_quaternion


class RosRobot:
    def __init__(self, node, param):
        self.node = node
        self.param = param
        self.rng = random.Random()
        self.x = self.y = self.yaw = 0.0
        self.odom_ok = False
        self.battery = None
        self.blocked = False
        self.target = None
        self.target_stamp = None
        self.picked = []
        self.wander_w = 0.0
        self.wander_until = 0.0
        self.tf_buffer = None
        if param("target_transform") == "tf":
            from tf2_ros import Buffer, TransformListener  # only needed in tf mode

            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, node)

        self.cmd_pub = node.create_publisher(Twist, param("cmd_topic"), 1)
        self.charging_pub = node.create_publisher(Bool, param("charging_topic"), 1)
        self.picked_pub = node.create_publisher(PoseStamped, param("picked_topic"), 1)
        node.create_subscription(Odometry, param("odom_topic"), self.on_odom, 1)  # reliable, newest only (ADR 0003)
        node.create_subscription(BatteryState, param("battery_topic"), self.on_battery, 1)
        node.create_subscription(Bool, param("blocked_topic"), self.on_blocked, 1)
        node.create_subscription(PoseStamped, param("target_topic"), self.on_target, 1)

    # callbacks
    def on_odom(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.odom_ok = True

    def on_battery(self, msg):
        p = msg.percentage
        if math.isnan(p) or p <= 0.0:  # real TB3 may only fill the voltage: 3S LiPo, 11.0 V → 0 %, 12.6 V → 100 %
            p = (msg.voltage - 11.0) / (12.6 - 11.0)
        elif p > 1.0:  # some drivers publish percent
            p /= 100.0
        self.battery = max(0.0, min(1.0, p))

    def on_blocked(self, msg):
        self.blocked = msg.data

    def on_target(self, msg):
        xy = self.to_odom(msg)
        if xy is None:
            return
        if any(math.hypot(xy[0] - q[0], xy[1] - q[1]) < self.param("picked_radius") for q in self.picked):
            return  # a can we already handled: the localiser still sees it
        self.target = xy
        self.target_stamp = self.now()

    def to_odom(self, msg):
        p = msg.pose.position
        frame = msg.header.frame_id
        if frame in ("odom", ""):
            return (p.x, p.y)
        if self.tf_buffer is None:
            return optical_to_odom((p.x, p.y, p.z), (self.x, self.y), self.yaw, self.param("camera_x_offset"), self.param("can_radius"))
        try:
            t = self.tf_buffer.lookup_transform("odom", frame, Time(), timeout=Duration(seconds=0.05))
        except Exception as e:  # tf2 raises several types (lookup, connectivity, extrapolation)
            self.node.get_logger().warn(f"no TF odom <- {frame}: {e}", throttle_duration_sec=5.0)
            return None
        d = math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z) or 1.0
        k = 1.0 + self.param("can_radius") / d  # front surface → centre, along the ray
        r = rotate(t.transform.rotation, (k * p.x, k * p.y, k * p.z))
        return (r[0] + t.transform.translation.x, r[1] + t.transform.translation.y)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    # sensors
    def position(self):
        return (self.x, self.y)

    def visible_can(self):
        if self.target is None or self.now() - self.target_stamp > self.param("target_timeout"):
            return None
        return self.target

    # actions
    def publish(self, v, w):
        msg = Twist()
        msg.linear.x = max(-self.param("max_linear"), min(self.param("max_linear"), v))
        msg.angular.z = max(-self.param("max_angular"), min(self.param("max_angular"), w))
        self.cmd_pub.publish(msg)

    def move_towards(self, target):
        dx, dy = target[0] - self.x, target[1] - self.y
        error = normalize(math.atan2(dy, dx) - self.yaw)
        if abs(error) > 0.4:  # badly oriented: turn on the spot
            self.publish(0.0, 2.0 * error)
        else:
            self.publish(self.param("max_linear"), 2.0 * error)

    def wander(self):
        if math.hypot(self.x, self.y) > self.param("wander_radius"):
            self.move_towards((0.0, 0.0))  # too far from the start: head back
            return
        now = self.now()
        if now > self.wander_until:  # a new random turn every 1-3 s
            self.wander_w = self.rng.uniform(-0.8, 0.8)
            self.wander_until = now + self.rng.uniform(1.0, 3.0)
        self.publish(0.6 * self.param("max_linear"), self.wander_w)

    def avoid(self):
        self.publish(0.0, 0.8)  # turn on the spot until the way is clear

    def stop(self):
        self.publish(0.0, 0.0)

    def charge(self):
        self.stop()
        self.charging_pub.publish(Bool(data=True))

    def stop_charging(self):
        self.charging_pub.publish(Bool(data=False))

    def pick_up(self, can):
        self.stop()
        self.picked.append(can)
        self.target = None
        msg = PoseStamped()
        msg.header.frame_id = "odom"
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = can
        msg.pose.orientation.w = 1.0
        self.picked_pub.publish(msg)

    def log(self, text):
        self.node.get_logger().info(text)
