"""The behaviour tree (py_trees, ADR 0005). Pure Python: no rclpy, so it runs in the unit tests.

    → Root
    ├── ? Record Home
    │   ├── (Home is recorded ?)
    │   └── [Record Home]
    └── → TrashRobot                          reactive sequence (memory=False): re-checked every tick
        ├── ? Obstacle
        │   ├── (Is obstacle not in my direction ?)   ignored while charging (robot parked)
        │   └── [Run away]
        ├── ? Battery Home
        │   ├── (Is battery level > ε ?)      hysteresis: ε on a mission, battery_full while charging
        │   └── → Recharge
        │       ├── ? Go home ?
        │       │   ├── (At home ?)
        │       │   └── [Go home]
        │       └── [Charge]
        └── → Detection de cannette           sequence with memory: no re-detection during GO TO
            ├── ? Detection
            │   ├── (Can found ?)
            │   └── [Move around]
            ├── [GO TO]
            └── [Pick up]

`robot` provides the actions: move_towards(xy), wander(), avoid(), stop(), charge(), stop_charging(),
pick_up(xy), log(text), and now() in seconds. Sensors come through the blackboard: position, battery, obstacle_ahead, can_pose.
"""

import math
from dataclasses import dataclass

import py_trees
from py_trees.common import Access, Status
from py_trees.composites import Selector, Sequence


@dataclass
class TreeConfig:
    epsilon: float = 0.25  # battery below this on a mission → go home. Fixed for now (distance-based: later)
    battery_full: float = 0.90  # leave the charger at this level (hysteresis, problems.md 09/12)
    home_tolerance: float = 0.15  # m: "At home ?"
    can_approach_distance: float = 0.35  # m: stop this far from the can (scored within pickup_radius 0.45, sim_scoring.yaml)
    pickup_s: float = 12.0  # s stopped in front of the can (team 02/12, no claw). sim_scoring.yaml pickup_s (10) + margin
    turn_away_s: float = 4.0  # s turning on the spot after a pickup: the lidar can't see cans, don't drive into it


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class RobotBehaviour(py_trees.behaviour.Behaviour):
    def __init__(self, name, robot, read=(), write=()):
        super().__init__(name)
        self.robot = robot
        self.bb = self.attach_blackboard_client(name=name)
        for key in read:
            self.bb.register_key(key, access=Access.READ)
        for key in write:
            self.bb.register_key(key, access=Access.WRITE)


# Record Home
class HomeIsRecorded(RobotBehaviour):
    def __init__(self, robot):
        super().__init__("Home is recorded ?", robot, write=("home",))

    def update(self):
        return Status.SUCCESS if self.bb.exists("home") else Status.FAILURE


class RecordHome(RobotBehaviour):
    def __init__(self, robot):
        super().__init__("Record Home", robot, read=("position",), write=("home",))

    def update(self):
        self.bb.home = self.bb.position
        self.robot.log(f"home recorded at ({self.bb.home[0]:.2f}, {self.bb.home[1]:.2f})")
        return Status.SUCCESS


# Obstacle
class IsObstacleNotInMyDirection(RobotBehaviour):
    def __init__(self, robot):
        super().__init__("Is obstacle not in my direction ?", robot, read=("obstacle_ahead", "charging"))

    def update(self):
        if self.bb.charging:  # parked on the charger: running away would unplug it
            return Status.SUCCESS
        return Status.FAILURE if self.bb.obstacle_ahead else Status.SUCCESS


class RunAway(RobotBehaviour):
    def __init__(self, robot):
        super().__init__("Run away", robot, read=("obstacle_ahead",))

    def update(self):
        if self.bb.obstacle_ahead:
            self.robot.avoid()
            return Status.RUNNING
        return Status.SUCCESS


# Battery
class IsBatteryOk(RobotBehaviour):
    """Two thresholds: with one, the robot leaves as soon as it charges past ε, then comes straight back."""

    def __init__(self, robot, cfg):
        super().__init__("Is battery level > ε ?", robot, read=("battery",), write=("charging",))
        self.cfg = cfg
        self.bb.charging = False

    def update(self):
        threshold = self.cfg.battery_full if self.bb.charging else self.cfg.epsilon
        return Status.SUCCESS if self.bb.battery >= threshold else Status.FAILURE


class AtHome(RobotBehaviour):
    def __init__(self, robot, cfg):
        super().__init__("At home ?", robot, read=("position", "home"))
        self.cfg = cfg

    def update(self):
        return Status.SUCCESS if dist(self.bb.position, self.bb.home) <= self.cfg.home_tolerance else Status.FAILURE


class GoTo(RobotBehaviour):
    """Drive to the (x, y) in blackboard key `target_key`, stop within `tolerance` metres."""

    def __init__(self, name, robot, target_key, tolerance):
        super().__init__(name, robot, read=("position", target_key))
        self.target_key = target_key
        self.tolerance = tolerance

    def update(self):
        target = self.bb.get(self.target_key)
        if target is None:
            return Status.FAILURE
        if dist(self.bb.position, target) <= self.tolerance:
            self.robot.stop()
            return Status.SUCCESS
        self.robot.move_towards(target)
        return Status.RUNNING

    def terminate(self, new_status):
        if new_status == Status.INVALID:  # pre-empted by a higher-priority branch
            self.robot.stop()


class Charge(RobotBehaviour):
    """RUNNING until battery_full. Leaving charge mode is done in terminate(), see problems.md (09/12)."""

    def __init__(self, robot, cfg):
        super().__init__("Charge", robot, read=("battery",), write=("charging",))
        self.cfg = cfg

    def initialise(self):
        self.bb.charging = True
        self.robot.log("charging")

    def update(self):
        self.robot.charge()
        return Status.SUCCESS if self.bb.battery >= self.cfg.battery_full else Status.RUNNING

    def terminate(self, new_status):
        # Called on SUCCESS and on INVALID. At battery_full, "Is battery level > ε ?" usually succeeds first
        # and pre-empts Charge before update() sees it: charge mode must still end here.
        if self.bb.battery >= self.cfg.battery_full:
            self.bb.charging = False
            self.robot.stop_charging()
            self.robot.log("charged")


# Cans
class CanFound(RobotBehaviour):
    def __init__(self, robot):
        super().__init__("Can found ?", robot, read=("can_pose",))

    def update(self):
        return Status.SUCCESS if self.bb.can_pose is not None else Status.FAILURE


class MoveAround(RobotBehaviour):
    def __init__(self, robot):
        super().__init__("Move around", robot)

    def update(self):
        self.robot.wander()
        return Status.RUNNING  # explores until a can is seen

    def terminate(self, new_status):
        if new_status == Status.INVALID:
            self.robot.stop()


class PickUp(RobotBehaviour):
    """No claw: the pickup is staying stopped pickup_s in front of the can (how mission_run scores it).
    Then the can is marked as handled and the robot turns away for turn_away_s: the lidar plane (~0.18 m) is above
    the can, so driving straight on would push it (seen in sim 15/12, problems.md)."""

    def __init__(self, robot, cfg):
        super().__init__("Pick up", robot, write=("can_pose", "cans_collected"))
        self.cfg = cfg
        self.bb.cans_collected = 0
        self.started = None
        self.picked = False

    def initialise(self):
        self.started = self.robot.now()
        self.picked = False

    def update(self):
        elapsed = self.robot.now() - self.started
        if elapsed < self.cfg.pickup_s:
            self.robot.stop()
            return Status.RUNNING
        if not self.picked:
            self.robot.pick_up(self.bb.can_pose)
            self.bb.cans_collected += 1
            self.robot.log(f"can picked (total {self.bb.cans_collected})")
            self.picked = True
        if elapsed < self.cfg.pickup_s + self.cfg.turn_away_s:
            self.robot.avoid()  # turn on the spot
            return Status.RUNNING
        self.bb.can_pose = None
        self.robot.stop()
        return Status.SUCCESS

    def terminate(self, new_status):
        if new_status == Status.INVALID and self.picked:  # pre-empted while turning away: the can is still done
            self.bb.can_pose = None


def create_tree(robot, cfg=None):
    cfg = cfg or TreeConfig()

    record_home = Selector("Record Home", memory=False)
    record_home.add_children([HomeIsRecorded(robot), RecordHome(robot)])

    obstacle = Selector("Obstacle", memory=False)
    obstacle.add_children([IsObstacleNotInMyDirection(robot), RunAway(robot)])

    go_home = Selector("Go home ?", memory=False)
    go_home.add_children([AtHome(robot, cfg), GoTo("Go home", robot, "home", cfg.home_tolerance)])
    recharge = Sequence("Recharge", memory=True)
    recharge.add_children([go_home, Charge(robot, cfg)])
    battery_home = Selector("Battery Home", memory=False)
    battery_home.add_children([IsBatteryOk(robot, cfg), recharge])

    detection = Selector("Detection", memory=False)
    detection.add_children([CanFound(robot), MoveAround(robot)])
    can_task = Sequence("Detection de cannette", memory=True)
    can_task.add_children([detection, GoTo("GO TO", robot, "can_pose", cfg.can_approach_distance), PickUp(robot, cfg)])

    trash_robot = Sequence("TrashRobot", memory=False)
    trash_robot.add_children([obstacle, battery_home, can_task])

    root = Sequence("Root", memory=False)
    root.add_children([record_home, trash_robot])
    return root
