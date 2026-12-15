"""The tree's decisions in forced situations, with a kinematic fake robot (no ROS, no Gazebo).

Each test sets battery / cans / obstacles, ticks the tree and checks what the robot did.
"""

import math

import py_trees
import pytest
from trash_behaviour.geometry import optical_to_odom, update_target
from trash_behaviour.lidar import closest_in_cone
from trash_behaviour.tree import TreeConfig, create_tree

CFG = TreeConfig(pickup_s=0.5, turn_away_s=0.3)  # 5 and 3 ticks of 0.1 s
DT = 0.1
SPEED = 0.25  # m per tick
DRAIN = 0.004  # battery per tick while moving
CHARGE = 0.03  # battery per tick while charging
CAMERA_RANGE = 2.0


class FakeRobot:
    def __init__(self, battery, cans):
        self.x = self.y = self.heading = 0.0
        self.battery = battery
        self.cans = list(cans)
        self.charging = False
        self.t = 0.0

    def now(self):
        return self.t

    def visible_can(self):
        seen = [c for c in self.cans if math.hypot(c[0] - self.x, c[1] - self.y) <= CAMERA_RANGE]
        return min(seen, key=lambda c: math.hypot(c[0] - self.x, c[1] - self.y)) if seen else None

    def move_towards(self, target):
        dx, dy = target[0] - self.x, target[1] - self.y
        d = math.hypot(dx, dy)
        if d > 0:
            step = min(SPEED, d)
            self.x += step * dx / d
            self.y += step * dy / d
        self.battery -= DRAIN

    def wander(self):
        self.heading += 0.3
        self.move_towards((self.x + math.cos(self.heading), self.y + math.sin(self.heading)))

    def avoid(self):
        self.heading += math.pi / 2
        if getattr(self, "picked_at", None) is not None:
            self.turned_after_pickup = getattr(self, "turned_after_pickup", 0) + 1

    def stop(self):
        pass

    def charge(self):
        self.charging = True
        self.battery = min(1.0, self.battery + CHARGE)

    def stop_charging(self):
        self.charging = False

    def pick_up(self, can):
        self.picked_at = (self.x, self.y)
        if can in self.cans:
            self.cans.remove(can)

    def log(self, text):
        pass


@pytest.fixture(autouse=True)
def clean_blackboard():
    py_trees.blackboard.Blackboard.clear()  # global: emptied between tests
    yield
    py_trees.blackboard.Blackboard.clear()


def run(battery=0.9, cans=(), obstacle=lambda trace: False, ticks=200):
    """Tick the tree; returns (robot, trace) with trace = [(running leaf, battery, charging flag)] per tick."""
    robot = FakeRobot(battery, cans)
    bb = py_trees.blackboard.Client(name="Sensors")
    for key in ("position", "battery", "obstacle_ahead", "can_pose"):
        bb.register_key(key, access=py_trees.common.Access.WRITE)
    bb.can_pose = None
    flags = py_trees.blackboard.Client(name="test")
    flags.register_key("charging", access=py_trees.common.Access.READ)
    tree = py_trees.trees.BehaviourTree(create_tree(robot, CFG))
    trace = []
    for _ in range(ticks):
        bb.position = (robot.x, robot.y)
        bb.battery = robot.battery
        bb.obstacle_ahead = obstacle(trace)
        if bb.can_pose is None:
            bb.can_pose = robot.visible_can()
        tree.tick()
        robot.t += DT
        tip = tree.tip()
        trace.append((tip.name if tip else None, robot.battery, flags.charging))
    return robot, trace


def actions(trace):
    out = []
    for name, *_ in trace:
        if not out or out[-1] != name:
            out.append(name)
    return out


def battery_when_leaving_charge(trace):
    """Battery when the robot goes back to work after charging (+ that tick's drain: same-tick start)."""
    charged = False
    for name, battery, _ in trace:
        if name == "Charge":
            charged = True
        elif charged and name in ("Move around", "GO TO", "Go home"):
            return battery + DRAIN
    return None


def test_home_recorded_once():
    robot, trace = run(cans=[(1.0, 0.0), (0.0, 1.5)], ticks=150)
    assert "Record Home" not in [name for name, *_ in trace[1:]]


def test_robot_turns_away_after_a_pickup():
    """The lidar can't see cans: after a pickup the robot turns instead of driving into the can (problems.md 15/12)."""
    robot, _ = run(cans=[(1.0, 0.0)], ticks=40)
    assert robot.turned_after_pickup >= CFG.turn_away_s / DT - 1


def test_no_can_explores():
    _, trace = run(cans=[], ticks=60)
    assert "Move around" in actions(trace)
    assert "GO TO" not in actions(trace)


def test_visible_can_is_approached_then_search_resumes():
    robot, trace = run(cans=[(1.0, 0.0)], ticks=40)
    names = actions(trace)
    assert sum(1 for name, *_ in trace if name == "Pick up") >= CFG.pickup_s / DT  # stays stopped pickup_s
    assert names.index("GO TO") < names.index("Pick up")
    assert robot.cans == []
    assert names[-1] == "Move around"
    assert math.hypot(1.0 - robot.picked_at[0], robot.picked_at[1]) <= CFG.can_approach_distance  # stopped short of the can


def test_low_battery_charges_to_full():
    _, trace = run(battery=CFG.epsilon - 0.05, cans=[], ticks=120)
    names = actions(trace)
    assert names.index("Charge") < names.index("Move around")
    assert battery_when_leaving_charge(trace) >= CFG.battery_full


def test_charge_mode_ends_when_full():
    """Regression (problems.md 09/12): the condition saw 90 % first and charge mode never ended."""
    _, trace = run(battery=CFG.epsilon - 0.05, cans=[], ticks=120)
    after_charge = [charging for name, _, charging in trace if name == "Move around"]
    assert after_charge and not any(after_charge)


def test_obstacle_while_charging_does_not_interrupt_it():
    def obstacle_during_charge(trace):
        return sum(1 for name, *_ in trace if name == "Charge") in (5, 6, 7)

    _, trace = run(battery=CFG.epsilon - 0.05, cans=[], obstacle=obstacle_during_charge, ticks=150)
    assert battery_when_leaving_charge(trace) >= CFG.battery_full


def test_low_battery_during_go_to_then_back_to_the_same_can():
    robot, trace = run(battery=CFG.epsilon + 0.02, cans=[(1.9, 0.0)], ticks=150)
    names = actions(trace)
    assert names.index("GO TO") < names.index("Go home") < names.index("Charge") < names.index("Pick up")
    assert names[names.index("Pick up") - 1] == "GO TO"
    assert robot.cans == []


def test_obstacle_during_go_to_then_resume():
    robot, trace = run(cans=[(1.5, 0.0)], obstacle=lambda trace: 2 <= len(trace) <= 4, ticks=60)
    names = actions(trace)
    i = names.index("Run away")
    assert names[i - 1] == "GO TO" and "GO TO" in names[i + 1 :]
    assert robot.cans == []


def test_obstacle_has_priority_over_low_battery():
    _, trace = run(battery=CFG.epsilon - 0.05, cans=[], obstacle=lambda trace: len(trace) < 3, ticks=60)
    names = actions(trace)
    assert names[0] == "Run away"
    assert "Charge" in names


def test_optical_point_straight_ahead_lands_in_front_of_the_robot():
    # robot at (1, 2) facing +y; can 1.5 m ahead on the optical axis
    x, y = optical_to_odom((0.0, 0.0, 1.5), (1.0, 2.0), math.pi / 2, camera_x_offset=0.0)
    assert math.isclose(x, 1.0, abs_tol=1e-9) and math.isclose(y, 3.5)
    # optical x is to the right: 0.5 m right of a robot facing +x is -y
    x, y = optical_to_odom((0.5, 0.0, 1.0), (0.0, 0.0), 0.0, camera_x_offset=0.0)
    assert math.isclose(x, 1.0) and math.isclose(y, -0.5)
    # camera 0.0925 m ahead of base_link, depth of the can's front surface + its radius = the can's centre
    x, y = optical_to_odom((0.0, 0.0, 0.3), (0.0, 0.0), 0.0, camera_x_offset=0.0925, can_radius=0.033)
    assert math.isclose(x, 0.4255) and math.isclose(y, 0.0, abs_tol=1e-9)


def test_lidar_cone_ignores_beams_behind_and_invalid_ranges():
    n = 360
    ranges = [math.inf] * n
    ranges[180] = 0.2  # behind
    ranges[0] = 0.0  # invalid (TB3 reports 0)
    ranges[10] = 0.5  # 10° to the left, in a ±30° cone
    closest = closest_in_cone(ranges, 0.0, 2 * math.pi / n, 0.12, 3.5, math.radians(30))
    assert closest == 0.5


TARGET = {"max_range": 1.8, "same_bearing": math.radians(15), "small_correction": 0.3}


def test_far_can_is_not_locked():
    assert update_target(None, (2.5, 0.0), (0.0, 0.0), **TARGET) is None
    assert update_target(None, (1.5, 0.0), (0.0, 0.0), **TARGET) == (1.5, 0.0)


def test_closer_look_replaces_a_target_placed_on_the_wall():
    """Regression (problems.md 15/12): the far estimate landed on the wall behind the can, the closer one is right."""
    robot = (1.16, 0.46)
    on_wall, real_can = (1.99, 2.31), (1.7, 1.66)  # same direction from the robot, the real can is closer
    assert update_target(on_wall, real_can, robot, **TARGET) == real_can


def test_another_can_elsewhere_does_not_steal_the_target():
    locked = (1.0, 0.0)
    assert update_target(locked, (0.0, 1.0), (0.0, 0.0), **TARGET) == locked  # 90° away
    assert update_target(locked, (2.5, 0.1), (0.0, 0.0), **TARGET) == locked  # same direction but farther


def test_small_correction_is_accepted():
    assert update_target((1.0, 0.0), (1.1, 0.15), (0.0, 0.0), **TARGET) == (1.1, 0.15)
