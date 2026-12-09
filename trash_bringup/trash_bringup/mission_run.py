"""One sim mission, scored (#72): launch the mission world, watch the robot, delete each can it picks up, write one CSV row.

    ros2 run trash_bringup mission_run --surface 36 --cans 5 --seed 0 [--out mission_runs.csv] [--variant hsv-red] [--max-rate 7.5]

- Pickup = robot stopped >= pickup_s within pickup_radius of a can: the can model is deleted, like a claw would.
  A stop that long with no can near = a false pickup. Settings: config/sim_scoring.yaml.
- The run ends when every can is picked, or after max_min of sim time.
- Never run the sim faster than real time: the detector's latency is wall-clock, so a faster sim = a slower robot brain.
  The real-time factor is in the row.
- Robot position = Gazebo's odometry. The robot spawns at the world origin, so odom ~ world.
- Each run gets its own Gazebo partition and kills its own server at the end: the server outlives the launch (#65).
"""

import argparse
import csv
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

from trash_bringup.mission_world import can_positions, detector_max_rate, load_config

ODOM_TOPIC = "odom"
REMOVE_SERVICE = "/world/default/remove"  # "default" = the <world name> in mission.sdf
REMOVE_TIMEOUT_MS = "2000"
CAN_PREFIX = "can_"  # model names written by mission_world.can()


def commit() -> str:
    """This repo's commit (+ "-dirty"), so each row traces back to the code that made it."""
    repo = Path(__file__).resolve().parent
    sha = subprocess.run(["git", "-C", str(repo), "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(["git", "-C", str(repo), "status", "--porcelain"], capture_output=True, text=True).stdout.strip()
    return sha + ("-dirty" if dirty else "")


class Watcher(Node):
    """Scores pickups from odometry: a long enough stop near a can removes it."""

    def __init__(self, cans: list, cfg: dict, env: dict):
        super().__init__("mission_run", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.cans, self.cfg, self.env = dict(enumerate(cans)), cfg, env
        self.picked = 0
        self.false = 0
        self.t0 = None  # sim seconds of the first odom message
        self.now = None  # sim seconds of the latest one
        self.moved = False  # ignore the stop before the nodes start: it isn't a decision
        self.stopped_since = None
        self.scored = False
        self.create_subscription(Odometry, ODOM_TOPIC, self.on_odom, 10)

    def on_odom(self, msg: Odometry):
        self.now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = self.now
        if self.is_moving(msg):
            self.moved = True
            self.stopped_since = None
            self.scored = False
            return
        if not self.moved or self.scored:
            return
        if self.stopped_since is None:
            self.stopped_since = self.now
        if self.now - self.stopped_since < self.cfg["pickup_s"]:
            return
        self.scored = True  # one score per stop
        self.score_stop(msg.pose.pose.position)

    def is_moving(self, msg: Odometry) -> bool:
        v = msg.twist.twist
        return abs(v.linear.x) >= self.cfg["stop_speed"] or abs(v.angular.z) >= self.cfg["stop_turn"]

    def nearest_can(self, p) -> tuple:
        """(index, distance) of the can closest to p, or (None, inf) when none is left."""
        nearest, best = None, math.inf
        for i, (x, y) in self.cans.items():
            d = math.hypot(x - p.x, y - p.y)
            if d < best:
                nearest, best = i, d
        return nearest, best

    def score_stop(self, p):
        i, dist = self.nearest_can(p)
        if i is not None and dist <= self.cfg["pickup_radius"]:
            self.remove(i)
            self.picked += 1
        else:
            self.false += 1
            self.get_logger().warn(f"false pickup at ({p.x:.2f}, {p.y:.2f})")

    def remove(self, i: int):
        name = f"{CAN_PREFIX}{i}"
        # Gazebo Fortress names. Newer Gazebo: gz service, gz.msgs.*
        cmd = ["ign", "service", "-s", REMOVE_SERVICE, "--reqtype", "ignition.msgs.Entity"]
        cmd += ["--reptype", "ignition.msgs.Boolean", "--timeout", REMOVE_TIMEOUT_MS, "--req", f'name: "{name}" type: MODEL']
        subprocess.run(cmd, env=self.env, check=True, capture_output=True)
        del self.cans[i]
        self.get_logger().info(f"picked {name}, {len(self.cans)} left")


def run_mission(launch: subprocess.Popen, node: Watcher, cfg: dict, world: str) -> tuple:
    """Spin until the run ends, then stop the launch and the Gazebo server. Returns (why it ended, wall seconds)."""
    wall0, ended = time.monotonic(), "launch exited"
    try:
        while launch.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.5)
            if node.t0 is not None and not node.cans:
                ended = "all picked"
                break
            if node.t0 is not None and node.now - node.t0 >= 60 * cfg["max_min"]:
                ended = "time limit"
                break
    except KeyboardInterrupt:
        ended = "interrupted"
    finally:
        wall = time.monotonic() - wall0
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
        subprocess.run(["pkill", "-f", world])  # #65: the Gazebo server outlives the launch
        node.destroy_node()
        rclpy.try_shutdown()
    return ended, wall


def append_row(path: Path, row: dict):
    new = not path.exists()
    with path.open("a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--surface", type=float, required=True, help="floor area, m²")
    ap.add_argument("--cans", type=int, required=True)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--out", type=Path, default=Path("mission_runs.csv"), help="CSV to append the row to")
    ap.add_argument("--variant", default="yolov8n-coco-640-fp32-onnx")
    ap.add_argument("--max-rate", type=float, default=detector_max_rate(), help="detector rate cap, Hz (default: detector.yaml)")
    ap.add_argument("--gui", action="store_true", help="show Gazebo (default: server only)")
    args = ap.parse_args()
    cfg = load_config()
    cans = can_positions(args.surface, args.cans, args.seed, cfg)
    # a leftover server can't join this run. IGN_ = Gazebo Fortress; newer Gazebo: GZ_PARTITION
    env = os.environ | {"IGN_PARTITION": f"trash_mission_{os.getpid()}"}
    world = f"trash_mission_{args.surface:g}m2_{args.cans}cans_seed{args.seed}.sdf"  # the name mission.launch.py writes
    launch_args = [
        f"surface:={args.surface:g}",
        f"cans:={args.cans}",
        f"seed:={args.seed}",
        f"variant:={args.variant}",
        f"max_rate_hz:={args.max_rate}",  # written in the row, so runs at other caps stay apart
        f"gui:={str(args.gui).lower()}",
    ]
    launch = subprocess.Popen(["ros2", "launch", "trash_bringup", "mission.launch.py", *launch_args], env=env, start_new_session=True)

    rclpy.init()
    node = Watcher(cans, cfg, env)
    ended, wall = run_mission(launch, node, cfg, world)

    if ended == "interrupted":  # no row: a half run isn't a result, and the matrix would skip it on restart
        print("interrupted, no row written")
        return
    sim_s = (node.now - node.t0) if node.t0 is not None else 0.0
    row = {
        "surface_m2": args.surface,
        "cans": args.cans,
        "seed": args.seed,
        "variant": args.variant,
        "max_rate_hz": args.max_rate,
        "picked": node.picked,
        "missed": len(node.cans),
        "false_pickups": node.false,
        "sim_min": round(sim_s / 60, 2),
        "wall_min": round(wall / 60, 2),
        "rtf": round(sim_s / wall, 3),
        "ended": ended,
        "commit": commit(),
    }
    append_row(args.out, row)
    print(row)
