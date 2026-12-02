"""Mission world (#10): the empty floor of trash_description/worlds/mission.sdf + 4 walls + N cans at seeded positions.

launch/mission.launch.py writes it to a temp file. Same seed = same placement, so the mission runner (#72) recomputes the can
positions with can_positions() instead of asking Gazebo. Distances are in config/sim_scoring.yaml.
"""

import math
import os
import random

import yaml
from ament_index_python.packages import get_package_share_directory

MARKER = "<!-- MISSION_MODELS -->"  # in mission.sdf, replaced by the walls and cans


def load_config() -> dict:
    path = os.path.join(get_package_share_directory("trash_bringup"), "config", "sim_scoring.yaml")
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def detector_max_rate() -> float:
    """The detector's rate cap when a run doesn't set one (trash_detector/config/detector.yaml)."""
    path = os.path.join(get_package_share_directory("trash_detector"), "config", "detector.yaml")
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)["trash_detector"]["ros__parameters"]["max_rate_hz"]


def floor(surface_m2: float, cfg: dict) -> tuple[float, float, float, float]:
    """(x_min, y_min, x_max, y_max) of the square floor, robot at (0, 0) start_margin from the near walls."""
    side, m = math.sqrt(surface_m2), cfg["start_margin"]
    return -m, -m, side - m, side - m


def can_positions(surface_m2: float, n: int, seed: int, cfg: dict, attempts: int = 10_000) -> list[tuple[float, float]]:
    """N random can positions, min_gap apart, away from the walls and the spawn point. Fails if they don't fit."""
    x0, y0, x1, y1 = floor(surface_m2, cfg)
    c, rng, cans = cfg["wall_clearance"], random.Random(seed), []
    for _ in range(attempts):
        if len(cans) == n:
            return cans
        p = (rng.uniform(x0 + c, x1 - c), rng.uniform(y0 + c, y1 - c))
        if math.hypot(*p) >= cfg["robot_clearance"] and all(math.dist(p, q) >= cfg["min_gap"] for q in cans):
            cans.append(p)
    if len(cans) == n:
        return cans
    raise ValueError(f"only {len(cans)}/{n} cans fit {cfg['min_gap']} m apart on {surface_m2:g} m2 (seed {seed})")


def box(name: str, x: float, y: float, sx: float, sy: float, h: float) -> str:
    geometry = f"<geometry><box><size>{sx:.3f} {sy:.3f} {h:.3f}</size></box></geometry>"
    return (
        f'    <model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {h / 2:.3f} 0 0 0</pose><link name="link">\n'
        f'      <collision name="collision">{geometry}</collision>\n'
        f'      <visual name="visual">{geometry}<material><diffuse>0.6 0.6 0.6 1</diffuse></material></visual>\n'
        "    </link></model>\n"
    )


def can(i: int, x: float, y: float, cfg: dict) -> str:
    r, length = cfg["can_radius"], cfg["can_length"]
    geometry = f"<geometry><cylinder><radius>{r}</radius><length>{length}</length></cylinder></geometry>"
    return (
        f'    <model name="can_{i}"><static>true</static><pose>{x:.3f} {y:.3f} {length / 2:.4f} 0 0 0</pose><link name="link">\n'
        f'      <collision name="collision">{geometry}</collision>\n'
        f'      <visual name="visual">{geometry}<material><ambient>0.8 0 0 1</ambient><diffuse>0.8 0 0 1</diffuse></material></visual>\n'
        "    </link></model>\n"
    )


def world_sdf(surface_m2: float, n: int, seed: int, cfg: dict) -> str:
    base_path = os.path.join(get_package_share_directory("trash_description"), "worlds", "mission.sdf")
    with open(base_path, encoding="utf-8") as f:
        base = f.read()
    x0, y0, x1, y1 = floor(surface_m2, cfg)
    side, t, h = x1 - x0, 0.05, cfg["wall_height"]
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    models = [
        box("wall_south", cx, y0 - t / 2, side + 2 * t, t, h),
        box("wall_north", cx, y1 + t / 2, side + 2 * t, t, h),
        box("wall_west", x0 - t / 2, cy, t, side, h),
        box("wall_east", x1 + t / 2, cy, t, side, h),
    ]
    models += [can(i, x, y, cfg) for i, (x, y) in enumerate(can_positions(surface_m2, n, seed, cfg))]
    if MARKER not in base:
        raise SystemExit(f"{base_path} has no {MARKER}: can't place the walls and cans")
    return base.replace(MARKER, "".join(models))
