"""Many sim missions, resumable (#73): every surface x can count x seed (x rate cap) of a missions YAML, one mission_run each.

    ros2 run trash_bringup mission_matrix short [--out mission_runs.csv] [--gui]     # or full, or a path to your own list

Runs already finished in the CSV are skipped, so stop it any time (Ctrl+C) and start it again to go on: one chunk per night.
Runs that can't be built (more cans than fit on the floor) are reported and skipped.
"""

import argparse
import csv
import subprocess
from itertools import product
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

from trash_bringup.mission_world import can_positions, detector_max_rate, load_config


def done(out: Path) -> set:
    """(surface, cans, seed, variant, max_rate_hz) of the runs already finished. A run whose launch crashed is done again."""
    if not out.exists():
        return set()
    with out.open(encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r["ended"] in ("all picked", "time limit")]
    return {(float(r["surface_m2"]), int(r["cans"]), int(r["seed"]), r["variant"], float(r["max_rate_hz"])) for r in rows}


def missions_file(name: str) -> Path:
    """'short' / 'full' = config/missions_<name>.yaml of this package, anything else = a path."""
    if Path(name).exists():
        return Path(name)
    return Path(get_package_share_directory("trash_bringup")) / "config" / f"missions_{name}.yaml"


def fits(surface: float, cans: int, seed: int, cfg: dict) -> bool:
    try:
        can_positions(surface, cans, seed, cfg)
        return True
    except ValueError as e:
        print(f"skip: {e}")
        return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("missions", help="short, full, or a YAML path (surfaces_m2, cans, seeds, variant, [max_rate_hz])")
    ap.add_argument("--out", type=Path, default=Path("mission_runs.csv"), help="CSV the rows go to (and are read back from)")
    ap.add_argument("--gui", action="store_true", help="show Gazebo (default: server only)")
    args = ap.parse_args()
    m = yaml.safe_load(missions_file(args.missions).read_text(encoding="utf-8"))
    cfg, finished = load_config(), done(args.out)
    rates = m.get("max_rate_hz", [detector_max_rate()])  # detector rate caps, 0 = every image
    todo = []
    for s, c, seed, r in product(m["surfaces_m2"], m["cans"], m["seeds"], rates):
        if (float(s), c, seed, m["variant"], float(r)) in finished:
            continue
        if fits(s, c, seed, cfg):
            todo.append((float(s), c, seed, float(r)))
    print(f"{len(todo)} runs to do, {len(finished)} already in {args.out}")
    for i, (surface, cans, seed, rate) in enumerate(todo, 1):
        print(f"[{i}/{len(todo)}] {surface:g} m2, {cans} cans, seed {seed}, max {rate:g} Hz")
        cmd = ["ros2", "run", "trash_bringup", "mission_run", "--surface", f"{surface:g}", "--cans", str(cans), "--seed", str(seed)]
        cmd += ["--out", str(args.out), "--variant", m["variant"], "--max-rate", str(rate)]
        if args.gui:
            cmd.append("--gui")
        subprocess.run(cmd, check=True)
