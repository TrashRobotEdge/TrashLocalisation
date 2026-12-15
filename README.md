# TrashLocalisation

A TurtleBot3 Burger + OAK-D Pro that **finds and approaches trash** (rung 1: Coca-Cola cans).
Autonomous Systems project (Université Côte d'Azur, G. Rocher). Edge AI counterpart: **[EdgeTrash](https://github.com/TrashRobotEdge/EdgeTrash)** (models, benchmark).

> **Status: baseline.** Detection and localisation run in sim, crude on purpose ([ADR 0004](docs/decisions/0004-baseline-scope.md)): each issue improves one piece. The behaviour tree (#18) searches, approaches cans, goes home to charge, behind a lidar safety filter.
> Board: https://github.com/orgs/TrashRobotEdge/projects/1 · Plan: [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md)

## Packages
| Package | Role | Build |
|---|---|---|
| `trash_description` | Gazebo can world + sim launch (our URDF extensions come in #8, #9) | ament_cmake (data only) |
| `trash_detector` | Image → detections. Thin wrapper around EdgeTrash's `edgetrash` library, model = `variant` | ament_python |
| `trash_localizer` | Best detection + depth → 3D target (camera frame; `odom` in #13) | ament_python |
| `trash_behaviour` | Behaviour tree (py_trees, [ADR 0005](docs/decisions/0005-bt-library-py-trees.md)) + lidar safety filter + sim fake battery | ament_python |
| `trash_bringup` | Launch files + scored sim missions | ament_python |

## Install (Ubuntu 22.04, ROS2 Humble, CycloneDDS)
1. ROS2 Humble ([professor's README](https://github.com/gerald-rocher/Turtlebot3#readme), "Install ROS2 Humble") and git (`sudo apt install git`). No GitHub login needed: both repos are public.
2. Clone and run the setup script (asks for sudo once, for apt):
   ```bash
   mkdir -p ~/trash_ws/src && cd ~/trash_ws/src && git clone https://github.com/TrashRobotEdge/TrashLocalisation.git
   TrashLocalisation/scripts/setup.sh   # then open a new shell
   ```

`scripts/setup.sh` does the rest of the professor's setup and is safe to re-run:
- apt: Gazebo Fortress bridge, Nav2, Cartographer, CycloneDDS, `vision_msgs`
- ROBOTIS repos + `gerald-rocher/Turtlebot3` at pinned commits (in the script)
- EdgeTrash at a pinned commit (`~/EdgeTrash`, or set `EDGETRASH_DIR`), installed in the venv `~/trash_ws/.venv`, model downloaded and checked by EdgeTrash's `models/fetch.sh`
- `python -m colcon build`, pre-commit hooks, `~/.bashrc` lines

Our workspace is `~/trash_ws` (set `WS` for another path, no spaces). The course labs use `~/ros2_ws` and `~/turtlebot3_ws`: keep them, but stop sourcing them in `~/.bashrc`, their turtlebot3 packages hide our pinned ones. `setup.sh` warns about it.

**Why a venv:** EdgeTrash needs numpy 2, the apt `cv_bridge`/OpenCV need numpy 1 ([ADR 0002](docs/decisions/0002-ros-python-env.md)). Our nodes get the venv's python through their shebang, nothing to activate. After changing a `package.xml` or `setup.py`: re-run `scripts/setup.sh`. A build from your own shell bakes any workspace it sources into ours (#53).

## Run
```bash
ros2 launch trash_bringup sim.launch.py                    # NN: yolov8n COCO (no can class yet)
ros2 launch trash_bringup sim.launch.py variant:=hsv-red   # colour threshold: finds the red can
ros2 launch trash_bringup sim.launch.py fake_cans:=true battery_initial:=0.3   # the tree alone: virtual cans, goes home to charge
```
All arguments and the scored mission runs: [trash_bringup/README.md](trash_bringup/README.md). What you should see: [DEMO.md](DEMO.md).

Tests and lint (with the workspace sourced): `~/trash_ws/.venv/bin/python -m pytest` · `~/trash_ws/.venv/bin/pre-commit run --all-files`.

## Docs
- [Architecture & interfaces](docs/architecture.md) · [Decisions (ADRs)](docs/decisions/) · [Problems log](docs/problems.md)
- [Contributing](CONTRIBUTING.md) · Report (LaTeX, assembled at the end from `docs/`): [report/](report/)
