# trash_behaviour

Behaviour tree (py_trees, [ADR 0005](../docs/decisions/0005-bt-library-py-trees.md)): search, approach a can, go home and charge, plus the lidar safety filter (#16).

**Run:** started by `trash_bringup` (`behaviour:=true`, the default). Values and topics: `config/behaviour.yaml`.

| Node | In | Out |
|---|---|---|
| `behaviour` (the tree, 10 Hz) | `odom`, `battery_state`, `/trash/target`, `/trash/safety/blocked` | `/trash/cmd_vel_raw`, `/trash/charging`, `/trash/picked` |
| `obstacle_detector` | `scan` | `/trash/safety/blocked` (`Bool`, with hysteresis) |
| `safety_filter` | `/trash/cmd_vel_raw`, `scan` | `cmd_vel`: no forward motion near an obstacle, speed limits, watchdog |
| `fake_battery` (sim only) | `odom`, `/trash/charging` | `battery_state` |
| `fake_cans` (test aid, `fake_cans:=true`) | `odom`, `/trash/picked` | `/trash/target` (in `odom`), instead of detector + localiser |

## The tree
```
→ Root
├── ? Record Home: (Home is recorded ?) | [Record Home]
└── → TrashRobot                                   reactive: re-checked every tick
    ├── ? Obstacle: (Is obstacle not in my direction ?) | [Run away]
    ├── ? Battery Home: (Is battery level > ε ?) | → Recharge: [? (At home ?) | [Go home]] → [Charge]
    └── → Detection de cannette                    memory: no re-detection during GO TO
        ├── ? Detection: (Can found ?) | [Move around]
        ├── [GO TO]
        └── [Pick up]
```
- The loop comes from ticking: after Pick up the root succeeds and the next tick starts over (Record Home is skipped).
- Battery: two thresholds (`battery_low` on a mission, `battery_full` while charging), otherwise the robot leaves the charger as soon as it passes `battery_low`. Leaving charge mode is in `Charge.terminate()` (problems.md, 09/12).
- Obstacles are ignored while charging: the robot is parked.
- Target: a can is locked only within `max_target_range`, then replaced by each closer look at it (same direction, not farther) until Pick up, so a poor far estimate is corrected on the way.
- `GO TO` drives in a straight line with odometry and stops `can_approach_distance` from the can (no gripper). `Pick up` stays stopped `pickup_s` (how `mission_run` scores a pickup), marks the can as handled, then turns away for `turn_away_s`: the lidar plane is above the cans, so driving straight on would push it.
- Cans are invisible to the lidar. `sim.launch.py` never removes them from Gazebo (only `mission_run` does, when scoring).
- `fake_cans` places virtual cans only the tree knows about: a Gazebo can (`cans.sdf` has one at (1, 0)) is still a physical object in the way.

## Frames
`/trash/target` is in the depth optical frame until #13. The behaviour converts it to `odom` (`target_transform` in the config): `manual` assumes the camera on the centre line, `camera_x_offset` ahead of `base_link` (no TF needed, independent of #12); `tf` uses tf2. A target already in `odom` is used as is, so #13 needs no change here.

## Tests
`test/test_tree.py`: the tree's decisions in forced situations (low battery during GO TO, obstacle while charging, …) with a kinematic fake robot, no ROS. Run from the repo root: `~/trash_ws/.venv/bin/python -m pytest trash_behaviour/test`.

## Next
Timeout on `GO TO` (unreachable can) · stuck detection · distance-based battery threshold · Nav2 goal for `GO TO` (05/01 lecture) · Braitenberg approach (#20).
