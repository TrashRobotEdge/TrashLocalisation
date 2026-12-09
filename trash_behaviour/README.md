# trash_behaviour

Drives the robot to the target and stops. The lidar stop overrides everything.

**Run:** started by `trash_bringup`. Alone: `ros2 run trash_behaviour approach --ros-args --params-file config/approach.yaml`

| In | Out |
|---|---|
| `/trash/target` (camera frame), `scan` | `cmd_vel` |

States (`next_state()` and `command()` in `approach_node.py`, every `1/rate` s, transitions are logged):
- SEARCH: no target for `target_timeout` s → turn on the spot.
- APPROACH: turn towards the target (`k_turn`) and drive (`k_drive`, max `max_drive`).
- ARRIVED: target within `stop_dist` + `arrive_tol` → stop. Stays until the target is lost.
- Anything closer than `safety_dist` in the lidar front cone → no forward motion. The lidar is ~0.18 m high, so it doesn't see cans.
- Plain Enum, not the lab's `turtlebot3_fsm`: that one is a node with int states and its own lidar logic, nothing to reuse.

**How to change it**
- Speeds, distances, topics: `config/approach.yaml`.
- Next: behaviour tree (#18, #19), Braitenberg controller (#20). Each state maps to one tree leaf.
- Safety tuning and obstacle tests: #16.
