# trash_behaviour

Sweeps the floor, drives to a can, waits 10 s, goes back to its lane. The lidar stop overrides everything.

**Run:** started by `trash_bringup`. Alone: `ros2 run trash_behaviour approach --ros-args --params-file config/approach.yaml`

| In | Out |
|---|---|
| `/trash/target` (camera frame), `scan`, `odom` | `cmd_vel` |

States (`next_state()` and `command()` in `approach_node.py`, every `1/rate` s, transitions are logged):

| State | Does | Next |
|---|---|---|
| SWEEP | lanes over the floor on odometry: lane 1 along +x, the next ones towards +y, alternating | target → APPROACH; last point (home) reached → DONE |
| APPROACH | turn to the target (`k_turn`), drive (`k_drive`, max `max_drive`); remembers where SWEEP left | within `stop_dist` + `arrive_tol` → PICKUP; target lost → RESUME |
| PICKUP | stand still for `pickup_s` + `pickup_margin` (no claw: the sim runner, or a teammate on the real robot, removes the can) | time up → RESUME |
| RESUME | drive back to the lane point where it left (targets ignored, so a can left in view isn't re-picked) | there → SWEEP |
| DONE | stop at the start pose | |

- The robot must start at the odom origin, facing +x, `lane_width` / 2 from the two near walls (what `trash_bringup`'s mission world does). Sweep size: `surface_x`, `surface_y`, `lane_width`. Lanes stop `lane_width` / 2 short of the far walls.
- `pickup_margin` (1 s): the scoring counts the stop from when the robot is really still, a moment after we stop commanding. Without it the 10 s run scored nothing.
- `pickup_s` and the sweep size are launch arguments of `trash_bringup`; the mission launch sets them from `sim_scoring.yaml` and `surface`.
- Anything closer than `safety_dist` in the lidar front cone → no forward motion. The lidar is ~0.18 m high, so it doesn't see cans.
- Plain Enum, not the lab's `turtlebot3_fsm`: that one is a node with int states and its own lidar logic, nothing to reuse.
- Target still in the camera frame: #13 moves it to odom.

**How to change it**
- Speeds, distances, topics: `config/approach.yaml`.
- Next: behaviour tree (#18, #19), Braitenberg controller (#20). Each state maps to one tree leaf.
- Safety tuning and obstacle tests: #16.
