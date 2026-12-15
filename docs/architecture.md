# Architecture & interfaces

Decided in [ADR 0003](decisions/0003-ros-interfaces.md). Baseline state: [ADR 0004](decisions/0004-baseline-scope.md). Behaviour tree: `trash_behaviour` (#18, [ADR 0005](decisions/0005-bt-library-py-trees.md)).

```
Gazebo (professor's TB3 + OAK-D Pro) ─ rgb_camera/image ─► trash_detector ─ /trash/detections ─► trash_localizer ─ /trash/target ─┐
                                      ─ depth_camera/image ──────────────────────────────────────►                                 │
                                      ─ scan ─► obstacle_detector ─ /trash/safety/blocked ──────────────────────────────────────────┤
                                      ─ odom, battery_state (fake_battery in sim) ──────────────────────────────────────────────────┴─► behaviour (tree)
                                                                                                                                         │ /trash/cmd_vel_raw
                                      ◄─ cmd_vel ── safety_filter ◄── scan ─────────────────────────────────────────────────────────────┘
```

| Topic | Type | From → To | Notes |
|---|---|---|---|
| `rgb_camera/image` | `sensor_msgs/Image`, rgb8 640×480 | Gazebo bridge → detector | frame `oak_d_pro_color_optical_frame` |
| `depth_camera/image` | `sensor_msgs/Image`, 32FC1 metres | Gazebo bridge → localiser | frame `oak_d_pro_depth_optical_frame`, inf where nothing is in range |
| `scan` | `sensor_msgs/LaserScan`, 360 beams, 0→2π | Gazebo bridge → obstacle_detector, safety_filter | plane ~0.18 m high: doesn't see cans |
| `/trash/detections` | `vision_msgs/Detection2DArray` | detector → localiser | header = the image's (for latency, #24). `class_id` = class index of the variant |
| `/trash/target` | `geometry_msgs/PoseStamped` | localiser → behaviour | depth optical frame (x right, y down, z forward). `odom` after #13. The behaviour converts it to `odom` meanwhile, and accepts `odom` as is |
| `/trash/safety/blocked` | `std_msgs/Bool` | obstacle_detector → behaviour | the tree's "obstacle ahead", with hysteresis |
| `/trash/cmd_vel_raw` | `geometry_msgs/Twist` | behaviour → safety_filter | the tree never publishes `cmd_vel` itself |
| `cmd_vel` | `geometry_msgs/Twist` | safety_filter → Gazebo bridge | forward motion cut near an obstacle (reads `scan` itself, #16) |
| `odom` | `nav_msgs/Odometry` | Gazebo bridge → behaviour | home and targets are kept in `odom` |
| `battery_state` | `sensor_msgs/BatteryState` | TB3 (real) / fake_battery (sim) → behaviour | |
| `/trash/charging`, `/trash/picked` | `std_msgs/Bool`, `geometry_msgs/PoseStamped` | behaviour → fake_battery, fake_cans | sim aids; `/trash/picked` also lets a future localiser skip handled cans |

- **QoS:** every subscription is reliable, keep last 1: the newest message, no stale queue. Not best effort: see `problems.md` (27/11). Deadline QoS: #27.
- **Frames:** TF from the professor's URDF. Whether the two optical frames are oriented right is open (#12). Nothing in the baseline uses TF.
- **Not bridged yet:** `camera_info`. Gazebo publishes `rgb_camera/camera_info` and `depth_camera/camera_info`, the professor's bridge maps `camera/camera_info` (#8).

Computation graph figure: #30.
