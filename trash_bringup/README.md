# trash_bringup

One command for the whole system.

```bash
ros2 launch trash_bringup sim.launch.py [variant:=hsv-red] [max_rate_hz:=7.5] [world:=cans.sdf] [rviz:=true]
```

Starts `trash_description`'s sim, then `trash_detector` and `trash_localizer`, each with its `config/*.yaml` and sim time. No behaviour node yet (BT: #18), so nothing publishes `cmd_vel`.

**Mission** (#10): the same, in an open square floor with walls and N cans at seeded random positions (same seed = same placement).

```bash
ros2 launch trash_bringup mission.launch.py surface:=36 cans:=10 seed:=0 [variant:=hsv-red] [max_rate_hz:=7.5] [rviz:=true]
```

The robot starts 0.5 m from two walls, facing +x. Distances (wall and can clearances, min gap between cans) are in `config/sim_scoring.yaml`. If the cans don't fit (e.g. 100 cans on 9 m²: 58 max at 0.3 m apart) the launch stops and says so.

**Scored runs** (#72, #73): `mission_run` launches one mission headless, deletes each can the robot stops at for 10 s (the pickup), counts stops with no can near as false pickups, and appends one row to a CSV. `mission_matrix` runs a whole list, skipping runs already finished, so it can be stopped and restarted (one chunk per night).

```bash
ros2 run trash_bringup mission_run --surface 36 --cans 5 --seed 0 [--max-rate 7.5] [--gui]
ros2 run trash_bringup mission_matrix short     # then: full
```

Until the behaviour tree lands, a scored run picks nothing and ends at the time limit.

Row: surface, cans, seed, variant, detector rate cap, picked, missed, false pickups, sim and wall minutes, real-time factor, how it ended, commit. Never speed the sim up: the detector's latency is wall-clock, so a faster sim means a slower robot. Scoring settings: `config/sim_scoring.yaml`. Lists: `config/missions_short.yaml` (first, to trim) and `config/missions_full.yaml`; an optional `max_rate_hz: [...]` list runs each mission at every cap (#74).

**How to change it**
- Node settings belong in each package's YAML, not here. Only switches are launch arguments (`variant`, `max_rate_hz`, `world`, `rviz`, `gui`).
- Real robot launch: #34, #35. `cyclonedds.xml`: #27.
