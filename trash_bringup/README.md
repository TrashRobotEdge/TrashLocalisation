# trash_bringup

One command for the whole system.

```bash
ros2 launch trash_bringup sim.launch.py [variant:=hsv-red] [world:=cans.sdf] [rviz:=true]
```

Starts `trash_description`'s sim, then `trash_detector`, `trash_localizer` and `trash_behaviour`, each with its `config/*.yaml` and sim time.

**Mission** (#10): the same, in an open square floor with walls and N cans at seeded random positions (same seed = same placement).

```bash
ros2 launch trash_bringup mission.launch.py surface:=36 cans:=10 seed:=0 [variant:=hsv-red] [rviz:=true]
```

The robot starts 0.5 m from two walls, facing +x. Distances (wall and can clearances, min gap between cans) are in `config/mission.yaml`. If the cans don't fit (e.g. 100 cans on 9 m²: 58 max at 0.3 m apart) the launch stops and says so.

**How to change it**
- Node settings belong in each package's YAML, not here. Only switches are launch arguments (`variant`, `world`, `rviz`).
- Real robot launch: #34, #35. `cyclonedds.xml` and a `behaviour` (fsm/bt) argument: #27.
