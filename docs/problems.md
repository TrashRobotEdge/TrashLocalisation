# Problems log

One entry per real problem. The professor grades the **diagnosis and alternatives**, not the absence of problems.

## Template
### YYYY-MM-DD: short title (issue #N)
- **Symptom:** what we saw
- **Diagnosis:** why it happens (evidence)
- **Alternatives:** options considered
- **Chosen:** what we did, because …

### 2026-11-27: `cv_bridge` breaks next to edgetrash (#44)
- **Symptom:** `CvBridge()` fails with `numpy.core.multiarray failed to import` in a Python that has EdgeTrash's `numpy==2.1.3`.
- **Diagnosis:** ROS Humble's apt OpenCV/`cv_bridge` are built for Ubuntu's numpy 1.21. `rclpy` and the message packages work with numpy 2 (tested).
- **Alternatives:** numpy 2 for all of ROS (`pip --user`) · loosen EdgeTrash's pin · a venv only our nodes use.
- **Chosen:** venv + no `cv_bridge` in our code, because it touches nothing else. [ADR 0002](decisions/0002-ros-python-env.md).

### 2026-11-27: `pip install -e EdgeTrash` fails in the venv (#44)
- **Symptom:** `build backend is missing the 'build_editable' hook`.
- **Diagnosis:** Ubuntu 22.04's pip 22.0.2. The same command works after upgrading pip to 26.3 (tested in a fresh venv). Likely cause, not verified: the old pip builds with Debian's setuptools 59, which has no editable hook.
- **Chosen:** `setup.sh` pins `pip==26.3` in the venv first.

### 2026-11-27: pytest can't start in the venv (#44)
- **Symptom:** `Plugin 'launch_testing' ... Argument(s) {'path'} are declared in the hookimpl but can not be found in the hookspec`, then the same for `launch_ros`.
- **Diagnosis:** the venv sees ROS Humble's pytest plugins, written for an older pytest than EdgeTrash's `pytest==9.2.0`.
- **Chosen:** `pytest.ini` disables those two plugins (we don't use launch tests).

### 2026-11-27: best-effort image subscribers stop after one frame (#46, #47)
- **Symptom:** in the launched loop, `trash_detector` processed one image (sometimes none) and then nothing, for minutes. The localiser's depth subscription did the same, so the robot used an old depth image and hit the can.
- **Diagnosis:** the process was idle in `rclpy` waiting for messages (stack via `PYTHONFAULTHANDLER=1` + `kill -ABRT`), while other subscribers still got images at ~1.5 Hz. The QoS was compatible (`ros2 topic info -v`). Root cause not found. Hypothesis: 900 KB images are split into many UDP fragments, and a best-effort reader drops the whole frame when one fragment is lost, which is likely with Gazebo using all CPUs.
- **Alternatives:** reliable keep-last-1 · bigger CycloneDDS socket buffers (`cyclonedds.xml`, #27) · smaller images.
- **Chosen:** reliable keep-last-1 for every subscription, because it's one line and still gives the newest frame. Result: 481 detection messages in 3 min, every one with the can. Worth revisiting with #27.

### 2026-11-27: `camera_info` is not bridged (#8)
- **Symptom:** no intrinsics on any ROS topic.
- **Diagnosis:** Gazebo publishes `/rgb_camera/camera_info` and `/depth_camera/camera_info` (`ign topic -l`), the professor's `turtlebot3_bridge.yaml` maps `camera/camera_info`.
- **Chosen (baseline):** intrinsics from the HFOV param. Proper fix: our own bridge file, #8.

### 2026-11-27: Gazebo at ~0.25× real time on the dev VM (#1)
- **Symptom:** real-time factor 0.24–0.28 with the full loop, camera at ~1.5 frames/s wall time.
- **Diagnosis:** VirtualBox gives no 3D acceleration (`VMware: No 3D enabled`), OpenGL is `llvmpipe` (software). Two cameras + a GPU lidar are rendered on the CPU.
- **Alternatives:** enable 3D acceleration in VirtualBox · native/dual-boot Ubuntu · lower camera rate/resolution in the sim.
- **Chosen:** none yet. The loop still works, just slowly. Everyone reports their RTF in #1, then we decide.

### 2026-12-01: `setup.sh` stops at the model download on a teammate's VM (#51)
- **Symptom:** `unknown flag: --skip-existing`, then `Package 'trash_bringup' not found` (the build step never ran).
- **Diagnosis:** Ubuntu 22.04's own `gh` package is 2.4.0, which doesn't have the flag. GitHub's apt repo has the current `gh`. Same VM: `~/.bashrc` also sourced the labs' `~/turtlebot3_ws`, whose turtlebot3 packages would hide our pinned ones.
- **Alternatives:** require a recent `gh` (version check) · avoid the flag.
- **Chosen:** avoid it, because then any `gh` works: skip if the checksums pass, else download into a temp dir. `setup.sh` now also warns about other sourced workspaces and `~/.bashrc` values that differ from ours.

### 2026-12-01: our `install/setup.bash` sources the labs' workspace (#53)
- **Symptom:** none visible yet. Found while debugging a teammate's install whose shell sources `~/turtlebot3_ws`.
- **Diagnosis:** colcon writes the workspaces sourced at build time into `install/setup.bash`. Reproduced: an overlay built with a throwaway underlay sourced chains it, and one built after `unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH` chains only `/opt/ros/humble`.
- **Alternatives:** tell people to build from a clean shell · clean the variables in `setup.sh`.
- **Chosen:** clean them in `setup.sh`, because nobody has to remember anything.

### 2026-12-01: `approach` dies on Ctrl+C and never sends its stop (#54)
- **Symptom:** on Ctrl+C, `[approach-8] process has died ... exit code 1` with `RCLError: Failed to publish: publisher's context is invalid`.
- **Diagnosis:** rclpy's SIGINT handler shuts the context down before `main()`'s `finally:` publishes the zero Twist. Reproduced by sending SIGINT to the node alone.
- **Alternatives:** drop the final stop · catch the error · `rclpy.init(signal_handler_options=SignalHandlerOptions.NO)` so Python's own Ctrl+C runs the `finally:` with the context still valid.
- **Chosen:** the last one, because the stop matters on the real robot. Tested: a listener gets the zero Twist last, the node exits with 0.

### 2026-12-01: our workspace was also the labs' workspace (#57)
- **Symptom:** after `setup.sh`, the labs' `py_listener` in `~/ros2_ws` ran with our venv's python (its shebang). Found while checking teammates' installs.
- **Diagnosis:** the professor's README and the FSM lab use `~/ros2_ws`, with the same 4 clones we pin, and build it with a plain `colcon build`. We built the whole folder with the venv's python, and a plain lab build does the reverse: our nodes get `#!/usr/bin/python3`, which has no `edgetrash` (reproduced in a throwaway workspace). Same file, two more traps (reproduced): a `src/TrashLocalisation` link to an old clone was kept (while printing "linked from" the new one), a dangling one made `ln` fail. And a workspace path with a space breaks every node: setuptools writes `#!"/path with space/python"`, which Linux can't run (`bad interpreter`). A clone in a folder with spaces is fine.
- **Alternatives:** keep `~/ros2_ws` and build only our repos (`--base-paths`), but a plain lab build still rewrites our shebangs · our own workspace.
- **Chosen:** our own `~/trash_ws`, because then nothing is shared with the labs. `setup.sh` points the link at the clone that runs it and refuses a `WS` with a space.

### 2026-12-01: `setup.sh` needs a logged-in `gh` (#58)
- **Symptom:** setup stops at "gh is missing or not logged in", or on an old `gh` flag (#51).
- **Diagnosis:** we used `gh` for the EdgeTrash clone and the `models-v1` download because the repos were private. They are public now: `git clone https://…` and the release URL work with no token (checked).
- **Alternatives:** keep `gh` and document its install from GitHub's apt repo · `git` + `curl`.
- **Chosen:** `git` + `curl`, because they need no account and no recent version. `curl` is in the apt list.

### 2026-12-01: `setup.sh` stops on a busy apt or a half-made venv (#59)
- **Symptom:** (1) "Could not get lock /var/lib/…/lock" when setup runs soon after booting the VM. (2) after a run stopped during the venv step, every re-run fails on a missing `.venv/bin/pip`.
- **Diagnosis:** (1) apt-daily and unattended-upgrades hold apt's locks after boot, and `apt-get` doesn't wait. Tested on jammy's apt 2.4 with a lock held by a script: `-o DPkg::Lock::Timeout` makes `install` wait, but `update` fails at once on its own lock, with or without it. (2) setup skipped the venv when the folder existed; a venv cut short has no `pip` (reproduced with `venv --without-pip`).
- **Alternatives:** tell people to wait and retry · wait in the script.
- **Chosen:** wait in the script, because the user can't see why it failed: `update` is retried 6 × 20 s, `install` waits up to 10 min. The venv is remade when `bin/pip` is missing (re-running `venv` keeps what's there).

### 2026-12-01: the sim needs internet on its first start (#61)
- **Symptom:** a teammate's Gazebo window never opened. The window waits for the server's world list, and the server was waiting on downloads.
- **Diagnosis:** `cans.sdf` `<include>`d the ground plane and the sun from Fuel (`https://fuel.gazebosim.org/...`). Reproduced with no network (`unshare -rn`) and an empty cache (`IGN_FUEL_CACHE_PATH`): `Failed to download model`, `Unable to find uri`, the world is never served. Nothing else in the launch chain downloads: the robot's meshes are `package://` files from our pinned clone, the plugins come with Gazebo.
- **Alternatives:** pre-download in `setup.sh` (still needs internet once, and a cache that can go missing) · copy the Fuel models into our package · write both inline in the world.
- **Chosen:** inline, because they're 30 lines of SDF and then nothing can go missing. Values copied from the cached Fuel originals (Ground Plane v5, Sun v3). Same offline test now serves the world and the cache stays empty.

### 2026-12-01: nodes print tracebacks on Ctrl+C of the sim launch (#63)
- **Symptom:** after Ctrl+C, `detector`/`localizer` die with `ExternalShutdownException` (exit 1), or all three with `KeyboardInterrupt` inside `destroy_node()` (exit -2). Once `approach` didn't stop within 5 s and was killed (-15).
- **Diagnosis:** two causes. (1) In Humble, `rclpy.spin` raises `ExternalShutdownException` or `KeyboardInterrupt` depending on timing, and we only caught the second. (2) A terminal Ctrl+C reaches each node twice: from the terminal (whole process group) and again from `launch`. The second one lands in the cleanup. Seen with `timeout -s INT` on the launch, which also signals the whole group.
- **Alternatives:** live with the noise · catch both exceptions · also ignore SIGINT once cleanup has started.
- **Chosen:** both, because the noise hid real errors from teammates and the stop command must go out. Tested on the VM: launch-only SIGINT once, whole-group SIGINT twice, all three nodes "finished cleanly". The -15 hang didn't come back, but its cause isn't proven.

### 2026-12-02: build fails after a config file is renamed (#72)
- **Symptom:** after `trash_bringup/config/mission.yaml` became `sim_scoring.yaml`, `colcon build --symlink-install` stops with "can't copy build/trash_bringup/config/mission.yaml" (seen in `~/ros2_ws`).
- **Diagnosis:** `--symlink-install` keeps a link to every installed file. The link to the old name is left dangling in `build/` and `install/`, and colcon trips on it.
- **Alternatives:** keep the old name · rebuild everything from scratch · delete only that package's build and install dirs.
- **Chosen:** `rm -rf build/trash_bringup install/trash_bringup` in the workspace, then build again (or re-run `scripts/setup.sh`), because it's one package and takes seconds. Same fix for any renamed or deleted file in a package.

### 2026-12-09: textured can crashes Gazebo, then renders too dark for `hsv-red` (#10)
- **Symptom:** (1) the server segfaults in `Ogre2MeshFactory` when the can `.obj` has no normals. (2) With normals, the can is a dark red (V ~0.23) and `hsv-red` (V >= 70/255) finds nothing.
- **Diagnosis:** (1) the OGRE mesh import needs normals (the first `.obj` had none to stay small). (2) The sun is behind the can as seen from the robot, so only the default scene ambient (0.4) lights the side we see. A red emissive (`Ke`) washed the colour to grey.
- **Alternatives:** lower the HSV V threshold (that is #11) · brighten the texture · raise the scene ambient.
- **Chosen:** per-vertex normals in the `.obj`, `<ambient>0.9</ambient>` in both worlds, because it is one line per world and `hsv-red` then sees the can (mask area ~1500 px at 1 m, thresholds untouched).

### 2026-12-09: detector crashes when started through `mission.launch.py`
- **Symptom:** `TypeError: '<=' not supported between instances of 'str' and 'int'` in `detector_node.py` `due()`; no detections. `sim.launch.py` alone is fine, and so is `mission_run` (it passes `max_rate_hz`).
- **Diagnosis:** launch arguments are global. `mission.launch.py` declared `max_rate_hz` with an empty default, so that `""` won over the real default declared in the included `sim.launch.py`, and reached the node as a string.
- **Alternatives:** type the parameter in the launch (`ParameterValue`, but `""` still isn't a float) · make the detector accept strings · give `mission.launch.py` the real default.
- **Chosen:** the real default (from `detector.yaml`), because the empty one was the cause and it removes an `if`.
