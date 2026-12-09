# Trash-detecting TurtleBot3: joint project plan (Autonomous Systems + Edge AI)

> v2.1, 25/11/2026 · Board: https://github.com/orgs/TrashRobotEdge/projects/1 · Repos: `TrashRobotEdge/TrashLocalisation`, `TrashRobotEdge/EdgeTrash`
> Every decision has a written "because". `[W1]` = not verified yet, never treat it as a fact.

---

# Part A: Shared

## 1. Context & fixed constraints
| | Autonomous Systems (AS) | Edge AI (EAI) |
|---|---|---|
| Brief | Extend TB3 with extra sensors → URDF update → simulation → ROS2 packages with behaviours using the extension → real robot *if time permits* (AS1 p.39) | NN-based edge app → model optimisation + transfer to edge devices → **benchmark protocol + results** (EA1 p.27) |
| Grade | GitHub repo (packages + docs) = grade 1 · demo **19/01** = grade 2 (AS1 p.40) | Report ≤15 p + reproducible repo · PoC 15 min + 5 min Q&A on **20/01** (EA1 p.30) |
| Repo | **TrashLocalisation** (ROS2 workspace) | **EdgeTrash** (data, models, benchmark, report) |

- **Work: 25/11 → 06/01**, no work over the 22/12–04/01 break. **12–18/01: final review & prep.** Demo 19/01, PoC 20/01.
- **Time:** ~2.5 h per course per week in class + 1–2 h at home per person ≈ **110 person-hours** of build time (S0–S4), + ~20 h of final prep (S5).
- **Equipment (fixed):** OAK-D Pro (Myriad X VPU) · Pi5 + Hailo-8L (13 TOPS, INT8) · Pi4 (loose board, probably the TB3 computer running Docker `[W1]`) · inline USB-C power meter · TB3 + chassis (confirmed 25/11).
- **Stack:** Ubuntu 22.04, ROS2 Humble, Gazebo (gz-sim, Fortress per the workshop slides), CycloneDDS.
- **Professor's repo** (`gerald-rocher/Turtlebot3`, checked 25/11): has `projects/turtlebot3_descriptions/urdf/turtlebot3_burger_oak_d_pro.urdf` (RGB + depth 640×480 @30 Hz, HFOV 1.047 rad, **no depth noise, no camera_info**), launched with `PROJECT_MODEL=turtlebot3_burger_oak_d_pro` + `projects_empty_world.launch.py`. Lab packages `turtlebot3_fsm`, `turtlebot3_braitenberg` (`lidar_utils.py`, `diffdrive.py`). **No behaviour tree or micro-ROS material.**
- **Professor = manager** (EA1 p.29): we're autonomous. When something breaks we explain why and propose alternatives.

**Every lecture is covered: thin but real.** "Covered" = one working integration + one ADR + one doc paragraph, not depth everywhere. Lectures after 21/12 are **worked ahead** from the lab PDFs and the official docs. If a week slips, these items are protected and depth slips instead (rung 2, the 2nd input size, extra reps).

| Lecture | How we cover it | Sprint |
|---|---|---|
| AS DDS (24/11) | QoS profiles, deadline QoS, `cyclonedds.xml` | S0–S1 |
| AS URDF/sim (01/12) | OAK-D Pro URDF extensions + can world | S1 |
| AS Architectures/BT (08/12) | BT replaces FSM (likely BehaviorTree.CPP + Groot2, as last year) | S2 |
| AS Braitenberg (15/12) | Approach as a Braitenberg vehicle (lab PDF already available) | S2–S3 |
| AS SLAM/planning (05/01) | Cartographer map + Nav2 goal to the localised can (lab PDF already available) | S2 map · S3 Nav2 |
| AS micro-ROS (12/01) | **Backlog**: no microcontroller, last lesson. Ask the professor whether a documented design counts | — |
| EAI Benchmarking (25/11) | The protocol (EdgeTrash `docs/protocol.md`) | S0–S1 |
| EAI TinyML (02/12) | Decide in the 02/12 session: no MCU, so likely a tiny model at the low end of the Pareto front | S1 |
| EAI NXP NPU/TFLite (09/12) | Do the lab, reuse its TFLite INT8 flow, run our model on the NXP board during the lab as one extra data point | S2 |
| EAI ONNX Runtime (16/12) | ORT rows in the matrix + ORT profiler/graph optimisations | S2–S3 |
| EAI TVM (06/01) | TVM-compiled model on the Pi CPU as one more runtime row (compiled on each Pi: TVM conflicts with litert-torch on the VM, ET problems.md) | S4 |

## 3. Scope ladder (simple first, growth paths ready)
| Rung | Task | AS adds | EAI adds |
|---|---|---|---|
| **1 (MVP)** | Find and approach **Coca-Cola cans** indoors | Full loop: detect → localise → approach → stop | Zoo models (speed/energy) + model A (accuracy) + HSV |
| 2 | **All cans** | Nothing new (same interface) | Generalisation test. **HSV fails here, which is the honest case for using an NN** |
| 3 | Multi-class (cans, bottles, pizza boxes) | Per-class behaviour | Multi-class mAP, bigger models, more stress on the edge devices |
| 4 | Multi-class over a **large zone** | SLAM + Nav2 exploration, trash map | Long-run stability, energy per area covered |

- Commit to rung 1. Collect rung-2 test images from day 1 (cheap, and it makes the NN case).
- Rungs 3–4 are written up as "future work" with what we'd change, unless S3 closes early.

## 4. Architecture & interfaces
Moved: [architecture.md](architecture.md) (this repo) and EdgeTrash `docs/protocol.md`. Not repeated here so it can't go stale.

---

# Part B: Autonomous Systems (TrashLocalisation)

## 5. Robot model & simulation
- Start from the professor's OAK-D Pro URDF, **because** rewriting it teaches nothing new and costs a week.
- Our extensions (= the "URDF update" deliverable):
  - add `camera_info` (sensor + bridge), **because** the localiser needs intrinsics
  - add depth noise from **our own OAK-D measurements** (§10), **because** a sim with perfect depth hides the real failure modes
  - match mount pose and FOV to the real OAK-D Pro on our chassis `[W1: datasheet + measure]`
- Gazebo world: a room + Coca-Cola can models (+ other cans for rung 2) + a few obstacles.

## 6. Perception → localisation
- `trash_detector`: thin ROS wrapper around `edgetrash`, backend = ROS parameter (details: [architecture.md](architecture.md)).
- `trash_localizer`: bbox centre + median depth in the box → 3D point via intrinsics → TF2 to `odom`.
- Log per-stage timestamps from the start (needed for L2).
- Measured 27/11 on the dev VM (VirtualBox, 4 vCPU, no 3D, code at `6400690`): HSV detector `infer_ms` 1–10; `yolov8n-coco-640-fp32-onnx` 90–440 ms (~2.3 Hz), and it labels our red cylinder "airplane" (COCO has no can class). Gazebo real-time factor 0.24–0.28 (see `problems.md`). Localiser sanity check: depth follows the robot's motion, not ground truth (#12).

## 7. Behaviour
- **FSM first** (SEARCH → DETECTED → APPROACH → ARRIVED → DONE → SEARCH), building on the lab's `turtlebot3_fsm` + `lidar_utils`, **because** it's known, fast to get working, and gives a comparison point.
- **BT after the 08/12 lecture**, **because** it's a lecture we must cover. Library per the lecture. Evidence points to BehaviorTree.CPP + Groot2 (what Nav2 uses, and what last year's TurtleShot used). FSM kept in the docs as the comparison.
- Approach = visual servoing (centre the bbox, depth for distance), written as a **Braitenberg vehicle** (bbox offset = "light sensor", excitatory wiring = attraction), **because** that covers the 15/12 lecture for almost no extra code.
- **SLAM/Nav2 (thin)**: Cartographer map of the test room + a Nav2 goal sent to the localised can when it's out of direct reach, **because** it covers the 05/01 lecture. The lab PDF (`Workshop_FSM_SLAM.pdf`) already gives the commands.
- **Sensor fusion (cheap)**: cross-check the depth-camera distance against the lidar beam in the same direction, **because** the EAI brief mentions fusion and it catches bad depth readings.
- Lidar safety stop always overrides the behaviour.

## 8. Real robot
- Robot config: **Pi4 + OAK-D Pro with on-camera inference**, **because** it leaves the Pi4 CPU for ROS/drivers and avoids powering a Pi5 + Hailo from the TB3 battery. Pi5 + Hailo = bench only (L1 replay).
- `[W1]` checks: which Docker image/OS the Pi4 runs · can the Pi4 USB power the OAK-D Pro (else powered hub/Y-cable) · depthai ROS driver on Humble.
- **We have the chassis** (confirmed 25/11). Bring-up early (hardware check S1, bringup + first rosbag S2), so S4 is only tuning + video.

## 9. AS deliverables
- Packages: `trash_description` (URDF ext + world), `trash_detector`, `trash_localizer`, `trash_behaviour`, `trash_bringup` (one-command launch).
- Docs: in-code docstrings + README (install/run), `DEMO.md` + QUICKSTART, architecture, ADRs, `problems.md`. A short LaTeX PDF is **assembled at the end** from `docs/`, **because** it's cheap if the docs are kept up and easier for the professor to read.
- Reproducible env: pinned setup script or Dockerfile, `cyclonedds.xml`, **one launch command**. Computation-graph figure (`rqt_graph`).
- Demo: sim run (guaranteed) + real run if possible + backup video. Format/length to confirm with the professor.

---

# Part C: Edge AI (EdgeTrash)

## 10. Sensors & uncertainty (report section, measured not cited)
- OAK-D Pro RGB: resolution, FOV, exposure/motion blur at robot speed.
- OAK-D Pro depth: error vs distance (e.g. 0.3–3 m steps), with/without IR projector, can reflectivity, lighting.
- Output: working range of the system (where detection + depth are reliable). This feeds the sim noise model (§5) and the range requirement in `protocol.md`.

## 11. Dataset construction
- Capture with **the OAK-D Pro itself** (+ phone as extra), **because** train/test must look like deployment.
- Rung 1: Coca-Cola cans (upright, lying, crushed, partly hidden, distances, floors, lighting). Target ~300–500 labelled images `[adjust after first training]`.
- Rung 2 test set from day 1: other cans, + negatives (red objects that aren't cans → the HSV killers).
- A few labelled sim frames, **because** the NN must also work in the sim demo. Gap measured, not assumed.
- Splits: train / val / test / **calibration (disjoint from test)**, **because** calibrating on test data inflates INT8 accuracy (Benchmarking p.13).
- Labelling tool + conventions written in `data/README` (box tight on the can, occlusion rule). Version + checksums + fixed split seed. Licence of any public data (e.g. TACO) checked.
- Pre-processing (resize method, normalisation, colour order) is part of the dataset spec, **because** it changes accuracy.

## 12. Model selection
- Candidates (the professor recommends models available on every toolchain): YOLO-nano family (YOLOv8n…), SSD-MobileNetV2, MobileNetV2 backbone.
- Criteria, in order: (1) **compiles on Hailo-8L, OAK (.blob) and CPU (ONNX/TFLite)** · (2) accuracy on our test set · (3) size/MACs. Licence ignored for now; set at the end once models are chosen.
- S0 compile test with pretrained zoo versions decides which family we **fine-tune (model A)**. HSV = non-NN baseline.
- **Several models are still compared:** speed and energy depend on architecture, input size and precision, not on trained weights, so the speed/energy matrix uses **pretrained zoo models** (already compiled for Hailo/OAK). Only model A needs custom compiles (accuracy + robot). Caveat for the report: post-processing time depends on the number of detections.

## 13. Training & optimisation
- Fine-tune pretrained COCO weights on our dataset (Colab/laptop GPU), single class for rung 1.
- Export chain: PyTorch/TF → ONNX → {ONNX RT, TFLite} on CPU · Hailo DFC → `.har` → `.hef` (INT8, calibration set, needs an x86 host `[W1: RAM/OS needs]`) · OpenVINO/Luxonis → `.blob` (FP16).
- Precision: FP32 vs INT8 on CPU (TFLite), INT8 on Hailo, FP16 on OAK. Every conversion setting logged.
- Pruning: **one experiment on CPU** (TFLite, e.g. 50% sparsity + fine-tune), **because** it's on the professor's optimisation list and it shows the trade-off: smaller file, often no speed-up on accelerators. Not ported to Hailo/OAK, with the reason written down.
- Quality gate: on-device mAP within a set drop vs FP32 (threshold set in the protocol).

## 14. Benchmark protocol
Moved: EdgeTrash `docs/protocol.md` (requirements, variables, metrics, setup). The numbers there are the ones that count.

## 15. EAI deliverables
- Report (≤15 p, LaTeX), following the professor's outline: context/objectives · sensors, uncertainty, ranges (§10) · data pipeline (§11) · NN architecture + computation graph (§12) · optimisation (§13) · protocol (`protocol.md`) · results · repo.
- PoC talk 15 min: requirement → protocol → abacus/Pareto → which device for which need → limits.
- Repo: `edgetrash` lib, `bench/` scripts, `data/` spec, `models/` export scripts, `results/raw`, `report/`.

---

# Part D: Execution

## 16. Sprints
| Sprint | Dates | Sessions | Focus |
|---|---|---|---|
| S0 | 25/11–30/11 | EAI 25/11 | Desk only: spec sheets, protocol steps 1–3, model choice from docs, onboarding |
| S1 | 01/12–07/12 | AS 01/12 · EAI 02/12 | Interfaces + robot check + first sim pieces · hands-on hello-worlds + idle power + dataset v0 + model A |
| S2 | 08/12–14/12 | AS 08/12 (BT) · EAI 09/12 (NXP lab) | FSM → BT, NN in the loop, SLAM map, real-robot bringup · harness + power |
| S3 | 15/12–21/12 | AS 15/12 · EAI 16/12 (ONNX RT) | Measure + sim demo: L2, Nav2, fusion, speed/energy matrix, model A on accelerators |
| — | 22/12–04/01 | — | Break, no work |
| S4 | 05/01–06/01 | AS 05/01 (SLAM) · EAI 06/01 (TVM) | Real-robot tuning + video, 5-rep runs, plots, results |
| S5 | 12/01–18/01 | AS 12/01 · EAI 13/01 | Final review & prep only: rehearsals, final PDFs, repro check |

**Issues:** ~1 h each, max 2 per course per person per sprint (+ an optional home issue). The full list lives on the [board](https://github.com/orgs/TrashRobotEdge/projects/1), grouped by Sprint and Category. Issues for later sprints get adjusted at each sprint start.

## 17. Working rules
GitHub flow, ADRs, problems log: [CONTRIBUTING.md](../CONTRIBUTING.md). Sprint review each week, no notes file.

## 18. Risks & open questions
| Risk | Mitigation |
|---|---|
| Real robot fails late | Bring-up in S2, not S4; sim demo stays the baseline |
| Gazebo too slow in VirtualBox | Test in S0; native/dual-boot fallback |
| Model doesn't compile on Hailo-8L / OAK | Compile test in S0 picks the models |
| ROS Humble not on Pi5 | L1 is ROS-free by design |
| OAK power on Pi4 USB | Powered hub/Y-cable; state it in the power domain |
| Labelling takes longer | Start in S0; train on the partial set and iterate |
| Sim-to-real gap | Real images from day 1; a few labelled sim frames; gap measured |
| Working ahead on SLAM / TVM / micro-ROS misses what the professor wants | Thin versions only; check at the January lectures; differences = discussion |
| Covering every lecture overloads 4 weeks | "Thin but real" rule; depth slips first, lecture items are protected |
| No microcontroller | micro-ROS in backlog; TinyML decided after 02/12 |

**Decided 02/12** (values and sources: EdgeTrash `bench/mission.yaml`):
- Max speed 15 cm/s: professor (`v_max`).
- Battery autonomy ≥ 60 min, hard requirement: team, from the professor's battery-autonomy point (`autonomy_min`).
- Pickup = the robot stops 10 s in front of the can, no claw: team (`pickup_s`).
- Detector in the loop: rate, latency and range are hard requirements (`mission.yaml` perception section, TL ADR #68).
- Three robot configs compared: `pi4-oak`, `pi4-cpu`, `pi5-hailo`.
- Surfaces (9/36/100 m²) and can counts are estimates.
- Not written down anywhere: the professor's 01/12 answers (demo format, URDF update, BT library, micro-ROS, TinyML, NXP, TVM). Ask again or record them here.

## Reference: last year's projects (same courses)
- **`Firelods/TurtleShot`** (catapult arm): own URDF/xacro + worlds, BehaviorTree.CPP + Groot2, Nav2 + SLAM, YOLO on OAK (`.blob`), custom interfaces package, `launch_all.sh`, QUICKSTART, `cyclonedds.xml`.
- **`Master-Baiter-Corporation/master-baiter`** (voice + person approach): Dockerfile, DEMO.md, BENCHMARK.md, TFLite FP16/INT8/pruned 50–70%/Coral.
- **Their AS scope = our minimum** (custom URDF + world, BT, Nav2/SLAM, one-command launch, demo doc).
- **Their benchmark = our floor, not our target**: inference time only, mean only, no power, no percentiles, no written protocol. This year's slides warn against exactly that.
- **Don't copy**: model binaries + `Zone.Identifier` junk in git, duplicate packages, "you're on your own" install docs.

## 19. Explainers (what it means for us)
- **URDF / TF2**: robot description (links, joints, sensors) / live tree of frames. We need it to turn "can at pixel (u,v) + depth" into "can at (x,y) in `odom`".
- **gz ↔ ROS bridge**: Gazebo topics aren't ROS topics; `turtlebot3_bridge.yaml` maps them. A new sensor (camera_info) needs a sensor in the URDF **and** a bridge entry.
- **QoS**: per-topic delivery rules. Keep last 1 = always the latest frame. Best effort = may drop messages (it stalled on our images, ADR 0003). Deadline = alarm if detections arrive too late.
- **FSM vs BT**: FSM = states + transitions, simple, but grows messy. BT = tree of reusable tasks, easier to extend (safety, retries). We build both and compare.
- **rosbag record/replay**: record sensor topics once, replay identically. Same input on every device = fair comparison.
- **Sim time vs wall time**: Gazebo has its own clock. Latency must be measured in wall time, so no `use_sim_time` in benchmarks.
- **p50 / p95 / p99**: half / 95% / 99% of runs are faster than this. The robot suffers from the slow tail, not from the average.
- **Median + IQR**: robust summary across ≥5 reps (middle value + spread of the middle 50%).
- **CDF / Pareto front**: CDF = full latency distribution in one curve. Pareto = configs where nothing beats you on every axis at once; that's the shortlist.
- **Idle power, energy per inference**: E = ∫(P − P_idle)dt / N. Subtract idle so we count only the work, not the board just being on.
- **Meter points A–D**: A wall, B inline USB-C (our reference), C rail shunt, D internal sensors (pmic). We use B, cross-checked with D.
- **INT8 / calibration**: weights + activations in 8-bit = faster, less energy, some accuracy lost. Calibration images set the value ranges and must not overlap the test set.
- **mAP / IoU**: IoU = box overlap. mAP@0.5 = detection quality at IoU ≥ 0.5, @0.5:0.95 = stricter average. Measured on device output, not on the PC.
- **Operator fallback**: layers the accelerator can't run go back to the CPU, silently. Must be checked and reported (% ops on the accelerator).
- **.hef / .blob**: Hailo compiled model (ONNX → .har → .hef via the Dataflow Compiler) / OAK compiled model (ONNX → OpenVINO → .blob, FP16).
- **L1 vs L2**: L1 = device level (fair, ROS-free, all devices). L2 = system level (real robot pipeline, image stamp → `cmd_vel`). L1 explains, L2 proves.

## 20. Verification
- Each sprint's "Done when" is checked at the sprint review.
- **AS acceptance:** from one launch command, the robot finds a can in view, approaches without collision, stops at d ± tolerance and signals success. Sim mandatory, real if the chassis allows. Logs + video.
- **EAI acceptance:** a teammate who didn't write the code reproduces one benchmark config from the README alone, within the reported IQR. Every report figure regenerates from `results/raw` with one command.
