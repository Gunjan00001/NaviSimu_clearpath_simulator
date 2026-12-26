# Project Rules

Read this file before changing anything. `approach.md` explains the system in plain language. `docs/design.md` is the agreed design, `docs/plan.md` is the implementation plan, and `failure.md` is the test record.

## 1. Keep the project inside this folder

- Everything related to this project must live inside this folder (the folder containing this file). Do not create or edit project files outside it — including `~/.opencode/plan`, home-directory configs, other repositories, global scripts, or shared tool folders.
- The files here are the only authoritative copies: `rules.md`, `approach.md`, `failure.md`, `README.md`, and `docs/`. If an older copy exists outside this folder, ignore it; do not update it.
- External repositories are read-only inputs. Import them under `navsimu_ws/src/external/` through `navsimu.repos`, pinned to exact commits in `navsimu.lock.repos`. Never edit files in an external repository. Put robot/sensor/world overlays in our own packages instead.
- Generated things — maps, run folders, downloaded datasets, test logs, recordings, caches — stay inside this folder (for example under `runs/`, which is git-ignored). Do not use home-directory or system-wide locations for project data.
- Scripts and runtime configuration use repository-relative paths or ROS parameters. Do not hard-code authoring-machine paths such as `D:\...` or `C:\Users\...`.
- If a tool insists on writing outside this folder, pass it an option that keeps its output inside, or treat that step as a documented runtime prerequisite and record it in `failure.md`. OS-level runtime prerequisites on the Ubuntu host (ROS 2, Gazebo, CUDA driver, the cuVSLAM Python wheel) are allowed only as installation steps; they must not hold project source, configs, or results.
- Never commit secrets, tokens, passwords, or private keys.

## 2. Where things belong

| Item | Location |
|---|---|
| Rules, plain-language approach, test log | `rules.md`, `approach.md`, `failure.md` |
| Design and implementation plan | `docs/design.md`, `docs/plan.md` |
| Bring-up, robot overlay, Nav2/safety config, launches | `navsimu_ws/src/navsimu_bringup/` |
| cuVSLAM adapter, occupancy mapper, frontier planner, mission node, core tests | `navsimu_ws/src/navsimu_explorer/` |
| Reference map, ground-truth recorder, evaluator, metric tests | `navsimu_ws/src/navsimu_eval/` |
| External pinned repositories (never edited) | `navsimu_ws/src/external/` (git-ignored) |
| Acceptance scripts and operator guide | `scripts/`, `README.md` |
| Run outputs, maps, test evidence | `runs/` (git-ignored) |

## 3. Runtime and testing

- The runtime target is native Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic, and an NVIDIA GPU. The current Windows machine is for authoring and review only. Do not claim ROS 2, Gazebo, cuVSLAM, Nav2, or acceptance tests were run here.
- Every test that is run, attempted, or skipped must be written to `failure.md` using its entry format. Record real command output and exit codes. Never report an untested item as passing.
- `failure.md` is append-only for results. Never delete or rewrite an old failure. A retest gets a new ID and references the original. A failure entry names expected vs actual, the fix commit if known, and the retest ID.
- Pure logic tests (mapper, frontier planner, mission state machine, map file format, evaluator metrics) may run wherever the allowed Python packages are available. ROS/Gazebo/cuVSLAM integration and acceptance runs happen only on the Ubuntu runtime host.
- The cuVSLAM Phase 0 gate in `docs/plan.md` must pass before mapper or planner work is validated in simulation. A failing Phase 0 gate blocks later phases; it is not bypassed with a second localizer.
- Tuning a starting numeric parameter in configuration is allowed when a test fails; record before/after values and the observed result in `failure.md`. A behaviour bug is fixed in code with a regression test before rerunning acceptance.
- Long-run localization settings changes require an offline replay comparison before live acceptance: same recorded sensor bag, one supported setting at a time, reporting ATE, per-time error, tracking-loss intervals, and map-jump counts. Replay is evaluation-only and never a robot runtime input.
- Acceptance seeds run sequentially or on dedicated, non-shared resources. Never submit the three seeds concurrently on a shared runtime host.

## 4. Fixed architecture rules

These come from the approved design. Change them only by updating `docs/design.md` first and getting agreement.

- Wheeled Clearpath robot in `clearpath_simulator` (`jazzy`) on the `warehouse` world; robot spawns at the warehouse centre.
- The robot may be given the warehouse's outer rectangular **envelope dimensions only** (`warehouse_x_min_m/x_max_m/y_min_m/y_max_m`, configured identically in `mapper.yaml` and `navsimu.yaml`) as a hard boundary: cells outside are clipped to blocked for navigation/frontier/gain and excluded from progress area. Do not supply interior layout, shelves, doorway locations, or the reference map to any robot-stack node; interior geometry must still be sensor-discovered.
- **Known envelope, no radial dead zones.** The clipped envelope is the only exterior boundary. Do not use a 12 m or other radial no-frontier zone to exclude valid interior viewpoints. After a zero-progress success or an invalid viewpoint, retire only that goal's specific frontier cells (plus the 1 m viewpoint blacklist). `INF`-beam fraction may be logged as a diagnostic but must not exclude viewpoints or cancel goals.
- **Evaluator radius is physical.** The coverage reachable mask uses the robot's measured physical footprint radius from the generated collision geometry, not planner safety clearance, Nav2 inflation, or a conveniently chosen value.
- Sensors: front RGB-D camera, 360° 2D LiDAR, IMU, wheel odometry. The exploration stack consumes the canonical `/navsimu/...` topics listed in `docs/design.md`.
- cuVSLAM (Multisensor RGB-D-only in production) is the **only** localization authority, the only visual SLAM source, and the adapter is the only publisher of `map → odom → base_link`. No `slam_toolbox`, AMCL, or second SLAM. Wheel odometry and planar IMU yaw-rate are allowed **only as relative planar factors inside the adapter's single pose-graph smoother** (approved 2026-12-26, `docs/plan-localization-pose-graph.md`); they never publish pose or TF themselves. The smoother consumes only cuVSLAM VO/SLAM candidate poses, relative wheel increments, and gyro yaw increments — never ground truth, reference maps, or LiDAR/scan bearings — gates SLAM candidates (rejecting false closures), and rate-limits continuous `map → odom` corrections. The Isaac ROS 4.5 RGB-D wrapper is only a fallback inside the adapter, not a second SLAM system.
- cuVSLAM gives camera poses and visual landmarks, not a navigation floor plan. Our custom occupancy mapper builds the 2D grid; our custom frontier planner chooses goals; Nav2 plans the path and drives; our mission state machine decides when to stop.
- NaVILA (`arXiv:2412.04453`) contributes only the slow-planner / fast-controller split. Do not add the VLA or a legged locomotion policy to the runtime loop.
- The robot stack must never subscribe to ground-truth topics or read the reference map. Only `navsimu_eval` and its recorder may consume `/navsimu/ground_truth/pose` and `/navsimu/contacts`.
- Keep the command safety chain: Nav2 → `twist_mux` (recovery priority over navigation) → `nav2_collision_monitor` → `/cmd_vel`. Do not add another node that publishes `/cmd_vel`.
- Do not let a plan/map step drive the robot when localization is untrusted. Missing TF or stale localization stops motion.

## 5. Coding and dependency rules

- Runtime language is Python 3.12 with ROS 2 Jazzy packages, cuVSLAM/PyCuVSLAM, NumPy, SciPy, PyYAML, and pytest. Do not add other Python packages, web services, or model downloads without updating `docs/design.md`.
- Reuse what already exists: `clearpath_simulator`, cuVSLAM, Nav2, `twist_mux`, and the ROS 2 standard libraries. Write new code only for the occupancy mapper, frontier planner, mission control, and evaluator.
- Keep pure logic (NumPy/SciPy functions for mapping, frontiers, scoring, state transitions, metrics) separate from ROS node shells so it can be unit-tested without ROS or Gazebo. Small deterministic tests live beside each package.
- Starting parameter values in `docs/design.md` go into YAML configuration, not scattered constants. Do not invent extra abstractions, plugin systems, or configuration layers for values that never change.
- Error handling that protects data or safety is mandatory: skip scans without a valid timestamped transform, never extrapolate TF for mapping, never copy a stale pose, never treat missing evaluator inputs as a passing gate.

## 6. Git and releases

- Make small commits per task, following `docs/plan.md`. Do not change global git configuration.
- Git tags use `v<major>.<minor>.<bugfix>` (for example `v0.1.0`). The third number is for bug fixes only. Do not tag before all three warehouse acceptance runs pass and are recorded in `failure.md`.
- Before finishing any work session, check that every new project file is inside this folder and that `git status` shows only intended changes.

## 7. Definition of done

A release is done only when:

1. The tasks in `docs/plan.md` are implemented in this repository.
2. Unit checks pass on the runtime host and are logged in `failure.md`.
3. Three warehouse acceptance runs pass every hard gate from `docs/design.md`, each logged in `failure.md`.
4. `README.md` explains how to run and evaluate the system.
5. The working tree is committed and tagged `v0.1.0`.

If a step cannot be completed, stop, log the blocker in `failure.md`, and report it. Do not mark it passed or work around a gate silently.
