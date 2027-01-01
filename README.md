# NaviSimu — Warehouse Exploration with Clearpath and cuVSLAM

A wheeled Clearpath J100 robot starts at the centre of a simulated warehouse with no map, explores the reachable interior using only onboard sensors, and stops with a finished 2D occupancy map and cuVSLAM visual map saved.

**Status: `v0.1.0` — acceptance PASSED 3/3 sequential non-headless seeds** (2027-01-01, attempt 23). 139 unit/config tests pass. `failure.md` records every failure, fix, and retest through **TEST-0153**.

## Final acceptance — attempt 23

| Seed | Terminal | Coverage (≥95%) | ATE RMSE (≤0.25 m) | Collisions | Tracking losses | Sim time | Path | Test |
|---|---|---|---:|---:|---:|---:|---:|---:|---|
| 11 | FINISHED | **99.9894%** | **0.1166 m** | 0 | 0 | 812.4 s | 301.0 m | TEST-0150 |
| 22 | FINISHED | **99.9961%** | **0.1062 m** | 0 | 0 | 1150.2 s | 440.5 m | TEST-0151 |
| 33 | FINISHED | **96.0668%** | **0.0982 m** | 0 | 0 | 1371.3 s | 496.7 m | TEST-0152 |

All seeds saved both maps and produced `map.png` + `replay.mp4`; batch output ended `ACCEPTANCE PASS (3/3 seeds)`. Full outputs are archived in [`docs/acceptance/attempt23/`](docs/acceptance/attempt23/README.md).

**Held-out replay check** (TEST-0153): the old 44 GiB bag replayed with final settings passed — ATE **0.2341 m**, tracking fraction **0.9999**, limiter respected, false SLAM candidates rejected.

**Tag:** annotated `v0.1.0` at `6db9147`.

## Progress graphs

![Coverage progress by acceptance run](docs/progress/coverage.svg)

![Localization ATE progress by acceptance run](docs/progress/ate.svg)

![Unit and config test suite growth](docs/progress/tests.svg)

Only archived acceptance attempts 20–23 are plotted; all aborted diagnostics remain in `failure.md`. Regenerate after new runs with `python scripts/plot_progress.py` using `docs/progress/attempts.csv` and `docs/progress/tests.csv`.

## How it works

1. **Sensors and simulation:** Gazebo Harmonic + `clearpath_gz` render the warehouse and J100. The bring-up overlay adds a 10 Hz, 360°, 720-beam, 25 m GPU LiDAR, 100 Hz IMU, and contact sensors; a RealSense D435 provides 640×480 RGB-D at 30 Hz (decimated to 15 Hz into cuVSLAM for headroom). Real Clearpath posts (0.20 m camera, 0.25 m LiDAR) carry the sensors with zero sensor offsets on the post tops.
2. **Localization:** RGB-D-only cuVSLAM supplies raw visual odometry and origin-aligned SLAM pose candidates to a **single planar pose-graph smoother** inside `cuvslam_adapter` (the only TF owner). The graph fuses visual odometry, wheel odometry, gyro yaw, and gated SLAM observations; rejects inconsistent SLAM jumps; and rate-limits `map → odom` corrections. `map → odom → base_link` is never published by a second node.
3. **Mapping:** A custom 5 cm log-odds occupancy map integrates LiDAR scans at the live `map → scan` pose in the fixed `map` frame (the grid is never warped), keeps obstacle hits persistent, seals obstacle halos/speckle from frontier selection, and clips cells outside the known warehouse envelope (`x ∈ [-15.1, 15.1]`, `y ∈ [-25.0, 25.2]` m). Interior layout is never supplied to the robot.
4. **Exploration:** A frontier planner scores safe reachable viewpoints (`info gain − 0.20 × path − 0.50 × clearance shortfall`; gain from a 72-ray, 12 m virtual 360° scan, uncapped); candidates prioritise getting closer to the frontier. Normal goals need clusters ≥3 cells and ≥0.5 m² gain; viewpoints need clearance (preferred +0.25 m buffer), line of sight to a cluster, and no 1 m failure blacklist hit. Unproductive/invalid goals retire only that frontier cluster; no radial dead zones.
5. **Mission:** The state machine runs `EXPLORE → EXECUTE_GOAL → CLEANUP → SAVE` with goal hysteresis (margin 1.25, 3 confirmations), 75 s timeout, 25 s stall watchdog, and a bounded one-pass cleanup (≥3 cells, ≥1.5 m²). It ends `FINISHED` when no reachable unretired frontier/cleanup goal remains; 1800 s sim cap ends as `INCOMPLETE`; unrecovered localization loss ends `FAILED_SAFE`.
6. **Driving and safety:** Nav2 (Smac 2D + RotationShim/DWB) drives through `twist_mux` (recovery priority 10, navigation 1) and `nav2_collision_monitor`; only the collision monitor publishes `/cmd_vel` (`geometry_msgs/TwistStamped`, matching Clearpath's platform mux). Velocity limits: 0.5 m/s, 0.8 rad/s.
7. **Evaluation:** The separate offline evaluator compares saved outputs with the reference map/ground truth: `FINISHED`, coverage ≥95% of reachable free space (physical footprint radius 0.31 m), ATE ≤0.25 m, 0 collisions, both maps loadable, `map.png` and `replay.mp4` present. The robot never reads the reference map or ground truth.

In simplified form:

```text
sensors → cuVSLAM + pose-graph smoother → map→odom→base_link
                      │                         │
                      └──── LiDAR mapper → /map ┘
                                      │
                        frontier planner + mission FSM
                                      │ NavigateToPose
                                      ▼
                         Nav2 → twist_mux → collision monitor → /cmd_vel
```

## Start here

- [`approach.md`](approach.md) — the complete approach and final status in plain language.
- [`flowchart.md`](flowchart.md) — system, mission, localization, and acceptance flowcharts.
- [`docs/design.md`](docs/design.md) — authoritative interfaces, parameters, and gates.
- [`docs/plan-localization-pose-graph.md`](docs/plan-localization-pose-graph.md) — implemented localization recovery plan.
- [`docs/plan-sensor-mounts.md`](docs/plan-sensor-mounts.md) — implemented sensor-mount fix plan.
- [`docs/acceptance/attempt23/README.md`](docs/acceptance/attempt23/README.md) — final acceptance summary and artifacts.
- [`failure.md`](failure.md) — append-only test record (TEST-0001 … TEST-0153).
- [`CHANGELOG.md`](CHANGELOG.md) — consolidated fix history.
- [`rules.md`](rules.md) — project boundaries, architecture, and release rules.

## Repository layout

```text
README.md, approach.md, flowchart.md, rules.md, failure.md, CHANGELOG.md
docs/
  design.md, plan.md, plan-localization-pose-graph.md, plan-sensor-mounts.md
  acceptance/attempt20..23/       archived acceptance runs and outputs
  progress/                       progress CSV data + SVG charts
navsimu_ws/src/
  navsimu_bringup/                launch, robot.yaml, post mounts, overlay, Nav2/safety config, tests
  navsimu_explorer/               cuVSLAM adapter, pose graph, occupancy mapper, frontier planner, mission
  navsimu_eval/                   reference map, offline evaluator, ground-truth recorder, replay helpers
  external/                       pinned third-party repos (git-ignored, read-only)
scripts/
  run_acceptance.py, render_replay.py, coverage_diff.py, plot_progress.py
  cluster/                        Pixi/Bubblewrap/PBS/GPU-GUI wrappers and replay tools
runs/                             local run outputs, bags, replay logs (git-ignored)
```

## Runtime environment

- **Cluster used for verification:** login node `jiit-master` (Rocky Linux 8.8, X display `:16.0`) and GPU node `jiit-gpu01` (8×A100, driver 525, CUDA 12.3). This is a documented deviation from the native Ubuntu 24.04 design target.
- **ROS/Gazebo/Nav2:** project-local RoboStack/Pixi environment (`.pixi/`, `pixi.toml`/`pixi.lock`, Python 3.12) with ROS 2 Jazzy, Gazebo Harmonic, Nav2, `twist_mux`, and pinned Clearpath packages.
- **cuVSLAM:** `cuvslam 17.0.1+cu12` wheel inside an Ubuntu 24.04 Bubblewrap rootfs (`runs/ubuntu2404`, `runs/wheels/…`, git-ignored) with host NVIDIA libraries mounted.
- **Gazebo:** non-headless, RTF capped at **0.15** for stable frame delivery (`scripts/cluster/run_acceptance_gui.sh`); software Mesa rendering is used inside the rootfs.

## Build and test

```bash
pixi install
pixi run build
pixi run build-bringup
source install/setup.bash

# 139 unit/config tests (run in the Linux Pixi environment; Gazebo not needed)
pixi run test
pixi run python -m compileall -q navsimu_ws/src scripts
```

On Windows, the full suite (ROS-dependent adapter tests and POSIX process-group test) is not supported. A repo-local `.venv` (`numpy scipy pyyaml pytest`) can run the pure-logic subset:
`.\.venv\Scripts\python.exe -m pytest -q --ignore=navsimu_ws/src/navsimu_explorer/test/test_adapter_queue.py -k "not test_terminate_process_group_kills_orphaned_child"`.

Prepare the GPU-node runtime once (login node, network):

```bash
bash scripts/cluster/setup_runtime.sh
```

## Run and reproduce

```bash
# Simulation + contract check (non-headless; DISPLAY set)
ros2 launch navsimu_bringup sim.launch.py headless:=false seed:=11
ros2 run navsimu_bringup check_contract.py

# Full mission (writes map.pgm/yaml, cuvslam_map/, trajectory.csv, summary.json)
ros2 launch navsimu_bringup full_mission.launch.py headless:=false seed:=11 \
  run_dir:=runs/smoke-1 time_limit_s:=1800.0 record_eval:=true

# Offline evaluation
ros2 run navsimu_eval evaluate runs/smoke-1 \
  --reference navsimu_ws/src/navsimu_eval/reference/warehouse.yaml --robot-radius 0.31
```

Sequential non-headless acceptance on the cluster (from login-node X session):

```bash
SEEDS="11 22 33" RUN_TAG=accept-final TIME_LIMIT=1800 TIMEOUT_S=40000 \
  DISPLAY=:16.0 scripts/cluster/run_acceptance_gui.sh
```

Useful diagnostics:

```bash
# Exact missed reachable areas vs reference
python3 scripts/coverage_diff.py <run_dir> \
  --reference navsimu_ws/src/navsimu_eval/reference/warehouse.yaml --robot-radius 0.31

# Record one diagnostic sensor bag (MCAP) for offline replay
python3 scripts/run_acceptance.py --record-bag --seeds 11 --out-root runs

# Replay a recorded bag through the real cuVSLAM adapter
python scripts/cluster/replay_phase0.py --bag <bag_dir> --out-dir runs/replay-case \
  --rate 0.5 --skip-save-map --start-offset 54 \
  --adapter-param pose_graph_enabled:=true
```

Pinned external repositories are read-only under `navsimu_ws/src/external`; revisions are recorded in `navsimu.repos` / `navsimu.lock.repos`. Never edit them; overlays and fixes live in the three `navsimu_*` packages.

## Outputs and acceptance gates

Each run directory contains `map.pgm` / `map.yaml` (5 cm trinary map), `cuvslam_map/`, `trajectory.csv`, `summary.json`, and evaluation-only `ground_truth.csv` + `collisions.csv`. Evaluation renders `report.json`, `map.png`, and `replay.mp4`.

Hard gates (all required per seed):

| Gate | Requirement |
|---|---|
| Termination | `FINISHED` (not timeout/crash) |
| Coverage | ≥95% of reference reachable free space (physical footprint radius 0.31 m) |
| Localization | ATE RMSE ≤0.25 m in the start-anchored map frame |
| Collisions | 0 obstacle contacts |
| Maps | 2D occupancy map and cuVSLAM map loadable |
| Artifacts | `map.png` and `replay.mp4` present |

Final archived runs: `docs/acceptance/attempt20/` (baseline), `attempt21/` and `attempt22/` (failed recovery attempts), `attempt23/` (**PASS, v0.1.0**).

## Known limitations

- Static environment: shelves and people do not move during a run; live LiDAR/Nav2 still reacts to unmapped obstacles.
- Localization is planar 2D `(x, y, yaw)` on the warehouse floor; no 3D elevation estimation.
- Greedy frontier planner with bounded one-pass cleanup; no next-best-view tour planning.
- Acceptance runs require non-headless Gazebo at RTF 0.15 on the cluster; headless/pixi paths are legacy diagnostics.
- Robot model is the documented J100 fallback until a supplied robot repository replaces `config/robot.yaml`.
- Deferred: submap re-rendering, dynamic-obstacle decay, semantic mapping, real-robot deployment, VLA/NaVILA runtime.

## Release

- **`v0.1.0`** — annotated tag on `6db9147`; 3/3 sequential acceptance seeds passed, held-out replay passed, 139 tests pass.
- Tag format: `v<major>.<minor>.<bugfix>` (bug-fix releases increment the third number only).
