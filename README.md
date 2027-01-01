# NaviSimu — Warehouse Exploration with Clearpath and cuVSLAM

A wheeled Clearpath robot starts at the centre of a simulated warehouse with no map, explores every reachable area using only its sensors, and stops with a finished 2D occupancy map and cuVSLAM visual map saved.

**Status (branch `build/foundation`):** NaviSimu implements the full warehouse exploration stack: Gazebo Harmonic + Clearpath J100 sensor overlay, cuVSLAM 17.0.1 RGB-D-only localization with startup-keyframe gate, custom LiDAR occupancy mapper, frontier/mission planner with cluster-only retirement and warehouse-envelope clipping, Nav2 RotationShim+DWB control and collision safety chain, offline evaluator, and final map/replay rendering. **Verified on this cluster:** **139** unit/config tests pass; `failure.md` records every failure and fix through **TEST-0149**. **Pose-graph plan Task 4 replay gates passed** (old-bag held-out ATE 0.121 m; new-bag baseline 0.208 m vs tuneC pose graph 0.119 m, limiter and zero frame loss; tuneC enabled in config). **Sensor mount plan (`docs/plan-sensor-mounts.md`) implemented with real Clearpath posts (camera 0.20 m, LiDAR 0.25 m; zero sensor offsets) after flush-deck placement degraded live VO; contract 7/7, TF/SDF verified, 118 tests pass.** **Task 5 live diagnostic PASSED all gates (diag28, TEST-0149: FINISHED, coverage 0.999239, ATE 0.098161 m, 0 collisions, maps/artifacts OK, 0 losses); sequential acceptance seeds 11/22/33 running (`accept-gui-final1`): **seed 11 PASS** (FINISHED, coverage 0.999894, ATE 0.116582 m, 0 collisions); **seed 22 PASS** (FINISHED, coverage 0.999961, ATE 0.1062 m, 0 collisions); **2/3**, seed 33 running; `v0.1.0` not tagged yet.** Non-headless acceptance attempts 21/22 (`docs/acceptance/attempt21`, `attempt22`) all failed: the RTF cap 0.15 fixed adapter frame starvation (attempt 22a: 7 losses, 2 RGB drops) but long-run cuVSLAM false loop closures/map-pose warping still caused ATE 2.35–2.59 m and coverage 71.6–77.1% (GT paths covered the warehouse); sync mode at uncapped RTF collapsed tracking (483–1213 losses), and baseline attempt 20 failed ATE 0.40–0.78 m / coverage 64–82%. No supported cuVSLAM 17.0.1 setting passes live acceptance; see `docs/acceptance-recovery-b3-report.md` for evidence, API limits and the proposed (not implemented) single planar pose-graph smoother design amendment, which requires approval before implementation.

**Active plan — APPROVED 2026-12-26, in progress:** **`docs/plan-localization-pose-graph.md`** (also linked from `docs/plan.md`). It proposes one planar pose-graph smoother inside the cuVSLAM adapter using cuVSLAM raw visual odometry, gated cuVSLAM SLAM-pose observations, wheel-odometry relative motion, and planar IMU yaw-rate; rejects false 10 m loop closures and publishes a continuous bounded `map → odom` correction. cuVSLAM stays the only visual SLAM/TF owner, gates and seed count stay unchanged, and no ground truth/reference map enters the robot. Before implementation, the `docs/design.md` + `rules.md` amendment needs approval and the diagnostic bag recording must add `/navsimu/wheel_odom` (the retained 44 GiB bag lacks it); then pure-core tests, offline replay gates (ATE ≤0.25 m, no tracking cascade/unphysical jumps), one live seed, and three sequential acceptance seeds before tagging `v0.1.0`.

## Progress graphs

![Coverage progress by acceptance run](docs/progress/coverage.svg)

![Localization ATE progress by acceptance run](docs/progress/ate.svg)

![Unit and config test suite growth](docs/progress/tests.svg)

Only archived live acceptance attempts 20–22 are plotted; earlier aborted debug attempts are recorded in `failure.md`. Current position: **0/3 seeds passing**, best coverage **82.45%** (target ≥95%), best ATE **0.395 m** (target ≤0.25 m), **93** unit/config tests passing. Graphs are regenerated with `python scripts/plot_progress.py` from `docs/progress/attempts.csv` and `docs/progress/tests.csv` after each new attempt.

## Start here

1. **`rules.md`** — project boundaries, localization rule, architecture constraints, coding and release rules.
2. **`approach.md`** — the whole approach in plain language.
3. **`docs/design.md`** — agreed design: components, topics, algorithm, numbers, failure handling, and acceptance gates. §3.3 records the bring-up amendments verified against the pinned upstream sources (stamped command chain, sensor overlay, reference map).
4. **`docs/plan.md`** — the eight ordered implementation tasks with tests.
5. **`failure.md`** — permanent log of every test pass, failure, blocker, and retest.

## The approach in one paragraph

cuVSLAM says where the robot is and owns the map-to-robot coordinate chain. A custom mapper turns 2D LiDAR scans into a grid of free, blocked, and unknown cells. A custom frontier planner finds the edge between known and unknown space, scores reachable viewpoints by how much new area they could reveal minus travel cost and tightness, and sends the best one to Nav2. Nav2 drives there through a `twist_mux` and collision-monitor safety chain. When no reachable frontier remains after one cleanup pass, the mission saves both maps and stops. A separate offline evaluator compares the run with ground truth; the robot never sees ground truth.

## Runtime environment (this deployment)

- **Cluster:** login node `jiit-master` (Rocky Linux 8.8, 32 CPU cores in this cgroup, no GPU; Mesa software OpenGL on VNC display `:16.0`) and GPU node `jiit-gpu01` (8×A100, driver 525.147.05, CUDA 12.3, reached only through PBS `gpu` batch jobs). Neither is a native Ubuntu 24.04 host; this is the documented runtime deviation in `failure.md` and `docs/design.md` §3.3.
- **ROS 2 Jazzy, Gazebo Harmonic, Nav2:** project-local RoboStack/pixi environment (`.pixi/`, pinned by `pixi.toml`/`pixi.lock`), Python 3.12. `clearpath_generator_gz`, `clearpath_gz`, `clearpath_control`, `clearpath_description`, `clearpath_platform_description`, `clearpath_sensors_description` and the three NaviSimu packages are built from source at the pinned revisions so the generated URDF frames match the overlay. Build with `pixi run build` then `pixi run build-bringup`; tests with `pixi run test` or `colcon test --python-testing pytest`.
- **cuVSLAM 17.0.1:** the public `cu12` wheel requires glibc ≥ 2.39 while the cluster is glibc 2.28, so the wheel (`cuvslam-17.0.1+cu12-cp312-abi3-manylinux_2_39_x86_64.whl`), CUDA 12 libraries from the NVIDIA `cu12` wheels and an Ubuntu 24.04 base rootfs (with Ubuntu 24.04 Mesa packages) are kept under `runs/` (git-ignored) and run on `jiit-gpu01` inside Bubblewrap with the host NVIDIA driver libraries mounted. Inside that rootfs ROS DDS uses `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` (FastDDS best-effort large-image and transient-local URDF delivery were unreliable there). The cuVSLAM wheel and Python API target release v17.0.1 (source pinned to tag `v17.0.1`, commit `51631ba3…`); v18.0.0 had no public wheel.
- **Rendering:** **Project policy (2026-12-24): all new Gazebo simulations are non-headless** (`headless:=false`, real Gazebo GUI forwarded over SSH X11 from the login-node display `:16.0`; see `scripts/cluster/run_acceptance_gui.sh`). Software rendering uses Mesa llvmpipe (`LIBGL_ALWAYS_SOFTWARE=1`; `/dev/dri` hidden inside the chroot so Mesa uses software EGL, not the A100 DRM nodes). Headless launch flags remain only for legacy diagnostics. Measured sim speed is ~0.26× real time on the 32-core login node and slower in 1-CPU GPU PBS jobs.

## Local checks (no ROS/Gazebo needed)

```bash
pixi run python -m pytest -q             # 93 tests: explorer core, bringup configs/overlay, evaluator metrics/recorder/replay
pixi run python -m compileall -q navsimu_ws/src scripts
python -m compileall -q navsimu_ws/src scripts
python -c "import yaml, pathlib; [yaml.safe_load(p.read_text()) for p in pathlib.Path('navsimu_ws/src/navsimu_bringup/config').glob('*.yaml')]; print('yaml OK')"
```

On Windows the same commands work in a repo-local `.venv`
(`python -m venv .venv; .\.venv\Scripts\python -m pip install numpy scipy pyyaml pytest`).
`pytest.ini` sets the test paths and `pythonpath` for the two ament_python packages.

These checks cover pure logic, YAML structure, and the xacro overlay script only. They do not execute ROS 2, Gazebo, cuVSLAM, Nav2, launch files, or plugins.

## Repository layout

```text
rules.md, approach.md, failure.md, README.md
navsimu.repos, navsimu.lock.repos   pinned external repositories (vcs format, exact SHAs)
docs/
  design.md                 agreed design (+ §3.3 bring-up amendments)
  plan.md                   implementation plan
navsimu_ws/src/
  navsimu_bringup/          launch, robot.yaml, overlay script, Nav2/safety configs, contract check, tests
  navsimu_explorer/         cuVSLAM adapter, mapper, frontier planner, mission node, core tests
  navsimu_eval/             ground-truth recorder, evaluator, pose relay, reference warehouse map, tests
  external/                 pinned third-party repos (git-ignored, read-only, never edited)
scripts/                    acceptance harness
clearpath_setup/            repo-local Clearpath generated files (git-ignored)
runs/                       run outputs, test evidence (git-ignored)
```

## Setting up the runtime environment

Use a workspace path **without spaces** (upstream Clearpath's description launch builds a shell
command from the setup path).

### This cluster: RoboStack/pixi (ROS 2 Jazzy + Gazebo + Nav2)

```bash
# Project-local env (pixi comes from ~/.pixi/bin/pixi): Python 3.12, ROS 2 Jazzy,
# ros_gz, Nav2, twist_mux, collision monitor, ClearPath packages, pytest 8.
pixi install
# Overlay the pinned data-only Clearpath packages + NaviSimu packages, then bringup tests
pixi run build
pixi run build-bringup
source install/setup.bash
```

Pinned external repositories are already imported read-only under `navsimu_ws/src/external`
(git-ignored; `navsimu.repos`, exact revisions in `navsimu.lock.repos`). Never edit them.

**cuVSLAM on the GPU node.** On `jiit-gpu01` the cuVSLAM wheel is imported inside an Ubuntu 24.04
rootfs (Bubblewrap) because the wheel needs glibc ≥ 2.39. The runtime artifacts under `runs/`
(`ubuntu-base-24.04.5` rootfs + Mesa, unpacked `cuvslam-17.0.1+cu12…whl`, NVIDIA `cu12` library
wheels) are git-ignored and prepared by the tracked setup script on the login node (needs network):

```bash
bash scripts/cluster/setup_runtime.sh     # fills runs/ubuntu2404, runs/wheels/{cuvslam_site,cuda_site}
```

Reusable cluster wrappers live in `scripts/cluster/`: `bwrap_exec.sh` runs a command inside the
Ubuntu rootfs on the GPU node (mounting the host NVIDIA driver libs, CUDA 12 wheels, project tree,
and `cyclonedds.xml`), and PBS submission scripts use it for Phase 0, smokes, and acceptance:

```bash
# From the repository root; outputs land under runs/phase0/, runs/smoke/, runs/acceptance-<tag>/
qsub -v RUN_TAG=live-gpu-1 scripts/cluster/run_phase0_gpu.pbs
qsub -v RUN_TAG=smoke1,TIME_LIMIT=180 scripts/cluster/run_smoke_gpu.pbs
# Non-headless acceptance (required): SEEDS="11 22 33" RUN_TAG=accept1 scripts/cluster/run_acceptance_gui.sh
# Legacy headless PBS wrapper (diagnostics only): qsub -v RUN_TAG=accept1 scripts/cluster/run_acceptance_gpu.pbs
```

The GPU-node chroot sets `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `CYCLONEDDS_URI` to
`cyclonedds.xml` (`MaxAutoParticipantIndex=200`), and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
`bwrap_exec.sh` uses `scripts/cluster/cyclonedds.xml` (override with `NAVSIMU_CYCLONEDDS_XML`)
and supports `NAVSIMU_RUNTIME_DIR`/`NAVSIMU_UBUNTU_ROOT`/`NAVSIMU_WHEEL_SITE`/`NAVSIMU_CUDA_SITE`
overrides if the runtime artifacts live elsewhere.
If the GPU node has fewer free CPUs than a PBS script requests, override the select on `qsub`,
e.g. `qsub -l select=1:ncpus=3:ngpus=1:mem=16gb ...` (or edit the script's `#PBS -l` line).
See `failure.md` TEST-0008/0010/0012 for the Phase 0 GPU smoke, recorded-bag replay and live
evidence; debug scripts and logs stay under `runs/gpu-run/` and `runs/phase0/` (git-ignored).

### Alternative: native Ubuntu 24.04 host (design target)

```bash
# 1. System prerequisites (OS-level only): ROS 2 Jazzy, ros-jazzy-ros-gz, Nav2, twist_mux,
#    topic_tools, CUDA Toolkit 12 for the GPU, then the pinned PyCuVSLAM 17.0.1 wheel:
#    https://github.com/nvidia-isaac/cuVSLAM/releases/tag/v17.0.1
pip install cuvslam-17.0.1+cu12-cp312-abi3-manylinux_2_39_x86_64.whl \
    nvidia-cublas-cu12 nvidia-cusolver-cu12 nvidia-cusparse-cu12 nvidia-nvjitlink-cu12
python3 -c "import cuvslam; print(cuvslam.get_version())"

# 2. External repositories (read-only inputs, pinned):
vcs import navsimu_ws/src/external < navsimu.repos
vcs export --exact navsimu_ws/src/external > navsimu.lock.repos   # confirm SHAs match the committed lock file

# 3. Dependencies, build, environment (run from the repository root):
rosdep install --from-paths navsimu_ws/src --ignore-src -r -y
colcon build --base-paths navsimu_ws/src --symlink-install
source navsimu_ws/install/setup.bash
```

`navsimu_ws/src/external` is git-ignored. Never edit files inside it; overlays live in
`navsimu_bringup` (`config/robot.yaml`, `scripts/attach_overlay.py`).

## Running on the Ubuntu runtime host

### Task 1 — simulation bring-up and sensor contract

```bash
# terminal 1
ros2 launch navsimu_bringup sim.launch.py headless:=true seed:=11
# terminal 2
ros2 run navsimu_bringup check_contract.py           # waits up to 60 s; PASS lines, exit 0
```

`sim.launch.py` stages `config/robot.yaml` into `clearpath_setup/`, runs the pinned Clearpath
generators, appends the sensor overlay (`attach_overlay.py`: 10 Hz 360° 720-beam LiDAR, 100 Hz IMU,
contact sensors on the final SDF collision links — lumped chassis/camera/LiDAR on `base_link` plus
the four wheel links), appends `libgz-sim-contact-system.so` after the other plugins in a
repo-local copy of the warehouse world SDF, starts `gz sim --seed <seed>` and spawns the robot. It
then bridges/relays the canonical topics: `/navsimu/camera/{rgb,depth,info}`, `/navsimu/imu`,
`/navsimu/scan`, `/navsimu/wheel_odom`. Teleoperate with `ros2 topic pub` on `/cmd_vel` using
`geometry_msgs/msg/TwistStamped` (or Gazebo's teleop GUI in non-headless mode).

Evaluation recording check (separate terminal, never part of `sim.launch.py`):

```bash
ros2 launch navsimu_bringup eval_recording.launch.py
ros2 topic echo /navsimu/ground_truth/pose --once       # robot base_link pose in world
# raw wheel/body contacts (includes resting wheel-ground contacts): /navsimu/contacts_raw
# drive into a wall: ros2 topic echo /navsimu/contacts --once   # obstacle contacts only
```

Wheel contact sensors report continuous contact with `ground_plane`; `eval_recording.launch.py`
runs `navsimu_eval contacts_filter` to drop ground-plane pairs, so `/navsimu/contacts` and
`collisions.csv` contain obstacle contacts only. The canonical camera/LiDAR/IMU bridges publish
reliable QoS; the cuVSLAM adapter and contract checker subscribe reliably (best-effort sensor QoS
dropped large image frames on the 1-CPU GPU-node chroot, see `failure.md` TEST-0009/0010). The
camera overlay keeps the pinned 30 Hz RGB-D rate; the adapter buffers RGB and depth and pairs
exact stamps (`depth_sync_tolerance_s: 0.01` sim s), processes frames from a 50 Hz timer after the
IMU stream covers the frame stamp, forces startup keyframes only in cuVSLAM Odometry until
`get_last_gravity()` succeeds at rest, and withholds `/navsimu/localization/status == TRACKING`
until then so the mission/Nav2 do not move during IMU gravity/bias initialization.

### Task 2 — cuVSLAM Phase 0 gate (must pass before trusting later phases)

```bash
ros2 launch navsimu_bringup localization.launch.py map_save_dir:=runs/phase0
ros2 topic echo /navsimu/localization/status --once     # TRACKING
ros2 run tf2_ros tf2_echo map base_link                 # finite, updating
# teleoperate one loop out and back; call the save service:
ros2 service call /navsimu/localization/save_map std_srvs/srv/Trigger "{}"
# expect success: true and a non-empty runs/phase0/cuvslam_map/
rviz2 -d "$(ros2 pkg prefix navsimu_bringup)/share/navsimu_bringup/rviz/phase0.rviz"
```

Log the result in `failure.md`. A failing Phase 0 gate blocks mapper/planner validation; the
documented fallback is the Isaac ROS 4.5 RGB-D wrapper behind the same topics/TF, never a second
localization source.

### Mapping, navigation, and the full mission

```bash
ros2 launch navsimu_bringup mapping.launch.py           # /map at 2 Hz (transient-local)
ros2 launch navsimu_bringup navigation.launch.py        # Nav2 + twist_mux + collision monitor
# Run from an X session (DISPLAY set): simulations are non-headless per project policy
ros2 launch navsimu_bringup full_mission.launch.py headless:=false seed:=11 \
    run_dir:=runs/smoke-1 time_limit_s:=45.0 record_eval:=true
```

`full_mission.launch.py` starts sim, localization, mapping, navigation, exploration and (with
`record_eval:=true`) eval recording + `ground_truth_recorder`. Outputs under `run_dir`:
`map.pgm`, `map.yaml`, `cuvslam_map/`, `trajectory.csv`, `summary.json` (written atomically last),
and with recording: `ground_truth.csv`, `collisions.csv`.

### Evaluation and acceptance

```bash
ros2 run navsimu_eval evaluate runs/smoke-1 \
    --reference navsimu_ws/src/navsimu_eval/reference/warehouse.yaml --robot-radius 0.31
# writes runs/smoke-1/report.json; exit 0 only when every hard gate passes

python3 scripts/run_acceptance.py --seeds 11 22 33 --out-root runs
```

The reference map is `navsimu_ws/src/navsimu_eval/reference/warehouse.{pgm,yaml}` (unchanged
`clearpath_nav2_demos` `jazzy` `maps/warehouse.*`, pinned commit in `reference/README.md`; spawn
`(0, 0, 0)` is free with 1.31 m clearance). The robot stack never reads it.

## Safety chain and command types

Upstream Clearpath's platform `twist_mux` has `use_stamped: true`, so `/cmd_vel` and every
internal command topic use `geometry_msgs/TwistStamped` (see `docs/design.md` §3.3):

```text
Nav2 controller/behavior -> /navsimu/cmd_vel_nav ─┐
mission recovery         -> /navsimu/cmd_vel_recovery ─┤ twist_mux (recovery 10 / nav 1)
                                                       └-> /navsimu/cmd_vel_mux
                                                          -> nav2_collision_monitor -> /cmd_vel (robot)
```

Only `nav2_collision_monitor` publishes `/cmd_vel`. Nav2 velocity limits are 0.5 m/s and
0.8 rad/s; the collision monitor stops inside the ±0.45 m stop zone and slows inside ±0.65 m
using `/navsimu/scan`. `navigation.launch.py` starts Nav2 (`planner_server`, `controller_server`,
`behavior_server`, `bt_navigator`), `collision_monitor`, `twist_mux`, and
`lifecycle_manager_navigation`.

## Outputs and evaluator gates

Each run directory contains `map.pgm`/`map.yaml` (trinary PGM, `resolution: 0.05`,
`free_thresh: 0.25`, `occupied_thresh: 0.65`), `cuvslam_map/`, `trajectory.csv`
(`t_sim,x,y,yaw` of cuVSLAM `slam_pose`), `summary.json`, plus evaluation-only
`ground_truth.csv` and `collisions.csv` (created with headers at recorder startup; header-only
means zero contacts).

Evaluator gates (all must pass): `termination` (`FINISHED`), `maps_saved` (map files loadable,
non-empty `cuvslam_map/`, summary agrees), `collisions` (sum `n_contacts` == 0, file present),
`coverage` (>= 0.95 of reference free space reachable by the physical 0.31 m footprint radius from `(0,0)`),
`localization` (ATE RMSE <= 0.25 m).

## Non-headless Gazebo GUI (required for simulations)

**Project policy (2026-12-24): new Gazebo simulations run non-headless only.** The full stack is shown in a
real Gazebo GUI on the login-node X display (`:16.0` xrdp/VNC) via SSH X11 forwarding from the GPU node:

```bash
# from the login node X session (DISPLAY=:16.0)
scripts/cluster/run_gui_gpu.sh 11 88 900.0
```

This copies the SSH Xauthority cookie into `/tmp`, runs `full_mission.launch.py headless:=false` inside the
Ubuntu 24.04 Bubblewrap runtime on a chosen GPU, and opens the `Gazebo Sim` window on the current X display.
The SSH process must stay alive for X11 forwarding; closing it ends the GUI session. `scripts/run_acceptance.py`
now defaults to `headless:=false` and refuses to start without `DISPLAY`; `--headless` exists only as an
explicit legacy diagnostic escape hatch and is not used for acceptance.

### Acceptance execution (recovery rules, non-headless)

Run **one** seed at a time (never three concurrent seeds on the shared node). The GUI wrapper launches
`run_acceptance.py` over `ssh -Y` on the GPU node, runs the seeds sequentially in one process, evaluates and
renders each seed, and enforces the `map.png`/`replay.mp4` deliverables:

```bash
# from the login node X session (DISPLAY=:16.0)
SEEDS="11 22 33" RUN_TAG=accept-final TIME_LIMIT=1800 TIMEOUT_S=40000 \
  scripts/cluster/run_acceptance_gui.sh
```

The legacy `scripts/cluster/run_acceptance_gpu.pbs` batch path is headless and blocked by the default
non-headless policy (it will only work if `EXTRA_ARGS=--headless` is explicitly supplied for a diagnostic).

For a diagnostic seed with an MCAP sensor bag (evaluation-only), add `EXTRA_ARGS=--record-bag`; bags are
stored under `<run_dir>/bags/sensors` and are git-ignored. Long-bag replay A/B uses
`scripts/cluster/replay_phase0.py --skip-save-map --start-offset 54 --adapter-param KEY:=VALUE` (e.g.
`slam_planar_constraints:=true`), writes `error_timeseries.csv`, and parses adapter `vo_jumps`/`map_jumps`
and frame-drop counters into `stats.json`. The replay harness starts adapter/bag in their own process
groups so shutdown cannot orphan GPU nodes on the shared A100 node.

**Playback rate deviation (TEST-0071/0072):** rate 1.0 full-bag replay is invalid on the shared A100
node because the adapter sustains only ~4.2–5.0 frame-pairs/s wall vs 5.66 delivered by the recorded bag
(12–25% frame loss, tracking divergence). The matrix therefore uses common rate **0.5** (2.83 pairs/s,
zero-loss validation: 0.0105 m ATE over a 300 s prefix). The job
`scripts/cluster/run_replay_matrix_r05_gpu.pbs` runs full-bag baseline, planar-constraint, slam-sync,
no-async-SBA and no-motion-model candidates in two 3-worker waves (~14 h total; 3 CPUs, distinct GPUs),
plus diagnostic-only runs on a 5000 s recorded prefix (~950 s sim, 41/45 map jumps): `use_slam=false`
at rate 0.5 and baseline at rate 0.25 as the slower-playback latency control. Log the deviation in
`failure.md` and `CHANGELOG.md`.

## Run outputs and replay visualization

Every acceptance run directory contains:

- `map.pgm`, `map.yaml` — final trinary occupancy map.
- `map.png` — rendered final map with robot trajectory, start/final pose, goal viewpoints and metrics.
- `replay.mp4` — H.264 replay animation of the robot moving along its trajectory over the final map.
- `cuvslam_map/` — native cuVSLAM saved map.
- `trajectory.csv`, `summary.json`, `report.json`, `ground_truth.csv`, `collisions.csv`.

Render or re-render the map and replay for any run with:

```bash
pixi run python scripts/render_replay.py <run_dir> --out-dir <out_dir>
```

`scripts/run_acceptance.py` runs the renderer automatically after evaluation and marks a seed failed
if `map.png` or `replay.mp4` is missing. Final accepted outputs are copied to
`docs/acceptance/v0.1.0/`.

## Known limitations

- Static warehouse assumption (shelves/people do not move); live LiDAR still stops the robot.
- Rigid grid shift on cuVSLAM corrections (no submap re-rendering yet).
- Greedy one-step frontier planner with simple cleanup pass; no next-best-view tours.
- 1800 s simulated-time cap (`INCOMPLETE`), localization-loss recovery window 60 simulated s
  (`FAILED_SAFE`).
- No NaVILA/VLA or legged policy in the runtime loop; only the slow-planner / fast-controller split.
- Provisional robot model is the J100 fallback until the supplied robot repository arrives;
  the camera mount and overlay sensor rates were verified on this cluster's RoboStack runtime
  (TEST-0007).
- Cluster runtime is not native Ubuntu 24.04 on the login node: ROS 2 Jazzy/Gazebo/Nav2 come from
  the project-local RoboStack/pixi env and cuVSLAM runs in an Ubuntu 24.04 rootfs on PBS GPU jobs
  (documented in `failure.md`). Gazebo uses software rendering; expected throughput is well below
  real time and PBS GPU jobs are limited to 1 CPU by current node load.
- The cuVSLAM 17.0.1 wheel warns that the 525-series driver reports CUDA 12.0 while cuVSLAM asks
  for 12.6; GPU warm-up, tracking, and map saving complete normally (TEST-0008/0010).
- Runtime items still pending after TEST-0010: live Phase 0 gate with the adapter, mapper node,
  Nav2/safety-chain runtime behaviour, mission node, and the three acceptance runs.

## Release and tagging

Release tags use `v<major>.<minor>.<bugfix>`. Do **not** tag `v0.1.0` until all three warehouse
acceptance runs pass and are recorded in `failure.md`; then write `docs/acceptance-v0.1.0.md` and
tag the release commit. Bug-fix releases increment the third number only.
