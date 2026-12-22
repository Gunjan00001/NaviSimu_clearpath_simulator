# NaviSimu — Warehouse Exploration with Clearpath and cuVSLAM

A wheeled Clearpath robot starts at the centre of a simulated warehouse with no map, explores every reachable area using only its sensors, and stops with a finished 2D occupancy map and cuVSLAM visual map saved.

**Status (branch `build/foundation`):** foundation code and bring-up hardening are written for all three packages: pure mapper/frontier/mission/evaluator logic with **63 passing local unit/config tests** (`failure.md` TEST-0005), ROS node sources, Nav2/safety configs, launch files, a provisional J100 robot overlay (10 Hz 360° LiDAR, 100 Hz IMU, contact sensors), the aligned reference map from `clearpath_nav2_demos`, and the acceptance harness. **Runtime integration, the cuVSLAM Phase 0 gate, and warehouse acceptance runs have not been run yet.** They are blocked on an Ubuntu 24.04 + NVIDIA GPU host with ROS 2 Jazzy, Gazebo Harmonic and the cuVSLAM wheel (`failure.md` TEST-0001, TEST-0006). Do not treat any local test as runtime validation.

## Start here

1. **`rules.md`** — project boundaries, localization rule, architecture constraints, coding and release rules.
2. **`approach.md`** — the whole approach in plain language.
3. **`docs/design.md`** — agreed design: components, topics, algorithm, numbers, failure handling, and acceptance gates. §3.3 records the bring-up amendments verified against the pinned upstream sources (stamped command chain, sensor overlay, reference map).
4. **`docs/plan.md`** — the eight ordered implementation tasks with tests.
5. **`failure.md`** — permanent log of every test pass, failure, blocker, and retest.

## The approach in one paragraph

cuVSLAM says where the robot is and owns the map-to-robot coordinate chain. A custom mapper turns 2D LiDAR scans into a grid of free, blocked, and unknown cells. A custom frontier planner finds the edge between known and unknown space, scores reachable viewpoints by how much new area they could reveal minus travel cost and tightness, and sends the best one to Nav2. Nav2 drives there through a `twist_mux` and collision-monitor safety chain. When no reachable frontier remains after one cleanup pass, the mission saves both maps and stops. A separate offline evaluator compares the run with ground truth; the robot never sees ground truth.

## Runtime host versus authoring host

- **Runtime host (required for Tasks 1–8 runtime work):** native Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, NVIDIA GPU + CUDA, `cuvslam-cu12` or `cuvslam-cu13` wheel, Nav2. Nothing in this repository has been run there yet.
- **Authoring host (where the code and local tests were written):** no ROS 2, Gazebo, cuVSLAM, or GPU. Only pure-logic/config pytest checks and static checks run here; they are logged in `failure.md` with that host named.

## Local pure-logic checks (no ROS/Gazebo needed)

```bash
# Python 3.10+ with numpy, scipy, pyyaml, pytest (same packages as runtime)
python -m pytest -q                      # 63 tests: explorer core, bringup configs/overlay, evaluator metrics/recorder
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

## Setting up the Ubuntu 24.04 runtime host

Use a workspace path **without spaces** (upstream Clearpath's description launch builds a shell
command from the setup path).

```bash
# 1. System prerequisites (OS-level only): ROS 2 Jazzy, ros-jazzy-ros-gz, Nav2, twist_mux,
#    topic_tools, CUDA driver/toolkit for the GPU, then the PyCuVSLAM wheel matching the
#    host CUDA major version (installed from the pinned cuVSLAM release):
pip install "cuvslam-cu12[cuda]"        # or cuvslam-cu13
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
contact sensors on chassis + wheels), patches a repo-local copy of the warehouse world with the
`gz-sim-contact-system` plugin, starts `gz sim --seed <seed>` and spawns the robot. It then
bridges/relays the canonical topics: `/navsimu/camera/{rgb,depth,info}`, `/navsimu/imu`,
`/navsimu/scan`, `/navsimu/wheel_odom`. Teleoperate with `ros2 topic pub` on `/cmd_vel` using
`geometry_msgs/msg/TwistStamped` (or Gazebo's teleop GUI in non-headless mode).

Evaluation recording check (separate terminal, never part of `sim.launch.py`):

```bash
ros2 launch navsimu_bringup eval_recording.launch.py
ros2 topic echo /navsimu/ground_truth/pose --once       # robot base_link pose in world
# drive into a wall: ros2 topic echo /navsimu/contacts --once
```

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
ros2 launch navsimu_bringup full_mission.launch.py headless:=true seed:=11 \
    run_dir:=runs/smoke-1 time_limit_s:=45.0 record_eval:=true
```

`full_mission.launch.py` starts sim, localization, mapping, navigation, exploration and (with
`record_eval:=true`) eval recording + `ground_truth_recorder`. Outputs under `run_dir`:
`map.pgm`, `map.yaml`, `cuvslam_map/`, `trajectory.csv`, `summary.json` (written atomically last),
and with recording: `ground_truth.csv`, `collisions.csv`.

### Evaluation and acceptance

```bash
ros2 run navsimu_eval evaluate runs/smoke-1 \
    --reference navsimu_ws/src/navsimu_eval/reference/warehouse.yaml --robot-radius 0.35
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
`coverage` (>= 0.95 of reference free space reachable by a 0.35 m radius robot from `(0,0)`),
`localization` (ATE RMSE <= 0.25 m).

## Known limitations

- Static warehouse assumption (shelves/people do not move); live LiDAR still stops the robot.
- Rigid grid shift on cuVSLAM corrections (no submap re-rendering yet).
- Greedy one-step frontier planner with simple cleanup pass; no next-best-view tours.
- 1800 s simulated-time cap (`INCOMPLETE`), localization-loss recovery window 10 s
  (`FAILED_SAFE`).
- No NaVILA/VLA or legged policy in the runtime loop; only the slow-planner / fast-controller split.
- Provisional robot model is the J100 fallback until the supplied robot repository arrives;
  the camera mount and overlay sensor rates must be re-verified on the runtime host.
- Some runtime integration points (launch wiring, xacro overlay, contact sensor naming after
  fixed-joint lumping, Nav2 plugin parameters, topic names, seed flag, cuVSLAM API calls)
  are source-verified only and remain untested until TEST-0006 on the Ubuntu host.

## Release and tagging

Release tags use `v<major>.<minor>.<bugfix>`. Do **not** tag `v0.1.0` until all three warehouse
acceptance runs pass and are recorded in `failure.md`; then write `docs/acceptance-v0.1.0.md` and
tag the release commit. Bug-fix releases increment the third number only.
