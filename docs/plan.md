# Warehouse Exploration and Mapping Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A wheeled Clearpath robot starts at the centre of a Gazebo warehouse, explores all reachable space using cuVSLAM localization, a LiDAR occupancy map, and a custom frontier planner, and stops with both maps saved when no reachable frontier remains.

**Architecture:** cuVSLAM Multisensor (RGB-D + IMU) is the only localization source and owns `map → odom → base_link`. A custom log-odds occupancy mapper projects `/scan` into that map. A custom frontier utility planner and mission state machine choose goals, and Nav2 drives to them through a `twist_mux` and collision-monitor safety chain. Ground truth is isolated in an offline evaluator.

**Tech Stack:** ROS 2 Jazzy, Gazebo Harmonic, `clearpath_simulator` (`jazzy`), cuVSLAM Python API (Multisensor mode), Nav2 (`NavigateToPose`, collision monitor), `twist_mux`, Python 3.12, NumPy, SciPy, PyYAML, pytest.

**Spec:** `docs/design.md`

**Repository root:** all relative paths below are under this repository root (the folder containing `rules.md`), on the authoring machine or the Ubuntu runtime host.

## Global Constraints

- Runtime target: native Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, NVIDIA GPU. The robot stack runs with `use_sim_time:=true`; deadlines and timeouts use simulated time.
- Sensors: canonical `/navsimu/camera/rgb` (`rgb8`), `/navsimu/camera/depth` (`32FC1` metres, pixel-aligned), `/navsimu/camera/info`, `/navsimu/imu`, `/navsimu/scan` (360°, 10–15 Hz, range at least 12 m if available), `/navsimu/wheel_odom`.
- cuVSLAM is the only localization authority and the only publisher of `map → odom` and `odom → base_link`. No `slam_toolbox`, AMCL, or wheel-odometry pose authority.
- No robot-stack node subscribes to `/navsimu/ground_truth/pose` or `/navsimu/contacts`; only `navsimu_eval` does. No robot-stack node reads a reference map.
- No NaVILA/VLA or other learning model in the runtime loop. NaVILA contributes only the slow-planner/fast-controller split.
- Mapper values: 0.05 m cells, endpoint `+0.85`, free ray `−0.40`, clip `[−4.0, +4.0]`, occupied `>= +0.70`, free `<= −0.40`; shift when correction is at least 0.025 m or 0.5°; 0.10 m conservative 2×2 planning grid.
- Planner values: robot radius 0.35 m (replace from robot model), safety margin 0.15 m, preferred clearance 0.80 m, range 12 m, 0.5 m candidate lattice, at most 64 candidates per cluster, 72 rays at 5°, score `gain − 0.20·distance − 0.50·clearance_shortfall`, main cluster ≥ 3 cells and gain ≥ 0.5 m², cleanup cluster ≥ 1 cell and gain ≥ 0.1 m², blacklist radius 1.0 m, switch at ≥ 25% higher score for 2 consecutive cycles, replan 1 s, settle 1 s, goal timeout 120 s, simulated-time cap 1800 s.
- Safety chain: Nav2 → `/navsimu/cmd_vel_nav`; mission recovery → `/navsimu/cmd_vel_recovery`; `twist_mux` priorities 10/1 with 0.2 s/0.5 s timeouts → `/navsimu/cmd_vel_mux` (timed-out inputs are discarded and zero velocity is published when none is fresh); `nav2_collision_monitor` → `/cmd_vel` using Jazzy's real `source_timeout: 0.5` and `stop_pub_timeout`. Velocity limits 0.5 m/s and 0.8 rad/s.
- Allowed new dependencies: ROS 2 Jazzy packages, cuVSLAM/PyCuVSLAM, NumPy, SciPy, PyYAML, pytest. No other Python packages, web services, or model downloads.
- Build commands run from the repository root with `colcon build --base-paths navsimu_ws/src --symlink-install`; run `source navsimu_ws/install/setup.bash` in every shell (and rebuild after adding a package). `pytest` commands assume that setup file has been sourced.
- External repositories are imported through `navsimu.repos` and never edited. Own code lives only in `navsimu_ws/src/navsimu_bringup`, `navsimu_explorer`, and `navsimu_eval`.
- Git tags use `v<major>.<minor>.<bugfix>`; do not tag before Task 8 passes. First release is `v0.1.0`.
- Commit after every task.

## Review Focus

1. **Unsafe planning inflation:** a coarse cell containing mixed free/unknown space must never be treated as free, or the robot plans into unseen obstacles. Pinned in Task 3 (`test_coarsen_conservative`).
2. **Loop-closure shift applied twice or missed:** a correction at threshold must shift the grid once, small corrections must accumulate, and repeating the same transform must not shift again. Pinned in Task 3 (`test_correction_threshold_is_inclusive`, `test_correction_tracker_accumulates_and_shifts_once`, `test_apply_correction_translates_grid`).
3. **Localization flapping:** one valid pose after `LOST` must not resume driving; `TRACKING` requires 0.5 s of continuous healthy poses. Pinned in Task 2 (`test_gap_marks_lost_and_requires_recovery_window`).
4. **Evaluator false pass:** missing maps, summary, contacts, or ground truth must fail gates, never count as zero collisions or perfect coverage. Pinned in Task 7 (`test_missing_or_truncated_inputs_fail_gates`).
5. **Blacklist or cleanup loop:** a blacklisted viewpoint must not be returned, and a fully known room or unreachable frontier must produce no goal. Pinned in Task 5 (`test_blacklist_removes_viewpoint`, `test_closed_known_room_has_no_goal_in_either_phase`, `test_unreachable_frontier_is_ignored`).

---

### Task 1: Simulation bring-up with the canonical sensor contract

**Files:**
- Create: `.gitignore`, `navsimu.repos`
- Create: `navsimu_ws/src/navsimu_bringup/package.xml`, `CMakeLists.txt`
- Create: `navsimu_ws/src/navsimu_bringup/config/robot.yaml`, `config/bringup.yaml`
- Create: `navsimu_ws/src/navsimu_bringup/launch/sim.launch.py`, `launch/eval_recording.launch.py`
- Create: `navsimu_ws/src/navsimu_bringup/scripts/check_contract.py`

**Interfaces:**
- Consumes: upstream `clearpath_simulator` `jazzy` and, when supplied, the provided robot/environment repositories.
- Produces: launch arguments `world` (default `warehouse`), `headless`, `seed` (nonzero integer passed to Gazebo), `x`, `y`, `yaw`; canonical sensor topics; robot input `/cmd_vel`.
- Produces (evaluation launch only): `/navsimu/ground_truth/pose` (`geometry_msgs/PoseStamped`, world pose) and `/navsimu/contacts` (`ros_gz_interfaces/msg/Contacts`).

- [ ] **Step 1: Initialize the repository and pin external dependencies**

Create `.gitignore` with `build/`, `install/`, `log/`, `runs/`, `__pycache__/`, `*.pyc`, `navsimu_ws/src/external/`. Run `git init`.

Write `navsimu.repos` using `vcs` format with one entry per external repository: `clearpath_simulator` (`https://github.com/clearpathrobotics/clearpath_simulator.git`, `jazzy`), the dependencies listed in its `dependencies.repos` if rosdep cannot supply them, plus the supplied robot/environment/map repositories when provided. Import them into `navsimu_ws/src/external/`. Record each resolved commit with `vcs export --exact navsimu_ws/src/external > navsimu.lock.repos`.

Run:
```bash
rosdep install --from-paths navsimu_ws/src --ignore-src -r -y
colcon build --base-paths navsimu_ws/src --symlink-install
source navsimu_ws/install/setup.bash
```
Expected: build succeeds; `navsimu.lock.repos` exists and contains exact commit SHAs.

- [ ] **Step 2: Create the bring-up package and robot configuration**

Copy the Clearpath robot config from the supplied robot repo into `config/robot.yaml`. If the supplied repo has not arrived, start from `clearpath_config/sample/j100/j100_sample.yaml` (or the matching simulator-supported Clearpath platform) and keep that choice documented in `config/robot.yaml` comments.

Configure: empty ROS namespace; one front RGB-D camera; one 360° 2D LiDAR; IMU enabled; wheel odometry enabled; spawn at the warehouse centre. Put the spawn centre in `config/bringup.yaml` as `spawn: {x: 0.0, y: 0.0, yaw: 0.0}` and replace `(0,0)` once the supplied map establishes the centre. `sim.launch.py` uses these values as defaults for `x`, `y`, `yaw`.

`sim.launch.py` includes `clearpath_gz`'s launch, the clock bridge, and a `ros_gz_bridge`/remap layer that publishes the canonical sensor topics. The robot's command input is `/cmd_vel`. When the simulator generates a different depth encoding, add a small converter or bridge configuration so `/navsimu/camera/depth` is `32FC1` metres. Do not add cuVSLAM, Nav2, or exploration nodes here.

`eval_recording.launch.py` bridges only the Gazebo robot pose and contact topics to `/navsimu/ground_truth/pose` and `/navsimu/contacts`. It is never included by `sim.launch.py`. The contact sensor is attached to the robot chassis through a bring-up overlay (never by editing an external repo); the pose comes from Gazebo's world pose stream, relayed at the robot model frame. The ground-truth pose must be the robot's `base_link` pose in world coordinates, because `ground_truth_recorder` converts it to the start frame later.

- [ ] **Step 3: Write the contract checker**

Create `scripts/check_contract.py` (rclpy node, timeout parameter default 60 s). It waits for one message on each canonical topic, and asserts:
- `/clock` advances;
- RGB encoding is `rgb8`, depth encoding is `32FC1`, `camera_info.k[0] > 0`;
- `/navsimu/imu` has finite angular velocity/acceleration fields;
- `/navsimu/scan` spans at least 350° and has finite `range_max >= 5.0`;
- `/navsimu/wheel_odom` is present.

It prints one `PASS <topic>` line per check and exits 0 only when all pass; otherwise prints `FAIL <check>` and exits 1.

- [ ] **Step 4: Run the bring-up check**

Run:
```bash
ros2 launch navsimu_bringup sim.launch.py headless:=true seed:=11
# second terminal
python3 navsimu_ws/src/navsimu_bringup/scripts/check_contract.py
```
Expected: all `PASS` lines, exit code 0. Publish a short forward twist on `/cmd_vel` for 1 s and confirm `/navsimu/wheel_odom` and `/navsimu/scan` change. Record the exact sensor topic names and Gazebo seed flag behavior in `config/bringup.yaml` comments.

Then launch `eval_recording.launch.py` alongside the sim (not as part of `sim.launch.py`) and confirm `/navsimu/ground_truth/pose` matches the spawn pose and updates. Briefly drive the robot into a wall and confirm `/navsimu/contacts` publishes at least one message. Stop all processes cleanly.

- [ ] **Step 5: Commit**

```bash
git add .gitignore navsimu.repos navsimu.lock.repos navsimu_ws/src/navsimu_bringup
git commit -m "feat: bring up warehouse simulation and canonical sensor topics"
```

---

### Task 2: cuVSLAM Multisensor adapter and localization health

**Files:**
- Create: `navsimu_ws/src/navsimu_explorer/package.xml`, `setup.py`, `setup.cfg`
- Create: `navsimu_ws/src/navsimu_explorer/navsimu_explorer/__init__.py`, `localization_core.py`, `cuvslam_adapter.py`
- Create: `navsimu_ws/src/navsimu_explorer/test/test_localization_core.py`
- Create: `navsimu_ws/src/navsimu_bringup/launch/localization.launch.py`, `config/cuvslam.yaml`, `rviz/phase0.rviz`

**Interfaces:**
- Consumes: canonical RGB, depth, camera info, IMU topics; static TF `base_link → camera_optical_frame` and `base_link → imu_link`.
- Produces: `LocalizationHealth(lost_after_s=0.5, recover_after_s=0.5)` with `mark_pose(stamp_s: float) -> None` and `update(now_s: float) -> str` returning `"INITIALIZING"`, `"TRACKING"`, or `"LOST"`.
- Produces: `depth_m_to_mm(depth_m: np.ndarray) -> np.ndarray` (`uint16`, NaN/non-positive → 0, `rint(m × 1000)`, clipped to `[0, 65535]`).
- Produces per spec: TF `map → odom → base_link`, `/navsimu/localization/status`, `/navsimu/localization/slam_pose`, `/navsimu/localization/vo_pose`, service `/navsimu/localization/save_map` (`std_srvs/Trigger`) saving to `<map_save_dir>/cuvslam_map`.

- [ ] **Step 1: Write the failing localization tests**

Create `test/test_localization_core.py`:
```python
import numpy as np
from navsimu_explorer.localization_core import LocalizationHealth, depth_m_to_mm


def test_first_tracking_requires_continuous_window():
    h = LocalizationHealth(lost_after_s=0.5, recover_after_s=0.5)
    assert h.update(0.0) == "INITIALIZING"
    h.mark_pose(1.0)
    assert h.update(1.0) == "LOST"          # first pose starts recovery window
    h.mark_pose(1.4)
    h.mark_pose(1.5)
    assert h.update(1.5) == "TRACKING"


def test_gap_marks_lost_and_requires_recovery_window():
    h = LocalizationHealth(lost_after_s=0.5, recover_after_s=0.5)
    h.mark_pose(0.0)
    h.mark_pose(0.6)
    assert h.update(0.6) == "TRACKING"
    h.mark_pose(1.4)
    assert h.update(1.4) == "LOST"          # 0.8 s gap > 0.5 s
    h.mark_pose(1.5)
    assert h.update(1.5) == "LOST"          # one pose is not recovery
    h.mark_pose(2.0)
    assert h.update(2.0) == "TRACKING"


def test_depth_conversion():
    src = np.array([np.nan, -1.0, 0.0, 1.2346, 70.0], dtype=np.float32)
    got = depth_m_to_mm(src)
    assert got.dtype == np.uint16
    np.testing.assert_array_equal(got, np.array([0, 0, 0, 1235, 65535], dtype=np.uint16))
```

- [ ] **Step 2: Run tests to verify failure**

Run: `pytest navsimu_ws/src/navsimu_explorer/test/test_localization_core.py -v`
Expected: import failure because `localization_core` does not exist.

- [ ] **Step 3: Implement `localization_core.py`**

Implement `LocalizationHealth` with a continuous-tracking timer: a valid pose extends tracking only when its stamp is newer than the last accepted stamp by at most `lost_after_s`; any gap longer than `lost_after_s` clears the timer and marks `LOST`; status becomes `TRACKING` only after valid poses have been continuous for `recover_after_s`. `update(now)` also marks `LOST` when `now - last_pose_stamp > lost_after_s`. Duplicate or out-of-order pose stamps are ignored.

Implement `depth_m_to_mm` as specified.

- [ ] **Step 4: Implement the cuVSLAM adapter node**

Create `cuvslam_adapter.py` using the native Python `cuvslam` API. Follow `examples/multisensor/README.md` in the pinned cuVSLAM repo for tracker construction in `OdometryWithSlam` + `Multisensor` mode with one RGB-D camera and one IMU. Use `cuvslam` rig calibration from TF (`base_link`, `camera_optical_frame`, `imu_link`, consistent with REP-103 optical axes) and pinhole intrinsics from `/navsimu/camera/info`.

Behaviour:
- Buffer IMU samples; before each RGB-D pair, feed IMU samples older than the image stamp in non-decreasing timestamp order. Drop frames with duplicate or decreasing stamps. Convert `32FC1` metres to `uint16` millimetres and set `depth_scale_factor=1000.0`.
- Publish `odom → base_link` from cuVSLAM odometry and `map → odom` as `T_map_base @ inverse(T_odom_base)` from the SLAM-corrected pose. Publish `slam_pose` (`map`) and `vo_pose` (`odom`). Do not publish TF from any other node.
- Feed `LocalizationHealth` on every valid pose and on a 20 Hz timer using the node's simulated clock. Publish its status string on `/navsimu/localization/status`.
- If the tracker returns no pose, do not copy the previous pose. Let health decay to `LOST`.
- Configure the SLAM map budget so a 30-minute run does not prune keyframes (at least 10,000 poses, or cuVSLAM's on-disk map mode). Initialize the map with identity at the robot's start pose.
- `save_map` callback creates `<map_save_dir>/cuvslam_map`, calls the cuVSLAM native save-map API, and returns success only on a real save. `map_save_dir` is a required node parameter.

`config/cuvslam.yaml` records topics, frame names, depth scale, and save directory parameter. `localization.launch.py` starts the adapter with `use_sim_time:=true`.

**Phase 0 gate:** if direct Multisensor integration cannot pass Step 5, stop and report the blocker. The documented fallback is Isaac ROS Visual SLAM 4.5 in RGB-D mode behind the same topics/TF; do not continue to Task 3 on an unvalidated localizer.

- [ ] **Step 5: Verify Phase 0 gate**

Install the cuVSLAM wheel matching the host CUDA major version (`cu12` or `cu13`) from the pinned cuVSLAM release, then confirm `python3 -c "import cuvslam"` succeeds in the runtime environment. Run:
```bash
colcon build --base-paths navsimu_ws/src --symlink-install --packages-select navsimu_explorer
source navsimu_ws/install/setup.bash
pytest navsimu_ws/src/navsimu_explorer/test/test_localization_core.py -v   # 3 passed
ros2 launch navsimu_bringup sim.launch.py headless:=true seed:=11
ros2 launch navsimu_bringup localization.launch.py
ros2 topic echo /navsimu/localization/status --once                        # data: TRACKING
ros2 run tf2_ros tf2_echo map base_link                                    # finite, updating
```
Teleoperate one loop out and back along an aisle; status must remain `TRACKING` for at least 90% of samples and return after any dropout. Call `ros2 service call /navsimu/localization/save_map std_srvs/srv/Trigger "{}"`; expect `success: true` and a non-empty `cuvslam_map/` folder. View `/navsimu/localization/slam_pose` and the map in `rviz/phase0.rviz`. Record the result, including any tracking dropouts, in the task commit message.

- [ ] **Step 6: Commit**

```bash
git add navsimu_ws/src/navsimu_explorer navsimu_ws/src/navsimu_bringup/launch/localization.launch.py navsimu_ws/src/navsimu_bringup/config/cuvslam.yaml navsimu_ws/src/navsimu_bringup/rviz/phase0.rviz
git commit -m "feat: add cuVSLAM multisensor adapter and localization health"
```

---

### Task 3: Occupancy mapper core, correction handling, and ROS node

**Files:**
- Create: `navsimu_ws/src/navsimu_explorer/navsimu_explorer/mapper_core.py`, `occupancy_mapper.py`
- Create: `navsimu_ws/src/navsimu_explorer/test/test_mapper_core.py`
- Create: `navsimu_ws/src/navsimu_bringup/launch/mapping.launch.py`, `config/mapper.yaml`

**Interfaces:**
- Produces constants `UNKNOWN = -1`, `FREE = 0`, `OCCUPIED = 100`.
- Produces `MapperParams` dataclass with the spec defaults; `LogOddsGrid(params: MapperParams, origin_xy: tuple[float, float], size_px: tuple[int, int])` where `size_px = (rows, cols)` and world cell `(row, col)` has centre `(origin_x + (col + 0.5) * resolution_m, origin_y + (row + 0.5) * resolution_m)`.
- `LogOddsGrid.ensure_world_bounds(min_xy: tuple[float, float], max_xy: tuple[float, float]) -> None`: grows rows/columns only, preserving existing cell values and world coordinates.
- `LogOddsGrid.integrate_scan(origin_xy, yaw, ranges, angle_min, angle_increment, range_min, range_max) -> None`.
- `LogOddsGrid.apply_correction(dx_m: float, dy_m: float, dyaw_rad: float) -> None`: rigid shift of the grid by `p' = R(dyaw) p + [dx, dy]` in map coordinates, resampling log-odds (bilinear) and preserving unknown as neutral.
- `LogOddsGrid.occupancy() -> np.ndarray` (`int8`, values `UNKNOWN/FREE/OCCUPIED`).
- `correction_exceeds(dx_m, dy_m, dyaw_rad, translation_threshold_m=0.025, yaw_threshold_rad=radians(0.5)) -> bool`: inclusive `>=` on either magnitude.
- `CorrectionTracker(translation_threshold_m=0.025, yaw_threshold_rad=radians(0.5))` with `update(current_xyyaw: tuple[float, float, float]) -> tuple[float, float, float] | None`: first call records the baseline and returns `None`; later calls compute the planar relative delta `current ∘ inverse(applied)` in the map frame, return it and advance the baseline only when `correction_exceeds(delta)`, otherwise return `None` without moving the baseline.
- `coarsen_occupancy(occ: np.ndarray, factor: int = 2) -> np.ndarray`: any occupied → occupied; else all free → free; else unknown. Pads only the high end when dimensions are not multiples of `factor` with unknown cells.
- ROS node `occupancy_mapper` subscribes `/navsimu/scan`, looks up `map → laser_frame` at the scan stamp, grows the grid by `sensor_range + 2 m`, inserts the scan, detects `map → odom` changes, and publishes `/map` at 2 Hz with transient-local QoS and `frame_id: map`.

- [ ] **Step 1: Write failing mapper tests**

Create `test/test_mapper_core.py` with `import math`, `import numpy as np`, `import pytest`, the core imports, and these tests (each test constructs `LogOddsGrid(MapperParams(), origin_xy=(0, 0), size_px=(rows, cols))`):

```python
def test_integrate_scan_marks_free_and_occupied():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (50, 50))
    g.integrate_scan((1.275, 1.275), 0.0, [1.0], 0.0, 0.0, 0.05, 5.0)
    occ = g.occupancy()
    assert occ[25, 25] == FREE and occ[25, 30] == FREE
    assert occ[25, 45] == OCCUPIED and occ[25, 46] == UNKNOWN


def test_out_of_range_beam_clears_only_within_range():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (5, 200))
    g.integrate_scan((0.025, 0.025), 0.0, [20.0], 0.0, 0.0, 0.05, 5.0)
    occ = g.occupancy()
    assert occ[0, 50] == FREE and occ[0, 150] == UNKNOWN
    assert not np.any(occ == OCCUPIED)


def test_coarsen_conservative():
    fine = np.array([[FREE, FREE, FREE, UNKNOWN],
                     [FREE, FREE, FREE, UNKNOWN],
                     [OCCUPIED, FREE, UNKNOWN, UNKNOWN],
                     [FREE, FREE, UNKNOWN, UNKNOWN]], dtype=np.int8)
    np.testing.assert_array_equal(
        coarsen_occupancy(fine, 2),
        np.array([[FREE, UNKNOWN], [OCCUPIED, UNKNOWN]], dtype=np.int8),
    )


def test_correction_threshold_is_inclusive():
    assert correction_exceeds(0.024, 0.0, 0.0) is False
    assert correction_exceeds(0.025, 0.0, 0.0) is True
    assert correction_exceeds(0.0, 0.0, math.radians(0.49)) is False
    assert correction_exceeds(0.0, 0.0, math.radians(0.50)) is True


def test_correction_tracker_accumulates_and_shifts_once():
    t = CorrectionTracker()
    assert t.update((0.0, 0.0, 0.0)) is None
    assert t.update((0.02, 0.0, 0.0)) is None       # below half-cell threshold
    delta = t.update((0.03, 0.0, 0.0))              # accumulated 0.03 m
    assert delta == pytest.approx((0.03, 0.0, 0.0), abs=1e-9)
    assert t.update((0.03, 0.0, 0.0)) is None       # same transform does not shift twice


def test_apply_correction_translates_grid():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (50, 50))
    g.integrate_scan((1.275, 0.525), 0.0, [1.0], 0.0, 0.0, 0.05, 5.0)
    assert g.occupancy()[10, 45] == OCCUPIED
    g.apply_correction(0.20, 0.05, 0.0)
    assert g.occupancy()[11, 49] == OCCUPIED
    assert g.occupancy()[10, 45] != OCCUPIED


def test_grow_preserves_cells_and_origin():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (20, 20))
    g.integrate_scan((0.275, 0.275), 0.0, [0.5], 0.0, 0.0, 0.05, 5.0)
    old_origin = g.origin_xy
    before = g.occupancy().copy()
    g.ensure_world_bounds((-1.0, -1.0), (2.0, 2.0))
    assert g.origin_xy[0] <= -1.0 and g.origin_xy[1] <= -1.0
    for r, c in zip(*np.where(before == OCCUPIED)):
        x = old_origin[0] + (c + 0.5) * 0.05
        y = old_origin[1] + (r + 0.5) * 0.05
        nr, nc = g.world_to_cell(x, y)
        assert g.occupancy()[nr, nc] == OCCUPIED


def test_zero_correction_leaves_grid_unchanged():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (50, 50))
    g.integrate_scan((1.275, 0.575), 0.0, [1.0], 0.0, 0.0, 0.05, 5.0)
    before = g.occupancy().copy()
    g.apply_correction(0.0, 0.0, 0.0)
    np.testing.assert_array_equal(g.occupancy(), before)
```

- [ ] **Step 2: Run tests to verify failure**

Run: `pytest navsimu_ws/src/navsimu_explorer/test/test_mapper_core.py -v`
Expected: import failure for `mapper_core`.

- [ ] **Step 3: Implement `mapper_core.py`**

Implement ray traversal per beam using DDA/Amanatides-Woo or exact grid traversal. Handle `range_min`, `range_max`, non-finite ranges, and beams beyond `range_max` as specified. Update cells in batch per scan (accumulate evidence per cell, then apply once) so a beam does not double-count the origin or endpoint. `apply_correction` transforms cell centres using `scipy.ndimage.affine_transform` or an equivalent inverse mapping; unknown (log-odds 0) remains 0. Make `correction_exceeds` inclusive.

- [ ] **Step 4: Run mapper unit tests**

Run: `pytest navsimu_ws/src/navsimu_explorer/test/test_mapper_core.py -v`
Expected: all tests pass.

- [ ] **Step 5: Implement the ROS mapper node and launch file**

`occupancy_mapper.py`:
- Parameters: `scan_topic=/navsimu/scan`, `map_topic=/map`, `map_frame=map`, `odom_frame=odom`, `base_frame=base_link`, plus `MapperParams` values and `publish_period_s=0.5`, `sensor_range_m=12.0`, `initial_half_extent_m=30.0`.
- Start with a grid centred on the robot's initial `map` position (look up `map → base_link` once; if unavailable, wait in a timer; do not use identity blindly after the robot has moved).
- On each scan: look up `map → scan.header.frame_id` at `scan.header.stamp`; if TF is unavailable or older/newer than the scan by more than 0.1 s, skip the scan and log a throttled warning. Never extrapolate TF for mapping.
- Create one `CorrectionTracker` at startup. On every scan look up `T_current = map → odom` at the scan stamp, reduce it to planar `(x, y, yaw)` in `map`, and call `delta = tracker.update((x, y, yaw))`. If `delta` is not `None`, call `apply_correction(dx, dy, dyaw)`. The tracker owns baseline/accumulation, so small corrections accumulate and one correction shifts the grid exactly once.
- Publish `nav_msgs/OccupancyGrid` with `info.origin.position = grid.origin_xy`, `info.resolution`, `info.width`, `info.height`, data = `occupancy().ravel()` in row-major order, `header.stamp = now()` and `frame_id = map`, at 2 Hz with `QoSProfile(depth=1, durability=TRANSIENT_LOCAL, reliability=RELIABLE)`.

`mapping.launch.py` starts the node with `use_sim_time:=true` and `config/mapper.yaml`.

- [ ] **Step 6: Verify mapping in simulation**

Launch sim, localization, and mapping. Run `ros2 topic echo /map --once --field info` and record width/height. Teleoperate 3–5 m. Confirm width/height grow, occupied cells appear at shelf/wall edges in RViz, free space is cleared, and `/map` publishes at 2 Hz. Confirm the grid does not shift when the robot is stationary. Commit only after the RViz check.

- [ ] **Step 7: Commit**

```bash
git add navsimu_ws/src/navsimu_explorer/navsimu_explorer/mapper_core.py navsimu_ws/src/navsimu_explorer/navsimu_explorer/occupancy_mapper.py navsimu_ws/src/navsimu_explorer/test/test_mapper_core.py navsimu_ws/src/navsimu_bringup/launch/mapping.launch.py navsimu_ws/src/navsimu_bringup/config/mapper.yaml
git commit -m "feat: add cuVSLAM-aligned occupancy mapper"
```

---

### Task 4: Nav2 and the command safety chain

**Files:**
- Create: `navsimu_ws/src/navsimu_bringup/config/nav2_params.yaml`, `config/twist_mux.yaml`, `config/collision_monitor.yaml`
- Create: `navsimu_ws/src/navsimu_bringup/launch/navigation.launch.py`
- Create: `navsimu_ws/src/navsimu_bringup/test/test_safety_config.py`

**Interfaces:**
- Consumes: `/map`, TF `map → odom → base_link`, `/navsimu/scan`.
- Produces: `/navigate_to_pose` action; robot `/cmd_vel`; `/navsimu/cmd_vel_nav`, `/navsimu/cmd_vel_recovery`, `/navsimu/cmd_vel_mux`.
- `navigation.launch.py` starts Nav2 (`planner_server`, `controller_server`, `behavior_server`, `bt_navigator`, `smoother_server` if needed by the stock BT, `lifecycle_manager`), `twist_mux`, and `nav2_collision_monitor`. It does not start a localization node.

- [ ] **Step 1: Write failing config tests**

Create `test/test_safety_config.py` using PyYAML:
```python
def test_nav2_uses_our_map_and_indirect_cmd_vel():
    p = yaml.safe_load(CONFIG / "nav2_params.yaml")
    assert p["global_costmap"]["global_costmap"]["ros__parameters"]["global_frame"] == "map"
    assert p["global_costmap"]["global_costmap"]["ros__parameters"]["robot_base_frame"] == "base_link"
    assert p["global_costmap"]["global_costmap"]["ros__parameters"]["track_unknown_space"] is True
    assert p["planner_server"]["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"] is False
    follow = p["controller_server"]["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["plugin"] == "dwb_core::DWBLocalPlanner"
    assert follow["max_vel_x"] == 0.5 and follow["max_vel_theta"] == 0.8


def test_twist_mux_priorities_and_collision_monitor_chain():
    t = yaml.safe_load(CONFIG / "twist_mux.yaml")["twist_mux"]["ros__parameters"]
    assert t["topics"]["recovery"]["priority"] == 10 and t["topics"]["recovery"]["timeout"] == 0.2
    assert t["topics"]["navigation"]["priority"] == 1 and t["topics"]["navigation"]["timeout"] == 0.5
    assert t["topics"]["recovery"]["topic"] == "/navsimu/cmd_vel_recovery"
    assert t["topics"]["navigation"]["topic"] == "/navsimu/cmd_vel_nav"
    assert t["topics"]["recovery"]["topic"] is not None
    c = yaml.safe_load(CONFIG / "collision_monitor.yaml")["collision_monitor"]["ros__parameters"]
    assert c["cmd_vel_in_topic"] == "/navsimu/cmd_vel_mux"
    assert c["cmd_vel_out_topic"] == "/cmd_vel"
    assert c["source_timeout"] == 0.5
    assert c["base_frame_id"] == "base_link"
    assert c["scan"]["type"] == "scan" and c["scan"]["topic"] == "/navsimu/scan"
```
Also assert in the test that the collision monitor's `base_frame_id` is `base_link`, its stop polygon vertices span at least the robot footprint half-extents plus 0.10 m, and `navigation.launch.py` remaps `twist_mux` `cmd_vel_out` to `/navsimu/cmd_vel_mux` and Nav2 controller `cmd_vel` to `/navsimu/cmd_vel_nav`.

- [ ] **Step 2: Run tests to verify failure**

Run: `pytest navsimu_ws/src/navsimu_bringup/test/test_safety_config.py -v`
Expected: failure because config files do not exist.

- [ ] **Step 3: Write configs and launch file**

Start `nav2_params.yaml` from the stock Jazzy `nav2_bringup` parameters and change:
- Global costmap: `global_frame: map`, `robot_base_frame: base_link`, `rolling_window: false`, `track_unknown_space: true`, static layer from `/map` (`map_topic: /map`, `subscribe_to_updates: false`, `trinary_costmap: true`), inflation layer; no obstacle layer from live scan in global costmap; `resolution: 0.05`.
- Local costmap: `rolling_window: true`, `width: 6.0`, `height: 6.0`, `resolution: 0.05`, `robot_base_frame: base_link`, obstacle layer from `/navsimu/scan` (`data_type: LaserScan`, `clearing: true`, `marking: true`), inflation layer.
- Planner: Smac 2D (`allow_unknown: false`, `max_planning_time: 2.0`); controller: DWB (`dwb_core::DWBLocalPlanner`) from the stock Jazzy DWB parameters, with `max_vel_x: 0.5`, `max_vel_theta: 0.8`, `min_vel_x: 0.0`, `max_speed_xy: 0.5`, `acc_lim_x: 0.5`, `decel_lim_x: -0.5`, critics `RotateToGoal`, `Oscillation`, `BaseObstacle`, `GoalAlign`, `PathAlign`, `PathDist`, `GoalDist`. Use the stock `navigate_to_pose_w_replanning_and_recovery` BT; keep behavior server recoveries (spin/backup/wait). Set progress checker and goal checker to values that can finish a 0.5 m/s goal within 120 s.
- Set the robot footprint polygon from the actual robot model (replace the baseline radius 0.35 m if different). Use `base_link` as robot base.

`twist_mux.yaml`: input `recovery` = `/navsimu/cmd_vel_recovery` priority 10 timeout 0.2; input `navigation` = `/navsimu/cmd_vel_nav` priority 1 timeout 0.5; `use_sim_time: true`. Jazzy `twist_mux` discards timed-out inputs and publishes zero when neither input is fresh. Launch remaps its `cmd_vel_out` to `/navsimu/cmd_vel_mux`.

`collision_monitor.yaml`: in `/navsimu/cmd_vel_mux`, out `/cmd_vel`, `base_frame_id: base_link`, `source_timeout: 0.5`, `stop_pub_timeout: 0.0`, observation source `scan` (`type: scan`, `topic: /navsimu/scan`, `min_height: 0.15`, `max_height: 2.0`), one `stop` polygon spanning the footprint plus 0.10 m margin, one `slowdown` polygon larger than stop (`type: polygon`, `action_type: stop`/`slowdown`, `points` in metres around `base_link`, `visualize: true`, `enabled: true`). Start with `stop` half-length = footprint half-length + 0.10 m, half-width = footprint half-width + 0.10 m; verify the convention against the Jazzy collision monitor docs before running.

`navigation.launch.py`: remap Nav2 controller `cmd_vel` to `/navsimu/cmd_vel_nav`; ensure only the collision monitor publishes `/cmd_vel`. All nodes get `use_sim_time:=true`. Register `test/test_safety_config.py` with `ament_cmake_pytest` in `navsimu_bringup/CMakeLists.txt` so `colcon test` runs it.

- [ ] **Step 4: Run config tests**

Run: `pytest navsimu_ws/src/navsimu_bringup/test/test_safety_config.py -v`
Expected: all pass.

- [ ] **Step 5: Verify navigation and the safety chain in simulation**

Launch sim, localization, mapping, and navigation headless (or GUI). Teleoperate a small loop to seed the map, then send a goal in known free space 1.5 m ahead:
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.5, y: 0.0}, orientation: {w: 1.0}}}}"
```
Expected: goal succeeds in simulation, `/cmd_vel` becomes nonzero, and `/navsimu/localization/slam_pose` moves. Test the recovery priority by publishing a constant twist on `/navsimu/cmd_vel_recovery`; confirm `/cmd_vel` outputs the recovery rotation instead of navigation. Test collision-monitor timeout by stopping all publishers; confirm `/cmd_vel` becomes zero within 0.5 s sim. Confirm no TF is published by Nav2 (only the adapter publishes `map → odom → base_link`).

- [ ] **Step 6: Commit**

```bash
git add navsimu_ws/src/navsimu_bringup/config/nav2_params.yaml navsimu_ws/src/navsimu_bringup/config/twist_mux.yaml navsimu_ws/src/navsimu_bringup/config/collision_monitor.yaml navsimu_ws/src/navsimu_bringup/launch/navigation.launch.py navsimu_ws/src/navsimu_bringup/test/test_safety_config.py
git commit -m "feat: add Nav2 and gated command safety chain"
```

---

### Task 5: Frontier planner core

**Files:**
- Create: `navsimu_ws/src/navsimu_explorer/navsimu_explorer/frontier_core.py`
- Create: `navsimu_ws/src/navsimu_explorer/test/test_frontier_core.py`

**Interfaces:**
- `PlannerParams` dataclass with all spec planner defaults; computed property `min_clearance_m = robot_radius_m + safety_margin_m`.
- `PlanningGrid(occupancy: np.ndarray, resolution_m: float, origin_xy: tuple[float, float])` with `world_to_cell(x, y) -> tuple[int, int]` and `cell_to_world(row, col) -> tuple[float, float]` (cell centre).
- `build_planning_grid(fine_occupancy: np.ndarray, fine_origin_xy: tuple[float, float], fine_resolution_m: float, factor: int = 2) -> PlanningGrid`.
- `compute_clearance(grid: PlanningGrid) -> np.ndarray`, `passable_mask(grid, clearance, min_clearance_m) -> np.ndarray`, `detect_frontiers(grid) -> list[FrontierCluster]`, `shortest_paths(grid, passable, start_xy) -> np.ndarray`.
- Dataclasses: `FrontierCluster(id: int, cells: tuple[tuple[int, int], ...], centroid_xy: tuple[float, float])`; `Viewpoint(row, col, x, y, yaw, path_distance_m, clearance_m, gain_m2, score)`; `GoalDecision(viewpoint: Viewpoint, cluster: FrontierCluster, cleanup: bool)`.
- `score_viewpoint(gain_m2, path_distance_m, clearance_m, params) -> float`.
- `gain_threshold(params, cleanup: bool) -> float`: `cleanup_min_gain_m2` when cleanup else `main_min_gain_m2`.
- `min_cluster_cells(params, cleanup: bool) -> int`: cleanup cluster minimum when cleanup else main minimum.
- `information_gain_m2(grid, row, col, params) -> float`.
- `generate_viewpoints(cluster, grid, passable, clearance, distances, params, blacklist) -> list[Viewpoint]`.
- `choose_goal(grid, robot_xy, params, blacklist=(), *, cleanup=False) -> GoalDecision | None`.

- [ ] **Step 1: Write failing planner tests**

Create `test/test_frontier_core.py` with `import math`, `import numpy as np`, `import pytest`, and the imported core names. Build deterministic `PlanningGrid`s directly at 0.1 m resolution. The whole test file must contain these tests with concrete fixtures (no ellipses):

```python
def _open_room():
    occ = np.full((31, 31), UNKNOWN, dtype=np.int8)
    occ[5:26, 5:26] = FREE              # 2.1 m x 2.1 m known free room
    return PlanningGrid(occ, 0.1, (0.0, 0.0))


def test_open_room_finds_goal():
    goal = choose_goal(_open_room(), (1.55, 1.55), PlannerParams())
    assert goal is not None and goal.cleanup is False
    assert goal.viewpoint.gain_m2 >= 0.5
    assert math.isfinite(goal.viewpoint.path_distance_m)


def test_closed_known_room_has_no_goal_in_either_phase():
    grid = PlanningGrid(np.full((11, 11), FREE, dtype=np.int8), 0.1, (0.0, 0.0))
    assert detect_frontiers(grid) == []
    assert choose_goal(grid, (0.55, 0.55), PlannerParams(), cleanup=False) is None
    assert choose_goal(grid, (0.55, 0.55), PlannerParams(), cleanup=True) is None


def test_unreachable_frontier_is_ignored():
    occ = np.full((12, 20), OCCUPIED, dtype=np.int8)
    occ[2:9, 2:8] = FREE                # robot room, fully enclosed by occupied cells
    occ[2:9, 10:17] = FREE              # second room, separated by occupied cols 8-9
    occ[2:9, 17] = UNKNOWN              # frontier adjacent to the second room
    grid = PlanningGrid(occ, 0.1, (0.0, 0.0))
    p = PlannerParams(robot_radius_m=0.2, safety_margin_m=0.1,
                      preferred_clearance_m=0.5, sensor_range_m=3.0)
    assert len(detect_frontiers(grid)) >= 1
    assert choose_goal(grid, (0.45, 0.55), p) is None


def test_score_prefers_near_over_far_with_same_gain():
    p = PlannerParams()
    assert score_viewpoint(10.0, 5.0, 0.8, p) == pytest.approx(9.0)
    assert score_viewpoint(10.0, 10.0, 0.8, p) == pytest.approx(8.0)
    assert score_viewpoint(10.0, 5.0, 0.3, p) < score_viewpoint(10.0, 5.0, 0.8, p)


def test_gain_counts_unknown_cells_once():
    grid = PlanningGrid(np.full((21, 21), UNKNOWN, dtype=np.int8), 0.1, (0.0, 0.0))
    grid.occupancy[10, 10] = FREE
    grid.occupancy[6:15, 6] = OCCUPIED
    grid.occupancy[6:15, 14] = OCCUPIED
    grid.occupancy[6, 6:15] = OCCUPIED
    grid.occupancy[14, 6:15] = OCCUPIED
    assert information_gain_m2(grid, 10, 10, PlannerParams(sensor_range_m=5.0)) == pytest.approx(0.48)


def test_diagonal_step_cannot_cut_blocked_corners():
    occ = np.array([[FREE, OCCUPIED], [OCCUPIED, FREE]], dtype=np.int8)
    grid = PlanningGrid(occ, 0.1, (0.0, 0.0))
    d = shortest_paths(grid, occ == FREE, (0.05, 0.05))
    assert math.isinf(d[1, 1])


def test_blacklist_removes_viewpoint():
    grid, params = _open_room(), PlannerParams()
    first = choose_goal(grid, (1.55, 1.55), params)
    assert first is not None
    clearance = compute_clearance(grid)
    passable = passable_mask(grid, clearance, params.min_clearance_m)
    dist = shortest_paths(grid, passable, (1.55, 1.55))
    remaining = generate_viewpoints(first.cluster, grid, passable, clearance, dist,
                                    params, [(first.viewpoint.x, first.viewpoint.y)])
    assert all(math.hypot(v.x - first.viewpoint.x, v.y - first.viewpoint.y) >= 1.0 - 1e-9
               for v in remaining)


def test_cleanup_lowers_thresholds():
    p = PlannerParams()
    assert gain_threshold(p, cleanup=False) == 0.5
    assert gain_threshold(p, cleanup=True) == 0.1
    assert min_cluster_cells(p, cleanup=False) == 3
    assert min_cluster_cells(p, cleanup=True) == 1
```

- [ ] **Step 2: Run tests to verify failure**

Run: `pytest navsimu_ws/src/navsimu_explorer/test/test_frontier_core.py -v`
Expected: import failure for `frontier_core`.

- [ ] **Step 3: Implement `frontier_core.py`**

Required algorithm:
- `build_planning_grid`: pad fine occupancy at high end to even dimensions with UNKNOWN, call `coarsen_occupancy(..., factor)`, set `origin_xy = fine_origin_xy`, `resolution_m = fine_resolution_m * factor`.
- `compute_clearance`: `scipy.ndimage.distance_transform_edt(occupancy == FREE, sampling=resolution_m)`.
- `passable_mask`: `(occupancy == FREE) & (clearance + 1e-9 >= min_clearance_m)`.
- `detect_frontiers`: frontier = FREE cells with any 8-neighbour UNKNOWN; label with 8-connectivity (`np.ones((3,3))`); return clusters in ascending label id with cell list sorted row-major and centroid in world coordinates (mean of cell centres).
- `shortest_paths`: Dijkstra (`heapq`) over 8-connected passable cells; straight edge = resolution, diagonal = resolution·√2; diagonal allowed only when both orthogonal neighbours are passable. Start cell must be passable; otherwise all `inf`. Tie-break deterministically by `(distance, row, col)`. Distances in metres.
- `information_gain_m2`: 72 rays at 5° increments; DDA through planning cells from viewpoint cell; pass through UNKNOWN; stop at first OCCUPIED or at `sensor_range_m`; collect distinct UNKNOWN cells; multiply count by `resolution_m**2`. Do not count the viewpoint cell.
- `generate_viewpoints`: candidate cells on the 0.5 m lattice (`round(0.5 / resolution_m)` = 5 cells) inside the cluster bounding box expanded by `sensor_range_m`; require in bounds, passable, finite path distance, not within `blacklist_radius_m` of any blacklist `(x, y)`, and Bresenham/DDA line of sight to at least one cluster cell through FREE cells only. Compute gain, score, and yaw facing centroid. Sort by path distance, row, column; keep first `max_candidates`; return viewpoints in descending score order.
- `choose_goal`: build clearance/passable/distances once; select clusters with `len(cells) >= min_cluster_cells(params, cleanup)`; gather viewpoints whose gain meets `gain_threshold(params, cleanup)`; return the highest-score viewpoint (tie-break cluster id, row, col) as `GoalDecision`; `None` if no valid candidate.
- `gain_threshold` and `min_cluster_cells` return the cleanup values when `cleanup=True`, otherwise the main values.

- [ ] **Step 4: Run planner tests**

Run: `pytest navsimu_ws/src/navsimu_explorer/test/test_frontier_core.py -v`
Expected: all tests pass. Also run the whole explorer suite (`pytest navsimu_ws/src/navsimu_explorer/test -v`).

- [ ] **Step 5: Commit**

```bash
git add navsimu_ws/src/navsimu_explorer/navsimu_explorer/frontier_core.py navsimu_ws/src/navsimu_explorer/test/test_frontier_core.py
git commit -m "feat: add frontier utility planner core"
```

---

### Task 6: Mission state machine, recovery, map saving, and ROS integration

**Files:**
- Create: `navsimu_ws/src/navsimu_explorer/navsimu_explorer/mission_core.py`, `map_io.py`, `mission_node.py`
- Create: `navsimu_ws/src/navsimu_explorer/test/test_mission_core.py`, `test_map_io.py`
- Create: `navsimu_ws/src/navsimu_bringup/config/navsimu.yaml`
- Create: `navsimu_ws/src/navsimu_bringup/launch/exploration.launch.py`, `launch/full_mission.launch.py`

**Interfaces:**
- `MissionState` string enum: `WAIT_FOR_SENSORS`, `EXPLORE`, `EXECUTE_GOAL`, `CLEANUP`, `EXECUTE_CLEANUP_GOAL`, `PAUSE_RECOVERY`, `SAVE`, `FINISHED`, `INCOMPLETE`, `FAILED_SAFE`.
- `MissionEvent` string enum: `SENSORS_READY`, `NO_GOAL`, `GOAL_SENT`, `GOAL_SUCCEEDED`, `GOAL_FAILED`, `NO_CLEANUP_GOAL`, `CLEANUP_GOAL_SENT`, `LOCALIZATION_LOST`, `LOCALIZATION_RECOVERED`, `RECOVERY_EXHAUSTED`, `DEADLINE_REACHED`, `SAVE_DONE`.
- `MissionFSM(time_limit_s=1800.0)` with `state`, `exit_reason`, `deadline_sim_s`, and `handle(event: MissionEvent, now_sim_s: float) -> MissionState`.
- `GoalHysteresis(switch_margin=0.25, confirmations=2)` with `consider(challenger_score: float, has_current: bool) -> bool`, `set_current(score: float) -> None`, `reset() -> None`.
- `map_io.save_occupancy_map(occupancy: np.ndarray, resolution_m: float, origin_xy: tuple[float, float], out_dir: str) -> tuple[str, str]` writes `map.pgm` and `map.yaml`; `read_pgm(path: str) -> np.ndarray` reads binary P5; `read_occupancy_yaml(yaml_path: str) -> tuple[np.ndarray, float, tuple[float, float]]` returns trinary occupancy in row 0 = min-y order.
- `mission_node` ROS node: subscribes `/map`, `/navsimu/localization/status`, `/navsimu/localization/slam_pose`; publishes `/navsimu/exploration/status` and `/navsimu/cmd_vel_recovery`; uses `/navigate_to_pose`; calls `/navsimu/localization/save_map`; writes `trajectory.csv` and `summary.json` under `run_dir`.

- [ ] **Step 1: Write failing mission and map I/O tests**

`test/test_mission_core.py`:
```python
def test_happy_path_reaches_finished():
    f = MissionFSM()
    assert f.handle(MissionEvent.SENSORS_READY, 10.0) == MissionState.EXPLORE
    assert f.handle(MissionEvent.GOAL_SENT, 11.0) == MissionState.EXECUTE_GOAL
    assert f.handle(MissionEvent.GOAL_SUCCEEDED, 13.0) == MissionState.EXPLORE
    assert f.handle(MissionEvent.NO_GOAL, 14.0) == MissionState.CLEANUP
    assert f.handle(MissionEvent.CLEANUP_GOAL_SENT, 15.0) == MissionState.EXECUTE_CLEANUP_GOAL
    assert f.handle(MissionEvent.GOAL_FAILED, 17.0) == MissionState.CLEANUP
    assert f.handle(MissionEvent.NO_CLEANUP_GOAL, 18.0) == MissionState.SAVE
    assert f.exit_reason == "FINISHED"
    assert f.handle(MissionEvent.SAVE_DONE, 19.0) == MissionState.FINISHED


def test_deadline_sets_incomplete_and_terminal_outcome():
    f = MissionFSM(time_limit_s=1800.0)
    f.handle(MissionEvent.SENSORS_READY, 100.0)
    assert f.handle(MissionEvent.GOAL_FAILED, 150.0) == MissionState.EXPLORE  # ignored event leaves state unchanged
    assert f.handle(MissionEvent.GOAL_SENT, 1899.5) == MissionState.EXECUTE_GOAL
    assert f.handle(MissionEvent.GOAL_SUCCEEDED, 1900.0) == MissionState.SAVE  # deadline wins at the same stamp
    assert f.exit_reason == "INCOMPLETE"
    assert f.handle(MissionEvent.SAVE_DONE, 1901.0) == MissionState.INCOMPLETE


def test_lost_pause_exhaustion_and_recovery():
    f = MissionFSM()
    f.handle(MissionEvent.SENSORS_READY, 0.0)
    f.handle(MissionEvent.GOAL_SENT, 1.0)
    assert f.handle(MissionEvent.LOCALIZATION_LOST, 2.0) == MissionState.PAUSE_RECOVERY
    assert f.handle(MissionEvent.LOCALIZATION_RECOVERED, 3.0) == MissionState.EXPLORE
    f.handle(MissionEvent.GOAL_SENT, 4.0)
    assert f.handle(MissionEvent.LOCALIZATION_LOST, 5.0) == MissionState.PAUSE_RECOVERY
    assert f.handle(MissionEvent.RECOVERY_EXHAUSTED, 15.0) == MissionState.SAVE
    assert f.handle(MissionEvent.SAVE_DONE, 16.0) == MissionState.FAILED_SAFE


def test_goal_hysteresis_requires_two_confirmations_and_margin():
    h = GoalHysteresis(switch_margin=0.25, confirmations=2)
    assert h.consider(10.0, has_current=False) is True
    h.set_current(10.0)
    assert h.consider(12.4, has_current=True) is False   # < 25% higher; resets streak
    assert h.consider(12.5, has_current=True) is False   # first qualifying challenger
    assert h.consider(12.6, has_current=True) is True    # second consecutive
```

`test/test_map_io.py`:
```python
def test_roundtrip_flips_rows_and_preserves_values(tmp_path):
    occ = np.array([[FREE, OCCUPIED], [UNKNOWN, FREE]], dtype=np.int8)  # row 0 = min y
    map_yaml, pgm = save_occupancy_map(occ, 0.05, (-1.0, -2.0), str(tmp_path))
    raw = read_pgm(pgm)
    # top PGM row is max y (input row 1 = [UNKNOWN, FREE]); bottom row is input row 0 = [FREE, OCCUPIED]
    assert raw.shape == (2, 2) and raw[0, 0] == 205 and raw[0, 1] == 254 and raw[1, 0] == 254 and raw[1, 1] == 0
    back, res, origin = read_occupancy_yaml(map_yaml)
    assert res == 0.05 and origin == (-1.0, -2.0)
    np.testing.assert_array_equal(back, occ)
    text = (tmp_path / "map.yaml").read_text()
    for line in ("image: map.pgm", "resolution: 0.05", "origin: [-1.0, -2.0, 0.0]", "negate: 0", "occupied_thresh: 0.65", "free_thresh: 0.25", "mode: trinary"):
        assert line in text
```

- [ ] **Step 2: Run tests to verify failure**

Run: `pytest navsimu_ws/src/navsimu_explorer/test/test_mission_core.py navsimu_ws/src/navsimu_explorer/test/test_map_io.py -v`
Expected: import failures.

- [ ] **Step 3: Implement `mission_core.py` and `map_io.py`**

`MissionFSM` transitions:
- `WAIT_FOR_SENSORS + SENSORS_READY → EXPLORE`; set `deadline_sim_s = now + time_limit_s`.
- `EXPLORE + GOAL_SENT → EXECUTE_GOAL`; `EXPLORE + NO_GOAL → CLEANUP`.
- `CLEANUP + CLEANUP_GOAL_SENT → EXECUTE_CLEANUP_GOAL`; `CLEANUP + NO_CLEANUP_GOAL → SAVE`, `exit_reason="FINISHED"`.
- `EXECUTE_GOAL + GOAL_SUCCEEDED|GOAL_FAILED → EXPLORE`; `EXECUTE_CLEANUP_GOAL + GOAL_SUCCEEDED|GOAL_FAILED → CLEANUP`.
- Any active state (`EXPLORE`, `EXECUTE_GOAL`, `CLEANUP`, `EXECUTE_CLEANUP_GOAL`, `WAIT_FOR_SENSORS`) with `LOCALIZATION_LOST` → `PAUSE_RECOVERY` (in `WAIT_FOR_SENSORS`, stay in `WAIT_FOR_SENSORS`; the node is already waiting for tracking).
- `PAUSE_RECOVERY + LOCALIZATION_RECOVERED → EXPLORE`; `PAUSE_RECOVERY + RECOVERY_EXHAUSTED → SAVE`, `exit_reason="FAILED_SAFE"`.
- On every `handle` call, before other non-`SAVE` transitions: if `deadline_sim_s is not None` and `now_sim_s >= deadline_sim_s` and state is in `{EXPLORE, EXECUTE_GOAL, CLEANUP, EXECUTE_CLEANUP_GOAL, PAUSE_RECOVERY}`, go to `SAVE` with `exit_reason="INCOMPLETE"` (has priority over success/failure/recovery events at the same stamp). While in `WAIT_FOR_SENSORS`, `deadline_sim_s` is `None`, so no deadline applies before exploration begins.
- `SAVE + SAVE_DONE → {FINISHED → FINISHED, INCOMPLETE → INCOMPLETE, FAILED_SAFE → FAILED_SAFE}` from `exit_reason`.
- Unknown event/state pairs leave state unchanged (test one explicit ignored event). `EXPLORE + GOAL_FAILED` stays `EXPLORE`.

`map_io.py`: write `PGM P5`, comments `# CREATOR: navsimu`, maxval 255; pixel values: FREE→254, OCCUPIED→0, UNKNOWN→205; flip rows vertically so top PGM row = max y. YAML exactly as the test lines plus quoted image path? Use `image: map.pgm`. `read_pgm` parses P5 header including comments; `read_occupancy_yaml` parses YAML with `yaml.safe_load`, reads image relative to yaml dir, maps 205→UNKNOWN, 0→OCCUPIED, 254→FREE, else by thresholds 0.65/0.25, flips rows. Raise `ValueError` on unsupported PGM format or non-2D images.

- [ ] **Step 4: Run tests to verify pass**

Run: `pytest navsimu_ws/src/navsimu_explorer/test/test_mission_core.py navsimu_ws/src/navsimu_explorer/test/test_map_io.py -v`
Expected: all tests pass.

- [ ] **Step 5: Implement `mission_node.py`**

Node parameters (loaded from `config/navsimu.yaml`): all specs, plus `run_dir` (required), `time_limit_s=1800.0`, `recovery_angular_speed_rad_s=0.2`, `recovery_window_s=10.0`, `recovery_max_angle_rad=1.5707963267948966`, `goal_timeout_s=120.0`, `settle_s=1.0`, `replan_period_s=1.0`.

Behaviour:
- `WAIT_FOR_SENSORS`: wait for `LocalizationStatus == TRACKING`, a `/map` where the robot's `(x, y)` cell is passable, and a fresh `slam_pose`. On ready, enter `EXPLORE`; if not healthy, stay waiting.
- `EXPLORE` / `CLEANUP`: every replan period call `choose_goal(planning_grid, robot_xy, PlannerParams, blacklist, cleanup=phase==CLEANUP)` built from the latest `/map` (use `build_planning_grid` with factor 2). Maintain a `cleanup_attempted` list of cleanup viewpoints already sent; pass it appended to `blacklist` during cleanup, and add a viewpoint to it when its cleanup goal is sent, so cleanup never revisits a viewpoint. Apply `GoalHysteresis`; cancel and replace the active goal only when `consider` returns True; otherwise keep driving and remember the current objective's score. On no goal, send the FSM `NO_GOAL` or `NO_CLEANUP_GOAL` event. On goal, send `NavigateToPose` (`map` frame, yaw from viewpoint) and FSM `GOAL_SENT`/`CLEANUP_GOAL_SENT`. Keep the action goal handle and a monotonically increasing goal sequence number; ignore results/feedback for canceled or replaced handles.
- Active goal: on result `SUCCEEDED`, wait `settle_s` of simulated time for the map to incorporate at least two scans, then send the FSM success event and reset hysteresis (for EXPLORE the next state is EXPLORE; for cleanup it is CLEANUP). Result `ABORTED`/`CANCELED` or no result by `goal_timeout_s` → cancel goal; add `(viewpoint.x, viewpoint.y)` to blacklist; reset hysteresis; send the failure event. `LOST` while active → cancel goal; reset hysteresis; send `LOCALIZATION_LOST`; stop/zero nav by cancellation.
- `PAUSE_RECOVERY`: publish zero on `/navsimu/cmd_vel_recovery` when entering. If status returns `TRACKING`, publish zero and send `LOCALIZATION_RECOVERED`. Otherwise a 20 Hz timer publishes `angular.z = 0.2` only while the accumulated commanded rotation (`0.2 * dt_sim`) is below `π/2` and the recovery window elapsed is below 10 s sim. At window expiry without `TRACKING`, send `RECOVERY_EXHAUSTED`. Collision monitor remains downstream.
- `SAVE`: cancel any active goal; publish zero on recovery input; on the latest `/map`, call `save_occupancy_map`; call `/navsimu/localization/save_map` (wait up to 10 s sim); write `trajectory.csv` from buffered `slam_pose` samples (`t_sim,x,y,yaw` with sim-time stamps) and `summary.json` with: `terminal_state`, `exit_reason`, `sim_duration_s`, `path_length_m`, `known_free_area_m2`, `tracking_losses`, `blacklisted_viewpoints`, `maps_saved` (object with `occupancy`, `cuvslam`, plus error strings if any). Then send `SAVE_DONE`. Publish status string on every transition and at 1 Hz. On `FINISHED`/`INCOMPLETE`/`FAILED_SAFE`, stop timers/actions but keep the node alive briefly (1 s) so files flush; log terminal state. `runs/` outputs must exist before `summary.json` is written (write summary last, atomically via temp file + rename, so the acceptance harness can poll for it).
- `occupancy_mapper` and mission node run with `use_sim_time:=true`; mission uses `node.get_clock().now()` only.

`config/navsimu.yaml` holds all parameters. Set planner `sensor_range_m` to `min(12.0, /navsimu/scan.range_max)` recorded at bring-up. `exploration.launch.py` starts `mission_node`; `full_mission.launch.py` includes sim, localization, mapping, navigation, exploration, and (when `record_eval:=true`) `eval_recording.launch.py`. Add `record_eval` default `false`. `full_mission.launch.py` takes `world`, `headless`, `seed`, `run_dir`, `time_limit_s`, `record_eval` and forwards them, including `run_dir` as `map_save_dir` to the cuVSLAM adapter.

- [ ] **Step 6: Smoke-test the full mission**

Run with a short cap so the test terminates deterministically:
```bash
ros2 launch navsimu_bringup full_mission.launch.py headless:=true seed:=11 run_dir:=runs/smoke-1 time_limit_s:=45.0
ros2 topic echo /navsimu/exploration/status --once   # state sequence ends in INCOMPLETE
```
Expected: the robot leaves the centre, sends at least one Nav2 goal, a frontier is reached, `/map` grows, `runs/smoke-1/summary.json` appears with `terminal_state: "INCOMPLETE"` and `exit_reason: "INCOMPLETE"`, `map.pgm`, `map.yaml`, `trajectory.csv`, and a non-empty `cuvslam_map/` exist, and the robot is stopped. Verify `ros2 node info /mission_node` does not list ground-truth topics.

- [ ] **Step 7: Commit**

```bash
git add navsimu_ws/src/navsimu_explorer/navsimu_explorer/mission_core.py navsimu_ws/src/navsimu_explorer/navsimu_explorer/map_io.py navsimu_ws/src/navsimu_explorer/navsimu_explorer/mission_node.py navsimu_ws/src/navsimu_explorer/test/test_mission_core.py navsimu_ws/src/navsimu_explorer/test/test_map_io.py navsimu_ws/src/navsimu_bringup/config/navsimu.yaml navsimu_ws/src/navsimu_bringup/launch/exploration.launch.py navsimu_ws/src/navsimu_bringup/launch/full_mission.launch.py
git commit -m "feat: add exploration mission, recovery, and map saving"
```

---

### Task 7: Ground-truth recorder, metrics, and evaluator CLI

**Files:**
- Create: `navsimu_ws/src/navsimu_eval/package.xml`, `setup.py`, `setup.cfg`
- Create: `navsimu_ws/src/navsimu_eval/navsimu_eval/__init__.py`, `metrics.py`, `ground_truth_recorder.py`, `evaluate.py`
- Create: `navsimu_ws/src/navsimu_eval/test/test_metrics.py`
- Create: `navsimu_ws/src/navsimu_eval/reference/README.md`, `warehouse.yaml`, `warehouse.pgm` (aligned reference occupancy map from the supplied map repo)
- Modify: `navsimu_ws/src/navsimu_bringup/launch/full_mission.launch.py` to start `ground_truth_recorder` (with `run_dir` and spawn parameters) when `record_eval:=true`

**Interfaces:**
- `OccupancyMap(data: np.ndarray, resolution_m: float, origin_xy: tuple[float, float])` where data uses `UNKNOWN/FREE/OCCUPIED` with row 0 at min y.
- Consumes: run dir outputs from Task 6; reference map YAML/PGM; ground-truth files from the recorder. Uses `navsimu_explorer.map_io.read_pgm`, constants, and `read_occupancy_yaml`.
- Produces:
  - `load_occupancy_map(yaml_path: str) -> OccupancyMap`.
  - `world_to_start_frame(x, y, yaw, spawn_x, spawn_y, spawn_yaw) -> tuple[float, float, float]`.
  - `reachable_free_mask(ref: OccupancyMap, start_xy: tuple[float, float], robot_radius_m: float) -> np.ndarray` (raises `ValueError` if start is not in the eroded mask).
  - `coverage_fraction(final: OccupancyMap, reference: OccupancyMap, mask: np.ndarray) -> float`.
  - `map_scores(final: OccupancyMap, reference: OccupancyMap) -> dict[str, float]` with `occupied_precision`, `occupied_recall`, `occupied_f1`, `occupied_iou`.
  - `ate_rmse(gt_times, gt_xy, est_times, est_xy) -> float`.
  - `evaluate_run(run_dir: str, reference_yaml: str, robot_radius_m: float, min_coverage: float = 0.95, max_ate_rmse_m: float = 0.25) -> dict`; returns `{"passed": bool, "gates": [...], "metrics": {...}}`.
  - CLI `ros2 run navsimu_eval evaluate RUN_DIR --reference PATH --robot-radius R [--min-coverage 0.95] [--max-ate-rmse 0.25]`; writes `RUN_DIR/report.json`, prints each gate, exits 0 only if all gates pass.
  - ROS node `ground_truth_recorder`: params `run_dir`, `spawn_x`, `spawn_y`, `spawn_yaw`; subscribes `/navsimu/ground_truth/pose` (`PoseStamped`), `/navsimu/contacts` (`ros_gz_interfaces/Contacts`); writes `ground_truth.csv` (`t_sim,x,y,yaw` in start frame) and `collisions.csv` (`t_sim,n_contacts`, one row per contacts message); creates the files/headers at startup.

- [ ] **Step 1: Prepare the aligned reference map**

Copy/convert the warehouse reference occupancy from the supplied map repo into `navsimu_ws/src/navsimu_eval/reference/warehouse.pgm` + `warehouse.yaml` (which may live in the provided map repo and be passed via `--reference`; if baked locally, commit it or reference its absolute path in README). Transform it once so the robot's centre spawn pose is world `(0, 0, yaw 0)` in the map and document the exact transform/spawn values in `reference/README.md`. Verify `load_occupancy_map` returns resolution 0.05 m (or record the true resolution) and that the reference cell at `(0, 0)` is FREE with at least the robot radius of clearance. If the supplied map is not yet available, use the `warehouse` map from `clearpath_nav2_demos` `jazzy`; record that source in the README.

- [ ] **Step 2: Write failing metric tests**

Create `test/test_metrics.py` with `REFERENCE_YAML = Path(__file__).resolve().parents[1] / "reference" / "warehouse.yaml"` and:
```python
def _room_map():
    ref = np.full((30, 30), UNKNOWN, dtype=np.int8)
    ref[5:25, 5:25] = FREE
    return OccupancyMap(ref, 0.1, (0.0, 0.0))


def test_reachable_mask_excludes_disconnected_room_and_wall_margin():
    ref = np.full((20, 30), UNKNOWN, dtype=np.int8)
    ref[5:15, 2:12] = FREE
    ref[5:15, 12] = OCCUPIED
    ref[5:15, 14:24] = FREE
    m = reachable_free_mask(OccupancyMap(ref, 0.1, (0.0, 0.0)), (0.75, 1.0), robot_radius_m=0.2)
    assert bool(m[10, 7]) and not bool(m[10, 18]) and not bool(m[10, 3])


def test_coverage_perfect_and_half():
    ref = _room_map()
    mask = reachable_free_mask(ref, (1.5, 1.5), robot_radius_m=0.2)
    assert coverage_fraction(ref, ref, mask) == pytest.approx(1.0)
    half = ref.data.copy()
    rows = np.where(mask)[0]
    for r, c in zip(rows, np.where(mask)[1]):
        if c > 14:
            half[r, c] = UNKNOWN
    cov = coverage_fraction(OccupancyMap(half, 0.1, (0.0, 0.0)), ref, mask)
    assert 0.4 < cov < 0.6


def test_ate_rmse_interpolates_and_transform_aligns_start():
    t = np.array([0.0, 1.0, 2.0])
    assert ate_rmse(t, np.array([[0.0, 0.3]] * 3), np.array([0.0, 2.0]), np.array([[0.0, 0.3], [0.0, 0.3]])) == pytest.approx(0.3)
    assert world_to_start_frame(1.0, 2.0, 1.5707963267948966, 1.0, 2.0, 1.5707963267948966) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)


def test_missing_or_truncated_inputs_fail_gates(tmp_path):
    report = evaluate_run(str(tmp_path), str(REFERENCE_YAML), robot_radius_m=0.2)
    assert report["passed"] is False
    by_name = {g["name"]: g for g in report["gates"]}
    assert by_name["termination"]["passed"] is False
    assert by_name["maps_saved"]["passed"] is False
    assert by_name["collisions"]["passed"] is False
    assert by_name["coverage"]["passed"] is False
    assert by_name["localization"]["passed"] is False
```

Add `test_map_scores_perfect_and_single_false_occupied_cell` (perfect = F1 1.0; one false occupied cell in the final map lowers precision and F1). Add `test_contacts_rows_count_as_collision` using a local helper `_valid_run(tmp_path, collisions, coverage_map=None, terminal="FINISHED")` that writes a perfect final map (copy of the reference occupancy at its origin/resolution via `save_occupancy_map`), a non-empty `cuvslam_map/entry.bin`, `summary.json` with `terminal_state` and both `maps_saved` true, `ground_truth.csv` with samples `(0.0, 0.55, 0.55)`, `(1.0, 0.60, 0.55)`, `(2.0, 0.65, 0.55)`, matching `trajectory.csv`, and `collisions.csv` with the supplied rows. Assert: perfect run passes; `collisions="0.5,1\n"` makes `collisions` fail; a map with the right half of reachable cells set to UNKNOWN makes `coverage` fail; `terminal="INCOMPLETE"` makes `termination` fail; an empty `ground_truth.csv` header makes `localization` fail.

- [ ] **Step 3: Run tests to verify failure**

Run: `pytest navsimu_ws/src/navsimu_eval/test/test_metrics.py -v`
Expected: import failure for `navsimu_eval.metrics`.

- [ ] **Step 4: Implement metrics and evaluator**

- `load_occupancy_map(yaml_path)` uses `read_occupancy_yaml` from `navsimu_explorer.map_io` and returns `OccupancyMap`. Reference PGM must be P5; if the supplied reference is PNG, convert it once to P5 PGM in Step 1.
- `reachable_free_mask`: build a disk structuring element of radius `ceil(robot_radius_m / resolution_m)`; erode `ref.data == FREE` with `scipy.ndimage.binary_erosion`; label 8-connected components; pick component containing start cell; raise `ValueError` if start cell not in eroded mask.
- `coverage_fraction`: iterate ref cells in `mask`; map each ref cell centre to final map cell via final origin/resolution; count final `FREE`; divide by count of mask cells. Return 0.0 if mask has zero cells.
- `map_scores`: iterate world extent = reference grid extent; compare final map values at ref cell centres; missing final cells count as UNKNOWN; precision = TP/(TP+FP), recall = TP/(TP+FN), F1 = harmonic mean, IoU = TP/(TP+FP+FN) for OCCUPIED; define 0.0 for zero denominators.
- `ate_rmse`: read finite arrays; restrict GT samples to `[est_times.min(), est_times.max()]`; interpolate estimated x/y at those GT times with `np.interp`; RMSE of Euclidean error. Raise `ValueError` if fewer than 2 overlapping samples.
- `evaluate_run`: read `summary.json`; gate `termination` = `summary["terminal_state"] == "FINISHED"`; maps gate = `map.yaml`/`map.pgm` loadable, `cuvslam_map/` exists and has at least one non-empty file, and `summary["maps_saved"]` both true; collisions gate = `collisions.csv` exists and sum of `n_contacts` == 0; coverage gate = computed coverage >= threshold; localization gate = load `ground_truth.csv`, compute ATE <= threshold. Missing/malformed inputs make the corresponding gate `passed: false` with an `error` string; never raise for missing run files. Add `report.json` only in CLI. Print format `PASS/FAIL <gate> <value> (threshold)`.
- `ground_truth_recorder.py`: on pose callback, convert world pose to start frame via `world_to_start_frame`; write CSV rows with `header.stamp` as sim time. On contacts message, count contacts (`len(msg.contact)` if present, else 0) and write `t_sim,n_contacts` using header stamp; truncate/initialize headers on startup. Record is evaluation-only.

`evaluate.py` argparse as specified. Package `setup.py` entry points: `evaluate = navsimu_eval.evaluate:main`, `ground_truth_recorder = navsimu_eval.ground_truth_recorder:main`. In `full_mission.launch.py`, conditionally start `ros2 run navsimu_eval ground_truth_recorder --ros-args -p run_dir:=... -p spawn_x:=... -p spawn_y:=... -p spawn_yaw:=...` when `record_eval` is true, and ensure `navsimu_eval` is built before launching.

- [ ] **Step 5: Run evaluator unit tests**

Run: `pytest navsimu_ws/src/navsimu_eval/test/test_metrics.py -v`
Expected: all pass.

- [ ] **Step 6: Verify recorder and CLI against the smoke run**

Run a 45 s capped mission with evaluation recording enabled:
```bash
ros2 launch navsimu_bringup full_mission.launch.py headless:=true seed:=11 run_dir:=runs/smoke-eval-1 time_limit_s:=45.0 record_eval:=true
```
Confirm `ground_truth.csv` and `collisions.csv` are created and grow while the robot drives and that `collisions.csv` has only its header when no contact occurs. Then evaluate:
```bash
ros2 run navsimu_eval evaluate runs/smoke-eval-1 --reference navsimu_ws/src/navsimu_eval/reference/warehouse.yaml --robot-radius 0.35
```
Expected: report generated with `termination` FAIL (smoke was `INCOMPLETE`), `maps_saved` PASS, `collisions` PASS, numeric coverage and localization printed, exit code 1. Confirm the report does not pass despite missing full coverage. Inspect `report.json`.

- [ ] **Step 7: Commit**

```bash
git add navsimu_ws/src/navsimu_eval navsimu_ws/src/navsimu_bringup/launch/full_mission.launch.py
git commit -m "feat: add ground-truth recorder and offline evaluator"
```

---

### Task 8: Acceptance run, tuning, documentation, and v0.1.0

**Files:**
- Create: `scripts/run_acceptance.py`
- Create: `README.md`, `docs/acceptance-v0.1.0.md`
- Modify: config files under `navsimu_ws/src/navsimu_bringup/config/` only for tuning values; code fixes must include a regression test in the owning test file.

**Interfaces:**
- `run_acceptance.py --seeds 11 22 33 [--world warehouse] [--timeout-s 2400] [--record-eval true] [--launch-timeout-s 120] [--out-root runs]`: for each seed creates `runs/acceptance-<UTC>-seed<seed>/`, launches `full_mission.launch.py` with `headless:=true seed:=<seed> run_dir:=<dir> record_eval:=true time_limit_s:=1800.0`, polls for `summary.json` (written atomically last) or child exit/timeout, sends SIGINT and waits for clean shutdown, then runs `ros2 run navsimu_eval evaluate <dir> --reference navsimu_ws/src/navsimu_eval/reference/warehouse.yaml --robot-radius <radius>`, collects `report.json`, prints a summary table, and exits 0 only if all runs' report `passed` is true. A timeout or failed launch fails that seed and kills its process group.

- [ ] **Step 1: Implement the acceptance harness**

Create `scripts/run_acceptance.py` using only Python stdlib + `subprocess` + `os.killpg`/`signal` (POSIX; runtime is Ubuntu). Pass `record_eval` and `seed` through the launch file. Use a new process group for each launch. If Gazebo's seed flag differs on the runtime host, fix `sim.launch.py` forwarding rather than changing the harness interface. Do not mark a seed as passed when `report.json` is absent or `passed` is false.

- [ ] **Step 2: Write the operator README**

Document: required Ubuntu 24.04/ROS 2 Jazzy/Gazebo/GPU environment; `vcs import` + `rosdep` + `colcon build`; launching the sim, localization, mapping, navigation, and full mission; how to teleoperate; how to run one evaluation run; how to run the acceptance harness; output layout; known limitations (static warehouse assumption, rigid grid shift, v1 greedy frontier planner, simulated-time cap, no NaVILA/VLA). Include the exact tag convention `v<major>.<minor>.<bugfix>`.

- [ ] **Step 3: Run the full warehouse acceptance**

Run `ros2 launch navsimu_bringup sim.launch.py` + localization + mapping + navigation + exploration in the warehouse with `record_eval:=true`, or use the harness with one seed first:
```bash
python3 scripts/run_acceptance.py --seeds 11 --out-root runs
```
Observe the run in RViz. Inspect `summary.json` and `report.json`. If failure:
- below 95% coverage or long path: inspect blacklist and remaining frontiers; tune only config values (clusters/gain/travel weight/candidate/clearance) or fix the owning core bug with a new regression test;
- collisions: fix safety-chain config or Nav2 footprint/controller, then re-run Task 4 checks;
- ATE above 0.25 m: return to Phase 0 camera placement/calibration/tracker settings; do not compensate with a second localizer;
- `INCOMPLETE`: determine which frontier loop or performance limit caused it; add a bounded timeout/log and fix with test;
- evaluator error: fix evaluator and its tests before trusting a pass.
After any code change, rerun the affected unit tests. Repeat until one seed passes all gates.

- [ ] **Step 4: Run three acceptance seeds and record results**

Run:
```bash
python3 scripts/run_acceptance.py --seeds 11 22 33 --out-root runs
```
Expected: three directories each with `report.json` whose `passed` is true; every gate PASS. Keep the run directories for review. If tuning changed configuration, list before/after values and the observed metric change. If any run fails, fix and rerun all three from clean directories.

Write `docs/acceptance-v0.1.0.md` with one row per seed: seed, run directory, terminal state, coverage, path length, simulated time, ATE RMSE, collision count, maps saved, and overall pass/fail. Include the exact git commit tested and the command used.

- [ ] **Step 5: Run all checks and commit the release content**

Run `git status` (only intended files pending; `runs/` is ignored), then:
```bash
pytest navsimu_ws/src/navsimu_explorer/test navsimu_ws/src/navsimu_bringup/test navsimu_ws/src/navsimu_eval/test -v
colcon test --base-paths navsimu_ws/src --packages-select navsimu_explorer navsimu_bringup navsimu_eval
colcon test-result --verbose
```
Expected: all unit tests pass and `colcon test-result` reports zero failures. Then:
```bash
git add scripts/run_acceptance.py README.md docs/acceptance-v0.1.0.md navsimu_ws/src/navsimu_bringup/config
git commit -m "release: v0.1.0 warehouse exploration prototype"
git status --short
```
Expected: clean working tree (apart from ignored `runs/`).

- [ ] **Step 6: Tag the release**

```bash
git tag -a v0.1.0 -m "v0.1.0: warehouse exploration prototype"
git tag --list "v0.1.*"
```
Expected: `v0.1.0` exists and points at the Step 5 commit. Subsequent bug-fix releases use `v0.1.1`, `v0.1.2`, …; minor/major version changes follow `v<major>.<minor>.0`.

---

## Post-attempt-20 Recovery Addendum (2026-12-24)

Attempt 20 / TEST-0065 passed `FINISHED`, zero collisions, both maps saved, and map/replay outputs, but failed the coverage gate (64.18% / 82.45% / 81.88% vs >= 95%) and the localization gate (ATE 0.620 / 0.783 / 0.395 m vs <= 0.25 m). `v0.1.0` is not tagged.

The current follow-up work is **`docs/plan-acceptance-recovery.md`** with rationale in `docs/acceptance-recovery-design-addendum.md`. It supersedes the 12 m radial dead-zone portions of Tasks 3-6 above and adds:

- **Workstream A (coverage):** cluster-only goal retirement with no radial dead zones, `scripts/coverage_diff.py` diagnosis on archived attempt-20 maps, physical-footprint radius audit, one diagnostic seed before full acceptance.
- **Workstream B (localization):** sequential/dedicated acceptance runs, optional MCAP sensor-bag recording, offline cuVSLAM A/B replay from the same bag, and three sequential acceptance runs.
- **Task C:** archive final outputs, update README/CHANGELOG/failure.md, and tag `v0.1.0` only after all three seeds pass every gate.

Hard gates, seed count, reference-map isolation, and the single-localizer architecture are unchanged. Do not start the release tag until the recovery plan is complete.
---

## Post-B3 Localization Plan (2026-12-26, APPROVED)

B3 stopped at `docs/acceptance-recovery-b3-report.md`: all supported cuVSLAM 17.0.1 settings were tested and none passed live acceptance (latest capped attempts 22a/22b: coverage 77.12%/71.61%, ATE 2.352/2.594 m, INCOMPLETE; replay-only sync candidate blocked live tracking). `v0.1.0` remains untagged.

The next plan is **`docs/plan-localization-pose-graph.md`** (user-approved 2026-12-26 as the design amendment): add one single planar pose-graph smoother inside the cuVSLAM adapter, fusing cuVSLAM raw visual odometry + gated cuVSLAM SLAM pose observations + relative wheel-odometry and IMU yaw-rate factors, with outlier closure rejection and a continuous bounded map->odom correction. cuVSLAM stays the only visual SLAM/TF owner; no second SLAM, no gate changes, no ground truth on the robot. Tasks: (0) design/rules update, (1) bag recording includes `/navsimu/wheel_odom` and captures one new long diagnostic bag, (2) pure pose-graph core + tests, (3) adapter integration, (4) offline replay A/B gates (ATE ≤0.25 m, continuous tracking, no frame starvation, limiter respected), (5) one live non-headless seed then sequential seeds 11/22/33, (6) closeout and `v0.1.0` only on 3/3 pass.
---

## Sensor Mount Placement Fix (2026-12-28, queued for GPU agent)

The camera and Hokuyo LiDAR visuals are floating above the J100 top deck because `config/robot.yaml` adds `z = 0.20 m` / `0.25 m` offsets relative to `front_0_mount` / `default_mount`, which already lie on the chassis top plane (`z = 0.184 m`) with no support geometry. Fix, verification, and post-change localization validation steps are in **`docs/plan-sensor-mounts.md`**. LiDAR range/rate/beams and planner `sensor_range_m` stay unchanged.