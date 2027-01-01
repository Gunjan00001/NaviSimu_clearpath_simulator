# Sensor Mount Placement Fix Plan

**Date:** 2026-12-28
**Status:** COMPLETED — flush-on-deck trial degraded cuVSLAM tracking (TEST-0093), so the planned fallback was implemented: real Clearpath posts (camera 0.20 m, LiDAR 0.25 m) with zero sensor offsets, verified in TEST-0092/0094 and included in the final 3/3 acceptance pass (`docs/acceptance/attempt23/`, TEST-0150–0152).
**Base:** `origin/build/foundation` at `0e06b7a` (historical starting point; final implementation is in `v0.1.0` at `6db9147`)
**Scope:** fix the floating camera and 2D LiDAR sensor visuals in Gazebo. **Do not change LiDAR range, rate, beams, or planner `sensor_range_m`.**

**Outcome:** The approved fallback in §2 ("Rejected alternatives") became the production fix. `robot.yaml` adds two pinned Clearpath single-post mounts (`post_0` height 0.20 m on `front_0_mount`, `post_1` height 0.25 m on `default_mount`); both sensors sit at `xyz: [0,0,0]` on their post tops. The final extrinsics match the pre-fix validated robot while the sensors are visibly supported; `test_robot_mounts.py` guards the configuration. See `docs/design.md` for the exact frame heights and final acceptance results.

## 1. Problem

Screenshot evidence: the RealSense camera body and the Hokuyo 2D LiDAR are visibly hanging in the air above the yellow J100 robot instead of resting on the robot deck.

Root cause (verified against pinned Clearpath J100 URDF, commit `3ef8500`):

- `default_mount` is attached to `chassis_link` at `z = chassis_height = 0.184 m` (already the top deck).
- `front_0_mount` is a child of `default_mount` at `xyz = [mount_spacing=0.120, 0, 0]`, so it is also on the top plane at `z = 0.184 m`.
- The RealSense d435 `bottom_screw_frame` origin is its bottom screw mount; with `z = 0` its collision/body bottom sits at the top plane.
- The Hokuyo visual mesh origin and collision box bottom are the bracket base; with `z = 0` it sits on the top plane.
- `navsimu_ws/src/navsimu_bringup/config/robot.yaml` currently adds free-floating offsets:
  - camera `xyz: [0.0, 0.0, 0.20]`
  - lidar2d `xyz: [0.0, 0.0, 0.25]`

There is no bracket/post geometry supporting those offsets, so both sensors float 0.20 m / 0.25 m above the deck and their collision shapes float too.

## 2. Chosen fix

Set both sensor origins flush on the J100 top mount plane in `config/robot.yaml`:

```yaml
camera:
  parent: front_0_mount
  xyz: [0.0, 0.0, 0.0]   # d435 bottom-screw origin on deck
  rpy: [0.0, 0.0, 0.0]

lidar2d:
  parent: default_mount
  xyz: [0.0, 0.0, 0.0]   # Hokuyo bracket base on deck
  rpy: [0.0, 0.0, 0.0]
```

Keep parents, sensor models, frequencies, and all LiDAR range/beam settings unchanged. Update the header comments in `robot.yaml` to explain the mount plane and why the z offsets are zero.

### Geometry check (expected)

- Top mount plane: `z = 0.184 m` above `base_link`.
- Camera body: bottom at `z = 0.184`, top ≈ `0.209`, x ≈ `0.118–0.143`, y ≈ `-0.028…0.063` (from d435 xacro).
- Hokuyo: x/y ≈ `±0.03`, bottom at `z = 0.184`, top ≈ `0.264`; laser plane at `z = 0.2314` (`0.184 + 0.0474`).
- x gap between camera and LiDAR bodies ≈ 0.088 m: no overlap.
- Nothing else uses the old offsets in robot-stack configs; TF frames move with the URDF automatically.

### Rejected alternatives

- **Fake visual-only supports in `attach_overlay.py`:** masks a wrong transform; collision/laser still float. Reject.
- **Keep elevated sensors and add real Clearpath mount components:** valid only if the camera view at deck height causes tracking/coverage problems. Use a proper `mounts:` bracket/post from the pinned Clearpath descriptions, not raw z offsets. Keep as fallback, not default.

## 3. Tasks

### Task 1 — Edit robot configuration and add a guard test

**Files:**
- Modify: `navsimu_ws/src/navsimu_bringup/config/robot.yaml`
- Create: `navsimu_ws/src/navsimu_bringup/test/test_robot_mounts.py`

**Change:**
- Set camera and lidar2d `xyz` z values to `0.0` as in §2; keep `x/y = 0.0` and `rpy = [0,0,0]`.
- Add a test that parses `robot.yaml` and asserts:
  - camera model `intel_realsense`, parent `front_0_mount`, `xyz == [0.0, 0.0, 0.0]`, `rpy == [0.0, 0.0, 0.0]`;
  - lidar model `hokuyo_ust`, parent `default_mount`, `xyz == [0.0, 0.0, 0.0]`, `rpy == [0.0, 0.0, 0.0]`;
  - only one camera and one lidar are configured.
- Do **not** touch `bringup.yaml` LiDAR settings (`rate_hz: 10`, `samples: 720`, `range_min: 0.10`, `range_max: 25.0`), `sensor_range_m: 12.0` in `mapper.yaml`/`navsimu.yaml`, or any replay/pose-graph constants.

**Local checks:**
- `pixi run python -m pytest -q` (or repo `.venv`) — new tests pass; expect the existing 116 tests plus 2 new tests. Record actual output in `failure.md` under the next unused `TEST-` ID (after TEST-0091).
- YAML parse check.

### Task 2 — Regenerate and verify the robot in simulation

**Files/verification:** no external repo edits. Use a fresh per-run `setup_path` under `runs/` or `clearpath_setup/` (git-ignored).

1. Launch the normal non-headless simulation (RTF 0.15) long enough for controllers to activate; do not use the old cached setup directory.
2. Verify the generated URDF/SDF:
   - `base_link → camera_0_color_optical_frame` and `base_link → lidar2d_0_laser` transforms are present and their z values dropped by approximately **0.20 m** and **0.25 m** respectively versus the previous run.
   - Laser frame `lidar2d_0_laser` is at about `z = 0.2314 m` in `base_link`; camera body rests on the deck.
3. Visual check in the Gazebo GUI:
   - RealSense body sits on the top deck at `front_0_mount`.
   - Hokuyo bracket base sits on the top deck at `default_mount`.
   - No gap/air under either sensor; no interpenetration between camera and LiDAR.
4. Verify sensor topics still pass `check_contract.py` (RGB `rgb8`, depth `32FC1`, 360° scan, IMU, wheel odom, `/clock`), including the 12 m mapper/planner caps unchanged.
5. Verify contact SDF link/collision names used in `bringup.yaml` (`base_link_fixed_joint_lump__camera_0_link_collision_1`, `...__lidar2d_0_link_collision_2`, chassis, wheels) are unchanged after re-generation; update `bringup.yaml` only if the generator renames them. Run contact check: no false collision spam from the lowered sensors.
6. Confirm `nav2_params.yaml` local/global robot radius (0.45/0.50) and collision-monitor zones still clear the robot (horizontal footprint unchanged; physical radius 0.31 m unchanged).

### Task 3 — Re-validate localization/exploration with the new sensor geometry

Lowering the camera by 0.20 m and the LiDAR plane by 0.25 m changes extrinsics and camera view. Old diagnostic bags were recorded with the old mount heights, so they no longer exactly represent production sensor geometry.

1. Confirm `pose_graph_enabled` production config unchanged (tuneC + async SLAM baseline as currently pinned by pose-graph Task 4).
2. Run the **live non-headless diagnostic seed 11** (RTF 0.15, envelope + cluster-only retirement, pose graph enabled, sequential/dedicated job) with the corrected mounts:
   - camera startup keyframe gate passes and localization `TRACKING` is sustained;
   - no new tracking-loss cascade caused by low camera view;
   - record pose-graph diagnostics (accepted/rejected SLAM observations, map correction limiter, ATE).
3. Evaluate all hard gates with the offline evaluator:
   - `FINISHED`, 0 collisions, both maps saved, `map.png` + `replay.mp4`;
   - coverage ≥95%, ATE RMSE ≤0.25 m.
4. If camera view at deck height causes tracking/coverage degradation, do **not** put raw z offsets back in. Choose a real Clearpath mount/bracket/post (pinned descriptions) and move the sensor with its mount; document new extrinsics and re-run replay/live validation.
5. If full offline pose-graph replay on the new camera geometry is required, record one fresh diagnostic bag with the existing `--record-bag` path (now includes `/navsimu/wheel_odom`) and replay before acceptance; otherwise rely on the live diagnostic seed + 3 acceptance seeds per the active pose-graph plan.
6. Only when all gates pass: run three sequential acceptance seeds (11/22/33), archive under `docs/acceptance/attemptXX/`, log in `failure.md`, update `README.md`/`CHANGELOG.md`, and tag `v0.1.0` if not already released.

## 4. Documentation updates after implementation

- `docs/design.md`: record the final sensor mount offsets/height and camera/LiDAR extrinsics in the bring-up notes; note that sensor visuals rest on the deck and no mount geometry floats.
- `CHANGELOG.md`: add the sensor-mount fix bullet with commit/test reference.
- `failure.md`: append the mount verification and subsequent diagnostic/acceptance results (append-only).
- `README.md`: update status/test count if the mount fix changes production verification.
- Keep `docs/plan.md` linked to this plan; do not rewrite historical plans.

## 5. Done criteria

- `robot.yaml` has zero z offsets for camera and LiDAR; test passes.
- Gazebo screenshot/logical frame check confirms both sensors rest on the robot deck with no floating and no overlap.
- Sensor contract, contact names, and safety geometry still valid.
- Live diagnostic/acceptance results recorded with the new geometry; no unlogged changes to LiDAR range/rate or gates.
