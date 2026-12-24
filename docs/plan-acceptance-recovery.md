# Acceptance Recovery Plan — Coverage and Long-Run Localization

**Date:** 2026-12-24
**Audience:** The agent with GPU runtime access (`jiit-gpu01` / PBS / Pixi RoboStack stack)
**Base:** `origin/build/foundation` at `156ac9e` (pull first; if newer commits exist, rebase this plan's edits onto them)
**Status:** Ready for implementation. This plan and the matching design/rule updates are now localized in the repository under `docs/` and `rules.md`; the GPU executor starts at Task A1. Task 0 is already done (see below).

## Goal

Turn the attempt-20 result from **0/3 seeds passing** into **3/3 seeds passing every existing gate**, then tag `v0.1.0`.

| Seed | Finished | Coverage (≥95%) | ATE RMSE (≤0.25 m) | Collisions | Maps | Final result |
|---|---:|---:|---:|---:|---|---|
| 11 | yes | 64.18% FAIL | 0.620 m FAIL | 0 | both saved | FAIL |
| 22 | yes | 82.45% FAIL | 0.783 m FAIL | 0 | both saved | FAIL |
| 33 | yes | 81.88% FAIL | 0.395 m FAIL | 0 | both saved | FAIL |

Attempt-20 artifacts: `docs/acceptance/attempt20/seed{11,22,33}/`; diagnosis: `failure.md` TEST-0065.

## Hard constraints

- **Gate values do not change:** 3 seeds, every seed `FINISHED`, coverage ≥95% of reference reachable free space, ATE RMSE ≤0.25 m, 0 collisions, both maps loadable, `map.png` + `replay.mp4` generated.
- **Robot-input isolation:** the robot stack may use only the known outer warehouse envelope (`x ∈ [-15.1, 15.1]`, `y ∈ [-25.0, 25.2]` m) and live sensor data. Never give any robot-stack node the reference map, reference reachable mask, shelf layout, or ground truth. `docs/acceptance/` and `navsimu_eval/reference/` are offline-only.
- **One localization system:** cuVSLAM remains the only SLAM/localizer. Wheel odometry/IMU are motion-consistency inputs at most; do not add AMCL, `slam_toolbox`, or a second SLAM.
- **Only project files inside the repo** may be changed. No edits to pinned external repositories. Log every test attempt in `failure.md` (append-only; use the next unused TEST-NNNN IDs after TEST-0065, plus keep TEST-0090 intact).
- **No new radial dead-zone mechanism** as a substitute for the envelope. Do not lower the coverage/ATE gates to get a pass.

## Confirmed root causes

1. **Coverage:** The 12 m no-frontier `dead_zones` in `mission_node.py` were created for doorway/exterior and zero-progress/invalid viewpoints. Even with the envelope clip already active, they retire 12 m circles of valid perimeter/interior viewpoints. Attempt 20: dead-zone counts 2/5/4; missed areas include left/top perimeter; much of the missed reachable area still had valid frontiers inside those retired circles.
2. **Localization:** Long-run map-side jumps/corrections dominate ATE; stable-camera checks at ~500 s were centimetre-accurate, but after 770–1350 s ATE reached 0.40–0.78 m. Seed 22 (62 tracking losses, 2 VO jumps) was worst. Shared-node contention (three seeds submitted concurrently) causes frame stalls/losses and makes results noisy.
3. **Measurement consistency:** Coverage evaluator uses `--robot-radius 0.35`, while Nav2 uses `global robot_radius 0.50`, `local robot_radius 0.45`, and a 0.45 m stop zone. Radius must describe the physical robot footprint consistently, not be tuned to pass.

---

## Task 0 — Documentation localization (DONE in repo, no executor action)

Already committed in the repository:

- `docs/plan-acceptance-recovery.md` — this plan.
- `docs/acceptance-recovery-design-addendum.md` — the rationale/addendum.
- `docs/design.md` — §5.6 now specifies cluster-only retirement with no radial dead zones and envelope-only exterior handling; §7 now specifies the physical-footprint evaluator radius and long-run replay validation.
- `docs/plan.md` — appended "Post-attempt-20 Recovery Addendum (2026-12-24)".
- `rules.md` — added no-radial-dead-zone, physical-radius, replay-validation, and sequential-run rules.

The executor does not need to reapply these changes. Old `failure.md` entries remain untouched; append new test IDs only.

---

## Workstream A — Coverage recovery (do this first)

### Task A1 — Prove where attempt 20 missed area

**Files:**
- Modify: `navsimu_ws/src/navsimu_eval/navsimu_eval/metrics.py`
- Modify: `navsimu_ws/src/navsimu_eval/test/test_metrics.py`
- Create: `scripts/coverage_diff.py`

**Implementation:**
1. In `metrics.py`, add
   `missed_reachable_components(final: OccupancyMap, reference: OccupancyMap, mask: np.ndarray) -> list[dict]`.
   - Sample the final map at reference cell centres, as `coverage_fraction` does.
   - `missed = mask & (sampled_final != FREE)`.
   - Label 8-connected components; return each component sorted by descending area with `area_m2`, `cells`, `bbox` (`x_min/x_max/y_min/y_max`), and `centroid_xy`.
   - Keep it pure, no ROS imports.
2. In `scripts/coverage_diff.py` (CLI args: `run_dir`, `--reference`, `--robot-radius`, `--out` JSON), load `<run_dir>/map.yaml`, reference YAML, compute `reachable_free_mask(reference, (0,0), robot_radius)`, write component summaries, and print the top components. Use only offline files.
3. Add a synthetic test: two missed regions (one 3×3, one 1×1) produce two components sorted by area, correct bbox/area, and exclude free cells outside the mask.
4. Run the script on all three archived attempt-20 seed directories with radius 0.35 and once with 0.45. Save outputs under `runs/coverage-diag/` (git-ignored) and record the finding in the task commit / `failure.md`.
5. **Decision gate:** if the missed areas are not near retired/dead-zone or exterior regions, stop and report before changing coverage logic.

**Why:** It converts the diagnosis into measured evidence and gives a before/after metric for every change.

### Task A2 — Replace radial dead zones with cluster-only retirement (the coverage fix)

**Files:**
- Modify: `navsimu_ws/src/navsimu_explorer/navsimu_explorer/mission_node.py`
- Modify: `navsimu_ws/src/navsimu_explorer/navsimu_explorer/mission_core.py`
- Modify: `navsimu_ws/src/navsimu_explorer/navsimu_explorer/frontier_core.py` (remove dead-zone API) and tests
- Modify: `navsimu_ws/src/navsimu_bringup/config/navsimu.yaml`
- Modify: `navsimu_ws/src/navsimu_explorer/test/test_frontier_core.py`, `test_mission_core.py`
- Modify: `navsimu_ws/src/navsimu_bringup/test/test_safety_config.py`

**Behavior to implement:**
1. **Delete radial dead-zone use from the mission.**
   - In `mission_node.py`, remove the `dead_zones` list and every creation/append/check/passing of it:
     - `_maybe_note_open_boundary_zone` (INF-beam detector must no longer add a 12 m exclusion; do not fail goals because of it),
     - `_fail_active_goal(reason='viewpoint became invalid')` (no zone append),
     - `_complete_success` zero-progress branch (no zone append),
     - `_viewpoint_in_dead_zone` and `_maybe_reconsider_active`'s `viewpoint in dead zone` check,
     - `_choose(...)` must call `choose_goal` without `dead_zones`.
   - Keep `blacklist` (1 m viewpoint radius) and keep `dead_frontier_cells`/`_ignored_frontier_mask`.
   - Keep `scan_topic` / `nonfinite_beam_fraction` only if still useful as a non-exclusion diagnostic log. If nothing uses the mission scan subscription after the cleanup, remove the subscription and `open_boundary_beam_fraction` from `navsimu.yaml`.
2. **Retirement rule after any unproductive or invalid goal:**
   - Add cluster cells of the failed/unproductive goal to `dead_frontier_cells` (existing behavior).
   - Add only that viewpoint `(x,y)` to the 1 m blacklist (existing behavior).
   - Add **no radius exclusion** around it.
   - Make this rule a small pure helper in `mission_core.py`, e.g.
     `goal_retirement(reason, viewpoint_xy, cluster_world_cells) -> {"frontier_cells": tuple, "blacklist_xy": (x,y)}`.
     Use it from `_fail_active_goal` and `_complete_success`. This lets tests prove no radial effect without ROS.
3. **Remove dead-zone API from `frontier_core.py`** (`dead_zones` parameters in `generate_viewpoints` / `choose_goal`, and the dead-zone exclusion in candidate generation). Replace old `test_dead_zone_removes_viewpoints` with cluster-retirement tests.
4. Keep the warehouse envelope clip exactly as already implemented and configured in `mapper.yaml`, `navsimu.yaml`, `mapper_core.py`, `frontier_core.py`, and `occupancy_mapper.py`. It is the only exterior boundary mechanism now.

**Tests to add:**
- `test_goal_retirement_has_no_radial_zone`: for both `zero-progress` and `viewpoint became invalid`, returned cluster cells equal the input and the only blacklist entry is the viewpoint itself; no 12 m component exists.
- `test_cluster_retirement_keeps_nearby_interior_goal`: build a clipped `PlanningGrid` with a doorway-adjacent frontier cluster and a legitimate interior cluster within 12 m; choose_goal gets a goal; retire the doorway cluster via `ignored_frontier`; next `choose_goal` still returns the interior goal (and a viewpoint not at the retired point). This is the key regression against attempt 20's trap.
- Run existing envelope-clip tests and safety-config tests; update config assertions if `open_boundary_beam_fraction` is removed.

**Acceptance:** `pixi run python -m pytest -q` (or repo `.venv` equivalent) passes with the new tests; no `dead_zones`/12 m exclusion remains in runtime code/config; envelope clipping tests still pass.

### Task A3 — Make the coverage robot radius physically consistent

**Files:** `scripts/run_acceptance.py`, `docs/design.md`, `navsimu_ws/src/navsimu_bringup/config/navsimu.yaml`/`nav2_params.yaml` comments, `navsimu_eval/reference/README.md` if needed.

**Steps:**
1. Read the generated J100 URDF/SDF and chassis/camera/LiDAR/fender collision geometry; compute the physical horizontal footprint circumscribed radius about `base_link` (or use the documented robot footprint from Clearpath if available). Do not use planner safety inflation as the physical radius.
2. Record the measured footprint and chosen evaluator `robot_radius` in `docs/design.md`. If it is not 0.35, update the default in `scripts/run_acceptance.py` (`--robot-radius`) and any acceptance invocation, and recompute the reference README reachable-cell count.
3. Do not change the radius merely to raise coverage. If the measurement is ambiguous, keep the existing radius and report the ambiguity.

**Testing:** run the evaluator on a synthetic perfect map to confirm coverage 1.0; log the reference mask cell counts for the chosen radius.

### Task A4 — One diagnostic seed with the dead-zone fix

Run one seed (prefer seed 11, the worst coverage) on the GPU host with dedicated resources and no other NaviSimu jobs. Use `scripts/run_acceptance.py --seeds 11 ...` or the cluster PBS workflow. Evaluate and run `scripts/coverage_diff.py`.

**Acceptance gate for this task:**
- Judgment outcome `FINISHED`, 0 collisions, maps saved.
- `coverage_diff.py` has no unexplained missed components; coverage should be ≥95%.
- If coverage is still <95%, fix the specific cause shown by the diff (e.g. remaining invalid `dead_frontier_cells`, planning clearance/robot persistence, cleanup behavior). Do not reintroduce a radial exclusion or lower the threshold.
- Log the result in `failure.md` under the next unused test ID (expected TEST-0066).

---

## Workstream B — Localization recovery

### Task B1 — Remove concurrent-run noise

**Files/process:** `scripts/cluster/run_acceptance_gpu.pbs`; documentation in `README.md` or `docs/acceptance/README`.

**Steps:**
1. Never submit the three seeds concurrently again. Run one PBS job at a time and wait for it to finish before submitting the next, or run all three sequentially in one job with a walltime long enough for the sum.
2. Use the job's CPU allocation (`--ncpus=4` as in the PBS header); do not override to 1 CPU while three jobs share the node.
3. Record the host load in the test log entry. The acceptance result is only meaningful when the runtime is not starved.

**Expected effect:** seed 22's 62 tracking losses and worst ATE should drop substantially; if ATE still fails, proceed to B2. Do not treat cleaner load as a change to the algorithm.

### Task B2 — Offline cuVSLAM replay experiments

**Existing tools to reuse:** `scripts/cluster/replay_phase0.py` and `scripts/cluster/run_phase0_gpu.pbs`; `navsimu_eval/test/test_replay.py`; `cuvslam_adapter.py` already exposes `use_slam`, `slam_sync_mode`, `async_sba`, `use_motion_model`, `use_imu`, `slam_max_map_size`, etc.

**B2.1 — Capture one long diagnostic bag**
- Add an optional recording path for a diagnostic full mission (not enabled for normal acceptance): start `ros2 bag record` before the mission and stop it after the mission writes `summary.json`.
- Record to `<run_dir>/bags/sensors` in MCAP zstd: `/clock`, `/navsimu/camera/rgb`, `/navsimu/camera/depth`, `/navsimu/camera/info`, `/navsimu/imu`, `/tf_static`, `/navsimu/ground_truth/pose`. Ground truth in this bag is evaluation-only; it is outside the robot input path.
- Record at least one full representative run that contains tracking losses/map jumps. Full raw RGB-D at 30 Hz is large: check free disk first, store bags under git-ignored `runs/`, and keep only one or two long bags. Never commit bag data.
- The existing `replay_phase0.py` already reads MCAP, republishes `/tf_static`, and expects `/navsimu/ground_truth/pose`; reuse it.

**B2.2 — Extend the replay runner for A/B settings**
- Add repeatable `--adapter-param KEY:=VALUE` to `scripts/cluster/replay_phase0.py`; forward each as `-p KEY:=VALUE` in the adapter subprocess arguments. Keep `--rate` and `--timeout`.
- Save `error_timeseries.csv` with `t_sim, est_x, est_y, gt_x, gt_y, error_m, yaw_error_rad`, and parse the adapter log's summary `vo_jumps`/`map_jumps` plus the existing `stats.json` fields (`ate_rmse_m_raw`, status counts, max error).
- Add a pure parser test (e.g. in `navsimu_eval/test/test_replay.py`) for the jump-summary/time-series helper, if a helper is extracted.

**B2.3 — Run the matrix on the same bag (GPU host)**

Change one setting at a time; all runs use the same bag and same playback rate. Do not edit `cuvslam.yaml` until a winner is chosen.

| Run | Override(s) | Purpose |
|---|---|---|
| baseline | current YAML (`use_slam true`, `async_sba true`, `slam_sync_mode false`, `use_motion_model true`, `use_imu false`) | Reference ATE/jumps/losses |
| B4 | `slam_sync_mode:=true` | Blocking/deterministic SLAM processing; may reduce out-of-order corrections |
| B5 | `async_sba:=false` | Fewer background update races |
| B6 | `use_slam:=false` | Diagnostic only: quantify VO drift without loop closure/map jumps |
| B7 | `use_motion_model:=false` | Check whether the motion model contributes to drift |
| B8 | playback `--rate 0.5` (baseline settings) | Separate processing latency from data/algorithm effects; not a production config |

**Ground-constraint / planar pose:** inspect the installed cuVSLAM 17.0.1 API (`dir(cuvslam.Odometry.Config)`, `dir(vslam.core.Slam)` or equivalent) first. Test a ground/planar constraint **only if the API exposes it**; if it does not, record "not exposed" and move on. Do not invent a parameter. Do not retry `use_imu=true` from this plan unless the timing issue is separately fixed.

**B2.4 — Select and validate**
- Select a production candidate only if it lowers ATE RMSE and map-jump count without failing to track or losing frames. `use_slam=false` and slow playback are diagnostics, not production candidates unless separately justified.
- Apply the winning supported setting in `navsimu_ws/src/navsimu_bringup/config/cuvslam.yaml`, add an assertion in the config test (`test_safety_config.py` or a new `test_cuvslam_config.py`), and re-run the winning replay once to confirm.
- Log all replay results (settings, ATE, jumps, tracking fraction) in `failure.md` under new IDs.

### Task B3 — Decision point if replay cannot reach ATE ≤0.25 m

If no supported cuVSLAM setting brings the long-run replay ATE into range:
1. Stop and report the per-run evidence and the API limits found.
2. Do **not** add a second SLAM or relax the gate.
3. Propose a design amendment for a single planar pose-graph smoother that fuses cuVSLAM keyframe poses/loop closures with wheel-odometry/IMU planar motion constraints (cuVSLAM remains the visual source). That is a separate approval/design step; do not silently implement it inside this recovery plan.

### Task B4 — Final sequential acceptance

Only after A4 confirms coverage and B2/clean-load results are stable:

1. Pull/rebase `build/foundation`; ensure only one acceptance job runs at a time.
2. Run seeds 11, 22, 33 sequentially with the final config. Use `scripts/cluster/run_acceptance_gpu.pbs` with 4 CPUs/1 GPU and a fresh `RUN_TAG`, one job per seed or one job sequentially.
3. Expected for every seed:
   - `FINISHED`, 0 collisions, both maps saved, `map.png` + `replay.mp4` generated;
   - coverage ≥95%;
   - ATE RMSE ≤0.25 m.
4. Log each seed/attempt in `failure.md`; archive outputs under `docs/acceptance/attemptXX/`; update `README.md` and `CHANGELOG.md` to state the final outcome and configuration (including evaluator radius and chosen cuVSLAM settings).
5. If any gate fails: do not tag. Record the failure, run `coverage_diff.py` (coverage) or replay analysis (ATE), and iterate from the failing evidence.

## Task C — Release closeout

When all three seeds pass:

- Confirm `pixi run python -m pytest -q` (all tests), `compileall`, YAML parse, and acceptance artifacts exist.
- Commit with the final test records; ensure working tree is clean.
- Merge/tag as the existing rules prescribe: release tag **`v0.1.0`** only now, annotated on the passing commit. Push branch and tag to `origin`.
- Update `README.md` status: latest attempt results, chosen settings, coverage radius, envelope note, and no remaining failed gates.

---

## File map for the GPU agent

| Area | Files |
|---|---|
| Dead-zone removal | `navsimu_explorer/mission_node.py`, `mission_core.py`, `frontier_core.py`, tests, `navsimu_bringup/config/navsimu.yaml` |
| Coverage diagnostic | `navsimu_eval/metrics.py`, `navsimu_eval/test/test_metrics.py`, `scripts/coverage_diff.py` |
| Radius consistency | `scripts/run_acceptance.py`, `docs/design.md`, reference README if radius changes |
| Replay | `scripts/cluster/replay_phase0.py`, optional bag-capture hook in `scripts/run_acceptance.py`/PBS script, `test_replay.py`, `cuvslam.yaml` only after winner |
| Acceptance | `scripts/cluster/run_acceptance_gpu.pbs`, `docs/acceptance/attemptXX/`, `failure.md`, `README.md`, `CHANGELOG.md` |

## Stop conditions

Stop and report rather than improvising if:

- the coverage diagnostic shows missed area is not explained by dead zones/radius;
- no supported cuVSLAM setting reduces ATE to range without tracking loss (B3 requires design approval);
- a test needs a reference map inside the robot stack, a second SLAM system, or a lowered gate;
- GPU/disk resources are insufficient to capture a diagnostic bag.
