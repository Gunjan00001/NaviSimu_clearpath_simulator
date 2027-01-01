# Localization Recovery Plan — Single Planar Pose-Graph Smoother

**Date:** 2026-12-26
**Status:** APPROVED 2026-12-26 by user instruction ("fetch the latest from git and implement that plan"); Tasks 0–4 complete (replay gates TEST-0086–0088 pass), **Task 5 complete — ACCEPTANCE PASS 3/3 sequential non-headless seeds (TEST-0150–0152, archived `docs/acceptance/attempt23/`)**; post-acceptance follow-up fixes TEST-0140/0142/0145/0146/0148 (mapper obstacle persistence, no grid warping, halo sealing, bounded cleanup, frontier-proximity viewpoint ranking) included in final config. Final held-out oldbag full replay PASSED (TEST-0153: REPLAY_OK, ATE 0.2341 m ≤0.25, tracking 0.9999, 207 accepted / 1,668 rejected, limiter respected); annotated `v0.1.0` tagged. **Amendment 2026-12-30 (user-approved):** `slam_accept_xy_m` retuned 0.30 → 0.50 m after TEST-0117 live evidence showed a true 0.304 m raw-SLAM loop-closure correction rejected by 0.004 m at the 0.30 m edge, permanently locking SLAM out; 8.7–10 m false closures remain rejected by >17×. Yaw gate 0.10 rad, pending bounds, limiter rates, acceptance gates, evaluator radius 0.31 m, seeds and RTF cap 0.15 are unchanged. **Amendment 2026-12-30 (TEST-0120/0123, tightening):** after TEST-0119 live diag16 showed raw cuVSLAM SLAM drifting smoothly 1.67 m / ~5° while raw VO stayed 0.22 m RMSE, the smoother adds an independent relative-motion dead-reckoned chain (allowed VO/wheel/gyro factors only) and rejects SLAM candidates outside `0.25 m / 0.03 rad` of DR (tightened from `0.55 m / 0.05 rad` by TEST-0123 after TEST-0122 diag17b accepted persistent 0.30–0.43 m corrupted raw-SLAM offsets once the window cleared) or whose 20-node displacement disagrees with DR by `>0.08 m / 0.05 rad`; gyro yaw sigma is tightened to `1e-5` rad (bag wheel+gyro DR yaw error ≤0.3° over 1834 s) and the SLAM translation sigma to `0.20 m`. All gates (including the 0.50 m / 0.10 rad graph gate), pending/limiter bounds, seeds, evaluator radius 0.31 m, and RTF cap 0.15 are unchanged. Approval of this plan is approval of the design amendment described in §2 and in `docs/acceptance-recovery-b3-report.md`.
**Audience:** GPU runtime agent (`jiit-gpu01` / PBS / Pixi RoboStack stack)
**Base:** `origin/build/foundation` at `087b6a0` (pull/rebase first)
**Supersedes:** the B3 "stop / no supported cuVSLAM setting" endpoint in `docs/plan-acceptance-recovery.md` as the path to `v0.1.0`. The B3 stop evidence, gates, envelope, cluster-only retirement, RTF cap, and all append-only test logs remain valid and unchanged.

## 1. Why a new plan

Latest evidence (`docs/acceptance-recovery-b3-report.md`, TEST-0065–TEST-0079):

- Best/latest live runs still fail both hard gates: coverage **71.6–82.5%** (<95%), ATE **0.40–2.59 m** (>0.25 m), though all completed safely with 0 collisions, maps saved, and map/replay outputs.
- cuVSLAM 17.0.1 RGB-D-only raw visual odometry drifts **4.77 m** over ~1900 simulated seconds.
- cuVSLAM SLAM loop corrections produce false closures / map warps of **~8.7–10 m**; 10–18 map jumps per run. A replay-selected setting (`slam_sync_mode=true`, ATE 0.106 m in half-rate replay) blocked the live single-core adapter (483–1213 tracking losses at uncapped RTF; 36 losses and ATE 2.594 m even capped).
- All supported cuVSLAM 17.0.1 tuning knobs are exhausted. The Python API does not expose loop-closure rejection, wheel/IMU planar factors, or an external smooth trajectory.
- Existing exploration, mapping, safety, and evaluation fixes are not the blocker: attempt 22a's ground-truth path covered the warehouse; low coverage was dominated by the warped map.

**Goal:** add one planar pose-graph smoother as the localization output stage, keep cuVSLAM as the only visual SLAM, make long-run pose stable without 10 m map warnings, then pass **3/3 sequential acceptance seeds** and tag `v0.1.0`.

## 2. Design amendment (to approve)

### 2.1 Single localization pipeline

- `cuvslam_adapter` remains the **only localization node** and the **only publisher of `map → odom` and `odom → base_link`**. No new TF publisher, no second SLAM, no AMCL, no `slam_toolbox`.
- cuVSLAM remains the only **visual SLAM** source: its raw visual odometry gives the continuous `odom → base_link` motion; its raw SLAM pose gives candidate map/loop observations.
- Wheel odometry (`/navsimu/wheel_odom`) and planar IMU yaw-rate are allowed **only as relative-motion constraints inside the adapter's planar pose graph**. They do not publish pose or TF.
- The smoother is pure logic in `navsimu_explorer` and runs inside the adapter callback path, replacing the raw SLAM pose output when enabled. No new dependency: NumPy/SciPy only.
- No ground truth, reference map, or evaluation-only topic may enter the robot stack or the graph; replay ground truth is for measuring error only.

### 2.2 Graph

- State per node: 2D pose `(x, y, yaw)` in the start-anchored `map` frame. `z`, roll, and pitch are fixed to the spawn plane. First node is fixed at `(0, 0, 0)`.
- Create a node when the robot has moved `node_spacing_m` (starting 0.5 m) or `node_max_dt_s` (starting 1.0 s simulated) since the previous node.
- Factors:
  1. **Visual-odometry relative factor** between consecutive nodes from cuVSLAM raw `odom` pose increments.
  2. **Wheel-odometry relative factor** between consecutive nodes from `/navsimu/wheel_odom` increments at the node timestamps. Use only when timestamps are fresh/paired; drop the factor for an interval rather than reuse stale data.
  3. **IMU yaw-rate factor**: integrate gyro z between node timestamps and add relative-yaw factor. Confirm gyro axis/sign from the J100 URDF and offline bag before enabling; do not feed IMU into the cuVSLAM rig (`use_imu: false` stays).
  4. **Candidate cuVSLAM SLAM pose observation** at each node, from the origin-aligned raw SLAM pose (existing `SlamOriginAligner` output):
     - First compute its innovation against the current graph prediction (with motion propagation from the last optimized node).
     - **Hard gate:** accept only if translation ≤ `slam_accept_xy_m` (starting 0.30 m; user-approved production value **0.50 m** from 2026-12-30 per TEST-0117/0118) and yaw ≤ `slam_accept_yaw_rad` (starting 0.10 rad). A 10 m false closure is rejected; a small correction consistent with wheel/VO is accepted.
     - **Relative-motion consistency guard (TEST-0120 tightening):** maintain an independent dead-reckoned chain from the allowed relative VO/wheel/gyro factors only (never SLAM). Reject the candidate if it is farther than `0.25 m` / `0.03 rad` from DR (user-visible tightening revised from `0.55 m` / `0.05 rad` by TEST-0123 after TEST-0122), or if its displacement over the last `20` nodes differs from the DR displacement over the same window by more than `0.08 m` / `0.05 rad`. This rejects smooth raw-SLAM warps (TEST-0119) while accepting accurate SLAM and gated loop closures; it adds rejection only and never relaxes the 0.50 m / 0.10 rad gate.
     - Accepted observations become unary pose factors with a Huber robust loss; rejected observations are logged and never touch the graph.
     - Tune thresholds on a development bag only; freeze before a held-out bag/live test. If no threshold rejects false closures while accepting useful ones, stop and report — do not widen the gates.
- Solve with a sparse Gauss-Newton/Levenberg step using SciPy (`scipy.sparse`), fixing node 0, starting at ≤5 iterations on node add / `optimize_period_s`. Bearings only from odometry/IMU/SLAM candidates — never from scan/reference data.
- Pose output per camera frame:
  - `T_odom_base` stays cuVSLAM raw visual odometry.
  - `T_map_base_smooth` = latest optimized graph pose propagated to the current frame using the visual-odometry increment since the last node.
  - Publish `map → odom = T_map_base_smooth @ inverse(T_odom_base)`, `map → base_link` chain accordingly, `/navsimu/localization/slam_pose`, `vo_pose`, `/odometry`, and status exactly as today.
  - **Continuous correction limiter:** clamp the per-frame change of the published `map → odom` translation/yaw to configured rates (starting 0.15 m/s and 0.15 rad/s simulated). If the pending correction exceeds `max_pending_xy_m` (starting 0.75 m) or has not drained within `max_pending_time_s` (starting 5 s simulated), reject the newest candidate loop factor, re-optimize, and log; if still inconsistent, mark localization `LOST` so Nav2 stops. Never publish a sudden multi-metre map jump.
- Diagnostics required in the adapter log/summary: accepted/rejected SLAM observations with innovation size, node count, optimize time/iters, graph residual, published correction per frame, pending correction, raw cuVSLAM map-jump count (for comparison), and tracking losses.

### 2.3 Production cuVSLAM mode with the smoother

- Use **asynchronous** cuVSLAM SLAM (`slam_sync_mode: false`) so the adapter never blocks on SLAM; keep `use_imu: false`, `use_slam: true`, `async_sba: true`, `use_motion_model: true`, `slam_planar_constraints: false` as the starting config.
- Keep non-headless execution and `real_time_factor: 0.15` (already verified to keep frame delivery stable) and the 0.31 m physical evaluator radius.
- Do not use `slam_sync_mode: true` for live runs.

## 3. Task 0 — Approval and documentation (before code)

**Status:** approval gate satisfied on 2026-12-26; this historical task section was completed before implementation proceeded.

After approval:

- Update `docs/design.md`:
  - localization section: cuVSLAM remains sole visual SLAM / sole TF owner; add the planar pose-graph smoother stage, its allowed inputs (relative wheel/IMU factors, gated SLAM observations), and the correction limiter;
  - canonical topic table: `/navsimu/wheel_odom` changes from "diagnostics only" to "smoother relative-motion input; no TF authority";
  - append this plan's gates and keep trial counts.
- Update `rules.md`: replace "no wheel-odometry pose authority" wording with "wheel odometry and IMU allowed only as planar factors inside the adapter's single pose-graph smoother; no separate localizer/TF publisher". All isolation and gate rules stay.
- Append a section to `docs/plan.md` pointing to this plan.
- Keep the previous accepted recovery plan and B3 report intact as history.

**Approval gate:** user approves this plan (and the design amendment in §2). Implementation begins only after approval.

## 4. Task 1 — Bag recording must include wheel odometry

**Problem:** the retained 44 GiB diagnostic bags contain RGB, depth, camera info, IMU, `/clock`, `/tf_static`, and ground truth, but **not `/navsimu/wheel_odom`**. Wheel factors cannot be validated from that bag alone.

**Files:** `scripts/run_acceptance.py` (bag topic list), `docs/design.md`/`README.md` bag-topic notes, optional replay-case scripts.

**Steps:**
1. Add `/navsimu/wheel_odom` to the `--record-bag` topic list in `scripts/run_acceptance.py` (keep existing topics; keep bag git-ignored under `runs/`). Add a test/assertion if a bag-topic list helper exists.
2. Validate the existing 44 GiB bag first for the parts it supports: VO + gyro + SLAM-pose gating + TF continuity with wheel factor disabled. Record that result; do not claim the wheel path is validated from it.
3. Capture **one new long diagnostic bag** on the GPU cluster with `--record-bag` after the wheel topic is added: non-headless, RTF cap 0.15, envelope + cluster-only retirement, pose graph disabled or enabled for logging only. Expected ~44–46 GiB and several hours wall; verify disk before starting and keep the bag under git-ignored `runs/`.
4. Verify `ros2 bag info` lists `/navsimu/wheel_odom` with a plausible message count (~thousands, not zero) and timestamps overlapping camera frames.
5. Log the capture in `failure.md` (append-only).

## 5. Task 2 — Pure planar pose-graph core and tests

**Files:**
- Create `navsimu_ws/src/navsimu_explorer/navsimu_explorer/pose_graph.py` (pure NumPy/SciPy, no rclpy imports).
- Create `navsimu_ws/src/navsimu_explorer/test/test_pose_graph.py`.
- Add `pose_graph` parameters to `navsimu_ws/src/navsimu_bringup/config/cuvslam.yaml` (all starting values above, disabled by default until replay proof).

**Interfaces (names may be adjusted only with a recorded ruling):**
- `Pose2D(x, y, yaw)`, `compose_pose`, `inverse_pose`, `relative_pose`, `wrap_angle`.
- `PoseGraphConfig` dataclass with all node/factor/gate/limiter settings.
- `PlanarPoseGraphSmoother`:
  - `add_node(stamp_s, vo_pose, wheel_pose_or_none, gyro_yaw_delta_or_none, slam_candidate_or_none)` → node id; adds VO/wheel/gyro edges; applies SLAM candidate gate and records accept/reject.
  - `optimize()` → dict stats (`iterations`, `cost`, `residual`, `optimize_time_s`).
  - `current_map_pose(odom_pose)` → smoothed `Pose2D` at the current frame via last-node propagation and the correction limiter.
  - diagnostics properties (`accepted_slam`, `rejected_slam`, `pending_xy`, etc.).
- Keep all robotics math pure so it runs without ROS/Gazebo.

**Tests to write (at minimum):**
1. `test_se2_roundtrip`: compose/invert/relative identity and inverse consistency.
2. `test_fixed_origin_and_vo_only_chain`: exact VO factors → exact graph poses and propagated frame pose.
3. `test_noisy_vo_plus_accurate_wheel_limits_drift`: simulated 1000 m loop with growing VO drift + accurate relative wheel odom; graph ATE stays bounded by the wheel factor, not the VO drift.
4. `test_gyro_yaw_factor_constrains_heading_drift`: corrupt VO yaw drift; gyro yaw edge keeps heading within bound.
5. `test_false_10m_slam_pose_rejected`: graph moving normally + SLAM candidate 10 m away → rejected, node poses and output TF unchanged.
6. `test_consistent_small_slam_observation_accepted_and_smooths`: true small/drift-correcting observation passes gate, contributes, and correction limiter caps per-frame output change.
7. `test_persistent_uncorrectable_correction_marks_untrusted`: pending correction beyond bound/time → candidate rejected and status/report indicates inconsistency.
8. `test_missing_wheel_or_gyro_factor_does_not_use_stale_data`: no factor added; graph still optimizes from remaining inputs.
9. `test_no_ground_truth_or_scan_inputs`: module imports/exposes only VO/wheel/gyro/SLAM-candidate inputs (code/test guard).
10. `test_optimizer_speed`: 2000-node/6000-factor synthetic graph optimizes in the configured budget on the CPU (print timing; do not assert machine-specific hard limit in unit tests without calibration).

Run locally with the repo `.venv` or `pixi run python -m pytest -q`; expected all previous tests plus new ones pass. Commit and log results in `failure.md` under new IDs (next after TEST-0090 / current latest remote ID; never reuse an ID).

## 6. Task 3 — Integrate the smoother into the adapter

**Files:** `navsimu_explorer/cuvslam_adapter.py`, `navsimu_bringup/config/cuvslam.yaml`, `navsimu_bringup/launch/` only if a new parameter must be forwarded, tests/config tests.

**Steps:**
1. Add adapter parameters (defaults from `cuvslam.yaml`): `pose_graph_enabled`, node spacing/time, sigmas, gate thresholds, Huber delta, iterations, optimize period, correction rate/pending limits. `use_slam` remains true; `slam_sync_mode` must be `false` for production with pose graph (add config test).
2. Subscribe `/navsimu/wheel_odom` (reliable) in the adapter with parameters `wheel_odom_topic`; convert its pose increments to planar relative measurements between node timestamps. Bounds/validation: reject non-finite/out-of-order samples; ignore intervals with no fresh sample; log counts.
3. Tap the existing `/navsimu/imu` buffered samples into a separate gyro-yaw integrator for node intervals. Do **not** add the IMU to the cuVSLAM rig; `use_imu` stays false. Confirm frame axis/sign in offline bag first (test with known straight/turn segments and wheel yaw).
4. In `_on_track_timer` on each processed RGB-D pair:
   - Feed `t_odom_base` (raw VO), wheel increment, gyro increment, and raw aligned SLAM candidate into the smoother at node boundaries.
   - If pose graph enabled: use `smoother.current_map_pose(t_odom_base)` for published `/navsimu/localization/slam_pose` and TF; keep raw VO for `/vo_pose` and `odom→base`.
   - If disabled: preserve the exact existing `SlamOriginAligner` path for A/B replay.
   - Never publish raw SLAM pose/TF while the smoother is active.
5. Preserve startup keyframe gate, TF refresh, stale-pose behavior, `LocalizationHealth`, map-save service, QoS, and MultiThreadedExecutor. If smoother output is untrusted/unavailable after startup, do not fall back to raw jumps; mark `LOST` so mission pauses/stops.
6. Add config/unit tests: default pose-graph params parse, `slam_sync_mode: false` when pose graph enabled, no second TF broadcaster, wheel topic subscription parameter. Add a pure integration test of the update helper if refactored out of rclpy.

## 7. Task 4 — Offline replay A/B gates (before live acceptance)

Use the existing `scripts/cluster/replay_phase0.py` with the same bag and playback rate that avoids frame starvation (rate 0.5 as established). Ground truth in the bag is for metric calculation only.

**Experiments (same bag, one change at a time):**
- `pose_graph_enabled:=false` baseline on the new bag (must reproduce the known drift/jump behaviour).
- `pose_graph_enabled:=true` with VO + wheel + gyro + gated SLAM candidates.
- Diagnostic ablations to explain the result, not production candidates unless justified:
  - wheel factor disabled (on the old 44 GiB bag and new bag);
  - SLAM candidate gate disabled/reduced (to show raw false closures return);
  - gyro disabled.
- Repeat the winner on a second held-out bag or second seed bag if available; tune gates on one bag only, freeze.

**Required replay gates:**
- full-bag ATE RMSE **≤ 0.25 m** (same `ate_rmse` calculation; report early/late-window ATE too);
- no tracking-loss cascade; tracking remains effectively continuous (same acceptance as existing replay stats);
- zero frame loss/starvation attributable to the smoother; optimizer wall time fits the live RTF 0.15 budget (report optimize ms/update);
- accepted SLAM observations consistent; false 10 m closure candidates rejected (diagnostic count evidence);
- published `map → odom` per-frame change never exceeds the configured limiter and no multi-metre jump reaches TF/pose;
- no ground truth/reference/scan-bearing data consumed by the graph.

If gates fail, debug on the bag with tests before running live. If no gate setting both accepts useful corrections and rejects false closures on held-out data, stop and report (do not add a second SLAM or relax gates).

## 8. Task 5 — One live diagnostic seed, then three acceptance seeds

1. Start one non-headless GPU diagnostic run, seed 11, RTF cap 0.15, pose graph enabled, sequential with no other NaviSimu acceptance jobs, after replay gates pass.
2. Inspect `summary.json`, `report.json`, `coverage_diff.py`, and adapter pose-graph diagnostics:
   - expected `FINISHED`, 0 collisions, coverage ≥95%, ATE ≤0.25 m, no severe map-jump warnings/warps;
   - if residual coverage misses remain, use `coverage_diff.py` to identify whether they are mapping/warp artifacts or real missed areas; fix the specific cause, never reintroduce radial dead zones.
3. Only after one seed passes, run seeds **11, 22, 33 sequentially** with a fresh `RUN_TAG`, same config, non-headless, RTF 0.15. Every seed must pass every existing gate; run sequential PBS jobs (or one job with enough walltime) and never overlap seeds.
4. Archive outputs under `docs/acceptance/attemptXX/`; append every run result to `failure.md`; update `README.md`/`CHANGELOG.md`. If a gate fails, record and iterate from evidence.

## 9. Task 6 — Release closeout

When all three sequential seeds pass every hard gate:

- Run tests (`pixi run python -m pytest -q` or workspace equivalent), compileall, YAML parse.
- Ensure working tree has only intended files, commit final test/document updates.
- Tag annotated **`v0.1.0`** on the passing commit only, push branch/tag to origin.
- Update `README.md` final status (per-seed results, selected pose-graph config, evaluator radius, envelope, replay evidence) and `CHANGELOG.md`; keep all prior failure history.
- If any seed fails, do not tag; log the failure and return to the owning task with a regression test/config/diagnostic.

## 10. File map / deliverables

| Area | Files |
|---|---|
| Proposal/approval docs | `docs/plan-localization-pose-graph.md`, `docs/design.md`, `docs/plan.md`, `rules.md` |
| Bag capture | `scripts/run_acceptance.py`, `scripts/cluster/run_acceptance_gpu.pbs`/replay job scripts as needed |
| Pure pose graph | `navsimu_explorer/pose_graph.py`, `navsimu_explorer/test/test_pose_graph.py` |
| Adapter integration | `navsimu_explorer/cuvslam_adapter.py`, `navsimu_bringup/config/cuvslam.yaml`, config tests |
| Replay evidence | `scripts/cluster/replay_phase0.py`, `failure.md`, `runs/replay-*` (git-ignored), optional `docs/acceptance/` |
| Final acceptance | `scripts/run_acceptance.py`, PBS scripts, `docs/acceptance/attemptXX/`, `failure.md`, `README.md`, `CHANGELOG.md` |

## 11. Explicit non-goals and stop conditions

- No second SLAM/localization stack, no AMCL/slam_toolbox, no external pose source, no reference map/GT on the robot.
- No change to gates, seed count, evaluator footprint-radius definition, envelope, cluster-only retirement, safety chain, or non-headless RTF 0.15 unless evidence forces a separately documented design change.
- Stop and report if:
  - wheel odometry itself is too inaccurate and no allowed relative constraint can meet ATE;
  - no gate setting rejects false closures on a held-out bag;
  - pose-graph optimization cannot fit the live RTF budget;
  - live single-seed run fails a hard gate after offline pass (diagnose before rerunning, do not lower gates).
