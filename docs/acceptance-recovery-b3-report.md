# Acceptance Recovery Plan — B3 Stop Report (2026-12-26)

**Decision: STOP under `docs/plan-acceptance-recovery.md` Task B3.** No supported cuVSLAM 17.0.1
setting passes live non-headless acceptance on this cluster without tracking loss or long-run map
drift. `v0.1.0` is **not tagged**. Planar pose-graph smoothing requires a design amendment and
approval; it has **not** been implemented.

## Live non-headless acceptance results

All runs used the robot stack only from live sensors plus the known outer warehouse envelope, cuVSLAM
as sole localizer, eval-only GT, 0.31 m physical-footprint evaluator radius, and unchanged gates
(FINISHED, coverage >=95%, ATE <=0.25 m, 0 collisions, both maps loadable, `map.png` + `replay.mp4`).

| Attempt / test | Config | Seed(s) | Terminal | Coverage | ATE RMSE | Losses | Notes |
|---|---|---|---:|---|---:|---:|---|
| Attempt 20 (TEST-0065) | baseline: async SBA, async SLAM, RGB-D only | 11/22/33 | FINISHED x3 | 64.18/82.45/81.88% | 0.620/0.783/0.395 m | 5/62/11 | 0 collisions; maps/outputs OK; failed coverage + ATE |
| Attempt 21 (TEST-0076) | `slam_sync_mode=true`, uncapped RTF 0.37-0.46 | 11/22/33 | FAILED_SAFE/INCOMPLETE/INCOMPLETE | 64.86/37.73/40.48% | 0.690/0.590/0.578 m | 483/1213/1018 | sync SLAM blocks single-core adapter at 11-14 fps wall; PAUSE_RECOVERY churn |
| Attempt 22a (TEST-0078) | RTF cap 0.15, `async_sba=false`, `slam_sync_mode=false` | 11 | INCOMPLETE | 77.12% | 2.352 m | 7 | tracking clean (57.3k pairs, 2 RGB drops); 13 map jumps, 10 m false closure at t=1750, final map err 7.43 m, raw VO drift 4.77 m; coverage misses = warped map |
| Attempt 22b (TEST-0079) | RTF cap 0.15, `async_sba=true`, `slam_sync_mode=true` | 11 | INCOMPLETE | 71.61% | 2.594 m | 36 | 10 map jumps; final map `(-10.59,-2.12)` vs VO `(-2.37,0.71)` (~8.7 m); still stalled by sync SLAM at loop closures; save took 1080 s wall |

All attempt-21/22 runs had **0 collisions**, both native/occupancy maps saved, and generated
`map.png` + `replay.mp4`; failed termination/coverage/localization gates. Archives:
`docs/acceptance/attempt21/` (3 seeds), `docs/acceptance/attempt22/` (two capped retests).

## Offline full-bag replay A/B (44 GiB MCAP from the seed-11 live run)

Rate 1.0 was invalid (shared-A100 adapter sustains ~9-11 fps wall; rate 1.0 delivers 5.66 pairs/s
wall? — the adapter could not keep every frame and diverged, TEST-0071). Rate 0.5 (2.83 pairs/s
wall) was lossless, full 1987.8 s simulated, ~60k pairs/run (TEST-0072-0075):

| Candidate (one change) | ATE RMSE | Max | Map jumps | VO jumps | Tracking | Frame drops | Decision |
|---|---:|---:|---:|---:|---:|---:|---|
| baseline (async SBA, async SLAM) | 0.3615 m | 0.614 m | 16 | 0 | 99.96% | 11/60,011 | replay fails ATE; live attempt 20 fails |
| `slam_sync_mode=true` | **0.1062 m** (confirm 0.2473 m) | 0.435 m | 15 | 1 | 99.96% | 17/60,017 | replay pass; live attempt 21/22b fail |
| `async_sba=false` | 0.2058 m | 0.777 m | 18 | 0 | 99.98% | 18/60,018 | replay pass; live attempt 22a fails |
| `slam_planar_constraints=true` | 16.3899 m | 24.55 m | 27 | 11 | 99.11% | 174/56,574 | rejected |
| `use_motion_model=false` | 1.3860 m | 2.127 m | 45 | 8 | 99.93% | 15/60,015 | rejected |
| `use_slam=false` (diagnostic prefix) | 0.1754 m | 0.359 m | 0 | 0 | 100% | 1/25,501 | pure VO; live raw VO drift 4.77 m, not a production candidate |
| baseline rate 0.25 (diagnostic prefix) | 0.2041 m | 0.64 m | 13 | 1 | 100% | 0/25,500 | no frame loss; async SLAM timing sensitivity only |

No single supported setting both eliminates long-run map jumps and passes live ATE. Non-headless RTF
was capped to `real_time_factor: 0.15` in `bringup.yaml` (generated-world patch in `sim.launch.py`)
after TEST-0077/0078 showed uncapped RTF 0.35-0.46 starves the single-core adapter; the cap fixed
frame loss (7 losses, 2 RGB drops) but exposed the remaining SLAM false-loop-closure/map-drift
failure. GT paths in attempt 22a traversed the full warehouse (x [-13.9,13.5], y [-23.8,24.1]), so
the 71-77% occupancy coverage is dominated by map warping, not unvisited floor; the 1800 s simulated
deadline also ended both runs `INCOMPLETE` while goals remained.

## cuVSLAM 17.0.1 API limits found

- Exposed and tested: `OdometryConfig.async_sba`, `use_motion_model`; `SlamConfig.sync_mode`,
  `planar_constraints`, `max_map_size`, `map_cell_size`, `throttling_time_ms`,
  `retention_time_ms`; Multisensor RGB-D; IMU (`use_imu`) fails timing (TEST-0041-0046).
- `Troubleshooting.md` Step 11: odometry ground constraint (`GroundConstraint`) is **not exposed**
  in the Python API; only SLAM `planar_constraints` (tested, destabilized RGB-D-only tracking).
- No Python API to supply wheel-odometry/IMU planar relative-pose factors, gate/reject loop
  closures, or fuse an external smooth trajectory; no second SLAM is allowed and no external
  reference/GT may enter the robot stack.
- `sync_mode=true` blocks the adapter callback on SLAM optimization (36-1213 losses live);
  `async` SLAM false loop closures cause 10 m map jumps (ATE 2.35-2.59 m). Raw VO drifts ~4.8 m over
  1900 s, so disabling SLAM cannot meet ATE <=0.25 m.

## Proposed design amendment (approval required; not implemented)

Add **one planar pose-graph smoother** as the localization output stage (cuVSLAM remains the only
visual/SLAM source, no second SLAM):

1. Inputs: cuVSLAM keyframe poses + loop-closure/correction observations, wheel odometry
   (`/navsimu/wheel_odom`, diagnostics already bridged) and planar IMU yaw-rate/gravity constraints;
   robot-input isolation unchanged (no map/reference/GT).
2. Estimate a 2D planar pose graph (x, y, yaw; roll/pitch/z constrained to spawn plane) in the
   start-anchored map frame; weight loop closures by odometry consistency and reject outlier jumps
   inconsistent with continuous planar motion; provide map->odom correction bounded/continuous so
   the mapper and Nav2 do not see unphysical 10 m jumps.
3. Keep gates, seeds, 0.31 m radius, non-headless execution and `real_time_factor: 0.15` unchanged;
   validate first with offline replay A/B, then sequential non-headless seeds 11/22/33, before
   considering `v0.1.0`.

## What remains (not done; requires approval)

1. **Approve or reject the design amendment** above (single planar pose-graph smoother; cuVSLAM remains the only visual/SLAM source; no second SLAM; no gate changes).
2. If approved: implement the smoother with unit/integration tests, then validate first with offline rate-0.5 replay A/B on the retained 44 GiB bag (target ATE <=0.25 m with no tracking loss/frame starvation).
3. Run sequential **non-headless** acceptance seeds 11/22/33 with the approved config and RTF cap 0.15; verify every gate (`FINISHED`, coverage >=95%, ATE <=0.25 m, 0 collisions, both maps loadable, `map.png` + `replay.mp4`). Confirm coverage recovers once map-pose warping is removed; if `INCOMPLETE` at 1800 s persists, address the specific frontier/planner evidence without relaxing gates.
4. On 3/3 pass only: archive final outputs (native cuVSLAM DB stays local; `cuvslam_map.txt` checksum in git), update `failure.md`/`CHANGELOG.md`/`README.md`, tag and push **`v0.1.0`**.
5. Current state: **0/3 seeds passing**, **no `v0.1.0` tag**, no jobs running, working tree clean except pre-existing untracked `gpu.md`.

## Evidence

- `failure.md` TEST-0076…TEST-0079; `docs/acceptance/attempt21/`, `docs/acceptance/attempt22/`.
- Local runs: `runs/acceptance-accept-recovery-final{1,2,3,4}/`, `runs/replay-matrix/{rec-bag-s11-r05-matrix1,confirm-slamsync-full1}/`, `runs/coverage-diag/`.
- Code/tests: `333b886` (RTF cap + GUI cleanup), `e77a020` (restored sync candidate for capped test); **93 pytest passed**, compileall/YAML checks pass.
