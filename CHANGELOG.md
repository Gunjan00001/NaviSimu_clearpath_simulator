# NaviSimu Change History & Fix Log

This is the consolidated engineering history of the NaviSimu v0.1.0 prototype on branch `build/foundation`.
Every experiment, failure, blocker, and retest is preserved append-only in [`failure.md`](failure.md);
this file summarizes what changed, why, and the commit/test reference for each fix.

## Current Decision & Proposed Plan (2026-12-26)

- **B3 stop accepted:** all supported cuVSLAM 17.0.1 settings were tested; none passes live acceptance. Latest live attempts 21/22 failed coverage and localization; `v0.1.0` is not tagged.
- **Proposed next plan:** `docs/plan-localization-pose-graph.md` — one planar pose-graph smoother inside the cuVSLAM adapter (cuVSLAM VO + gated SLAM observations + relative wheel odometry + planar IMU yaw rate, outlier-closure rejection, bounded continuous `map → odom`). Awaits user approval of the design amendment before code changes.
- **Known bag gap:** retained 44 GiB diagnostic bag lacks `/navsimu/wheel_odom`; bag recording will include it and a new long bag will be captured for replay validation.

## Pose-Graph Recovery Plan — In Progress (2026-12-26, approved)

- **Task 0 done (`4d30944`):** `docs/design.md` §3.4, `rules.md`, `docs/plan.md` record the approved single planar pose-graph smoother inside the cuVSLAM adapter (VO + relative wheel + planar gyro yaw + gated cuVSLAM SLAM candidates; no second SLAM/TF; no GT/reference/scan inputs; 0.30 m/0.10 rad gate; Huber; 0.15 m/s & 0.15 rad/s map→odom limiter; 0.75 m/5 s pending rejection → LOST; async cuVSLAM SLAM, async SBA, `use_imu: false`, non-headless RTF 0.15, evaluator radius 0.31 m). Gates/seeds unchanged; old B3 report kept as history.
- **Task 1 (`eeed74f`, capture in progress):** diagnostic bag topics now include `/navsimu/wheel_odom` (constant + test); old 44 GiB bag lacks it. Non-headless RTF-capped bag capture seed 11 running with `--record-bag` (pose graph disabled; async_sba=false for capture only to keep the shared-node adapter within capacity; production YAML stays async_sba=true). First capture (`bag-posegraph1`) starved/stalled tracking and was aborted; second capture (`bag-posegraph2`, started 17:40 UTC, RTF 0.15, 1800 s cap) subscribed `/navsimu/wheel_odom`, is moving through the warehouse and writing a large MCAP under git-ignored `runs/`. Replay runner now latches all merged `/tf_static` transforms in one transient-local message (late adapter discovery previously missed camera/IMU TF) — `0ba52f1`, 112 tests. Old-bag full pose-graph replay (wheel absent) running in PBS job 22902 at rate 0.5. **Bag capture completed (TEST-0082):** `bag-posegraph2` produced a **39.1 GiB** MCAP (12,307 s wall, sim 0.510–1834.074): 55,564 RGB/depth/info frames (~30.3 Hz sim), 183,359 IMU (~100 Hz), **87,287 `/navsimu/wheel_odom`** (~47.6 Hz, stamps 1.056–1834.062, full overlap with camera), 87,313 GT, 611,359 clock, 3 tf_static. The diagnostic run itself was `INCOMPLETE` (coverage 58.08%, ATE 0.662 m, 0 collisions, maps/outputs OK, 266 losses). New-bag full-bag rate-0.5 replays (baseline job 22932, pose-graph job 22933) started 21:07 UTC in parallel with old-bag pose-graph job 22902. **Pose-graph Jacobian bug found and fixed (`7ec4be9`, TEST-0083):** SLAM unary y-derivative was written into the x residual row, biasing the optimized trajectory ~0.30 m and causing persistent 0.30 m gate rejections (new bag) and untrusted state (old bag); finite-difference audit caught max error 4.856, regression test added (113 tests). Partial pose-graph jobs 22933/22902 cancelled; baseline job 22932 (pose graph disabled) continued unaffected. Corrected-code development-prefix tuning jobs 22938–22940 completed (TEST-0084): default sigmas ATE 0.0464 m, looser wheel/gyro 0.0531 m, **tuneC (wheel .05/.03, gyro .03, VO .03/.015) ATE 0.0100 m** / max 0.025 m / 296 accepted, 0 rejected, pending 0, untrusted 0, optimizer 16.84 ms, limiter max steps 0.00495 m & rad (exact 0.15 m/s·0.033 s), tracking 1.0, 0 RGB drops. **TuneC frozen** and full-bag validations launched in parallel: new-bag posegraph tuneC (job 22942), new-bag default backup (job 22941), old-bag held-out tuneC wheel-disabled (job 22943), joining baseline job 22932. **Full new-bag baseline completed (TEST-0085, 22932):** `REPLAY_OK`, ATE **0.2083 m** (≤0.25), max 0.6009 m, 55,560 poses, tracking 1.0, 55,500 pairs/0 RGB drops, wheel 87,191/0 invalid; late windows 1200–1500 s ATE 0.372 m and 1500–1834 s 0.281 m from raw SLAM false-closure jumps at t=1431.21 (6.09 m/s) and t=1609.24 (4.20 m/s); baseline max map→odom step 0.137 m/0.0325 rad (no limiter). **Pose-graph full validations all completed (TEST-0086/0087/0088, all `REPLAY_OK`):** old-bag held-out tuneC wheel-absent ATE **0.1210 m** (max 0.2287, 1,935 accepted/0 rejected, 26 ms opt, 0 limiter violations); new-bag default ATE **0.1152 m** (max 0.4700, 5 raw jumps); **new-bag tuneC ATE 0.1185 m** (baseline 0.2083 m), max 0.3424 m, final 0.1160 m, 55,560 poses, tracking 1.0, 0 RGB drops, 87,191 wheel/0 invalid, 1,790 accepted/0 rejected, pending 0, untrusted false, optimizer 104 ms, limiter exact max steps 0.00495 m & rad (0 violations), late windows 1200–1500 s **0.2397 m** (baseline 0.3722) and 1500–1800 **0.1459 m** (baseline 0.2806), raw false-closure jump at t=1429.59 accepted at 0.217 m innovation under unchanged 0.30 m gate and absorbed by graph/limiter. **Task 4 replay gates pass; tuneC frozen into `cuvslam.yaml` + adapter defaults + config/pose-graph tests (113 tests pass), `pose_graph_enabled: true`.** **Task 5 live diagnostic seed 11 (`posegraph-diag1`) aborted (TEST-0089):** pose graph accepted observations cleanly (0 rejections/pending, opt ~8 ms) but live RTF-0.15 RGB intake (~4.5 frames/s wall) exceeded single-callback cuVSLAM throughput (~3.7/s) on the loaded shared node; the 64-frame pending queue drained in one timer callback, blocking health/TF timers and causing **17 TRACKING→LOST** transitions in 65 sim s (`max_img_gap=2.700s`, TF extrapolation, robot stuck). **Fix:** `max_pending_rgb_frames: 4` (keep freshest, count stale drops) and process at most one tracked frame per timer tick; 2 new queue regression tests (115 pytest pass), config assertion; replay rate 0.5 unchanged (all frames processed, 0 drops). Relaunched diagnostic as `posegraph-diag2`. **TEST-0090 (live diag2 FAIL):** queue fix worked (only 1 loss, no cascade), but the run ended FAILED_SAFE at t=460.6 s (coverage 0.507, ATE 1.166 m) because a pending timeout with **0.283 m residual pending inside the 0.75 m bound** wrongly latched `untrusted` after rejecting the newest SLAM candidate; fixed to restart the drain window when residual pending is inside the bound, adding a regression test (**116 tests**). Separately, live VO/map showed a ~1.9 m excursion after a raw SLAM jump at t=59 while live queue only processed ~19.5 frames/sim vs replay full 30.3. **Rate-1.0 development-bag segment replay (TEST-0091):** at ~4.5 frames/s wall (live RTF 0.15 arrival) on PBS GPU 3/5, tuneC processed 95.8% frames and passed aligned segment ATE **0.136 m** (max 0.324, 0 rejects/696 accepted, opt 38.6 ms, untrusted false), default processed 99.3% with aligned ATE **0.088 m**, mid stronger-wheel config failed tracking; raw stats 17 m is unaligned segment-frame offset artifact. Retain frozen tuneC; relaunch live diagnostic seed 11 on GPU 3 (`posegraph-diag3`) with fixed pending logic/queue cap; then sequential acceptance seeds 11/22/33.
- **Task 2 (`4d30944`, TEST-0080):** pure `navsimu_explorer/pose_graph.py` + 11 tests pass (SE2, VO/wheel drift bound, gyro heading, 10 m false closure rejection, small accepted correction + limiter, pending/untrusted, missing-factor freshness, no GT/scan inputs, 2000-node/6000-factor optimize 0.161 s). Offline old-bag IMU check: gyro z corr 1.0000 with GT yaw, sign +, scale ≈1.005 @1 s; x/y ≈0. 111 tests total after Task 3.
- **Task 3 (`4d30944`, `9bab926`, TEST-0081):** adapter reads all pose-graph params (disabled by default), subscribes `/navsimu/wheel_odom`, integrates IMU gyro-z separately from cuVSLAM rig, gates SLAM candidates, optimizes on node add, publishes smoothed map pose via limiter, logs accepted/rejected candidates + optimizer/pending/raw-jump diagnostics, marks LOST if untrusted; replay monitor records vo_pose and map→odom step timeseries; replay log parser extended. 111 pytest pass, compileall/YAML clean.

## Sensor Mount Placement Fix (2026-12-28, `docs/plan-sensor-mounts.md`)

- **Implemented fallback real mounts (`986ab7c` + post/contact config):** `config/robot.yaml` initially set sensor z offsets to zero on the deck (TEST-0092, 118 tests), but live testing (TEST-0093) showed the lowered camera caused repeated cuVSLAM VO jumps (up to 1.89 m/s, 8 jumps by t=21 s, 0.95 m error) and the first launch hit a transient Gazebo transport segfault. Per the plan fallback, sensors now keep `xyz: [0,0,0]` on two real pinned Clearpath single `post` mounts: `post_0` on `front_0_mount` height 0.20 m (camera `post_0_mount`) and `post_1` on `default_mount` height 0.25 m (lidar `post_1_mount`). This restores the validated extrinsics (camera bottom z=0.384, camera_0_link 0.3965, lidar base 0.434, laser 0.4814 m) with visible post geometry; guard tests in `test_robot_mounts.py`; **118 tests pass**.
- **Task 2 verification (TEST-0094):** fresh setup URDF/SDF chains and live `/tf_static` confirm post/sensor heights; `check_contract.py` 7/7 PASS (clock, rgb rgb8, depth 32FC1, camera_info, imu, 360° scan 25 m max, wheel_odom); `collisions.csv` 0 contacts; screenshot `runs/mount-verify/gz_follow_crop.png` shows supported sensors; LiDAR rate/beams/range, planner `sensor_range_m`, Nav2/collision radii unchanged. Adding post links shifted SDF lump collision names (posts inserted before camera/lidar), so `bringup.yaml` contact targets now list `chassis_link_collision`, `post_0_link_collision_1`, `camera_0_link_collision_2`, `post_1_link_collision_3` (hokuyo is visual-only) and `test_overlay.py` matches; wheel contact names unchanged.
- **Live validation:** post-mount diagnostic partial run tracked with 0 losses/0 jumps/0 collisions and 0.004 m error at t≈55 s; final diagnostic `mount-post-diag2` (TEST-0095) tracked continuously to t=536 s on GPU 3 (**ATE 0.163 m PASS**, 0 collisions, maps/artifacts OK, 0 losses, 310 RGB drops/18,600 pairs) but ended FAILED_SAFE at t=629 s (coverage 0.8295) after a raw VO/SLAM yaw glitch (+0.062 rad at map radius ~13.6 m) made the old raw map→odom translation pending 0.852 m > 0.75 m; the pending limit rejected the newest SLAM candidate, could not remove the VO glitch, and latched untrusted/LOST. **Fix `3cf89ea`:** measure pending/LOST on the physical map pose (desired vs published) instead of raw correction translation (avoiding radius·Δyaw lever-arm artifacts), and move translation+yaw by one common limiter fraction so both per-frame map→odom steps stay within 0.15 m/s & 0.15 rad/s without map-pose swing. Added far-radius yaw-glitch regression test; **119 tests pass**. Relaunched live diagnostic `mount-post-diag3` (TEST-0096): 0 losses/0 rejections and map error <0.6 m through ~950 s, coverage reached 0.906 but run ended INCOMPLETE at the 1800 s deadline with **ATE 9.93 m** after late live cuVSLAM raw SLAM/VO glitches (~950–1100 s; 42 raw SLAM jumps max 28 m/s; VO yaw/translation jumps) steered the graph 14–18 m off GT because tuneC over-trusted VO; 49 brief health-loss events and stale-edge pending_timeout pops followed. **Fix `842bb38` (TEST-0097):** restored default pose-graph weights (VO .05/.02, wheel .005/.005, gyro .005) so accurate relative wheel/gyro constrain live VO glitches; 119 tests pass; default had passed full new-bag replay (ATE 0.1152 m) and live-rate segment (ATE 0.088 m vs tuneC 0.136 m). Launched held-out old-bag default rate-1.0 replay (PBS job 23252, GPU 7) and live `mount-post-diag4` (GPU 0, TEST-0098); **TEST-0098 live diag4 FAIL:** GPU 0 contention caused 50% frame drops / 2.17 s gaps and raw cuVSLAM VO/SLAM glitches; default weights kept map error 0.22–0.55 m (ATE 0.221 m PASS, 0 collisions) but physical pending hit 0.791 m >0.75 at t=284 s → pending_limit LOST; mission FAILED_SAFE at 353 s (coverage 0.54). **TEST-0099 (`892a7b7`):** restored `async_sba: false` with `slam_sync_mode: false` + pose-graph default weights (119 tests pass) based on TEST-0078 live evidence (full 30 Hz frame delivery, 2 drops, 0 VO jumps); launched live diag5 on GPU 5 (TEST-0100) and continued oldbag held-out default replay on GPU 7. **TEST-0100 live diag5 FAIL:** async_sba=false + default weights achieved **ATE 0.0988 m** to t≈892 s, but one-frame-per-timer-tick quantization dropped **11%** of frames (`rgb_drop=3310/30012`) and a raw VO yaw glitch at t≈880 s pushed physical pending to 0.756 m >0.75 → LOST/FAILED_SAFE at 1001.7 s (coverage 0.765). **TEST-0101 (`c84f5de`):** restored bounded **batch drain** of the freshest ≤4 queued RGB frames per callback (no timer-grid quantization; queue cap latency <0.5 s sim); updated queue regression test; **119 tests pass**. Relaunched live diagnostic `mount-post-diag6` (TEST-0102, GPU 5). **GPU throughput probes (TEST-0102):** GPU5/3/1 under current external load dropped 12–43% frames (aborted); **GPU 7** with batch drain matched full 30 Hz live arrival (`pairs=900/rgb_rx=910`, only 9 startup drops, 0 losses/jumps/pending), kept running as `mount-post-diag9` (TEST-0104). **Oldbag default rate-1.0 replay FAIL (TEST-0103):** contended GPU7 run dropped 12.3% frames and raw cuVSLAM glitched (ATE 0.633 m, accepted 0/1915, pending_limit 591, untrusted); clean full-frame oldbag tuneC replay passed 0.121 m; rerun default held-out at full-frame rate after live validation. **TEST-0104 diag9 (GPU7, batch drain, default weights):** 0 losses/0 pending_limit to t≈932 s and raw VO stayed 0.2–0.3 m, but default wheel .005 + SLAM .10 weights followed drifting wheel/raw-SLAM map: map error grew 0.23 m (t500) → 0.99 (661) → 1.82 (814) → 1.81 (914); aborted. **TEST-0105 (`a6a2279`):** asymmetric production weights from dev-bag sensor characterization — VO xy .03, VO yaw .02, wheel xy/yaw .05/.05, gyro yaw .005, gated SLAM .10/.05 unchanged; **119 tests pass**; launched live diag10 on GPU 7 (TEST-0106). If passes, sequential acceptance 11/22/33.

## Runtime, Build-up & Safety Chain

- **Stamped command chain** (`1ee42c3`, `f006858`): end-to-end `geometry_msgs/TwistStamped` through
  Nav2 controllers, `twist_mux` (`use_stamped: true`), `nav2_collision_monitor`
  (`enable_stamped_cmd_vel: true`), and mission recovery publisher.
- **Sensor overlay & world patch** (`1ee42c3`, `e465d36`, `9246758`, `02a32ad`):
  repo-local Clearpath generation injects 10 Hz 360°/720-beam `gpu_lidar`, 100 Hz IMU, and contact
  sensors; patched world adds contact plugin and static visual-only boxes matching shelf/barrier
  collision boxes (upstream open rack meshes let LiDAR see through). Solid boxes use **unique
  non-periodic PBR feature textures** (`navsimu_shelf_texture_*.png`, one per object) so RGB-D
  tracking has features without visual aliasing.
- **Runtime QoS/cluster environment** (`56acdba`, `e465d36`): reliable QoS for large camera frames,
  CycloneDDS localhost discovery with `MaxAutoParticipantIndex=200`, Ubuntu 24.04 Bubblewrap rootfs
  for cuVSLAM 17.0.1 on `jiit-gpu01`.
- **Nav2 startup & resilience** (`a6a6802`, `fefe36b`, `aee205d`, `6c96975`, `5db0f3c`, `5d3804b`):
  lifecycle manager autostart disabled; `nav2_startup_gate.py` waits for `TRACKING` + map→base TF;
  Jazzy integer costmap sizes; `ensure_controllers.py` waits for `controller_manager` and spawns only
  missing controllers (already-active controller previously aborted the spawner call); per-run
  `setup_path:=<run_dir>/clearpath_setup` isolates generated URDF/world across concurrent jobs;
  Gazebo console `-v 1` reduces NFS I/O.
- **Collision/safety geometry** (`9370df4`, `0f81854`, `782fd37`): circularized 0.45 m StopZone /
  0.65 m SlowdownZone to match planner clearance; local costmap `robot_radius: 0.45`,
  `inflation_radius: 0.65`; DWB `BaseObstacle.scale: 0.02`; global costmap `robot_radius: 0.50`.
- **Supervision & lifecycle** (`f74fea8`, `e787ff1`, `d151832`): cuVSLAM adapter runs under
  MultiThreadedExecutor with separate `save_map` callback group (1200 s wall wait); Nav2
  `bond_timeout: 30.0`; mission localization-loss recovery window extended 10→60 simulated seconds
  so shared-node frame stalls do not abort healthy runs (TEST-0061).
- **Warehouse envelope** (`8e35d19`): `WarehouseBounds` + clipping of published `/map` and mission
  planning grid to the known 30.2×50.2 m warehouse envelope keeps Nav2/exploration inside the
  building; interior layout still comes only from sensors (TEST-0090). Robot radius/collision
  config and known-area progress accounting ignore clipped exterior cells.

## Localization (cuVSLAM, sole localizer)

- **RGB-D-only production mode** (`f5fad17`, TEST-0041–0045): cuVSLAM 17.0.1 Multisensor with
  `use_imu: false`. Root cause of IMU glitches isolated to cuVSLAM's per-frame preintegration dt
  using `1/imu_frequency` without camera-phase correction (−5…+7 ms error, std 4.87 ms); every
  IMU-enabled config failed, RGB-D-only replay passed (ATE 0.0045 m, 0 jumps). IMU remains bridged
  and `use_imu:=true` is available diagnostically.
- **Startup keyframe gate** (`e787ff1`, TEST-0046/0051): hold `INITIALIZING`, withhold TF/poses,
  force keyframes until a committed keyframe has ≥50 observations and ≥20 landmarks at rest; fixes
  constant 0.134 rad yaw-frame offset.
- **Tracking pipeline fixes** (`f74fea8`, `68eb8ad`, `1a970af`, `0f81854`, `a6a6802`, `8d4c063`):
  symmetric RGB/depth stamp pairing (10 ms), timer-driven tracking with ordered IMU flush,
  async SLAM origin alignment to odometry start frame, scan-time TF refresh up to 0.40 s, 30 Hz
  camera restored, robust save_map waits.
- **Shelf visual texture** (`9246758`, `8dc67c2`, `0eae2ad`, `02a32ad`): flat grey solid rack boxes
  caused cuVSLAM VO jumps up to 4.6 m/s near a shelf face (TEST-0062); a shared periodic checker
  caused visual aliasing/drift up to 1.16 m and wrong loop closures (TEST-0064). Final solution:
  24 unique 128×128 non-periodic random-block/noise PNGs assigned per shelf/barrier via SDF PBR
  `<albedo_map>`; live pose then tracked ground truth within centimetres with 0 VO jumps.

## Occupancy Mapper

- **Ray yaw bug** (`739645e`, TEST-0054): `integrate_scan` accepted `yaw` but never added it to
  beam angles, rotating every scan into robot-zero orientation and corrupting walls/obstacles.
- **Endpoint/free margin** (`739645e`): free-space trace stops `free_space_margin_m: 0.10 m` short
  of measured endpoints so localization jitter at cell boundaries cannot erase thin occupied faces.
- **Map clipping** (`8e35d19`): clip published occupancy grid to known warehouse envelope; outside
  cells reported occupied so Nav2 cannot plan exterior.

## Nav2 / Path Control

- **DWB GoalAlign removed** (`fd4a955`): conflicted with frontier-facing goal yaw near goal and
  contributed to near-zero angular deadlock; `RotateToGoal` retained.
- **Rotation shim wrapper** (`5d3804b`, `d33d9c3`, TEST-0055/0056): DWB `PathAlign` has a 180°
  local minimum when a new path starts behind the robot (forward point lies on backward path
  extension; `PathDist`/`GoalDist` invariant in-place). Wrapped DWB in Nav2
  `RotationShimController` to rotate in place to path heading and final goal yaw.
  `closed_loop: false` is required because closed-loop velocity feedback read `/odom` (no publisher),
  clamping rotation to `max_angular_accel*dt = 0.05 rad/s`; open-loop ramps to 0.8 rad/s.
- **Replacement-goal race** (`2489000`): wait for canceled old goal result before sending the new
  `NavigateToPose` goal.

## Exploration & Mission

- **Unproductive frontier retirement** (`361a055`, TEST-0057): snapshot known map area at dispatch;
  if a settled goal adds less than `max(0.25 m², 0.02 × predicted_gain)`, blacklist the viewpoint
  and retire the chosen frontier cluster's free cells via `ignored_frontier`.
- **12 m no-frontier dead zones** (`cd18204`, TEST-0058): short moves along open exterior strips
  still cleared outside-reference cells and looked productive; an unproductive goal now also adds a
  12 m dead zone excluding nearby viewpoints.
- **Invalid-viewpoint retirement** (`d6c1a2b`, TEST-0059): goals failing `viewpoint became invalid`
  before completion now also retire cluster cells + 12 m dead zone (previously only 1 m blacklist).
- **Open-boundary INF-beam detection** (`5ffead2`, TEST-0060): mission subscribes `/navsimu/scan`,
  computes non-finite beam fraction (interior ≤~25% even in corners, ~2% at start; doorway/exterior
  50–54%); at ≥0.35 adds a 12 m dead zone at robot pose and cancels active goals inside dead zones.
- **Goal progress metric** (`mission_core.goal_progress_sufficient`, `nonfinite_beam_fraction`):
  pure helpers unit-tested.
- **Cluster planning optimizations** (`8d4c063`): skip cells outside robot's 4-connected free
  component, nearest-first cluster checks, bounded 64 visible candidates, per-call gain cache,
  nearest-passable fallback within 1.5 m.

## Evaluation, Replay & Deliverables

- **Offline evaluator** (`a22a954`, later tests): collision gate from contact events with
  ground-plane filtering, reference reachable-mask coverage, ATE RMSE, map scores, terminal gate.
- **Final map + replay visualization** (`e28c452`): `scripts/render_replay.py` renders required
  `map.png` (final occupancy map + trajectory + start/final pose + goal viewpoints + metrics) and
  `replay.mp4` (H.264 animated robot path over final map with time/path HUD) for every run.
  `scripts/run_acceptance.py` invokes it after evaluation and fails the seed if outputs are missing.
  Tests: `test_replay.py` (84 total pytest tests passing at this commit).
- **Evidence discipline**: `failure.md` logs every attempt (TEST-0001…TEST-0064 and TEST-0090),
  including aborted attempts and root causes; release tag `v0.1.0` is created only after three clean
  seeds pass all gates on the final tested config.

## Acceptance Recovery (2026-12-24 → 25)

- **Cluster-only retirement + envelope** (`9ef9e98`, TEST-0066/0067): removed the radial 12 m
  `dead_zones` and INF-beam mission exclusion; every failed/unproductive goal retires only its own
  frontier cluster plus a 1 m viewpoint blacklist. Envelope clipping remains the sole exterior
  boundary. Coverage diagnostic (`scripts/coverage_diff.py`) explained attempt-20 missed regions as
  unvisited cells inside retired dead-zone circles.
- **Physical footprint radius** (`9ef9e98`, TEST-0066): measured J100 collision footprint from the
  generated URDF = **0.3092 m** (wheel corners) → evaluator default `--robot-radius 0.31` (same 7-cell
  reference mask, 433,669 reachable cells).
- **A4 diagnostic** (`dc2edfe`, TEST-0067): single seed 11 with fixes reached **82.2%** coverage
  (from 64.2% attempt 20) with 0 collisions, but ATE 1.925 m and save-map timeout at 1200 s wall;
  save waits extended to 3600 s wall / 600 s sim.
- **B1/B2 replay tooling** (`08b6a80`, `dc2edfe`, `8207e98`, `3c6e54a`):
  optional MCAP diagnostic bag capture; replay runner `--adapter-param`, `--skip-save-map`,
  `--start-offset`, `--playback-duration`, `error_timeseries.csv`, adapter jump/frame-drop stats;
  exposed cuVSLAM 17.0.1 `slam_planar_constraints`; adapter/bag launched in own process groups and
  fully swept on shutdown (orphan adapters invalidated the first matrix, TEST-0071).
- **Long diagnostic bag** (`dc2edfe`, TEST-0068): 43.5 GiB MCAP (60,226 RGB / 60,235 depth / 60,238
  info / 198,787 IMU / 94,660 GT messages, 10,670 s wall, sim 17.1–2004.9). Recording run itself
  failed gates (71.2% coverage, ATE 1.489 m, 157 losses) but provides a full sensor stream for A/B.
- **Rate-0.5 long-bag replay** (`3c6e54a`, TEST-0072/0073): on the shared A100 node the adapter
  sustains ~4.2–5.0 pairs/s wall, so rate 1.0 (5.66 pairs/s) dropped 12–25% frames and diverged;
  rate 0.5 (2.83 pairs/s) validated lossless (0.0105 m ATE over 300 s prefix, 1 rgb drop/1502).
  Wave-1 full-bag results: baseline ATE **0.3615 m** (16 map jumps), `slam_planar_constraints=true`
  **16.39 m** (rejected), **`slam_sync_mode=true` 0.1062 m** (15 jumps, 99.96% tracking, zero frame
  loss). Wave 2 completed (`391e405`, TEST-0074): `async_sba=false` 0.2058 m / 18 jumps (valid but
  worse than slamsync), `use_motion_model=false` 1.386 m / 45 jumps (rejected); diagnostic prefixes
  `use_slam=false` 0.1754 m (0 jumps) and baseline rate-0.25 0.2041 m (0 frame drops, async timing
  shift only). **`slam_sync_mode=true` is selected and applied** in `cuvslam.yaml` and the adapter
  default (init log shows `slam_sync_mode=True`), with config assertion and docs update; full-bag
  confirmation replay job 22801 completed at rate 0.5 (TEST-0075, `391e405`/`ab865fb`): **ATE 0.2473 m**
(≤0.25), 15 map jumps, 0 VO jumps, 99.92% tracking, 60,035 poses, 18/60,019 RGB drops, no frame-loss;
run-to-run ATE varied 0.106–0.247 m across two full-bag sync-mode passes. **Live non-headless acceptance
attempt 21 (TEST-0076, `4ef30fe`) failed 0/3 with `slam_sync_mode=true`:** RTF 0.37–0.46 live frame
cadence + synchronous SLAM callbacks produced 483/1213/1018 localization losses and 17–64 m paths
(coverage 64.9%/37.7%/40.5%, ATE 0.69/0.59/0.58 m; maps/outputs/0 collisions still OK). Sync mode
reverted; **`async_sba=false` + `slam_sync_mode=false` selected** (`odometry` replay ATE 0.2058 m,
99.98% tracking, no frame-loss; map jumps 18 vs 16 baseline — only remaining supported setting under
the 0.25 m long-run replay gate). Config/default/log/test/docs updated; non-headless seed 11 retry (TEST-0077) exposed two runtime issues: stale
`/tmp/.gz/gui` after an aborted GUI job hangs the next launch, and non-headless RTF ~0.35–0.40 drives the
30 Hz camera at ~11–14 pairs/s wall vs ~8 pairs/s single-core adapter capacity (48 losses by sim 97.5 s
even with sync mode off). Fixed by clearing Gazebo GUI state per seed in `run_acceptance.py` and capping
physics wall pacing at `real_time_factor: 0.15` in `bringup.yaml` (generated world patch via
`cap_real_time_factor()`, launch arg + tests; simulated dynamics/stamps unchanged; 4.5 pairs/s wall,
93 tests pass). TEST-0078 (non-headless seed 11 with cap 0.15, async_sba=false/sync=false) tracked cleanly (7 losses,
2 RGB drops, 57,300 pairs, 528 m path) but failed: INCOMPLETE at 1800 s, coverage **77.12%**, ATE
**2.352 m** from a late 10 m async-SLAM map jump at t=1750 and ~4.8 m raw-VO drift; occupancy misses
west/north areas even though GT path traversed the warehouse, confirming coverage loss is map
warping. Restored matrix winner **sync_mode=true + async_sba=true** for TEST-0079 under RTF cap: **FAIL** (INCOMPLETE
at 1800 s + 1080 s save, coverage 71.61%, ATE 2.594 m, 36 losses, 10 map jumps, map-vs-VO 8.7 m;
0 collisions/maps/artifacts OK). **Recovery plan B3 stop condition reached:** no supported cuVSLAM
17.0.1 setting passes live acceptance; RTF cap fixed frame starvation but long-run false loop
closures/map drift remain and raw VO drifts ~4.8 m. Attempts 21 and 22 archived under
`docs/acceptance/attempt21`/`attempt22`; `docs/acceptance-recovery-b3-report.md` records evidence,
API limits and the **not-yet-approved** single planar pose-graph smoother amendment. `v0.1.0` remains
untagged.
- **Non-headless policy** (`9bebb60`, working-tree): new Gazebo simulations must be non-headless.
  `scripts/run_acceptance.py` defaults `headless:=false` and blocks without `DISPLAY`;
  `scripts/cluster/run_acceptance_gui.sh` runs sequential acceptance over SSH X11 forwarding.

## Test Count Progression

| Stage | Tests |
|---|---|
| Foundation pure logic/config | 68 |
| Mapper yaw/margin + solid visuals + safety updates | 69–71 |
| Spawner + envelope + shelf texture tests | 74–81 |
| Unique PBR textures + renderer tests | 84 |
| Recovery A1–A3 + replay process-group matrix | 90 |
| RTF cap/GUI cleanup/B3 stop audit (current) | **93** |

Run `pixi run python -m pytest -q` to verify.

**TEST-0106 diag10 (asymmetric weights):** early map excellent (0.07 m at t≈485), then raw VO acquired a small yaw offset during drop bursts at t≈464–495; VO path length stayed 1.00× GT but position error grew ~1.35 cm/m to 1.0 m by t=555 / 1.8 m by t=942; raw SLAM recovered to 0.14 m error at t=558 (27 m/s jump) but the frozen 0.30 m gate rejected it and all later accurate SLAM (412 rejects), so the VO-heavy graph stayed 1.0–1.6 m off; aborted at t≈981 s (0 losses). **TEST-0107 timing probes:** live `timing_ms` odom 165.5 ms (async_sba=false) vs 156.3 ms (async_sba=true), microbench medians 111–113 ms / p90 148–220 ms across Multisensor/RGBD/async/depth-stereo variants — no speedup available; ~110–165 ms/track vs 222 ms full-rate RTF 0.15 budget explains intermittent drops under shared load. **TEST-0108 (`8169ce3`):** deterministic `rgb_stride: 2` intake (30 Hz camera → 15 Hz cuVSLAM, skipped frames counted as `rgb_skip`, not drops) gives 444 ms/frame budget; **120 tests pass**; live diag11 launched as TEST-0109 on GPU 7. Gates/limiter unchanged.

**TEST-0109 diag11 (`8169ce3`, stride-2 + asymmetric weights):** clean t=0–800 s: periodic ATE **0.116 m**, exactly 15.15 pairs/sim-s, drops stuck at 1→69 (no ongoing), 0 losses until t=610; then shared-node contention bursts (t≈610–709, 804–858) caused 35 brief health losses, 112 drops, raw VO error 4.4→10.2 m and raw SLAM yaw/xy warp (28 jumps max 13.7 m/s); asymmetric VO-heavy graph accepted warped SLAM (innovations 0.15–0.21 m) then rejected correct SLAM after innovation >0.30 m, drifting map to 1.1–1.4 m; 18 pending_timeout events popped 50–70 s-old anchors; a separate 237 s adapter-only freeze at 15:27:36–15:31:33 coincided with the local server restart (sim 913.8→948.0, `max_img_gap=34.16 s`) and stopped Nav2; overall periodic ATE 0.458 m at abort t≈1021 s. **TEST-0110:** restored validated wheel/gyro-dominant weights (VO .05/.02, wheel .005/.005, gyro .005) and added pending-timeout recency guard (only pop a candidate accepted within the current pending window; keep draining bounded pending; old anchors preserved); **121 tests pass**; live diag12 launched as TEST-0111.

**TEST-0111 diag12 (`9fc9a88`, default weights + stride 2 + pending recency guard):** t≈0–800 s clean (drops flat 3 startup, 0 losses, periodic ATE 0.116 m); contention burst t≈819–1022 raised drops to 149, 20 brief losses, raw SLAM 33 jumps max 11.95 m/s, raw VO err 2 m — **map error stayed 0.06–0.52 m**; **official report: ATE RMSE 0.1508 m PASS, 0 collisions, maps/artifacts OK, coverage 0.852 FAIL, FAILED_SAFE**. At t≈1010 a VO propagation jump across a frame-gap loss pushed physical pending to 0.777 m >0.75; `pending_limit` rejected recent node 950 but residual stayed 0.777 → permanent untrusted latch → LOST; trajectory ended; graph later re-converged pending 0.777→0.255→0.000 to no avail. **TEST-0112:** untrusted becomes a recoverable LOST hold — keep hard-bound rejection + limiter active, clear after pending stays ≤0.75 m for 1.0 s simulated dwell (`untrusted_recover_dwell_s`, `LocalizationHealth.clear_untrusted`), fresh continuous poses still required for TRACKING; **122 tests pass**; diag13 launched as TEST-0113.

**TEST-0113 diag13 (`7deb0d9`, default weights + stride 2 + recoverable untrusted):** clean t=0–1053 s (periodic RMSE **0.067 m**, drops flat 2–3, 0 losses); contention episode t≈1073–1247 (upstream RGB delivery 26–28/s vs 30 while IMU 100/s; drops 3→99; 18 losses; raw SLAM 39 jumps max 24 m/s) corrupted cuVSLAM raw VO heading (displacement direction −40…−65° vs GT, step-length ratio 1.00) and locked raw SLAM out after t≈1226; σ_vo .05's 1% translation share leaked rotated VO into map drift 0.25→2.66 m (periodic RMSE 0.460 m t1050–1500, 1.912 m t1500–1950, overall 0.894); late burst t≈1748–1801 added drops/losses (68 total), second pending_limit handled by recovery hold (untrusted 0). Final report: **coverage 0.944441 FAIL, ATE 0.896115 FAIL, 0 collisions, INCOMPLETE**. **TEST-0114:** VO weights lowered to σ_vo_xy .15 / σ_vo_yaw .04 (variance share ~0.1%/1.5%, VO factor retained; wheel/gyro/SLAM/gates unchanged); unit test proves 40°-rotated VO chain stays <0.12 m error; per-window stall diagnostics + vo_yaw/map_yaw + RGB gap + gap warnings added; **123 tests pass**; diag14 launched as TEST-0115 with sysmon/rosmon and GUI nice-19. Held-out replay revalidation of final config pending.

**TEST-0115 diag14 (`fb0a529`, σ_vo .15/.04 + stride 2 + sysmon/rosmon + GUI nice-19):** clean t=0–873 s (drops flat 2, map 0.02–0.28 m; periodic RMSE windows 0.089/0.178/0.109 m), then failures traced by new `window_max` telemetry: async `Slam.track` blocked **1.6–3.4 s** per event in contention windows (background PGO storm; adapter CPU 3–5 cores sustained late), stretching RGB gaps 0.13–0.83 s and causing 23 health losses/drops 2→83; raw SLAM warped smoothly 0.06→0.88 m (jump at t=1005) with 0.04 m/node drift accepted inside the 0.30 m per-node gate (synthetic 140-node chain reproduces 0.79 m graph error with 20/20 accepted), pulling map 0.21→1.00 m in 20 s then 1.9 m; raw VO error 12 m; overall periodic RMSE 0.675; aborted t≈1254 s. **TEST-0116:** add `slam_throttling_time_ms: 10000` to `Slam.Config` (spaces loop-closure/PGO events), factor-count/wheel-used diagnostics; rejected SLAM worker-thread/queue (image-context/State lifetime conflict → `Failed to acquire image context`, nanobind leaks, 0.12 rad misalignment) and sparse node-rate feeding (raw SLAM yaw breaks +0.19–0.23 rad); **123 tests pass**; replay probe `probe-throttle1` + live diag15 (TEST-0117) next.

**TEST-0117 diag15 (`0035271`, throttling_time_ms=10000):** throttling completely eliminated `Slam.track` blocks (window_max slam_ms 0.1–0.2 ms over 487 s) — 0 losses, drops flat 1, 0 gaps, periodic RMSE 0.038 m through t=250 s. But at t=310.30 raw SLAM loop-closed its 0.36 m drift back to 0.01 m GT error and was rejected by the frozen 0.30 m gate at innovation **0.304 m**; 156 consecutive xy_gate rejects froze accepted 292/450, map drifted to 0.98 m on wheel/gyro+weak VO. Aborted at t≈487 s; stopped per plan stop-and-report rule pending user decision on raising innovation threshold to 0.50 m (acceptance gates unchanged).

**TEST-0118 (2026-12-30, user-approved):** pose-graph SLAM innovation translation gate retuned 0.30 → 0.50 m after TEST-0117 live true 0.304 m loop-closure correction was rejected by 0.004 m and locked out SLAM; yaw gate 0.10 rad, pending/limiter/sigmas/throttling/stride and all acceptance gates unchanged; false 8.7–10 m closures still rejected >17×; new gate test (0.304 accepted, 10 m rejected), **124 tests pass**; plan/design amended; live diag16 launched as TEST-0119.

**TEST-0119 diag16 (`0400a4c`, 0.50 m gate + throttling):** Stream/health perfect (0 losses, drops flat 5, slam_ms max 0.1–74 ms, wheel factors present every node) and early graph 0.02–0.08 m through 300 s, raw VO RMSE 0.224 m. But raw cuVSLAM SLAM drifted smoothly to 1.67 m (+~5° yaw) in a long aisle; dense per-node SLAM unary anchors dragged the graph along (graph RMSE 0.852 m overall); raw SLAM loop-closed back to 0.01 m (t≈585.6) but graph rejected corrections via yaw_gate/xy_gate and dead-reckoned to 2.02 m. Aborted t≈677 s; next fix: tighten SLAM influence vs independent wheel+gyro+VO dead-reckoning (guard), synthetic/tests first.

**TEST-0120 (`aa6f010`):** Added relative-motion consistency guard to the pose graph: independent DR chain from allowed VO/wheel/gyro relative factors only; after the unchanged 0.50 m/0.10 rad graph gate, SLAM candidates must be within 0.55 m/0.05 rad of DR and their 20-node displacement must agree with DR within 0.08 m/0.05 rad (rejects smooth raw-SLAM warps like diag16 while accepting accurate SLAM/loop closures). Tightened `sigma_gyro_yaw` 0.005→1e-5 (bag wheel+gyro DR yaw ≤0.3° over 1834 s; prevents SLAM translation drift twisting graph yaw) and relaxed `sigma_slam_xy` 0.10→0.20. Full-bag offline DR: wheel-only yaw drift 17.6°, DR wheel+gyro RMSE 0.280 m/max 0.425 m. Synthetic diag16-like drift: RMSE 0.191 m vs accurate-SLAM 0.025 m. Replay `probe-guard1` REPLAY_OK (ATE 0.0009 m, 18/18 accepted); 128 tests pass. Live diag17 launched as TEST-0121.

**TEST-0121 diag17 partial (`f90b0b3`/`aa6f010`):** externally interrupted by agent-server restart at sim t≈392 s (NOT RUN). Partial 392 s clean: 0 losses, drops flat 3, slam_ms 0.1–0.2 ms, wheel 357/357; graph map error 0.01–0.14 m while raw VO error reached 1.39 m; guard rejected raw SLAM corruption (accepted frozen 103, rejects 266 = xy_gate 216 + dr_yaw_gate 49 + dr_window_xy_gate 1; first guard catch t=112.8 s dr_yaw 0.068 rad while translations still small). Relaunched fresh as TEST-0122 `mount-post-diag17b` with detached local launcher.

**TEST-0122 diag17b (`aa6f010`):** stream perfect (0 losses, drops flat 1, wheel 1050/1050) and guard rejected 782 candidates incl. 425 window + 222 dr_xy + 139 xy + 14 dr_yaw; graph error 0.02–0.14 m through 200 s. But the 0.55 m absolute DR envelope accepted persistent 0.30–0.43 m corrupted raw-SLAM offsets during repeated raw-VO 0.4–1.6 m contention episodes once the 20-node window cleared, pulling graph error to 0.40 m (overall RMSE 0.258 m at t≈1128 s); aborted. Fix TEST-0123: tighten absolute DR envelope to 0.25 m/0.03 rad, new persistent-offset regression test, 129 tests.

**TEST-0124 diag18 (`336f3e3`, tightened guard 0.25/0.03):** FIRST full 1800 s gate-passing run on localization — **ATE 0.2350 m PASS, 0 collisions PASS, both maps loadable PASS, map.png+replay.mp4 OK, 0 tracking losses, 0 pending/untrusted**; stream 15.15 pairs/s, drops flat 2, wheel 1745/1745. Only remaining gates fail: **coverage 0.926691 <0.95** and **termination INCOMPLETE** (1914 s sim, 651 m path). Coverage misses: 79.5 m² = north strip 57.8 m² (x[-14.45,5.85] y[18.8,24.85]) + west pockets 19.4 m²; 39 blacklisted viewpoints; goals repeatedly viewpoint-invalid/timeout at y≈16.3–16.8 / x≈-12…-13; the north-strip goal seq 75 (8.55,20.3) was preempted. Guard rejected corrupted raw SLAM (1330 rejects) keeping graph clean early; ATE margin narrow (dead-reckoned after t≈1250). Next: coverage/frontier/mission fix.

**TEST-0124/0125 diag18 + mission coverage fix:** diag18 first full run: ATE 0.2350 PASS, 0 collisions PASS, maps+artifacts PASS, 0 losses; FAIL coverage 0.9267 + INCOMPLETE. Coverage diff: north strip 57.8 m² + west pockets 19.4 m² unvisited after 91 goal dispatches/25 replacements/39 blacklists; north-strip goal seq75 (score 16.70) preempted by phantom-frontier 28.29 under 25%/2 hysteresis. Fix (`315b6e4`): switch_margin 0.75 / confirmations 3, viewpoint clearance buffer 0.15 m with min-clearance fallback; 1 m blacklist/no-radial-dead-zone unchanged; 132 tests pass. Launch diag19 as TEST-0126.

**TEST-0126 diag19 (`315b6e4`):** full 1800 s run — localization **ATE 0.1466 m PASS** (best), 0 collisions, both maps + `map.png`/`replay.mp4` PASS, 0 tracking losses; coverage improved 0.9267→**0.938988** (missed 66.15 m²: north residual 47.8 m², west 10.4 m², east slivers 6.4 m²) and INCOMPLETE still fail. North-opening goal seq25 (8.55,19.20, score 15.40) was preempted again at t≈670 s by phantom (-1.95,16.70) score 27.93 (threshold 26.95 under margin 0.75), invalid 25 s later retiring 144 cells; robot max y=18.88 never entered north strip; west pocket (-12.95,-6.3) now covered.

**TEST-0127 (`19ced97`):** raised `switch_margin` 0.75→**1.25** (2.25× threshold blocks 1.69×/1.81× phantom preemptions while allowing real >2.25× switches), confirmations 3; tests updated, **132 pass**; live diag20 launched as TEST-0128.

**TEST-0128 diag20 (`19ced97`):** full 1800 s run — localization **ATE 0.0877 m PASS** (best), 0 collisions, both maps + map.png/replay.mp4 PASS, 0 losses; graph error 0.02–0.20 m while raw VO spiked to 1.68 m and was rejected. Coverage regressed to **0.8176** and INCOMPLETE: south strip 138.8 m² never entered, north residual 44.8 m²; six west-cluster Nav2 status/timeout failures burned **702 s**, 17 invalid goals 219 s. Fix TEST-0129 (`e2030cb`): mid-goal invalid only when viewpoint cell not known FREE; Nav2 status/timeout retire only that goal's frontier cluster (cluster-only); goal timeout 120→75 s; 134 tests pass. Live diag21 launched as TEST-0130.

**TEST-0130 diag21 (`e2030cb`):** full 1800 s run — ATE 0.1767 m PASS, 0 collisions, maps/artifacts PASS, 0 losses; localization excellent (graph 0.01–0.20 m, accepted 397, rejects 970 while raw VO 0.65–1.47 m). Coverage collapsed to **0.6859** / INCOMPLETE: 20 failed goals = 958 sim s (mean 48 s) because TEST-0129 relaxed invalidation let phantom-band goals run to 75 s timeouts instead of ~13 s invalid aborts; south 255 m² + north 69 m² unvisited, robot bounced y≈15–20. Fix TEST-0131 (`2c305d4`): nearest-frontier scoring (`max_gain_m2=3.0`, `travel_weight=0.50`), restore fast clearance-based invalid abort, keep timeout 75 s + failed-cluster retirement; 133 tests pass. Live diag22 launched as TEST-0132.

**TEST-0132/0133/0134 diag22 attempts + scoring revert:** first diag22 startup stalled (robot never spawned; NOT RUN, aborted). Relaunch diag22b with nearest-frontier scoring (max_gain 3 m², travel 0.50) revealed 0.5 m micro-goals ((0.55,0.05),(1.05,0.05)…) — aborted at t≈18 s and reverted scoring to validated gain utility (`travel_weight=0.20`, uncapped gain) while keeping fast invalid abort + 75 s timeout + failed-cluster retirement (`e82cb5f`, 133 tests). Live diag22c launched as TEST-0135.

**TEST-0135 diag22c (`e82cb5f`):** full 1800 s run — ATE 0.1756 m PASS, 0 collisions, maps/artifacts PASS, 0 losses; graph 0.01–0.24 m despite raw VO up to 3.0 m and 1263 guard rejects. South strip fully covered, north reached y=21.02; coverage **0.9467** (missed 57.80 m² vs 54.21 allowed — short by just **3.59 m²**) and INCOMPLETE because six 75 s timeouts burned 447 s (five consecutive around x≈4.55 y -8..-14). Fix TEST-0136 (`f91fb51`): stall watchdog (25 s without 0.5 m approach progress → `stalled`, cluster retired once), 133 tests pass. Live diag23 launched as TEST-0137.

**TEST-0137 diag23 (`f91fb51`):** full 1800 s — **ATE 0.0883 m PASS** (tied best), 0 collisions, maps/artifacts PASS, 0 losses; coverage **0.9430** (short **7.61 m²** of 0.95) and INCOMPLETE. Stall watchdog worked (11 stalls at ~25–57 s) but 16 invalid (439 s) + 13 failed (523 s) = 962 s lost; west corridor seq44–54 ten consecutive stalled/invalid goals (~350 s) because Nav2 local inflation 0.65 stalled DWB in narrow passages; missed north-west 38.7 m² + west pockets 13.8 m² + SE edge 7 m². Fix TEST-0138 (`baf5cf4`): local inflation 0.65→0.55, global 0.85→0.70, terrain buffer 0.15→0.25, 133 tests; live diag24 launched as TEST-0139.

**TEST-0139 diag24 (`baf5cf4`):** full 1800 s — ATE **0.1818 m PASS**, 0 collisions, maps/artifacts PASS, 0 losses; coverage **0.9433** (missed 61.49 m²; short 7.27 m²), INCOMPLETE. Missed north-west strip 39.78 m². 60 goals: 17 reached (604 s), 19 invalid (237 s), 18 failed (734 s; 16 stalled, 1 timeout, 1 rejected) — west-room/north-band goals behind barriers/shelf burned ~971 s total. Root cause: occupancy mapper applied **508 bilinear 2.5 cm/0.5° correction warps**, smearing thin obstacles (only 2,679 occupied cells inside envelope; barrier row dashed, shelf_big_4 face fragmented) so the planner routed through solid barriers/shelves. Fix TEST-0140 (`05adba0`): correction resample thresholds 0.10 m/1.0°, nearest-neighbour resample, occupied hit 0.85→1.20, free margin 0.10→0.15 m; 135 tests. Live diag25 launched as TEST-0141.

**TEST-0141 diag25 (`05adba0`):** full 1800 s — **ATE 0.1386 m PASS**, 0 collisions, maps/artifacts PASS, 0 losses; mission explored everything (43 reached/19 failed/8 switches; north 16,508 samples x[-13.4,8.7], west room 4,731 samples x[-14.0,-10.4] y[8.2,23.7]) and **live /map at stamp 1192 evaluated 99.72% coverage** (only 3.06 m² missed). Final saved map dropped to **0.9274** because 40 alternating ±0.11 m nearest-neighbour grid warps (map→odom oscillation under frozen SLAM accepted 99) tore 65.8 m² FREE→UNKNOWN + 12.9 m² FREE→OCCUPIED in west/NW; also 407 halo/speckle frontier clusters kept the mission chasing 0.5–4 m² phantom goals to INCOMPLETE. Fixes: TEST-0142 (`0fcda77`) seal UNKNOWN within 0.30 m of obstacles and ≤5-cell speckles before frontier detection (offline 407→22 clusters, main goals→3); TEST-0143 (`623bef0`) stabilized grid frame (scans inserted at `_applied_map_to_odom`) + 0.25 m/1° correction hysteresis; 138 tests. Live diag26 launched as TEST-0144.

**TEST-0144 diag26 (`623bef0`):** full 1800 s — **ATE 0.1388 m PASS**, maps/artifacts PASS, 0 losses; **collisions 133 FAIL** (robot grazed person collision box at (-12,15) during cleanup seq50 travel; box east face -11.62 vs lidar blob -12.2); **coverage 0.9393 FAIL**, INCOMPLETE. Main exploration worked: live `/map` at stamp 1084 **coverage 0.9948** (5.65 m² missed), entered cleanup t≈1050. Old cleanup thresholds then produced 26 cleanup goals (>870 s) on sub-0.9 m² speckles. Final map dropped to 0.9393 because 9 late nearest-neighbour warps (sim ≈1500–1534, after SLAM accepted 339→404) shifted the already-accurate map ~2.5 m off the fixed map frame: 43.5 m² FREE→UNKNOWN + 21.1 m² FREE→OCCUPIED (trajectory ATE stayed 0.139 m). Fixes: TEST-0145 (`e059f40`) bounded cleanup safety net 3 cells/1.5 m²; TEST-0146 (`0af9fe2`) never warp grid on map→odom corrections (insert at live map→scan in fixed frame), 138 tests. Live diag27 launched as TEST-0147.

**TEST-0147 diag27 (`0af9fe2`):** full run — **FINISHED PASS**, **ATE 0.1236 m PASS**, **0 collisions PASS**, maps/artifacts PASS, 0 losses, coherent map (occupied F1 0.311 vs 0.04–0.17 before; no warps). **Coverage 0.944621 FAIL** (missed 60.04 m², short 5.83 m²) because the mission FINISHED early at t=799 s after 23 goals with the north-west strip (33.63 m²) and west room (26.2 m²) unexplored: at (5.75,22.07), `generate_viewpoints` sorted candidates by robot path distance and capped at 64, so all evaluated viewpoints were 9–12 m from the far frontier with gain ≤0.37 m² < 0.5 → choose_goal None. Fix TEST-0148 (`97e947f`): rank candidates by Euclidean distance to nearest frontier cell before the cap; offline on diag27 map choose_goal now returns (-5.45,23.95) gain 20.79 score 18.39; 139 tests. Live diag28 launched as TEST-0149.

**TEST-0149 diag28 (`97e947f`):** **PASS ALL GATES** — FINISHED, coverage **0.999239**, ATE **0.098161 m**, 0 collisions, maps/artifacts OK, 0 losses; sim 1071.4 s (1.98 h wall), path 372.9 m, known area 1325.3 m²; graph error 0.02–0.18 m (accepted 394/rejected 543, raw VO ≤0.71 m), occupied F1 0.352. Frontier-proximity ranking took the mission into the north strip/west room; bounded cleanup → FINISHED; no-warp map coherent; 0 collisions. Sequential acceptance seeds 11/22/33 launched (`accept-gui-final1`, TEST-0150–0152).

**TEST-0150 acceptance seed 11 (`accept-gui-final1`, `97e947f`):** **PASS ALL GATES** — FINISHED, coverage **0.999894** (missed only 0.12 m²), ATE **0.116582 m**, 0 collisions, maps + `map.png` + `replay.mp4` OK, 0 tracking losses; sim 812.4 s, path 301.0 m, known area 1332.8 m²; 20 reached / 1 timeout / 1 invalid / 2 switches; seed 22 auto-started 02:21:08 UTC (healthy). Acceptance score **1/3**.

**TEST-0151 acceptance seed 22 (`accept-gui-final1`, `97e947f`):** **PASS ALL GATES** — FINISHED, coverage **0.999961** (missed 0.04 m² = 17 cells), ATE **0.1062 m**, 0 collisions, maps + `map.png` + `replay.mp4` OK, 0 tracking losses; sim 1150.2 s, path 440.5 m, known area 1331.5 m²; 20 reached / 6 failed (4 timeout, 2 stalled) / 1 invalid / 3 switches; seed 33 auto-started (~04:30 UTC, healthy). Acceptance score **2/3**.

**TEST-0152 acceptance seed 33 (`accept-gui-final1`, `97e947f`):** **PASS ALL GATES** — FINISHED, coverage **0.960668** (missed 42.64 m² < 54.21 allowed), ATE **0.098196 m**, 0 collisions, maps + `map.png` + `replay.mp4` OK, 0 tracking losses; sim 1371.3 s, path 496.7 m, known area 1271.5 m²; 25 reached / 8 failed (7 stalled, 1 timeout) / 2 invalid / 6 switches. **ACCEPTANCE PASS (3/3 seeds)**: seed 11 0.999894 / 0.116582 m / 0; seed 22 0.999961 / 0.1062 m / 0; seed 33 0.960668 / 0.098196 m / 0; all FINISHED, 0 collisions, 0 losses. Archived under `docs/acceptance/attempt23/`. Held-out oldbag full replay started 07:18 UTC (`oldbag-final-full`). `v0.1.0` tag pending replay + final checks.

**TEST-0153 held-out oldbag full replay with final config (`97e947f`):** **REPLAY_OK / PASS** — ATE RMSE **0.2341 m ≤0.25** (max 0.2885 m, final 0.2695 m, final yaw −0.0015 rad), tracking **0.9999** (TRACKING 38,875 / LOST 2, no cascade), 30,088 poses, 1,877 nodes, 207 accepted / 1,668 rejected SLAM (DR guard rejects 0.33 m raw offsets), pending 0, untrusted false, optimizer 19.53 ms, 3 raw map jumps max 2.85 m/s, 0 VO jumps, limiter max step 0.0099 m/0.00261 rad, wheel_rx 0 (oldbag), wall 10,630 s (~2.95 h at rate 1.0). Final checks: 139 tests pass, compileall/YAML clean. **Tagged annotated `v0.1.0`.**
