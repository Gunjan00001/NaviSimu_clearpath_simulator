# NaviSimu Change History & Fix Log

This is the consolidated engineering history of the NaviSimu v0.1.0 prototype on branch `build/foundation`.
Every experiment, failure, blocker, and retest is preserved append-only in [`failure.md`](failure.md);
this file summarizes what changed, why, and the commit/test reference for each fix.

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

## Test Count Progression

| Stage | Tests |
|---|---|
| Foundation pure logic/config | 68 |
| Mapper yaw/margin + solid visuals + safety updates | 69–71 |
| Spawner + envelope + shelf texture tests | 74–81 |
| Unique PBR textures + renderer tests (current) | **84** |

Run `pixi run python -m pytest -q` to verify.
