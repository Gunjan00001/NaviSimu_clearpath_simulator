# Warehouse Exploration and Mapping — Design

**Date:** 2026-12-22
**Status:** Approved in chat; implementation plan written (`docs/plan.md`)
**Scope:** Autonomous exploration and mapping by a wheeled Clearpath robot spawned at the centre of a Gazebo warehouse, starting with no map.

## 1. Goal and success

The robot starts at the warehouse centre, consumes only simulated sensor data, explores the reachable warehouse, and stops with a saved 2D occupancy map and a saved cuVSLAM landmark map.

**Runtime stopping rule:** no reachable, non-blacklisted frontier remains after one cleanup pass.

**Acceptance gates for a full warehouse run**

| Gate | Value |
|---|---|
| Termination | Frontier exhaustion plus completed cleanup (`FINISHED`), not timeout or crash |
| Coverage | At least 95% of ground-truth reachable free area is known-free in the final map |
| Collisions | Zero simulated contacts |
| Saved outputs | 2D occupancy map and cuVSLAM map both exist and load |
| Localization | cuVSLAM trajectory RMSE against ground truth at most 0.25 m |

The 95% and RMSE figures are measured offline. The robot cannot see ground-truth reachable area.

**Acceptance runs:** three full warehouse runs with different physics/sensor seeds; every hard gate must pass on each run.

## 2. Confirmed decisions

- Wheeled Clearpath robot in `clearpath_simulator` (ROS 2 Jazzy, Gazebo Harmonic); no legged robot.
- NaVILA (`arXiv:2412.04453`) informs only the slow-planner/fast-controller split. The VLA and locomotion policy do not run.
- Runtime host is native Ubuntu 24.04 with an NVIDIA GPU. Windows/WSL are development clients. (This deployment runs the Ubuntu 24.04 userspace and ROS/Gazebo stack inside the project's RoboStack environment on the cluster GPU node; see §3.3.)
- Sensors: one front RGB-D camera, one 360° 2D LiDAR, IMU, wheel odometry. Sensor topics/configuration are adjusted in bring-up; the exploration code uses canonical remapped topics.
- Known warehouse envelope: the robot is given only the building's outer rectangular dimensions in its `map` frame — `x ∈ [-15.1, 15.1]`, `y ∈ [-25.0, 25.2]` m (30.2 m × 50.2 m, read from the supplied warehouse/reference frame; same values in `mapper.yaml` and `navsimu.yaml`). No interior layout (shelves, doorways, rooms) is given or read from the reference map; the interior remains sensor-discovered. Cells outside this envelope are clipped to blocked in `/map` and in the planning grid, so unbounded exterior space through the open doorway is neither a frontier, information gain, nor a navigable goal.
- cuVSLAM is the only localization authority, the only visual SLAM source, and its adapter is the only publisher of `map → odom → base_link`. It runs in Multisensor mode through a thin adapter. Production is RGB-D-only (`use_imu: false`): cuVSLAM 17.0.1's experimental RGB-D + IMU inertial path glitches during driving on this runtime (documented deviation in §3.3 and `failure.md` TEST-0041–TEST-0045); the IMU stream remains bridged/recorded for the adapter's planar yaw-rate factor and `use_imu:=true` remains available for diagnostics. Isaac ROS 4.5's Jazzy RGB-D wrapper is the fallback only; never run two SLAM systems. **Approved 2026-12-26 amendment:** one planar pose-graph smoother inside the adapter (§3.4) fuses cuVSLAM raw visual odometry, gated cuVSLAM SLAM pose observations, relative wheel-odometry increments, and planar IMU yaw-rate; wheel odometry and IMU never publish pose/TF themselves.
- Our custom code is the occupancy mapper, frontier utility planner, mission state machine, and evaluator. Nav2 handles path planning, control, and ordinary recovery.
- First version assumes shelves and people are stationary during a run. Live LiDAR still protects against unmapped obstacles.
- Deliberately deferred: next-best-view tours, submap re-rendering, dynamic-obstacle decay, semantic labels, real-robot deployment.

**External dependency assumption:** the workspace is empty and the supplied robot/environment/map repositories have not arrived. Bring-up benchmarks against upstream `clearpath_simulator` `jazzy` (`warehouse` world) and a sensor-equipped Clearpath platform. Supplied repositories replace bring-up configuration only; the topic contract below is unchanged.

## 3. Architecture

```text
Gazebo Harmonic + clearpath_gz (warehouse)
  RGB-D + IMU + 360° 2D LiDAR + wheel odom, sim time
        │
        ├──────────────► cuVSLAM adapter ──► map→odom→base_link, status, native map save
        │                       │
        └──────────────► occupancy mapper (custom)
                                │  scan + TF at scan stamp
                                ▼
                         /map (5 cm log-odds grid)
                                │
                                ▼
                  mission + frontier planner (custom)
                                │  NavigateToPose
                                ▼
     Nav2 planner/controller → twist_mux → collision monitor → robot
                                ▲
                   recovery twist (localization-loss only)
```

### 3.1 Canonical interfaces

Bring-up remaps actual simulator topics to these names.

| Direction | Topic / action / service | Type | Owner / purpose |
|---|---|---|---|
| Input | `/navsimu/camera/rgb` | `sensor_msgs/Image` (`rgb8`) | Aligned RGB, at least 640×480, 15–30 Hz |
| Input | `/navsimu/camera/depth` | `sensor_msgs/Image` (`32FC1`, metres) | Pixel-aligned depth; adapter converts to `uint16` millimetres |
| Input | `/navsimu/camera/info` | `sensor_msgs/CameraInfo` | Pinhole intrinsics |
| Input | `/navsimu/imu` | `sensor_msgs/Imu` | 100–200 Hz |
| Input | `/navsimu/scan` | `sensor_msgs/LaserScan` | 360°, 10–15 Hz, finite range at least 12 m (otherwise `min(scan.range_max, 12 m)`) |
| Input | `/navsimu/wheel_odom` | `nav_msgs/Odometry` | Relative planar motion factor inside the adapter's single pose-graph smoother; no TF/pose authority; recorded in diagnostics bags |
| Input | `/clock` | `rosgraph_msgs/Clock` | Every node uses simulated time |
| Output | TF `map → odom`, `odom → base_link` | TF | cuVSLAM adapter only |
| Output | `/navsimu/localization/status` | `std_msgs/String` | `INITIALIZING`, `TRACKING`, `LOST` |
| Output | `/navsimu/localization/slam_pose` | `geometry_msgs/PoseStamped` (`map`) | Corrected robot pose |
| Service | `/navsimu/localization/save_map` | `std_srvs/Trigger` | Saves native cuVSLAM map to configured run directory |
| Output | `/map` | `nav_msgs/OccupancyGrid` (`map`) | Custom occupancy mapper, published at 2 Hz with transient-local QoS |
| Action | `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Mission node → Nav2 |
| Internal | `/navsimu/cmd_vel_nav` | `geometry_msgs/TwistStamped` | Nav2 controller output (see §3.3) |
| Internal | `/navsimu/cmd_vel_recovery` | `geometry_msgs/TwistStamped` | Mission node, only during localization recovery |
| Internal | `/navsimu/cmd_vel_mux` | `geometry_msgs/TwistStamped` | `twist_mux` output, priority recovery > navigation |
| Output | `/cmd_vel` | `geometry_msgs/TwistStamped` | `nav2_collision_monitor` output to robot (platform twist_mux external input) |
| Output | `/navsimu/exploration/status` | `std_msgs/String` | Current mission state name |

**Ground-truth isolation:** Gazebo ground-truth pose and contact events go only to `/navsimu/ground_truth/pose` and `/navsimu/contacts`, consumed only by the evaluation recorder. No robot-stack node subscribes to either topic.

### 3.2 Safety chain

```text
Nav2 controller → /navsimu/cmd_vel_nav ─┐
                                        ├─ twist_mux → /navsimu/cmd_vel_mux → collision monitor → /cmd_vel
recovery node   → /navsimu/cmd_vel_recovery ─┘
```

- `twist_mux` gives recovery priority 10 with a 0.2 s timeout, navigation priority 1 with a 0.5 s timeout. When no input is fresh, `twist_mux` outputs zero velocity.
- `nav2_collision_monitor` uses `/navsimu/scan` in `base_link` to stop or slow the robot before contact. Its Jazzy `source_timeout` is 0.5 s; stale scan data cannot keep a moving command alive.
- Nav2 no longer publishes `/cmd_vel` directly.

### 3.3 Bring-up amendments from the pinned upstream stack

These points were verified in the source of the pinned external repositories after
the design was approved; the external repositories themselves stay unedited.

- **Stamped command chain.** Upstream `clearpath_simulator` (`clearpath_common/clearpath_control/config/twist_mux.yaml`) runs the robot's platform `twist_mux` with `use_stamped: true`, so its external input `/cmd_vel` expects `geometry_msgs/TwistStamped` and the diff-drive controller only accepts stamped velocity. Therefore the NaviSimu chain is stamped end to end: Nav2 `controller_server`/`behavior_server`, our `twist_mux` (`use_stamped: true`), `nav2_collision_monitor` (`enable_stamped_cmd_vel: true`) and the mission recovery publisher all use `TwistStamped`.
- **Sensor overlay.** The pinned `clearpath_generator_gz`/`clearpath_generator_common` generators hard-code the 2D LiDAR at 40 Hz and the J100 built-in IMU at 50 Hz, and `clearpath_gz/robot_spawn.launch.py` generates the description and spawns without an injection point. `navsimu_bringup/launch/sim.launch.py` therefore runs the same four generator steps itself and inserts `scripts/attach_overlay.py` between parameter generation and spawn. The overlay appends `<gazebo>` blocks to the generated `robot.urdf.xacro`: a 10 Hz, 360°, 720-beam, 25 m `gpu_lidar` on `lidar2d_0_laser` (`/navsimu/scan_gz`), a 100 Hz IMU on `imu_0_link` (`/navsimu/imu_gz`), and contact sensors on the five final SDF collision links (`/navsimu/contacts_gz`): the chassis, camera and LiDAR collisions lumped onto `base_link` (`base_link_fixed_joint_lump__chassis_link_collision`, `...__camera_0_link_collision_1`, `...__lidar2d_0_link_collision_2`) plus the four wheel-link collisions. A repo-local copy of the world SDF is patched to append `libgz-sim-contact-system.so` after the other world plugins so it observes the robot spawned at runtime, and to append static visual-only boxes (`scripts/solid_visuals.py`) matching the solid collision geometry of `shelf_big` (2.1×18×6 m), `shelf` (3.6×0.6×1.8 m) and `Jersey Barrier` (upright + base): the upstream rack meshes are open/open-sided, so `gpu_lidar` rays otherwise pass through their visual mesh and clear the physically solid footprint as free (TEST-0053; 17 overlays in `warehouse.sdf`, no collision elements added). The boxes use generated PBR `albedo_map` feature textures: unique 128×128 non-periodic random-block/noise PNGs (`clearpath_setup/worlds/navsimu_shelf_texture_*.png`, one per shelf/barrier) rather than flat grey or a shared periodic checker, because a close-up featureless box caused cuVSLAM RGB-D VO pose jumps (TEST-0062) while a repeated periodic checker caused visual aliasing, odometry drift, and wrong loop closures (TEST-0064). All generated files stay in `clearpath_setup/` (git-ignored); each acceptance run passes its own `setup_path:=<run_dir>/clearpath_setup` so concurrent jobs never overwrite each other's generated URDF/world.
- **Sensor mounts on the J100 (2026-12-28, `docs/plan-sensor-mounts.md`).** `default_mount` is attached to `chassis_link` at the top-deck plane `z = 0.184 m`, and `front_0_mount` is its child on the same plane. Flush-on-deck sensor placement (sensor `xyz z = 0` on those deck mounts) was tested live in TEST-0093 and degraded cuVSLAM tracking (camera optical centre only ~1.3 cm above the chassis top; repeated 1.2–1.9 m/s VO jumps and 0.95 m error by t=21 s), so the plan's approved fallback is used: two real pinned Clearpath `post` mounts (`clearpath_mounts_description/urdf/post.urdf.xacro`, `model: single`, 0.04×0.02 m box posts) raise the mount tops and both sensors keep zero `xyz` offsets on them. `robot.yaml`: `post_0` on `front_0_mount` height `0.20 m` with `camera` (`intel_realsense` d435) parent `post_0_mount`; `post_1` on `default_mount` height `0.25 m` with `lidar2d` (`hokuyo_ust`) parent `post_1_mount`; both sensors `xyz: [0,0,0]`, `rpy: [0,0,0]` (no free-floating sensor offsets). Resulting `base_link` frames: `post_0_mount` z=0.384 m, camera bottom screw z=0.384 m, `camera_0_link` z=0.3965 m, post_1_mount z=0.434 m, `lidar2d_0_link` (Hokuyo bracket base) z=0.434 m, laser plane `lidar2d_0_laser` z=0.4814 m — identical validated extrinsics to the pre-mount robot, now visibly supported by posts. Guarded by `test_robot_mounts.py` (TEST-0092/0094). Sensor models/frequencies/TF frames, LiDAR range/beams/rate (10 Hz, 720, 0.10–25.0 m), planner `sensor_range_m` 12.0 m, Nav2/collision radii, and wheel contacts are unchanged; the SDF lumped base_link collisions after adding posts are `chassis_link_collision`, `post_0_link_collision_1`, `camera_0_link_collision_2`, `post_1_link_collision_3` (hokuyo upstream is visual-only) and `bringup.yaml` contact targets were updated to match (test_overlay). Live contract 7/7 PASS, 0 collisions, 0 losses, 0 jumps, 0.004 m map-vs-GT at t≈55 s, screenshot `runs/mount-verify/gz_follow_crop.png`.
- **Canonical topics.** `/navsimu/camera/{rgb,depth}` come from `ros_gz_image image_bridge` on the `rgbd_camera` topics `/sensors/camera_0/{image,depth_image}` (`rgb8`, `32FC1` metres); `/navsimu/camera/info`, `/navsimu/scan`, `/navsimu/imu` come from `ros_gz_bridge parameter_bridge`; `/navsimu/wheel_odom` relays `/platform/odom` (the EKF is disabled in `config/robot.yaml`, `platform.enable_ekf: false`, so nothing but cuVSLAM publishes `odom → base_link` and there is no `/platform/odom/filtered`).
- **Ground-truth pose.** Evaluation mode bridges Gazebo's `PosePublisher` topic `/model/robot/pose` (the robot model entry carries the world pose of `base_link`); `/world/<world>/pose/info` is not used because its bridged `TFMessage` has empty `child_frame_id` values. Contact events arrive on `/navsimu/contacts_gz`. Wheel contact sensors report persistent resting contacts with `ground_plane`, so evaluation mode bridges `/navsimu/contacts_gz` to `/navsimu/contacts_raw` and runs `navsimu_eval contacts_filter`, which republishes only non-ground contacts on `/navsimu/contacts` (`ros_gz_interfaces/Contacts`); the recorder also ignores ground-plane pairs when counting contacts.
- **cuVSLAM adapter details.** The runtime target is the pre-built PyCuVSLAM **17.0.1** `cu12` wheel (read-only source pinned to tag `v17.0.1`, commit `51631ba358ea51262342f9ae649820d639363eb9`; the earlier `main`/v18.0.0 pin had no matching public wheel). API: the adapter constructs `vslam.core.Odometry(rig, odom_cfg)` and `vslam.core.Slam(rig, odom.get_primary_cameras(), slam_cfg)` separately (PyCuVSLAM 17.0.1 wheel; top-level `cuvslam` re-exports `Tracker` and calibration types only). `OdometryConfig(odometry_mode=OdometryMode.Multisensor, multisensor_settings=OdometryMultisensorSettings(depth_camera_ids=[0], depth_scale_factor=1000.0, enable_depth_stereo_tracking=True), rectified_stereo_camera=False, async_sba=False, use_motion_model=True)`; `SlamConfig(sync_mode=False, max_map_size=0, throttling_time_ms=10000)` keeps every keyframe with asynchronous SLAM updates and throttles loop-closure/PGO spacing (TEST-0116: live TEST-0114 telemetry showed async `Slam.track` blocking the tracking callback 1.6-3.4 s and a sustained 3-5 core background-SLAM storm when loop-closure optimization ran under shared-node contention, stalling frame intake/health/TF; throttling spaces loop closures out while keeping cuVSLAM SLAM loop closures enabled). The 44 GiB full-bag replay A/B matrix (TEST-0073/0074) selected `sync_mode=True` + baseline `async_sba=True` (ATE 0.1062 m vs 0.3615 m baseline, 15 vs 16 map jumps; confirmation 0.2473 m, TEST-0075). Unthrottled live non-headless runs failed due to adapter starvation at RTF ~0.46 (TEST-0076: 483–1213 losses) and `async_sba=False` tracked but hit a late 10 m SLAM map jump (TEST-0078: ATE 2.352 m). Physics wall pacing is capped at `real_time_factor: 0.15` (simulated dynamics/stamps unchanged), and `sync_mode=True` is retested live under that cap (TEST-0079); `planar_constraints=True` gave 16.39 m and `use_motion_model=False` 1.386 m, both rejected; pure VO (`use_slam=False`) drifts ~4.8 m live, so it is not a production option. `save_map(folder, callback)` is asynchronous and reports its real success flag via the callback. Rig frames are `camera_0_color_optical_frame` and `imu_0_link` from the J100 URDF. **Production localization is RGB-D-only (`use_imu: false`)**: the IMU is not added to the cuVSLAM rig, so the adapter uses the visual-only multisensor pose solve. The adapter keeps status `INITIALIZING`, withholds TF/poses (so mission/Nav2 stay stopped), and forces a keyframe every frame until cuVSLAM commits a keyframe with at least 50 observations and 20 landmarks at rest (`startup_min_keyframe_observations: 50`, `startup_min_keyframe_landmarks: 20`); it logs the startup keyframe and only then begins feeding SLAM and reporting `TRACKING` (TEST-0046/0051). This fixes the constant 0.134 rad yaw-frame offset caused by the SLAM origin being set on a weak early keyframe. This is a documented deviation from RGB-D + IMU fusion: on clean recorded data (651 frames, 100 Hz IMU) every IMU-enabled configuration glitched during steady straight driving (base ATE 0.1858 m, 0.5282 m max; noise/SBA/SLAM/motion-model/lever-arm variants all failed), while RGB-D-only gave ATE 0.0115 m, 0.0216 m max, 0 jumps, and save_map success (TEST-0041–TEST-0045). Root cause: cuVSLAM 17.0.1's experimental Multisensor inertial factor uses `1/imu_frequency_hz` as the dt of the first IMU sample in each camera interval and ignores the sample phase relative to the camera stamp; with 30 Hz frames and 100 Hz IMU (9/12 ms jitter) the per-frame preintegrated dt error is −5…+7 ms (std 4.87 ms), injecting position error every frame that grows only while moving (static error 0.0000 m) and snaps 3–4 s into motion. Rig extrinsics, IMU alignment, timestamps, and intrinsics were verified consistent (`T_cam_imu` matches the URDF; integrated gyro 0.79990 rad vs GT 0.79995 rad). When `use_imu:=true` (diagnostics only), IMU samples are fed with `register_imu_measurement(0, ...)` in non-decreasing timestamp order before each frame; gravity/bias initialization needs >=20 keyframes spanning >=2 s, so the adapter forces keyframes (`Tracker.Internals.kf_override_frame_selection=True`) for pairs 1–20 and then sparse retries from pair 63 every 5 frames until `get_last_gravity()` succeeds, keeping status `INITIALIZING` until then and not feeding SLAM during the forced burst. RGB and depth arrive from separate image bridges; the adapter buffers both and pairs exact stamps within `depth_sync_tolerance_s: 0.01` sim s (adjacent 30 Hz frames are 33 ms apart), in either arrival order. Image/IMU callbacks only buffer; a 20 ms sim-time timer feeds paired frames to `Tracker.track` only after an IMU sample at or after the frame stamp has been received (1 s wall fallback), and `_flush_imu` registers every IMU sample `<= image_stamp`, eliminating the callback-starvation drops that reset Multisensor tracking. The RGB intake deterministically decimates the 30 Hz camera stream by `rgb_stride: 2` (15 Hz to cuVSLAM, skipped frames counted as `rgb_skip`, not drops) because shared-node live diagnostics measured ~115–165 ms per cuVSLAM track (p90 ~150 ms) versus the 222 ms full-rate RTF 0.15 frame budget; full-rate frame drops produced small raw-VO yaw offsets and raw-SLAM map warps, while a fixed 15 Hz stream leaves 444 ms per frame (~3× headroom), bounds inter-frame motion to ≤ 0.033 m / 0.053 rad at Nav2 limits, and keeps the bounded queue (fresh 4 frames, batch drain) for transient stalls. cuVSLAM's asynchronous SLAM pose is exactly identity until its background thread processes the first keyframe, which then defines the SLAM origin at the robot's current pose; `SlamOriginAligner` therefore publishes the cuVSLAM odometry pose (same tracker, start-base frame) until the raw SLAM pose is non-identity and latches the rigid transform aligning it to odometry, avoiding the initial 0.5 m/3 deg loss observed in live smokes. When IMU mode is enabled, `get_last_gravity()` gates `TRACKING` and SLAM startup so gravity/bias initialization completes at rest, removing a ~0.10 rad heading bias that appeared when initialization fired during initial rotation. The adapter conjugates rig poses by the static `base_link <- camera_0_color_optical_frame` transform (`B @ T_world_rig @ inv(B)`), so published `base_link` pose in `map`/`odom` is identity at the robot start pose.
- **Cluster runtime environment (this deployment).** The login node is Rocky Linux 8.8 (glibc 2.28) with no GPU; `jiit-gpu01` (8×A100, driver 525.147.05, CUDA 12.3, glibc 2.28) is reached through PBS batch jobs. ROS 2 Jazzy, Gazebo Harmonic, Nav2 and the Clearpath generators run from the project-local RoboStack/pixi environment (`pixi.toml`/`pixi.lock`, Python 3.12, RoboStack mutex 0.16, `libabseil==20260526.0`, pytest 8). The cuVSLAM 17.0.1 wheel requires glibc ≥ 2.39, so cuVSLAM runs inside an Ubuntu 24.04 base rootfs under `runs/` (official `ubuntu-base-24.04.5` tarball) via Bubblewrap on the GPU node, using the same `.pixi` Python/ROS libraries; the host's NVIDIA driver libraries and the CUDA 12 `cublas`/`cusolver`/`cusparse`/`nvJitLink` libraries are mounted read-only into the rootfs. Ubuntu 24.04 Mesa packages (`libgl1-mesa-dri`, `libglx-mesa0`, `libegl-mesa0` and dependencies) are extracted into the rootfs so OGRE2 uses headless EGL software rendering (`LIBGL_ALWAYS_SOFTWARE=1`, `/dev/dri` hidden); ROS DDS inside the chroot uses `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` with localhost discovery. Canonical camera/scan/IMU/clock bridges publish reliable QoS; the adapter, mapper, and contract checker subscribe reliably (best-effort sensor QoS dropped ~1 MB image frames on the 1-CPU GPU job). Runtime artifacts under `runs/` are git-ignored; reusable clone/runtime setup and PBS submission scripts live in tracked `scripts/cluster/` (`setup_runtime.sh`, `bwrap_exec.sh`, `cyclonedds.xml`, `run_smoke_gpu.pbs`, `run_acceptance_gpu.pbs`, `run_phase0_gpu.pbs`).
- **Reference map.** `navsimu_eval/reference/warehouse.{pgm,yaml}` are the unchanged `clearpath_nav2_demos` (`jazzy`) `maps/warehouse.*` files; spawn `(0, 0, 0)` is on free floor with 1.31 m clearance. See `reference/README.md`.
- **Collisions file semantics.** The recorder creates `ground_truth.csv` and `collisions.csv` with headers at startup; a header-only `collisions.csv` means the recorder ran and no contact message arrived (zero collisions, so the gate passes); a missing or malformed `collisions.csv` fails the collisions gate.
- **Full-stack runtime hardening (verified on the cluster runtime).** (1) The canonical camera/scan/IMU/clock bridges publish reliable QoS and the adapter, mapper, and contract checker subscribe reliably; best-effort dropped ~1 MB image frames on the 1-CPU GPU-node chroot. Camera overlay stays at the pinned 30 Hz RGB-D rate (contract 15–30 Hz). (2) The GPU-node chroot sets `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` with `CYCLONEDDS_URI` pointing to `scripts/cluster/cyclonedds.xml` / the run copy (`MaxAutoParticipantIndex=200`; the default index range could not accommodate the ~30-node full stack). (3) `lifecycle_manager_navigation.autostart` is `false`; `navsimu_bringup/nav2_startup_gate.py` waits for `/navsimu/localization/status == TRACKING` and a valid `map -> base_link` transform, then calls `/lifecycle_manager_navigation/manage_nodes` STARTUP, avoiding controller activation blocking on TF during simultaneous startup. Nav2 Jazzy's costmap `width`/`height` parameters are integers (`6`, not `6.0`). (4) The cuVSLAM adapter runs under a `MultiThreadedExecutor` with the `save_map` service in its own callback group so tracking continues while the native map is written (3600 s wall wait for the callback, raised from 1200 after a 61k-frame recovery run timed out saving a 471 MB map in TEST-0067; mission simulated-time wait 600 s). It re-stamps the latest `map->odom` and `odom->base_link` transforms at the current simulated time every 0.02 s for up to 0.40 s after the last valid pose (below the 0.5 s localization-loss threshold) so scan-time TF lookups in the mapper, Nav2 costmaps, and collision monitor interpolate between poses instead of failing with extrapolation-into-future errors; after 0.40 s without a pose it stops refreshing and stale localization/TF stops motion. Startup RGB/depth buffering and timer-driven tracking are described in the adapter bullet above. (5) Nav2 lifecycle `bond_timeout` is 30.0 s (the 4 s default shut down navigation under shared-node stalls during 1-CPU clustered runs, TEST-0047/0048), `lifecycle_manager_navigation` autostart stays handled by `nav2_startup_gate.py`, and `ensure_controllers.py` runs as a fallback: after 15 s it reads `/controller_manager/list_controllers` and calls `controller_manager spawner --controller-manager-timeout 300` with **only** the controllers that are not active (passing an already-active controller made the Jazzy spawner fail configure and abort before loading the missing `platform_velocity_controller`, TEST-0058 seed 22), because upstream `clearpath_control` hard-codes a 60 s spawner timeout; Gazebo runs at `-v 1` to cut NFS console I/O. (6) Frontier planning is exact but faster: cluster cells outside the robot's 4-connected FREE component are skipped, cluster cells are tested nearest-first, candidates are visited in increasing path distance and evaluation stops once 64 visible candidates exist, and information gain is cached per candidate cell within one `choose_goal` call. `choose_goal(..., nearest_start_max_m=1.5)` lets the mission recover from a robot cell that is transiently inside the 0.60 m planning clearance. Nav2 global costmap `robot_radius` is 0.50 m (SmacPlanner2D treats inscribed radius as lethal, keeping paths clear of shelf corners); local costmap `robot_radius` is 0.45 m and `inflation_radius` is 0.65 m (matching the 0.45 m collision-monitor StopZone and 0.65 m SlowdownZone; 0.40 m + wide 0.85 m halo made DWB stall near shelf corners), DWB `BaseObstacle.scale` is 0.02; and mission replacement goals wait for the cancelled old goal's result before sending the new `NavigateToPose` goal (avoiding a Nav2 `bt_navigator` cancel/send race that aborted replacements). (7) `controller_server.FollowPath` wraps DWB in Nav2 `RotationShimController` (`angular_dist_threshold: 0.785`, `forward_sampling_distance: 0.5`, `rotate_to_heading_angular_vel: 0.8`, `max_angular_accel: 1.0`, `closed_loop: false`, `rotate_to_goal_heading: true`, `use_path_orientations: false`): DWB alone stays at ±0.042 rad/s when a new path starts nearly 180° behind the robot because its `PathAlign` forward point lies on the backward path extension and `PathDist`/`GoalDist` are invariant under in-place rotation (TEST-0055). The shim rotates in place to the path heading before handoff and also takes over final goal-yaw rotation within XY goal tolerance; `GoalAlign` stays omitted (it conflicts with frontier-facing goal yaw near the goal) and `RotateToGoal` remains in DWB. `closed_loop: false` is required because the default closed-loop path reads current angular velocity from `controller_server`'s `/odom` subscription, which has no publisher in this stack, clamping the shim to `max_angular_accel * dt = 0.05 rad/s` (TEST-0056); open-loop mode ramps from its own last command to 0.8 rad/s.

### 3.4 Planar pose-graph localization amendment (approved 2026-12-26)

Plan: `docs/plan-localization-pose-graph.md`; approval supersedes the B3 no-setting stop endpoint as the path to `v0.1.0`, keeping every gate, seed count, isolation rule, cluster-only retirement, envelope clip, and RTF cap unchanged.

- **Single pipeline / TF ownership:** cuVSLAM adapter remains the only localization node and only publisher of `map → odom` and `odom → base_link`. cuVSLAM raw visual odometry remains `odom → base_link`; its origin-aligned raw SLAM pose is only a candidate map observation. The smoother output replaces the raw SLAM map pose/TF when `pose_graph_enabled: true`; when disabled the existing `SlamOriginAligner` path is used unchanged for A/B replay.
- **Allowed inputs only:** graph state is 2D pose `(x, y, yaw)` in the start-anchored map frame (z, roll, pitch fixed to spawn plane); factor inputs are relative cuVSLAM VO increments, relative wheel-odometry increments at fresh/paired node timestamps (drop an interval's factor on stale/missing data), integrated planar IMU gyro-z increments (J100 IMU z axis matches base yaw, verified positive from the retained bag), and cuVSLAM SLAM-pose candidates. Never ground truth, reference map, LiDAR scan bearings, or evaluation-only topics.
- **Graph:** nodes created each `node_spacing_m: 0.5` m or `node_max_dt_s: 1.0` s simulated; node 0 fixed at `(0, 0, 0)`. Factors: VO relative (plan starting sigma xy 0.05 m, yaw 0.02 rad; production TEST-0114 sigma xy **0.15 m**, yaw **0.04 rad** so contention-corrupted VO direction cannot steer the wheel/gyro graph while the VO factor remains present), wheel relative (sigma xy 0.005 m, yaw 0.005 rad), gyro yaw (production TEST-0120 sigma **1e-5 rad**, near-rigid: full recorded-bag wheel+gyro DR yaw error is ≤0.3° over 1834 s, and a looser gyro sigma let raw-SLAM translation drift twist graph yaw in TEST-0119), and unary SLAM candidate (production TEST-0120 sigma xy **0.20 m**, yaw 0.05 rad). A SLAM candidate is accepted only when (1) its innovation against the current graph prediction is translation ≤ `0.50 m` (user-approved retune 0.30→0.50 m on 2026-12-30, TEST-0118) and yaw ≤ `0.10 rad`, and (2) the TEST-0120 multi-node relative-motion consistency guard passes: its absolute offset from an independent dead-reckoned chain (built from the allowed relative VO/wheel/gyro factors only, never SLAM) is ≤ `0.25 m` / `0.03 rad` (tightened in TEST-0123 after TEST-0122 live diag17b showed raw-SLAM corruption settling at persistent 0.30–0.43 m / 0.04–0.07 rad offsets during shared-node contention while clean live dr_xy was ≤0.16 m and dr_yaw ≤0.018 rad), and its displacement over the last `20` nodes differs from the DR displacement over the same window by ≤ `0.08 m` / `0.05 rad`. Smooth raw-SLAM warps (live TEST-0119 diag16: 1.2 m drift over ~180 nodes with 0.22 m RMSE raw VO) fail the window test; accurate SLAM differs from DR only at DR's slow drift rate and passes, with abrupt loop closures accepted after at most the 20-node window clears. Guards are extra tightening on top of the unchanged graph gate; accepted observations use a Huber loss (`huber_delta: 1.5` in whitened residual units), rejected observations are logged with `innovation_xy/yaw`, `dr_xy/yaw`, `window_xy/yaw` and reasons (`xy_gate`, `yaw_gate`, `dr_xy_gate`, `dr_yaw_gate`, `dr_window_xy_gate`, `dr_window_yaw_gate`) and never enter the graph. False 8.7–10 m closures are still rejected >17× by the graph gate. Sparse Gauss-Newton/Levenberg (`scipy.sparse`, max 5 iterations) solves on node add/period.
- **Continuous output:** `T_map_base_smooth` is the latest optimized node pose propagated by the visual-odometry increment to the current frame; `map → odom = T_map_base_smooth @ inverse(T_odom_base)`. The published `map → odom` correction is rate-limited to `0.15 m/s` and `0.15 rad/s` simulated; if pending correction exceeds `0.75 m` or remains undrained beyond `5 s` simulated, the newest accepted SLAM candidate is removed (only when it belongs to the current pending window, within 0.5 s of the pending start; older anchors predating the window are never popped, and a bounded residual keeps draining under VO jitter/limiter lag) and the graph re-optimized; if pending still exceeds `0.75 m`, localization is held `LOST` (no raw multi-metre jump is ever published); the hold clears only after pending stays inside `0.75 m` for a `1.0 s` simulated recovery dwell while the limiter keeps converging, and status still requires `recover_after_s` of fresh continuous poses before returning to `TRACKING` (TEST-0112). `/navsimu/localization/{slam_pose,vo_pose,odometry}`, TF refresh, startup-keyframe gate, `LocalizationHealth`, QoS, and save-map behavior stay as specified.
- **Diagnostics required:** adapter log/summary reports accepted/rejected SLAM observations with innovation size, node count, factor counts, optimizer iterations/cost/residual/time, published correction step, pending correction, raw cuVSLAM map-jump count, and tracking losses.
- **Production cuVSLAM mode with smoother:** asynchronous cuVSLAM SLAM (`slam_sync_mode: false`, never block live adapter), `async_sba: true`, `use_imu: false`, `use_slam: true`, `use_motion_model: true`, `slam_planar_constraints: false`, non-headless, RTF cap `0.15`, evaluator radius `0.31 m`. `pose_graph_enabled` starts `false` in config until offline replay proof (Task 4).
- **Bag capture & validation gates:** diagnostic bag recording includes `/navsimu/wheel_odom`; retained old 44 GiB bag validates VO + gyro + SLAM gating + TF continuity with wheel factor disabled (old bag lacks wheel). New long non-headless bag captured at RTF 0.15. Offline rate-0.5 replay A/B must show full-bag ATE RMSE ≤ 0.25 m, continuous tracking / no tracking-loss cascade, zero frame starvation attributable to the smoother, optimizer inside live RTF budget, false closures rejected, published map→odom step within limiter, and no GT/reference/scan inputs. Then one live non-headless diagnostic seed 11 (FINISHED, 0 collisions, coverage ≥95%, ATE ≤0.25 m, no warps), then three sequential non-headless acceptance seeds 11/22/33; tag `v0.1.0` only on 3/3 pass. Trial counts and prior failures remain in `failure.md` (TEST-0001…TEST-0079 plus new IDs).

## 4. Occupancy mapping

- Growing grid, 0.05 m cells, row 0 at minimum y, origin at lower-left corner of cell (0,0). Unknown is not stored as a small probability; it starts neutral.
- Scan update per beam: endpoint `+1.20` (TEST-0140; was `+0.85` so one stray free miss could erase a single barrier/shelf hit: `0.85 − 0.40 = 0.45 < 0.70`), cells traversed before endpoint `−0.40` (stopping `free_space_margin_m = 0.15 m` short of a measured endpoint so 1–3 cm localization jitter and grazing rays cannot toggle a boundary cell between adjacent columns/rows and erase an occupied face; TEST-0054/TEST-0140), clip to `[−4.0, +4.0]`. Beam angle in the map frame is `angle_min + i*angle_increment + robot_yaw`; the `yaw` argument of `integrate_scan` must be added (TEST-0054: omitting it mapped every scan in robot-zero orientation). Free when `log-odds <= −0.40`; occupied when `>= +0.70`; otherwise unknown. Values are initial calibration parameters.
- Beams below `range_min` are ignored. Beams above `range_max` clear free cells only to `range_max`; no endpoint is marked.
- The grid grows with padding of `sensor_range + 2 m` around each scan origin.
- A 0.1 m planning grid is made by 2×2 conservative coarsening: any occupied fine cell → occupied; otherwise all four free → free; else unknown.
- Before frontier detection and virtual-scan gain, the mission planning grid seals UNKNOWN cells within `frontier_halo_radius_m = 0.30 m` of known OCCUPIED cells and 8-connected UNKNOWN components of at most `min_unknown_component_cells = 5` planning cells (0.05 m²) to OCCUPIED (TEST-0142). The `free_space_margin_m = 0.15 m` ray margin leaves a thin UNKNOWN band around every mapped obstacle face, and occlusions leave small UNKNOWN speckles; both touch FREE cells and otherwise register forever as tiny frontier clusters. In TEST-0141 diag25 the mission reached 99.72% coverage but still saw 407 frontier clusters (289 with ≥3 cells) at t≈1200 s and chased 1–4 m² negative-score phantom goals toward the deadline; on the same map sealing reduced clusters to 22 and valid main goals to 3 (all ≤1.8 m²), so exploration terminates FINISHED once real frontiers are exhausted. FREE cells (clearance/passability) and the published `/map` are unchanged; genuine unknown regions farther than 0.30 m from obstacles and larger than 5 cells remain frontiers.
- On a cuVSLAM correction of `map → odom`, compare consecutive transforms. If translation is at least `correction_translation_threshold_m = 0.10 m` or yaw is at least `correction_yaw_threshold_rad = 1.0°` (TEST-0140), pause insertion, rigidly shift the log-odds grid by `new_correction × inverse(old_correction)` using nearest-neighbour resampling (`order=0`), then resume; smaller corrections accumulate without touching the grid. TEST-0139 diag24 showed the original 0.025 m / 0.5° bilinear resampling was applied 508 times in one 1923 s run and diffused thin obstacles below the occupied threshold: the final map had only 2,679 occupied cells inside the envelope, the west barrier row was a dashed line with y 4.5–7.5 and 14.5–16.8 missing, and the shelf_big_4 south face had free holes; the mission's planning grid therefore found clearance ≥0.50 m paths through physical barriers/shelves and burned 971 s (19 invalid + 16 stalled goals) on unreachable west-room/north-band viewpoints. Nearest-neighbour resampling preserves 1-cell obstacle amplitude; larger thresholds cut grid resamples ~10×. Submaps remain deferred.
- `/map` publishes trinary values: `-1` unknown, `0` free, `100` occupied. Before publication, cells whose centres fall outside the known warehouse envelope (§2) are clipped to `100` (blocked); interior free/occupied/unknown cells are unchanged. This gives Nav2's global costmap and the planner a hard building boundary while leaving the interior unknown until observed. Nav2 uses `/map` in `map`; global costmap does not plan through unknown. Local costmap uses live `/navsimu/scan`. Mission known-area accounting counts only cells inside the envelope so artificial exterior occupancy never counts as exploration progress.

## 5. Exploration algorithm

### 5.1 Planning grid

- Cells with occupancy FREE and clearance at least `min_clearance_m` are passable. Planning clips the grid to the known warehouse envelope (§2) as defense in depth: exterior cells become `OCCUPIED`, so frontier detection (free cells touching unknown) and virtual information-gain rays stop at the building boundary instead of treating exterior space as unexplored warehouse.
- Clearance is Euclidean distance to the nearest cell that is not known-free. Unknown and clipped-exterior cells therefore block clearance and keep viewpoints at least `min_clearance_m` inside the envelope.
- Initial values: robot radius 0.35 m, safety margin 0.15 m, `min_clearance_m = 0.50 m`, `preferred_clearance_m = 0.80 m`. Robot radius is replaced from the actual robot model during bring-up.
- Shortest paths use 8-connected Dijkstra on passable cells, edge cost 1 or √2 times 0.1 m, no diagonal move when either orthogonal neighbour is blocked.

### 5.2 Frontier clusters

- Frontier cell: FREE cell with an 8-neighbour that is UNKNOWN.
- Clusters are 8-connected components of frontier cells.
- Normal exploration requires at least 3 cells; cleanup lowers the minimum to 1 cell.
- Frontier identity is ephemeral; it is never used to remember failure.

### 5.3 Viewpoints

For each cluster, candidate viewpoints are passable cell centres on a 0.5 m lattice inside the cluster bounding box expanded by `sensor_range_m`, with:

1. finite path distance from the robot;
2. the candidate is not within `blacklist_radius_m` of a blacklisted viewpoint (`blacklist_radius_m = 1.0 m`);
3. line of sight to at least one cell of the cluster through known-free planning cells;
4. a clearance buffer: candidates with `clearance_m >= min_clearance_m + viewpoint_clearance_buffer_m` (`0.60 + 0.25 = 0.85 m`, TEST-0125/TEST-0138) are preferred so viewpoints stay valid while the robot approaches and the map updates; if no viewpoint meets the buffered threshold in a cluster, selection falls back to `min_clearance_m = 0.60 m` so tight reachable areas are not lost.

If more than 64 candidates qualify, keep the 64 with smallest path distance, tie-breaking by row, then column. Goal yaw faces the cluster centroid.

The viewpoint is the grid cell centre; the robot may stop up to one planning cell (0.1 m) from it.

### 5.4 Information gain and utility

- Virtual 360° scan: 72 rays at 5° increments up to `sensor_range_m` (default 12 m, never above LiDAR range). Rays pass through unknown cells and stop at the first known-occupied cell or at range.
- `information_gain_m2` = number of distinct unknown cells hit × (0.1 m)². Duplicate hits from multiple rays count once.
- Score:

```text
score = gain_m2
        − 0.20 × path_distance_m
        − 0.50 × max(0, 0.80 − clearance_m)
```

TEST-0131 briefly tried nearest-frontier exploration (`max_gain_m2 = 3.0`, `travel_weight = 0.50`), but TEST-0132 showed this produced 0.5 m micro-goals because the nearest frontier viewpoint was always one 0.5 m lattice step ahead (robot crept goal-to-goal at (0.55,0.05), (1.05,0.05)…). Reverted to the validated gain-based utility above; the time saved by fast invalid aborts, 75 s timeout and failed-cluster retirement is retained.

- Normal exploration requires `gain_m2 >= 0.5`; cleanup requires `gain_m2 >= 0.1`. Unreachable or below-threshold clusters produce no goal.

### 5.5 Goal selection and hysteresis

- Re-evaluate once per simulated second while a goal is active.
- Keep the current goal until it is reached, becomes invalid, the action aborts/times out, localization pauses, or a different goal scores at least 125% higher on three consecutive evaluations (`switch_margin: 1.25`, `switch_confirmations: 3`; TEST-0125 raised from 25%/2 to 75%/3 after TEST-0124 diag18 preempted north-strip goal seq 75 at 16.70 for a 28.29 phantom-frontier goal; TEST-0127 raised to 125%/3 after TEST-0126 diag19 again preempted north-opening goal seq 25 at 15.40 for a 27.93 phantom goal that became invalid; the 2.25× threshold blocks these 1.7–1.85× phantom preemptions while allowing genuine >2.25× improvements).
- On arrival, wait 1.0 simulated second of map settling before replanning.
- Goal timeout is 75 simulated seconds (TEST-0129; reduced from 120 after full runs showed the longest successful goal at ~65 s while unreachable west-cluster timeouts burned 702 sim s in diag20); the mission cancels and treats it as a failed goal. Additionally, a goal is cancelled as `stalled` after `stall_timeout_s = 25 s` simulated without at least `stall_progress_m = 0.5 m` of approach progress toward its viewpoint (TEST-0136, after diag22c lost 447 sim s to six 75 s timeouts and finished coverage 0.9467, 3.6 m² short); stalled failures use the same cluster-only retirement.

### 5.6 Failure blacklist and retries

- A failed goal: blacklist its viewpoint (`x, y`, radius 1.0 m) and return to planning. For Nav2 status failures and timeouts (`failure_retires_cluster`), the mission additionally retires that goal's specific frontier cluster cells (cluster-only, no radial dead zone; TEST-0129) so neighboring viewpoints of the same unreachable cluster are not re-attempted for repeated timeouts. Transient action-server rejections/result exceptions only blacklist the viewpoint; other remaining valid viewpoints of the cluster compete normally.
- Never retry a blacklisted viewpoint in that mission.
- **Cluster-only retirement after zero-progress or invalid viewpoints.** Each goal snapshots the known map area (`FREE + OCCUPIED` cells inside the warehouse envelope) when dispatched; after arrival and the 1 s map settle, if the known area grew by less than `max(0.25 m², 0.02 × predicted_gain_m2)`, the goal added no useful information. The same retirement runs when a selected viewpoint becomes invalid before completion (clearance below `min_clearance_m` in the updated map). TEST-0129 briefly relaxed this to abort only when the cell was no longer `FREE`, but TEST-0126 diag21 showed that let phantom unknown-band goals run to 75 s timeouts (20 failures = 958 sim s); TEST-0131 restored the fast clearance-based invalid abort (~13 s) while keeping cluster retirement on Nav2 status/timeout failures. In all retirement cases the mission retires only the specific free frontier cells of that goal's `FrontierCluster` via the `ignored_frontier` mask passed to `choose_goal`, and blacklists that viewpoint's 1 m cell. It adds **no radial dead zone** around it: neighboring frontiers and valid interior viewpoints within 12 m remain eligible, so an unproductive frontier is attempted once and then ignored without retiring the surrounding warehouse. (Earlier 12 m `dead_zones` and `open_boundary_beam_fraction` exclusion behavior from TEST-0057–TEST-0065 are superseded; see `failure.md` and `docs/acceptance-recovery-design-addendum.md`.)
- **Exterior boundary is the warehouse envelope only.** Cells outside the known warehouse envelope (§2, §4, §5.1) are clipped to blocked in the published `/map` and planning grid. No-return `INF`/NaN LiDAR beams through an open doorway are not an exploration target because exterior cells are not unknown interior space. `nonfinite_beam_fraction` may be logged for diagnostics, but it must not create a no-frontier exclusion zone or cancel a valid viewpoint.
- Blacklist entries are written to the run summary.

### 5.7 Cleanup and stopping

- Normal phase ends when no cluster yields a goal meeting the normal thresholds.
- Cleanup runs once: minimum cluster size 1, minimum gain 0.1 m², same safety, reachability, line-of-sight, and blacklist rules. Each remaining goal is attempted at most once.
- When cleanup yields no goal, the mission enters `SAVE`; final state is `FINISHED`.
- If the tracking-recovery or simulated-time limit ends the run, the mission saves partial outputs and ends `FAILED_SAFE` or `INCOMPLETE` respectively.

## 6. Mission state machine

States: `WAIT_FOR_SENSORS`, `EXPLORE`, `EXECUTE_GOAL`, `CLEANUP`, `EXECUTE_CLEANUP_GOAL`, `PAUSE_RECOVERY`, `SAVE`, `FINISHED`, `INCOMPLETE`, `FAILED_SAFE`.

Key transitions:

- `WAIT_FOR_SENSORS` → `EXPLORE` when localization is `TRACKING` and the robot cell is known-free with clearance.
- `EXPLORE` → `EXECUTE_GOAL` when a normal goal is chosen; `EXPLORE` → `CLEANUP` when none exists.
- `CLEANUP` → `EXECUTE_CLEANUP_GOAL` when a cleanup goal is chosen; `CLEANUP` → `SAVE` (`FINISHED`) when none exists.
- `EXECUTE_GOAL` on success or terminal failure → `EXPLORE`; `EXECUTE_CLEANUP_GOAL` on success or terminal failure → `CLEANUP`.
- Any active state + `LOST` → `PAUSE_RECOVERY`; cancel the Nav2 goal. Inside a 60 simulated-second recovery window (increased from 10 after shared-node stalls exceeded 10 sim s, TEST-0061; rotation still capped at 90°), recovery publishes a 0.2 rad/s in-place rotation for at most 90° (about 7.9 s) and stops immediately when status returns to `TRACKING`. Collision monitor still gates `/cmd_vel`.
- `PAUSE_RECOVERY` + `TRACKING` → `EXPLORE`; recovery window expiry without `TRACKING` → `SAVE` (`FAILED_SAFE`).
- Simulated-time deadline: 1800 s after entering `EXPLORE` the first time. Any active state + deadline → `SAVE` (`INCOMPLETE`).
- `SAVE` writes occupancy map, cuVSLAM map, trajectory, and summary, then enters the terminal state matching the exit reason.

## 7. Outputs and evaluation

Each run directory `runs/<UTC timestamp>/` contains:

- `map.pgm`, `map.yaml`: ROS map-server trinary PGM (unknown 205, free 254, occupied 0), top row = max y; `resolution: 0.05`, `mode: trinary`, `free_thresh: 0.25`, `occupied_thresh: 0.65`, `negate: 0`.
- `cuvslam_map/`: native cuVSLAM saved map, non-empty.
- `trajectory.csv`: `t_sim,x,y,yaw` of `/navsimu/localization/slam_pose` in `map`.
- `map.png`: rendered final occupancy map with trajectory, start/final pose, goal viewpoints, and metrics.
- `replay.mp4`: H.264 replay animation of the robot trajectory over the final map with live time/path HUD (rendered offline by `scripts/render_replay.py`; required output in the acceptance harness).
- `summary.json`: terminal state, exit reason, simulated duration, path length, known free area, tracking losses, blacklisted viewpoints, map-save status.
- `ground_truth.csv`, `collisions.csv`: written only by the evaluation recorder.

Evaluation inputs: run directory and a reference occupancy map of the warehouse aligned to the robot's start frame. The reference is never mounted or published inside the robot stack.

Metrics:

- **Reachable free mask:** free cells of the reference map eroded by the robot's **physical horizontal footprint radius** about `base_link` (circumscribed radius measured from the generated robot collision geometry), restricted to the connected component containing the spawn cell. It is not the planner's safety clearance or Nav2 inflation radius. Measured from the generated J100 URDF collision geometry in `/tmp` xacro output (chassis `0.42×0.31×0.184 m`, four wheels `r=0.098 m`, lidar/camera boxes): max horizontal distance **0.3092 m** at the wheel corners `(±0.229, ±0.208) m`; evaluator default `--robot-radius 0.31` m (ceil(0.31/0.05)=7-cell disk, same 433,669-cell mask as 0.35 m; recorded in `navsimu_eval/reference/README.md`). Never choose the radius to raise the coverage score.
- **Coverage:** fraction of reachable-mask cells whose world position is FREE in the final map.
- **Map score:** occupied precision/recall/F1 and free/occupied IoU over the aligned evaluation extent.
- **ATE RMSE:** estimated trajectory interpolated at ground-truth times; Euclidean position error.
- **Long-run localization validation:** before acceptance on changed cuVSLAM settings or the planar pose-graph smoother, replay one recorded representative sensor bag through the real cuVSLAM adapter for each candidate setting and compare with a separate evaluation-only ground-truth trajectory (ATE RMSE, early/late-window error, tracking-loss intervals, map-jump count/speed, accepted/rejected SLAM candidates, optimizer ms/update, published/pending correction). Change one setting at a time; adopt a setting only if it lowers ATE and map jumps without increasing tracking loss or frame starvation. Offline replay is diagnostics/evaluation only, never a robot runtime input. If no supported cuVSLAM setting or gated smoother meets the gate, stop and request a design decision; do not relax the gate or add a second SLAM. Pose-graph validation gates: full-bag replay ATE ≤ 0.25 m, continuous tracking/no loss cascade, zero frame starvation, optimizer fits live RTF 0.15 budget, false closures rejected, limiter never exceeds 0.15 m/s or 0.15 rad/s simulated, and only VO/wheel/gyro/gated-SLAM inputs. Then one live non-headless diagnostic seed 11, then three sequential seeds 11/22/33 before `v0.1.0`.
- **Collisions:** count of contact events during the run.
- **Report:** JSON plus exit code 0 only when all hard gates pass.

## 8. Workspace and versioning

Own overlay packages under `navsimu_ws/src/`:

- `navsimu_bringup`: launch, robot/sensor overlay, Nav2, collision monitor, twist mux, RViz.
- `navsimu_explorer`: cuVSLAM adapter, occupancy mapper, frontier planner, mission node, pure core modules and tests.
- `navsimu_eval`: ground-truth recorder, metrics, evaluator CLI and tests.

External repositories are pinned through `navsimu.repos`; their resolved commits are recorded. Release tags are `v<major>.<minor>.<bugfix>`; first release `v0.1.0` after three passing acceptance runs, bug fixes increment the third number.

## 9. References

- cuVSLAM: https://github.com/nvidia-isaac/cuVSLAM (Multisensor RGB-D + IMU mode; `examples/multisensor/README.md`)
- Clearpath simulator, Jazzy: https://github.com/clearpathrobotics/clearpath_simulator/tree/jazzy
- NaVILA: https://arxiv.org/abs/2412.04453
- Isaac ROS Visual SLAM 4.5 (fallback wrapper): https://nvidia-isaac-ros.github.io/v/release-4.5/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_visual_slam/index.html
