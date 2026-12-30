#!/usr/bin/env python3
"""cuVSLAM Multisensor (RGB-D + IMU) adapter and the only localization authority.

Publishes map -> odom -> base_link TF, /navsimu/localization/{status,slam_pose,vo_pose,odometry},
and the save-map service. ROS messages are converted to cuVSLAM's rig convention
(rig = camera 0 optical frame); all published poses are for ``base_link``.

Targets the PyCuVSLAM 17.0.1 release wheel API (cu12) with Multisensor RGB-D +
IMU odometry and SLAM enabled through the Odometry/Slam objects that the
Python Tracker wrapper composes (so startup keyframe forcing for IMU gravity
initialization stays out of the SLAM pose graph).
"""

from __future__ import annotations

import collections
import math
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from .localization_core import (
    INITIALIZING,
    DepthFrameBuffer,
    LocalizationHealth,
    SlamOriginAligner,
    anchor_base_pose,
    depth_m_to_mm,
)
from .pose_graph import (
    PlanarPoseGraphSmoother,
    Pose2D,
    PoseGraphConfig,
    integrate_gyro_yaw,
    matrix_from_pose2d,
    pose2d_from_matrix,
    yaw_from_quaternion,
)

_ZERO_TIME = Time()


def _pose_matrix(pose) -> np.ndarray:
    """4x4 from a cuVSLAM Pose or a ROS pose (translation + xyzw rotation)."""
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = Rotation.from_quat(np.asarray(pose.rotation, dtype=np.float64)).as_matrix()
    t[:3, 3] = np.asarray(pose.translation, dtype=np.float64)
    return t


def _tf_matrix(tf) -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    tr = tf.transform.translation
    q = tf.transform.rotation
    t[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    t[:3, 3] = [tr.x, tr.y, tr.z]
    return t


def _invert(t: np.ndarray) -> np.ndarray:
    inv = np.eye(4, dtype=np.float64)
    inv[:3, :3] = t[:3, :3].T
    inv[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return inv


def _xyzw(t: np.ndarray) -> np.ndarray:
    return Rotation.from_matrix(t[:3, :3]).as_quat()


def _stamp_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _stamp_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _fill_pose_stamped(msg: PoseStamped, t: np.ndarray, frame_id: str, stamp) -> None:
    q = _xyzw(t)
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.pose.position.x = float(t[0, 3])
    msg.pose.position.y = float(t[1, 3])
    msg.pose.position.z = float(t[2, 3])
    msg.pose.orientation.x = float(q[0])
    msg.pose.orientation.y = float(q[1])
    msg.pose.orientation.z = float(q[2])
    msg.pose.orientation.w = float(q[3])


def _fill_transform(ts: TransformStamped, parent: str, child: str, t: np.ndarray, stamp) -> None:
    q = _xyzw(t)
    ts.header.stamp = stamp
    ts.header.frame_id = parent
    ts.child_frame_id = child
    ts.transform.translation.x = float(t[0, 3])
    ts.transform.translation.y = float(t[1, 3])
    ts.transform.translation.z = float(t[2, 3])
    ts.transform.rotation.x = float(q[0])
    ts.transform.rotation.y = float(q[1])
    ts.transform.rotation.z = float(q[2])
    ts.transform.rotation.w = float(q[3])


def _image_array(msg: Image, channels: int) -> np.ndarray | None:
    """Convert a ROS Image (rgb8/bgr8 or 32FC1) into a contiguous numpy array."""
    if msg.height == 0 or msg.width == 0:
        return None
    if channels == 3:
        if msg.encoding not in ('rgb8', 'bgr8'):
            return None
        row_bytes = int(msg.width) * 3
        if int(msg.step) < row_bytes:
            return None
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        raw = raw[: int(msg.step) * int(msg.height)].reshape(int(msg.height), int(msg.step))
        arr = raw[:, :row_bytes].reshape(int(msg.height), int(msg.width), 3)
        return arr[:, :, ::-1].copy() if msg.encoding == 'bgr8' else arr.copy()
    if channels == 1:
        if msg.encoding != '32FC1':
            return None
        row_values = int(msg.step) // 4
        if row_values < int(msg.width):
            return None
        raw = np.frombuffer(bytes(msg.data), dtype=np.float32)
        raw = raw[: row_values * int(msg.height)].reshape(int(msg.height), row_values)
        return raw[:, : int(msg.width)].copy()
    return None


class CuVSLAMAdapter(Node):
    def __init__(self) -> None:
        super().__init__('cuvslam_adapter')
        defaults = {
            'rgb_topic': '/navsimu/camera/rgb',
            'depth_topic': '/navsimu/camera/depth',
            'info_topic': '/navsimu/camera/info',
            'imu_topic': '/navsimu/imu',
            'base_frame': 'base_link',
            # Frames published by the Clearpath J100 URDF for config/robot.yaml:
            # Intel RealSense d435 color optical frame and J100 IMU link.
            'camera_frame': 'camera_0_color_optical_frame',
            'imu_frame': 'imu_0_link',
            'odom_frame': 'odom',
            'map_frame': 'map',
            'depth_scale_factor': 1000.0,
            'map_save_dir': '',
            'depth_sync_tolerance_s': 0.01,
            # Bound queued RGB frames so live RTF-0.15 backlogs drop stale
            # frames instead of letting queue latency exceed the 0.5 s sim
            # localization-loss TTL.
            'max_pending_rgb_frames': 4,
            # Deterministic intake decimation: the 30 Hz camera is fed to
            # cuVSLAM every Nth frame (2 -> 15 Hz sim). One cuVSLAM track takes
            # ~115-165 ms on the shared GPU node (p90 ~150 ms), so live RTF 0.15
            # arrival (4.5 frames/s wall) occasionally exceeded the 222 ms
            # full-rate budget and dropped irregular frames; those irregular
            # gaps produced small raw VO yaw offsets (then ~1.5 cm/m position
            # drift) and raw SLAM map warps caught late or rejected by the
            # 0.30 m gate (TEST-0104/0106). A fixed 15 Hz stream keeps the
            # 444 ms/frame budget ~3x above track time, avoids ongoing drops,
            # and bounds inter-frame motion to <= 0.033 m / 0.053 rad at
            # Nav2 limits (0.5 m/s, 0.8 rad/s).
            'rgb_stride': 2,
            'gyro_noise_density': 0.000244,
            'gyro_random_walk': 0.000019393,
            'accel_noise_density': 0.001862,
            'accel_random_walk': 0.003,
            # Must match the /navsimu/imu rate from the bring-up overlay (100 Hz).
            'imu_frequency_hz': 100.0,
            # cuVSLAM Slam.Config.max_map_size: 0 keeps every keyframe (no pruning).
            'slam_max_map_size': 0,
            # Odometry bundle-adjustment mode: false restores the clean full-rate
            # live VO behavior of TEST-0078 under RTF cap 0.15 (raw SLAM false
            # closures are now gated by the pose graph; TEST-0096/0098).
            'async_sba': False,
            'use_motion_model': True,
            'use_slam': True,
            # Loaded from cuvslam.yaml in production. The planar pose-graph
            # recovery plan requires asynchronous cuVSLAM SLAM (never block the
            # live adapter on sync optimization; TEST-0076/0079). replay_phase0
            # invokes this node without the YAML, so defaults mirror production.
            'slam_sync_mode': False,
            'slam_planar_constraints': False,
            # cuVSLAM Slam.Config.throttling_time_ms: minimum spacing between
            # loop-closure/PGO events. Live TEST-0114 window_max telemetry
            # showed async Slam.track blocking the tracking callback 1.6-3.4 s
            # (and a sustained 3-5 core background-SLAM CPU storm in one
            # window) when loop-closure optimizations ran under shared-node
            # contention; throttling loop closures spaces those events out.
            'slam_throttling_time_ms': 10000,
            # Attach the IMU to the cuVSLAM rig (Multisensor RGB-D + IMU).
            # Disabled by default: cuVSLAM 17.0.1's experimental Multisensor
            # inertial pose factor quantizes each frame's preintegrated dt
            # (first IMU sample uses 1/frequency, ignoring the phase offset to
            # the camera frame). With 30 Hz RGB-D + 100 Hz IMU that injects
            # +/-5-7 ms per-frame prediction error, which destabilizes the
            # pose during steady driving (TEST-0041..0046). RGB-D-only
            # Multisensor tracking is clean (~1 cm ATE, 0 jumps); the IMU
            # topic and parameters remain available for diagnostics.
            'use_imu': False,
            'imu_lever_arm': True,
            # Startup forced-keyframe policy for IMU gravity init (cuVSLAM needs
            # >=20 keyframes spanning >=2 s). Defaults: force pairs 1..20, then
            # sparse retries from pair 63 every 5 frames until gravity is ready.
            'startup_force_enabled': True,
            'startup_force_until_pairs': 20,
            'startup_retry_from_pair': 63,
            'startup_retry_every': 5,
            # RGB-D-only startup gate: hold status INITIALIZING (mission/Nav2
            # stay stopped) and force keyframes until a keyframe with enough
            # observations/landmarks is committed at rest. cuVSLAM defines its
            # odometry world frame at the first committed keyframe; if the robot
            # has already rotated before that (e.g. blank warm-up frames plus
            # the mission starting immediately), the whole trajectory inherits
            # a constant yaw offset (live smoke TEST-0046: 0.134 rad -> 1.17 m
            # ATE after 10 m of driving).
            'startup_min_keyframe_observations': 50,
            'startup_min_keyframe_landmarks': 20,
            'cuvslam_verbosity': 0,
            # Optional per-frame diagnostic CSV (empty = disabled).
            'diag_state_csv': '',
            # Wall-clock wait for cuVSLAM's async save_map callback; saving the
            # SLAM DB can take >10 s on a loaded node. Tracking continues on
            # another executor thread while this service callback waits.
            'save_map_timeout_s': 3600.0,
            'min_imu_samples_before_first_frame': 0,
            # Wall-clock grace period to wait for IMU samples covering a camera
            # frame before processing it anyway (protects against a stalled IMU).
            'imu_ready_timeout_s': 1.0,
            # Refresh map->odom->base_link at the current sim time between camera
            # frames so scan-time TF lookups (mapper, costmaps, collision monitor)
            # are bracketed and never extrapolate past the latest camera pose.
            'tf_refresh_period_s': 0.02,
            'tf_refresh_max_age_s': 0.40,
            # Planar pose-graph smoother (docs/plan-localization-pose-graph.md).
            # Enabled after Task 4 proof; production weights trust relative
            # wheel/gyro strongly over VO (TEST-0097; restored in TEST-0109
            # after VO-heavy asymmetric weights followed live VO drift).
            # Only relative VO/wheel/gyro factors and gated cuVSLAM SLAM-pose
            # candidates are inputs (never GT/reference/scan).
            'wheel_odom_topic': '/navsimu/wheel_odom',
            'pose_graph_enabled': True,
            'pose_graph_node_spacing_m': 0.5,
            'pose_graph_node_max_dt_s': 1.0,
            'pose_graph_sigma_vo_xy': 0.15,
            'pose_graph_sigma_vo_yaw': 0.04,
            'pose_graph_sigma_wheel_xy': 0.005,
            'pose_graph_sigma_wheel_yaw': 0.005,
            'pose_graph_sigma_gyro_yaw': 0.00001,
            'pose_graph_sigma_slam_xy': 0.20,
            'pose_graph_sigma_slam_yaw': 0.05,
            'pose_graph_slam_accept_xy_m': 0.50,
            'pose_graph_slam_accept_yaw_rad': 0.10,
            'pose_graph_slam_dr_xy_m': 0.25,
            'pose_graph_slam_dr_yaw_rad': 0.03,
            'pose_graph_slam_window_nodes': 20,
            'pose_graph_slam_window_xy_m': 0.08,
            'pose_graph_slam_window_yaw_rad': 0.05,
            'pose_graph_huber_delta': 1.5,
            'pose_graph_max_iterations': 5,
            'pose_graph_optimize_period_s': 1.0,
            'pose_graph_correction_xy_rate_mps': 0.15,
            'pose_graph_correction_yaw_rate_radps': 0.15,
            'pose_graph_max_pending_xy_m': 0.75,
            'pose_graph_max_pending_time_s': 5.0,
            'pose_graph_wheel_max_dt_s': 0.25,
            'pose_graph_gyro_max_gap_s': 0.25,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.rgb_topic = str(p('rgb_topic'))
        self.depth_topic = str(p('depth_topic'))
        self.info_topic = str(p('info_topic'))
        self.imu_topic = str(p('imu_topic'))
        self.base_frame = str(p('base_frame'))
        self.camera_frame = str(p('camera_frame'))
        self.imu_frame = str(p('imu_frame'))
        self.odom_frame = str(p('odom_frame'))
        self.map_frame = str(p('map_frame'))
        self.depth_scale_factor = float(p('depth_scale_factor'))
        self.map_save_dir = os.path.abspath(str(p('map_save_dir'))) if str(p('map_save_dir')) else ''
        if not self.map_save_dir:
            raise RuntimeError('cuvslam_adapter requires the map_save_dir parameter')
        self.depth_sync_tolerance_s = float(p('depth_sync_tolerance_s'))
        self.max_pending_rgb_frames = max(1, int(p('max_pending_rgb_frames')))
        self.rgb_stride = max(1, int(p('rgb_stride')))
        self.slam_max_map_size = int(p('slam_max_map_size'))
        self.async_sba = bool(p('async_sba'))
        self.use_motion_model = bool(p('use_motion_model'))
        self.use_slam = bool(p('use_slam'))
        self.slam_sync_mode = bool(p('slam_sync_mode'))
        self.slam_planar_constraints = bool(p('slam_planar_constraints'))
        self.slam_throttling_time_ms = int(p('slam_throttling_time_ms'))
        self.use_imu = bool(p('use_imu'))
        self.imu_lever_arm = bool(p('imu_lever_arm'))
        self.startup_force_enabled = bool(p('startup_force_enabled'))
        self.startup_force_until_pairs = int(p('startup_force_until_pairs'))
        self.startup_retry_from_pair = int(p('startup_retry_from_pair'))
        self.startup_retry_every = int(p('startup_retry_every'))
        self.startup_min_keyframe_observations = int(p('startup_min_keyframe_observations'))
        self.startup_min_keyframe_landmarks = int(p('startup_min_keyframe_landmarks'))
        self.cuvslam_verbosity = int(p('cuvslam_verbosity'))
        self.diag_state_csv = str(p('diag_state_csv'))
        if self.diag_state_csv and not os.path.isabs(self.diag_state_csv):
            self.diag_state_csv = os.path.join(self.map_save_dir, self.diag_state_csv)
        self._diag_state_handle = None
        self._diag_state_writer = None
        self.save_map_timeout_s = float(p('save_map_timeout_s'))
        self.tf_refresh_period_s = float(p('tf_refresh_period_s'))
        self.tf_refresh_max_age_s = float(p('tf_refresh_max_age_s'))
        self.imu_ready_timeout_s = float(p('imu_ready_timeout_s'))
        self.wheel_odom_topic = str(p('wheel_odom_topic'))
        self.pose_graph_enabled = bool(p('pose_graph_enabled'))
        self._pose_graph_cfg = PoseGraphConfig(
            node_spacing_m=float(p('pose_graph_node_spacing_m')),
            node_max_dt_s=float(p('pose_graph_node_max_dt_s')),
            sigma_vo_xy=float(p('pose_graph_sigma_vo_xy')),
            sigma_vo_yaw=float(p('pose_graph_sigma_vo_yaw')),
            sigma_wheel_xy=float(p('pose_graph_sigma_wheel_xy')),
            sigma_wheel_yaw=float(p('pose_graph_sigma_wheel_yaw')),
            sigma_gyro_yaw=float(p('pose_graph_sigma_gyro_yaw')),
            sigma_slam_xy=float(p('pose_graph_sigma_slam_xy')),
            sigma_slam_yaw=float(p('pose_graph_sigma_slam_yaw')),
            slam_accept_xy_m=float(p('pose_graph_slam_accept_xy_m')),
            slam_accept_yaw_rad=float(p('pose_graph_slam_accept_yaw_rad')),
            slam_dr_xy_m=float(p('pose_graph_slam_dr_xy_m')),
            slam_dr_yaw_rad=float(p('pose_graph_slam_dr_yaw_rad')),
            slam_window_nodes=int(p('pose_graph_slam_window_nodes')),
            slam_window_xy_m=float(p('pose_graph_slam_window_xy_m')),
            slam_window_yaw_rad=float(p('pose_graph_slam_window_yaw_rad')),
            huber_delta=float(p('pose_graph_huber_delta')),
            max_iterations=int(p('pose_graph_max_iterations')),
            optimize_period_s=float(p('pose_graph_optimize_period_s')),
            correction_xy_rate_mps=float(p('pose_graph_correction_xy_rate_mps')),
            correction_yaw_rate_radps=float(p('pose_graph_correction_yaw_rate_radps')),
            max_pending_xy_m=float(p('pose_graph_max_pending_xy_m')),
            max_pending_time_s=float(p('pose_graph_max_pending_time_s')),
            wheel_max_dt_s=float(p('pose_graph_wheel_max_dt_s')),
            gyro_max_gap_s=float(p('pose_graph_gyro_max_gap_s')),
        )
        if self.pose_graph_enabled and (self.slam_sync_mode or not self.use_slam):
            raise RuntimeError(
                'pose_graph_enabled requires asynchronous cuVSLAM SLAM '
                '(slam_sync_mode:=false) and use_slam:=true'
            )
        self._smoother = PlanarPoseGraphSmoother(self._pose_graph_cfg)
        self._noise = (
            float(p('gyro_noise_density')),
            float(p('gyro_random_walk')),
            float(p('accel_noise_density')),
            float(p('accel_random_walk')),
            float(p('imu_frequency_hz')),
        )

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.health = LocalizationHealth(lost_after_s=0.5, recover_after_s=0.5)
        self._loc_status = INITIALIZING
        self.status_pub = self.create_publisher(String, '/navsimu/localization/status', 10)
        self.slam_pose_pub = self.create_publisher(PoseStamped, '/navsimu/localization/slam_pose', 20)
        self.vo_pose_pub = self.create_publisher(PoseStamped, '/navsimu/localization/vo_pose', 20)
        self.odom_pub = self.create_publisher(Odometry, '/navsimu/localization/odometry', 20)

        self._odom = None
        self._slam = None
        self._vslam = None
        self._slam_aligner = SlamOriginAligner()
        self._smoother = PlanarPoseGraphSmoother(self._pose_graph_cfg)
        self._T_base_from_cam: np.ndarray | None = None
        self._wheel_odom_samples: collections.deque = collections.deque(maxlen=512)
        self._last_wheel_rx_stamp_ns: int | None = None
        # IMU gyro is integrated for pose-graph yaw factors even though the IMU
        # is never added to the cuVSLAM rig (use_imu stays false). Offline bag
        # check (TEST-0080): imu_0_link +z matches base_link +yaw, sign +1.
        self._gyro_samples: collections.deque = collections.deque(maxlen=2048)
        self._pg_last_node_stamp_s: float | None = None
        self._pg_last_node_vo: Pose2D | None = None
        self._prev_raw_diag_pose = None
        self._pg_untrusted_logged = False
        self._camera_info: CameraInfo | None = None
        self._depth_frames = DepthFrameBuffer(tolerance_s=self.depth_sync_tolerance_s, max_frames=64)
        self._pending_rgb: list[tuple[int, float, object, np.ndarray, float]] = []
        self._last_depth_stamp_s: float | None = None
        self._imu_queue: collections.deque = collections.deque(maxlen=8192)
        self._last_image_stamp_ns: int | None = None
        self._last_imu_rx_stamp_ns: int | None = None
        self._imu_latest_stamp_ns: int | None = None
        self._warned_depth = False
        self._warned_imu = False
        self._warned_rgb = False
        self._init_fail_logged = False
        self._gravity_ready = not self.use_imu
        self._startup_ready = False
        self._startup_ready_logged = False
        self._gravity_error_logged = False
        self._kf_internals = None
        self._tf_pair = None
        self._last_pose_stamp_s: float | None = None
        self._last_tf_stamp_ns: int = 0
        self._prev_diag_pose = None
        self._diag = {
            'rgb_rx': 0, 'depth_rx': 0, 'depth_drop': 0, 'pairs': 0, 'rgb_drop': 0,
            'rgb_skip': 0,
            'odom_ms_sum': 0.0, 'slam_ms_sum': 0.0, 'frame_ms_sum': 0.0, 'timed_frames': 0,
            'odom_ms_max': 0.0, 'slam_ms_max': 0.0, 'frame_ms_max': 0.0,
            'frame_gap_ms_max': 0.0, 'rgb_stamp_gap_s_max': 0.0,
            'last_rgb_stamp_ns': None, 'last_frame_wall_end': None,
            'last_vo_yaw': None, 'last_map_yaw': None,
            'imu_rx': 0, 'imu_sent': 0, 'imu_late': 0, 'track_none': 0,
            'imu_wait_timeouts': 0,
            'last_pair_ns': None, 'last_imu_ns': None,
            'max_vo_speed': 0.0, 'max_map_speed': 0.0,
            'vo_jumps': 0, 'map_jumps': 0,
            'slam_track_errors': 0,
            'last_vo_xy': None, 'last_map_xy': None,
            'max_img_gap_s': 0.0, 'max_imu_gap_s': 0.0,
            'wheel_rx': 0, 'wheel_invalid': 0, 'wheel_late': 0,
            'wheel_used': 0, 'wheel_missing': 0,
            'raw_map_jumps': 0, 'raw_max_map_speed': 0.0, 'raw_last_map_xy': None,
            'pose_graph_opt_ms': 0.0, 'pose_graph_iters': 0,
        }

        if self.diag_state_csv:
            try:
                import csv as _csv
                os.makedirs(os.path.dirname(os.path.abspath(self.diag_state_csv)), exist_ok=True)
                self._diag_state_handle = open(self.diag_state_csv, 'w', newline='')
                self._diag_state_writer = _csv.writer(self._diag_state_handle)
                self._diag_state_writer.writerow(
                    ['t', 'keyframe', 'n_obs', 'n_landmarks', 'grav_x', 'grav_y', 'grav_z']
                )
                self._diag_state_handle.flush()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'Cannot open diag_state_csv: {exc}')
                self._diag_state_writer = None

        # Reliable subscriptions: the canonical image topics are ~1 MB per
        # frame (640x480 rgb8/32FC1); best-effort sensor QoS drops most of them
        # over loopback/UDP (observed during bag replay), while the simulator
        # bridges publish reliable.
        sensor_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        imu_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=500,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.create_subscription(CameraInfo, self.info_topic, self._on_info, sensor_qos)
        self.create_subscription(Image, self.depth_topic, self._on_depth, sensor_qos)
        self.create_subscription(Image, self.rgb_topic, self._on_rgb, sensor_qos)
        self.create_subscription(Imu, self.imu_topic, self._on_imu, imu_qos)
        wheel_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Odometry, self.wheel_odom_topic, self._on_wheel_odom, wheel_qos)
        # Keep the potentially blocking save_map service callback off the
        # subscription/timer callback group so camera/IMU tracking continues
        # while the map is being written (MultiThreadedExecutor below).
        self._save_cb_group = MutuallyExclusiveCallbackGroup()
        self.create_service(
            Trigger, '/navsimu/localization/save_map', self._on_save_map,
            callback_group=self._save_cb_group,
        )
        self.create_timer(0.05, self._on_health_timer)
        self.create_timer(self.tf_refresh_period_s, self._on_tf_refresh)
        # Tracking runs from a timer in the default callback group (never inside
        # the image subscription callbacks), so queued IMU messages are delivered
        # between frames; a timer tick only processes frames whose IMU coverage
        # has already been received.
        self.create_timer(0.02, self._on_track_timer)
        self.get_logger().info(
            f'cuVSLAM adapter ready: camera_frame={self.camera_frame}, imu_frame={self.imu_frame}, '
            f'map_save_dir={self.map_save_dir}'
        )

    # ------------------------------------------------------------------ sensors
    def _on_info(self, msg: CameraInfo) -> None:
        self._camera_info = msg

    def _on_depth(self, msg: Image) -> None:
        arr = _image_array(msg, channels=1)
        if arr is None:
            if not self._warned_depth:
                self.get_logger().error(f'Depth image must be 32FC1, got {msg.encoding!r}; dropping frames')
                self._warned_depth = True
            return
        # Kept in a timestamp buffer: RGB and depth arrive from separate bridges
        # and may be delivered in either order for the same frame.
        stamp_s = _stamp_seconds(msg.header.stamp)
        self._diag['depth_rx'] += 1
        if self._depth_frames.add(stamp_s, depth_m_to_mm(arr)):
            self._last_depth_stamp_s = stamp_s
        else:
            self._diag['depth_drop'] += 1

    def _on_imu(self, msg: Imu) -> None:
        stamp = _stamp_ns(msg.header.stamp)
        self._diag['imu_rx'] += 1
        if self._last_imu_rx_stamp_ns is not None and stamp <= self._last_imu_rx_stamp_ns:
            self._diag['imu_late'] += 1
            return
        self._last_imu_rx_stamp_ns = stamp
        self._imu_latest_stamp_ns = stamp
        a = msg.linear_acceleration
        g = msg.angular_velocity
        values = (a.x, a.y, a.z, g.x, g.y, g.z)
        if not all(math.isfinite(v) for v in values):
            if not self._warned_imu:
                self.get_logger().warn('Dropping IMU sample with non-finite values')
                self._warned_imu = True
            return
        self._imu_queue.append((stamp, a.x, a.y, a.z, g.x, g.y, g.z))
        # Separate gyro buffer for planar pose-graph yaw-rate factors; never
        # fed into the cuVSLAM rig while use_imu is false.
        self._gyro_samples.append((stamp * 1e-9, float(g.z)))

    def _on_wheel_odom(self, msg: Odometry) -> None:
        stamp_ns = _stamp_ns(msg.header.stamp)
        if not math.isfinite(stamp_ns * 1e-9):
            self._diag['wheel_invalid'] += 1
            return
        if self._last_wheel_rx_stamp_ns is not None and stamp_ns <= self._last_wheel_rx_stamp_ns:
            self._diag['wheel_late'] += 1
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in (p.x, p.y, yaw)):
            self._diag['wheel_invalid'] += 1
            return
        self._last_wheel_rx_stamp_ns = stamp_ns
        self._wheel_odom_samples.append((stamp_ns * 1e-9, Pose2D(float(p.x), float(p.y), float(yaw))))
        self._diag['wheel_rx'] += 1

    def _sample_wheel_pose(self, stamp_s: float) -> Pose2D | None:
        """Nearest fresh wheel-odom pose at ``stamp_s``; None if stale/missing."""
        max_dt = self._pose_graph_cfg.wheel_max_dt_s
        best = None
        for sample_stamp, pose in reversed(self._wheel_odom_samples):
            dt = abs(sample_stamp - stamp_s)
            if dt <= max_dt and (best is None or dt < best[0]):
                best = (dt, pose)
            if sample_stamp < stamp_s - max_dt:
                break
        return None if best is None else best[1]

    def _log_new_slam_observations(self, prev_accepted: int, prev_rejected: int, stamp_s: float) -> None:
        acc = self._smoother.accepted_slam
        rej = self._smoother.rejected_slam
        for rec in acc[prev_accepted:]:
            self.get_logger().info(
                f'pose graph SLAM observation accepted at t={rec.stamp_s:.3f} node={rec.node}: '
                f'innovation_xy={rec.innovation_xy:.3f} innovation_yaw={rec.innovation_yaw:.3f} '
                f'dr_xy={rec.dr_innovation_xy:.3f} dr_yaw={rec.dr_innovation_yaw:.3f} '
                f'window_xy={rec.window_xy:.3f} window_yaw={rec.window_yaw:.3f} '
                f'nodes={self._smoother.node_count}'
            )
        for rec in rej[prev_rejected:]:
            self.get_logger().warn(
                f'pose graph SLAM observation rejected at t={rec.stamp_s:.3f} node={rec.node}: '
                f'innovation_xy={rec.innovation_xy:.3f} innovation_yaw={rec.innovation_yaw:.3f} '
                f'dr_xy={rec.dr_innovation_xy:.3f} dr_yaw={rec.dr_innovation_yaw:.3f} '
                f'window_xy={rec.window_xy:.3f} window_yaw={rec.window_yaw:.3f} '
                f'reason={rec.reason} nodes={self._smoother.node_count}'
            )

    # -------------------------------------------------------------- tracker init
    def _latest_tf(self, target: str, source: str) -> np.ndarray | None:
        try:
            tf = self.tf_buffer.lookup_transform(target, source, _ZERO_TIME)
        except TransformException:
            return None
        return _tf_matrix(tf)

    def _try_init_tracker(self) -> bool:
        if self._odom is not None:
            return True
        if self._camera_info is None:
            return False
        t_base_cam = self._latest_tf(self.base_frame, self.camera_frame)
        t_base_imu = self._latest_tf(self.base_frame, self.imu_frame)
        if t_base_cam is None or t_base_imu is None:
            if not self._init_fail_logged:
                self._init_fail_logged = True
                self.get_logger().warn(
                    f'Waiting for TF {self.base_frame}->{self.camera_frame} / '
                    f'{self.base_frame}->{self.imu_frame} before cuVSLAM init')
            return False
        try:
            import cuvslam as vslam
            if self.cuvslam_verbosity > 0:
                vslam.set_verbosity(int(self.cuvslam_verbosity))
        except Exception as exc:  # pragma: no cover - exercised only on runtime host
            if not self._init_fail_logged:
                self._init_fail_logged = True
                self.get_logger().error(f'Cannot import cuvslam: {exc}')
            return False

        k = self._camera_info.k
        cam = vslam.Camera()
        cam.size = [int(self._camera_info.width), int(self._camera_info.height)]
        cam.principal = [float(k[2]), float(k[5])]
        cam.focal = [float(k[0]), float(k[4])]
        # RGB-D cameras must use the pinhole model in Multisensor mode.
        cam.distortion = vslam.Distortion(vslam.Distortion.Model.Pinhole)
        cam.rig_from_camera = vslam.Pose(translation=[0.0, 0.0, 0.0], rotation=[0.0, 0.0, 0.0, 1.0])

        t_rig_imu = _invert(t_base_cam) @ t_base_imu
        if not self.imu_lever_arm:
            # Diagnostic: test inertial solver without the camera-IMU lever arm.
            t_rig_imu = t_rig_imu.copy()
            t_rig_imu[:3, 3] = 0.0
        q_rig_imu = _xyzw(t_rig_imu)
        imu = vslam.ImuCalibration(
            rig_from_imu=vslam.Pose(
                translation=[float(v) for v in t_rig_imu[:3, 3]],
                rotation=[float(v) for v in q_rig_imu],
            ),
            gyroscope_noise_density=self._noise[0],
            gyroscope_random_walk=self._noise[1],
            accelerometer_noise_density=self._noise[2],
            accelerometer_random_walk=self._noise[3],
            frequency=self._noise[4],
        )

        try:
            # PyCuVSLAM v17.0.1 API (verified against the release wheel's
            # cuvslam/tracker.py + pycuvslam.pyi):
            #   Odometry(rig, odom_config) + Slam(rig, primary_cameras, slam_config)
            #   OdometryConfig / OdometryMultisensorSettings / OdometryMode
            #   SlamConfig(max_map_size=0 keeps every keyframe)
            # The Python Tracker wrapper calls both objects on every frame; we
            # keep them separate so startup keyframe forcing for IMU gravity
            # initialization is only applied to Odometry and does not seed the
            # SLAM pose graph with 60 duplicate stationary keyframes.
            rig = vslam.Rig(cameras=[cam], imus=([imu] if self.use_imu else []))
            settings = vslam.Tracker.OdometryMultisensorSettings(
                depth_camera_ids=[0],
                depth_scale_factor=self.depth_scale_factor,
                enable_depth_stereo_tracking=True,
            )
            odom_cfg = vslam.Tracker.OdometryConfig(
                odometry_mode=vslam.Tracker.OdometryMode.Multisensor,
                multisensor_settings=settings,
                enable_final_landmarks_export=False,
                rectified_stereo_camera=False,
                async_sba=self.async_sba,
                use_motion_model=self.use_motion_model,
            )
            self.get_logger().info(
                'cuVSLAM rig_from_imu translation=({:+.3f}, {:+.3f}, {:+.3f})'.format(
                    float(t_rig_imu[0, 3]), float(t_rig_imu[1, 3]), float(t_rig_imu[2, 3])
                )
            )
            # Match Tracker.__init__: SLAM needs odometry observations/landmarks.
            odom_cfg.enable_observations_export = True
            odom_cfg.enable_landmarks_export = True
            slam_cfg = vslam.Tracker.SlamConfig(
                sync_mode=self.slam_sync_mode,
                max_map_size=self.slam_max_map_size,
                planar_constraints=self.slam_planar_constraints,
                throttling_time_ms=self.slam_throttling_time_ms,
            )
            # The release wheel's top-level package re-exports Tracker and
            # calibration types; Odometry/Slam live in cuvslam.core (pycuvslam).
            odom = vslam.core.Odometry(rig, odom_cfg)
            slam = vslam.core.Slam(rig, odom.get_primary_cameras(), slam_cfg) if self.use_slam else None
            self._odom = odom
            self._slam = slam
            self._vslam = vslam
            self._T_base_from_cam = t_base_cam
            mode_label = 'RGB-D + IMU' if self.use_imu else 'RGB-D only (IMU not in rig)'
            self.get_logger().info(
                f'cuVSLAM Multisensor odometry+SLAM initialized ({int(self._camera_info.width)}x'
                f'{int(self._camera_info.height)}, {mode_label}, max_map_size={self.slam_max_map_size}, '
                f'slam_sync_mode={self.slam_sync_mode}, async_sba={self.async_sba}, '
                f'planar_constraints={self.slam_planar_constraints}, '
                f'throttling_time_ms={self.slam_throttling_time_ms}, '
                f'cuVSLAM {vslam.get_version()[0]})'
            )
            return True
        except Exception as exc:  # pragma: no cover - runtime only
            if not self._init_fail_logged:
                self._init_fail_logged = True
                self.get_logger().error(f'cuVSLAM tracker initialization failed: {exc}')
            return False

    # ---------------------------------------------------------------- RGB frames
    def _flush_imu(self, image_stamp_ns: int) -> None:
        assert self._odom is not None and self._vslam is not None
        # Feed every IMU sample up to and including this camera timestamp. The
        # tracking timer waits for IMU coverage past the frame stamp before
        # calling this, so no sample between frames is skipped.
        while self._imu_queue and self._imu_queue[0][0] <= image_stamp_ns:
            stamp, ax, ay, az, gx, gy, gz = self._imu_queue.popleft()
            if self._last_image_stamp_ns is not None and stamp < self._last_image_stamp_ns:
                self._diag['imu_late'] += 1
                continue
            meas = self._vslam.ImuMeasurement()
            meas.timestamp_ns = int(stamp)
            meas.linear_accelerations = np.asarray([ax, ay, az], dtype=np.float64)
            meas.angular_velocities = np.asarray([gx, gy, gz], dtype=np.float64)
            self._odom.register_imu_measurement(0, meas)
            d = self._diag
            d['imu_sent'] += 1
            last_imu = d['last_imu_ns']
            if last_imu is not None:
                gap_imu_s = (int(stamp) - last_imu) * 1e-9
                if gap_imu_s > d['max_imu_gap_s']:
                    d['max_imu_gap_s'] = gap_imu_s
            d['last_imu_ns'] = int(stamp)

    def _on_rgb(self, msg: Image) -> None:
        stamp_ns = _stamp_ns(msg.header.stamp)
        if self._last_image_stamp_ns is not None and stamp_ns <= self._last_image_stamp_ns:
            return
        self._diag['rgb_rx'] += 1
        last_rx_ns = self._diag['last_rgb_stamp_ns']
        if last_rx_ns is not None:
            rx_gap_s = (stamp_ns - int(last_rx_ns)) * 1e-9
            if rx_gap_s > self._diag['rgb_stamp_gap_s_max']:
                self._diag['rgb_stamp_gap_s_max'] = rx_gap_s
        self._diag['last_rgb_stamp_ns'] = int(stamp_ns)
        # Deterministic decimation before image conversion/tracking (see
        # rgb_stride default comment). Skipped frames are intentional, not
        # backpressure drops, and keep the processed stream perfectly regular.
        if self.rgb_stride > 1 and (self._diag['rgb_rx'] - 1) % self.rgb_stride != 0:
            self._diag['rgb_skip'] += 1
            return
        rgb = _image_array(msg, channels=3)
        if rgb is None:
            if not self._warned_rgb:
                self._warned_rgb = True
                self.get_logger().error(
                    f'RGB image must be rgb8/bgr8, got {msg.encoding!r}; dropping frame')
            return
        self._pending_rgb.append(
            (stamp_ns, _stamp_seconds(msg.header.stamp), msg.header.stamp, rgb, time.monotonic())
        )
        overflow = len(self._pending_rgb) - self.max_pending_rgb_frames
        if overflow > 0:
            # Live throughput bound: keep only the freshest frames and count
            # discarded stale frames so tracking stays inside the 0.5 s sim
            # localization-loss TTL instead of draining a multi-second backlog.
            self._pending_rgb = self._pending_rgb[overflow:]
            self._diag['rgb_drop'] += overflow

    def _on_track_timer(self) -> None:
        if self._odom is None:
            # Initialize as soon as camera_info and TF are available, rather
            # than blocking on the first image frame.
            if self._camera_info is not None:
                self._try_init_tracker()
            return
        self._drain_pending()

    def _drain_pending(self) -> None:
        """Pair pending RGB frames with same-stamp depth and track in order."""
        if not self._pending_rgb or not self._try_init_tracker():
            return
        assert self._odom is not None and self._T_base_from_cam is not None
        self._pending_rgb.sort(key=lambda entry: entry[0])
        remaining: list[tuple[int, float, object, np.ndarray, float]] = []
        tol = self.depth_sync_tolerance_s
        for index, entry in enumerate(self._pending_rgb):
            stamp_ns, stamp_s, stamp_msg, rgb, arrival_wall = entry
            if self._last_image_stamp_ns is not None and stamp_ns <= self._last_image_stamp_ns:
                self._diag['rgb_drop'] += 1
                continue
            # Wait until an IMU sample at or after this frame's stamp has been
            # received, so no queued IMU sample between frames is lost.
            imu_ready = (
                self._imu_latest_stamp_ns is not None and self._imu_latest_stamp_ns >= stamp_ns
            )
            if not imu_ready:
                if time.monotonic() - arrival_wall < self.imu_ready_timeout_s:
                    remaining.append(entry)
                    remaining.extend(self._pending_rgb[index + 1:])
                    break
                self._diag['imu_wait_timeouts'] += 1
            depth_mm = self._depth_frames.take_match(stamp_s)
            if depth_mm is None:
                if self._last_depth_stamp_s is not None and stamp_s < self._last_depth_stamp_s - tol:
                    # The depth stream has moved past this stamp and no matching
                    # frame remained in the buffer, so it can never arrive.
                    self._diag['rgb_drop'] += 1
                else:
                    remaining.append(entry)
                    remaining.extend(self._pending_rgb[index + 1:])
                    break
                continue
            if depth_mm.shape[:2] != rgb.shape[:2]:
                self.get_logger().warn(
                    f'RGB/depth size mismatch {rgb.shape[:2]} vs {depth_mm.shape[:2]}; dropping frame',
                    throttle_duration_sec=5.0,
                )
                self._diag['rgb_drop'] += 1
                continue
            self._diag['pairs'] += 1
            last_ns = self._diag['last_pair_ns']
            if last_ns is not None:
                gap_s = (stamp_ns - last_ns) * 1e-9
                if gap_s > self._diag['max_img_gap_s']:
                    self._diag['max_img_gap_s'] = gap_s
            self._diag['last_pair_ns'] = stamp_ns
            self._process_frame(stamp_ns, stamp_msg, rgb, depth_mm)
            # Process all paired frames currently queued (up to the bounded
            # queue cap) in this callback. Limiting to one frame per 0.02 s
            # sim timer quantizes service to the timer grid (~0.27 wall s),
            # which dropped 10-50% of frames on shared GPUs and caused
            # cuVSLAM raw VO yaw/translation glitches (TEST-0098/0100).
            # The queue cap keeps burst latency well under the 0.5 s sim
            # localization-loss TTL while allowing continuous catch-up.
            if self._diag['pairs'] % 300 == 0:
                d = self._diag
                self.get_logger().info(
                    f"cuVSLAM input: pairs={d['pairs']} rgb_rx={d['rgb_rx']} depth_rx={d['depth_rx']} "
                    f"rgb_drop={d['rgb_drop']} rgb_skip={d['rgb_skip']} rgb_stride={self.rgb_stride} "
                    f"depth_drop={d['depth_drop']} imu_rx={d['imu_rx']} "
                    f"imu_sent={d['imu_sent']} imu_late={d['imu_late']} "
                    f"imu_wait_timeouts={d['imu_wait_timeouts']} "
                    f"track_none={d['track_none']} max_img_gap={d['max_img_gap_s']:.3f}s "
                    f"max_imu_gap={d['max_imu_gap_s']:.3f}s "
                    f"vo={d['last_vo_xy']} map={d['last_map_xy']} "
                    f"max_vo_speed={d['max_vo_speed']:.2f} max_map_speed={d['max_map_speed']:.2f} "
                    f"vo_jumps={d['vo_jumps']} map_jumps={d['map_jumps']} "
                    f"slam_track_errors={d['slam_track_errors']} "
                    f"raw_map_jumps={d['raw_map_jumps']} raw_max_map_speed={d['raw_max_map_speed']:.2f} "
                    f"wheel_rx={d['wheel_rx']} wheel_invalid={d['wheel_invalid']} wheel_late={d['wheel_late']} "
                    f"pg_nodes={self._smoother.node_count} "
                    f"pg_acc={len(self._smoother.accepted_slam)} pg_rej={len(self._smoother.rejected_slam)} "
                    f"pg_pending_xy={self._smoother.pending_xy:.3f} "
                    f"pg_pending_yaw={self._smoother.pending_yaw:.3f} "
                    f"pg_opt_ms={self._smoother.optimization_stats['optimize_time_s'] * 1000.0:.2f} "
                    f"pg_iters={self._smoother.optimization_stats['iterations']} "
                    f"pg_cost={self._smoother.optimization_stats['cost']:.4f} "
                    f"pg_resid={self._smoother.optimization_stats['residual']:.4f} "
                    f"pg_untrusted={int(self._smoother.untrusted)} "
                    f"timing_ms=(odom={d['odom_ms_sum'] / max(1, d['timed_frames']):.1f} "
                    f"slam={d['slam_ms_sum'] / max(1, d['timed_frames']):.1f} "
                    f"frame={d['frame_ms_sum'] / max(1, d['timed_frames']):.1f}) "
                    f"window_max=(odom_ms={d['odom_ms_max']:.1f} "
                    f"slam_ms={d['slam_ms_max']:.1f} frame_ms={d['frame_ms_max']:.1f} "
                    f"wall_gap_ms={d['frame_gap_ms_max']:.0f} "
                    f"rgb_gap_s={d['rgb_stamp_gap_s_max']:.3f}) "
                    f"vo_yaw={d['last_vo_yaw']} map_yaw={d['last_map_yaw']} "
                    f"factor_counts=(vo={int(self._smoother.factor_counts['vo'])} "
                    f"wheel={int(self._smoother.factor_counts['wheel'])} "
                    f"gyro={int(self._smoother.factor_counts['gyro'])} "
                    f"slam={int(self._smoother.factor_counts['slam'])}) "
                    f"wheel_used={int(d['wheel_used'])} wheel_missing={int(d['wheel_missing'])}"
                )
                # Reset per-window timing maxima/averages at each periodic log
                # so contention stalls are attributed to the window where they
                # occurred instead of being diluted over the whole run.
                for _k in ('odom_ms_sum', 'slam_ms_sum', 'frame_ms_sum'):
                    d[_k] = 0.0
                for _k in ('timed_frames', 'odom_ms_max', 'slam_ms_max',
                           'frame_ms_max', 'frame_gap_ms_max', 'rgb_stamp_gap_s_max'):
                    d[_k] = 0.0 if isinstance(d[_k], float) else 0
        self._pending_rgb = remaining[-self.max_pending_rgb_frames:]

    def _process_frame(self, stamp_ns: int, stamp_msg, rgb: np.ndarray, depth_mm: np.ndarray) -> None:
        assert self._odom is not None and self._T_base_from_cam is not None
        t_entry_wall = time.perf_counter()
        last_wall = self._diag['last_frame_wall_end']
        if last_wall is not None:
            wall_gap_ms = (t_entry_wall - float(last_wall)) * 1000.0
            if wall_gap_ms > self._diag['frame_gap_ms_max']:
                self._diag['frame_gap_ms_max'] = wall_gap_ms
            if wall_gap_ms > 1500.0:
                self.get_logger().warn(
                    f'tracking callback gap {wall_gap_ms:.0f} ms wall before '
                    f't={_stamp_seconds(stamp_msg):.2f}'
                )
        if self.use_imu:
            self._flush_imu(stamp_ns)
        else:
            self._imu_queue.clear()
        self._last_image_stamp_ns = stamp_ns
        internals = None
        pair = int(self._diag['pairs'])
        force_kf = False
        if not self._gravity_ready:
            # cuVSLAM's IMU gravity/bias init needs >=20 keyframes spanning >=2 s.
            # Stationary frames almost never become keyframes (60 s fallback),
            # so force 20 startup keyframes for cuVSLAM Odometry only, then one
            # more at ~2.07 s to trigger initialization at rest (and sparse
            # retries if it fails). Forcing every frame (63 keyframes) seeded
            # the odometry map/SBA with a dense static cluster and was followed
            # by intermittent ~1 m odometry glitches (TEST-0030); keeping the
            # minimum 21 keyframes avoids that backlog. SLAM is not fed until
            # gravity init succeeds.
            force_kf = self.startup_force_enabled and (
                pair <= self.startup_force_until_pairs
                or (
                    self.startup_retry_every > 0
                    and pair >= self.startup_retry_from_pair
                    and pair % self.startup_retry_every == 0
                )
            )
        elif not self._startup_ready:
            # RGB-D-only startup: force a keyframe every frame until a valid
            # one is committed while the robot is held stationary by the
            # INITIALIZING status gate.
            force_kf = True
        if force_kf:
            if self._kf_internals is None and self._vslam is not None:
                try:
                    ki = self._vslam.Tracker.Internals()
                    ki.kf_override_frame_selection = True
                    self._kf_internals = ki
                except Exception as exc:  # noqa: BLE001
                    if not self._gravity_error_logged:
                        self._gravity_error_logged = True
                        self.get_logger().warn(f'Cannot create cuVSLAM Internals for keyframe forcing: {exc}')
            internals = self._kf_internals
        t_frame0 = time.perf_counter()
        try:
            t_odom0 = time.perf_counter()
            if internals is not None:
                odom_est = self._odom.track(
                    stamp_ns, [rgb], depths=[depth_mm], internals=internals
                )
            else:
                odom_est = self._odom.track(stamp_ns, [rgb], depths=[depth_mm])
            odom_ms = (time.perf_counter() - t_odom0) * 1000.0
            self._diag['odom_ms_sum'] += odom_ms
            if odom_ms > self._diag['odom_ms_max']:
                self._diag['odom_ms_max'] = odom_ms
        except Exception as exc:  # pragma: no cover - runtime only
            self.get_logger().warn(f'cuVSLAM track failed: {exc}', throttle_duration_sec=2.0)
            return
        if self.cuvslam_verbosity > 0:
            try:
                import ctypes
                ctypes.CDLL(None).fflush(None)
            except Exception:  # noqa: BLE001
                pass
        if odom_est is None or odom_est.world_from_rig is None:
            # No fresh pose: let LocalizationHealth decay. Never copy a stale pose.
            self._diag['track_none'] += 1
            return

        # Update IMU gravity readiness immediately after odometry tracking, so
        # the SLAM map is only started once initialization at rest is complete.
        if not self._gravity_ready:
            try:
                gravity = self._odom.get_last_gravity()
            except Exception as exc:  # noqa: BLE001
                gravity = None
                if not self._gravity_error_logged:
                    self._gravity_error_logged = True
                    self.get_logger().warn(f'get_last_gravity failed: {exc}')
            if gravity is not None:
                self._gravity_ready = True
                self._startup_ready = True
                self.get_logger().info(
                    'cuVSLAM IMU gravity initialized after {} pairs: g=({:+.3f}, {:+.3f}, {:+.3f})'.format(
                        self._diag['pairs'], float(gravity[0]), float(gravity[1]), float(gravity[2])
                    )
                )

        st = None
        try:
            st = self._odom.get_state()
        except Exception as exc:  # noqa: BLE001
            if not self._gravity_error_logged:
                self._gravity_error_logged = True
                self.get_logger().warn(f'get_state failed: {exc}')

        if not self._startup_ready and not self.use_imu and st is not None:
            n_obs = len(st.observations)
            n_lm = len(st.landmarks)
            if (
                bool(st.keyframe)
                and n_obs >= self.startup_min_keyframe_observations
                and n_lm >= self.startup_min_keyframe_landmarks
            ):
                self._startup_ready = True
                self.get_logger().info(
                    f'cuVSLAM visual startup keyframe established after {self._diag["pairs"]} pairs: '
                    f'obs={n_obs} landmarks={n_lm}'
                )

        if self._diag_state_writer is not None and st is not None:
            try:
                g = st.gravity
                self._diag_state_writer.writerow([
                    f'{_stamp_seconds(stamp_msg):.6f}',
                    int(bool(st.keyframe)),
                    len(st.observations),
                    len(st.landmarks),
                    f'{float(g[0]):+.4f}' if g is not None else '',
                    f'{float(g[1]):+.4f}' if g is not None else '',
                    f'{float(g[2]):+.4f}' if g is not None else '',
                ])
                self._diag_state_handle.flush()
            except Exception as exc:  # noqa: BLE001
                self._diag_state_writer = None
                self.get_logger().warn(f'diag_state_csv disabled: {exc}')

        if not self._startup_ready:
            # Hold TF/pose publication (and therefore the mission/Nav2) until
            # the origin keyframe is committed at rest. Do not feed SLAM yet.
            return

        # Feed SLAM only after odometry startup is complete, so the startup
        # forced-keyframe burst never enters the SLAM pose graph / tail.
        slam_pose = None
        if self._startup_ready and self._slam is not None:
            try:
                t_slam0 = time.perf_counter()
                self._slam.track(self._odom.get_state(), None)
                slam_pose = self._slam.get_pose()
                slam_ms = (time.perf_counter() - t_slam0) * 1000.0
                self._diag['slam_ms_sum'] += slam_ms
                if slam_ms > self._diag['slam_ms_max']:
                    self._diag['slam_ms_max'] = slam_ms
            except Exception as exc:  # pragma: no cover - runtime only
                self._diag['slam_track_errors'] += 1
                self.get_logger().warn(f'cuVSLAM SLAM track failed: {exc}', throttle_duration_sec=2.0)

        t_odom_rig = _pose_matrix(odom_est.world_from_rig.pose)
        # cuVSLAM's world frame is the camera optical frame at tracker start.
        # Express poses in the base_link start frame so map/odom are identity
        # at the robot's initial pose (required by mapper/evaluator).
        t_odom_base = anchor_base_pose(t_odom_rig, self._T_base_from_cam)
        stamp_s = _stamp_seconds(stamp_msg)
        t_slam_aligned_base = None
        if self._startup_ready and slam_pose is not None:
            t_map_rig = _pose_matrix(slam_pose)
            t_slam_raw_base = anchor_base_pose(t_map_rig, self._T_base_from_cam)
            was_initialized = self._slam_aligner.initialized
            t_slam_aligned_base = self._slam_aligner.update(t_odom_base, t_slam_raw_base)
            if not was_initialized and self._slam_aligner.initialized:
                off = self._slam_aligner.offset
                self.get_logger().info(
                    'cuVSLAM SLAM pose initialized; aligned its origin to odometry start frame '
                    f'(offset t=({off[0, 3]:+.3f}, {off[1, 3]:+.3f}, {off[2, 3]:+.3f}))'
                )
        # Raw SLAM map pose (origin-aligned) is the candidate observation for the
        # smoother and the comparison baseline; when aligner is not initialized
        # the existing path follows cuVSLAM odometry.
        t_raw_map_base = t_slam_aligned_base if t_slam_aligned_base is not None else t_odom_base
        if self.pose_graph_enabled:
            prev_acc = len(self._smoother.accepted_slam)
            prev_rej = len(self._smoother.rejected_slam)
            vo2d = pose2d_from_matrix(t_odom_base)
            if self._pg_last_node_stamp_s is None:
                # Node 0 fixed at (0,0,0); no SLAM candidate on the origin node.
                wheel_pose0 = self._sample_wheel_pose(stamp_s)
                if wheel_pose0 is None:
                    self._diag['wheel_missing'] += 1
                else:
                    self._diag['wheel_used'] += 1
                self._smoother.add_node(
                    stamp_s, vo2d, wheel_pose=wheel_pose0,
                    gyro_yaw_delta=None, slam_candidate=None,
                )
                self._pg_last_node_stamp_s = stamp_s
                self._pg_last_node_vo = vo2d
            else:
                dt_node = stamp_s - self._pg_last_node_stamp_s
                dist_node = math.hypot(
                    vo2d.x - self._pg_last_node_vo.x, vo2d.y - self._pg_last_node_vo.y
                )
                if dt_node > 0.0 and (
                    dist_node >= self._pose_graph_cfg.node_spacing_m
                    or dt_node >= self._pose_graph_cfg.node_max_dt_s
                ):
                    gyro_delta = integrate_gyro_yaw(
                        list(self._gyro_samples),
                        self._pg_last_node_stamp_s,
                        stamp_s,
                        self._pose_graph_cfg.gyro_max_gap_s,
                    )
                    slam_cand = None
                    if t_slam_aligned_base is not None and self._slam_aligner.initialized:
                        slam_cand = pose2d_from_matrix(t_slam_aligned_base)
                    wheel_pose = self._sample_wheel_pose(stamp_s)
                    if wheel_pose is None:
                        self._diag['wheel_missing'] += 1
                    else:
                        self._diag['wheel_used'] += 1
                    self._smoother.add_node(
                        stamp_s, vo2d, wheel_pose=wheel_pose,
                        gyro_yaw_delta=gyro_delta, slam_candidate=slam_cand,
                    )
                    opt_stats = self._smoother.optimize()
                    self._diag['pose_graph_opt_ms'] = float(opt_stats['optimize_time_s'] * 1000.0)
                    self._diag['pose_graph_iters'] = int(opt_stats['iterations'])
                    self._pg_last_node_stamp_s = stamp_s
                    self._pg_last_node_vo = vo2d
            smoothed = self._smoother.current_map_pose(vo2d, stamp_s=stamp_s)
            self._log_new_slam_observations(prev_acc, prev_rej, stamp_s)
            if self._smoother.untrusted:
                self.health.mark_untrusted()
                if not self._pg_untrusted_logged:
                    self._pg_untrusted_logged = True
                    self.get_logger().warn(
                        'pose graph pending correction rejected newest SLAM candidate and '
                        f'remains inconsistent (pending_xy={self._smoother.pending_xy:.3f} m, '
                        f'reason={self._smoother.rejection_reason}); marking localization LOST'
                    )
                return
            if self._pg_untrusted_logged:
                self._pg_untrusted_logged = False
                self.health.clear_untrusted()
                self.get_logger().info(
                    'pose graph pending correction back within bound for '
                    f'{self._pose_graph_cfg.untrusted_recover_dwell_s:.1f} s '
                    f'(pending_xy={self._smoother.pending_xy:.3f} m); resuming localization output'
                )
            t_map_base = matrix_from_pose2d(smoothed)
        else:
            # Until IMU gravity init and SLAM are ready, follow cuVSLAM
            # odometry (same tracker, start-base frame). Never latch the aligner
            # before gravity init because it snaps initial keyframe poses.
            t_map_base = t_raw_map_base
        t_map_odom = t_map_base @ _invert(t_odom_base)

        # Lightweight pose-plausibility diagnostics: distinguish cuVSLAM
        # odometry jumps from SLAM/map corrections in the logs.
        d = self._diag
        vo_xy = (float(t_odom_base[0, 3]), float(t_odom_base[1, 3]))
        map_xy = (float(t_map_base[0, 3]), float(t_map_base[1, 3]))
        d['last_vo_xy'] = (round(vo_xy[0], 3), round(vo_xy[1], 3))
        d['last_map_xy'] = (round(map_xy[0], 3), round(map_xy[1], 3))
        d['last_vo_yaw'] = round(
            math.atan2(float(t_odom_base[1, 0]), float(t_odom_base[0, 0])), 4
        )
        d['last_map_yaw'] = round(
            math.atan2(float(t_map_base[1, 0]), float(t_map_base[0, 0])), 4
        )
        prev_pose = self._prev_diag_pose
        if prev_pose is not None:
            dt_pose = (stamp_ns - prev_pose[0]) * 1e-9
            if dt_pose > 0.005:
                vo_speed = math.hypot(vo_xy[0] - prev_pose[1][0], vo_xy[1] - prev_pose[1][1]) / dt_pose
                map_speed = math.hypot(map_xy[0] - prev_pose[2][0], map_xy[1] - prev_pose[2][1]) / dt_pose
                if vo_speed > d['max_vo_speed']:
                    d['max_vo_speed'] = vo_speed
                if map_speed > d['max_map_speed']:
                    d['max_map_speed'] = map_speed
                if vo_speed > 1.2:
                    d['vo_jumps'] += 1
                if map_speed > 1.2:
                    d['map_jumps'] += 1
                if (vo_speed > 1.2 or map_speed > 1.2) and (
                    d['vo_jumps'] <= 10 or d['vo_jumps'] % 20 == 0
                ):
                    self.get_logger().warn(
                        f'pose jump at t={_stamp_seconds(stamp_msg):.2f}: '
                        f'vo_speed={vo_speed:.2f} map_speed={map_speed:.2f} '
                        f'vo={d["last_vo_xy"]} map={d["last_map_xy"]} '
                        f'vo_jumps={d["vo_jumps"]} map_jumps={d["map_jumps"]}'
                    )
        self._prev_diag_pose = (stamp_ns, vo_xy, map_xy)
        # Raw cuVSLAM SLAM map-pose speed/jump count (comparison diagnostic;
        # not the published map pose when the smoother is enabled).
        raw_xy = (float(t_raw_map_base[0, 3]), float(t_raw_map_base[1, 3]))
        d['raw_last_map_xy'] = (round(raw_xy[0], 3), round(raw_xy[1], 3))
        prev_raw = self._prev_raw_diag_pose
        if prev_raw is not None:
            dt_raw = (stamp_ns - prev_raw[0]) * 1e-9
            if dt_raw > 0.005:
                raw_speed = math.hypot(raw_xy[0] - prev_raw[1][0], raw_xy[1] - prev_raw[1][1]) / dt_raw
                if raw_speed > d['raw_max_map_speed']:
                    d['raw_max_map_speed'] = raw_speed
                if raw_speed > 1.2:
                    d['raw_map_jumps'] += 1
                    if d['raw_map_jumps'] <= 10 or d['raw_map_jumps'] % 20 == 0:
                        self.get_logger().warn(
                            f'raw SLAM map jump at t={stamp_s:.2f}: raw_map_speed={raw_speed:.2f} '
                            f'raw_map={d["raw_last_map_xy"]} raw_map_jumps={d["raw_map_jumps"]} '
                            f'pose_graph_enabled={self.pose_graph_enabled}'
                        )
        self._prev_raw_diag_pose = (stamp_ns, raw_xy)

        stamp = stamp_msg
        stamp_s = _stamp_seconds(stamp)
        tf_map_odom = TransformStamped()
        _fill_transform(tf_map_odom, self.map_frame, self.odom_frame, t_map_odom, stamp)
        tf_odom_base = TransformStamped()
        _fill_transform(tf_odom_base, self.odom_frame, self.base_frame, t_odom_base, stamp)
        self.tf_broadcaster.sendTransform([tf_map_odom, tf_odom_base])
        self._tf_pair = (tf_map_odom, tf_odom_base)
        self._last_pose_stamp_s = stamp_s
        self._last_tf_stamp_ns = _stamp_ns(stamp)

        slam_msg = PoseStamped()
        _fill_pose_stamped(slam_msg, t_map_base, self.map_frame, stamp)
        self.slam_pose_pub.publish(slam_msg)
        vo_msg = PoseStamped()
        _fill_pose_stamped(vo_msg, t_odom_base, self.odom_frame, stamp)
        self.vo_pose_pub.publish(vo_msg)

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame
        q = _xyzw(t_odom_base)
        odom_msg.pose.pose.position.x = float(t_odom_base[0, 3])
        odom_msg.pose.pose.position.y = float(t_odom_base[1, 3])
        odom_msg.pose.pose.position.z = float(t_odom_base[2, 3])
        odom_msg.pose.pose.orientation.x = float(q[0])
        odom_msg.pose.pose.orientation.y = float(q[1])
        odom_msg.pose.pose.orientation.z = float(q[2])
        odom_msg.pose.pose.orientation.w = float(q[3])
        for i in (0, 7, 14, 21, 28, 35):
            odom_msg.pose.covariance[i] = 0.05
        for i in (0, 7, 14, 21, 28, 35):
            odom_msg.twist.covariance[i] = 0.05
        self.odom_pub.publish(odom_msg)

        self.health.mark_pose(stamp_s)
        frame_ms = (time.perf_counter() - t_frame0) * 1000.0
        self._diag['frame_ms_sum'] += frame_ms
        if frame_ms > self._diag['frame_ms_max']:
            self._diag['frame_ms_max'] = frame_ms
        self._diag['timed_frames'] += 1
        self._diag['last_frame_wall_end'] = time.perf_counter()

    def _on_tf_refresh(self) -> None:
        """Re-stamp the latest pose transforms at the current sim time.

        LiDAR scans and costmaps query TF at scan stamps that can fall between
        camera frames. Refreshing the latest pose for a short window (< 0.25 s
        simulated, well below the 0.5 s localization loss threshold) provides
        bracketing transforms; after that window the stale pose is not repeated.
        """
        if self._tf_pair is None or self._last_pose_stamp_s is None:
            return
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        if now_s - self._last_pose_stamp_s > self.tf_refresh_max_age_s:
            return
        if now.nanoseconds <= self._last_tf_stamp_ns:
            return
        stamp_msg = now.to_msg()
        for tf in self._tf_pair:
            tf.header.stamp = stamp_msg
        self.tf_broadcaster.sendTransform(list(self._tf_pair))
        self._last_tf_stamp_ns = now.nanoseconds

    # ------------------------------------------------------------------- status
    def _on_health_timer(self) -> None:
        now_s = self.get_clock().now().nanoseconds * 1e-9
        status = self.health.update(now_s)
        if not self._startup_ready:
            # Do not advertise TRACKING (which lets the mission/Nav2 start
            # moving) until cuVSLAM's startup origin is established at rest
            # (IMU gravity init, or a valid RGB-D-only startup keyframe).
            status = INITIALIZING
        if status != self._loc_status:
            self.get_logger().info(f'Localization status: {self._loc_status} -> {status}')
            self._loc_status = status
        self.status_pub.publish(String(data=status))

    # ---------------------------------------------------------------- save map
    def _on_save_map(self, request, response):
        del request
        path = os.path.join(self.map_save_dir, 'cuvslam_map')
        try:
            if self._slam is None:
                response.success = False
                response.message = 'cuVSLAM SLAM is not initialized; no map to save'
                return response
            # PyCuVSLAM v17.0.1: save_map(folder, callback) is asynchronous; the
            # callback (invoked from the SLAM thread) receives the real success
            # flag. Wait for it without holding the GIL.
            done = threading.Event()
            outcome = {'written': False}

            def _on_saved(success: bool) -> None:
                outcome['written'] = bool(success)
                done.set()

            self._slam.save_map(path, _on_saved)
            finished = done.wait(timeout=self.save_map_timeout_s)
            written = finished and outcome['written']
            has_files = finished and any(
                os.path.isfile(os.path.join(root, name)) and os.path.getsize(os.path.join(root, name)) > 0
                for root, _, files in os.walk(path)
                for name in files
            )
            ok = bool(written and has_files)
            response.success = ok
            if ok:
                response.message = f'saved cuVSLAM map to {path}'
            elif not finished:
                response.message = f'save_map timed out after {self.save_map_timeout_s:.1f}s (path={path})'
            else:
                response.message = (
                    f'save_map callback success={written}, non-empty files={has_files} (path={path})'
                )
        except Exception as exc:  # pragma: no cover - runtime only
            response.success = False
            response.message = f'save_map failed: {type(exc).__name__}: {exc}'
        return response

def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    executor = None
    try:
        node = CuVSLAMAdapter()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        rclpy.logging.get_logger('cuvslam_adapter').fatal(f'Adapter failed to start: {exc}')
        raise
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
