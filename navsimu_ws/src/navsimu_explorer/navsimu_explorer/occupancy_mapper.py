#!/usr/bin/env python3
"""Occupancy mapper node: projects /navsimu/scan into the cuVSLAM-corrected map frame.

Pure logic lives in mapper_core.py. This node owns ROS subscriptions, TF lookup,
grid growth, correction tracking, and /map publication.
"""

from __future__ import annotations

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .mapper_core import (
    UNKNOWN,
    CorrectionTracker,
    LogOddsGrid,
    MapperParams,
    WarehouseBounds,
    clip_occupancy_to_bounds,
    stabilized_map_to_scan,
)


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _planar_xyyaw(transform) -> tuple[float, float, float]:
    t = transform.transform.translation
    q = transform.transform.rotation
    return float(t.x), float(t.y), _yaw_from_quaternion(q.x, q.y, q.z, q.w)


class OccupancyMapper(Node):
    def __init__(self) -> None:
        super().__init__('occupancy_mapper')
        self.declare_parameter('scan_topic', '/navsimu/scan')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_period_s', 0.5)
        self.declare_parameter('sensor_range_m', 12.0)
        self.declare_parameter('initial_half_extent_m', 30.0)
        self.declare_parameter('resolution_m', 0.05)
        self.declare_parameter('log_odds_occupied_hit', 0.85)
        self.declare_parameter('log_odds_free_hit', -0.40)
        self.declare_parameter('occupied_threshold', 0.70)
        self.declare_parameter('free_threshold', -0.40)
        self.declare_parameter('log_odds_clip', 4.0)
        self.declare_parameter('free_space_margin_m', 0.15)
        self.declare_parameter('tf_max_age_s', 0.10)
        # TEST-0140/0143: only rigidly resample the grid for large map->odom
        # changes (0.25 m / 1 deg). diag24 diffused thin obstacles with 508
        # bilinear warps; diag25 then showed map->odom oscillating +-0.11 m
        # (40 nearest-neighbour warps) and shredding the grid.
        self.declare_parameter('correction_translation_threshold_m', 0.25)
        self.declare_parameter('correction_yaw_threshold_rad', 0.017453292519943295)
        self.declare_parameter('base_frame_required', 'base_link')
        # Known warehouse outer envelope (buildings dimensions, not a floor plan).
        self.declare_parameter('warehouse_x_min_m', -15.1)
        self.declare_parameter('warehouse_x_max_m', 15.1)
        self.declare_parameter('warehouse_y_min_m', -25.0)
        self.declare_parameter('warehouse_y_max_m', 25.2)

        gp = self.get_parameter
        self.map_frame = str(gp('map_frame').value)
        self.odom_frame = str(gp('odom_frame').value)
        self.base_frame = str(gp('base_frame').value)
        self.scan_topic = str(gp('scan_topic').value)
        self.map_topic = str(gp('map_topic').value)
        self.publish_period_s = float(gp('publish_period_s').value)
        self.sensor_range_m = float(gp('sensor_range_m').value)
        self.initial_half_extent_m = float(gp('initial_half_extent_m').value)
        self.tf_max_age_s = float(gp('tf_max_age_s').value)
        self.correction_translation_threshold_m = float(
            gp('correction_translation_threshold_m').value
        )
        self.correction_yaw_threshold_rad = float(gp('correction_yaw_threshold_rad').value)
        self.params = MapperParams(
            resolution_m=float(gp('resolution_m').value),
            log_odds_occupied_hit=float(gp('log_odds_occupied_hit').value),
            log_odds_free_hit=float(gp('log_odds_free_hit').value),
            occupied_threshold=float(gp('occupied_threshold').value),
            free_threshold=float(gp('free_threshold').value),
            log_odds_clip=float(gp('log_odds_clip').value),
            initial_half_extent_m=self.initial_half_extent_m,
            free_space_margin_m=float(gp('free_space_margin_m').value),
        )
        self.warehouse_bounds = WarehouseBounds(
            x_min_m=float(gp('warehouse_x_min_m').value),
            x_max_m=float(gp('warehouse_x_max_m').value),
            y_min_m=float(gp('warehouse_y_min_m').value),
            y_max_m=float(gp('warehouse_y_max_m').value),
        )
        self.get_logger().info(
            f'Warehouse envelope: x=[{self.warehouse_bounds.x_min_m:.2f}, '
            f'{self.warehouse_bounds.x_max_m:.2f}] '
            f'y=[{self.warehouse_bounds.y_min_m:.2f}, {self.warehouse_bounds.y_max_m:.2f}] m '
            f'({self.warehouse_bounds.width_m:.1f} x {self.warehouse_bounds.height_m:.1f} m)'
        )

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.grid: LogOddsGrid | None = None
        self.tracker: CorrectionTracker | None = None
        self._applied_map_to_odom: tuple[float, float, float] | None = None
        self._waiting_logged = False
        self._stale_logged = False
        self._correction_log_counter = 0

        # Reliable scan subscription (canonical bridge publishes reliable;
        # small LiDAR frames are cheap to deliver reliably and must not be
        # dropped between sparse sim-time scans).
        scan_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.subscription = self.create_subscription(
            LaserScan, self.scan_topic, self._on_scan, scan_qos
        )
        map_qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(OccupancyGrid, self.map_topic, map_qos)
        self.timer = self.create_timer(self.publish_period_s, self._publish_map)

    def _lookup(self, target: str, source: str, stamp: Time):
        try:
            return self.tf_buffer.lookup_transform(target, source, stamp)
        except TransformException:
            return None

    @staticmethod
    def _stamp_is_usable(scan_stamp: Time, tf_stamp_msg, max_age_s: float) -> bool:
        if tf_stamp_msg.sec == 0 and tf_stamp_msg.nanosec == 0:
            return True  # static transform
        tf_ns = int(tf_stamp_msg.sec) * 1_000_000_000 + int(tf_stamp_msg.nanosec)
        age = abs(int(tf_ns) - int(scan_stamp.nanoseconds)) * 1e-9
        return age <= max_age_s

    def _on_scan(self, scan: LaserScan) -> None:
        scan_stamp = Time.from_msg(scan.header.stamp)
        # 1) map -> scan frame at the exact scan stamp; never extrapolate.
        map_to_scan = self._lookup(self.map_frame, scan.header.frame_id, scan_stamp)
        if map_to_scan is None:
            if not self._waiting_logged:
                self.get_logger().warn('Mapper waiting for map -> scan TF at scan stamps')
                self._waiting_logged = True
            return
        if not self._stamp_is_usable(scan_stamp, map_to_scan.header.stamp, self.tf_max_age_s):
            if not self._stale_logged:
                self.get_logger().warn('Skipping scan: TF age exceeds tf_max_age_s')
                self._stale_logged = True
            return

        # 2) Initialize the grid and correction baseline once the robot pose exists in map.
        map_to_odom = self._lookup(self.map_frame, self.odom_frame, scan_stamp)
        if map_to_odom is None:
            return
        if self.grid is None:
            map_to_base = self._lookup(self.map_frame, self.base_frame, scan_stamp)
            if map_to_base is None:
                return
            bx, by, _ = _planar_xyyaw(map_to_base)
            self.grid = LogOddsGrid.centered((bx, by), self.params, self.initial_half_extent_m)
            self.tracker = CorrectionTracker(
                translation_threshold_m=self.correction_translation_threshold_m,
                yaw_threshold_rad=self.correction_yaw_threshold_rad,
            )
            current_map_to_odom = _planar_xyyaw(map_to_odom)
            self.tracker.update(current_map_to_odom)
            self._applied_map_to_odom = current_map_to_odom
            self.get_logger().info(
                f'Occupancy grid initialized at ({bx:.2f}, {by:.2f}); '
                f'{self.grid.rows}x{self.grid.cols} cells @ {self.params.resolution_m} m'
            )

        # 3) Apply a loop-closure correction to the existing grid before inserting this scan.
        assert self.tracker is not None and self._applied_map_to_odom is not None
        current_map_to_odom = _planar_xyyaw(map_to_odom)
        delta = self.tracker.update(current_map_to_odom)
        if delta is not None:
            self.grid.apply_correction(delta[0], delta[1], delta[2])
            self._applied_map_to_odom = current_map_to_odom
            self.get_logger().info(
                f'Applied cuVSLAM correction dx={delta[0]:.3f} dy={delta[1]:.3f} '
                f'dyaw={delta[2]:.4f} rad'
            )

        # 4) Grow the grid around this scan, then integrate it in the grid's
        # applied map->odom frame (ignores sub-threshold map->odom jitter).
        eff_range_max = min(float(scan.range_max), self.sensor_range_m)
        if not math.isfinite(eff_range_max) or eff_range_max <= 0.0:
            return
        ox, oy, yaw = stabilized_map_to_scan(
            self._applied_map_to_odom,
            current_map_to_odom,
            _planar_xyyaw(map_to_scan),
        )
        padding = eff_range_max + 2.0
        self.grid.ensure_world_bounds((ox - padding, oy - padding), (ox + padding, oy + padding))
        self.grid.integrate_scan(
            (ox, oy),
            yaw,
            scan.ranges,
            float(scan.angle_min),
            float(scan.angle_increment),
            float(scan.range_min),
            eff_range_max,
        )
        self._waiting_logged = False
        self._stale_logged = False

    def _publish_map(self) -> None:
        if self.grid is None:
            return
        # Publish an indoor-clipped map: cells outside the known building
        # envelope are blocked so neither the global costmap nor frontier
        # planning can see unbounded exterior space through an open doorway.
        occ = clip_occupancy_to_bounds(
            self.grid.occupancy(),
            self.grid.origin_xy,
            self.params.resolution_m,
            self.warehouse_bounds,
        )
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.info.resolution = float(self.params.resolution_m)
        msg.info.width = int(self.grid.cols)
        msg.info.height = int(self.grid.rows)
        msg.info.origin.position.x = float(self.grid.origin_xy[0])
        msg.info.origin.position.y = float(self.grid.origin_xy[1])
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0
        msg.data = occ.astype(int).ravel().tolist()
        self.publisher.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = OccupancyMapper()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
