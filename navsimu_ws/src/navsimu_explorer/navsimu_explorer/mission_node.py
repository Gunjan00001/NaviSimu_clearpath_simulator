#!/usr/bin/env python3
"""Exploration mission node: frontier planning, Nav2 goals, recovery, and map saving."""

from __future__ import annotations

import json
import math
import os
import time
from dataclasses import dataclass, fields

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .frontier_core import (
    GoalDecision,
    PlannerParams,
    build_planning_grid,
    choose_goal,
    clip_planning_grid_to_bounds,
    compute_clearance,
    passable_mask,
    seal_unknown_near_obstacles,
)
from .map_io import save_occupancy_map
from .mapper_core import FREE, WarehouseBounds, known_area_within_bounds
from .mission_core import (
    GoalHysteresis,
    MissionEvent,
    MissionFSM,
    MissionState,
    failure_retires_cluster,
    goal_progress_sufficient,
    goal_retirement,
)

_PLAN_STATES = (
    MissionState.EXPLORE,
    MissionState.EXECUTE_GOAL,
    MissionState.CLEANUP,
    MissionState.EXECUTE_CLEANUP_GOAL,
)
_ACTIVE_STATES = _PLAN_STATES + (MissionState.PAUSE_RECOVERY,)
_TERMINAL_STATES = (MissionState.FINISHED, MissionState.INCOMPLETE, MissionState.FAILED_SAFE)


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _stamp_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


@dataclass
class ActiveGoal:
    decision: GoalDecision
    cleanup: bool
    sequence: int
    sent_s: float
    handle: object | None = None
    settling: bool = False
    settle_start_s: float | None = None
    settle_map_count: int = 0
    known_area_start_m2: float = 0.0
    rejected: bool = False
    best_dist_m: float | None = None
    last_progress_s: float | None = None


def _recovery_message(angular_z: float, stamp) -> TwistStamped:
    """TwistStamped for /navsimu/cmd_vel_recovery (twist_mux runs stamped)."""
    msg = TwistStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = 'base_link'
    msg.twist.angular.z = float(angular_z)
    return msg


class MissionNode(Node):
    def __init__(self) -> None:
        super().__init__('mission_node')
        defaults = PlannerParams()
        for f in fields(PlannerParams):
            self.declare_parameter(f.name, getattr(defaults, f.name))
        self.declare_parameter('run_dir', '')
        self.declare_parameter('time_limit_s', 1800.0)
        self.declare_parameter('recovery_angular_speed_rad_s', 0.2)
        self.declare_parameter('recovery_window_s', 10.0)
        self.declare_parameter('recovery_max_angle_rad', math.pi / 2.0)
        self.declare_parameter('loc_pose_max_age_s', 0.5)
        self.declare_parameter('status_publish_period_s', 1.0)
        self.declare_parameter('save_map_timeout_s', 10.0)
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('loc_status_topic', '/navsimu/localization/status')
        self.declare_parameter('slam_pose_topic', '/navsimu/localization/slam_pose')
        self.declare_parameter('navigate_to_pose_action', '/navigate_to_pose')
        self.declare_parameter('save_map_service', '/navsimu/localization/save_map')
        # Known warehouse outer envelope (building dimensions, not a floor plan).
        self.declare_parameter('warehouse_x_min_m', -15.1)
        self.declare_parameter('warehouse_x_max_m', 15.1)
        self.declare_parameter('warehouse_y_min_m', -25.0)
        self.declare_parameter('warehouse_y_max_m', 25.2)

        gp = self.get_parameter
        self.run_dir = str(gp('run_dir').value).strip()
        if not self.run_dir:
            raise RuntimeError('mission_node requires the run_dir parameter')
        self.run_dir = os.path.abspath(self.run_dir)
        os.makedirs(self.run_dir, exist_ok=True)

        self.planner_params = PlannerParams(**{f.name: gp(f.name).value for f in fields(PlannerParams)})
        self.time_limit_s = float(gp('time_limit_s').value)
        self.recovery_speed = float(gp('recovery_angular_speed_rad_s').value)
        self.recovery_window_s = float(gp('recovery_window_s').value)
        self.recovery_max_angle = float(gp('recovery_max_angle_rad').value)
        self.loc_pose_max_age_s = float(gp('loc_pose_max_age_s').value)
        self.status_publish_period_s = float(gp('status_publish_period_s').value)
        self.save_map_timeout_s = float(gp('save_map_timeout_s').value)
        self.warehouse_bounds = WarehouseBounds(
            x_min_m=float(gp('warehouse_x_min_m').value),
            x_max_m=float(gp('warehouse_x_max_m').value),
            y_min_m=float(gp('warehouse_y_min_m').value),
            y_max_m=float(gp('warehouse_y_max_m').value),
        )

        self.fsm = MissionFSM(time_limit_s=self.time_limit_s)
        self.hysteresis = GoalHysteresis(
            switch_margin=self.planner_params.switch_margin,
            confirmations=self.planner_params.switch_confirmations,
        )

        self.loc_status = 'INITIALIZING'
        self.map_msg: OccupancyGrid | None = None
        self.map_msg_count = 0
        self.robot_pose: tuple[float, float, float, float] | None = None  # x, y, yaw, stamp_s
        self.trajectory: list[tuple[float, float, float, float]] = []
        self.blacklist: list[tuple[float, float]] = []
        self.dead_frontier_cells: list[tuple[float, float]] = []
        self.cleanup_attempted: list[tuple[float, float]] = []
        self.tracking_losses = 0
        self.explore_start_s: float | None = None
        self.active: ActiveGoal | None = None
        self.pending_replacement: tuple[GoalDecision, bool] | None = None
        self.replacement_requested_s: float | None = None
        self.goal_seq = 0
        self.last_plan_s: float | None = None
        self._last_published_state: str | None = None

        self.recovery_started_s: float | None = None
        self.recovery_last_s: float | None = None
        self.recovery_rotated_rad = 0.0
        self._recovery_exhausted_sent = False

        self._shutdown_at: float | None = None
        self.save_started = False
        self.save_done = False
        self.save_future = None
        self.save_deadline_s: float | None = None
        self.save_service_done = False
        self.save_service_ok = False
        self.save_service_message = ''
        self.occupancy_saved = False
        self.occupancy_message = ''

        map_qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, str(gp('map_topic').value), self._on_map, map_qos)
        self.create_subscription(String, str(gp('loc_status_topic').value), self._on_loc_status, 10)
        self.create_subscription(PoseStamped, str(gp('slam_pose_topic').value), self._on_slam_pose, 50)
        self.status_pub = self.create_publisher(String, '/navsimu/exploration/status', 10)
        self.recovery_pub = self.create_publisher(TwistStamped, '/navsimu/cmd_vel_recovery', 10)
        self.nav_client = ActionClient(self, NavigateToPose, str(gp('navigate_to_pose_action').value))
        self.save_client = self.create_client(Trigger, str(gp('save_map_service').value))

        self.create_timer(0.1, self._tick)
        self.create_timer(0.05, self._recovery_tick)
        self.create_timer(self.status_publish_period_s, self._publish_status)
        self.get_logger().info(
            f'mission_node started; run_dir={self.run_dir}; warehouse envelope '
            f'x=[{self.warehouse_bounds.x_min_m:.2f}, {self.warehouse_bounds.x_max_m:.2f}] '
            f'y=[{self.warehouse_bounds.y_min_m:.2f}, {self.warehouse_bounds.y_max_m:.2f}] m '
            f'({self.warehouse_bounds.width_m:.1f} x {self.warehouse_bounds.height_m:.1f} m)'
        )

    # ------------------------------------------------------------------ helpers
    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_status(self) -> None:
        state = self.fsm.state.value
        self.status_pub.publish(String(data=state))
        if state != self._last_published_state:
            self._last_published_state = state
            self.get_logger().info(f'Mission state: {state}')

    def _publish_zero_recovery(self) -> None:
        self._publish_recovery(0.0)

    def _publish_recovery(self, angular_z: float) -> None:
        self.recovery_pub.publish(_recovery_message(angular_z, self.get_clock().now().to_msg()))

    # --------------------------------------------------------------- callbacks
    def _on_map(self, msg: OccupancyGrid) -> None:
        if int(msg.info.width) > 0 and int(msg.info.height) > 0 and len(msg.data) == int(msg.info.width) * int(
            msg.info.height
        ):
            self.map_msg = msg
            self.map_msg_count += 1

    def _on_slam_pose(self, msg: PoseStamped) -> None:
        stamp_s = _stamp_seconds(msg.header.stamp)
        if self.robot_pose is not None and stamp_s <= self.robot_pose[3]:
            return
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = _yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.robot_pose = (float(p.x), float(p.y), yaw, stamp_s)
        self.trajectory.append((stamp_s, float(p.x), float(p.y), yaw))

    def _on_loc_status(self, msg: String) -> None:
        status = msg.data.strip()
        if status == self.loc_status:
            return
        previous = self.loc_status
        self.loc_status = status
        now = self._now_s()
        if status == 'TRACKING' and self.fsm.state == MissionState.PAUSE_RECOVERY:
            self._publish_zero_recovery()
            self.fsm.handle(MissionEvent.LOCALIZATION_RECOVERED, now)
            self.recovery_started_s = None
            self.last_plan_s = None
            self.get_logger().info('Localization recovered; resuming exploration')
            self._publish_status()
        elif status != 'TRACKING' and self.fsm.state in _PLAN_STATES:
            self.get_logger().warn(f'Localization changed {previous} -> {status} during {self.fsm.state.value}')
            self._handle_localization_lost(now)

    def _handle_localization_lost(self, now: float) -> None:
        if self.fsm.state == MissionState.PAUSE_RECOVERY:
            return
        if self.fsm.state not in _PLAN_STATES:
            return
        self._abort_active_goal(cancel=True)
        self.hysteresis.reset()
        self.tracking_losses += 1
        self.recovery_started_s = now
        self.recovery_last_s = now
        self.recovery_rotated_rad = 0.0
        self._recovery_exhausted_sent = False
        self._publish_zero_recovery()
        self.fsm.handle(MissionEvent.LOCALIZATION_LOST, now)
        self.get_logger().warn(f'Localization lost; entering {self.fsm.state.value} (loss #{self.tracking_losses})')
        self._publish_status()

    # ------------------------------------------------------------------ mapping
    def _known_area_m2(self) -> float:
        msg = self.map_msg
        if msg is None:
            return 0.0
        try:
            occ = np.asarray(msg.data, dtype=np.int8).reshape(
                (int(msg.info.height), int(msg.info.width))
            )
            return known_area_within_bounds(
                occ,
                (float(msg.info.origin.position.x), float(msg.info.origin.position.y)),
                float(msg.info.resolution),
                self.warehouse_bounds,
            )
        except Exception:  # noqa: BLE001
            return 0.0

    def _ignored_frontier_mask(self, grid) -> np.ndarray | None:
        if not self.dead_frontier_cells:
            return None
        h, w = grid.occupancy.shape
        mask = np.zeros((h, w), dtype=bool)
        for wx, wy in self.dead_frontier_cells:
            r, c = grid.world_to_cell(wx, wy)
            if 0 <= r < h and 0 <= c < w:
                mask[r, c] = True
        return mask

    def _cluster_world_cells(self, decision: GoalDecision) -> tuple[tuple[float, float], ...]:
        if decision.cluster_world_cells:
            return decision.cluster_world_cells
        msg = self.map_msg
        if msg is None:
            return ()
        origin_x = float(msg.info.origin.position.x)
        origin_y = float(msg.info.origin.position.y)
        res = float(msg.info.resolution) * float(self.planner_params.coarse_factor)
        return tuple(
            (origin_x + (c + 0.5) * res, origin_y + (r + 0.5) * res)
            for r, c in decision.cluster.cells
        )

    def _planning_grid(self):
        msg = self.map_msg
        if msg is None:
            return None
        occ = np.asarray(msg.data, dtype=np.int8).reshape((int(msg.info.height), int(msg.info.width)))
        grid = build_planning_grid(
            occ,
            (float(msg.info.origin.position.x), float(msg.info.origin.position.y)),
            float(msg.info.resolution),
            self.planner_params.coarse_factor,
        )
        # Defense in depth: even if a map arrives unclipped, frontier planning
        # never treats unknown space outside the warehouse envelope as interior.
        grid = clip_planning_grid_to_bounds(grid, self.warehouse_bounds)
        # TEST-0142: seal the obstacle unknown halo and tiny unknown speckles so
        # frontier exploration terminates instead of chasing phantom clusters.
        return seal_unknown_near_obstacles(
            grid,
            halo_radius_m=float(self.planner_params.frontier_halo_radius_m),
            min_unknown_component_cells=int(self.planner_params.min_unknown_component_cells),
        )

    def _robot_pose_xy(self) -> tuple[float, float] | None:
        if self.robot_pose is None:
            return None
        return self.robot_pose[0], self.robot_pose[1]

    def _robot_cell_passable(self, grid, xy: tuple[float, float]) -> bool:
        clearance = compute_clearance(grid)
        passable = passable_mask(grid, clearance, self.planner_params.min_clearance_m)
        r, c = grid.world_to_cell(xy[0], xy[1])
        return 0 <= r < passable.shape[0] and 0 <= c < passable.shape[1] and bool(passable[r, c])

    def _plan_inputs(self, now: float):
        grid = self._planning_grid()
        xy = self._robot_pose_xy()
        if grid is None or xy is None or self.robot_pose is None:
            return None
        if now - self.robot_pose[3] > self.loc_pose_max_age_s:
            return None
        return grid, xy

    def _choose(self, grid, xy: tuple[float, float], cleanup: bool) -> GoalDecision | None:
        blocked = list(self.blacklist)
        if cleanup:
            blocked.extend(self.cleanup_attempted)
        # If the robot is transiently inside the 0.60 m planning clearance
        # (Nav2 path corner, fresh map update), plan from the nearest passable
        # cell within 1.5 m instead of stalling exploration forever.
        return choose_goal(
            grid,
            xy,
            self.planner_params,
            blocked,
            cleanup=cleanup,
            nearest_start_max_m=1.5,
            ignored_frontier=self._ignored_frontier_mask(grid),
        )

    def _viewpoint_passable(self, grid, viewpoint) -> bool:
        # Fast invalid-viewpoint abort (TEST-0131 reverted the TEST-0129 hard
        # FREE-only check): phantom unknown-band viewpoints became 75 s
        # timeouts (20 failures = 958 sim s in diag21) instead of ~13 s
        # invalid aborts. Clearance-based invalidation frees the mission to
        # keep sweeping nearby real frontiers.
        clearance = compute_clearance(grid)
        passable = passable_mask(grid, clearance, self.planner_params.min_clearance_m)
        r, c = grid.world_to_cell(viewpoint.x, viewpoint.y)
        return 0 <= r < passable.shape[0] and 0 <= c < passable.shape[1] and bool(passable[r, c])

    def _plan(self, cleanup: bool, now: float) -> tuple[str, GoalDecision | None]:
        inputs = self._plan_inputs(now)
        if inputs is None:
            return 'wait', None
        grid, xy = inputs
        return 'ok', self._choose(grid, xy, cleanup)

    def _maybe_start(self, now: float) -> None:
        if self.loc_status != 'TRACKING' or self.robot_pose is None or self.map_msg is None:
            return
        if now - self.robot_pose[3] > self.loc_pose_max_age_s:
            return
        grid = self._planning_grid()
        if grid is None or not self._robot_cell_passable(grid, (self.robot_pose[0], self.robot_pose[1])):
            return
        self.fsm.handle(MissionEvent.SENSORS_READY, now)
        self.explore_start_s = now
        self.last_plan_s = None
        self.get_logger().info('Sensors ready and robot cell is passable; starting exploration')
        self._publish_status()

    # ------------------------------------------------------------- goal sending
    def _send_goal(self, decision: GoalDecision, cleanup: bool, now: float) -> None:
        self.goal_seq += 1
        seq = self.goal_seq
        vp = decision.viewpoint
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(vp.x)
        goal.pose.pose.position.y = float(vp.y)
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = math.sin(vp.yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(vp.yaw / 2.0)
        dist0 = None
        if self.robot_pose is not None:
            dist0 = math.hypot(self.robot_pose[0] - vp.x, self.robot_pose[1] - vp.y)
        self.active = ActiveGoal(
            decision=decision,
            cleanup=cleanup,
            sequence=seq,
            sent_s=now,
            known_area_start_m2=self._known_area_m2(),
            best_dist_m=dist0,
            last_progress_s=now,
        )
        self.fsm.handle(MissionEvent.CLEANUP_GOAL_SENT if cleanup else MissionEvent.GOAL_SENT, now)
        self.get_logger().info(
            f'Sending {"cleanup " if cleanup else ""}goal seq={seq} at ({vp.x:.2f}, {vp.y:.2f}) '
            f'score={vp.score:.2f} gain={vp.gain_m2:.2f} d={vp.path_distance_m:.2f}'
        )
        self._publish_status()
        if not self.nav_client.server_is_ready():
            self.get_logger().error('NavigateToPose action server is not ready; treating goal as failed')
            self._fail_active_goal(now, add_to_blacklist=False, reason='action server unavailable')
            return
        send_future = self.nav_client.send_goal_async(goal)
        send_future.add_done_callback(lambda fut, s=seq: self._on_goal_response(fut, s))

    def _on_goal_response(self, future, seq: int) -> None:
        now = self._now_s()
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            handle = None
            self.get_logger().error(f'Goal response failed: {exc}')
        if self.active is None or self.active.sequence != seq or self.fsm.state not in (
            MissionState.EXECUTE_GOAL,
            MissionState.EXECUTE_CLEANUP_GOAL,
        ):
            if handle is not None and getattr(handle, 'accepted', False):
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            self.get_logger().warn(f'Goal seq={seq} rejected by Nav2')
            self._fail_active_goal(now, add_to_blacklist=True, reason='rejected')
            return
        self.active.handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(lambda fut, s=seq: self._on_goal_result(fut, s))

    def _on_goal_result(self, future, seq: int) -> None:
        if self.active is None or self.active.sequence != seq:
            return  # stale/cancelled goal
        if self.fsm.state not in (MissionState.EXECUTE_GOAL, MissionState.EXECUTE_CLEANUP_GOAL):
            return
        now = self._now_s()
        if self.pending_replacement is not None:
            # The old goal was cancelled because hysteresis chose a clearly
            # better frontier; dispatch the replacement only now, after the old
            # goal's result arrived, to avoid Nav2's cancel/send race.
            try:
                future.result()
            except Exception:  # noqa: BLE001
                pass
            self._dispatch_pending_replacement(now)
            return
        try:
            wrapped = future.result()
            status = int(wrapped.status)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Goal result failed: {exc}')
            self._fail_active_goal(now, add_to_blacklist=True, reason='result exception')
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.active.settling = True
            self.active.settle_start_s = now
            self.active.settle_map_count = self.map_msg_count
            self.get_logger().info(
                f'Goal seq={seq} reached; settling {self.planner_params.arrival_settle_s:.1f} s '
                f'(waiting for at least 2 fresh /map messages)'
            )
        else:
            self.get_logger().warn(f'Goal seq={seq} ended with status {status}')
            self._fail_active_goal(now, add_to_blacklist=True, reason=f'status {status}')

    def _abort_active_goal(self, cancel: bool) -> None:
        active = self.active
        self.active = None
        self.pending_replacement = None
        self.replacement_requested_s = None
        if active is not None and cancel and active.handle is not None:
            try:
                active.handle.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass

    def _fail_active_goal(self, now: float, *, add_to_blacklist: bool, reason: str) -> None:
        active = self.active
        if active is None:
            return
        viewpoint = active.decision.viewpoint
        if reason == 'viewpoint became invalid':
            # Retire only the specific frontier cluster cells of the invalid
            # goal plus its 1 m viewpoint blacklist; no radial exclusion.
            cells = self._cluster_world_cells(active.decision)
            retirement = goal_retirement(
                'viewpoint became invalid', (viewpoint.x, viewpoint.y), cells
            )
            self.dead_frontier_cells.extend(retirement['frontier_cells'])
            self.blacklist.append(retirement['blacklist_xy'])
            self.get_logger().warn(
                f'Goal seq={active.sequence} viewpoint invalid at '
                f'({viewpoint.x:.2f}, {viewpoint.y:.2f}); retiring only '
                f'{len(retirement["frontier_cells"])} frontier cells'
            )
        elif failure_retires_cluster(reason):
            # Nav2 status failure/timeout: retire only this goal's frontier
            # cluster cells plus its 1 m blacklist point (cluster-only, no
            # radial dead zone) so the planner does not re-attempt neighboring
            # viewpoints of the same unreachable cluster for repeated timeouts.
            cells = self._cluster_world_cells(active.decision)
            retirement = goal_retirement(reason, (viewpoint.x, viewpoint.y), cells)
            self.dead_frontier_cells.extend(retirement['frontier_cells'])
            self.blacklist.append(retirement['blacklist_xy'])
            self.get_logger().warn(
                f'Goal seq={active.sequence} failed ({reason}) at '
                f'({viewpoint.x:.2f}, {viewpoint.y:.2f}); retiring only '
                f'{len(retirement["frontier_cells"])} frontier cells'
            )
        else:
            if add_to_blacklist:
                self.blacklist.append((float(viewpoint.x), float(viewpoint.y)))
            self.get_logger().warn(
                f'Goal seq={active.sequence} failed ({reason}) at ({viewpoint.x:.2f}, {viewpoint.y:.2f})'
            )
        self._abort_active_goal(cancel=True)
        self.hysteresis.reset()
        if self.fsm.state in (MissionState.EXECUTE_GOAL, MissionState.EXECUTE_CLEANUP_GOAL):
            self.fsm.handle(MissionEvent.GOAL_FAILED, now)
            self._publish_status()
        self.last_plan_s = None

    def _complete_success(self, now: float) -> None:
        active = self.active
        if active is None:
            return
        cleanup = active.cleanup
        vp = active.decision.viewpoint
        new_known = max(0.0, self._known_area_m2() - active.known_area_start_m2)
        if not goal_progress_sufficient(new_known, vp.gain_m2):
            cells = self._cluster_world_cells(active.decision)
            retirement = goal_retirement('zero-progress', (vp.x, vp.y), cells)
            self.dead_frontier_cells.extend(retirement['frontier_cells'])
            self.blacklist.append(retirement['blacklist_xy'])
            self.get_logger().warn(
                f'Goal seq={active.sequence} at ({vp.x:.2f}, {vp.y:.2f}) added only '
                f'{new_known:.2f} m2 (predicted {vp.gain_m2:.2f} m2); '
                f'retiring only {len(retirement["frontier_cells"])} frontier cells'
            )
        self.active = None
        self.hysteresis.reset()
        self.fsm.handle(MissionEvent.GOAL_SUCCEEDED, now)
        self.get_logger().info(
            f'Goal seq={active.sequence} complete; next state {self.fsm.state.value}'
        )
        self._publish_status()
        self.last_plan_s = None

    # --------------------------------------------------------------- planning
    def _maybe_plan(self, now: float) -> None:
        if self.fsm.state not in (MissionState.EXPLORE, MissionState.CLEANUP):
            return
        if self.active is not None:
            return
        if self.last_plan_s is not None and now - self.last_plan_s < self.planner_params.replan_period_s - 1e-9:
            return
        # Never consume a frontier viewpoint (and blacklist it on rejection) while
        # Nav2's action server is still activating.
        if not self.nav_client.server_is_ready():
            self.get_logger().info(
                'Waiting for the /navigate_to_pose action server before planning',
                throttle_duration_sec=5.0,
            )
            return
        cleanup = self.fsm.state == MissionState.CLEANUP
        status, decision = self._plan(cleanup, now)
        self.last_plan_s = now
        if status == 'wait':
            return
        if decision is None:
            if cleanup:
                self.fsm.handle(MissionEvent.NO_CLEANUP_GOAL, now)
                self.get_logger().info('No cleanup goal remains; saving maps')
            else:
                self.fsm.handle(MissionEvent.NO_GOAL, now)
                self.get_logger().info('No reachable frontier remains; entering cleanup')
                self.last_plan_s = None  # plan cleanup immediately on the next tick
            self._publish_status()
            return
        self.hysteresis.set_current(decision.viewpoint.score)
        if cleanup:
            self.cleanup_attempted.append((float(decision.viewpoint.x), float(decision.viewpoint.y)))
        self._send_goal(decision, cleanup, now)

    def _maybe_reconsider_active(self, now: float) -> None:
        active = self.active
        if (
            active is None
            or active.settling
            or self.pending_replacement is not None
            or self.fsm.state not in (
                MissionState.EXECUTE_GOAL,
                MissionState.EXECUTE_CLEANUP_GOAL,
            )
        ):
            return
        if self.last_plan_s is not None and now - self.last_plan_s < self.planner_params.replan_period_s - 1e-9:
            return
        cleanup = self.fsm.state == MissionState.EXECUTE_CLEANUP_GOAL
        inputs = self._plan_inputs(now)
        if inputs is None:
            self.last_plan_s = now
            return
        grid, xy = inputs
        self.last_plan_s = now
        # Keep the active goal while its viewpoint stays valid, even when no
        # alternative frontier yields a goal (it may be the last frontier).
        if not self._viewpoint_passable(grid, active.decision.viewpoint):
            self._fail_active_goal(now, add_to_blacklist=True, reason='viewpoint became invalid')
            return
        decision = self._choose(grid, xy, cleanup)
        if decision is None:
            self.hysteresis.note_no_challenger()
            return
        if not self.nav_client.server_is_ready():
            return
        if self.hysteresis.consider(decision.viewpoint.score, has_current=True):
            self.get_logger().info(
                f'Switching goal: new score {decision.viewpoint.score:.2f} beats current clearly'
            )
            # Stay in the same execute state. Cancel the old goal first and
            # send the replacement when its result arrives (or after a short
            # fallback timeout in _tick); cancelling and sending in the same
            # tick races Nav2's bt_navigator and aborts the new goal.
            self.pending_replacement = (decision, cleanup)
            self.replacement_requested_s = now
            if active.handle is not None:
                try:
                    active.handle.cancel_goal_async()
                except Exception:  # noqa: BLE001
                    pass
                return
            self._dispatch_pending_replacement(now)

    def _dispatch_pending_replacement(self, now: float) -> None:
        pending = self.pending_replacement
        if pending is None:
            return
        self.pending_replacement = None
        self.replacement_requested_s = None
        decision, cleanup = pending
        self.active = None
        self.hysteresis.set_current(decision.viewpoint.score)
        if cleanup:
            self.cleanup_attempted.append((float(decision.viewpoint.x), float(decision.viewpoint.y)))
        self.goal_seq += 1
        seq = self.goal_seq
        vp = decision.viewpoint
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(vp.x)
        goal.pose.pose.position.y = float(vp.y)
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = math.sin(vp.yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(vp.yaw / 2.0)
        dist0 = None
        if self.robot_pose is not None:
            dist0 = math.hypot(self.robot_pose[0] - vp.x, self.robot_pose[1] - vp.y)
        self.active = ActiveGoal(
            decision=decision,
            cleanup=cleanup,
            sequence=seq,
            sent_s=now,
            known_area_start_m2=self._known_area_m2(),
            best_dist_m=dist0,
            last_progress_s=now,
        )
        self.get_logger().info(f'Replacement goal seq={seq} at ({vp.x:.2f}, {vp.y:.2f})')
        if not self.nav_client.server_is_ready():
            self._fail_active_goal(now, add_to_blacklist=False, reason='action server unavailable')
            return
        send_future = self.nav_client.send_goal_async(goal)
        send_future.add_done_callback(lambda fut, s=seq: self._on_goal_response(fut, s))

    # --------------------------------------------------------------- recovery
    def _recovery_tick(self) -> None:
        if self.fsm.state != MissionState.PAUSE_RECOVERY:
            return
        now = self._now_s()
        if self.recovery_started_s is None:
            self.recovery_started_s = now
            self.recovery_last_s = now
            self.recovery_rotated_rad = 0.0
        elapsed = now - self.recovery_started_s
        if elapsed >= self.recovery_window_s:
            self._publish_zero_recovery()
            if not self._recovery_exhausted_sent:
                self._recovery_exhausted_sent = True
                self.get_logger().error('Localization did not recover within the window; ending safely')
                self.fsm.handle(MissionEvent.RECOVERY_EXHAUSTED, now)
                self._publish_status()
            return
        last = self.recovery_last_s if self.recovery_last_s is not None else now
        dt = max(0.0, min(0.1, now - last))
        self.recovery_last_s = now
        angular_z = 0.0
        if self.recovery_rotated_rad + self.recovery_speed * dt <= self.recovery_max_angle + 1e-9:
            angular_z = self.recovery_speed
            self.recovery_rotated_rad += self.recovery_speed * dt
        self._publish_recovery(angular_z)

    # -------------------------------------------------------------------- save
    def _begin_save(self, now: float) -> None:
        if self.save_started:
            return
        self.save_started = True
        self._abort_active_goal(cancel=True)
        self._publish_zero_recovery()
        self.get_logger().info(f'Entering SAVE (exit_reason={self.fsm.exit_reason})')

        self.occupancy_saved = False
        self.occupancy_message = ''
        if self.map_msg is None:
            self.occupancy_message = 'no /map message received'
        else:
            try:
                occ = np.asarray(self.map_msg.data, dtype=np.int8).reshape(
                    (int(self.map_msg.info.height), int(self.map_msg.info.width))
                )
                save_occupancy_map(
                    occ,
                    float(self.map_msg.info.resolution),
                    (
                        float(self.map_msg.info.origin.position.x),
                        float(self.map_msg.info.origin.position.y),
                    ),
                    self.run_dir,
                )
                self.occupancy_saved = True
            except Exception as exc:  # noqa: BLE001
                self.occupancy_message = f'{type(exc).__name__}: {exc}'
        if not self.occupancy_saved:
            self.get_logger().error(f'Occupancy map save failed: {self.occupancy_message}')

        # Wait up to save_map_timeout_s (simulated) for the service and its reply;
        # _poll_save dispatches the request once the service is available.
        self.save_service_done = False
        self.save_service_ok = False
        self.save_service_message = ''
        self.save_future = None
        self.save_deadline_s = now + self.save_map_timeout_s

    def _poll_save(self, now: float) -> None:
        if self.save_done:
            return
        if not self.save_service_done:
            if self.save_future is None:
                if self.save_client.service_is_ready():
                    try:
                        self.save_future = self.save_client.call_async(Trigger.Request())
                    except Exception as exc:  # noqa: BLE001
                        self.save_service_done = True
                        self.save_service_ok = False
                        self.save_service_message = f'{type(exc).__name__}: {exc}'
                        self.get_logger().error(f'cuVSLAM save_map call failed: {self.save_service_message}')
                elif self.save_deadline_s is not None and now >= self.save_deadline_s:
                    self.save_service_done = True
                    self.save_service_ok = False
                    self.save_service_message = 'save_map service unavailable before timeout'
                    self.get_logger().error(f'cuVSLAM save_map call failed: {self.save_service_message}')
            if self.save_future is not None and not self.save_service_done:
                if self.save_future.done():
                    try:
                        response = self.save_future.result()
                        self.save_service_ok = bool(response.success)
                        self.save_service_message = str(response.message)
                    except Exception as exc:  # noqa: BLE001
                        self.save_service_ok = False
                        self.save_service_message = f'{type(exc).__name__}: {exc}'
                    self.save_service_done = True
                elif self.save_deadline_s is not None and now >= self.save_deadline_s:
                    self.save_service_done = True
                    self.save_service_ok = False
                    self.save_service_message = 'save_map timed out'
        if self.save_service_done:
            self._finalize_save(now)

    def _finalize_save(self, now: float) -> None:
        if self.save_done:
            return
        self.save_done = True
        # trajectory.csv
        try:
            with open(os.path.join(self.run_dir, 'trajectory.csv'), 'w', encoding='utf-8', newline='\n') as fh:
                fh.write('t_sim,x,y,yaw\n')
                for t, x, y, yaw in self.trajectory:
                    fh.write(f'{t:.9f},{x:.6f},{y:.6f},{yaw:.6f}\n')
        except OSError as exc:
            self.get_logger().error(f'Failed writing trajectory.csv: {exc}')

        path_length = 0.0
        for i in range(1, len(self.trajectory)):
            _, x0, y0, _ = self.trajectory[i - 1]
            _, x1, y1, _ = self.trajectory[i]
            path_length += math.hypot(x1 - x0, y1 - y0)

        known_area = 0.0
        if self.map_msg is not None:
            try:
                occ = np.asarray(self.map_msg.data, dtype=np.int8)
                known_area = float(np.count_nonzero(occ == FREE) * (float(self.map_msg.info.resolution) ** 2))
            except Exception:  # noqa: BLE001
                known_area = 0.0

        exit_reason = self.fsm.exit_reason or 'FAILED_SAFE'
        summary = {
            'terminal_state': exit_reason,
            'exit_reason': exit_reason,
            'sim_duration_s': None if self.explore_start_s is None else round(max(0.0, now - self.explore_start_s), 3),
            'path_length_m': round(path_length, 3),
            'known_free_area_m2': round(known_area, 3),
            'tracking_losses': int(self.tracking_losses),
            'warehouse_bounds_m': {
                'x_min': self.warehouse_bounds.x_min_m,
                'x_max': self.warehouse_bounds.x_max_m,
                'y_min': self.warehouse_bounds.y_min_m,
                'y_max': self.warehouse_bounds.y_max_m,
            },
            'blacklisted_viewpoints': [[round(x, 3), round(y, 3)] for x, y in self.blacklist],
            'maps_saved': {
                'occupancy': bool(self.occupancy_saved),
                'cuvslam': bool(self.save_service_ok),
                'occupancy_error': None if self.occupancy_saved else self.occupancy_message,
                'cuvslam_error': None if self.save_service_ok else self.save_service_message,
            },
        }
        summary_path = os.path.join(self.run_dir, 'summary.json')
        tmp_path = summary_path + '.tmp'
        try:
            with open(tmp_path, 'w', encoding='utf-8', newline='\n') as fh:
                json.dump(summary, fh, indent=2, sort_keys=True)
                fh.write('\n')
            os.replace(tmp_path, summary_path)
        except OSError as exc:
            self.get_logger().error(f'Failed writing summary.json: {exc}')
        self.fsm.handle(MissionEvent.SAVE_DONE, now)
        self.get_logger().info(
            f'Run saved: state={self.fsm.state.value} occupancy={self.occupancy_saved} '
            f'cuvslam={self.save_service_ok} summary={summary_path}'
        )
        self._publish_status()
        # Keep the node alive briefly so files flush, then shut down cleanly.
        self._shutdown_at = time.monotonic() + 1.0

    # -------------------------------------------------------------------- tick
    def _tick(self) -> None:
        if self.fsm.state in _TERMINAL_STATES:
            if self._shutdown_at is not None and time.monotonic() >= self._shutdown_at:
                self._shutdown_at = None
                self.get_logger().info(
                    f'Terminal state {self.fsm.state.value}; shutting down mission node')
                rclpy.shutdown()
            return
        now = self._now_s()
        if self.fsm.state == MissionState.SAVE:
            if not self.save_started:
                self._begin_save(now)  # state may have entered SAVE from the recovery timer callback
            self._poll_save(now)
            return
        if self.fsm.state == MissionState.WAIT_FOR_SENSORS:
            self._maybe_start(now)
            return

        # Deadline has priority over all active work.
        if (
            self.fsm.deadline_sim_s is not None
            and now >= self.fsm.deadline_sim_s
            and self.fsm.state in _ACTIVE_STATES
        ):
            self.fsm.handle(MissionEvent.DEADLINE_REACHED, now)
            self._publish_status()
            self._begin_save(now)
            return

        if self.fsm.state == MissionState.PAUSE_RECOVERY:
            if self.recovery_started_s is not None and now - self.recovery_started_s >= self.recovery_window_s:
                self._recovery_tick()
            return

        if (
            self.pending_replacement is not None
            and self.replacement_requested_s is not None
            and now - self.replacement_requested_s >= 2.0
        ):
            self._dispatch_pending_replacement(now)

        active = self.active
        if active is not None and active.settling:
            assert active.settle_start_s is not None
            settled_for = now - active.settle_start_s
            fresh_maps = self.map_msg_count - active.settle_map_count
            if settled_for >= self.planner_params.arrival_settle_s - 1e-9 and fresh_maps >= 2:
                self._complete_success(now)
            return

        if active is not None and self.robot_pose is not None and self.planner_params.stall_timeout_s > 0.0:
            vp = active.decision.viewpoint
            dist = math.hypot(self.robot_pose[0] - vp.x, self.robot_pose[1] - vp.y)
            progress = max(0.0, float(self.planner_params.stall_progress_m))
            if active.best_dist_m is None or active.last_progress_s is None:
                active.best_dist_m = dist
                active.last_progress_s = now
            elif dist <= active.best_dist_m - progress + 1e-9:
                active.best_dist_m = dist
                active.last_progress_s = now
            if (
                dist > 0.6
                and now - active.last_progress_s >= self.planner_params.stall_timeout_s - 1e-9
            ):
                self.get_logger().warn(
                    f'Goal seq={active.sequence} stalled at ({vp.x:.2f}, {vp.y:.2f}) '
                    f'(distance {dist:.2f} m, no {progress:.2f} m progress for '
                    f'{now - active.last_progress_s:.1f} s)'
                )
                self._fail_active_goal(now, add_to_blacklist=True, reason='stalled')
                active = self.active

        if active is not None and now - active.sent_s > self.planner_params.goal_timeout_s:
            self._fail_active_goal(now, add_to_blacklist=True, reason='timeout')
            active = self.active

        if self.fsm.state in (MissionState.EXPLORE, MissionState.CLEANUP):
            self._maybe_plan(now)
        elif self.fsm.state in (MissionState.EXECUTE_GOAL, MissionState.EXECUTE_CLEANUP_GOAL):
            self._maybe_reconsider_active(now)

        if self.fsm.state == MissionState.SAVE:
            self._begin_save(now)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = MissionNode()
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
