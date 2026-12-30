"""Pure planar pose-graph smoother for the cuVSLAM adapter.

Single localization pipeline: cuVSLAM raw visual odometry supplies relative
motion, wheel odometry and planar IMU yaw-rate supply optional relative
constraints, and gated cuVSLAM SLAM poses supply candidate map observations.
All graph state is 2D (x, y, yaw) in the start-anchored map frame with node 0
fixed at (0, 0, 0). No ROS imports, no ground truth, no reference map, no
LiDAR/scan inputs.

See ``docs/plan-localization-pose-graph.md`` (§2.2, §5, §6).
"""

from __future__ import annotations

import dataclasses
import math
import time
from dataclasses import dataclass, field

import numpy as np
from scipy.sparse import coo_matrix, identity
from scipy.sparse.linalg import spsolve

_EPS = 1e-9


@dataclass(frozen=True)
class Pose2D:
    """Planar pose in the start-anchored map frame."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to (-pi, pi]."""
    a = (float(angle) + math.pi) % (2.0 * math.pi) - math.pi
    if a <= -math.pi:
        a += 2.0 * math.pi
    return float(a)


def compose_pose(a: Pose2D, b: Pose2D) -> Pose2D:
    """Return a ∘ b (b expressed in a's frame, result in the world/map frame)."""
    c = math.cos(a.yaw)
    s = math.sin(a.yaw)
    return Pose2D(
        x=a.x + c * b.x - s * b.y,
        y=a.y + s * b.x + c * b.y,
        yaw=wrap_angle(a.yaw + b.yaw),
    )


def inverse_pose(p: Pose2D) -> Pose2D:
    """Return the inverse of a planar pose."""
    c = math.cos(p.yaw)
    s = math.sin(p.yaw)
    return Pose2D(
        x=-(c * p.x + s * p.y),
        y=-(-s * p.x + c * p.y),
        yaw=wrap_angle(-p.yaw),
    )


def relative_pose(a: Pose2D, b: Pose2D) -> Pose2D:
    """Return b expressed in a's frame: inv(a) ∘ b."""
    return compose_pose(inverse_pose(a), b)


def _is_finite_pose(p: Pose2D) -> bool:
    return bool(
        isinstance(p, Pose2D)
        and math.isfinite(p.x)
        and math.isfinite(p.y)
        and math.isfinite(p.yaw)
    )


@dataclass
class PoseGraphConfig:
    """Configuration for the single planar pose-graph smoother."""

    node_spacing_m: float = 0.5
    node_max_dt_s: float = 1.0
    # Production weights (TEST-0113/0114): trust relative wheel translation
    # and planar gyro yaw strongly over cuVSLAM VO. Clean-phase live and
    # dev-bag evidence: wheel body increments + gyro yaw dead-reckoning gives
    # ATE 0.28 m over the full dev bag; default sigma VO .05 leaked 1% of
    # corrupted VO direction after contention (VO displacement direction
    # rotated -40..-65 deg while step-length ratio stayed 1.00 in TEST-0113),
    # drifting the map 1.65 m once raw SLAM locked out. VO sigma xy .15 /
    # yaw .04 reduces VO variance share to ~0.1% translation / ~1.5% yaw so
    # corrupted VO cannot steer the graph, while keeping the required VO
    # relative factor in the graph. Wheel .005, gyro .005, SLAM .10/.05 and
    # all gates/limiter/pending bounds unchanged.
    sigma_vo_xy: float = 0.15
    sigma_vo_yaw: float = 0.04
    sigma_wheel_xy: float = 0.005
    sigma_wheel_yaw: float = 0.005
    # TEST-0119 live diag16: raw cuVSLAM SLAM drifted smoothly 1.67 m and
    # ~5 deg in a long aisle while raw VO stayed 0.22 m RMSE. With the old
    # sigma_gyro_yaw=0.005 the optimizer could twist graph yaw slightly to
    # fit dense SLAM translation anchors, then extrapolate the yaw error along
    # the tail. Wheel+gyro DR on the full recorded bag has <=0.3 deg yaw error
    # (0.005 rad over 1834 s), so gyro-integrated yaw is treated as near-rigid
    # (sigma 1e-5 per node) and SLAM translation anchors can no longer rotate
    # the trajectory. sigma_slam_xy is relaxed to 0.20 m so isolated raw-SLAM
    # drift candidates cannot yank the graph while clean SLAM still corrects
    # DR drift over dense observations.
    sigma_gyro_yaw: float = 0.00001
    sigma_slam_xy: float = 0.20
    sigma_slam_yaw: float = 0.05
    # SLAM innovation acceptance gate: user-approved retune 0.30 -> 0.50 m
    # (2026-12-30, TEST-0118) after TEST-0117 live showed a true 0.304 m
    # lo-closure correction rejected by 0.004 m, causing permanent SLAM
    # lockout. False closures on the held-out/old bags are ~8.7-10 m and are
    # still rejected by >17x. Yaw gate 0.10 rad and all acceptance gates,
    # pending bounds and limiter rates are unchanged.
    slam_accept_xy_m: float = 0.50
    slam_accept_yaw_rad: float = 0.10
    # Multi-node relative-motion consistency guard (TEST-0120). Keeps an
    # independent dead-reckoned chain from the allowed relative VO/wheel/gyro
    # factors only (never SLAM). A candidate must be within the absolute DR
    # envelope and its displacement over the last slam_window_nodes nodes must
    # agree with the DR displacement over the same window. Smooth raw-SLAM
    # warps (diag16: 1.2 m over ~180 nodes) fail the window test while genuine
    # raw-SLAM loop closures or accurate SLAM (whose offset vs DR changes only
    # at DR's slow drift rate) pass; after a loop closure the window guard
    # delays acceptance by at most slam_window_nodes nodes. These are extra
    # tightening checks on top of the unchanged 0.50 m / 0.10 rad graph gate.
    # TEST-0122 diag17b: raw cuVSLAM SLAM/SLAM-pose corruption during shared-
    # node contention settled at a persistent 0.30-0.43 m offset from DR;
    # after the 20-node window passed, the 0.55 m absolute envelope accepted
    # those corrupted anchors and pulled graph error 0.25 -> 0.40 m while DR
    # stayed accurate (TEST-0121 partial diag17: graph error 0.01-0.14 m for
    # 280 s with raw VO up to 1.39 m). Tightened absolute DR envelope to
    # 0.25 m / 0.03 rad (clean live phase accepted dr_xy <=0.16 m, dr_yaw
    # <=0.018 rad; raw-SLAM corruption during contention shifted to 0.3-0.4 m
    # and 0.04-0.07 rad). Window 20 nodes / 0.08 m unchanged.
    slam_dr_xy_m: float = 0.25
    slam_dr_yaw_rad: float = 0.03
    slam_window_nodes: int = 20
    slam_window_xy_m: float = 0.08
    slam_window_yaw_rad: float = 0.05
    huber_delta: float = 1.5
    max_iterations: int = 5
    optimize_period_s: float = 1.0
    correction_xy_rate_mps: float = 0.15
    correction_yaw_rate_radps: float = 0.15
    max_pending_xy_m: float = 0.75
    max_pending_time_s: float = 5.0
    # Untrusted (hard pending-bound) state is a LOST hold, not a permanent
    # latch: the smoother may resume only after pending stays inside the hard
    # bound continuously for this dwell while the limiter keeps converging
    # (TEST-0112; Nav2 remains stopped via LOST throughout).
    untrusted_recover_dwell_s: float = 1.0
    wheel_max_dt_s: float = 0.25
    gyro_max_gap_s: float = 0.25

    def __post_init__(self) -> None:
        for name in (
            "node_spacing_m",
            "node_max_dt_s",
            "sigma_vo_xy",
            "sigma_vo_yaw",
            "sigma_wheel_xy",
            "sigma_wheel_yaw",
            "sigma_gyro_yaw",
            "sigma_slam_xy",
            "sigma_slam_yaw",
            "slam_accept_xy_m",
            "slam_accept_yaw_rad",
            "slam_dr_xy_m",
            "slam_dr_yaw_rad",
            "slam_window_xy_m",
            "slam_window_yaw_rad",
            "correction_xy_rate_mps",
            "correction_yaw_rate_radps",
            "max_pending_xy_m",
            "max_pending_time_s",
            "untrusted_recover_dwell_s",
            "wheel_max_dt_s",
            "gyro_max_gap_s",
        ):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be positive and finite, got {value!r}")
        if float(self.huber_delta) <= 0.0:
            raise ValueError("huber_delta must be positive")
        if int(self.max_iterations) < 1:
            raise ValueError("max_iterations must be >= 1")
        if isinstance(self.slam_window_nodes, bool) or int(self.slam_window_nodes) != self.slam_window_nodes:
            raise ValueError("slam_window_nodes must be an integer")
        if int(self.slam_window_nodes) < 2:
            raise ValueError("slam_window_nodes must be >= 2")


@dataclass
class _RelEdge:
    i: int
    j: int
    dx: float
    dy: float
    dyaw: float
    sxy: float
    syaw: float
    kind: str


@dataclass
class _GyroEdge:
    i: int
    j: int
    dyaw: float
    syaw: float


@dataclass
class _SlamEdge:
    node: int
    stamp_s: float
    pose: Pose2D
    innovation_xy: float
    innovation_yaw: float
    edge_index: int = 0


@dataclass
class SlamDiagnostic:
    node: int
    stamp_s: float
    candidate: Pose2D
    innovation_xy: float
    innovation_yaw: float
    reason: str
    accepted: bool
    dr_innovation_xy: float = 0.0
    dr_innovation_yaw: float = 0.0
    window_xy: float = 0.0
    window_yaw: float = 0.0


def pose2d_from_matrix(matrix) -> Pose2D:
    """Project a 4x4 homogeneous base pose to (x, y, yaw)."""
    m = np.asarray(matrix, dtype=np.float64)
    if m.shape != (4, 4) or not np.isfinite(m).all():
        raise ValueError("matrix must be a finite 4x4 transform")
    return Pose2D(float(m[0, 3]), float(m[1, 3]), math.atan2(float(m[1, 0]), float(m[0, 0])))


def matrix_from_pose2d(p: Pose2D) -> np.ndarray:
    """Lift a 2D pose to a 4x4 transform on the spawn plane (z=0, level)."""
    if not _is_finite_pose(p):
        raise ValueError("pose must be finite")
    c, s = math.cos(p.yaw), math.sin(p.yaw)
    m = np.eye(4, dtype=np.float64)
    m[0, 0], m[0, 1], m[1, 0], m[1, 1] = c, -s, s, c
    m[0, 3], m[1, 3] = p.x, p.y
    return m


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw from an xyzw quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def integrate_gyro_yaw(
    samples: list[tuple[float, float]] | tuple[tuple[float, float], ...],
    t_start: float,
    t_end: float,
    max_gap_s: float = 0.25,
) -> float | None:
    """Integrate gyro Z samples over ``[t_start, t_end]`` with freshness checks.

    ``samples`` are ``(stamp_s, gyro_z_radps)`` pairs. Returns ``None`` if the
    interval is invalid, shorter than two samples, or contains a gap larger
    than ``max_gap_s`` (never reuse stale data).
    """
    try:
        ts, te = float(t_start), float(t_end)
        gap = float(max_gap_s)
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(ts) and math.isfinite(te) and math.isfinite(gap)):
        return None
    if te <= ts or gap <= 0.0 or not samples:
        return None
    pts = sorted((float(t), float(w)) for t, w in samples if math.isfinite(t) and math.isfinite(w))
    if len(pts) < 2:
        return None
    times_all = np.asarray([p[0] for p in pts], dtype=np.float64)
    rates_all = np.asarray([p[1] for p in pts], dtype=np.float64)
    # Bracket the interval with fresh samples and ignore unrelated older/newer
    # samples (a gap outside this interval must not invalidate this update).
    left = int(np.searchsorted(times_all, ts, side="right")) - 1
    right = int(np.searchsorted(times_all, te, side="left"))
    if left < 0 or right >= len(times_all):
        return None
    if ts - times_all[left] > gap + 1e-12 or times_all[right] - te > gap + 1e-12:
        return None
    times = times_all[left:right + 1]
    rates = rates_all[left:right + 1]
    if len(times) < 2 or np.any(np.diff(times) > gap + 1e-12):
        return None
    w_start = float(np.interp(ts, times, rates))
    w_end = float(np.interp(te, times, rates))
    inner = (times > ts) & (times < te)
    all_t = np.concatenate(([ts], times[inner], [te]))
    all_w = np.concatenate(([w_start], rates[inner], [w_end]))
    if len(all_t) < 2 or np.any(np.diff(all_t) > gap + 1e-12):
        return None
    trap = getattr(np, "trapezoid", None)
    if trap is None:
        trap = np.trapz  # numpy < 2.0 fallback
    return float(trap(all_w, all_t))


class PlanarPoseGraphSmoother:
    """Pure single planar pose-graph smoother (see module docstring)."""

    def __init__(self, config: PoseGraphConfig | None = None) -> None:
        self.config = config or PoseGraphConfig()
        self.reset()

    def reset(self) -> None:
        self._poses: list[Pose2D] = []
        self._vo_poses: list[Pose2D] = []
        self._stamps: list[float] = []
        self._wheel_poses: list[Pose2D | None] = []
        # Independent dead-reckoned chain (VO/wheel/gyro only, no SLAM) used
        # by the relative-motion consistency guard; and the raw SLAM candidate
        # received at each node (including guard-rejected ones) for the
        # multi-node window comparison.
        self._dr_poses: list[Pose2D] = []
        self._slam_candidates: list[Pose2D | None] = []
        self._rel_edges: list[_RelEdge] = []
        self._gyro_edges: list[_GyroEdge] = []
        self._slam_edges: list[_SlamEdge] = []
        self.accepted_slam: list[SlamDiagnostic] = []
        self.rejected_slam: list[SlamDiagnostic] = []
        self._published_corr = Pose2D()
        self._last_desired_corr = Pose2D()
        self._last_update_stamp_s: float | None = None
        self._pending_since_s: float | None = None
        self._pending_physical_xy: float = 0.0
        self._pending_physical_yaw: float = 0.0
        self._last_optimize_stats: dict = {
            "iterations": 0,
            "cost": 0.0,
            "residual": 0.0,
            "optimize_time_s": 0.0,
        }
        self.untrusted = False
        self._untrusted_recover_since_s: float | None = None
        self.last_correction_step_xy = 0.0
        self.last_correction_step_yaw = 0.0
        self._reject_reason: str | None = None

    # ------------------------------------------------------------ properties
    @property
    def node_count(self) -> int:
        return len(self._poses)

    @property
    def poses(self) -> tuple[Pose2D, ...]:
        return tuple(self._poses)

    @property
    def stamps(self) -> tuple[float, ...]:
        return tuple(self._stamps)

    @property
    def published_correction(self) -> Pose2D:
        return self._published_corr

    @property
    def desired_correction(self) -> Pose2D:
        return self._last_desired_corr

    @property
    def pending_xy(self) -> float:
        # Pending correction measured on the physical map pose at the current
        # robot frame (desired vs published), not raw map->odom translation:
        # a small yaw correction at a map position far from the odom origin
        # implies a large correction-translation lever arm (~radius * dyaw)
        # although the robot pose changes by centimetres. Using the physical
        # pose avoids false pending_limit/LOST on a yaw glitch at distance
        # (TEST-0095 live: 0.062 rad VO yaw glitch at r~14 m gave 0.85 m
        # map->odom translation pending while the physical pose was 0.12 m).
        return self._pending_physical_xy

    @property
    def pending_yaw(self) -> float:
        return self._pending_physical_yaw

    @property
    def factor_counts(self) -> dict[str, int]:
        counts: dict[str, int] = {"vo": 0, "wheel": 0, "gyro": 0, "slam": 0}
        for edge in self._rel_edges:
            counts[edge.kind] = counts.get(edge.kind, 0) + 1
        counts["gyro"] = len(self._gyro_edges)
        counts["slam"] = len(self._slam_edges)
        return counts

    @property
    def optimization_stats(self) -> dict:
        return dict(self._last_optimize_stats)

    @property
    def rejection_reason(self) -> str | None:
        return self._reject_reason

    # ------------------------------------------------------------- graph build
    def _desired_correction_for(self, odom_pose: Pose2D, map_pose: Pose2D) -> Pose2D:
        return compose_pose(map_pose, inverse_pose(odom_pose))

    def _slam_dr_metrics(self, node: int, candidate: Pose2D) -> tuple[float, float, float, float]:
        """Candidate vs independent DR chain: absolute offset and window delta."""
        dr_now = self._dr_poses[node]
        dr_xy = math.hypot(candidate.x - dr_now.x, candidate.y - dr_now.y)
        dr_yaw = abs(wrap_angle(candidate.yaw - dr_now.yaw))
        win_xy = 0.0
        win_yaw = 0.0
        j = node - int(self.config.slam_window_nodes)
        if j >= 0:
            c_prev = self._slam_candidates[j]
            if c_prev is not None and _is_finite_pose(c_prev):
                dr_prev = self._dr_poses[j]
                vsx = candidate.x - c_prev.x
                vsy = candidate.y - c_prev.y
                vsyaw = wrap_angle(candidate.yaw - c_prev.yaw)
                vdx = dr_now.x - dr_prev.x
                vdy = dr_now.y - dr_prev.y
                vdyaw = wrap_angle(dr_now.yaw - dr_prev.yaw)
                win_xy = math.hypot(vsx - vdx, vsy - vdy)
                win_yaw = abs(wrap_angle(vsyaw - vdyaw))
        return dr_xy, dr_yaw, win_xy, win_yaw

    def _append_slam_candidate(
        self, node: int, stamp_s: float, candidate: Pose2D, predicted: Pose2D
    ) -> None:
        cfg = self.config
        if not _is_finite_pose(candidate):
            self.rejected_slam.append(
                SlamDiagnostic(node, stamp_s, candidate, math.inf, math.inf, "nonfinite", False)
            )
            return
        innov_xy = math.hypot(candidate.x - predicted.x, candidate.y - predicted.y)
        innov_yaw = abs(wrap_angle(candidate.yaw - predicted.yaw))
        dr_xy, dr_yaw, win_xy, win_yaw = self._slam_dr_metrics(node, candidate)
        reason: list[str] = []
        # Existing approved graph-innovation gate first (0.50 m / 0.10 rad).
        if innov_xy > cfg.slam_accept_xy_m + 1e-12:
            reason.append("xy_gate")
        if innov_yaw > cfg.slam_accept_yaw_rad + 1e-12:
            reason.append("yaw_gate")
        if not reason:
            # Tightening guard: candidate must stay within the independent
            # wheel/gyro/VO dead-reckoned envelope and its multi-node
            # displacement must agree with DR (rejects smooth raw-SLAM warps).
            if dr_xy > cfg.slam_dr_xy_m + 1e-12:
                reason.append("dr_xy_gate")
            if dr_yaw > cfg.slam_dr_yaw_rad + 1e-12:
                reason.append("dr_yaw_gate")
        if not reason and win_xy > cfg.slam_window_xy_m + 1e-12:
            reason.append("dr_window_xy_gate")
        if not reason and win_yaw > cfg.slam_window_yaw_rad + 1e-12:
            reason.append("dr_window_yaw_gate")
        if not reason:
            edge = _SlamEdge(node=node, stamp_s=stamp_s, pose=candidate,
                             innovation_xy=innov_xy, innovation_yaw=innov_yaw)
            self._slam_edges.append(edge)
            self.accepted_slam.append(
                SlamDiagnostic(node, stamp_s, candidate, innov_xy, innov_yaw, "accepted", True,
                               dr_xy, dr_yaw, win_xy, win_yaw)
            )
        else:
            self.rejected_slam.append(
                SlamDiagnostic(node, stamp_s, candidate, innov_xy, innov_yaw,
                               "+".join(reason), False, dr_xy, dr_yaw, win_xy, win_yaw)
            )

    def add_node(
        self,
        stamp_s: float,
        vo_pose: Pose2D,
        wheel_pose: Pose2D | None = None,
        gyro_yaw_delta: float | None = None,
        slam_candidate: Pose2D | None = None,
    ) -> int:
        """Add a graph node and its factors; returns the node id."""
        stamp = float(stamp_s)
        if not math.isfinite(stamp):
            raise ValueError("node stamp must be finite")
        if not _is_finite_pose(vo_pose):
            raise ValueError("vo_pose must be finite")
        if self._stamps and stamp <= self._stamps[-1]:
            raise ValueError("node stamps must be strictly increasing")
        if wheel_pose is not None and not _is_finite_pose(wheel_pose):
            raise ValueError("wheel_pose must be finite when provided")
        if gyro_yaw_delta is not None and not math.isfinite(float(gyro_yaw_delta)):
            raise ValueError("gyro_yaw_delta must be finite when provided")
        if slam_candidate is not None and not _is_finite_pose(slam_candidate):
            # Treat non-finite candidates as rejected observations, not a crash.
            pass

        cfg = self.config
        if not self._poses:
            self._poses.append(Pose2D(0.0, 0.0, 0.0))
            self._vo_poses.append(vo_pose)
            self._stamps.append(stamp)
            self._wheel_poses.append(wheel_pose)
            self._dr_poses.append(Pose2D(0.0, 0.0, 0.0))
            self._slam_candidates.append(slam_candidate)
            # Publish the graph origin aligned to this first frame without a jump.
            desired = self._desired_correction_for(vo_pose, self._poses[0])
            self._published_corr = desired
            self._last_desired_corr = desired
            self._last_update_stamp_s = stamp
            if slam_candidate is not None:
                self._append_slam_candidate(0, stamp, slam_candidate, self._poses[0])
            return 0

        prev_index = len(self._poses) - 1
        vo_rel = relative_pose(self._vo_poses[-1], vo_pose)
        predicted = compose_pose(self._poses[-1], vo_rel)
        node_id = len(self._poses)
        self._poses.append(predicted)
        self._vo_poses.append(vo_pose)
        self._stamps.append(stamp)
        self._wheel_poses.append(wheel_pose)

        self._rel_edges.append(
            _RelEdge(prev_index, node_id, vo_rel.x, vo_rel.y, vo_rel.yaw,
                     cfg.sigma_vo_xy, cfg.sigma_vo_yaw, "vo")
        )
        prev_wheel = self._wheel_poses[prev_index]
        wheel_rel = None
        if prev_wheel is not None and wheel_pose is not None:
            wheel_rel = relative_pose(prev_wheel, wheel_pose)
            self._rel_edges.append(
                _RelEdge(prev_index, node_id, wheel_rel.x, wheel_rel.y, wheel_rel.yaw,
                         cfg.sigma_wheel_xy, cfg.sigma_wheel_yaw, "wheel")
            )
        if gyro_yaw_delta is not None:
            self._gyro_edges.append(
                _GyroEdge(prev_index, node_id, float(gyro_yaw_delta), cfg.sigma_gyro_yaw)
            )
        # Independent dead-reckoned chain built only from allowed relative
        # VO/wheel/gyro factors. Never corrected by SLAM; used by the
        # relative-motion consistency guard.
        dr_rel = self._fuse_dr_relative(vo_rel, wheel_rel, gyro_yaw_delta)
        self._dr_poses.append(compose_pose(self._dr_poses[-1], dr_rel))
        self._slam_candidates.append(slam_candidate)
        if slam_candidate is not None:
            self._append_slam_candidate(node_id, stamp, slam_candidate, predicted)
        return node_id

    def _fuse_dr_relative(
        self,
        vo_rel: Pose2D,
        wheel_rel: Pose2D | None,
        gyro_yaw_delta: float | None,
    ) -> Pose2D:
        """Inverse-variance fused relative motion for the independent DR chain."""
        cfg = self.config
        if wheel_rel is not None:
            w_vo = 1.0 / (cfg.sigma_vo_xy ** 2)
            w_wheel = 1.0 / (cfg.sigma_wheel_xy ** 2)
            dx = (w_vo * vo_rel.x + w_wheel * wheel_rel.x) / (w_vo + w_wheel)
            dy = (w_vo * vo_rel.y + w_wheel * wheel_rel.y) / (w_vo + w_wheel)
        else:
            dx, dy = vo_rel.x, vo_rel.y
        terms: list[tuple[float, float]] = [(vo_rel.yaw, 1.0 / (cfg.sigma_vo_yaw ** 2))]
        if wheel_rel is not None:
            terms.append((wheel_rel.yaw, 1.0 / (cfg.sigma_wheel_yaw ** 2)))
        if gyro_yaw_delta is not None:
            terms.append((float(gyro_yaw_delta), 1.0 / (cfg.sigma_gyro_yaw ** 2)))
        base = terms[0][0]
        sx = sum(w * math.sin(a - base) for a, w in terms)
        cx = sum(w * math.cos(a - base) for a, w in terms)
        dyaw = wrap_angle(base + math.atan2(sx, cx)) if (sx or cx) else base
        return Pose2D(dx, dy, dyaw)

    # -------------------------------------------------------------- optimizer
    def _residuals_and_jacobian(self, poses: list[Pose2D]):
        """Return (cost, sparse Jacobian, residual vector, row_count)."""
        cfg = self.config
        n = len(poses)
        nvar = 3 * max(0, n - 1)
        rows: list[int] = []
        cols: list[int] = []
        vals: list[float] = []
        res: list[float] = []
        row = 0

        def add_entry(r: int, node: int, comp: int, value: float) -> None:
            if node <= 0 or abs(value) == 0.0:
                return
            rows.append(r)
            cols.append(3 * (node - 1) + comp)
            vals.append(value)

        def add_rel_edge(edge: _RelEdge, measurement=None) -> None:
            nonlocal row
            pose_i = poses[edge.i]
            pose_j = poses[edge.j]
            dx_raw = pose_j.x - pose_i.x
            dy_raw = pose_j.y - pose_i.y
            c = math.cos(pose_i.yaw)
            s = math.sin(pose_i.yaw)
            dx = c * dx_raw + s * dy_raw
            dy = -s * dx_raw + c * dy_raw
            dyaw = wrap_angle(pose_j.yaw - pose_i.yaw)
            if measurement is None:
                measurement = (edge.dx, edge.dy, edge.dyaw)
            ex = (dx - measurement[0]) / edge.sxy
            ey = (dy - measurement[1]) / edge.sxy
            eyaw = wrap_angle(dyaw - measurement[2]) / edge.syaw
            r0 = row
            res.extend((ex, ey, eyaw))
            # ∂ex/∂(xi, yi, thi, xj, yj, thj)
            add_entry(r0, edge.i, 0, -c / edge.sxy)
            add_entry(r0, edge.i, 1, -s / edge.sxy)
            add_entry(r0, edge.i, 2, (-s * dx_raw + c * dy_raw) / edge.sxy)
            add_entry(r0, edge.j, 0, c / edge.sxy)
            add_entry(r0, edge.j, 1, s / edge.sxy)
            # ∂ey/∂...
            add_entry(r0 + 1, edge.i, 0, s / edge.sxy)
            add_entry(r0 + 1, edge.i, 1, -c / edge.sxy)
            add_entry(r0 + 1, edge.i, 2, (-c * dx_raw - s * dy_raw) / edge.sxy)
            add_entry(r0 + 1, edge.j, 0, -s / edge.sxy)
            add_entry(r0 + 1, edge.j, 1, c / edge.sxy)
            # yaw residual
            add_entry(r0 + 2, edge.i, 2, -1.0 / edge.syaw)
            add_entry(r0 + 2, edge.j, 2, 1.0 / edge.syaw)
            row += 3

        for edge in self._rel_edges:
            add_rel_edge(edge)
        for edge in self._gyro_edges:
            pose_i = poses[edge.i]
            pose_j = poses[edge.j]
            ey = wrap_angle(wrap_angle(pose_j.yaw - pose_i.yaw) - edge.dyaw) / edge.syaw
            res.append(ey)
            add_entry(row, edge.i, 2, -1.0 / edge.syaw)
            add_entry(row, edge.j, 2, 1.0 / edge.syaw)
            row += 1
        for edge in self._slam_edges:
            p = poses[edge.node]
            r = np.array([
                (p.x - edge.pose.x) / cfg.sigma_slam_xy,
                (p.y - edge.pose.y) / cfg.sigma_slam_xy,
                wrap_angle(p.yaw - edge.pose.yaw) / cfg.sigma_slam_yaw,
            ])
            norm = float(np.linalg.norm(r))
            weight = 1.0
            if norm > cfg.huber_delta:
                weight = cfg.huber_delta / norm
            w = math.sqrt(weight)
            res.extend((r[0] * w, r[1] * w, r[2] * w))
            add_entry(row, edge.node, 0, w / cfg.sigma_slam_xy)
            add_entry(row + 1, edge.node, 1, w / cfg.sigma_slam_xy)
            add_entry(row + 2, edge.node, 2, w / cfg.sigma_slam_yaw)
            row += 3

        rvec = np.asarray(res, dtype=np.float64)
        if row == 0 or nvar == 0:
            return 0.0, coo_matrix((row, nvar)).tocsc(), rvec, row
        jmat = coo_matrix((vals, (rows, cols)), shape=(row, nvar)).tocsc()
        # Huber cost: for each block the residual already includes sqrt(weight),
        # so cost = 0.5 * ||r||^2 (Huber IRLS approximation, exact at fixed weights).
        cost = 0.5 * float(np.dot(rvec, rvec))
        return cost, jmat, rvec, row

    def optimize(self) -> dict:
        """Sparse Gauss-Newton/Levenberg optimization, node 0 fixed; <= max_iterations."""
        t0 = time.perf_counter()
        cfg = self.config
        n = len(self._poses)
        if n <= 1:
            stats = {"iterations": 0, "cost": 0.0, "residual": 0.0,
                     "optimize_time_s": time.perf_counter() - t0}
            self._last_optimize_stats = stats
            return dict(stats)
        poses = list(self._poses)
        cost, jmat, rvec, mrows = self._residuals_and_jacobian(poses)
        iterations = 0
        nvar = 3 * (n - 1)
        damping = 1e-6
        for it in range(int(cfg.max_iterations)):
            iterations = it + 1
            if mrows == 0:
                break
            jt = jmat.T
            normal = (jt @ jmat).tocsc()
            rhs = -(jt @ rvec)
            diag = identity(nvar, format="csc") * damping
            try:
                delta = spsolve((normal + diag).tocsc(), rhs)
            except Exception:
                delta = None
            if delta is None or not np.all(np.isfinite(delta)):
                damping *= 10.0
                continue
            if float(np.linalg.norm(delta)) < 1e-7:
                break
            trial_poses = [poses[0]]
            for i in range(1, n):
                trial_poses.append(Pose2D(
                    poses[i].x + float(delta[3 * (i - 1)]),
                    poses[i].y + float(delta[3 * (i - 1) + 1]),
                    wrap_angle(poses[i].yaw + float(delta[3 * (i - 1) + 2])),
                ))
            trial_cost, _, _, _ = self._residuals_and_jacobian(trial_poses)
            if trial_cost <= cost + 1e-12:
                poses = trial_poses
                cost = trial_cost
                cost, jmat, rvec, mrows = self._residuals_and_jacobian(poses)
            else:
                damping *= 10.0
                if damping > 1e6:
                    break
        self._poses = poses
        residual = math.sqrt(2.0 * cost / mrows) if mrows > 0 else 0.0
        stats = {
            "iterations": int(iterations),
            "cost": float(cost),
            "residual": float(residual),
            "optimize_time_s": float(time.perf_counter() - t0),
        }
        self._last_optimize_stats = stats
        return dict(stats)

    # ---------------------------------------------------------- output/limiter
    def _reject_newest_slam(self, reason: str) -> bool:
        if not self._slam_edges:
            return False
        edge = self._slam_edges.pop()
        if self.accepted_slam and self.accepted_slam[-1].node == edge.node and (
            abs(self.accepted_slam[-1].stamp_s - edge.stamp_s) < 1e-12
        ):
            self.accepted_slam.pop()
        self.rejected_slam.append(SlamDiagnostic(
            edge.node, edge.stamp_s, edge.pose, edge.innovation_xy, edge.innovation_yaw,
            reason, False,
        ))
        self.optimize()
        return True

    def _current_desired(self, odom_pose: Pose2D) -> Pose2D:
        delta = relative_pose(self._vo_poses[-1], odom_pose)
        desired_map = compose_pose(self._poses[-1], delta)
        return self._desired_correction_for(odom_pose, desired_map)

    def _set_pending(self, odom_pose: Pose2D, desired_corr: Pose2D) -> tuple[float, float]:
        """Update physical pending pose (map pose desired vs published)."""
        self._last_desired_corr = desired_corr
        desired_map = compose_pose(desired_corr, odom_pose)
        published_map = compose_pose(self._published_corr, odom_pose)
        delta = relative_pose(published_map, desired_map)
        self._pending_physical_xy = math.hypot(delta.x, delta.y)
        self._pending_physical_yaw = abs(wrap_angle(delta.yaw))
        return self._pending_physical_xy, self._pending_physical_yaw

    def _maybe_reject_if_inconsistent(self, odom_pose: Pose2D, stamp_s: float) -> None:
        cfg = self.config
        desired = self._current_desired(odom_pose)
        pending_xy, pending_yaw = self._set_pending(odom_pose, desired)
        too_far = pending_xy > cfg.max_pending_xy_m + 1e-12
        if pending_xy > 1e-9 or pending_yaw > 1e-9:
            if self._pending_since_s is None:
                self._pending_since_s = stamp_s
            elapsed = stamp_s - self._pending_since_s
        else:
            self._pending_since_s = None
            elapsed = 0.0
        timed_out = elapsed > cfg.max_pending_time_s + 1e-12 and (
            pending_xy > 1e-9 or pending_yaw > 1e-9
        )
        if self.untrusted:
            # Untrusted is a LOST hold, not a permanent latch (TEST-0111 live:
            # a VO jump during a frame-gap loss pushed pending to 0.777 m
            # while the graph itself stayed accurate at 0.3-0.5 m; the
            # permanent latch caused FAILED_SAFE at coverage 0.85 with ATE
            # 0.15 m). Keep rejecting a recent offending candidate while over
            # the hard bound, let the limiter drain, and clear only after
            # pending stays inside the bound for the configured dwell.
            if too_far:
                recent_edge = bool(self._slam_edges) and (
                    self._pending_since_s is not None
                    and self._slam_edges[-1].stamp_s >= self._pending_since_s - 0.5
                )
                if recent_edge:
                    self._reject_newest_slam("pending_limit")
                    desired = self._current_desired(odom_pose)
                    pending_xy, pending_yaw = self._set_pending(odom_pose, desired)
            if pending_xy <= cfg.max_pending_xy_m + 1e-12:
                if self._untrusted_recover_since_s is None:
                    self._untrusted_recover_since_s = stamp_s
                elif (
                    stamp_s - self._untrusted_recover_since_s
                    >= cfg.untrusted_recover_dwell_s - 1e-12
                ):
                    self.untrusted = False
                    self._untrusted_recover_since_s = None
                    self._pending_since_s = stamp_s
                    self._reject_reason = "recovered"
            else:
                self._untrusted_recover_since_s = None
            return
        if too_far or timed_out:
            reason = "pending_limit" if too_far else "pending_timeout"
            self._reject_reason = reason
            # Only reject the newest accepted SLAM factor when it belongs to
            # this pending window (accepted at/after the window started, with
            # 0.5 s grace for node creation just before the frame output).
            # Popping an old anchor that predates the pending correction cannot
            # fix the current inconsistency and deletes useful map history
            # (TEST-0109 live: periodic pending_timeout popped anchors 50-70 s
            # old while pending_xy stayed tiny under VO jitter/limiter lag).
            recent_edge = bool(self._slam_edges) and (
                self._pending_since_s is not None
                and self._slam_edges[-1].stamp_s >= self._pending_since_s - 0.5
            )
            rejected = self._reject_newest_slam(reason) if recent_edge else False
            desired = self._current_desired(odom_pose)
            pending_xy, pending_yaw = self._set_pending(odom_pose, desired)
            if pending_xy > cfg.max_pending_xy_m + 1e-12:
                # Even after dropping the newest SLAM factor (when present),
                # the required correction still exceeds the hard pending bound.
                self.untrusted = True
                self._untrusted_recover_since_s = None
            elif pending_xy <= 1e-9 and pending_yaw <= 1e-9:
                self._pending_since_s = None
            else:
                # Either the newest SLAM candidate was removed (live TEST-0090:
                # raw SLAM jump left 0.28 m pending inside the 0.75 m limit;
                # restart the drain window instead of latching LOST on the
                # first timeout), or no recent candidate can be blamed and the
                # correction is still inside the hard bound (limiter lag under
                # VO jitter): keep draining rather than deleting old anchors.
                self._pending_since_s = stamp_s

    def current_map_pose(self, odom_pose: Pose2D, stamp_s: float | None = None) -> Pose2D:
        """Return the smoothed map pose for the current frame with a rate limiter."""
        if not _is_finite_pose(odom_pose):
            raise ValueError("odom_pose must be finite")
        if not self._poses:
            return odom_pose
        cfg = self.config
        if stamp_s is None:
            stamp = (self._last_update_stamp_s if self._last_update_stamp_s is not None else 0.0) + 1.0 / 30.0
        else:
            stamp = float(stamp_s)
            if not math.isfinite(stamp):
                raise ValueError("stamp_s must be finite when provided")
        self._maybe_reject_if_inconsistent(odom_pose, stamp)
        desired = self._current_desired(odom_pose)
        self._set_pending(odom_pose, desired)
        dx = desired.x - self._published_corr.x
        dy = desired.y - self._published_corr.y
        dyaw = wrap_angle(desired.yaw - self._published_corr.yaw)
        dist = math.hypot(dx, dy)
        dt = 0.0 if self._last_update_stamp_s is None else max(0.0, stamp - self._last_update_stamp_s)
        max_step_xy = cfg.correction_xy_rate_mps * dt
        max_step_yaw = cfg.correction_yaw_rate_radps * dt
        # Move translation and yaw together by one common fraction so both
        # per-frame map->odom steps respect the configured rate caps; keeping
        # them proportional avoids rotating the correction ahead of its
        # translation lever arm when the robot is far from the odom origin.
        frac = 1.0
        if dist > max_step_xy + 1e-12 and dist > 0.0:
            frac = min(frac, max_step_xy / dist)
        if abs(dyaw) > max_step_yaw + 1e-12:
            frac = min(frac, max_step_yaw / abs(dyaw))
        if frac >= 1.0:
            new_x, new_y, new_yaw = desired.x, desired.y, desired.yaw
        else:
            new_x = self._published_corr.x + frac * dx
            new_y = self._published_corr.y + frac * dy
            new_yaw = wrap_angle(self._published_corr.yaw + frac * dyaw)
        step_xy = math.hypot(new_x - self._published_corr.x, new_y - self._published_corr.y)
        step_yaw = wrap_angle(new_yaw - self._published_corr.yaw)
        self._published_corr = Pose2D(new_x, new_y, new_yaw)
        self._last_update_stamp_s = stamp
        self.last_correction_step_xy = step_xy
        self.last_correction_step_yaw = abs(step_yaw)
        pending_xy, pending_yaw = self._set_pending(odom_pose, desired)
        if pending_xy <= 1e-12 and pending_yaw <= 1e-12:
            self._pending_since_s = None
        return compose_pose(self._published_corr, odom_pose)
