import ast
import inspect
import math
import time
from pathlib import Path

import numpy as np

from navsimu_explorer.pose_graph import (
    PlanarPoseGraphSmoother,
    Pose2D,
    PoseGraphConfig,
    SlamDiagnostic,
    compose_pose,
    integrate_gyro_yaw,
    inverse_pose,
    matrix_from_pose2d,
    pose2d_from_matrix,
    relative_pose,
    wrap_angle,
    yaw_from_quaternion,
)


def _add_straight(sm, n, spacing=0.5, t0=0.0, dt=0.25, **kwargs):
    poses = []
    for i in range(n):
        p = Pose2D(spacing * i, 0.0, 0.0)
        poses.append(p)
        sm.add_node(t0 + dt * i, p, **kwargs)
    return poses


def test_se2_roundtrip():
    a = Pose2D(1.2, -0.7, 0.8)
    b = Pose2D(0.4, 0.9, -1.3)
    ident = compose_pose(a, inverse_pose(a))
    assert abs(ident.x) < 1e-12 and abs(ident.y) < 1e-12 and abs(ident.yaw) < 1e-12
    np.testing.assert_allclose(
        [relative_pose(a, compose_pose(a, b)).x, relative_pose(a, compose_pose(a, b)).y,
         relative_pose(a, compose_pose(a, b)).yaw],
        [b.x, b.y, wrap_angle(b.yaw)], atol=1e-12,
    )
    c = relative_pose(b, a)
    bc = compose_pose(b, c)
    np.testing.assert_allclose([bc.x, bc.y, wrap_angle(bc.yaw - a.yaw)],
                               [a.x, a.y, 0.0], atol=1e-12)
    assert abs(wrap_angle(3 * math.pi)) <= math.pi + 1e-12
    assert -math.pi < wrap_angle(math.pi + 1e-9) <= math.pi


def test_fixed_origin_and_vo_only_chain():
    sm = PlanarPoseGraphSmoother(PoseGraphConfig())
    vo = [Pose2D(0, 0, 0), Pose2D(0.5, 0.0, 0.05), Pose2D(1.05, 0.12, 0.10),
          Pose2D(1.45, 0.25, 0.15)]
    for i, p in enumerate(vo):
        sm.add_node(1.0 + 0.5 * i, p)
    stats = sm.optimize()
    assert stats["iterations"] <= 5
    assert sm.node_count == len(vo)
    assert sm.poses[0] == Pose2D(0, 0, 0)
    for got, expected in zip(sm.poses, vo):
        np.testing.assert_allclose([got.x, got.y, got.yaw],
                                   [expected.x, expected.y, expected.yaw], atol=1e-7)
    out = sm.current_map_pose(vo[-1], stamp_s=2.5)
    np.testing.assert_allclose([out.x, out.y, out.yaw], [vo[-1].x, vo[-1].y, vo[-1].yaw],
                               atol=1e-7)
    # No corrections, no pending correction, no jumps.
    assert sm.pending_xy < 1e-9 and abs(sm.pending_yaw) < 1e-9
    assert not sm.untrusted


def test_noisy_vo_plus_accurate_wheel_limits_drift():
    # Mechanism check: when wheel odometry is accurate and tightly weighted, it
    # bounds VO scale drift (production tuneC deliberately trusts VO more).
    cfg = PoseGraphConfig(sigma_vo_xy=0.05, sigma_vo_yaw=0.02,
                          sigma_wheel_xy=0.005, sigma_wheel_yaw=0.005)
    sm = PlanarPoseGraphSmoother(cfg)
    n = 2000  # 1000 m at 0.5 m spacing
    true_poses = []
    vo_poses = []
    x_vo = 0.0
    for i in range(n):
        true_poses.append(Pose2D(0.5 * i, 0.0, 0.0))
        # 1.2% VO scale drift along the straight leg.
        x_vo += 0.506
        vo_poses.append(Pose2D(x_vo, 0.0, 0.0))
        sm.add_node(0.25 * i, vo_poses[-1], wheel_pose=true_poses[-1],
                    gyro_yaw_delta=0.0)
    sm.optimize()
    graph_errors = [math.hypot(p.x - t.x, p.y - t.y) for p, t in zip(sm.poses, true_poses)]
    graph_ate = math.sqrt(sum(e * e for e in graph_errors) / n)
    raw_vo_ate = math.sqrt(sum((v.x - t.x) ** 2 + (v.y - t.y) ** 2
                               for v, t in zip(vo_poses, true_poses)) / n)
    assert raw_vo_ate > 5.0
    assert graph_ate < 1.0
    assert graph_ate < raw_vo_ate / 5.0


def test_gyro_yaw_factor_constrains_heading_drift():
    # Mechanism check with a tight gyro weight (production tuneC weights VO
    # more heavily after real-data tuning; see TEST-0084).
    cfg = PoseGraphConfig(sigma_vo_yaw=0.02, sigma_gyro_yaw=0.005)
    sm = PlanarPoseGraphSmoother(cfg)
    n = 20
    for i in range(n):
        # VO yaw corrupts by 0.01 rad per node; gyro reports true zero rotation.
        vo = Pose2D(0.5 * i, 0.0, 0.01 * i)
        sm.add_node(0.25 * i, vo, gyro_yaw_delta=0.0)
    sm.optimize()
    raw_final = 0.01 * (n - 1)
    graph_final = abs(wrap_angle(sm.poses[-1].yaw))
    assert graph_final < abs(raw_final) * 0.5
    assert graph_final < 0.1
    assert abs(sm.poses[0].yaw) < 1e-12


def test_false_10m_slam_pose_rejected():
    cfg = PoseGraphConfig()
    sm = PlanarPoseGraphSmoother(cfg)
    vo = []
    for i in range(6):
        p = Pose2D(0.5 * i, 0.0, 0.0)
        vo.append(p)
        cand = Pose2D(10.5 + 0.5 * i, 0.0, 0.0) if i == 5 else None
        sm.add_node(0.25 * i, p, slam_candidate=cand)
    sm.optimize()
    assert len(sm.rejected_slam) == 1
    assert sm.rejected_slam[0].reason == "xy_gate"
    assert sm.rejected_slam[0].innovation_xy > 9.0
    assert sm.factor_counts["slam"] == 0 and len(sm.accepted_slam) == 0
    for got, expected in zip(sm.poses, vo):
        np.testing.assert_allclose([got.x, got.y, got.yaw],
                                   [expected.x, expected.y, expected.yaw], atol=1e-6)
    out = sm.current_map_pose(vo[-1], stamp_s=2.0)
    np.testing.assert_allclose([out.x, out.y], [vo[-1].x, vo[-1].y], atol=1e-6)


def test_consistent_small_slam_observation_accepted_and_smooths():
    cfg = PoseGraphConfig()
    sm = PlanarPoseGraphSmoother(cfg)
    n = 10
    true_poses = [Pose2D(0.5 * i, 0.0, 0.0) for i in range(n)]
    vo_poses = []
    for i in range(n):
        # VO drifts +0.01 m per node; SLAM candidate is true pose within gate at node 9.
        vp = Pose2D(0.5 * i + 0.01 * i, 0.0, 0.0)
        vo_poses.append(vp)
        cand = true_poses[i] if i == n - 1 else None
        sm.add_node(0.25 * i, vp, slam_candidate=cand)
        # Simulate per-frame output calls so the limiter's last-update stamp is current.
        sm.current_map_pose(vp, stamp_s=0.25 * i)
    sm.optimize()
    assert len(sm.accepted_slam) == 1 and len(sm.rejected_slam) == 0
    assert sm.factor_counts["slam"] == 1
    # Graph pulled toward the true observation compared with raw VO.
    assert abs(sm.poses[-1].x - vo_poses[-1].x) > 1e-4
    assert abs(sm.poses[-1].x - true_poses[-1].x) < abs(vo_poses[-1].x - true_poses[-1].x)
    # Limiter caps per-frame published correction change.
    odom = Pose2D(4.6, 0.0, 0.0)
    steps = []
    for k in range(1, 30):
        st = 2.25 + 0.1 * k
        sm.current_map_pose(odom, stamp_s=st)
        # Each frame's map->odom translation step <= 0.15 m/s * 0.1 s = 0.015 m.
        steps.append(sm.last_correction_step_xy)
        assert sm.last_correction_step_xy <= 0.15 * 0.1 + 1e-6
        assert sm.last_correction_step_yaw <= 0.15 * 0.1 + 1e-6
    assert max(steps) <= 0.15 * 0.1 + 1e-6
    assert not sm.untrusted


def test_persistent_uncorrectable_correction_marks_untrusted():
    cfg = PoseGraphConfig(max_pending_xy_m=0.05, max_pending_time_s=0.5)
    sm = PlanarPoseGraphSmoother(cfg)
    # Since the gate is 0.30 m, test pending-limit rejection on an accepted 0.20 m correction.
    n = 8
    for i in range(n):
        vp = Pose2D(0.5 * i + 0.02 * i, 0.0, 0.0)
        cand = Pose2D(0.5 * i, 0.0, 0.0) if i == n - 1 else None
        sm.add_node(0.5 * i, vp, slam_candidate=cand)
    sm.optimize()
    assert len(sm.accepted_slam) == 1
    out = sm.current_map_pose(Pose2D(0.5 * (n - 1) + 0.02 * (n - 1), 0.0, 0.0), stamp_s=3.6)
    assert len(sm.rejected_slam) >= 1
    assert sm.rejected_slam[-1].reason == "pending_limit"
    assert sm.factor_counts["slam"] == 0
    # After rejecting the newest candidate the VO-only graph is consistent again.
    assert not sm.untrusted

    # Without a candidate to reject, a persistent graph/VO inconsistency marks untrusted.
    cfg2 = PoseGraphConfig(max_pending_xy_m=0.05, max_pending_time_s=0.5)
    sm2 = PlanarPoseGraphSmoother(cfg2)
    for i in range(30):
        sm2.add_node(0.25 * i, Pose2D(0.5 * i, 0.0, 0.0),
                     wheel_pose=Pose2D(0.55 * i, 0.0, 0.0), gyro_yaw_delta=0.0)
    sm2.optimize()
    sm2.current_map_pose(Pose2D(0.5 * 29, 0.0, 0.0), stamp_s=7.25)
    assert sm2.factor_counts["slam"] == 0
    assert sm2.untrusted is True


def test_missing_wheel_or_gyro_factor_does_not_use_stale_data():
    cfg = PoseGraphConfig()
    sm = PlanarPoseGraphSmoother(cfg)
    sm.add_node(0.0, Pose2D(0, 0, 0), wheel_pose=Pose2D(0, 0, 0), gyro_yaw_delta=None)
    sm.add_node(0.5, Pose2D(0.5, 0, 0), wheel_pose=None, gyro_yaw_delta=None)
    sm.add_node(1.0, Pose2D(1.0, 0, 0), wheel_pose=Pose2D(1.0, 0, 0), gyro_yaw_delta=None)
    sm.add_node(1.5, Pose2D(1.5, 0, 0), wheel_pose=Pose2D(1.5, 0, 0), gyro_yaw_delta=0.0)
    counts = sm.factor_counts
    assert counts["vo"] == 3
    # Interval node0->1 missing wheel; node1->2 prev wheel is None, so no stale wheel edge.
    # Only the final interval (both fresh) adds one wheel factor.
    assert counts["wheel"] == 1
    assert counts["gyro"] == 1
    sm.optimize()
    assert math.isfinite(sm.optimization_stats["cost"])
    assert len(sm.poses) == 4


def test_no_ground_truth_or_scan_inputs():
    import navsimu_explorer.pose_graph as provided
    src = Path(provided.__file__).read_text(encoding="utf-8")
    tree = ast.parse(src)
    imports = set()
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imports.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            if node.module:
                imports.add(node.module.split(".")[0])
        elif isinstance(node, ast.Name):
            names.add(node.id)
        elif isinstance(node, ast.arg):
            names.add(node.arg)
    assert imports <= {"__future__", "dataclasses", "math", "time", "numpy", "scipy"}
    forbidden = {"ground_truth", "gt", "reference", "reference_map", "scan", "lidar", "rclpy", "ros"}
    assert not (names & forbidden)
    sig = inspect.signature(PlanarPoseGraphSmoother.add_node)
    assert list(sig.parameters) == ["self", "stamp_s", "vo_pose", "wheel_pose",
                                    "gyro_yaw_delta", "slam_candidate"]
    assert issubclass(SlamDiagnostic, object)


def test_optimizer_speed_2000_nodes_6000_factors(capsys):
    cfg = PoseGraphConfig()
    sm = PlanarPoseGraphSmoother(cfg)
    n = 2000
    for i in range(n):
        true = Pose2D(0.5 * i, 0.0, 0.0)
        vo = Pose2D(0.5 * i + 0.0005 * i, 0.0, 0.0)
        sm.add_node(0.25 * i, vo, wheel_pose=true, gyro_yaw_delta=0.0)
    counts = sm.factor_counts
    assert counts["vo"] == 1999 and counts["wheel"] == 1999 and counts["gyro"] == 1999
    assert sum(counts.values()) >= 5997
    t0 = time.perf_counter()
    stats = sm.optimize()
    elapsed = time.perf_counter() - t0
    print(f"2000-node/6000-factor optimize: {elapsed:.3f}s stats={stats}")
    captured = capsys.readouterr()
    print(captured.out)
    assert stats["iterations"] <= cfg.max_iterations
    assert stats["optimize_time_s"] > 0.0
    assert elapsed < 10.0  # generous calibration guard; timing is reported above


def test_integrate_gyro_yaw_freshness_and_sign():
    samples = [(0.0, 0.5), (0.5, 0.5), (1.0, 0.5)]
    yaw = integrate_gyro_yaw(samples, 0.0, 1.0, max_gap_s=0.6)
    assert abs(yaw - 0.5) < 1e-9
    assert integrate_gyro_yaw(samples, 0.0, 1.0, max_gap_s=0.4) is None  # 0.5 s gaps exceed limit
    assert integrate_gyro_yaw([(0.0, 0.5), (0.5, 0.5)], 0.0, 2.0, max_gap_s=0.25) is None
    # Missing samples across a stale gap are rejected rather than reused.
    stale = [(0.0, 0.5), (2.0, 0.5)]
    assert integrate_gyro_yaw(stale, 0.0, 2.0, max_gap_s=0.25) is None
    # Negative sign is preserved (gyro z axis matches base yaw in existing bag; sign=+1).
    assert abs(integrate_gyro_yaw([(0.0, -0.5), (0.5, -0.5), (1.0, -0.5)], 0.0, 1.0, max_gap_s=0.6) + 0.5) < 1e-9


def test_integrate_gyro_yaw_ignores_unrelated_old_gap():
    # A stale gap 5 s earlier must not invalidate the fresh interval.
    samples = [(0.0, 0.5), (5.0, 0.4), (5.1, 0.4), (5.2, 0.4)]
    yaw = integrate_gyro_yaw(samples, 5.0, 5.2, max_gap_s=0.15)
    assert abs(yaw - 0.08) < 1e-9


def test_pose2d_matrix_and_quaternion_helpers():
    p = Pose2D(1.5, -2.25, 0.7)
    m = matrix_from_pose2d(p)
    got = pose2d_from_matrix(m)
    np.testing.assert_allclose([got.x, got.y, got.yaw], [p.x, p.y, p.yaw], atol=1e-12)
    # yaw from quaternion around z only
    half = 0.7 / 2.0
    q = (0.0, 0.0, math.sin(half), math.cos(half))
    assert abs(yaw_from_quaternion(*q) - 0.7) < 1e-12


def test_analytic_jacobian_matches_finite_differences_huber_linear_region():
    from navsimu_explorer.pose_graph import _GyroEdge, _RelEdge, _SlamEdge
    sm = PlanarPoseGraphSmoother(PoseGraphConfig(huber_delta=100.0))
    poses = [
        Pose2D(0.0, 0.0, 0.0), Pose2D(0.55, 0.10, 0.12),
        Pose2D(1.00, 0.30, 0.25), Pose2D(1.45, 0.20, 0.31),
        Pose2D(1.90, 0.40, 0.44),
    ]
    sm._poses = poses
    sm._vo_poses = [Pose2D(p.x + 0.01, p.y - 0.02, p.yaw + 0.005) for p in poses]
    sm._rel_edges = [
        _RelEdge(0, 1, 0.50, 0.08, 0.10, 0.05, 0.02, "vo"),
        _RelEdge(1, 2, 0.45, 0.20, 0.12, 0.005, 0.005, "wheel"),
        _RelEdge(2, 3, 0.44, -0.05, 0.06, 0.05, 0.02, "vo"),
    ]
    sm._gyro_edges = [_GyroEdge(3, 4, 0.13, 0.005)]
    sm._slam_edges = [
        _SlamEdge(2, 1.0, Pose2D(0.99, 0.31, 0.24), 0.01, 0.01),
        _SlamEdge(4, 2.0, Pose2D(1.91, 0.39, 0.45), 0.01, 0.01),
    ]
    cost, jmat, rvec, mrows = sm._residuals_and_jacobian(poses)
    assert mrows == 3 * 3 + 1 + 3 * 2
    jd = np.zeros((mrows, 3 * 4))
    eps = 1e-6
    for k in range(3 * 4):
        node = k // 3 + 1
        comp = k % 3
        pp = [Pose2D(p.x, p.y, p.yaw) for p in poses]
        p = pp[node]
        if comp == 0:
            p = Pose2D(p.x + eps, p.y, p.yaw)
        elif comp == 1:
            p = Pose2D(p.x, p.y + eps, p.yaw)
        else:
            p = Pose2D(p.x, p.y, p.yaw + eps)
        pp[node] = p
        _, _, r2, _ = sm._residuals_and_jacobian(pp)
        jd[:, k] = (r2 - rvec) / eps
    np.testing.assert_allclose(jmat.toarray(), jd, atol=2e-4)


def test_pending_timeout_rejecting_newest_candidate_restarts_drain_window():
    # Regression for live TEST-0090: a raw SLAM jump produced a correction that
    # needed >5 s at the 0.15 m/s limiter rate while still inside the 0.75 m
    # pending bound. On timeout the newest candidate is rejected; if residual
    # pending stays within the bound, the drain window restarts instead of
    # immediately latching untrusted/LOST.
    cfg = PoseGraphConfig(
        sigma_vo_xy=0.03, sigma_vo_yaw=0.015,
        sigma_wheel_xy=0.05, sigma_wheel_yaw=0.03,
        sigma_gyro_yaw=0.03, sigma_slam_xy=0.02, sigma_slam_yaw=0.05,
        slam_accept_xy_m=0.30, slam_accept_yaw_rad=0.10,
        max_pending_xy_m=0.75, max_pending_time_s=0.5,
        correction_xy_rate_mps=0.15, correction_yaw_rate_radps=0.15,
    )
    sm = PlanarPoseGraphSmoother(cfg)
    n = 8
    for i in range(n):
        vo = Pose2D(0.5 * i, 0.0, 0.0)
        cand = None
        if i in (n - 2, n - 1):
            # Two accepted SLAM candidates pulled 0.20 m behind VO.
            cand = Pose2D(0.5 * i - 0.20, 0.0, 0.0)
        sm.add_node(0.25 * i, vo, slam_candidate=cand)
        sm.optimize()
        sm.current_map_pose(vo, stamp_s=0.25 * i)
    assert len(sm.accepted_slam) == 2
    # Step at 30 Hz: limiter moves only 0.15/30 m per frame, so a 0.2 m
    # correction cannot drain in 0.5 s; timeout rejects the newest candidate.
    t = 0.25 * (n - 1)
    vo_last = Pose2D(0.5 * (n - 1), 0.0, 0.0)
    for _ in range(18):
        t += 1.0 / 30.0
        sm.current_map_pose(vo_last, stamp_s=t)
    assert any(d.reason == "pending_timeout" for d in sm.rejected_slam)
    # The newest candidate was dropped, residual pending is still nonzero and
    # inside the 0.75 m bound, and the smoother must stay trusted for draining.
    assert not sm.untrusted
    assert 0.0 < sm.pending_xy < 0.75
    # Continue stepping; the limiter drains the remaining bounded correction
    # without latching untrusted.
    for _ in range(120):
        t += 1.0 / 30.0
        sm.current_map_pose(vo_last, stamp_s=t)
    assert not sm.untrusted
    assert sm.pending_xy < 1e-6

def test_yaw_glitch_far_from_origin_uses_physical_pose_pending():
    # Live TEST-0095: a cuVSLAM raw yaw glitch at map radius ~14 m changed the
    # map->odom correction translation by ~r*dyaw (>0.75 m) while the physical
    # output pose changed by only centimetres. Pending/LOST must be evaluated on
    # the physical map pose, and translation/yaw limiter steps must move together
    # proportionally so no map-pose excursion appears while draining.
    cfg = PoseGraphConfig()
    sm = PlanarPoseGraphSmoother(cfg)
    t = 0.0
    x = 0.0
    for i in range(29):
        if i > 0:
            x += 0.5
            t += 1.0
        vo = Pose2D(x, 0.0, 0.0)
        cand = Pose2D(x, 0.0, 0.0) if i > 0 else None
        sm.add_node(t, vo, slam_candidate=cand, gyro_yaw_delta=0.0 if i > 0 else None)
        if i > 0:
            sm.optimize()
            sm.current_map_pose(vo, stamp_s=t)
    assert not sm.untrusted and sm.pending_xy < 1e-9
    pub_before = sm.published_correction
    # VO yaw glitch +0.35 rad at x=14 m (gyro correctly reports ~0), no new SLAM
    # candidate; graph follows ~80% of VO, leaving a ~0.07 rad map->odom yaw
    # correction whose raw translation lever arm exceeds 0.75 m.
    vo = Pose2D(x + 0.5, 0.0, 0.35)
    t += 1.0
    sm.add_node(t, vo, slam_candidate=None, gyro_yaw_delta=0.0)
    sm.optimize()
    desired_pre = sm._current_desired(vo)
    raw_corr_delta = math.hypot(desired_pre.x - pub_before.x, desired_pre.y - pub_before.y)
    assert raw_corr_delta > 0.75
    out = sm.current_map_pose(vo, stamp_s=t)
    assert not sm.untrusted
    assert len(sm.rejected_slam) == 0
    assert sm.pending_xy < 0.1
    assert sm.pending_yaw > 0.01
    target = sm.poses[-1]
    max_err = 0.0
    for _ in range(1200):
        t += 1.0 / 30.0
        out = sm.current_map_pose(vo, stamp_s=t)
        max_err = max(max_err, math.hypot(out.x - target.x, out.y - target.y))
        assert sm.last_correction_step_xy <= 0.15 / 30.0 + 1e-9
        assert sm.last_correction_step_yaw <= 0.15 / 30.0 + 1e-9
    assert not sm.untrusted
    assert sm.pending_xy < 1e-6 and sm.pending_yaw < 1e-6
    # Proportional translation+yaw limiting keeps the physical map pose stable
    # during the correction drain (no rotation lever-arm excursion).
    assert max_err < 0.25

def test_pending_timeout_keeps_old_anchor_when_no_recent_candidate():
    # Regression for TEST-0109 live: a persistent small pending correction from
    # VO jitter / limiter lag must not pop an old accepted SLAM anchor that
    # predates the pending window (harmless-looking pops deleted good history).
    cfg = PoseGraphConfig(
        sigma_vo_xy=0.05, sigma_vo_yaw=0.02,
        sigma_wheel_xy=0.005, sigma_wheel_yaw=0.005,
        sigma_gyro_yaw=0.005, sigma_slam_xy=0.10, sigma_slam_yaw=0.05,
        slam_accept_xy_m=0.30, slam_accept_yaw_rad=0.10,
        max_pending_xy_m=0.75, max_pending_time_s=0.5,
        correction_xy_rate_mps=0.15, correction_yaw_rate_radps=0.15,
    )
    sm = PlanarPoseGraphSmoother(cfg)
    t = 0.0
    # First 6 nodes with one accepted SLAM candidate at node 5.
    for i in range(6):
        vp = Pose2D(0.5 * i + 0.02 * i, 0.0, 0.0)
        cand = Pose2D(0.5 * i, 0.0, 0.0) if i == 5 else None
        sm.add_node(t, vp, slam_candidate=cand)
        sm.optimize()
        t += 0.25
    assert len(sm.accepted_slam) == 1
    # Drain the accepted 0.10 m correction completely (limiter 0.15 m/s).
    vo_hold = Pose2D(0.5 * 5 + 0.02 * 5, 0.0, 0.0)
    for _ in range(120):
        t += 1.0 / 30.0
        sm.current_map_pose(vo_hold, stamp_s=t)
    assert sm.pending_xy < 1e-6
    assert len(sm.accepted_slam) == 1
    # Now a VO relative jump (no new SLAM candidate) starts a fresh pending
    # window. Its 0.15 m correction cannot drain within the 0.5 s timeout.
    vo_jump = Pose2D(vo_hold.x + 0.15, 0.0, 0.0)
    sm.add_node(t + 0.25, vo_jump)
    sm.optimize()
    sm.current_map_pose(vo_jump, stamp_s=t + 0.25)
    t_run = t + 0.25
    for _ in range(25):
        t_run += 1.0 / 30.0
        sm.current_map_pose(vo_jump, stamp_s=t_run)
    # The old SLAM anchor (stamp 1.25) is far older than the pending window
    # (started at t+0.25 ~ 2.75): it must remain in the graph and not be
    # reported as a rejected observation.
    assert len(sm.accepted_slam) == 1
    assert sm.factor_counts["slam"] == 1
    assert not any(d.reason == "pending_timeout" for d in sm.rejected_slam)
    assert not sm.untrusted
    # The limiter keeps draining the bounded correction.
    for _ in range(120):
        t_run += 1.0 / 30.0
        sm.current_map_pose(vo_jump, stamp_s=t_run)
    assert sm.pending_xy < 1e-6
    assert not sm.untrusted

def test_untrusted_recovers_after_pending_returns_within_bound():
    # Regression for TEST-0111 live: a transient VO jump during a frame-gap
    # loss pushed physical pending to 0.777 m (>0.75 m hard bound) while the
    # graph was still accurate; the old permanent untrusted latch forced
    # FAILED_SAFE. Untrusted must remain LOST while pending is over the bound,
    # then clear only after pending stays inside the bound for the dwell while
    # the limiter keeps output smooth.
    cfg = PoseGraphConfig(
        max_pending_xy_m=0.05, max_pending_time_s=5.0,
        correction_xy_rate_mps=0.15, correction_yaw_rate_radps=0.15,
        untrusted_recover_dwell_s=1.0,
    )
    sm = PlanarPoseGraphSmoother(cfg)
    for i in range(30):
        sm.add_node(0.25 * i, Pose2D(0.5 * i, 0.0, 0.0),
                    wheel_pose=Pose2D(0.55 * i, 0.0, 0.0), gyro_yaw_delta=0.0)
    sm.optimize()
    odom = Pose2D(0.5 * 29, 0.0, 0.0)
    t = 7.25
    sm.current_map_pose(odom, stamp_s=t)
    assert sm.untrusted
    # Run at 30 Hz: the limiter drains pending at 0.15 m/s; it must stay
    # untrusted while pending is still above the hard bound.
    first_within_bound = None
    cleared_at = None
    for _ in range(360):
        t += 1.0 / 30.0
        sm.current_map_pose(odom, stamp_s=t)
        if first_within_bound is None and sm.pending_xy <= cfg.max_pending_xy_m + 1e-9:
            first_within_bound = t
            assert sm.untrusted, "must stay untrusted until recovery dwell elapses"
        if cleared_at is None and not sm.untrusted:
            cleared_at = t
    assert first_within_bound is not None
    assert cleared_at is not None
    assert cleared_at - first_within_bound >= cfg.untrusted_recover_dwell_s - 0.04
    assert sm.pending_xy < 1e-6
    # Limiter never exceeded the configured per-frame bound throughout.
    assert sm.last_correction_step_xy <= 0.15 / 30.0 + 1e-9

def test_corrupted_vo_direction_cannot_steer_wheel_gyro_graph():
    # TEST-0113 live: after shared-node contention cuVSLAM VO displacement
    # direction rotated -40..-65 deg relative to GT while step-length ratio
    # stayed 1.00; with VO sigma .05 (1% translation weight share) the graph
    # drifted ~1.65 m once raw SLAM was gated out. With production sigma
    # .15/.04 the required VO factor remains but its weight share (~0.1%)
    # must keep a straight wheel+gyro chain accurate.
    cfg = PoseGraphConfig()
    assert cfg.sigma_vo_xy == 0.15 and cfg.sigma_vo_yaw == 0.04
    sm = PlanarPoseGraphSmoother(cfg)
    phi = math.radians(40.0)
    step_true = 0.5
    step_vo = Pose2D(step_true * math.cos(phi), step_true * math.sin(phi), 0.0)
    true_poses = [Pose2D(step_true * i, 0.0, 0.0) for i in range(201)]
    vo_poses = [Pose2D(0.0, 0.0, 0.0)]
    for _ in range(200):
        vo_poses.append(compose_pose(vo_poses[-1], step_vo))
    for i in range(201):
        sm.add_node(0.5 * i, vo_poses[i], wheel_pose=true_poses[i],
                    gyro_yaw_delta=0.0, slam_candidate=None)
    sm.optimize()
    errs = [
        math.hypot(p.x - t.x, p.y - t.y)
        for p, t in zip(sm.poses, true_poses)
    ]
    # Old sigma .05 gave ~0.64 m lateral drift over 100 m.
    assert max(errs) < 0.12, f'corrupted VO leaked too much: max err {max(errs):.3f} m'
    assert math.sqrt(sum(e * e for e in errs) / len(errs)) < 0.08

def test_default_gate_accepts_true_correction_within_guards_and_rejects_false_closure():
    # TEST-0118 user-approved 0.50 m graph gate is still the innovation gate;
    # TEST-0123 tightens the absolute DR envelope to 0.25 m / 0.03 rad (clean
    # live phase dr_xy <=0.16 m, corrupted raw-SLAM offsets 0.30-0.43 m were
    # pulling the graph in TEST-0122). A 0.24 m correction consistent with DR
    # passes; a 0.304 m offset from DR is rejected by dr_xy_gate even though
    # it is within the 0.50 m graph gate; a 10 m false closure fails xy_gate.
    cfg = PoseGraphConfig()
    assert cfg.slam_accept_xy_m == 0.50
    assert cfg.slam_accept_yaw_rad == 0.10
    assert cfg.slam_dr_xy_m == 0.25 and cfg.slam_dr_yaw_rad == 0.03
    sm = PlanarPoseGraphSmoother(cfg)
    # Node 0 origin, then nodes every 0.5 m along x with exact VO/wheel/gyro.
    for i in range(8):
        sm.add_node(0.5 * i, Pose2D(0.5 * i, 0.0, 0.0),
                    wheel_pose=Pose2D(0.5 * i, 0.0, 0.0), gyro_yaw_delta=0.0)
    sm.optimize()
    # 0.24 m correction is within both the 0.50 m graph gate and 0.25 m DR gate.
    sm.add_node(4.0, Pose2D(4.0, 0.0, 0.0),
                wheel_pose=Pose2D(4.0, 0.0, 0.0), gyro_yaw_delta=0.0,
                slam_candidate=Pose2D(4.0, 0.24, 0.0))
    sm.optimize()
    assert len(sm.accepted_slam) == 1
    # 0.304 m from exact DR passes the 0.50 m graph gate but fails dr_xy_gate.
    sm.add_node(4.5, Pose2D(4.5, 0.0, 0.0),
                wheel_pose=Pose2D(4.5, 0.0, 0.0), gyro_yaw_delta=0.0,
                slam_candidate=Pose2D(4.5, 0.304, 0.0))
    sm.optimize()
    assert sm.rejected_slam[-1].reason == "dr_xy_gate"
    assert len(sm.accepted_slam) == 1
    # A 10 m false closure is still rejected by the 0.50 m graph gate.
    sm.add_node(5.0, Pose2D(5.0, 0.0, 0.0),
                wheel_pose=Pose2D(5.0, 0.0, 0.0), gyro_yaw_delta=0.0,
                slam_candidate=Pose2D(5.0, 10.0, 0.0))
    sm.optimize()
    assert sm.rejected_slam[-1].reason == "xy_gate"
    assert len(sm.accepted_slam) == 1



def _drift_run(n=120, drift_fn=None, yaw_fn=None, dr_y_fn=None):
    cfg = PoseGraphConfig()
    sm = PlanarPoseGraphSmoother(cfg)
    true_poses = []
    for k in range(n):
        tx, ty = 0.5 * k, 0.0
        true_poses.append(Pose2D(tx, ty, 0.0))
        dr_y = dr_y_fn(k) if dr_y_fn else 0.0
        meas = Pose2D(tx, dr_y, 0.0)
        cand = None
        if drift_fn is not None and k >= 25:
            cand = Pose2D(tx, drift_fn(k), yaw_fn(k) if yaw_fn else 0.0)
        sm.add_node(float(k), meas, wheel_pose=meas, gyro_yaw_delta=0.0,
                    slam_candidate=cand)
        sm.optimize()
    errs = [
        math.hypot(sm.poses[k].x - true_poses[k].x, sm.poses[k].y - true_poses[k].y)
        for k in range(n)
    ]
    return sm, errs


def test_smooth_slam_drift_rejected_by_dr_guard_and_recovers_after_snapback():
    # TEST-0120 regression of TEST-0119 live diag16: raw cuVSLAM SLAM drifted
    # smoothly 0.5 m over 50 nodes (0.01 m/node, well under the 0.50 m graph
    # gate per node) and then snapped back to truth. The independent DR chain
    # is exact here, so the multi-node window guard must reject smooth drift
    # and accept the true pose again after the window clears.
    n = 130

    def drift(k):
        if k < 80:
            return 0.01 * (k - 25)
        if k < 95:
            return 0.55
        return 0.0

    sm, errs = _drift_run(n=n, drift_fn=drift)
    assert any("dr_window_xy_gate" in d.reason for d in sm.rejected_slam)
    assert max(errs) < 0.25
    # After the snap-back at k=95 the 20-node window clears by k=115 and the
    # true SLAM pose is accepted again (innovation <= 0.50 m graph gate).
    assert sm.accepted_slam[-1].node >= 110
    assert errs[-1] < 0.05


def test_dr_guard_accepts_accurate_slam_while_dr_drifts_slowly():
    # Accurate SLAM is accepted while the wheel/gyro/VO DR chain stays inside
    # the 0.25 m absolute envelope (0.3 m drift over 120 nodes -> accepted
    # through node 99, then rejected by dr_xy_gate) and keeps map error small.
    n = 120
    sm, errs = _drift_run(
        n=n,
        drift_fn=lambda k: 0.0,
        dr_y_fn=lambda k: 0.3 * (k / (n - 1)),
    )
    assert len(sm.accepted_slam) == 75
    assert sm.accepted_slam[-1].node == 99
    assert len(sm.rejected_slam) == 20
    assert all(r.reason == "dr_xy_gate" for r in sm.rejected_slam)
    assert errs[-1] < 0.2


def test_persistent_raw_slam_offset_rejected_by_dr_envelope():
    # TEST-0122 diag17b: raw SLAM corrupted during shared-node contention
    # settled at a persistent 0.30-0.43 m offset from DR; after the 20-node
    # window cleared, the old 0.55 m DR envelope accepted it and pulled graph
    # error to 0.40 m. With the tightened 0.25 m envelope the persistent
    # 0.35 m offset must be rejected and graph error stay near zero.
    n = 70

    def drift(k):
        return 0.0 if k < 30 else 0.35

    sm, errs = _drift_run(n=n, drift_fn=drift)
    assert [a.node for a in sm.accepted_slam] == [25, 26, 27, 28, 29]
    assert sm.rejected_slam
    assert all("dr_xy_gate" in r.reason for r in sm.rejected_slam)
    assert max(errs) < 0.02


def test_slam_yaw_warp_rejected_by_dr_guard_and_yaw_not_twisted():
    # Raw SLAM yaw offset 0.08 rad passes the 0.10 rad graph gate but is a
    # yaw warp relative to the accurate DR yaw -> dr_yaw_gate; the graph yaw
    # must remain governed by gyro (no yaw twist from translation anchors).
    n = 70

    def drift(k):
        return min(0.4, 0.01 * (k - 25))

    sm, errs = _drift_run(n=n, drift_fn=drift, yaw_fn=lambda k: 0.08)
    assert any(d.reason == "dr_yaw_gate" for d in sm.rejected_slam)
    assert max(abs(p.yaw) for p in sm.poses) < 1e-3
    assert max(errs) < 0.2


def test_dr_guard_metrics_are_recorded_and_config_validated():
    # Rejected diagnostics include the independent DR offset and window
    # mismatch so live logs distinguish graph-gate rejects from DR-guard
    # rejects; non-positive guard thresholds and tiny windows are rejected.
    for bad in (
        dict(slam_dr_xy_m=0.0),
        dict(slam_dr_yaw_rad=0.0),
        dict(slam_window_xy_m=0.0),
        dict(slam_window_yaw_rad=0.0),
        dict(slam_window_nodes=1),
    ):
        try:
            PoseGraphConfig(**bad)
        except ValueError:
            pass
        else:
            raise AssertionError(f"expected ValueError for {bad}")
    sm = PlanarPoseGraphSmoother(PoseGraphConfig())
    for k in range(3):
        p = Pose2D(0.5 * k, 0.0, 0.0)
        sm.add_node(float(k), p, wheel_pose=p, gyro_yaw_delta=0.0)
    sm.optimize()
    p = Pose2D(1.5, 0.0, 0.0)
    sm.add_node(3.0, p, wheel_pose=p, gyro_yaw_delta=0.0,
                slam_candidate=Pose2D(1.5, 0.9, 0.08))
    rec = sm.rejected_slam[-1]
    assert rec.reason == "xy_gate"
    assert rec.dr_innovation_xy > 0.85
    assert rec.dr_innovation_yaw > 0.07
