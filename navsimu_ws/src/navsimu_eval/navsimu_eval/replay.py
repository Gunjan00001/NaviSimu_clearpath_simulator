"""Pure offline helpers for replay diagnostics (no ROS imports)."""

from __future__ import annotations

import math
import os
import re
import signal
import subprocess

import numpy as np


def wrap_angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(float(a) - float(b)), math.cos(float(a) - float(b)))


def error_timeseries(poses, gts) -> np.ndarray:
    """Return rows [t_sim, est_x, est_y, gt_x, gt_y, error_m, yaw_error_rad].

    ``poses`` and ``gts`` are arrays with columns [t, x, y, z, yaw]. Ground
    truth is interpolated at estimate timestamps over the overlapping interval;
    returns an empty (0, 7) array when there are too few samples.
    """
    p = np.asarray(poses, dtype=np.float64)
    g = np.asarray(gts, dtype=np.float64)
    if p.ndim != 2 or g.ndim != 2 or len(p) < 2 or len(g) < 2 or p.shape[1] < 5 or g.shape[1] < 5:
        return np.zeros((0, 7), dtype=np.float64)
    order = np.argsort(g[:, 0], kind="stable")
    g = g[order]
    keep = np.concatenate(([True], np.diff(g[:, 0]) > 1e-9))
    g = g[keep]
    if len(g) < 2:
        return np.zeros((0, 7), dtype=np.float64)
    sel = (p[:, 0] >= g[0, 0]) & (p[:, 0] <= g[-1, 0])
    p = p[sel]
    if len(p) < 2:
        return np.zeros((0, 7), dtype=np.float64)
    gx = np.interp(p[:, 0], g[:, 0], g[:, 1])
    gy = np.interp(p[:, 0], g[:, 0], g[:, 2])
    gyaw = np.interp(p[:, 0], g[:, 0], g[:, 4])
    err = np.hypot(p[:, 1] - gx, p[:, 2] - gy)
    yaw_err = np.array([wrap_angle_diff(a, b) for a, b in zip(p[:, 4], gyaw)], dtype=np.float64)
    return np.column_stack([p[:, 0], p[:, 1], p[:, 2], gx, gy, err, yaw_err])


def _last_float(pattern: str, text: str):
    vals = re.findall(pattern, text)
    return float(vals[-1]) if vals else None


def _last_int(pattern: str, text: str):
    vals = re.findall(pattern, text)
    return int(vals[-1]) if vals else None


def parse_adapter_jump_summary(log_text: str) -> dict:
    """Parse cuVSLAM adapter and pose-graph diagnostic counters from its log."""
    text = str(log_text)
    vo = re.findall(r"vo_jumps=(\d+)", text)
    mp = re.findall(r"map_jumps=(\d+)", text)
    vmax = re.findall(r"max_vo_speed=([0-9.]+)", text)
    mmax = re.findall(r"max_map_speed=([0-9.]+)", text)
    pose_warn = len(re.findall(r"pose jump at t=", text))
    raw_warn = len(re.findall(r"raw SLAM map jump at t=", text))
    acc_logs = len(re.findall(r"pose graph SLAM observation accepted at t=", text))
    rej_logs = len(re.findall(r"pose graph SLAM observation rejected at t=", text))
    gate_rej = len(re.findall(r"pose graph SLAM observation rejected at t=.*reason=xy_gate", text))
    yaw_rej = len(re.findall(r"pose graph SLAM observation rejected at t=.*reason=yaw_gate", text))
    pending_limit = len(re.findall(r"pose graph SLAM observation rejected at t=.*reason=pending_limit", text))
    pending_timeout = len(re.findall(r"pose graph SLAM observation rejected at t=.*reason=pending_timeout", text))
    pg_untrusted = re.findall(r"pg_untrusted=(\d+)", text)
    return {
        "vo_jumps": int(vo[-1]) if vo else 0,
        "map_jumps": int(mp[-1]) if mp else 0,
        "max_vo_speed": float(vmax[-1]) if vmax else None,
        "max_map_speed": float(mmax[-1]) if mmax else None,
        "pose_jump_warnings": int(pose_warn),
        "raw_map_jumps": _last_int(r"raw_map_jumps=(\d+)", text),
        "raw_max_map_speed": _last_float(r"raw_max_map_speed=([0-9.]+)", text),
        "raw_map_jump_warnings": int(raw_warn),
        "wheel_rx": _last_int(r"wheel_rx=(\d+)", text),
        "wheel_invalid": _last_int(r"wheel_invalid=(\d+)", text),
        "wheel_late": _last_int(r"wheel_late=(\d+)", text),
        "pose_graph_nodes": _last_int(r"pg_nodes=(\d+)", text),
        "pose_graph_accepted_slam": _last_int(r"pg_acc=(\d+)", text),
        "pose_graph_rejected_slam": _last_int(r"pg_rej=(\d+)", text),
        "pose_graph_pending_xy": _last_float(r"pg_pending_xy=([0-9.]+)", text),
        "pose_graph_pending_yaw": _last_float(r"pg_pending_yaw=(-?[0-9.]+)", text),
        "pose_graph_opt_ms": _last_float(r"pg_opt_ms=([0-9.]+)", text),
        "pose_graph_iters": _last_int(r"pg_iters=(\d+)", text),
        "pose_graph_cost": _last_float(r"pg_cost=([0-9.]+)", text),
        "pose_graph_residual": _last_float(r"pg_resid=([0-9.]+)", text),
        "pose_graph_untrusted": bool(int(pg_untrusted[-1])) if pg_untrusted else False,
        "slam_observations_accepted_logged": int(acc_logs),
        "slam_observations_rejected_logged": int(rej_logs),
        "slam_gate_xy_rejected_logged": int(gate_rej),
        "slam_gate_yaw_rejected_logged": int(yaw_rej),
        "slam_pending_limit_rejected_logged": int(pending_limit),
        "slam_pending_timeout_rejected_logged": int(pending_timeout),
    }


def map_odom_timeseries(map_poses, vo_poses) -> np.ndarray:
    """Return rows [t, corr_x, corr_y, corr_yaw, step_xy, step_yaw].

    ``map_poses`` and ``vo_poses`` are rows [t, x, y, z, yaw] published by
    ``/navsimu/localization/slam_pose`` and ``/vo_pose`` with matching header
    stamps. ``corr = T_map_base @ inv(T_odom_base)`` is the published
    ``map -> odom`` correction; steps are consecutive translation/yaw changes
    in time order (the limiter is 0.15 m/s and 0.15 rad/s simulated).
    """
    p = np.asarray(map_poses, dtype=np.float64)
    v = np.asarray(vo_poses, dtype=np.float64)
    if p.ndim != 2 or v.ndim != 2 or len(p) < 2 or len(v) < 2 or p.shape[1] < 5 or v.shape[1] < 5:
        return np.zeros((0, 6), dtype=np.float64)
    p = p[np.argsort(p[:, 0], kind="stable")]
    v = v[np.argsort(v[:, 0], kind="stable")]
    keep = np.concatenate(([True], np.diff(p[:, 0]) > 1e-9))
    p = p[keep]
    keep_v = np.concatenate(([True], np.diff(v[:, 0]) > 1e-9))
    v = v[keep_v]
    # Exact/near-exact stamp association (fast two-pointer walk).
    j = 0
    rows = []
    for pm in p:
        while j < len(v) and v[j, 0] < pm[0] - 1e-6:
            j += 1
        if j >= len(v) or abs(v[j, 0] - pm[0]) > 1e-6:
            continue
        vo = v[j]
        cy, sy = math.cos(pm[4]), math.sin(pm[4])
        cx = math.cos(vo[4])
        sx = math.sin(vo[4])
        bx = -(cx * vo[1] + sx * vo[2])
        by = -(-sx * vo[1] + cx * vo[2])
        corr_x = pm[1] + cy * bx - sy * by
        corr_y = pm[2] + sy * bx + cy * by
        corr_yaw = wrap_angle_diff(pm[4], vo[4])
        rows.append([pm[0], corr_x, corr_y, corr_yaw, 0.0, 0.0])
    if not rows:
        return np.zeros((0, 6), dtype=np.float64)
    arr = np.asarray(rows, dtype=np.float64)
    for i in range(1, len(arr)):
        arr[i, 4] = math.hypot(arr[i, 1] - arr[i - 1, 1], arr[i, 2] - arr[i - 1, 2])
        arr[i, 5] = abs(wrap_angle_diff(arr[i, 3], arr[i - 1, 3]))
    return arr


def terminate_process_group(proc, sig, wait_s: float = 5.0) -> None:
    """Stop a subprocess started with start_new_session=True and all its children.

    ``ros2 run`` launches the actual node as a child; signalling only the CLI
    process leaves orphaned nodes running (observed in the replay matrix).
    Signalling the whole process group avoids that leak.
    """
    pid = getattr(proc, "pid", None)
    if pid is None:
        return
    try:
        os.killpg(pid, sig)
    except ProcessLookupError:
        pass
    except PermissionError:
        try:
            proc.send_signal(sig)
        except ProcessLookupError:
            pass
    try:
        proc.wait(timeout=wait_s)
    except subprocess.TimeoutExpired:
        pass
    # Always sweep any remaining group members, even if the leader exited.
    try:
        os.killpg(pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    except PermissionError:
        pass
    if proc.poll() is None:
        try:
            proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            pass


def merged_static_transforms(messages) -> list:
    """Flatten recorded /tf_static messages into one latched transform list.

    A depth-1 transient-local writer only retains the last sample; merging all
    static transforms into one message ensures late-joining adapters receive
    the full static tree (camera and IMU transforms included).
    """
    out = []
    for msg in messages or ():
        out.extend(list(getattr(msg, "transforms", []) or []))
    return out
