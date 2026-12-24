"""Pure offline helpers for replay diagnostics (no ROS imports)."""

from __future__ import annotations

import math
import re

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


def parse_adapter_jump_summary(log_text: str) -> dict:
    """Parse cuVSLAM adapter diagnostic counters from its text log."""
    text = str(log_text)
    vo = re.findall(r"vo_jumps=(\d+)", text)
    mp = re.findall(r"map_jumps=(\d+)", text)
    vmax = re.findall(r"max_vo_speed=([0-9.]+)", text)
    mmax = re.findall(r"max_map_speed=([0-9.]+)", text)
    pose_warn = len(re.findall(r"pose jump at t=", text))
    return {
        "vo_jumps": int(vo[-1]) if vo else 0,
        "map_jumps": int(mp[-1]) if mp else 0,
        "max_vo_speed": float(vmax[-1]) if vmax else None,
        "max_map_speed": float(mmax[-1]) if mmax else None,
        "pose_jump_warnings": int(pose_warn),
    }
