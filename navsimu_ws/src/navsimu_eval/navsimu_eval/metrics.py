"""Offline evaluation metrics and run gates (no ROS imports)."""

from __future__ import annotations

import csv
import json
import math
import os
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

from navsimu_explorer.map_io import read_occupancy_yaml
from navsimu_explorer.mapper_core import FREE, OCCUPIED, UNKNOWN


@dataclass
class OccupancyMap:
    data: np.ndarray
    resolution_m: float
    origin_xy: tuple[float, float]

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        col = math.floor((x - self.origin_xy[0]) / self.resolution_m)
        row = math.floor((y - self.origin_xy[1]) / self.resolution_m)
        return row, col

    def cell_to_world(self, row: int, col: int) -> tuple[float, float]:
        return (
            self.origin_xy[0] + (col + 0.5) * self.resolution_m,
            self.origin_xy[1] + (row + 0.5) * self.resolution_m,
        )


def load_occupancy_map(yaml_path: str) -> OccupancyMap:
    data, resolution, origin = read_occupancy_yaml(yaml_path)
    return OccupancyMap(data=data.astype(np.int8), resolution_m=resolution, origin_xy=origin)


def _wrap(angle: float) -> float:
    wrapped = math.atan2(math.sin(angle), math.cos(angle))
    return wrapped


def world_to_start_frame(
    x: float, y: float, yaw: float, spawn_x: float, spawn_y: float, spawn_yaw: float
) -> tuple[float, float, float]:
    """Express a world-frame pose in the robot's start frame (start = origin, yaw 0)."""
    dx = float(x) - float(spawn_x)
    dy = float(y) - float(spawn_y)
    c = math.cos(-float(spawn_yaw))
    s = math.sin(-float(spawn_yaw))
    return (c * dx - s * dy, s * dx + c * dy, _wrap(float(yaw) - float(spawn_yaw)))


def _disk(radius_cells: int) -> np.ndarray:
    r = int(radius_cells)
    y, x = np.ogrid[-r : r + 1, -r : r + 1]
    return (x * x + y * y) <= r * r


def reachable_free_mask(ref: OccupancyMap, start_xy: tuple[float, float], robot_radius_m: float) -> np.ndarray:
    """Free reference cells reachable by the robot footprint from ``start_xy``.

    Free cells are eroded by the robot radius, then only the 8-connected
    component containing the start cell is kept. Raises ValueError when the
    start cell is not inside the eroded free space.
    """
    data = np.asarray(ref.data)
    radius_cells = max(0, int(math.ceil(float(robot_radius_m) / ref.resolution_m)))
    free = data == FREE
    eroded = ndimage.binary_erosion(free, structure=_disk(radius_cells), border_value=0) if radius_cells else free
    sr, sc = ref.world_to_cell(start_xy[0], start_xy[1])
    h, w = eroded.shape
    if not (0 <= sr < h and 0 <= sc < w) or not bool(eroded[sr, sc]):
        raise ValueError(
            f"start cell ({start_xy[0]:.3f}, {start_xy[1]:.3f}) is not free with {robot_radius_m:.3f} m clearance"
        )
    labels, _ = ndimage.label(eroded, structure=np.ones((3, 3), dtype=np.int32))
    return labels == labels[sr, sc]


def coverage_fraction(final: OccupancyMap, reference: OccupancyMap, mask: np.ndarray) -> float:
    """Fraction of reachable reference cells that are FREE in the final map."""
    mask = np.asarray(mask, dtype=bool)
    rows, cols = np.where(mask)
    total = int(rows.size)
    if total == 0:
        return 0.0
    wx = reference.origin_xy[0] + (cols + 0.5) * reference.resolution_m
    wy = reference.origin_xy[1] + (rows + 0.5) * reference.resolution_m
    fc = np.floor((wx - final.origin_xy[0]) / final.resolution_m).astype(np.int64)
    fr = np.floor((wy - final.origin_xy[1]) / final.resolution_m).astype(np.int64)
    fh, fw = final.data.shape
    inside = (fr >= 0) & (fr < fh) & (fc >= 0) & (fc < fw)
    covered = np.zeros(total, dtype=bool)
    if np.any(inside):
        covered[inside] = final.data[fr[inside], fc[inside]] == FREE
    return float(np.count_nonzero(covered) / total)


def _sample_final_at_reference(final: OccupancyMap, reference: OccupancyMap) -> np.ndarray:
    """Return final-map values sampled at every reference cell centre."""
    h, w = reference.data.shape
    xs = reference.origin_xy[0] + (np.arange(w, dtype=np.float64) + 0.5) * reference.resolution_m
    ys = reference.origin_xy[1] + (np.arange(h, dtype=np.float64) + 0.5) * reference.resolution_m
    xx, yy = np.meshgrid(xs, ys)
    fc = np.floor((xx - final.origin_xy[0]) / final.resolution_m).astype(np.int64)
    fr = np.floor((yy - final.origin_xy[1]) / final.resolution_m).astype(np.int64)
    fh, fw = final.data.shape
    inside = (fr >= 0) & (fr < fh) & (fc >= 0) & (fc < fw)
    out = np.full((h, w), UNKNOWN, dtype=np.int8)
    out[inside] = final.data[fr[inside], fc[inside]]
    return out


def missed_reachable_components(
    final: OccupancyMap, reference: OccupancyMap, mask: np.ndarray
) -> list[dict]:
    """Return 8-connected components of reachable reference cells not FREE in final.

    Each component is a dict with ``area_m2``, ``cells``, ``bbox``
    (``x_min/x_max/y_min/y_max`` world metres) and ``centroid_xy``. Components
    are sorted by descending area (ties by bbox/cell ordering deterministically).
    """
    mask = np.asarray(mask, dtype=bool)
    if mask.shape != reference.data.shape:
        raise ValueError("mask must match reference map shape")
    sampled_final = _sample_final_at_reference(final, reference)
    missed = mask & (sampled_final != FREE)
    labels, count = ndimage.label(missed, structure=np.ones((3, 3), dtype=np.int32))
    out: list[dict] = []
    res = reference.resolution_m
    ox, oy = reference.origin_xy
    for label in range(1, int(count) + 1):
        rows, cols = np.where(labels == label)
        if rows.size == 0:
            continue
        xs = ox + (cols.astype(np.float64) + 0.5) * res
        ys = oy + (rows.astype(np.float64) + 0.5) * res
        # cell extents rather than centres for a geometric bounding box
        out.append(
            {
                "area_m2": float(rows.size * res * res),
                "cells": int(rows.size),
                "bbox": {
                    "x_min": float(ox + cols.min() * res),
                    "x_max": float(ox + (cols.max() + 1) * res),
                    "y_min": float(oy + rows.min() * res),
                    "y_max": float(oy + (rows.max() + 1) * res),
                },
                "centroid_xy": [float(np.mean(xs)), float(np.mean(ys))],
            }
        )
    out.sort(
        key=lambda c: (
            -c["area_m2"],
            c["bbox"]["y_min"],
            c["bbox"]["x_min"],
            c["cells"],
        )
    )
    return out


def map_scores(final: OccupancyMap, reference: OccupancyMap) -> dict[str, float]:
    """Occupied-cell precision/recall/F1/IoU over the reference map extent."""
    ref_occ = reference.data == OCCUPIED
    fin_occ = _sample_final_at_reference(final, reference) == OCCUPIED
    tp = int(np.count_nonzero(ref_occ & fin_occ))
    fp = int(np.count_nonzero((~ref_occ) & fin_occ))
    fn = int(np.count_nonzero(ref_occ & (~fin_occ)))

    def ratio(num: int, den: int) -> float:
        return float(num / den) if den > 0 else 0.0

    precision = ratio(tp, tp + fp)
    recall = ratio(tp, tp + fn)
    f1 = ratio(2 * precision * recall, precision + recall)
    iou = ratio(tp, tp + fp + fn)
    return {
        "occupied_precision": precision,
        "occupied_recall": recall,
        "occupied_f1": f1,
        "occupied_iou": iou,
        "true_positives": tp,
        "false_positives": fp,
        "false_negatives": fn,
    }


def ate_rmse(
    gt_times: np.ndarray, gt_xy: np.ndarray, est_times: np.ndarray, est_xy: np.ndarray
) -> float:
    """Absolute trajectory error RMSE (metres) after linear time interpolation."""
    gt_t = np.asarray(gt_times, dtype=np.float64).reshape(-1)
    gt_p = np.asarray(gt_xy, dtype=np.float64).reshape(-1, 2)
    est_t = np.asarray(est_times, dtype=np.float64).reshape(-1)
    est_p = np.asarray(est_xy, dtype=np.float64).reshape(-1, 2)
    if not (gt_t.size == gt_p.shape[0] and est_t.size == est_p.shape[0]):
        raise ValueError("time and position arrays have different lengths")
    gt_ok = np.isfinite(gt_t) & np.all(np.isfinite(gt_p), axis=1)
    est_ok = np.isfinite(est_t) & np.all(np.isfinite(est_p), axis=1)
    gt_t, gt_p = gt_t[gt_ok], gt_p[gt_ok]
    est_t, est_p = est_t[est_ok], est_p[est_ok]
    if gt_t.size < 2 or est_t.size < 2:
        raise ValueError("need at least two finite samples for each trajectory")
    gt_order = np.argsort(gt_t)
    est_order = np.argsort(est_t)
    gt_t, gt_p = gt_t[gt_order], gt_p[gt_order]
    est_t, est_p = est_t[est_order], est_p[est_order]
    # Interpolate requires strictly increasing x; drop duplicate timestamps keeping the last.
    est_keep = np.concatenate(([True], np.diff(est_t) > 1e-12))
    est_t, est_p = est_t[est_keep], est_p[est_keep]
    gt_keep = np.concatenate(([True], np.diff(gt_t) > 1e-12))
    gt_t, gt_p = gt_t[gt_keep], gt_p[gt_keep]
    if gt_t.size < 2 or est_t.size < 2:
        raise ValueError("need at least two distinct timestamps for each trajectory")
    overlap = (gt_t >= est_t[0] - 1e-12) & (gt_t <= est_t[-1] + 1e-12)
    if int(np.count_nonzero(overlap)) < 2:
        raise ValueError("trajectories do not overlap in time")
    gt_t = gt_t[overlap]
    gt_p = gt_p[overlap]
    ex = np.interp(gt_t, est_t, est_p[:, 0])
    ey = np.interp(gt_t, est_t, est_p[:, 1])
    err2 = (ex - gt_p[:, 0]) ** 2 + (ey - gt_p[:, 1]) ** 2
    return float(np.sqrt(np.mean(err2)))


def _gate(
    name: str,
    passed: bool,
    value=None,
    threshold=None,
    detail: str = "",
    error: str | None = None,
) -> dict:
    out = {"name": name, "passed": bool(passed), "value": value, "threshold": threshold}
    if detail:
        out["detail"] = detail
    if error:
        out["error"] = error
    return out


def _read_numeric_csv(path: str, allow_empty_rows: bool = False) -> tuple[list[str], list[list[float]]]:
    with open(path, "r", encoding="utf-8", newline="") as fh:
        reader = csv.reader(fh)
        rows = [row for row in reader if row and any(cell.strip() for cell in row)]
    if not rows:
        raise ValueError(f"{os.path.basename(path)} is empty")
    header = [h.strip() for h in rows[0]]
    data: list[list[float]] = []
    for line_no, row in enumerate(rows[1:], start=2):
        if len(row) != len(header):
            raise ValueError(f"{os.path.basename(path)} line {line_no}: wrong column count")
        try:
            data.append([float(cell) for cell in row])
        except ValueError as exc:
            raise ValueError(f"{os.path.basename(path)} line {line_no}: non-numeric value") from exc
    if not data and not allow_empty_rows:
        raise ValueError(f"{os.path.basename(path)} has no data rows")
    return header, data


def _load_pose_trajectory(path: str, required: tuple[str, ...]) -> tuple[np.ndarray, np.ndarray]:
    header, rows = _read_numeric_csv(path)
    for col in required:
        if col not in header:
            raise ValueError(f"{os.path.basename(path)} missing column {col!r}")
    if not rows:
        raise ValueError(f"{os.path.basename(path)} has no data rows")
    arr = np.asarray(rows, dtype=np.float64)
    idx = {name: header.index(name) for name in required}
    return arr[:, idx["t_sim"]], arr[:, [idx["x"], idx["y"]]]


def evaluate_run(
    run_dir: str,
    reference_yaml: str,
    robot_radius_m: float,
    min_coverage: float = 0.95,
    max_ate_rmse_m: float = 0.25,
) -> dict:
    """Evaluate one run directory against reference truth. Never raises for missing run files."""
    reference: OccupancyMap | None = None
    reference_error: str | None = None
    try:
        reference = load_occupancy_map(reference_yaml)
    except Exception as exc:  # noqa: BLE001
        reference_error = f"{type(exc).__name__}: {exc}"
    run_dir = os.path.abspath(run_dir)

    summary = None
    summary_error = None
    try:
        with open(os.path.join(run_dir, "summary.json"), "r", encoding="utf-8") as fh:
            summary = json.load(fh)
        if not isinstance(summary, dict):
            raise ValueError("summary.json is not an object")
    except Exception as exc:  # noqa: BLE001 - evaluator turns missing data into failed gates
        summary = None
        summary_error = f"{type(exc).__name__}: {exc}"

    # termination
    if summary is None:
        termination = _gate("termination", False, value=None, threshold="FINISHED",
                            error=f"summary.json unavailable ({summary_error})")
    else:
        state = summary.get("terminal_state")
        termination = _gate("termination", state == "FINISHED", value=state, threshold="FINISHED",
                            detail=f"exit_reason={summary.get('exit_reason')}")

    # maps saved / loadable
    final_map: OccupancyMap | None = None
    final_map_error: str | None = None
    map_errors: list[str] = []
    try:
        final_map = load_occupancy_map(os.path.join(run_dir, "map.yaml"))
    except Exception as exc:  # noqa: BLE001
        final_map_error = f"{type(exc).__name__}: {exc}"
        map_errors.append("occupancy map: " + final_map_error)
    cdir = os.path.join(run_dir, "cuvslam_map")
    cuvslam_ok = os.path.isdir(cdir) and any(
        os.path.isfile(os.path.join(root, name)) and os.path.getsize(os.path.join(root, name)) > 0
        for root, _, files in os.walk(cdir)
        for name in files
    )
    if not cuvslam_ok:
        map_errors.append("cuvslam_map: missing, empty, or contains only empty files")
    if summary is None:
        map_errors.append("summary.json unavailable")
    else:
        saved = summary.get("maps_saved")
        if not (isinstance(saved, dict) and saved.get("occupancy") is True and saved.get("cuvslam") is True):
            map_errors.append("summary.json maps_saved does not report both maps saved")
    maps_saved = _gate(
        "maps_saved",
        len(map_errors) == 0,
        value={"occupancy": final_map is not None, "cuvslam": cuvslam_ok},
        threshold="both loadable",
        detail="; ".join(map_errors),
    )

    # collisions: the recorder creates collisions.csv with its header at startup
    # and appends one row per contacts message. A header-only file therefore
    # means the recorder ran and no contact occurred (sum = 0). A missing or
    # malformed file fails the gate (docs/plan.md Task 7 Step 2/6).
    collisions_count = None
    collisions_error = None
    try:
        header, rows = _read_numeric_csv(
            os.path.join(run_dir, "collisions.csv"), allow_empty_rows=True
        )
        if "n_contacts" not in header or "t_sim" not in header:
            raise ValueError("collisions.csv needs t_sim and n_contacts columns")
        col = header.index("n_contacts")
        values = [row[col] for row in rows]
        if any((not math.isfinite(v)) or v < 0 or abs(v - round(v)) > 1e-9 for v in values):
            raise ValueError("collisions.csv n_contacts must be non-negative integers")
        collisions_count = int(sum(round(v) for v in values)) if values else 0
    except Exception as exc:  # noqa: BLE001
        collisions_error = f"{type(exc).__name__}: {exc}"
    collisions = _gate(
        "collisions",
        collisions_count == 0,
        value=collisions_count,
        threshold=0,
        error=None if collisions_error is None else f"collisions.csv unavailable ({collisions_error})",
    )

    # coverage
    coverage_value = None
    coverage_error = None
    mask = None
    try:
        if reference is None:
            raise ValueError(f"reference map unavailable ({reference_error})")
        mask = reachable_free_mask(reference, (0.0, 0.0), robot_radius_m)
        if final_map is None:
            raise ValueError(f"final occupancy map unavailable ({final_map_error})")
        coverage_value = coverage_fraction(final_map, reference, mask)
    except Exception as exc:  # noqa: BLE001
        coverage_error = f"{type(exc).__name__}: {exc}"
    coverage = _gate(
        "coverage",
        coverage_value is not None and coverage_value + 1e-12 >= float(min_coverage),
        value=None if coverage_value is None else round(coverage_value, 6),
        threshold=float(min_coverage),
        error=coverage_error,
    )

    # localization
    ate_value = None
    ate_error = None
    try:
        gt_t, gt_xy = _load_pose_trajectory(os.path.join(run_dir, "ground_truth.csv"), ("t_sim", "x", "y"))
        est_t, est_xy = _load_pose_trajectory(os.path.join(run_dir, "trajectory.csv"), ("t_sim", "x", "y"))
        ate_value = ate_rmse(gt_t, gt_xy, est_t, est_xy)
    except Exception as exc:  # noqa: BLE001
        ate_error = f"{type(exc).__name__}: {exc}"
    localization = _gate(
        "localization",
        ate_value is not None and ate_value <= float(max_ate_rmse_m) + 1e-12,
        value=None if ate_value is None else round(ate_value, 6),
        threshold=float(max_ate_rmse_m),
        error=ate_error,
    )

    gates = [termination, maps_saved, collisions, coverage, localization]
    metrics: dict = {
        "coverage": None if coverage_value is None else round(coverage_value, 6),
        "ate_rmse_m": None if ate_value is None else round(ate_value, 6),
        "collisions": collisions_count,
        "reachable_free_cells": None if mask is None else int(np.count_nonzero(mask)),
        "terminal_state": None if summary is None else summary.get("terminal_state"),
    }
    if final_map is not None and reference is not None:
        scores = map_scores(final_map, reference)
        metrics.update({k: (round(v, 6) if isinstance(v, float) else v) for k, v in scores.items()})
    return {"passed": all(g["passed"] for g in gates), "gates": gates, "metrics": metrics}
