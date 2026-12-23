#!/usr/bin/env python3
"""Render final-map PNG and MP4 replay for one NaviSimu run directory.

Offline-only: reads run outputs (map.yaml/map.pgm, trajectory.csv, launch.log,
summary.json, report.json) and writes ``map.png`` and ``replay.mp4`` in the run
directory (and optionally ``--out-dir``). The robot stack never executes this.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
for p in (
    REPO_ROOT / "navsimu_ws" / "src" / "navsimu_eval",
    REPO_ROOT / "navsimu_ws" / "src" / "navsimu_explorer",
):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from navsimu_eval.metrics import load_occupancy_map  # noqa: E402

PALETTE = {
    "free": (246, 247, 249),
    "occupied": (28, 31, 38),
    "unknown": (158, 163, 171),
    "outside": (120, 124, 132),
}
PATH_COLOR = (0, 112, 192)
PATH_EDGE = (255, 255, 255)
GOAL_COLOR = (230, 132, 20)
START_COLOR = (20, 150, 70)
ROBOT_COLOR = (215, 35, 35)
TEXT_DARK = (24, 27, 34)
TEXT_MUTED = (85, 92, 104)
HEADER_BG = (250, 250, 251)


def _font(size: int, bold: bool = False):
    from PIL import ImageFont

    candidates = []
    if bold:
        candidates += [
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
            "/usr/share/fonts/dejavu/DejaVuSans-Bold.ttf",
            str(REPO_ROOT / ".pixi/envs/default/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"),
        ]
    candidates += [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/dejavu/DejaVuSans.ttf",
        str(REPO_ROOT / ".pixi/envs/default/share/fonts/truetype/dejavu/DejaVuSans.ttf"),
    ]
    for path in candidates:
        if os.path.isfile(path):
            try:
                return ImageFont.truetype(path, size)
            except Exception:  # noqa: BLE001
                continue
    return ImageFont.load_default()


def _read_trajectory(run_dir: Path) -> np.ndarray:
    path = run_dir / "trajectory.csv"
    if not path.is_file():
        raise FileNotFoundError(f"missing trajectory.csv in {run_dir}")
    rows = []
    with open(path, "r", encoding="utf-8", newline="") as fh:
        for rec in csv.DictReader(fh):
            try:
                rows.append(
                    (
                        float(rec["t_sim"]),
                        float(rec["x"]),
                        float(rec["y"]),
                        float(rec["yaw"]),
                    )
                )
            except (KeyError, TypeError, ValueError):
                continue
    if not rows:
        raise ValueError(f"trajectory.csv has no usable rows: {path}")
    arr = np.asarray(rows, dtype=np.float64)
    order = np.argsort(arr[:, 0], kind="stable")
    arr = arr[order]
    # keep strictly increasing timestamps for interpolation
    keep = np.concatenate(([True], np.diff(arr[:, 0]) > 1e-9))
    return arr[keep]


def _read_goals(run_dir: Path) -> list[tuple[float, float]]:
    goals: list[tuple[float, float]] = []
    log = run_dir / "launch.log"
    if not log.is_file():
        return goals
    pat = re.compile(
        r"(?:Sending (?:cleanup )?goal seq=\d+ at|Replacement goal seq=\d+ at)\s*"
        r"\(\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*\)"
    )
    try:
        with open(log, "r", encoding="utf-8", errors="replace") as fh:
            for line in fh:
                if "mission_node" not in line:
                    continue
                m = pat.search(line)
                if m:
                    goals.append((float(m.group(1)), float(m.group(2))))
    except OSError:
        pass
    return goals


def _read_json(run_dir: Path, name: str) -> dict:
    p = run_dir / name
    if not p.is_file():
        return {}
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return {}


def _sample_map_rgb(final_map, bounds, width_px: int, height_px: int) -> np.ndarray:
    x_min, y_min, x_max, y_max = bounds
    xs = x_min + (np.arange(width_px, dtype=np.float64) + 0.5) * (x_max - x_min) / width_px
    ys = y_max - (np.arange(height_px, dtype=np.float64) + 0.5) * (y_max - y_min) / height_px
    xx, yy = np.meshgrid(xs, ys)
    fc = np.floor((xx - final_map.origin_xy[0]) / final_map.resolution_m).astype(np.int64)
    fr = np.floor((yy - final_map.origin_xy[1]) / final_map.resolution_m).astype(np.int64)
    fh, fw = final_map.data.shape
    inside = (fr >= 0) & (fr < fh) & (fc >= 0) & (fc < fw)
    vals = np.full((height_px, width_px), -2, dtype=np.int8)
    vals[inside] = final_map.data[fr[inside], fc[inside]]
    rgb = np.empty((height_px, width_px, 3), dtype=np.uint8)
    rgb[vals == 0] = PALETTE["free"]
    rgb[vals == 100] = PALETTE["occupied"]
    rgb[vals == -1] = PALETTE["unknown"]
    rgb[vals == -2] = PALETTE["outside"]
    return rgb


def _world_to_px(wx: float, wy: float, bounds, margin_x: int, margin_y: int, w_px: int, h_px: int):
    x_min, y_min, x_max, y_max = bounds
    px = margin_x + (wx - x_min) / (x_max - x_min) * w_px
    py = margin_y + (y_max - wy) / (y_max - y_min) * h_px
    return px, py


def _draw_robot(draw, px: float, py: float, yaw: float, ppm: float, scale: float = 1.0) -> None:
    # yaw is world CCW; image y is down so sin is negated
    length = max(9.0, 0.75 * ppm * scale)
    width = max(6.0, 0.48 * ppm * scale)
    c, s = math.cos(yaw), -math.sin(yaw)
    tip = (px + c * length * 0.62, py + s * length * 0.62)
    back = (px - c * length * 0.38, py - s * length * 0.38)
    left = (back[0] - s * width * 0.5, back[1] + c * width * 0.5)
    right = (back[0] + s * width * 0.5, back[1] - c * width * 0.5)
    draw.polygon([tip, left, right, back], fill=ROBOT_COLOR, outline=(255, 255, 255))


def _stats_lines(run_dir: Path) -> tuple[str, str, str]:
    summary = _read_json(run_dir, "summary.json")
    report = _read_json(run_dir, "report.json")
    metrics = report.get("metrics", {}) if isinstance(report.get("report", report), dict) else {}
    if "metrics" not in report and isinstance(report.get("report"), dict):
        metrics = report["report"].get("metrics", {})
    state = summary.get("terminal_state", "UNKNOWN")
    cov = metrics.get("coverage")
    ate = metrics.get("ate_rmse_m")
    coll = metrics.get("collisions")
    duration = summary.get("sim_duration_s")
    path_len = summary.get("path_length_m")
    seed = summary.get("seed", run_dir.name)
    m = re.search(r"seed(\d+)", run_dir.name)
    if m:
        seed = f"seed {m.group(1)}"
    title = f"NaviSimu {seed} — {state}"
    line1 = []
    if cov is not None:
        line1.append(f"coverage {100.0 * float(cov):.2f}%")
    if ate is not None:
        line1.append(f"ATE RMSE {float(ate):.3f} m")
    if coll is not None:
        line1.append(f"collisions {int(coll)}")
    line1.append(f"sim {float(duration):.1f} s" if duration is not None else "sim n/a")
    line1.append(f"path {float(path_len):.1f} m" if path_len is not None else "path n/a")
    line2 = []
    maps = summary.get("maps_saved")
    if isinstance(maps, dict):
        line2.append(f"occupancy map: {'saved' if maps.get('occupancy') else 'missing'}")
        line2.append(f"cuVSLAM map: {'saved' if maps.get('cuvslam') else 'missing'}")
    loss = summary.get("tracking_losses")
    if loss is not None:
        line2.append(f"tracking losses {int(loss)}")
    passed = report.get("passed")
    if passed is not None:
        line2.append("gates PASS" if passed else "gates FAIL")
    return title, "   ".join(line1), "   ".join(line2)


def render_map_png(run_dir: Path, out_path: Path, bounds, final_map, traj, goals) -> None:
    from PIL import Image, ImageDraw

    x_min, y_min, x_max, y_max = bounds
    ppm = 24.0
    w_px = int(round((x_max - x_min) * ppm))
    h_px = int(round((y_max - y_min) * ppm))
    margin_x = 36
    top_h = 92
    bottom_h = 64
    canvas_w = w_px + 2 * margin_x
    canvas_h = h_px + top_h + bottom_h
    canvas = Image.new("RGB", (canvas_w, canvas_h), HEADER_BG)
    map_rgb = _sample_map_rgb(final_map, bounds, w_px, h_px)
    canvas.paste(Image.fromarray(map_rgb, "RGB"), (margin_x, top_h))
    draw = ImageDraw.Draw(canvas)

    # subtle 5m grid
    for gx in np.arange(math.ceil(x_min / 5.0) * 5.0, x_max + 1e-6, 5.0):
        px, _ = _world_to_px(float(gx), 0.0, bounds, margin_x, top_h, w_px, h_px)
        draw.line([(px, top_h), (px, top_h + h_px)], fill=(214, 218, 225), width=1)
    for gy in np.arange(math.ceil(y_min / 5.0) * 5.0, y_max + 1e-6, 5.0):
        _, py = _world_to_px(0.0, float(gy), bounds, margin_x, top_h, w_px, h_px)
        draw.line([(margin_x, py), (margin_x + w_px, py)], fill=(214, 218, 225), width=1)

    # goals
    for gx, gy in goals:
        px, py = _world_to_px(gx, gy, bounds, margin_x, top_h, w_px, h_px)
        if margin_x <= px <= margin_x + w_px and top_h <= py <= top_h + h_px:
            r = 5
            draw.ellipse((px - r, py - r, px + r, py + r), outline=GOAL_COLOR, width=2)

    # trajectory
    pts = []
    for _, x, y, _ in traj:
        px, py = _world_to_px(float(x), float(y), bounds, margin_x, top_h, w_px, h_px)
        pts.append((px, py))
    if len(pts) >= 2:
        draw.line(pts, fill=PATH_EDGE, width=6, joint="curve")
        draw.line(pts, fill=PATH_COLOR, width=3, joint="curve")

    # start and final robot
    sx, sy = pts[0]
    draw.ellipse((sx - 6, sy - 6, sx + 6, sy + 6), fill=START_COLOR, outline=(255, 255, 255), width=2)
    fx, fy = pts[-1]
    _draw_robot(draw, fx, fy, float(traj[-1, 3]), ppm, scale=1.25)

    title, line1, line2 = _stats_lines(run_dir)
    f_title = _font(20, bold=True)
    f_line = _font(14)
    f_small = _font(12)
    draw.text((margin_x, 12), title, fill=TEXT_DARK, font=f_title)
    draw.text((margin_x, 41), line1, fill=TEXT_DARK, font=f_line)
    draw.text((margin_x, 64), line2, fill=TEXT_MUTED, font=f_line)
    # legend at bottom
    ly = top_h + h_px + 20
    draw.ellipse((margin_x, ly - 5, margin_x + 10, ly + 5), fill=START_COLOR)
    draw.text((margin_x + 16, ly - 7), "start", fill=TEXT_MUTED, font=f_small)
    draw.line([(margin_x + 78, ly), (margin_x + 108, ly)], fill=PATH_COLOR, width=3)
    draw.text((margin_x + 114, ly - 7), "trajectory", fill=TEXT_MUTED, font=f_small)
    draw.ellipse((margin_x + 200, ly - 5, margin_x + 210, ly + 5), outline=GOAL_COLOR, width=2)
    draw.text((margin_x + 216, ly - 7), "goal viewpoints", fill=TEXT_MUTED, font=f_small)
    draw.polygon(
        [(margin_x + 348, ly), (margin_x + 336, ly - 6), (margin_x + 342, ly + 5)],
        fill=ROBOT_COLOR,
    )
    draw.text((margin_x + 354, ly - 7), "final robot pose", fill=TEXT_MUTED, font=f_small)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_path, format="PNG", optimize=True)


def render_replay_mp4(
    run_dir: Path,
    out_path: Path,
    bounds,
    final_map,
    traj,
    goals,
    *,
    fps: int = 10,
    target_seconds: int = 40,
    max_width: int = 720,
    ffmpeg: str | None = None,
) -> None:
    from PIL import Image, ImageDraw

    ffmpeg_bin = ffmpeg or shutil.which("ffmpeg") or str(REPO_ROOT / ".pixi/envs/default/bin/ffmpeg")
    if not os.path.isfile(ffmpeg_bin):
        raise RuntimeError("ffmpeg not found (needed for replay.mp4)")
    x_min, y_min, x_max, y_max = bounds
    ppm = 20.0
    w_px = int(round((x_max - x_min) * ppm))
    h_px = int(round((y_max - y_min) * ppm))
    margin_x = 36
    top_h = 64
    bottom_h = 32
    canvas_w = w_px + 2 * margin_x
    canvas_h = h_px + top_h + bottom_h
    # H.264 yuv420p requires even dimensions
    if canvas_w % 2:
        canvas_w += 1
    if canvas_h % 2:
        canvas_h += 1
    map_rgb = _sample_map_rgb(final_map, bounds, w_px, h_px)
    base = Image.new("RGB", (canvas_w, canvas_h), HEADER_BG)
    base.paste(Image.fromarray(map_rgb, "RGB"), (margin_x, top_h))
    draw0 = ImageDraw.Draw(base)
    for gx, gy in goals:
        px, py = _world_to_px(gx, gy, bounds, margin_x, top_h, w_px, h_px)
        if margin_x <= px <= margin_x + w_px and top_h <= py <= top_h + h_px:
            draw0.ellipse((px - 4, py - 4, px + 4, py + 4), outline=GOAL_COLOR, width=1)

    pts_all = [
        _world_to_px(float(x), float(y), bounds, margin_x, top_h, w_px, h_px)
        for _, x, y, _ in traj
    ]
    times = traj[:, 0]
    duration = float(times[-1] - times[0]) if len(times) > 1 else 1.0
    n_frames = int(min(max(1, round(fps * target_seconds)), max(1, round(duration / 0.25))))
    if n_frames < 2:
        n_frames = 2

    title, line1, _ = _stats_lines(run_dir)
    f_title = _font(17, bold=True)
    f_line = _font(12)
    f_small = _font(11)
    cmd = [
        ffmpeg_bin,
        "-y",
        "-loglevel",
        "error",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{canvas_w}x{canvas_h}",
        "-r",
        str(fps),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-preset",
        "medium",
        "-crf",
        "23",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out_path),
    ]
    out_path.parent.mkdir(parents=True, exist_ok=True)
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    assert proc.stdin is not None
    try:
        for j in range(n_frames):
            frac = float(j) / float(n_frames - 1)
            t = float(times[0] + frac * duration)
            x = float(np.interp(t, times, traj[:, 1]))
            y = float(np.interp(t, times, traj[:, 2]))
            # interpolate yaw as vector to avoid wrap artifacts
            yaw = float(np.interp(t, times, np.unwrap(traj[:, 3])))
            idx = int(np.searchsorted(times, t, side="right"))
            idx = max(1, min(idx, len(pts_all)))
            frame = base.copy()
            dd = ImageDraw.Draw(frame)
            pts = pts_all[:idx]
            if len(pts) >= 2:
                dd.line(pts, fill=PATH_EDGE, width=5, joint="curve")
                dd.line(pts, fill=PATH_COLOR, width=2, joint="curve")
            sx, sy = pts_all[0]
            dd.ellipse((sx - 5, sy - 5, sx + 5, sy + 5), fill=START_COLOR, outline=(255, 255, 255), width=1)
            px, py = _world_to_px(x, y, bounds, margin_x, top_h, w_px, h_px)
            _draw_robot(dd, px, py, yaw, ppm, scale=1.15)
            # path length up to t
            m = times <= t
            path_m = float(np.hypot(np.diff(traj[m, 1]), np.diff(traj[m, 2])).sum()) if m.sum() > 1 else 0.0
            dd.text((margin_x, 8), title, fill=TEXT_DARK, font=f_title)
            hud = f"t = {t - times[0]:7.1f} s    path = {path_m:6.1f} m"
            dd.text((margin_x, 33), hud, fill=PATH_COLOR, font=f_line)
            dd.text((margin_x + w_px - 10, 12), line1, fill=TEXT_MUTED, font=f_small, anchor="ra")
            dd.text((margin_x, top_h + h_px + 9), "blue = driven trajectory   green = start   orange = goal viewpoints   red = robot (heading)", fill=TEXT_MUTED, font=f_small)
            proc.stdin.write(frame.tobytes())
    finally:
        if proc.stdin:
            proc.stdin.close()
        rc = proc.wait()
    if rc != 0:
        raise RuntimeError(f"ffmpeg failed with exit code {rc}")


def render_run(run_dir: Path, out_dir: Path | None = None, *, no_video: bool = False,
               fps: int = 10, target_seconds: int = 40, reference: Path | None = None,
               ffmpeg: str | None = None) -> dict[str, str]:
    run_dir = run_dir.resolve()
    out_dir = (out_dir or run_dir).resolve()
    ref_path = reference or (REPO_ROOT / "navsimu_ws/src/navsimu_eval/reference/warehouse.yaml")
    ref = load_occupancy_map(str(ref_path))
    h, w = ref.data.shape
    bounds = (
        float(ref.origin_xy[0]),
        float(ref.origin_xy[1]),
        float(ref.origin_xy[0] + w * ref.resolution_m),
        float(ref.origin_xy[1] + h * ref.resolution_m),
    )
    final_map = load_occupancy_map(str(run_dir / "map.yaml"))
    traj = _read_trajectory(run_dir)
    goals = _read_goals(run_dir)
    map_png = out_dir / "map.png"
    render_map_png(run_dir, map_png, bounds, final_map, traj, goals)
    outputs = {"map_png": str(map_png)}
    if not no_video:
        replay = out_dir / "replay.mp4"
        render_replay_mp4(
            run_dir, replay, bounds, final_map, traj, goals,
            fps=fps, target_seconds=target_seconds, ffmpeg=ffmpeg,
        )
        outputs["replay_mp4"] = str(replay)
    return outputs


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run_dir", help="Run directory containing map.yaml, trajectory.csv, launch.log")
    ap.add_argument("--out-dir", default=None, help="Output directory (default: run_dir)")
    ap.add_argument("--reference", default=None, help="Reference map yaml for display bounds")
    ap.add_argument("--no-video", action="store_true", help="Only render map.png")
    ap.add_argument("--fps", type=int, default=10)
    ap.add_argument("--target-seconds", type=int, default=40)
    ap.add_argument("--ffmpeg", default=None)
    args = ap.parse_args(argv)
    out = render_run(
        Path(args.run_dir),
        Path(args.out_dir) if args.out_dir else None,
        no_video=args.no_video,
        fps=args.fps,
        target_seconds=args.target_seconds,
        reference=Path(args.reference) if args.reference else None,
        ffmpeg=args.ffmpeg,
    )
    for key, path in out.items():
        size = os.path.getsize(path)
        print(f"{key}: {path} ({size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
