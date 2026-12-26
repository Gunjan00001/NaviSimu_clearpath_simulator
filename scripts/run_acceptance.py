#!/usr/bin/env python3
"""Run full warehouse acceptance seeds, evaluate each, and print a summary table.

Runs on the Ubuntu runtime host only (POSIX process groups). Each seed gets its
own run directory under --out-root; summary.json is written atomically last by
the mission node and is what this script polls for.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]

# Diagnostic sensor bag topics (evaluation-only; never robot runtime input).
# /navsimu/wheel_odom is needed for planar pose-graph replay validation
# (docs/plan-localization-pose-graph.md Task 1); the older 44 GiB bag lacks it.
DIAGNOSTIC_BAG_TOPICS = (
    '/clock', '/navsimu/camera/rgb', '/navsimu/camera/depth',
    '/navsimu/camera/info', '/navsimu/imu', '/navsimu/wheel_odom',
    '/tf_static', '/navsimu/ground_truth/pose',
)


def _stop_process_group(proc: subprocess.Popen, sig: int, wait_s: float) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, sig)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=wait_s)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            pass


def clear_gazebo_gui_state(tmp_root: str = "/tmp") -> None:
    """Remove stale Gazebo GUI state that can hang a fresh non-headless launch.

    A GUI killed with its parent can leave ~/.gz/gui state behind; the next
    gz sim gui then sits at 'requesting list of world names' forever (observed
    after aborting a failed acceptance seed, TEST-0077). Safe between seeds
    because the previous launch process is fully stopped first.
    """
    for rel in (".gz/gui", ".gz/auto_default.log"):
        path = os.path.join(tmp_root, rel)
        try:
            if os.path.isdir(path):
                shutil.rmtree(path, ignore_errors=True)
            elif os.path.exists(path):
                os.remove(path)
        except OSError:
            pass


def build_launch_cmd(args, seed: int, run_dir: Path) -> list[str]:
    """Build the full_mission launch command. Defaults to non-headless (GUI)."""
    return [
        'ros2',
        'launch',
        'navsimu_bringup',
        'full_mission.launch.py',
        f'headless:={str(bool(getattr(args, "headless", False))).lower()}',
        f'world:={args.world}',
        f'seed:={seed}',
        f'run_dir:={run_dir}',
        f'setup_path:={run_dir / "clearpath_setup"}',
        'record_eval:=true',
        f'time_limit_s:={args.time_limit_s}',
    ]


def run_seed(args, seed: int, stamp: str) -> dict:
    out_root = Path(args.out_root)
    if not out_root.is_absolute():
        out_root = REPO_ROOT / out_root
    run_dir = out_root / f'acceptance-{stamp}-seed{seed}'
    run_dir.mkdir(parents=True, exist_ok=False)
    log_path = run_dir / 'launch.log'
    clear_gazebo_gui_state()
    cmd = build_launch_cmd(args, seed, run_dir)
    result = {
        'seed': seed,
        'run_dir': str(run_dir),
        'launched': False,
        'summary_found': False,
        'evaluator_ran': False,
        'passed': False,
        'report': None,
        'note': '',
    }
    bag_proc = None
    bag_path = run_dir / 'bags' / 'sensors'
    if args.record_bag:
        bag_path.parent.mkdir(parents=True, exist_ok=True)
        bag_cmd = [
            'ros2', 'bag', 'record', '-s', 'mcap',
            '--storage-preset-profile', 'zstd_fast', '-o', str(bag_path),
        ] + list(DIAGNOSTIC_BAG_TOPICS)
        with open(run_dir / 'bag_record.log', 'w', encoding='utf-8') as bag_log:
            bag_proc = subprocess.Popen(
                bag_cmd, cwd=str(REPO_ROOT), stdout=bag_log, stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        print(f'[seed {seed}] recording diagnostic bag -> {bag_path}')
    print(f'[seed {seed}] launching -> {run_dir}')
    with open(log_path, 'w', encoding='utf-8') as log_fh:
        proc = subprocess.Popen(
            cmd, cwd=str(REPO_ROOT), stdout=log_fh, stderr=subprocess.STDOUT, start_new_session=True
        )
        start = time.monotonic()
        summary_path = run_dir / 'summary.json'
        launched_deadline = start + args.launch_timeout_s
        overall_deadline = start + args.timeout_s
        try:
            while time.monotonic() < overall_deadline:
                if summary_path.is_file():
                    result['summary_found'] = True
                    result['launched'] = True
                    time.sleep(1.0)
                    break
                if proc.poll() is not None:
                    result['note'] = f'launch exited early with code {proc.returncode} before summary.json'
                    break
                if not result['launched'] and time.monotonic() > launched_deadline:
                    # The launch process stays alive; consider it launched once the startup window passes.
                    result['launched'] = True
                time.sleep(1.0)
            else:
                result['note'] = f'timeout after {args.timeout_s:.0f} s without summary.json'
        finally:
            _stop_process_group(proc, signal.SIGINT, 20.0)
            if bag_proc is not None:
                _stop_process_group(bag_proc, signal.SIGINT, 20.0)
                result['bag_dir'] = str(bag_path)

    if not result['summary_found']:
        return result

    eval_cmd = [
        'ros2',
        'run',
        'navsimu_eval',
        'evaluate',
        str(run_dir),
        '--reference',
        str(args.reference),
        '--robot-radius',
        str(args.robot_radius),
        '--min-coverage',
        str(args.min_coverage),
        '--max-ate-rmse',
        str(args.max_ate_rmse),
    ]
    eval_log = run_dir / 'evaluate.log'
    with open(eval_log, 'w', encoding='utf-8') as fh:
        completed = subprocess.run(eval_cmd, cwd=str(REPO_ROOT), stdout=fh, stderr=subprocess.STDOUT)
    result['evaluator_ran'] = True
    report_path = run_dir / 'report.json'
    report_ok = False
    if report_path.is_file():
        try:
            report = json.loads(report_path.read_text(encoding='utf-8'))
            result['report'] = report
            report_ok = bool(report.get('passed') is True and completed.returncode == 0)
        except Exception as exc:  # noqa: BLE001
            result['note'] = f'could not parse report.json: {exc}'
    else:
        result['note'] = f'evaluator produced no report.json (exit {completed.returncode}); see {eval_log}'

    # Required deliverables: final map PNG and MP4 replay visualization.
    render_script = Path(__file__).with_name('render_replay.py')
    result['renderer_ran'] = False
    result['artifacts_ok'] = False
    if render_script.is_file():
        render_cmd = [
            sys.executable,
            str(render_script),
            str(run_dir),
            '--reference',
            str(args.reference),
            '--out-dir',
            str(run_dir),
        ]
        render_log = run_dir / 'render.log'
        with open(render_log, 'w', encoding='utf-8') as fh:
            rendered = subprocess.run(render_cmd, cwd=str(REPO_ROOT), stdout=fh, stderr=subprocess.STDOUT)
        result['renderer_ran'] = rendered.returncode == 0
        if rendered.returncode != 0:
            result['note'] = (result['note'] + '; ' if result['note'] else '') + f'renderer failed (exit {rendered.returncode}); see {render_log}'
    map_png = run_dir / 'map.png'
    replay_mp4 = run_dir / 'replay.mp4'
    result['artifacts_ok'] = bool(
        map_png.is_file() and map_png.stat().st_size > 0
        and replay_mp4.is_file() and replay_mp4.stat().st_size > 0
    )
    if not result['artifacts_ok']:
        result['note'] = (result['note'] + '; ' if result['note'] else '') + 'required outputs map.png/replay.mp4 missing'
        result['passed'] = False
    else:
        result['passed'] = bool(report_ok)
    return result


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', type=int, nargs='+', default=[11, 22, 33])
    parser.add_argument('--world', default='warehouse')
    parser.add_argument('--out-root', default='runs')
    parser.add_argument('--reference', default='navsimu_ws/src/navsimu_eval/reference/warehouse.yaml')
    parser.add_argument('--robot-radius', type=float, default=0.31)
    parser.add_argument('--min-coverage', type=float, default=0.95)
    parser.add_argument('--max-ate-rmse', type=float, default=0.25)
    parser.add_argument('--time-limit-s', type=float, default=1800.0, help='simulated-time cap passed to the mission')
    parser.add_argument('--timeout-s', type=float, default=2400.0, help='wall-clock guard per seed')
    parser.add_argument('--launch-timeout-s', type=float, default=120.0)
    parser.add_argument('--record-bag', action='store_true', help='Record diagnostic MCAP bag under run_dir/bags/sensors')
    parser.add_argument(
        '--headless', action='store_true',
        help='Legacy headless mode. Acceptance policy requires non-headless (GUI) simulations; use only for diagnostics.',
    )
    args = parser.parse_args(argv)
    if not args.headless and not os.environ.get('DISPLAY'):
        print(
            'BLOCKED: non-headless simulation requires DISPLAY (launch over the SSH X11 GUI path; '
            'see scripts/cluster/run_acceptance_gui.sh).',
            file=sys.stderr,
        )
        return 2
    if not os.path.isabs(args.reference):
        args.reference = str(REPO_ROOT / args.reference)
    if Path(args.reference).name == 'warehouse.yaml' and not Path(args.reference).is_file():
        print(
            f'BLOCKED: reference map not found at {args.reference}. '
            'Populate navsimu_ws/src/navsimu_eval/reference/ per its README before acceptance runs.',
            file=sys.stderr,
        )
        return 2

    stamp = dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    results = [run_seed(args, seed, stamp) for seed in args.seeds]
    print('\nseed | passed | coverage | ate_rmse_m | collisions | terminal | run_dir')
    for r in results:
        report = r.get('report') or {}
        metrics = report.get('metrics') or {}
        print(
            f"{r['seed']} | {r['passed']} | {metrics.get('coverage')} | {metrics.get('ate_rmse_m')} | "
            f"{metrics.get('collisions')} | {metrics.get('terminal_state')} | {r['run_dir']}"
            + (f" | {r['note']}" if r['note'] else '')
        )
    all_passed = len(results) == len(args.seeds) and all(r['passed'] for r in results)
    print(f"ACCEPTANCE {'PASS' if all_passed else 'FAIL'} ({sum(r['passed'] for r in results)}/{len(results)} seeds)")
    return 0 if all_passed else 1


if __name__ == '__main__':
    sys.exit(main())
