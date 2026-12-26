import importlib.util
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[4]
SCRIPT = REPO_ROOT / "scripts" / "render_replay.py"


def _load():
    spec = importlib.util.spec_from_file_location("render_replay", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_trajectory_and_goal_parsing(tmp_path):
    mod = _load()
    (tmp_path / "trajectory.csv").write_text(
        "t_sim,x,y,yaw\n2.0,2.0,0.0,0.0\n0.0,0.0,0.0,0.1\n1.0,1.0,0.5,0.2\n",
        encoding="utf-8",
    )
    traj = mod._read_trajectory(tmp_path)
    assert list(traj[:, 0]) == [0.0, 1.0, 2.0]
    (tmp_path / "launch.log").write_text(
        "[mission_node-21] Sending goal seq=1 at (-2.95, -1.45) score=43.0 gain=44.0 d=3.0\n"
        "[mission_node-21] Replacement goal seq=2 at (3.50, -5.25)\n",
        encoding="utf-8",
    )
    assert mod._read_goals(tmp_path) == [(-2.95, -1.45), (3.5, -5.25)]


def test_render_map_png_end_to_end(tmp_path):
    pytest.importorskip("PIL")
    mod = _load()
    ref = REPO_ROOT / "navsimu_ws/src/navsimu_eval/reference"
    run = tmp_path / "run"
    run.mkdir()
    (run / "map.yaml").write_text(
        "image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [-15.1, -25.0, 0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
        encoding="utf-8",
    )
    (run / "map.pgm").write_bytes((ref / "warehouse.pgm").read_bytes())
    (run / "trajectory.csv").write_text(
        "t_sim,x,y,yaw\n0.0,0.0,0.0,0.0\n1.0,1.0,1.0,0.5\n", encoding="utf-8"
    )
    out = mod.render_run(run, tmp_path / "out", no_video=True, reference=ref / "warehouse.yaml")
    assert Path(out["map_png"]).is_file() and Path(out["map_png"]).stat().st_size > 1000


def test_error_timeseries_and_adapter_jump_parser():
    from navsimu_eval.replay import error_timeseries, parse_adapter_jump_summary
    import numpy as np
    poses = np.array([[0.0, 0.0, 0.0, 0.0, 0.0], [1.0, 1.0, 0.5, 0.0, 0.2]])
    gts = np.array([[0.0, 0.0, 0.0, 0.0, 0.0], [1.0, 1.0, 0.0, 0.0, 0.0]])
    ts = error_timeseries(poses, gts)
    assert ts.shape == (2, 7)
    assert ts[1, 2] - ts[1, 4] == 0.5
    assert ts[1, 5] == 0.5
    assert abs(ts[1, 6] - 0.2) < 1e-9
    log = (
        "[cuvslam_adapter-11] [INFO] cuVSLAM input: pairs=600 max_vo_speed=0.6 max_map_speed=0.7 vo_jumps=1 map_jumps=2\n"
        "[cuvslam_adapter-11] [WARN] pose jump at t=12.0: vo_speed=1.5 map_speed=1.5 vo_jumps=3 map_jumps=4\n"
        "[cuvslam_adapter-11] [INFO] cuVSLAM input: pairs=900 max_vo_speed=1.25 max_map_speed=2.5 vo_jumps=5 map_jumps=6\n"
    )
    parsed = parse_adapter_jump_summary(log)
    assert parsed["vo_jumps"] == 5 and parsed["map_jumps"] == 6
    assert parsed["max_vo_speed"] == 1.25 and parsed["max_map_speed"] == 2.5
    assert parsed["pose_jump_warnings"] == 1


def test_acceptance_harness_is_non_headless_and_requires_display(monkeypatch, capsys):
    import types
    script = REPO_ROOT / "scripts" / "run_acceptance.py"
    spec = importlib.util.spec_from_file_location("run_acceptance", script)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    args = types.SimpleNamespace(
        world="warehouse", time_limit_s=1800, out_root="runs", headless=False
    )
    cmd = mod.build_launch_cmd(args, 11, Path("/tmp/seed11"))
    assert "headless:=false" in cmd and "headless:=true" not in cmd
    args.headless = True
    assert "headless:=true" in mod.build_launch_cmd(args, 11, Path("/tmp/seed11"))
    monkeypatch.delenv("DISPLAY", raising=False)
    rc = mod.main(["--seeds", "11"])
    captured = capsys.readouterr()
    assert rc == 2 and "DISPLAY" in captured.err


def test_terminate_process_group_kills_orphaned_child():
    import os
    import signal
    import subprocess
    import sys
    import time
    from navsimu_eval.replay import terminate_process_group
    script = (
        "import subprocess, sys, time\n"
        "c = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'])\n"
        "print(c.pid, flush=True)\n"
        "time.sleep(60)\n"
    )
    proc = subprocess.Popen(
        [sys.executable, "-c", script],
        stdout=subprocess.PIPE, text=True, start_new_session=True,
    )
    child_pid = int(proc.stdout.readline().strip())
    terminate_process_group(proc, signal.SIGINT, wait_s=1.0)
    deadline = time.time() + 3.0
    alive = True
    while time.time() < deadline:
        try:
            os.kill(child_pid, 0)
        except ProcessLookupError:
            alive = False
            break
        time.sleep(0.05)
    assert not alive


def test_clear_gazebo_gui_state_removes_stale_gui_files(tmp_path):
    import importlib.util
    from pathlib import Path as _Path
    repo = _Path(__file__).resolve().parents[4]
    spec = importlib.util.spec_from_file_location("run_acceptance_cleanup", repo / "scripts" / "run_acceptance.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    gui = tmp_path / ".gz" / "gui"
    (gui / "nested").mkdir(parents=True)
    (gui / "nested" / "state.ini").write_text("x", encoding="utf-8")
    log = tmp_path / ".gz" / "auto_default.log"
    log.write_text("stale", encoding="utf-8")
    mod.clear_gazebo_gui_state(str(tmp_path))
    assert not gui.exists() and not log.exists()
    mod.clear_gazebo_gui_state(str(tmp_path))  # idempotent


def test_diagnostic_bag_topics_include_wheel_odom():
    import importlib.util
    from pathlib import Path as _Path
    repo = _Path(__file__).resolve().parents[4]
    spec = importlib.util.spec_from_file_location("run_acceptance_bag", repo / "scripts" / "run_acceptance.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    topics = set(mod.DIAGNOSTIC_BAG_TOPICS)
    assert "/navsimu/wheel_odom" in topics
    for required in (
        "/clock", "/navsimu/camera/rgb", "/navsimu/camera/depth",
        "/navsimu/camera/info", "/navsimu/imu", "/tf_static",
        "/navsimu/ground_truth/pose",
    ):
        assert required in topics
    assert len(mod.DIAGNOSTIC_BAG_TOPICS) == len(topics)
