import math

import numpy as np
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


def test_pose_graph_diagnostics_and_map_odom_timeseries_helpers():
    from navsimu_eval.replay import map_odom_timeseries, parse_adapter_jump_summary
    log = (
        "info: cuVSLAM input: pairs=600 ... pg_nodes=120 pg_acc=4 pg_rej=2 "
        "pg_pending_xy=0.050 pg_pending_yaw=-0.010 pg_opt_ms=12.50 pg_iters=3 "
        "pg_cost=0.25 pg_resid=0.100 pg_untrusted=0 raw_map_jumps=7 raw_max_map_speed=12.34 "
        "wheel_rx=500 wheel_invalid=1 wheel_late=2 vo_jumps=0 map_jumps=0\n"
        "warn: pose graph SLAM observation rejected at t=10.0 node=3: "
        "innovation_xy=9.5 innovation_yaw=0.05 reason=xy_gate nodes=4\n"
        "info: pose graph SLAM observation accepted at t=8.0 node=2: "
        "innovation_xy=0.05 innovation_yaw=0.01 nodes=3\n"
    )
    d = parse_adapter_jump_summary(log)
    assert d["pose_graph_nodes"] == 120 and d["pose_graph_accepted_slam"] == 4
    assert d["pose_graph_rejected_slam"] == 2 and d["pose_graph_untrusted"] is False
    assert d["raw_map_jumps"] == 7 and d["raw_max_map_speed"] == 12.34
    assert d["wheel_rx"] == 500 and d["slam_gate_xy_rejected_logged"] == 1
    assert d["slam_observations_accepted_logged"] == 1
    # map pose = odom + constant correction (+0.1m x, +0.02rad yaw)
    map_poses = []
    vo_poses = []
    for i in range(4):
        t = 1.0 + 0.1 * i
        vo_yaw = 0.1 * i
        vo_x = 0.5 * i
        vo_y = 0.0
        # map = corr(0.1, 0, 0.02) composed with vo
        cy, sy = math.cos(0.02), math.sin(0.02)
        map_x = 0.1 + cy * vo_x
        map_y = sy * vo_x
        map_yaw = vo_yaw + 0.02
        vo_poses.append((t, vo_x, vo_y, 0.0, vo_yaw))
        map_poses.append((t, map_x, map_y, 0.0, map_yaw))
    rows = map_odom_timeseries(map_poses, vo_poses)
    assert rows.shape == (4, 6)
    np.testing.assert_allclose(rows[:, 1], 0.1, atol=1e-6)
    np.testing.assert_allclose(rows[:, 2], 0.0, atol=1e-6)
    np.testing.assert_allclose(rows[:, 3], 0.02, atol=1e-6)
    assert np.max(rows[1:, 4]) < 1e-9 and np.max(rows[1:, 5]) < 1e-9


def test_merge_static_tf_messages_preserves_all_transforms():
    from types import SimpleNamespace
    from navsimu_eval.replay import merged_static_transforms
    msgs = [SimpleNamespace(transforms=["a", "b"]), SimpleNamespace(transforms=["c"])]
    assert merged_static_transforms(msgs) == ["a", "b", "c"]
    assert merged_static_transforms([]) == []
