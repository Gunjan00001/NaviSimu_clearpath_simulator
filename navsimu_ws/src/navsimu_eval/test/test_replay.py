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
