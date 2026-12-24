import json
import math
from pathlib import Path

import numpy as np
import pytest

from navsimu_eval.metrics import (
    OccupancyMap,
    ate_rmse,
    coverage_fraction,
    evaluate_run,
    load_occupancy_map,
    map_scores,
    missed_reachable_components,
    reachable_free_mask,
    world_to_start_frame,
)
from navsimu_explorer.map_io import save_occupancy_map
from navsimu_explorer.mapper_core import FREE, OCCUPIED, UNKNOWN

WAREHOUSE_REFERENCE_YAML = Path(__file__).resolve().parents[1] / "reference" / "warehouse.yaml"


def _room_map():
    ref = np.full((30, 30), OCCUPIED, dtype=np.int8)
    ref[5:25, 5:25] = FREE
    return OccupancyMap(ref, 0.1, (0.0, 0.0))


def test_reachable_mask_excludes_disconnected_room_and_wall_margin():
    ref = np.full((20, 30), UNKNOWN, dtype=np.int8)
    ref[5:15, 2:12] = FREE
    ref[5:15, 12] = OCCUPIED
    ref[5:15, 14:24] = FREE
    m = reachable_free_mask(OccupancyMap(ref, 0.1, (0.0, 0.0)), (0.75, 1.0), robot_radius_m=0.2)
    assert bool(m[10, 7]) and not bool(m[10, 18]) and not bool(m[10, 3])


def test_reachable_mask_rejects_start_outside_free_space():
    ref = np.full((10, 10), OCCUPIED, dtype=np.int8)
    with pytest.raises(ValueError):
        reachable_free_mask(OccupancyMap(ref, 0.1, (0.0, 0.0)), (0.55, 0.55), robot_radius_m=0.2)


def test_coverage_perfect_and_half():
    ref = _room_map()
    mask = reachable_free_mask(ref, (1.5, 1.5), robot_radius_m=0.2)
    assert coverage_fraction(ref, ref, mask) == pytest.approx(1.0)
    half = ref.data.copy()
    rows = np.where(mask)[0]
    for r, c in zip(rows, np.where(mask)[1]):
        if c > 14:
            half[r, c] = UNKNOWN
    cov = coverage_fraction(OccupancyMap(half, 0.1, (0.0, 0.0)), ref, mask)
    assert 0.4 < cov < 0.6


def test_ate_rmse_interpolates_and_transform_aligns_start():
    t = np.array([0.0, 1.0, 2.0])
    assert ate_rmse(
        t,
        np.array([[0.0, 0.3]] * 3),
        np.array([0.0, 2.0]),
        np.array([[0.0, 0.0], [0.0, 0.0]]),
    ) == pytest.approx(0.3)
    assert world_to_start_frame(
        1.0, 2.0, 1.5707963267948966, 1.0, 2.0, 1.5707963267948966
    ) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    # A robot facing +y has its forward (+x) axis along world +y, so a point one
    # metre ahead is (1, 0) in the start frame.
    x, y, yaw = world_to_start_frame(1.0, 3.0, 1.5707963267948966, 1.0, 2.0, 1.5707963267948966)
    assert x == pytest.approx(1.0, abs=1e-9)
    assert y == pytest.approx(0.0, abs=1e-9)
    assert yaw == pytest.approx(0.0, abs=1e-9)


def test_map_scores_perfect_and_single_false_occupied_cell():
    ref = _room_map()
    perfect = map_scores(ref, ref)
    assert perfect["occupied_f1"] == pytest.approx(1.0)
    assert perfect["occupied_iou"] == pytest.approx(1.0)

    changed = ref.data.copy()
    changed[10, 10] = OCCUPIED  # one false occupied cell inside free space
    changed[1, 1] = FREE  # remove one true occupied wall cell
    scores = map_scores(OccupancyMap(changed, 0.1, (0.0, 0.0)), ref)
    assert scores["occupied_precision"] < 1.0
    assert scores["occupied_recall"] < 1.0
    assert scores["occupied_f1"] < 1.0
    assert scores["occupied_iou"] < 1.0


def _make_reference(base):
    ref_dir = base / "ref"
    ref_dir.mkdir(parents=True, exist_ok=True)
    data = np.full((60, 60), OCCUPIED, dtype=np.int8)
    data[2:58, 2:58] = FREE
    data[28:32, 42:46] = OCCUPIED  # a pillar so occupied scores are not trivial
    yaml_path, _ = save_occupancy_map(data, 0.1, (-3.0, -3.0), str(ref_dir))
    return yaml_path, OccupancyMap(data, 0.1, (-3.0, -3.0))


def _write_valid_run(
    base,
    name,
    ref,
    *,
    collisions="t_sim,n_contacts\n0.0,0\n",
    terminal="FINISHED",
    map_override=None,
    maps_saved=None,
    gt_rows="0.0,0.0,0.0\n1.0,0.2,0.05\n2.0,0.4,0.1\n",
    traj_rows="0.0,0.0,0.0,0.0\n1.0,0.2,0.05,0.0\n2.0,0.4,0.1,0.0\n",
    make_cuvslam=True,
):
    run_dir = base / name
    run_dir.mkdir(parents=True, exist_ok=True)
    save_occupancy_map(ref.data if map_override is None else map_override, ref.resolution_m, ref.origin_xy, str(run_dir))
    if make_cuvslam:
        cdir = run_dir / "cuvslam_map"
        cdir.mkdir()
        (cdir / "entry.bin").write_bytes(b"map-data")
    saved = {"occupancy": True, "cuvslam": True} if maps_saved is None else maps_saved
    (run_dir / "summary.json").write_text(
        json.dumps({"terminal_state": terminal, "exit_reason": terminal, "maps_saved": saved}), encoding="utf-8"
    )
    (run_dir / "ground_truth.csv").write_text("t_sim,x,y\n" + gt_rows, encoding="utf-8")
    (run_dir / "trajectory.csv").write_text("t_sim,x,y,yaw\n" + traj_rows, encoding="utf-8")
    (run_dir / "collisions.csv").write_text(collisions, encoding="utf-8")
    return run_dir


def _gates(report):
    return {g["name"]: g for g in report["gates"]}


def test_missing_or_truncated_inputs_fail_gates(tmp_path):
    ref_yaml, _ = _make_reference(tmp_path)
    report = evaluate_run(str(tmp_path / "empty-run"), str(ref_yaml), robot_radius_m=0.2)
    assert report["passed"] is False
    by_name = _gates(report)
    assert by_name["termination"]["passed"] is False
    assert by_name["maps_saved"]["passed"] is False
    assert by_name["collisions"]["passed"] is False
    assert by_name["coverage"]["passed"] is False
    assert by_name["localization"]["passed"] is False


def test_valid_run_passes_all_gates(tmp_path):
    ref_yaml, ref = _make_reference(tmp_path)
    run_dir = _write_valid_run(tmp_path, "good", ref)
    report = evaluate_run(str(run_dir), str(ref_yaml), robot_radius_m=0.2)
    assert report["passed"] is True, report
    assert report["metrics"]["coverage"] >= 0.95
    assert report["metrics"]["ate_rmse_m"] <= 0.25
    loaded = load_occupancy_map(str(run_dir / "map.yaml"))
    np.testing.assert_array_equal(loaded.data, ref.data)


def test_contacts_low_coverage_terminal_and_bad_ground_truth_fail(tmp_path):
    ref_yaml, ref = _make_reference(tmp_path)

    collision_run = _write_valid_run(tmp_path, "collision", ref, collisions="t_sim,n_contacts\n0.5,1\n")
    gates = _gates(evaluate_run(str(collision_run), str(ref_yaml), robot_radius_m=0.2))
    assert gates["collisions"]["passed"] is False
    assert all(gates[name]["passed"] for name in ("termination", "maps_saved", "coverage", "localization"))

    # Header-only collisions.csv: the recorder ran (it creates the file at
    # startup) and no contacts message arrived, so the collision count is 0.
    clean_run = _write_valid_run(tmp_path, "no-contacts", ref, collisions="t_sim,n_contacts\n")
    gates = _gates(evaluate_run(str(clean_run), str(ref_yaml), robot_radius_m=0.2))
    assert gates["collisions"]["passed"] is True
    assert gates["collisions"]["value"] == 0

    # A missing collisions.csv (recorder/contact bridge never ran) fails the gate.
    missing_run = _write_valid_run(tmp_path, "missing-collisions", ref)
    (missing_run / "collisions.csv").unlink()
    gates = _gates(evaluate_run(str(missing_run), str(ref_yaml), robot_radius_m=0.2))
    assert gates["collisions"]["passed"] is False
    assert "collisions.csv unavailable" in gates["collisions"]["error"]

    low = ref.data.copy()
    low[:, 30:] = UNKNOWN  # erase the right half
    low_run = _write_valid_run(tmp_path, "low-coverage", ref, map_override=low)
    gates = _gates(evaluate_run(str(low_run), str(ref_yaml), robot_radius_m=0.2))
    assert gates["coverage"]["passed"] is False
    assert gates["termination"]["passed"] is True

    incomplete_run = _write_valid_run(tmp_path, "incomplete", ref, terminal="INCOMPLETE")
    gates = _gates(evaluate_run(str(incomplete_run), str(ref_yaml), robot_radius_m=0.2))
    assert gates["termination"]["passed"] is False

    no_gt_run = _write_valid_run(tmp_path, "no-gt", ref, gt_rows="")
    gates = _gates(evaluate_run(str(no_gt_run), str(ref_yaml), robot_radius_m=0.2))
    assert gates["localization"]["passed"] is False

    no_map_run = _write_valid_run(tmp_path, "no-cuvslam", ref, make_cuvslam=False)
    gates = _gates(evaluate_run(str(no_map_run), str(ref_yaml), robot_radius_m=0.2))
    assert gates["maps_saved"]["passed"] is False

    bad_summary_run = _write_valid_run(
        tmp_path, "summary-lies", ref, maps_saved={"occupancy": True, "cuvslam": False}
    )
    gates = _gates(evaluate_run(str(bad_summary_run), str(ref_yaml), robot_radius_m=0.2))
    assert gates["maps_saved"]["passed"] is False

    assert math.isclose(ref.resolution_m, 0.1)


def test_cli_writes_report_and_returns_gate_exit_code(tmp_path):
    from navsimu_eval import evaluate as evaluate_cli

    ref_yaml, ref = _make_reference(tmp_path)
    good = _write_valid_run(tmp_path, "cli-good", ref)
    rc = evaluate_cli.main(
        [str(good), "--reference", str(ref_yaml), "--robot-radius", "0.2", "--quiet"]
    )
    assert rc == 0
    report = json.loads((good / "report.json").read_text(encoding="utf-8"))
    assert report["passed"] is True and len(report["gates"]) == 5

    bad = _write_valid_run(tmp_path, "cli-bad", ref, terminal="INCOMPLETE")
    rc = evaluate_cli.main(
        [str(bad), "--reference", str(ref_yaml), "--robot-radius", "0.2", "--quiet"]
    )
    assert rc == 1
    report = json.loads((bad / "report.json").read_text(encoding="utf-8"))
    assert report["passed"] is False


def test_reference_warehouse_map_alignment_and_spawn_clearance():
    ref = load_occupancy_map(str(WAREHOUSE_REFERENCE_YAML))
    assert ref.data.shape == (1004, 604)
    assert ref.resolution_m == pytest.approx(0.05)
    assert ref.origin_xy == pytest.approx((-15.1, -25.0))
    assert set(np.unique(ref.data).tolist()) == {UNKNOWN, FREE, OCCUPIED}
    r, c = ref.world_to_cell(0.0, 0.0)
    assert (r, c) == (500, 302)
    assert ref.data[r, c] == FREE
    mask = reachable_free_mask(ref, (0.0, 0.0), robot_radius_m=0.31)
    assert int(mask.sum()) == 433669


def test_real_reference_perfect_run_passes_all_gates(tmp_path):
    ref = load_occupancy_map(str(WAREHOUSE_REFERENCE_YAML))
    run_dir = tmp_path / "perfect"
    run_dir.mkdir()
    save_occupancy_map(ref.data, ref.resolution_m, ref.origin_xy, str(run_dir))
    cdir = run_dir / "cuvslam_map"
    cdir.mkdir()
    (cdir / "data.mdb").write_bytes(b"x")
    summary = {
        "terminal_state": "FINISHED",
        "exit_reason": "FINISHED",
        "maps_saved": {"occupancy": True, "cuvslam": True},
    }
    (run_dir / "summary.json").write_text(json.dumps(summary), encoding="utf-8")
    (run_dir / "ground_truth.csv").write_text(
        "t_sim,x,y,yaw\n0.0,0.0,0.0,0.0\n1.0,0.5,0.0,0.0\n2.0,1.0,0.0,0.0\n", encoding="utf-8"
    )
    (run_dir / "trajectory.csv").write_text(
        "t_sim,x,y,yaw\n0.0,0.0,0.0,0.0\n1.0,0.5,0.0,0.0\n2.0,1.0,0.0,0.0\n", encoding="utf-8"
    )
    (run_dir / "collisions.csv").write_text("t_sim,n_contacts\n", encoding="utf-8")
    report = evaluate_run(str(run_dir), str(WAREHOUSE_REFERENCE_YAML), robot_radius_m=0.31)
    assert report["passed"] is True, report
    assert report["metrics"]["coverage"] == pytest.approx(1.0)
    assert report["metrics"]["ate_rmse_m"] == pytest.approx(0.0)
    assert report["metrics"]["collisions"] == 0
    assert report["metrics"]["reachable_free_cells"] == 433669
    assert report["metrics"]["occupied_f1"] == pytest.approx(1.0)


def test_missing_reference_fails_coverage_without_raising(tmp_path):
    ref_yaml, ref = _make_reference(tmp_path)
    run_dir = _write_valid_run(tmp_path, "good-for-missing-ref", ref)
    report = evaluate_run(str(run_dir), str(tmp_path / "does-not-exist.yaml"), robot_radius_m=0.2)
    gates = _gates(report)
    assert report["passed"] is False
    assert gates["coverage"]["passed"] is False
    assert "reference map unavailable" in gates["coverage"]["error"]
    assert gates["termination"]["passed"] is True
    assert gates["localization"]["passed"] is True


def test_missed_reachable_components_sorted_bbox_and_mask_only():
    ref = OccupancyMap(np.full((10, 10), FREE, dtype=np.int8), 0.1, (0.0, 0.0))
    final_data = ref.data.copy()
    final_data[3:4, 1:4] = UNKNOWN  # 1x3 component -> 3 cells
    final_data[1:4, 1:4] = UNKNOWN  # 3x3 component -> 9 cells
    final_data[7, 1:3] = UNKNOWN    # 2 cells component
    final_data[8:10, 6:10] = UNKNOWN  # 16 cells but outside mask
    final_data[0, 9] = UNKNOWN  # 1-cell missed component inside mask
    final = OccupancyMap(final_data, 0.1, (0.0, 0.0))
    mask = np.zeros((10, 10), dtype=bool)
    mask[1:4, 1:4] = True
    mask[6, 0] = True
    mask[7, 1:3] = True
    # mark an unconnected free cell in mask as missed too
    mask[0, 9] = True
    comps = missed_reachable_components(final, ref, mask)
    assert [c["cells"] for c in comps] == [9, 2, 1]
    big = comps[0]
    assert big["area_m2"] == pytest.approx(0.09)
    assert big["bbox"] == pytest.approx(
        {"x_min": 0.1, "x_max": 0.4, "y_min": 0.1, "y_max": 0.4}
    )
    assert big["centroid_xy"] == pytest.approx([0.25, 0.25])
    assert comps[1]["cells"] == 2 and comps[1]["bbox"]["x_min"] == pytest.approx(0.1)
    assert comps[2]["cells"] == 1 and comps[2]["centroid_xy"] == pytest.approx([0.95, 0.05])
