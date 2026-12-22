import csv
import math

from navsimu_eval.ground_truth_recorder import GroundTruthRecorder


def test_recorder_does_not_create_collisions_file_until_first_contacts_message(tmp_path):
    rec = GroundTruthRecorder(str(tmp_path), spawn_x=1.0, spawn_y=2.0, spawn_yaw=math.pi / 2.0)
    assert (tmp_path / "ground_truth.csv").is_file()
    assert not (tmp_path / "collisions.csv").exists()  # absence must fail the collisions gate, not look clean
    rec.record_contacts(3.5, 0)
    rec.record_contacts(4.0, 2)
    rec.close()
    with open(tmp_path / "collisions.csv", newline="", encoding="utf-8") as fh:
        rows = list(csv.reader(fh))
    assert rows == [["t_sim", "n_contacts"], ["3.500000000", "0"], ["4.000000000", "2"]]


def test_recorder_transforms_world_pose_into_start_frame(tmp_path):
    rec = GroundTruthRecorder(str(tmp_path), spawn_x=1.0, spawn_y=2.0, spawn_yaw=math.pi / 2.0)
    # One metre ahead of a robot facing +y is (1, 0) in the start frame.
    rec.record_pose_world(12.5, 1.0, 3.0, math.pi / 2.0)
    rec.record_contacts(12.5, 0)
    rec.close()
    with open(tmp_path / "ground_truth.csv", newline="", encoding="utf-8") as fh:
        rows = list(csv.reader(fh))
    assert rows[0] == ["t_sim", "x", "y", "yaw"]
    t, x, y, yaw = (float(v) for v in rows[1])
    assert t == 12.5
    assert abs(x - 1.0) < 1e-6 and abs(y) < 1e-6 and abs(yaw) < 1e-6
