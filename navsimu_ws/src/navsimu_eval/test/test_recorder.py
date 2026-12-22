import csv
import math

from navsimu_eval.ground_truth_recorder import GroundTruthRecorder


def test_recorder_creates_both_csv_files_with_headers_at_startup(tmp_path):
    rec = GroundTruthRecorder(str(tmp_path), spawn_x=1.0, spawn_y=2.0, spawn_yaw=math.pi / 2.0)
    gt_path = tmp_path / "ground_truth.csv"
    col_path = tmp_path / "collisions.csv"
    assert gt_path.is_file() and col_path.is_file()
    assert col_path.read_text(encoding="utf-8").splitlines() == ["t_sim,n_contacts"]  # header-only = zero contacts
    rec.record_contacts(3.5, 0)
    rec.record_contacts(4.0, 2)
    rec.close()
    with open(col_path, newline="", encoding="utf-8") as fh:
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


def test_ground_contacts_are_ignored_and_obstacle_contacts_counted():
    from navsimu_eval.ground_truth_recorder import count_obstacle_contacts

    rest = ("robot::front_left_wheel_link::front_left_wheel_link_collision", "ground_plane::link::collision")
    wall = ("base_link_fixed_joint_lump__chassis_link_collision", "warehouse::shelf::collision")
    assert count_obstacle_contacts([rest, rest, rest, rest]) == 0
    assert count_obstacle_contacts([rest, wall, rest]) == 1
    assert count_obstacle_contacts([]) == 0
