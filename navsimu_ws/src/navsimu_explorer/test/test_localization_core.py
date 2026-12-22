import numpy as np

from navsimu_explorer.localization_core import LocalizationHealth, depth_m_to_mm


def test_first_tracking_requires_continuous_window():
    h = LocalizationHealth(lost_after_s=0.5, recover_after_s=0.5)
    assert h.update(0.0) == "INITIALIZING"
    h.mark_pose(1.0)
    assert h.update(1.0) == "LOST"  # first pose starts recovery window
    h.mark_pose(1.4)
    h.mark_pose(1.5)
    assert h.update(1.5) == "TRACKING"


def test_gap_marks_lost_and_requires_recovery_window():
    h = LocalizationHealth(lost_after_s=0.5, recover_after_s=0.5)
    h.mark_pose(0.0)
    h.mark_pose(0.5)  # gap == lost_after_s is still continuous
    assert h.update(0.5) == "TRACKING"
    h.mark_pose(1.4)
    assert h.update(1.4) == "LOST"  # 0.9 s gap > 0.5 s resets the window
    h.mark_pose(1.5)
    assert h.update(1.5) == "LOST"  # one pose is not recovery
    h.mark_pose(2.0)
    assert h.update(2.0) == "TRACKING"


def test_duplicate_and_out_of_order_poses_are_ignored():
    h = LocalizationHealth(lost_after_s=0.5, recover_after_s=0.5)
    h.mark_pose(0.0)
    h.mark_pose(0.5)
    assert h.update(0.5) == "TRACKING"
    h.mark_pose(0.5)  # duplicate
    h.mark_pose(0.2)  # out of order
    assert h.update(1.1) == "LOST"  # last accepted pose is still 0.5


def test_stale_pose_decays_to_lost_without_callbacks():
    h = LocalizationHealth(lost_after_s=0.5, recover_after_s=0.5)
    h.mark_pose(0.0)
    h.mark_pose(0.6)
    assert h.update(1.1) == "TRACKING"  # 0.5 s exactly is still fresh
    assert h.update(1.11) == "LOST"


def test_depth_conversion():
    src = np.array([np.nan, -1.0, 0.0, 1.2346, 70.0], dtype=np.float32)
    got = depth_m_to_mm(src)
    assert got.dtype == np.uint16
    np.testing.assert_array_equal(got, np.array([0, 0, 0, 1235, 65535], dtype=np.uint16))
