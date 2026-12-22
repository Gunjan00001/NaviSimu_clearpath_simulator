import numpy as np

from navsimu_explorer.localization_core import DepthFrameBuffer, LocalizationHealth, depth_m_to_mm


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


def test_depth_frame_buffer_matches_closest_within_tolerance():
    buf = DepthFrameBuffer(tolerance_s=0.05)
    d1 = np.full((2, 2), 1, dtype=np.uint16)
    d2 = np.full((2, 2), 2, dtype=np.uint16)
    d3 = np.full((2, 2), 3, dtype=np.uint16)
    assert buf.add(1.000, d1) is True
    assert buf.add(1.033, d2) is True
    assert buf.add(1.033, d3) is False  # duplicate stamp ignored
    assert buf.add(0.900, d3) is False  # older stamp ignored
    # RGB slightly after the depth stamp pairs with the closest depth frame.
    assert buf.take_match(1.010) is d1
    # The matched frame was consumed; the next RGB gets the next depth frame.
    assert buf.take_match(1.040) is d2
    assert buf.take_match(1.070) is None


def test_depth_frame_buffer_expires_stale_frames():
    buf = DepthFrameBuffer(tolerance_s=0.05)
    d1 = np.zeros((1, 1), dtype=np.uint16)
    buf.add(1.000, d1)
    assert buf.take_match(1.200) is None
    assert len(buf) == 0
    buf.add(2.000, d1)
    assert buf.take_match(2.050) is d1  # tolerance is inclusive


def test_depth_conversion():
    src = np.array([np.nan, -1.0, 0.0, 1.2346, 70.0], dtype=np.float32)
    got = depth_m_to_mm(src)
    assert got.dtype == np.uint16
    np.testing.assert_array_equal(got, np.array([0, 0, 0, 1235, 65535], dtype=np.uint16))


def test_anchor_base_pose_is_identity_at_start_and_conjugates_rig_motion():
    from scipy.spatial.transform import Rotation

    from navsimu_explorer.localization_core import anchor_base_pose

    # camera optical frame in base_link: x right, y down, z forward (camera looks along +x_base).
    base_from_cam = np.eye(4)
    base_from_cam[:3, :3] = Rotation.from_quat([-0.5, 0.5, -0.5, 0.5]).as_matrix()
    base_from_cam[:3, 3] = [0.131, 0.033, 0.397]
    # At tracker start the rig pose is identity -> base pose in map must be identity.
    np.testing.assert_allclose(anchor_base_pose(np.eye(4), base_from_cam), np.eye(4), atol=1e-12)
    # Rig moves 1 m forward along its own z (base +x) and 0.5 m along its own x (base -y).
    world_from_rig = np.eye(4)
    world_from_rig[:3, 3] = [0.5, 0.0, 1.0]
    got = anchor_base_pose(world_from_rig, base_from_cam)
    # Motion expressed in base axes: +1.0 m along base x, -0.5 m along base y, no yaw change.
    np.testing.assert_allclose(got[:3, 3], [1.0, -0.5, 0.0], atol=1e-9)
    np.testing.assert_allclose(got[:3, :3], np.eye(3), atol=1e-9)
