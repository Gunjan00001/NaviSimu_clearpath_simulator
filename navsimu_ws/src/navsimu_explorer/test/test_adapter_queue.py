"""Regression tests for live RGB queue backpressure in cuvslam_adapter."""

from types import SimpleNamespace

import numpy as np

from navsimu_explorer.cuvslam_adapter import CuVSLAMAdapter
from navsimu_explorer.pose_graph import Pose2D


def _fake_rgb(stamp_s: float):
    w, h = 4, 4
    stamp = SimpleNamespace(sec=int(stamp_s), nanosec=int(round((stamp_s - int(stamp_s)) * 1e9)))
    return SimpleNamespace(
        header=SimpleNamespace(stamp=stamp),
        height=h,
        width=w,
        step=w * 3,
        encoding='rgb8',
        data=bytes([7]) * (w * h * 3),
    )


def _bare_adapter(max_pending: int = 4):
    a = CuVSLAMAdapter.__new__(CuVSLAMAdapter)
    a.max_pending_rgb_frames = max_pending
    a.rgb_stride = 1
    a._warned_rgb = True
    a.depth_sync_tolerance_s = 0.01
    a._last_image_stamp_ns = None
    a._pending_rgb = []
    a._depth_frames = __import__(
        'navsimu_explorer.localization_core', fromlist=['DepthFrameBuffer']
    ).DepthFrameBuffer(tolerance_s=0.01, max_frames=64)
    a._last_depth_stamp_s = None
    a._odom = object()
    a._T_base_from_cam = np.eye(4)
    a._imu_latest_stamp_ns = 10**15
    a._try_init_tracker = lambda: True
    a._diag = {
        'rgb_rx': 0, 'depth_rx': 0, 'rgb_drop': 0, 'rgb_skip': 0, 'depth_drop': 0,
        'pairs': 0, 'last_pair_ns': None, 'max_img_gap_s': 0.0,
        'last_rgb_stamp_ns': None, 'rgb_stamp_gap_s_max': 0.0,
    }
    processed = []

    def fake_process(stamp_ns, stamp_msg, rgb, depth_mm):
        processed.append(stamp_ns / 1e9)
        a._last_image_stamp_ns = stamp_ns

    a._process_frame = fake_process
    return a, processed


def test_live_backlog_keeps_freshest_frames_and_bounds_drops():
    a, processed = _bare_adapter(max_pending=4)
    for i in range(10):
        t = 1.0 + i * 0.033
        a._depth_frames.add(t, np.zeros((4, 4), dtype=np.uint16))
        a._last_depth_stamp_s = t
        a._on_rgb(_fake_rgb(t))
    assert len(a._pending_rgb) == 4
    assert a._diag['rgb_drop'] == 6
    # The bounded batch (freshest 4) drains in one callback to avoid timer-grid
    # quantization; cap keeps burst latency well below the 0.5 s sim TTL.
    a._drain_pending()
    assert len(processed) == 4
    assert abs(processed[0] - (1.0 + 6 * 0.033)) < 1e-6
    assert abs(processed[-1] - (1.0 + 9 * 0.033)) < 1e-6
    assert len(a._pending_rgb) == 0
    assert a._diag['pairs'] == 4


def test_replay_paced_frames_process_every_frame_without_drops():
    a, processed = _bare_adapter(max_pending=4)
    for i in range(10):
        t = 1.0 + i * 0.033
        a._depth_frames.add(t, np.zeros((4, 4), dtype=np.uint16))
        a._last_depth_stamp_s = t
        a._on_rgb(_fake_rgb(t))
        a._drain_pending()
    assert len(processed) == 10
    assert a._diag['pairs'] == 10
    assert a._diag['rgb_drop'] == 0
    assert a._diag['max_img_gap_s'] < 0.05


def test_rgb_stride_feeds_every_nth_frame_with_zero_drops():
    a, processed = _bare_adapter(max_pending=4)
    a.rgb_stride = 2
    for i in range(10):
        t = 1.0 + i * 0.033
        a._depth_frames.add(t, np.zeros((4, 4), dtype=np.uint16))
        a._last_depth_stamp_s = t
        a._on_rgb(_fake_rgb(t))
        a._drain_pending()
    # Every 2nd camera frame (0, 2, 4, 6, 8) is tracked; the rest are
    # intentional skips, never counted as backpressure drops.
    assert len(processed) == 5
    assert a._diag['pairs'] == 5
    assert a._diag['rgb_rx'] == 10
    assert a._diag['rgb_skip'] == 5
    assert a._diag['rgb_drop'] == 0
    assert a._diag['max_img_gap_s'] < 0.07
    assert abs(processed[1] - processed[0] - 0.066) < 1e-6
