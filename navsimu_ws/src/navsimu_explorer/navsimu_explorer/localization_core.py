"""Pure localization helpers (no ROS imports) for the cuVSLAM adapter."""

from __future__ import annotations

import collections

import numpy as np

INITIALIZING = "INITIALIZING"
TRACKING = "TRACKING"
LOST = "LOST"

_EPS = 1e-9


class DepthFrameBuffer:
    """Match RGB frames with depth frames by timestamp (pure logic, no ROS).

    Depth frames and RGB frames arrive from two separate bridges, so the depth
    frame with the same stamp as an RGB frame may arrive slightly before or
    after it. Frames are kept in arrival (timestamp) order; ``take_match``
    returns the depth frame closest in time within ``tolerance_s`` and discards
    all frames up to and including it, so a frame is never reused.
    """

    def __init__(self, tolerance_s: float = 0.05, max_frames: int = 8) -> None:
        if tolerance_s <= 0.0:
            raise ValueError("tolerance_s must be positive")
        self.tolerance_s = float(tolerance_s)
        self.max_frames = int(max_frames)
        self._frames: collections.deque = collections.deque(maxlen=self.max_frames)

    def __len__(self) -> int:
        return len(self._frames)

    def clear(self) -> None:
        self._frames.clear()

    def add(self, stamp_s: float, depth_mm: np.ndarray) -> bool:
        """Add a depth frame; returns False for non-finite, duplicate, or older stamps."""
        stamp = float(stamp_s)
        if not np.isfinite(stamp):
            return False
        if self._frames and stamp <= self._frames[-1][0]:
            return False
        self._frames.append((stamp, depth_mm))
        return True

    def take_match(self, stamp_s: float) -> np.ndarray | None:
        """Return the depth frame closest to ``stamp_s`` within tolerance, or None."""
        stamp = float(stamp_s)
        if not np.isfinite(stamp):
            return None
        best_index = None
        best_dt = None
        for index, (frame_stamp, _) in enumerate(self._frames):
            dt = abs(frame_stamp - stamp)
            if dt <= self.tolerance_s + 1e-12 and (best_dt is None or dt < best_dt):
                best_index = index
                best_dt = dt
        if best_index is None:
            while self._frames and self._frames[0][0] < stamp - self.tolerance_s:
                self._frames.popleft()
            return None
        depth = self._frames[best_index][1]
        for _ in range(best_index + 1):
            self._frames.popleft()
        return depth


class LocalizationHealth:
    """Turn valid pose stamps into INITIALIZING / TRACKING / LOST.

    A single valid pose after initialization or after a gap is not enough to
    resume driving. Tracking requires continuous valid poses for
    ``recover_after_s``; a gap longer than ``lost_after_s`` (or staleness
    detected by ``update``) marks the stream LOST.
    """

    def __init__(self, lost_after_s: float = 0.5, recover_after_s: float = 0.5) -> None:
        if lost_after_s <= 0.0:
            raise ValueError("lost_after_s must be positive")
        if recover_after_s < 0.0:
            raise ValueError("recover_after_s must be non-negative")
        self.lost_after_s = float(lost_after_s)
        self.recover_after_s = float(recover_after_s)
        self._last_stamp: float | None = None
        self._tracking_since: float | None = None
        self._untrusted = False

    def mark_pose(self, stamp_s: float) -> None:
        """Record a valid pose timestamp. Duplicate/out-of-order stamps are ignored."""
        stamp = float(stamp_s)
        if not np.isfinite(stamp):
            return
        if self._last_stamp is not None and stamp <= self._last_stamp:
            return
        if self._last_stamp is None:
            self._last_stamp = stamp
            self._tracking_since = stamp
            return
        gap = stamp - self._last_stamp
        self._last_stamp = stamp
        if gap > self.lost_after_s + _EPS or self._tracking_since is None:
            self._tracking_since = stamp

    def mark_untrusted(self) -> None:
        """Hold status LOST while the smoother is untrustworthy.

        Used when the planar pose-graph smoother detects a persistent pending
        correction after rejecting its newest candidate (never publish raw
        jumps or drive on an inconsistent map frame). Unlike a permanent latch,
        the adapter clears this with ``clear_untrusted`` only after the
        smoother reports pending back inside the hard bound for its recovery
        dwell; fresh continuous poses are still required to return to TRACKING.
        """
        self._untrusted = True

    def clear_untrusted(self) -> None:
        """Clear the untrusted hold after the smoother is consistent again."""
        self._untrusted = False

    def update(self, now_s: float) -> str:
        """Return the current status at simulated time ``now_s``."""
        now = float(now_s)
        if self._untrusted:
            return LOST
        if self._last_stamp is None or self._tracking_since is None:
            return INITIALIZING
        if not np.isfinite(now) or now - self._last_stamp > self.lost_after_s + _EPS:
            return LOST
        if now - self._tracking_since + _EPS < self.recover_after_s:
            return LOST
        return TRACKING


def anchor_base_pose(world_from_rig: np.ndarray, base_from_cam: np.ndarray) -> np.ndarray:
    """Express a cuVSLAM rig pose in the base_link start frame.

    cuVSLAM's world frame is the rig (camera optical) frame at tracker start.
    ``base_from_cam`` is the static TF ``base_link <- camera`` (translation and
    rotation of the camera optical frame in base_link). Conjugating the rig pose
    by ``base_from_cam`` yields the base_link pose in a world frame whose origin
    and axes are base_link at start, so the pose is identity at start.
    """
    world_from_rig = np.asarray(world_from_rig, dtype=np.float64)
    base_from_cam = np.asarray(base_from_cam, dtype=np.float64)
    return base_from_cam @ world_from_rig @ np.linalg.inv(base_from_cam)


class SlamOriginAligner:
    """Align cuVSLAM's asynchronously initialized SLAM world to the odometry start frame.

    PyCuVSLAM v17's ``Tracker.track`` returns ``slam_pose`` from
    ``Slam.GetPose``, which is exactly identity while the background SLAM
    thread has not yet processed its first keyframe. The first processed
    keyframe then defines the SLAM world origin at the robot's *current* pose.
    If the robot moved after tracker initialization but before that keyframe
    was processed (observed live: 0.48 m and 2.8 deg in the first 1.1 s), the
    SLAM pose silently loses that initial motion.

    Until the SLAM pose first becomes non-identity, return the cuVSLAM
    odometry pose expressed in the tracker-start base frame (same localizer,
    no jump). On the first non-identity SLAM pose, latch the rigid transform
    that aligns it with the odometry pose; apply that fixed transform to all
    subsequent SLAM poses so SLAM corrections and loop closures still show up
    in the map frame.
    """

    def __init__(self, identity_eps: float = 1e-6) -> None:
        self.identity_eps = float(identity_eps)
        self.offset: np.ndarray | None = None

    @property
    def initialized(self) -> bool:
        return self.offset is not None

    def _is_identity(self, t: np.ndarray) -> bool:
        t = np.asarray(t, dtype=np.float64)
        return bool(
            np.isfinite(t).all()
            and np.linalg.norm(t[:3, 3]) <= self.identity_eps
            and np.linalg.norm(t[:3, :3] - np.eye(3)) <= self.identity_eps
        )

    def update(self, odom_base: np.ndarray, slam_base: np.ndarray) -> np.ndarray:
        """Return the map-frame base pose for one cuVSLAM frame."""
        odom_base = np.asarray(odom_base, dtype=np.float64)
        slam_base = np.asarray(slam_base, dtype=np.float64)
        if self.offset is None:
            if self._is_identity(slam_base):
                return odom_base.copy()
            offset = np.eye(4, dtype=np.float64)
            offset[:3, :3] = odom_base[:3, :3] @ slam_base[:3, :3].T
            offset[:3, 3] = odom_base[:3, 3] - offset[:3, :3] @ slam_base[:3, 3]
            self.offset = offset
        return self.offset @ slam_base


def depth_m_to_mm(depth_m: np.ndarray) -> np.ndarray:
    """Convert float32 depth in metres to cuVSLAM uint16 millimetres.

    NaN, infinite, and non-positive samples become 0. Positive values are
    rounded half-to-even and clipped to [0, 65535].
    """
    arr = np.asarray(depth_m, dtype=np.float64)
    valid = np.isfinite(arr) & (arr > 0.0)
    mm = np.zeros(arr.shape, dtype=np.float64)
    mm[valid] = np.rint(arr[valid] * 1000.0)
    return np.clip(mm, 0.0, 65535.0).astype(np.uint16)
