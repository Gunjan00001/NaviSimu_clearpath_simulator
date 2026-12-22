"""Pure localization helpers (no ROS imports) for the cuVSLAM adapter."""

from __future__ import annotations

import numpy as np

INITIALIZING = "INITIALIZING"
TRACKING = "TRACKING"
LOST = "LOST"

_EPS = 1e-9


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

    def update(self, now_s: float) -> str:
        """Return the current status at simulated time ``now_s``."""
        now = float(now_s)
        if self._last_stamp is None or self._tracking_since is None:
            return INITIALIZING
        if not np.isfinite(now) or now - self._last_stamp > self.lost_after_s + _EPS:
            return LOST
        if now - self._tracking_since + _EPS < self.recover_after_s:
            return LOST
        return TRACKING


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
