"""Pure mission state machine and goal hysteresis (no ROS imports)."""

from __future__ import annotations

from enum import Enum
import math

_EPS = 1e-12


class MissionState(str, Enum):
    WAIT_FOR_SENSORS = "WAIT_FOR_SENSORS"
    EXPLORE = "EXPLORE"
    EXECUTE_GOAL = "EXECUTE_GOAL"
    CLEANUP = "CLEANUP"
    EXECUTE_CLEANUP_GOAL = "EXECUTE_CLEANUP_GOAL"
    PAUSE_RECOVERY = "PAUSE_RECOVERY"
    SAVE = "SAVE"
    FINISHED = "FINISHED"
    INCOMPLETE = "INCOMPLETE"
    FAILED_SAFE = "FAILED_SAFE"


class MissionEvent(str, Enum):
    SENSORS_READY = "SENSORS_READY"
    NO_GOAL = "NO_GOAL"
    GOAL_SENT = "GOAL_SENT"
    GOAL_SUCCEEDED = "GOAL_SUCCEEDED"
    GOAL_FAILED = "GOAL_FAILED"
    NO_CLEANUP_GOAL = "NO_CLEANUP_GOAL"
    CLEANUP_GOAL_SENT = "CLEANUP_GOAL_SENT"
    LOCALIZATION_LOST = "LOCALIZATION_LOST"
    LOCALIZATION_RECOVERED = "LOCALIZATION_RECOVERED"
    RECOVERY_EXHAUSTED = "RECOVERY_EXHAUSTED"
    DEADLINE_REACHED = "DEADLINE_REACHED"
    SAVE_DONE = "SAVE_DONE"


_TERMINAL = {
    MissionState.FINISHED,
    MissionState.INCOMPLETE,
    MissionState.FAILED_SAFE,
}
_DEADLINE_STATES = {
    MissionState.EXPLORE,
    MissionState.EXECUTE_GOAL,
    MissionState.CLEANUP,
    MissionState.EXECUTE_CLEANUP_GOAL,
    MissionState.PAUSE_RECOVERY,
}
_EXIT_TO_TERMINAL = {
    "FINISHED": MissionState.FINISHED,
    "INCOMPLETE": MissionState.INCOMPLETE,
    "FAILED_SAFE": MissionState.FAILED_SAFE,
}


class MissionFSM:
    """Mission state transitions exactly as specified in docs/design.md."""

    def __init__(self, time_limit_s: float = 1800.0) -> None:
        self.time_limit_s = float(time_limit_s)
        self.state = MissionState.WAIT_FOR_SENSORS
        self.exit_reason: str | None = None
        self.deadline_sim_s: float | None = None

    def handle(self, event: MissionEvent | str, now_sim_s: float) -> MissionState:
        if not isinstance(event, MissionEvent):
            event = MissionEvent(event)
        now = float(now_sim_s)
        state = self.state

        if state in _TERMINAL:
            return state

        if state == MissionState.SAVE:
            if event == MissionEvent.SAVE_DONE:
                self.state = _EXIT_TO_TERMINAL.get(self.exit_reason or "", MissionState.FAILED_SAFE)
            return self.state

        # Deadline has priority over every other event while the mission is active.
        if state in _DEADLINE_STATES and self.deadline_sim_s is not None and now + _EPS >= self.deadline_sim_s:
            self.exit_reason = "INCOMPLETE"
            self.state = MissionState.SAVE
            return self.state
        if event == MissionEvent.DEADLINE_REACHED and state in _DEADLINE_STATES:
            self.exit_reason = "INCOMPLETE"
            self.state = MissionState.SAVE
            return self.state

        if event == MissionEvent.LOCALIZATION_LOST:
            if state in _DEADLINE_STATES:
                self.state = MissionState.PAUSE_RECOVERY
            return self.state

        if state == MissionState.WAIT_FOR_SENSORS:
            if event == MissionEvent.SENSORS_READY:
                self.deadline_sim_s = now + self.time_limit_s
                self.state = MissionState.EXPLORE
            return self.state

        if state == MissionState.EXPLORE:
            if event == MissionEvent.GOAL_SENT:
                self.state = MissionState.EXECUTE_GOAL
            elif event == MissionEvent.NO_GOAL:
                self.state = MissionState.CLEANUP
        elif state == MissionState.EXECUTE_GOAL:
            if event in (MissionEvent.GOAL_SUCCEEDED, MissionEvent.GOAL_FAILED):
                self.state = MissionState.EXPLORE
        elif state == MissionState.CLEANUP:
            if event == MissionEvent.CLEANUP_GOAL_SENT:
                self.state = MissionState.EXECUTE_CLEANUP_GOAL
            elif event == MissionEvent.NO_CLEANUP_GOAL:
                self.exit_reason = "FINISHED"
                self.state = MissionState.SAVE
        elif state == MissionState.EXECUTE_CLEANUP_GOAL:
            if event in (MissionEvent.GOAL_SUCCEEDED, MissionEvent.GOAL_FAILED):
                self.state = MissionState.CLEANUP
        elif state == MissionState.PAUSE_RECOVERY:
            if event == MissionEvent.LOCALIZATION_RECOVERED:
                self.state = MissionState.EXPLORE
            elif event == MissionEvent.RECOVERY_EXHAUSTED:
                self.exit_reason = "FAILED_SAFE"
                self.state = MissionState.SAVE
        return self.state


def goal_retirement(
    reason: str,
    viewpoint_xy: tuple[float, float],
    cluster_world_cells,
) -> dict:
    """Return the cluster-only retirement for an unproductive/invalid goal.

    No radial dead zone is created: only the specific free frontier cells of the
    failed/unproductive goal's cluster and the viewpoint's 1 m blacklist point.
    ``reason`` is recorded for tests/logging only.
    """
    x, y = float(viewpoint_xy[0]), float(viewpoint_xy[1])
    return {
        "reason": str(reason),
        "frontier_cells": tuple((float(c[0]), float(c[1])) for c in cluster_world_cells),
        "blacklist_xy": (x, y),
    }


def failure_retires_cluster(reason: str) -> bool:
    """True when a Nav2 status failure/timeout should retire the goal's cluster.

    TEST-0129: goal timeouts/aborts in the same unreachable west cluster burned
    702 sim s in TEST-0124 diag20 (six failures, ~117 s each). Retire only that
    goal's specific frontier cluster cells (no radial dead zone), matching the
    existing invalid/zero-progress retirement; transient action-server
    rejections do not retire clusters.
    """
    text = str(reason)
    return text in ("timeout", "stalled") or text.startswith("status ")


def nonfinite_beam_fraction(ranges) -> float:
    """Fraction of LiDAR beams with no finite return (INF/NaN).

    Inside the closed warehouse a horizontal 360-degree scan mostly returns
    walls (at most ~25% INF near a corner because 25 m range < 50 m diagonal).
    At an open doorway to the exterior the open half-plane produces ~50%+ INF
    beams and marks an open boundary (TEST-0060).
    """
    vals = list(ranges)
    if not vals:
        return 0.0
    missing = sum(1 for value in vals if not math.isfinite(float(value)))
    return float(missing) / float(len(vals))


def goal_progress_sufficient(
    new_known_area_m2: float,
    predicted_gain_m2: float,
    *,
    min_progress_m2: float = 0.25,
    predicted_fraction: float = 0.02,
) -> bool:
    """Return True when a completed goal added enough new known area.

    A frontier at an open boundary (LiDAR rays that never return) keeps a large
    virtual gain in the map forever because no new cells are ever observed
    there. Retiring the cluster after a zero/low-progress visit prevents the
    mission from repeating the same viewpoint until the simulated deadline.
    """
    required = max(float(min_progress_m2), float(predicted_fraction) * max(0.0, float(predicted_gain_m2)))
    return float(new_known_area_m2) + 1e-9 >= required


class GoalHysteresis:
    """Keep the current goal unless a challenger stays clearly better."""

    def __init__(self, switch_margin: float = 0.25, confirmations: int = 2) -> None:
        self.switch_margin = float(switch_margin)
        self.confirmations = max(1, int(confirmations))
        self.current_score: float | None = None
        self._streak = 0

    def set_current(self, score: float) -> None:
        self.current_score = float(score)
        self._streak = 0

    def reset(self) -> None:
        self.current_score = None
        self._streak = 0

    def consider(self, challenger_score: float, has_current: bool) -> bool:
        if not has_current or self.current_score is None:
            self._streak = 0
            return True
        threshold = self.current_score + self.switch_margin * abs(self.current_score)
        if float(challenger_score) + _EPS >= threshold:
            self._streak += 1
        else:
            self._streak = 0
        return self._streak >= self.confirmations

    def note_no_challenger(self) -> None:
        """Reset the confirmation streak when an evaluation produced no challenger."""
        self._streak = 0
