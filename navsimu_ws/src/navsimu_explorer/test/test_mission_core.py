from navsimu_explorer.mission_core import (
    GoalHysteresis,
    MissionEvent,
    MissionFSM,
    MissionState,
    goal_progress_sufficient,
    goal_retirement,
    nonfinite_beam_fraction,
    failure_retires_cluster,
)


def test_happy_path_reaches_finished():
    f = MissionFSM()
    assert f.handle(MissionEvent.SENSORS_READY, 10.0) == MissionState.EXPLORE
    assert f.handle(MissionEvent.GOAL_SENT, 11.0) == MissionState.EXECUTE_GOAL
    assert f.handle(MissionEvent.GOAL_SUCCEEDED, 13.0) == MissionState.EXPLORE
    assert f.handle(MissionEvent.NO_GOAL, 14.0) == MissionState.CLEANUP
    assert f.handle(MissionEvent.CLEANUP_GOAL_SENT, 15.0) == MissionState.EXECUTE_CLEANUP_GOAL
    assert f.handle(MissionEvent.GOAL_FAILED, 17.0) == MissionState.CLEANUP
    assert f.handle(MissionEvent.NO_CLEANUP_GOAL, 18.0) == MissionState.SAVE
    assert f.exit_reason == "FINISHED"
    assert f.handle(MissionEvent.SAVE_DONE, 19.0) == MissionState.FINISHED


def test_deadline_sets_incomplete_and_terminal_outcome():
    f = MissionFSM(time_limit_s=1800.0)
    f.handle(MissionEvent.SENSORS_READY, 100.0)
    assert f.deadline_sim_s == 1900.0
    assert f.handle(MissionEvent.GOAL_FAILED, 150.0) == MissionState.EXPLORE  # ignored event
    assert f.handle(MissionEvent.GOAL_SENT, 1899.5) == MissionState.EXECUTE_GOAL
    assert f.handle(MissionEvent.GOAL_SUCCEEDED, 1900.0) == MissionState.SAVE  # deadline wins
    assert f.exit_reason == "INCOMPLETE"
    assert f.handle(MissionEvent.SAVE_DONE, 1901.0) == MissionState.INCOMPLETE


def test_deadline_event_enters_save_with_incomplete():
    f = MissionFSM(time_limit_s=60.0)
    f.handle(MissionEvent.SENSORS_READY, 0.0)
    f.handle(MissionEvent.GOAL_SENT, 5.0)
    assert f.handle(MissionEvent.DEADLINE_REACHED, 10.0) == MissionState.SAVE
    assert f.exit_reason == "INCOMPLETE"
    assert f.handle(MissionEvent.SAVE_DONE, 11.0) == MissionState.INCOMPLETE


def test_lost_pause_exhaustion_and_recovery():
    f = MissionFSM()
    f.handle(MissionEvent.SENSORS_READY, 0.0)
    f.handle(MissionEvent.GOAL_SENT, 1.0)
    assert f.handle(MissionEvent.LOCALIZATION_LOST, 2.0) == MissionState.PAUSE_RECOVERY
    assert f.handle(MissionEvent.LOCALIZATION_RECOVERED, 3.0) == MissionState.EXPLORE
    f.handle(MissionEvent.GOAL_SENT, 4.0)
    assert f.handle(MissionEvent.LOCALIZATION_LOST, 5.0) == MissionState.PAUSE_RECOVERY
    assert f.handle(MissionEvent.RECOVERY_EXHAUSTED, 15.0) == MissionState.SAVE
    assert f.exit_reason == "FAILED_SAFE"
    assert f.handle(MissionEvent.SAVE_DONE, 16.0) == MissionState.FAILED_SAFE


def test_wait_ignores_lost_and_never_sets_deadline():
    f = MissionFSM(time_limit_s=10.0)
    assert f.handle(MissionEvent.LOCALIZATION_LOST, 0.0) == MissionState.WAIT_FOR_SENSORS
    assert f.deadline_sim_s is None
    assert f.handle(MissionEvent.NO_GOAL, 100.0) == MissionState.WAIT_FOR_SENSORS
    assert f.handle(MissionEvent.SENSORS_READY, 100.0) == MissionState.EXPLORE
    assert f.deadline_sim_s == 110.0


def test_cleanup_success_returns_to_cleanup_then_finishes():
    f = MissionFSM()
    f.handle(MissionEvent.SENSORS_READY, 0.0)
    f.handle(MissionEvent.NO_GOAL, 1.0)
    f.handle(MissionEvent.CLEANUP_GOAL_SENT, 2.0)
    assert f.handle(MissionEvent.GOAL_SUCCEEDED, 3.0) == MissionState.CLEANUP
    assert f.handle(MissionEvent.NO_CLEANUP_GOAL, 4.0) == MissionState.SAVE
    assert f.exit_reason == "FINISHED"


def test_goal_hysteresis_requires_two_confirmations_and_margin():
    h = GoalHysteresis(switch_margin=0.25, confirmations=2)
    assert h.consider(10.0, has_current=False) is True
    h.set_current(10.0)
    assert h.consider(12.4, has_current=True) is False  # < 25% higher; resets streak
    assert h.consider(12.5, has_current=True) is False  # first qualifying challenger
    assert h.consider(12.6, has_current=True) is True  # second consecutive
    h.reset()
    assert h.consider(1.0, has_current=False) is True


def test_goal_hysteresis_no_challenger_resets_streak():
    h = GoalHysteresis(switch_margin=0.25, confirmations=2)
    h.set_current(10.0)
    assert h.consider(12.5, has_current=True) is False  # first qualifying challenger
    h.note_no_challenger()  # a later evaluation found no challenger at all
    assert h.consider(12.6, has_current=True) is False  # streak must restart, not carry over
    assert h.consider(12.7, has_current=True) is True


def test_goal_progress_sufficient_rejects_zero_progress_void_frontier():
    # A 45 m2 virtual-gain open-boundary frontier that adds 0 m2 is retired.
    assert goal_progress_sufficient(0.0, 45.0) is False
    assert goal_progress_sufficient(0.5, 45.0) is False  # needs >= 0.02 * 45 = 0.9 m2
    assert goal_progress_sufficient(0.9, 45.0) is True
    # Small cleanup goals still require the absolute minimum progress.
    assert goal_progress_sufficient(0.1, 0.1) is False
    assert goal_progress_sufficient(0.25, 0.1) is True


def test_nonfinite_beam_fraction_flags_open_boundary():
    assert nonfinite_beam_fraction([]) == 0.0
    assert nonfinite_beam_fraction([1.0, 2.0, float("inf"), float("nan")]) == 0.5
    assert nonfinite_beam_fraction([float("inf")] * 365 + [1.0] * 355) == 365 / 720


def test_goal_retirement_has_no_radial_zone():
    cells = ((1.0, 2.0), (1.5, 2.0), (2.0, 2.0))
    for reason in ("zero-progress", "viewpoint became invalid"):
        result = goal_retirement(reason, (3.0, -4.0), cells)
        assert result["reason"] == reason
        assert result["frontier_cells"] == cells
        assert result["blacklist_xy"] == (3.0, -4.0)
        # No zone/radius keys or values exist: retirement is cluster-only.
        assert set(result) == {"reason", "frontier_cells", "blacklist_xy"}


def test_goal_hysteresis_blocks_diag18_preemption_with_stronger_margin():
    # TEST-0124 diag18: north-strip goal seq 75 (score 16.70) was preempted
    # by a phantom-frontier challenger (score 28.29) under margin 0.25,
    # confirmations 2. With margin 0.75 / confirmations 3 the threshold is
    # 16.70 * 1.75 = 29.225, so 28.29 must not preempt even after 3 replans.
    h = GoalHysteresis(switch_margin=1.25, confirmations=3)
    h.set_current(16.70)
    for _ in range(5):
        assert h.consider(28.29, has_current=True) is False
    # TEST-0126 diag19: the north-opening goal seq 25 (15.40) was preempted
    # by a 27.93 phantom-frontier challenger under margin 0.75; margin 1.25
    # (threshold 15.40*2.25 = 34.65) must block it.
    h.set_current(15.40)
    for _ in range(5):
        assert h.consider(27.93, has_current=True) is False
    # A genuine >2.25x challenger still switches after 3 confirmations.
    assert h.consider(40.0, has_current=True) is False
    assert h.consider(40.0, has_current=True) is False
    assert h.consider(40.0, has_current=True) is True


def test_failure_retires_cluster_only_for_nav2_status_and_timeout():
    # TEST-0129: repeated Nav2 status failures/timeouts in the same unreachable
    # west cluster burned 702 sim s in diag20; status/timeout retire the goal's
    # specific cluster (cluster-only, no radial dead zone). Action-server
    # rejections and result exceptions stay transient (blacklist viewpoint only).
    assert failure_retires_cluster("timeout") is True
    assert failure_retires_cluster("stalled") is True
    assert failure_retires_cluster("status 6") is True
    assert failure_retires_cluster("status 4") is True
    assert failure_retires_cluster("rejected") is False
    assert failure_retires_cluster("action server unavailable") is False
    assert failure_retires_cluster("result exception") is False
    assert failure_retires_cluster("viewpoint became invalid") is False
