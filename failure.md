# Test Results Log

This is the permanent record of every check, pass, failure, blocked test, and retest for this project. It lives with the repository so results travel with the code.

**Important:** tests run on the Ubuntu 24.04 runtime host (ROS 2 Jazzy, Gazebo Harmonic, NVIDIA GPU, cuVSLAM). The Windows authoring machine is not a test host, so nothing in this file should ever be a runtime pass produced there.

## Result words

| Result | Meaning |
|---|---|
| `PASS` | The command was run and its real output met the expected result. |
| `FAIL` | The command was run and the output did not meet the expected result. |
| `BLOCKED` | The check cannot be run yet because a named prerequisite is missing (host, repository, package, earlier phase). |
| `NOT RUN` | The check exists in the plan but has not been attempted yet. |

## Rules for this log

1. Append new entries; never delete or edit an old entry to hide a failure. Retests get a new ID and say which entry they retest.
2. Every result names the date, commit, host, plan task or phase, exact command, expected result, actual result, and evidence.
3. `PASS` and `FAIL` need real command output (key lines plus exit code) or a file under `runs/` that holds it. No summary-only passes.
4. A failure entry also records what was tried, the suspected cause, the fix commit if one exists, and the retest ID.
5. Configuration tuning is logged here with before/after values and the metric that changed.
6. Nothing is marked passed because it "should work". If it was not executed on the right host, it is `BLOCKED` or `NOT RUN`.

## Summary

_Last updated: 2026-12-22_

| Result | Count |
|---|---|
| PASS | 0 |
| FAIL | 0 |
| BLOCKED | 1 |
| NOT RUN | 1 |

## Index

| ID | Date (UTC) | Commit | Host | Plan area | Check | Result |
|---|---|---|---|---|---|---|
| TEST-0001 | 2026-12-22 | n/a (docs baseline) | Windows authoring host | Task 1 / Task 2 — Phase 0 | Simulation bring-up, sensor contract, cuVSLAM tracking gate | BLOCKED |
| TEST-0002 | 2026-12-22 | n/a (docs baseline) | Windows authoring host | Tasks 2–7 | Pure-logic unit checks | NOT RUN |

## Entry template

Copy this block for every new test attempt and add a row to the index and summary.

```markdown
### TEST-NNNN — Short title

- **Date (UTC):**
- **Result:** PASS | FAIL | BLOCKED | NOT RUN
- **Commit:**
- **Host:** (name, OS, GPU if relevant)
- **Plan area / phase:**
- **Retest of:** (ID, or "none")
- **Command / check:**
- **Expected:**
- **Actual:** (key output lines and exit code)
- **Evidence:** (inline output, or path inside this repository such as `runs/...`)
- **Cause / fix:** (for failures and blockers; commit of fix if known)
- **Next step / retest ID:**
```

## Entries

### TEST-0001 — Phase 0 simulation and cuVSLAM gate

- **Date (UTC):** 2026-12-22
- **Result:** BLOCKED
- **Commit:** n/a (docs baseline; implementation not started)
- **Host:** Windows authoring host
- **Plan area / phase:** Task 1 bring-up and Task 2 Phase 0 gate
- **Retest of:** none
- **Command / check:** Not attempted. The planned checks are `scripts/check_contract.py`, `/navsimu/localization/status`, `tf2_echo map base_link`, teleoperated loop in the warehouse, and the cuVSLAM `save_map` service.
- **Expected:** All canonical sensor topics pass the contract check; cuVSLAM reports `TRACKING` around a warehouse loop, publishes finite `map → base_link`, and saves a non-empty `cuvslam_map/`.
- **Actual:** Not run. This machine has no Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, CUDA GPU runtime, or cuVSLAM wheel. The simulation overlay code has not been written yet.
- **Evidence:** This entry only; no runtime output exists.
- **Cause / fix:** Prerequisites missing: runtime host, supplied robot/environment/map repositories, overlay implementation.
- **Next step / retest ID:** On the Ubuntu runtime host, complete Task 1 and Task 2, then run the gate under a new ID. A failed Phase 0 gate blocks mapper and planner validation until fixed.

### TEST-0002 — Pure-logic unit checks

- **Date (UTC):** 2026-12-22
- **Result:** NOT RUN
- **Commit:** n/a (docs baseline)
- **Host:** Windows authoring host (checks not attempted)
- **Plan area / phase:** Tasks 2–7 pure-logic tests (`localization_core`, `mapper_core`, `frontier_core`, `mission_core`, `map_io`, evaluator metrics)
- **Retest of:** none
- **Command / check:** Planned: `pytest navsimu_ws/src/navsimu_explorer/test navsimu_ws/src/navsimu_bringup/test navsimu_ws/src/navsimu_eval/test -v`
- **Expected:** All unit tests pass.
- **Actual:** Not run. No implementation or test files exist yet. This authoring machine is not the runtime test host.
- **Evidence:** This entry only.
- **Cause / fix:** Implementation not started.
- **Next step / retest ID:** Write the core modules and tests from `docs/plan.md`; run on the Ubuntu runtime host (or another host with the allowed Python packages) and log a new ID.
