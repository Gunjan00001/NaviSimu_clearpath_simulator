# Test Results Log

This is the permanent record of every check, pass, failure, blocked test, and retest for this project. It lives with the repository so results travel with the code.

**Important:** ROS 2, Gazebo, cuVSLAM, Nav2, and acceptance tests run only on the Ubuntu 24.04 runtime host (ROS 2 Jazzy, Gazebo Harmonic, NVIDIA GPU, cuVSLAM). The Windows authoring machine is not a runtime test host, so nothing in this file is a runtime pass produced there. Pure-logic unit tests (NumPy/SciPy functions and config checks with no ROS/Gazebo) may run locally in the repo's `.venv`; they are labeled with the authoring host and never count as runtime validation.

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
6. Nothing is marked passed because it "should work". A runtime check not executed on the Ubuntu host is `BLOCKED` or `NOT RUN`. A pure-logic unit check is a valid `PASS` only when the exact command, host, and output are recorded and it does not claim ROS/Gazebo/cuVSLAM validation.

## Summary

_Last updated: 2026-12-22_

| Result | Count |
|---|---|
| PASS | 1 |
| FAIL | 0 |
| BLOCKED | 1 |
| NOT RUN | 2 |

## Index

| ID | Date (UTC) | Commit | Host | Plan area | Check | Result |
|---|---|---|---|---|---|---|
| TEST-0001 | 2026-12-22 | n/a (docs baseline) | Windows authoring host | Task 1 / Task 2 — Phase 0 | Simulation bring-up, sensor contract, cuVSLAM tracking gate | BLOCKED |
| TEST-0002 | 2026-12-22 | n/a (docs baseline) | Windows authoring host | Tasks 2–7 | Pure-logic unit checks (initial empty-workspace status) | NOT RUN |
| TEST-0003 | 2026-12-22 | 4b91878 (code on `build/foundation`) | Windows authoring host (local `.venv`, not runtime) | Tasks 2, 3, 4-config, 5, 6-core, 7 | Pure-logic unit tests and static config checks | PASS |
| TEST-0004 | 2026-12-22 | 4b91878 (code on `build/foundation`) | Ubuntu 24.04 runtime host | Tasks 1, 2-ROS, 3-ROS, 4-runtime, 6-ROS, 7-runtime, 8 | ROS 2 build, launches, node integration, Phase 0 gate, acceptance | NOT RUN |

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

### TEST-0003 — Pure-logic unit tests and static config checks

- **Date (UTC):** 2026-12-22
- **Result:** PASS
- **Commit:** 4b91878 (code on branch `build/foundation`; log and `pytest.ini` committed next)
- **Host:** Windows authoring host, Python 3.14.3 in repo-local `.venv` (numpy 2.5.5, scipy 1.18.1, pyyaml 6.0.5, pytest 9.2.0). **Not the runtime host; no ROS 2, Gazebo, cuVSLAM, or Nav2 was executed.**
- **Plan area / phase:** Tasks 2, 3, 4 (config checks only), 5, 6 (pure core + map I/O), 7 (metrics, recorder file writer, evaluator CLI)
- **Retest of:** TEST-0002 (first actual execution of the pure-logic suite)
- **Command / check:**
  - `.\.venv\Scripts\python -m pytest -q`
  - `.\.venv\Scripts\python -m compileall -q navsimu_ws/src scripts`
  - `.\.venv\Scripts\python -c "import yaml, pathlib; files=list(pathlib.Path('navsimu_ws/src/navsimu_bringup/config').glob('*.yaml')); [yaml.safe_load(p.read_text(encoding='utf-8')) for p in files]; print('yaml OK', len(files), 'files')"`
- **Expected:** All pure-logic tests pass; every Python source file compiles; every bring-up YAML file parses.
- **Actual:** `53 passed in 0.73s`, exit code 0; `compileall` exit code 0; `yaml OK 8 files`.
- **Evidence:** Inline command output above from the session. Suites covered:
  - `test_localization_core.py` (5 tests): localization health windows, duplicate/out-of-order stamps, stale decay, depth metres→mm.
  - `test_mapper_core.py` (13 tests): free/occupied evidence, range limits, conservative coarsening, correction thresholds/accumulation, grid rigid shift, grid growth.
  - `test_frontier_core.py` (10 tests): open-room goal, closed-room termination, unreachable frontier, score, ray-cast gain (0.48 m²), no corner cutting, shortest paths, blacklist, cleanup thresholds, planning-grid build.
  - `test_mission_core.py` (7 tests): FSM happy path, deadlines, localization pause/recovery/failure, cleanup return, hysteresis.
  - `test_map_io.py` (4 tests): PGM/YAML roundtrip, row flip, PGM comments, invalid input rejection.
  - `test_safety_config.py` (3 tests): Nav2 map/controller/costmap config, twist_mux priorities/remap, collision-monitor chain and zones.
  - `test_metrics.py` (9 tests): reachable mask, coverage, ATE, start-frame transform, map scores, missing-input gates, CLI exit codes.
  - `test_recorder.py` (2 tests): lazy `collisions.csv` creation (absent contact stream must fail the gate), start-frame pose conversion.
- **Not covered by this pass:** Any ROS message/service/action callback, launch file execution, `colcon build`, plugin loading, cuVSLAM API call, Nav2 behaviour, Gazebo sensor/contact bridge, or acceptance run. Those require TEST-0004 on the Ubuntu host.
- **Cause / fix:** none.
- **Next step / retest ID:** Rerun the same pure-logic command on the Ubuntu runtime host as part of TEST-0004.

### TEST-0004 — ROS 2 build, launches, Phase 0, and acceptance

- **Date (UTC):** 2026-12-22
- **Result:** NOT RUN
- **Commit:** 4b91878 (code on branch `build/foundation`)
- **Host:** Ubuntu 24.04 runtime host with ROS 2 Jazzy, Gazebo Harmonic, NVIDIA GPU, cuVSLAM wheel (required; not this authoring host)
- **Plan area / phase:** Tasks 1, 2 (ROS adapter / Phase 0), 3 (mapper node), 4 (runtime Nav2 + safety chain), 6 (mission node), 7 (recorder + pose relay), 8 (acceptance)
- **Retest of:** TEST-0001 (not yet executed)
- **Command / check:** Planned sequence from `docs/plan.md`:
  - `rosdep install --from-paths navsimu_ws/src --ignore-src -r -y`
  - `colcon build --base-paths navsimu_ws/src --symlink-install`
  - `colcon test --base-paths navsimu_ws/src --packages-select navsimu_explorer navsimu_bringup navsimu_eval`; `colcon test-result --verbose`
  - Task 1 contract check (`check_contract.py`) and evaluation-recording contact/pose check
  - Task 2 Phase 0 cuVSLAM tracking + save-map gate (`/navsimu/localization/status`, `tf2_echo map base_link`)
  - Task 4 navigation/safety-chain runtime checks
  - Task 6 capped smoke run (`time_limit_s:=45.0`, `record_eval:=true`)
  - Task 8 `scripts/run_acceptance.py --seeds 11 22 33 --out-root runs`
- **Expected:** Build succeeds; launches start; all runtime gates pass and are logged under new IDs as real outputs arrive.
- **Actual:** Not run. This machine has no ROS 2 Jazzy, Gazebo, cuVSLAM wheel/GPU runtime. Supplied robot/environment/map repositories and the aligned reference map (`navsimu_ws/src/navsimu_eval/reference/warehouse.yaml`) are still missing. ROS nodes, launch files, `sim.launch.py` relay names, `eval_recording.launch.py` Gazebo topics, the provisional `robot.yaml`, and the seed forwarding path are written but runtime-unverified.
- **Evidence:** Inline summary only; no runtime output exists. Four bring-up YAML files parse and launch files compile (TEST-0003), which does not prove ROS launch or plugin correctness.
- **Cause / fix:** Prerequisites missing: Ubuntu runtime host, supplied repositories, cuVSLAM wheel, real reference map. Runtime validation must fix any integration defects found (especially canonical sensor relays, depth encoding, pose/contact evaluation bridges, Nav2 plugin parameters, and seed handling).
- **Next step / retest ID:** On the Ubuntu runtime host, run the build and Phase 0 gate first, then the capped smoke run, then acceptance; append each result under a new ID.
