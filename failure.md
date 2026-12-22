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
| PASS | 2 |
| FAIL | 0 |
| BLOCKED | 1 |
| NOT RUN | 3 |

## Index

| ID | Date (UTC) | Commit | Host | Plan area | Check | Result |
|---|---|---|---|---|---|---|
| TEST-0001 | 2026-12-22 | n/a (docs baseline) | Windows authoring host | Task 1 / Task 2 — Phase 0 | Simulation bring-up, sensor contract, cuVSLAM tracking gate | BLOCKED |
| TEST-0002 | 2026-12-22 | n/a (docs baseline) | Windows authoring host | Tasks 2–7 | Pure-logic unit checks (initial empty-workspace status) | NOT RUN |
| TEST-0003 | 2026-12-22 | 4b91878 (code on `build/foundation`) | Windows authoring host (local `.venv`, not runtime) | Tasks 2, 3, 4-config, 5, 6-core, 7 | Pure-logic unit tests and static config checks | PASS |
| TEST-0004 | 2026-12-22 | 4b91878 (code on `build/foundation`) | Ubuntu 24.04 runtime host | Tasks 1, 2-ROS, 3-ROS, 4-runtime, 6-ROS, 7-runtime, 8 | ROS 2 build, launches, node integration, Phase 0 gate, acceptance | NOT RUN |
| TEST-0005 | 2026-12-22 | a22a954 (commits 1ee42c3, f006858, a22a954 on `build/foundation`) | Rocky Linux 8.8 authoring host (miniconda Python 3.13; not runtime) | Tasks 1-static/overlay, 2-core, 3, 4-config, 5, 6-core, 7, 8-static | Pure-logic/config suite after bring-up hardening, aligned reference map, and collisions-gate correction | PASS |
| TEST-0006 | 2026-12-22 | a22a954 (code on `build/foundation`) | Ubuntu 24.04 runtime host | Tasks 1, 2-ROS, 3-ROS, 4-runtime, 6-ROS, 7-runtime, 8 | ROS 2 build, launches, overlay/contact/pose bridges, stamped safety chain, Phase 0 gate, acceptance | NOT RUN |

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

### TEST-0005 — Pure-logic/config suite after bring-up hardening and evaluator corrections

- **Date (UTC):** 2026-12-22
- **Result:** PASS
- **Commit:** a22a954 (bring-up fixes 1ee42c3, explorer fixes f006858, evaluator/reference fixes a22a954; branch `build/foundation`)
- **Host:** Rocky Linux 8.8 (Linux 4.18.0-477.10.1.el8_8.x86_64), Python 3.13.12 (miniconda), numpy 2.5.3, scipy 1.17.1, PyYAML 6.0.3, pytest 9.1.1. **Authoring host only; no ROS 2, Gazebo, cuVSLAM, Nav2, or GPU was executed.**
- **Plan area / phase:** Tasks 1 (static and generator output only), 2 (pure core), 3, 4 (config checks), 5, 6 (pure core), 7 (metrics/recorder/reference), 8 (static)
- **Retest of:** TEST-0003 (supersedes its recorder/collisions expectation and expands coverage; see corrections below)
- **Command / check:**
  - `~/miniconda3/bin/python -m pytest -q`
  - `~/miniconda3/bin/python -m compileall -q navsimu_ws/src scripts`
  - `~/miniconda3/bin/python -c "import yaml, pathlib; files=sorted(pathlib.Path('navsimu_ws/src/navsimu_bringup/config').glob('*.yaml')); [yaml.safe_load(p.read_text(encoding='utf-8')) for p in files]; print('yaml OK', len(files), 'files')"`
  - Pinned Clearpath generators (`generate_description`, `generate_launch`, `generate_param`) executed locally against `config/robot.yaml` with a local `ament_index_python`/`apt` shim to verify the generated description, launch files, and parameter files (no ROS runtime involved).
- **Expected:** All pure-logic/config tests pass; every Python source compiles; all bring-up YAML files parse; pinned generators accept `robot.yaml` and emit root-namespace (`/`) configs with `enable_ekf: false`, platform `twist_mux use_stamped: True`, and diff-drive `enable_odom_tf: False`.
- **Actual:** `63 passed in 1.22s`, exit code 0 (explorer 42, bringup 7, eval 14); `compileall` exit code 0; `yaml OK 8 files`; generators exited 0 and produced root-namespace configs with `enable_ekf: false`, `use_stamped: True`, `enable_odom_tf: False`. Reference warehouse map loads with shape `(1004, 604)`, resolution `0.05`, origin `(-15.1, -25.0)`, spawn cell `(500, 302)` FREE with `1.309 m` clearance, reachable mask `433,669` cells at radius `0.35 m`; a perfect run built from the reference passes all five evaluator gates.
- **Evidence:** Inline output above; local evidence files under `runs/test-evidence/` (`pytest-continuation.txt`, `compileall.txt`, `yaml-parse.txt`; git-ignored). Suites covered:
  - `test_localization_core.py` (7): tracking windows, gaps, duplicates, stale decay, depth metres→mm, new `DepthFrameBuffer` pairing/expiry.
  - `test_mapper_core.py` (13), `test_frontier_core.py` (10), `test_mission_core.py` (8, incl. `note_no_challenger` streak reset), `test_map_io.py` (4).
  - `test_safety_config.py` (5): Nav2 map/costmap/controller config, stamped chain flags, twist_mux priorities/remap, collision-monitor chain and zones, lifecycle manager node list.
  - `test_overlay.py` (2): overlay xacro is valid XML, idempotent, adds 10 Hz/720-beam LiDAR, 100 Hz IMU, and chassis+wheel contact sensors on the configured topics; rejects input without `</robot>`.
  - `test_metrics.py` (12): reachable mask, coverage, ATE, start-frame transform, map scores, missing/truncated inputs, CLI exit codes, real reference-map alignment, perfect run against the real reference, missing reference fails coverage without raising.
  - `test_recorder.py` (2): both CSV files created with headers at startup; start-frame pose conversion.
- **Corrections made in this continuation (none are runtime claims):**
  1. **Collisions gate / recorder:** TEST-0003 passed with lazy `collisions.csv` creation and a header-only file failing the gate. That contradicted plan Task 7 Step 2/6 ("creates the files/headers at startup"; header-only file on a collision-free smoke run must give `collisions` PASS) and made a zero-collision acceptance run impossible. Now the recorder creates both files with headers at startup, a header-only `collisions.csv` counts as zero contacts (PASS), and a missing/malformed file fails the gate.
  2. **Robot config:** `config/robot.yaml` used `system.ros2.namespace: ""`, which `clearpath_config` rejects ("Namespace cannot be empty"); changed to `/` (root namespace). Added `platform.enable_ekf: false` so no platform EKF competes with cuVSLAM for `odom → base_link`.
  3. **Bring-up launch:** `sim.launch.py` previously declared `seed` but did not forward it, included `clearpath_gz`'s spawn (no overlay hook), and relayed `/platform/odom/filtered` (absent once the EKF is disabled). Now it stages `robot.yaml`, runs the same generator chain, inserts `attach_overlay.py` (10 Hz 360° LiDAR, 100 Hz IMU, contact sensors), patches a repo-local world copy with the Contact system plugin, forwards `--seed <seed>`, and bridges canonical topics directly (`/sensors/camera_0/{image,depth_image,camera_info}`, `/navsimu/scan_gz`, `/navsimu/imu_gz`, `/platform/odom`).
  4. **Evaluation ground truth:** pose now comes from the robot's `PosePublisher` topic `/model/robot/pose` (poses carry `child_frame_id` after bridging) instead of `/world/<world>/pose/info`, whose bridged `TFMessage` has empty `child_frame_id` values (entity names are lost by `ros_gz_bridge`).
  5. **Stamped command chain:** pinned `clearpath_common` platform `twist_mux` runs `use_stamped: True`, so `/cmd_vel` expects `geometry_msgs/TwistStamped`. Nav2 controller/behavior servers, our `twist_mux`, `nav2_collision_monitor` (`enable_stamped_cmd_vel: true`) and mission recovery now all use `TwistStamped`; `docs/design.md` §3.3 records the amendment.
  6. **Nav2 config nesting:** `collision_monitor` and `lifecycle_manager_navigation` sections in `nav2_params.yaml` were nested twice (parameters would not apply to the nodes); fixed to single-level `ros__parameters`. Fixed `max_on_planning_time` typo to `max_on_approach_iterations`.
  7. **cuVSLAM adapter:** aligned to pinned cuVSLAM v18 API/source: `save_map(folder)` returns a `MapWriteRequest` (`result(timeout)` gives the real outcome), `Slam.Config(max_map_size=0)` keeps all keyframes, explicit Pinhole distortion, frames `camera_0_color_optical_frame`/`imu_0_link`, 100 Hz IMU frequency, and RGB/depth pairing via `DepthFrameBuffer`.
  8. **Mission node:** recovery uses `TwistStamped`; arrival settle also requires at least two fresh `/map` messages; active goals are kept while their viewpoint remains passable even when no alternative frontier exists (only invalid viewpoints are cancelled/blacklisted); planning waits for `/navigate_to_pose` readiness instead of consuming/blacklisting candidates; `/save_map` waits up to 10 simulated seconds for service + reply; terminal state shuts the node down after 1 s.
  9. **Reference map:** populated `navsimu_ws/src/navsimu_eval/reference/warehouse.{pgm,yaml}` from `clearpath_nav2_demos` (`jazzy`, commit `d54a57fc51eef7755606a0c0761e7a47adea60d4`), unchanged; alignment and clearance verified in `reference/README.md`. Added `navsimu.repos` and `navsimu.lock.repos`.
- **Not covered by this pass:** any ROS message/service/action/TF callback, launch file execution, `colcon build`, plugin loading (including overlay sensor/contact SDF behavior after fixed-joint lumping), cuVSLAM calls, Nav2 behavior, Gazebo bridging, or acceptance run. Those are TEST-0006 on the Ubuntu host.
- **Cause / fix:** none (PASS); corrections listed above were source-verified integration fixes.
- **Next step / retest ID:** TEST-0006.

### TEST-0006 — ROS 2 build, launches, Phase 0, and acceptance (after bring-up hardening)

- **Date (UTC):** 2026-12-22
- **Result:** NOT RUN
- **Commit:** a22a954 (code on branch `build/foundation`)
- **Host:** Ubuntu 24.04 runtime host with ROS 2 Jazzy, Gazebo Harmonic, NVIDIA GPU, cuVSLAM wheel (required; not available on the authoring host)
- **Plan area / phase:** Tasks 1, 2 (ROS adapter / Phase 0), 3 (mapper node), 4 (runtime Nav2 + safety chain), 6 (mission node), 7 (recorder + pose relay), 8 (acceptance)
- **Retest of:** TEST-0001 and TEST-0004 (still not executed)
- **Command / check:** Planned sequence from `docs/plan.md` and `README.md`:
  - `vcs import navsimu_ws/src/external < navsimu.repos`; `rosdep install --from-paths navsimu_ws/src --ignore-src -r -y`; `colcon build --base-paths navsimu_ws/src --symlink-install`
  - `colcon test --base-paths navsimu_ws/src --packages-select navsimu_explorer navsimu_bringup navsimu_eval`; `colcon test-result --verbose`
  - Task 1: `ros2 launch navsimu_bringup sim.launch.py headless:=true seed:=11`; `ros2 run navsimu_bringup check_contract.py`; teleop with `TwistStamped` on `/cmd_vel`; `eval_recording.launch.py` pose/contact check
  - Task 2 Phase 0 gate: `localization.launch.py`, `/navsimu/localization/status`, `tf2_echo map base_link`, teleop loop, `/navsimu/localization/save_map`
  - Task 4 runtime Nav2/safety-chain checks (goal success, recovery priority, collision-monitor stop/timeout, TF publisher check)
  - Task 6 smoke: `full_mission.launch.py headless:=true seed:=11 run_dir:=runs/smoke-1 time_limit_s:=45.0` and with `record_eval:=true`
  - Task 8: `python3 scripts/run_acceptance.py --seeds 11 22 33 --out-root runs`
- **Expected:** Build succeeds; launches start; the overlay-generated LiDAR/IMU/contact sensors and both bridges behave as documented; all runtime gates pass and are logged under new IDs as real outputs arrive.
- **Actual:** Not run. The authoring host has no ROS 2 Jazzy, Gazebo, cuVSLAM wheel, or GPU; no Ubuntu runtime host is attached. Every runtime-sensitive item added in a22a954 (launch wiring, xacro overlay and fixed-joint lumping/contact collision names, patched world plugin, `--seed` forwarding, canonical topic names, stamped chain, cuVSLAM v18 calls with the installed wheel version, Nav2 parameters, reference-map coverage on real runs) is unverified until executed on the Ubuntu host.
- **Evidence:** Inline summary only; no runtime output exists. `runs/test-evidence/` holds authoring-host check output only.
- **Cause / fix:** Prerequisites missing: Ubuntu 24.04 runtime host with GPU, ROS 2 Jazzy/Gazebo/Nav2, cuVSLAM wheel matching pinned commit `29de341bf59c8cfce5d6d02c854f465c1eec20e0` (v18.0.0), and (if it differs from the fallback) the supplied robot/environment repositories. Runtime verification must fix any integration defects found.
- **Next step / retest ID:** On the Ubuntu runtime host, run the build and TEST-0006 sequence starting with the Task 1 contract check, then the Phase 0 gate, then the capped smoke run, then acceptance; append each result under a new ID.
