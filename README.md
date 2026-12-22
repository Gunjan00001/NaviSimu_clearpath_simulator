# NaviSimu — Warehouse Exploration with Clearpath and cuVSLAM

A wheeled Clearpath robot starts at the centre of a simulated warehouse with no map, explores every reachable area using only its sensors, and stops with a finished 2D occupancy map and cuVSLAM visual map saved.

**Status (branch `build/foundation`):** foundation code is written for all three packages: pure mapper/frontier/mission/evaluator logic with 53 passing local unit tests (`failure.md` TEST-0003), ROS node sources, Nav2/safety configs, launch files, a provisional J100 robot overlay, and the acceptance harness. Runtime integration, Phase 0 cuVSLAM tracking, and acceptance runs have **not** been run yet and are blocked on the Ubuntu 24.04 + NVIDIA GPU host, the supplied robot/environment/map repositories, and the real reference map (`failure.md` TEST-0001, TEST-0004).

## Start here

1. **`rules.md`** — project boundaries, localization rule, architecture constraints, coding and release rules. Read before changing anything.
2. **`approach.md`** — the whole approach in plain language.
3. **`docs/design.md`** — agreed design: components, topics, algorithm, numbers, failure handling, and acceptance gates.
4. **`docs/plan.md`** — eight ordered implementation tasks with tests.
5. **`failure.md`** — permanent log of every test pass, failure, blocker, and retest.

## The approach in one paragraph

cuVSLAM says where the robot is and owns the map-to-robot coordinate chain. A custom mapper turns 2D LiDAR scans into a grid of free, blocked, and unknown cells. A custom frontier planner finds the edge between known and unknown space, scores reachable viewpoints by how much new area they could reveal minus travel cost and tightness, and sends the best one to Nav2. Nav2 drives there through a `twist_mux` and collision-monitor safety chain. When no reachable frontier remains after one cleanup pass, the mission saves both maps and stops. A separate offline evaluator compares the run with ground truth; the robot never sees ground truth.

## Runtime and authoring machines

- **Runtime host:** native Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, NVIDIA GPU, cuVSLAM.
- **Authoring host:** this Windows machine. ROS 2, Gazebo, cuVSLAM, Nav2, and acceptance tests are never run or claimed here. Pure-logic unit tests may run in the repo-local `.venv` and are logged with the authoring host named.

## Localization rule

Everything related to this project stays inside this folder. External repositories are read-only inputs pinned under `navsimu_ws/src/external/` and are never edited. Generated outputs go under `runs/`. See `rules.md` §1.

## Repository layout

```text
rules.md, approach.md, failure.md, README.md
docs/
  design.md                 agreed design
  plan.md                   implementation plan
navsimu_ws/src/
  navsimu_bringup/          launch, provisional robot.yaml, Nav2, safety chain, config
  navsimu_explorer/         cuVSLAM adapter, mapper, frontier planner, mission node, tests
  navsimu_eval/             ground-truth recorder, metrics, evaluator, tests
  external/                 pinned third-party repos (git-ignored, never edited)
scripts/                    acceptance harness
runs/                       run outputs and test evidence (git-ignored)
clearpath_setup/            repo-local Clearpath generated files (git-ignored)
```

## Local pure-logic checks (authoring host)

```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install numpy scipy pyyaml pytest
.\.venv\Scripts\python -m pytest -q
```

These checks cover pure logic and config structure only. They do not execute ROS 2, Gazebo, cuVSLAM, or Nav2.

## Next step on the Ubuntu runtime host

1. Copy the supplied robot configuration into `clearpath_setup/robot.yaml` (or replace `navsimu_ws/src/navsimu_bringup/config/robot.yaml`) and remove the provisional fallback once the actual robot repo arrives.
2. Pin/import the supplied repositories and build: `rosdep install --from-paths navsimu_ws/src --ignore-src -r -y` then `colcon build --base-paths navsimu_ws/src --symlink-install`; source `navsimu_ws/install/setup.bash`.
3. Run Task 1: copy `config/robot.yaml` to `clearpath_setup/robot.yaml`, launch `sim.launch.py`, confirm the canonical sensor relays and depth encoding, add the chassis contact sensor/pose bridge for `eval_recording.launch.py`, and run `ros2 run navsimu_bringup check_contract.py`. Fix relay topics if Clearpath's generated names differ.
4. Run Task 2 Phase 0 with the cuVSLAM wheel installed; log results in `failure.md` before trusting later phases.
5. Populate `navsimu_ws/src/navsimu_eval/reference/warehouse.yaml` + `.pgm` per its README, then run the capped smoke mission, Nav2 safety checks, and `python3 scripts/run_acceptance.py --seeds 11 22 33 --out-root runs`.
6. Log every runtime pass/fail in `failure.md` with real output; only then tag `v0.1.0`.
