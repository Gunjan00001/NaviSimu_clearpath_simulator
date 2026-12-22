# NaviSimu — Warehouse Exploration with Clearpath and cuVSLAM

A wheeled Clearpath robot starts at the centre of a simulated warehouse with no map, explores every reachable area using only its sensors, and stops with a finished 2D occupancy map and cuVSLAM visual map saved.

**Status:** design and implementation plan are written; implementation has not started. Runtime testing has not been run on this machine and will happen on the Ubuntu 24.04 + NVIDIA GPU host. See `failure.md`.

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
- **Authoring host:** this Windows machine. It is used to write and review files only. Do not run or claim ROS 2, Gazebo, cuVSLAM, Nav2, or acceptance tests here.

## Localization rule

Everything related to this project stays inside this folder. External repositories are read-only inputs pinned under `navsimu_ws/src/external/` and are never edited. Generated outputs go under `runs/`. See `rules.md` §1.

## Planned repository layout

```text
rules.md, approach.md, failure.md, README.md
docs/
  design.md                 agreed design
  plan.md                   implementation plan
navsimu_ws/src/
  navsimu_bringup/          launch, robot overlay, Nav2, safety chain, config
  navsimu_explorer/         cuVSLAM adapter, mapper, frontier planner, mission node
  navsimu_eval/             ground-truth recorder, metrics, evaluator
  external/                 pinned third-party repos (git-ignored, never edited)
scripts/                    acceptance harness
runs/                       run outputs and test evidence (git-ignored)
```

## Next step

On the Ubuntu runtime host, after the supplied robot/environment/map repositories are available, start at Task 1 in `docs/plan.md`: pin the repositories, bring up the warehouse robot at the centre with the canonical sensor topics, and run the contract check. Log the result in `failure.md`.
