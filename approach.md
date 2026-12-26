# Approach — In Simple Terms

This explains what we are building, how it works, what is working today, and what is still broken. Exact values and interfaces are in `docs/design.md`; the current recovery plan is `docs/plan-localization-pose-graph.md`; diagrams are in `flowchart.md`.

## What we are building

A wheeled Clearpath J100 robot starts in the centre of a simulated warehouse with no map. It must drive around using only its sensors, visit all reachable space, and stop with a finished 2D occupancy map and cuVSLAM visual map saved.

We use Gazebo and Clearpath's simulator for the warehouse and robot, cuVSLAM for camera-based localization, and Nav2 for driving. We wrote the explorer: it records what has been seen, decides where to look next, and decides when to stop.

## Current status (2026-12-26)

**Working**

- Full stack runs end to end: warehouse + J100 sensor overlay, cuVSLAM adapter, occupancy mapper, frontier planner, mission state machine, Nav2 + safety chain, evaluator, map PNG and replay video.
- **93 unit/config tests pass** locally without ROS/Gazebo.
- Robots complete runs with **0 collisions**, both native and occupancy maps saved, and required map/replay outputs generated.
- Best results so far: coverage **82.45%** (need ≥95%), ATE **0.395 m** (need ≤0.25 m).

**Current blocker**

- Long-run localization is unreliable. Over ~1900 simulated seconds, cuVSLAM raw visual odometry drifts about **4.77 m**, and SLAM loop closures sometimes create **~8–10 m false map jumps**. Those jumps warp the map: the robot covered the warehouse in ground truth, but the final map was distorted, so coverage dropped to **71.6–77.1%** and ATE rose to **2.35–2.59 m**.
- Capping simulation speed at **RTF 0.15** fixed frame starvation, but did not stop the false map jumps. Every supported cuVSLAM 17.0.1 setting was tested; none passes live acceptance.
- Acceptance is still **0/3 seeds passing**. `v0.1.0` is **not tagged**.

**Proposed next step**

Add one **planar pose-graph smoother** inside the cuVSLAM adapter. It combines cuVSLAM visual odometry, gated cuVSLAM SLAM observations, wheel-odometry relative motion, and planar IMU yaw rate; rejects implausible loop closures; and publishes a continuous, rate-limited `map → odom` correction. cuVSLAM remains the only visual SLAM and only TF owner. The plan is `docs/plan-localization-pose-graph.md`; GPU-side Task 1 tooling has started (`/navsimu/wheel_odom` added to diagnostic bag recording and production cuVSLAM reset to asynchronous SLAM). The remaining design amendment and pose-graph implementation follow that plan; gates stay unchanged.

## Six separate jobs

Each part owns one question so two parts never disagree.

| Question | Who answers it | Why |
|---|---|---|
| What does the warehouse and robot look and feel like? | Gazebo Harmonic + `clearpath_simulator` (`clearpath_gz`) | Provides the warehouse, J100 robot, physics, and simulated sensors. |
| Where is the robot? | cuVSLAM (through our adapter) | Camera tracking plus visual SLAM; it is the only localization/TF authority. Wheel odometry and IMU are not pose authorities. |
| What is free, blocked, or unknown? | Our occupancy mapper | cuVSLAM's map is visual landmarks, not a floor plan. The mapper turns 2D LiDAR readings into a grid. |
| Where to explore next, and when to stop? | Our frontier planner + mission state machine | cuVSLAM and Nav2 do not know what is unexplored or when exploration is complete. |
| How to drive there safely? | Nav2 + `twist_mux` + collision monitor | Nav2 plans and follows paths; the safety chain arbitrates commands and stops for obstacles. |
| Did the run succeed? | Separate offline evaluator | Compares the saved map/path with ground truth. The robot never sees the reference map or ground truth. |

## How one run works

1. **Start.** The robot spawns at the warehouse centre, which becomes `(0,0,0)` in its own `map` frame. It is given only the outer warehouse rectangle (`x ∈ [-15.1, 15.1]`, `y ∈ [-25.0, 25.2]` m; 30.2 × 50.2 m), not the interior layout. Cells outside that rectangle are clipped to blocked so the open doorway cannot lead into endless exterior exploration.
2. **Sensors.** A front RGB-D camera, 360° 2D LiDAR (10 Hz, 720 beams, 25 m), IMU, wheel odometry, and `/clock` feed the robot stack. All timestamps are simulated time. The simulation runs **non-headless** with `real_time_factor: 0.15` so camera frames are delivered without starving the single-core adapter.
3. **Localization.** cuVSLAM runs **RGB-D-only** (the IMU is bridged but not fed into cuVSLAM, because cuVSLAM 17.0.1's RGB-D + IMU timing has a known per-frame error). It publishes raw visual odometry, a visual SLAM pose, status (`INITIALIZING` → `TRACKING` / `LOST`), and owns `map → odom → base_link`. A startup keyframe gate holds TF and motion until a strong first keyframe is committed at rest.
4. **Mapping.** The occupancy mapper takes each LiDAR scan at its scan timestamp, uses the corrected pose, and updates 5 cm log-odds cells: cells crossed by a ray gain free evidence, the hit cell gains occupied evidence, and unseen cells stay unknown. Free rays stop 0.10 m before a measured endpoint so localization jitter cannot erase thin obstacles. The published `/map` is clipped to the warehouse envelope.
5. **Frontiers.** A **frontier** is a known-free cell touching an unknown cell — the edge of what the robot knows. Touching frontier cells form a cluster. The planner finds clusters, proposes safe reachable viewpoints on a 0.5 m lattice, and scores each by:
   - expected new area from a virtual 360° scan (unknown cells hit), minus
   - travel distance and tight-clearance penalty.
6. **Goal execution.** The best goal goes to Nav2 (`NavigateToPose`). Nav2 uses a global costmap from `/map` and a local costmap from the live LiDAR scan. Motion passes through `twist_mux` (recovery priority) and `nav2_collision_monitor` before `/cmd_vel`. The controller is RotationShim wrapping DWB so the robot can rotate in place out of 180° path deadlocks.
7. **After a goal.** On arrival, wait 1 s for the map to settle. If the goal added less known interior area than `max(0.25 m², 0.02 × predicted gain)`, retire only that frontier cluster's cells and blacklist that viewpoint for 1 m. If a viewpoint becomes invalid before arrival, retire its cluster and blacklist the viewpoint. **No 12 m radial dead zone is used**; nearby valid interior frontiers stay eligible. Productive goals continue normally.
8. **Tracking loss.** If cuVSLAM reports `LOST`, cancel the goal, stop, allow a bounded recovery window (up to 60 simulated seconds; gentle in-place rotation for up to 90° with collision monitoring). If tracking returns, resume exploration; otherwise save partial maps and end `FAILED_SAFE`.
9. **Stopping.** Normal planning ends when no reachable, non-retired frontier yields a valid goal. The mission then runs **one cleanup pass** with smaller thresholds (clusters ≥1 cell, gain ≥0.1 m²), attempting each leftover viewpoint at most once. When cleanup finds nothing, it enters `SAVE` and ends **`FINISHED`**.
10. **Saving.** `SAVE` writes the occupancy map (`map.pgm`/`map.yaml`), calls cuVSLAM's native `save_map`, writes `trajectory.csv` and `summary.json`. The offline harness renders `map.png` and `replay.mp4`. A simulated-time cap of 1800 s ends unfinished runs as `INCOMPLETE`; that is not a success.

## Why these choices

### Why a wheeled robot and not NaVILA?

The linked paper, **NaVILA**, is for a legged robot following a language instruction such as “go to the kitchen”. It chooses short moves and a walking policy executes them. It does not know what parts of a warehouse are still unexplored or when coverage is complete, and its locomotion policy is for legs, not a wheeled Clearpath. We borrow its useful idea — **slow planning separate from fast control** — not the model.

### Why RGB-D only, not camera + IMU, in cuVSLAM?

cuVSLAM 17.0.1's experimental RGB-D + IMU mode has a timing error between 30 Hz frames and 100 Hz IMU samples; recorded-data tests showed position glitches while driving. RGB-D-only gave centimetre-level accuracy on clean short data. The IMU remains available for diagnostics and for the proposed planar pose-graph smoother as a yaw-rate constraint, but is not put into the cuVSLAM rig in production.

### Why an RGB-D camera, a 2D LiDAR, and an IMU?

- **RGB-D camera:** pictures plus depth for cuVSLAM and visual features.
- **2D LiDAR:** clean wall/shelf distances for the occupancy grid and live obstacle avoidance.
- **IMU:** yaw-rate/gravity information; currently bridged/recorded, and proposed as a relative yaw constraint in the pose-graph smoother.
- **Wheel odometry:** currently diagnostics; proposed as a relative planar-motion constraint in the smoother. It is never allowed to publish a competing pose/TF.

### Why cuVSLAM and still our own occupancy map?

cuVSLAM answers “where am I?” with visual poses and landmarks. Nav2 and the frontier planner need a grid saying free, blocked, or unknown, so we build that from LiDAR. Only one localization pipeline exists; adding a second SLAM would give two conflicting position opinions.

### Why the warehouse envelope, and why no radial dead zones?

The open doorway initially let the planner treat unbounded exterior space as unexplored warehouse. An early fix added 12 m circular dead zones around problem viewpoints, but those circles also blocked valid interior/perimeter frontiers, capping coverage in attempt 20. Now the known outer envelope clips exterior cells to blocked in `/map` and planning, so only the specific frontier cells of an unproductive or invalid goal are retired. This was verified in pure tests and implemented in the recovery branch.

### Why non-headless and RTF 0.15?

Gazebo's sensors still need rendering in headless mode, so headless is not a free GPU saving. On the shared GPU cluster, uncapped simulation ran faster than the adapter could process camera frames; frames dropped, cuVSLAM lost tracking, and results became noisy. Running non-headless over the cluster display with `real_time_factor: 0.15` paced frames to about 4.5 RGB-D pairs per second wall, eliminating frame starvation. It did not cure the false loop closures; that is a localization-algorithm problem.

### Why the acceptance numbers?

- **Coverage ≥95%** of reference reachable free space.
- **ATE RMSE ≤0.25 m** against ground truth.
- **0 collisions**, `FINISHED`, both maps loadable, `map.png` + `replay.mp4`.
- Three seeds (`11`, `22`, `33`) must **all** pass, run sequentially without shared CPU contention.

The robot cannot measure the 95% number itself; an offline evaluator does, using the reference map and a physical footprint radius (0.31 m) measured from the robot collision geometry. The radius is not tuned to make coverage look better.

## When does the robot stop?

The robot stops when **no reachable, unretired interior frontier yields a safe goal after one cleanup pass**. In plain terms: every boundary between known-free interior space and unknown interior space has either been visited or explicitly retired; exterior space beyond the warehouse envelope is blocked, not a target; and unknown pockets completely enclosed by obstacles are not frontiers.

This is not proof that 95% of true coverage was reached. If the map is warped by localization errors, the robot can think it is finished while the saved map covers less real area. That is exactly what happened in attempts 20–22.

## Why the current plan changes localization

The measured evidence shows the exploration plan, mapper, and safety chain work, but they receive a map that sometimes warps:

- raw visual odometry drifts ~4.77 m over ~1900 s;
- async SLAM sometimes accepts a false loop closure and shifts the map ~8–10 m;
- synchronous SLAM fixes some replay error but blocks the live adapter and causes hundreds of tracking losses;
- cuVSLAM 17.0.1 does not expose loop-closure rejection or external wheel/IMU pose factors.

The proposed plan (`docs/plan-localization-pose-graph.md`) adds one **planar pose-graph smoother** inside the adapter:

- nodes every 0.5 m or 1 s simulated, state `(x, y, yaw)` on the flat warehouse floor;
- relative factors from cuVSLAM visual odometry, wheel odometry, and IMU yaw rate;
- cuVSLAM SLAM pose observations accepted only when consistent with the graph prediction; false 10 m closures rejected;
- smoothed `map → odom` correction rate-limited so the mapper/Nav2 never see a sudden multi-metre jump.

Gates, seed count, sensor isolation, and single visual SLAM stay unchanged. Implementation waits for approval, then proceeds through tests, offline replay validation (ATE ≤0.25 m, no tracking cascade or unphysical jumps), one live seed, and three sequential acceptance seeds before `v0.1.0`.

## How we know it works

A full warehouse run passes only if all of these hold:

- it ends `FINISHED` because exploration and cleanup completed, not due to crash/timeout;
- at least **95%** of reachable free reference area is known-free in the final map;
- **0 collisions**;
- both maps saved and loadable;
- ATE RMSE **≤0.25 m**;
- `map.png` and `replay.mp4` produced.

The evaluator is offline and never connected to the robot stack. Every unit test, replay, live run, and failure is recorded in `failure.md`.

## What we are not building

- No second SLAM system; cuVSLAM stays the only visual SLAM.
- No new path planner or motor controller; Nav2 does that.
- No language model/VLA in the robot loop.
- No ground truth or reference map supplied to any robot-stack node (only the outer warehouse envelope).
- No radial dead-zone shortcut for exterior space.
- No 3D reconstruction or shelf labelling in this version.
- No moving-obstacle memory; shelves and people are static in this version, while live LiDAR protects against unmapped obstacles.

## Where to read more

- `flowchart.md` — system, mission, localization, and acceptance flowcharts.
- `rules.md` — project boundaries and working rules.
- `docs/design.md` — exact interfaces, parameters, and gates.
- `docs/plan-localization-pose-graph.md` — proposed next localization plan.
- `docs/acceptance-recovery-b3-report.md` — why the previous recovery stopped.
- `failure.md` — permanent append-only test record.
