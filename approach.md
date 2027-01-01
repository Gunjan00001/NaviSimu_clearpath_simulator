# Approach — In Simple Terms

This explains what was built, how it works, and the final verified result. Exact values and interfaces are in `docs/design.md`; diagrams are in `flowchart.md`; every test and failure is recorded in `failure.md`.

## What we built

A wheeled Clearpath J100 robot starts in the centre of a simulated warehouse with no map. It must drive around using only its sensors, visit all reachable space, and stop with a finished 2D occupancy map and cuVSLAM visual map saved.

We use Gazebo and Clearpath's simulator for the warehouse and robot, cuVSLAM for camera-based localization, and Nav2 for driving. We wrote the explorer: it records what has been seen, decides where to look next, and decides when to stop.

## Final status (2027-01-01)

**Release `v0.1.0` — acceptance passed 3/3 seeds.** Annotated tag `v0.1.0` is on `build/foundation` at `6db9147`; 139 unit/config tests pass.

| Seed | Terminal | Coverage (≥95%) | ATE RMSE (≤0.25 m) | Collisions | Losses | Test |
|---|---|---:|---:|---:|---:|---|
| 11 | FINISHED | **99.9894%** | **0.1166 m** | 0 | 0 | TEST-0150 |
| 22 | FINISHED | **99.9961%** | **0.1062 m** | 0 | 0 | TEST-0151 |
| 33 | FINISHED | **96.0668%** | **0.0982 m** | 0 | 0 | TEST-0152 |

- All three sequential non-headless runs saved both maps, `map.png`, `replay.mp4`, and passed every gate.
- The held-out oldbag replay passed with final settings: **ATE 0.2341 m**, tracking **0.9999**, 207 accepted / 1,668 rejected SLAM candidates, limiter respected (TEST-0153).
- Full outputs are archived in `docs/acceptance/attempt23/`; progress charts are in `docs/progress/`.

**What made the difference**

- A single **planar pose-graph smoother** inside the cuVSLAM adapter rejects inconsistent SLAM observations and rate-limits map corrections.
- The mapper never warps the fixed map on corrections and keeps obstacle hits persistent.
- Obstacle-halo sealing and a **bounded** cleanup pass (≥3 cells, ≥1.5 m²) prevent endless tiny cleanups while catching meaningful leftovers.
- Viewpoints are ranked by distance to the frontier, not to the robot, so distant unexplored wings are not hidden.
- Failed, timed-out, stalled, or invalid goals retire only their frontier cluster; no radial dead zones are used.
- Real Clearpath posts support the camera and LiDAR instead of floating offsets.

## Six separate jobs

Each part owns one question so two parts never disagree.

| Question | Who answers it | Why |
|---|---|---|
| What does the warehouse and robot look like? | Gazebo Harmonic + `clearpath_simulator` (`clearpath_gz`) | Provides the warehouse, J100 robot, physics, and simulated sensors. |
| Where is the robot? | cuVSLAM + our planar pose-graph smoother, both inside our adapter | RGB-D visual tracking/SLAM plus wheel/gyro factors; the adapter is the only localization and TF authority. |
| What is free, blocked, or unknown? | Our occupancy mapper | cuVSLAM's map is visual landmarks, not a floor plan. The mapper turns 2D LiDAR readings into a grid. |
| Where to explore next, and when to stop? | Our frontier planner + mission state machine | cuVSLAM and Nav2 do not know what is unexplored or when exploration is complete. |
| How to drive there safely? | Nav2 + `twist_mux` + collision monitor | Nav2 plans and follows paths; the safety chain arbitrates commands and stops for obstacles. |
| Did the run succeed? | Separate offline evaluator | Compares the saved map/path with ground truth. The robot never sees the reference map or ground truth. |

## How one run works

1. **Start.** The robot spawns at the warehouse centre, which becomes `(0,0,0)` in its own `map` frame. It is given only the outer warehouse rectangle (`x ∈ [-15.1, 15.1]`, `y ∈ [-25.0, 25.2]` m; 30.2 × 50.2 m), not the interior layout. Cells outside that rectangle are clipped to blocked so the open doorway cannot lead into endless exterior exploration.
2. **Sensors.** A front RGB-D camera (640×480 @ 30 Hz), 360° 2D LiDAR (10 Hz, 720 beams, 25 m), IMU, wheel odometry, and `/clock` feed the robot stack. Real Clearpath post mounts support the camera (0.20 m post) and LiDAR (0.25 m post) with zero offsets on the post tops. All timestamps are simulated time. The simulation runs **non-headless** with `real_time_factor: 0.15` so camera frames are delivered without starving the single-core adapter.
3. **Localization.** cuVSLAM runs **RGB-D-only** (the IMU is not fed into cuVSLAM, because cuVSLAM 17.0.1's RGB-D + IMU mode has a frame-timing error). The adapter receives RGB-D at a deterministic 15 Hz (`rgb_stride: 2`) for headroom at RTF 0.15. Inside the adapter, a single **planar pose-graph smoother** fuses visual-odometry increments, wheel-odometry increments, gyro yaw rate, and gated cuVSLAM SLAM observations. SLAM candidates are accepted only if they pass both the graph gate and independent dead-reckoned consistency checks; false multi-metre closures are rejected. The published `map → odom` correction is rate-limited, so the mapper and Nav2 never see a sudden jump. The adapter remains the only publisher of `map → odom → base_link`; a startup keyframe gate holds TF and motion until a strong first keyframe is committed at rest.
4. **Mapping.** The occupancy mapper takes each LiDAR scan at its scan timestamp and inserts it at the live `map → scan` pose in the fixed `map` frame. It updates 5 cm log-odds cells: cells crossed by a ray gain free evidence, the hit cell gains occupied evidence, and unseen cells stay unknown. Free rays stop 0.15 m before a measured endpoint so localization jitter cannot erase thin obstacles; obstacle evidence is persistent and the map grid is **never warped** when `map → odom` corrections arrive. Obstacle halos/speckle are sealed from frontier selection. The published `/map` is clipped to the warehouse envelope.
5. **Frontiers.** A **frontier** is a known-free cell touching an unknown cell — the edge of what the robot knows. Touching frontier cells form a cluster. Normal exploration needs clusters of ≥3 cells and ≥0.5 m² predicted gain. The planner proposes safe reachable viewpoints on a 0.5 m lattice with line of sight to the cluster, prioritises candidates closer to the frontier, and scores each by:
   - expected new area from a virtual 360° scan (72 rays, 12 m, uncapped), minus
   - `0.20 × path distance`, minus
   - `0.50 × clearance shortfall` below 0.80 m.

   Viewpoints need 0.60 m clearance; those meeting a buffered 0.85 m threshold are preferred, with fallback to 0.60 m in tight spaces. A viewpoint can be blacklisted for 1 m after a failed goal.
6. **Goal execution.** The best goal goes to Nav2 (`NavigateToPose`). Nav2 uses a global costmap from `/map` and a local costmap from the live LiDAR scan. Motion passes through `twist_mux` (recovery priority) and `nav2_collision_monitor` before `/cmd_vel`. The controller is RotationShim wrapping DWB so the robot can rotate in place out of 180° path deadlocks. Goal hysteresis requires a competing goal to beat the current one by 25% on three consecutive evaluations (`switch_margin: 1.25`, `switch_confirmations: 3`) before switching.
7. **After a goal.** On arrival, wait 1 s for the map to settle. If the goal added less known interior area than `max(0.25 m², 0.02 × predicted gain)`, retire only that frontier cluster's cells and blacklist that viewpoint for 1 m. The same cluster-only retirement runs when a viewpoint becomes invalid, Nav2 fails, or a goal times out (75 s) or stalls (no 0.5 m approach progress for 25 s). **No radial dead zone is used**; nearby valid interior frontiers stay eligible.
8. **Tracking loss.** If localization reports `LOST`, cancel the goal, stop, and allow a bounded recovery window (up to 60 simulated seconds; gentle in-place rotation for up to 90° with collision monitoring). If tracking returns, resume exploration; otherwise save partial maps and end `FAILED_SAFE`.
9. **Stopping.** Normal planning ends when no reachable, non-retired normal frontier yields a valid goal. The mission then runs **one bounded cleanup safety net** (clusters ≥3 cells, gain ≥1.5 m²; each goal attempted at most once). When cleanup finds nothing, it enters `SAVE` and ends **`FINISHED`**. Sub-m² map speckle is ignored.
10. **Saving.** `SAVE` writes the occupancy map (`map.pgm`/`map.yaml`), calls cuVSLAM's native `save_map`, writes `trajectory.csv` and `summary.json`. The offline harness renders `map.png` and `replay.mp4`. A simulated-time cap of 1800 s ends unfinished runs as `INCOMPLETE`; that is not a success.

## Why these choices

### Why a wheeled robot and not NaVILA?

The linked paper, **NaVILA**, is for a legged robot following a language instruction such as “go to the kitchen”. It chooses short moves and a walking policy executes them. It does not know what parts of a warehouse are still unexplored or when coverage is complete, and its locomotion policy is for legs, not a wheeled Clearpath. We borrow its useful idea — **slow planning separate from fast control** — not the model.

### Why RGB-D only, not camera + IMU, in cuVSLAM?

cuVSLAM 17.0.1's experimental RGB-D + IMU mode has a timing error between 30 Hz frames and 100 Hz IMU samples; recorded-data tests showed position glitches while driving. RGB-D-only gave centimetre-level accuracy on clean short data. The IMU remains an input to the planar pose-graph yaw-rate factor and diagnostics, but is not put into the cuVSLAM rig in production.

### Why a planar pose-graph smoother instead of trusting raw SLAM?

Raw visual odometry drifts over long runs (~4.77 m over ~1900 s), while raw cuVSLAM SLAM occasionally accepts a false loop closure and jumps the map by ~8–10 m. Changing cuVSLAM settings alone could not remove those jumps. The smoother combines allowed relative-motion factors to predict motion, rejects SLAM candidates that disagree with that prediction, and spreads any accepted correction over time. Localization still uses only one visual SLAM; the smoother never creates a second map or TF authority.

### Why an RGB-D camera, a 2D LiDAR, and an IMU?

- **RGB-D camera:** pictures plus depth for cuVSLAM visual tracking and landmarks.
- **2D LiDAR:** clean wall/shelf distances for the occupancy grid and live obstacle avoidance.
- **IMU:** gyro yaw-rate factor in the pose-graph smoother; gravity/other diagnostics.
- **Wheel odometry:** relative planar-motion factor in the smoother. It is never allowed to publish a competing pose/TF.

### Why cuVSLAM and still our own occupancy map?

cuVSLAM answers “where am I?” with visual poses and landmarks. Nav2 and the frontier planner need a grid saying free, blocked, or unknown, so we build that from LiDAR. Only one localization pipeline exists; adding a second planar SLAM would give two conflicting position opinions.

### Why real posts under the sensors?

The J100 top deck already has `default_mount` and `front_0_mount` at the same height. Flush placement made the camera sit too close to the chassis and caused severe RGB-D tracking jumps (TEST-0093). Two real pinned Clearpath `post` mounts raise the sensors' mount points (0.20 m camera, 0.25 m LiDAR); the sensors keep zero offsets on those posts, so the validated extrinsics are preserved and nothing floats.

### Why the warehouse envelope, and why no radial dead zones?

The open doorway initially let the planner treat unbounded exterior space as unexplored warehouse. An early fix added 12 m circular dead zones around problem viewpoints, but those circles also blocked valid interior/perimeter frontiers, capping coverage. Now the known outer envelope clips exterior cells to blocked in `/map` and planning, so only the specific frontier cells of an unproductive or invalid goal are retired. This was verified in pure tests and live acceptance.

### Why non-headless and RTF 0.15?

Gazebo's sensors still need rendering in headless mode, so headless is not a free GPU saving. On the shared GPU cluster, uncapped simulation ran faster than the adapter could process camera frames; frames dropped, cuVSLAM lost tracking, and results became noisy. Running non-headless over the cluster display with `real_time_factor: 0.15` paced frames to about 4.5 RGB-D pairs per second wall, eliminating frame starvation. The remaining false-loop-closure problem was fixed by the pose graph.

### Why the acceptance numbers?

- **Coverage ≥95%** of reference reachable free space.
- **ATE RMSE ≤0.25 m** against ground truth.
- **0 collisions**, `FINISHED`, both maps loadable, `map.png` + `replay.mp4`.
- Three seeds (`11`, `22`, `33`) must **all** pass, run sequentially without shared CPU contention.

The robot cannot measure the 95% number itself; an offline evaluator does, using the reference map and a physical footprint radius (0.31 m) measured from the robot collision geometry. The radius is not tuned to make coverage look better.

## When does the robot stop?

The robot stops when **no reachable, unretired interior frontier yields a safe normal goal or bounded cleanup goal**. In plain terms: every boundary between known-free interior space and unknown interior space has either been visited, retired after an unsuccessful attempt, or fallen below the meaningful-gain threshold; exterior space beyond the warehouse envelope is blocked, not a target; and unknown pockets completely enclosed by obstacles are not frontiers.

Earlier attempts 20–22 could finish with a warped map that covered less real area. That failure mode was removed in `v0.1.0` by rejecting false SLAM jumps, never warping the map grid, and preserving thin obstacles; all three acceptance seeds then passed every gate.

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

- No second SLAM system; cuVSLAM stays the only visual SLAM, with wheel/IMU only as factors in its adapter's smoother.
- No new path planner or motor controller; Nav2 does that.
- No language model/VLA in the robot loop.
- No ground truth or reference map supplied to any robot-stack node (only the outer warehouse envelope).
- No radial dead-zone shortcut for exterior space.
- No 3D reconstruction or shelf labelling in this version.
- No moving-obstacle memory; shelves and people are static in this version, while live LiDAR protects against unmapped obstacles.

## Where to read more

- `README.md` — release overview and commands.
- `flowchart.md` — system, mission, localization, and acceptance flowcharts.
- `rules.md` — project boundaries and working rules.
- `docs/design.md` — exact interfaces, parameters, and gates.
- `docs/plan-localization-pose-graph.md` — implemented localization recovery plan.
- `docs/plan-sensor-mounts.md` — implemented sensor-mount plan and fallback.
- `docs/acceptance/attempt23/README.md` — final acceptance summary and artifacts.
- `docs/acceptance-recovery-b3-report.md` — historical B3-stop report (before pose graph).
- `failure.md` — permanent append-only test record through TEST-0153.
