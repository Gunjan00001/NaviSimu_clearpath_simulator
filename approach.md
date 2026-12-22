# Approach — In Simple Terms

This explains what we are building and why, without the technical detail. The exact rules and numbers are in `docs/design.md`; the build steps are in `docs/plan.md`.

## What we are building

A wheeled Clearpath robot starts in the middle of a simulated warehouse with no map. It must drive around using only its sensors, visit all the space it can reach, and stop with a finished map of the warehouse.

We use Gazebo and Clearpath's simulator for the warehouse and robot, cuVSLAM for "where am I?", and Nav2 for driving. The part we design and write ourselves is the explorer: it records what has been seen, decides where to look next, and knows when to stop.

## Six separate jobs

Each part owns one question so two parts never disagree.

| Question | Who answers it | Why |
|---|---|---|
| What does the warehouse and robot look and feel like? | Gazebo + `clearpath_simulator` | It already provides the warehouse, Clearpath robots, physics, and simulated sensors. |
| Where is the robot? | cuVSLAM | It tracks the robot's cameras, keeps a visual map, and corrects drift when it recognises a place it has already seen. |
| What is free, blocked, or still unknown? | Our occupancy mapper | cuVSLAM's map is for camera tracking, not a floor plan. The mapper turns LiDAR distance readings into a grid of cells. |
| Where should the robot explore next, and when is it done? | Our frontier planner and mission controller | This is the actual custom algorithm. Neither cuVSLAM nor Nav2 knows whether the warehouse has been covered. |
| How does the robot get there without crashing? | Nav2 + a safety chain | Nav2 already plans paths and follows them. A speed selector and collision monitor stop it when needed. |
| Did the run succeed? | Separate offline evaluator | It compares the saved map and path with the true warehouse. The robot never sees that truth. |

## How one run works

1. The robot starts at the warehouse centre. Its starting point becomes `(0, 0)` in its own map. It does not know the floor plan.
2. The camera, depth sensor, IMU, and LiDAR start feeding data. All timestamps use simulated time.
3. cuVSLAM reads the camera and IMU, works out how the robot is moving, and places the robot in its visual map. If it loses track of where it is, the robot stops.
4. The mapper takes every LiDAR scan, uses the robot's current pose, and marks cells in a table:
   - cells the laser passed through become **free**;
   - the cell where the laser hit something becomes **blocked**;
   - cells nobody has seen stay **unknown**.
5. A cell that is free and touches an unknown cell is called a **frontier**. It is the edge of what the robot knows, such as the far end of an aisle or an opening behind a shelf.
6. The explorer groups touching frontier cells into one "edge". For each edge it picks possible standing spots with enough room for the robot. It throws away spots it cannot reach safely.
7. For each safe, reachable spot it asks two simple questions:
   - **How much new area might I see from here?** It pretends to shine a 360° laser from that spot and counts the unknown area it would hit.
   - **What does it cost to get there?** It measures the shortest safe path and penalises spots that are tight for the robot.

   The best spot is the one that reveals a lot while being reasonably close and comfortable.
8. The explorer sends that spot to Nav2. Nav2 drives there, avoiding obstacles with the live LiDAR scan. The robot does not keep changing its mind for small score differences.
9. When the robot arrives, new LiDAR scans turn nearby unknown cells into free or blocked cells. The frontier moves farther away, and the next choice is made. If Nav2 cannot reach a spot, that spot is put on a "do not retry" list for the rest of the run.
10. Eventually there is no normal frontier left. The explorer does one cleanup pass over tiny or low-value leftovers, then stops. It saves the floor-plan grid, the cuVSLAM visual map, the travelled path, and a summary.

## Why these choices

### Why a wheeled robot and not NaVILA?

The linked paper, **NaVILA**, is for a legged robot following an instruction such as "go to the kitchen". A vision-language model chooses short moves like "forward 75 cm", and a walking controller carries them out. It does not try to cover every reachable part of a warehouse, and it does not know when a map is complete. Its walking part is for legs, not a Clearpath wheeled robot.

We borrow the useful idea: **slow thinking and fast execution are separate**. Our explorer makes the slow decision about where to go; Nav2 handles steering and speed many times per second. We do not put the large language model in the robot.

### Why an RGB-D camera, a 2D LiDAR, and an IMU?

Each sensor has a different job.

- The **RGB-D camera** gives pictures plus depth. cuVSLAM needs pictures and uses depth to know real-world distances.
- The **2D LiDAR** spins around and measures distances to walls and shelves. It gives clean outlines for the floor-plan grid and catches obstacles the camera might miss.
- The **IMU** measures rotation and acceleration. It helps cuVSLAM through moments when the camera sees little detail.

Wheel odometry is recorded for diagnosis, but cuVSLAM's motion estimate is what drives the robot's position.

### Why cuVSLAM and still our own occupancy map?

cuVSLAM answers "where am I?" and "have I been here before?". Its map is a set of visual landmarks and poses. It is not a grid that says "this square is free, that square is a wall". Our mapper and Nav2 need that grid, so we build it from the LiDAR.

We only use one localization system. Running a second SLAM package would give a second opinion about the robot's position, and the map and planner would disagree.

### Why Ubuntu and an NVIDIA GPU?

ROS 2 Jazzy and Clearpath's simulator are built for Ubuntu 24.04. cuVSLAM needs an NVIDIA GPU. Windows can be used to edit files, but the robot software runs on Ubuntu. The current Windows machine is not where tests are run.

### Why these numbers and rules?

- The map stores evidence, not a single yes/no vote, so one noisy laser reading cannot erase a wall.
- If cuVSLAM corrects the robot's position after recognising a loop, the whole grid is shifted by that correction so old observations and new ones line up.
- The robot plans only through space it knows is free with enough clearance. Unknown is treated as unsafe when checking room to move.
- The score rewards seeing new area and subtracts travel distance and tightness. Large rooms are worth a longer drive; hopeless edges far away are ignored.
- If the robot gets stuck or loses its position, it stops and tries a bounded recovery. It never keeps driving on an untrusted position.

## When does the robot stop?

The robot stops when **no reachable edge of the known map is left after one cleanup pass**.

We also want at least **95%** of the truly reachable warehouse area to be on the final map, but the robot cannot measure that percentage itself. It does not know the true warehouse. The separate evaluator checks that number after the run using the ground-truth map. A run that stops cleanly with only 92% coverage is a failed test, not a reason for the robot to drive around forever.

## How we know it works

A full warehouse run passes only if:

- it ends because exploration is finished, not because of a crash or timeout;
- at least 95% of reachable free space is known-free on the final map;
- the robot touched nothing;
- both maps were saved and can be loaded;
- the robot's estimated path is within 0.25 m RMS of its true path.

The pass/fail numbers come from a separate evaluator. The robot never sees ground truth, and test results are recorded in `failure.md`.

## What we are not building

- No new SLAM system — cuVSLAM does that.
- No new path planner or motor controller — Nav2 does that.
- No language model in the robot loop.
- No second localization source.
- No 3D reconstruction or shelf labelling in the first version.
- No moving-obstacle memory in the first version; people and shelves are assumed fixed, while live LiDAR still prevents collisions.

## Where to read more

- `rules.md` — boundaries and working rules for this repository.
- `docs/design.md` — exact system design, interfaces, values, and acceptance gates.
- `docs/plan.md` — the eight implementation tasks and their tests.
- `failure.md` — the permanent record of every test run, pass, or failure.
