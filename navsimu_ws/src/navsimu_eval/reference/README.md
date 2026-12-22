# Reference Map Placeholder

The real aligned warehouse reference occupancy map (`warehouse.pgm` + `warehouse.yaml`) is supplied with the map/environment repositories and is NOT fabricated on the authoring host.

When the supplied map is available:

1. Convert it to binary PGM (P5) if needed and align it once so the robot's centre spawn pose is world `(0, 0, yaw 0)` in the robot's `map` frame.
2. Save it here as `warehouse.pgm` + `warehouse.yaml`, or pass its YAML path to `ros2 run navsimu_eval evaluate ... --reference <path>`.
3. Verify the reference cell at `(0, 0)` is free with at least the robot radius of clearance (the evaluator raises if the start cell is not passable).
4. Record the source repository, commit, and the exact alignment transform/spawn values in this README.

Until then, Task 8 acceptance runs are blocked because the real coverage denominator is undefined.
