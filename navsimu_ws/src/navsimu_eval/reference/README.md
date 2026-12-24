# Reference Occupancy Map

`warehouse.pgm` + `warehouse.yaml` are the aligned reference truth for the
offline evaluator. They are read only by `navsimu_eval` (CLI / tests); no robot
stack node mounts, loads, or subscribes to this data.

## Source

- Repository: `clearpath_nav2_demos` (`https://github.com/clearpathrobotics/clearpath_nav2_demos.git`)
- Branch: `jazzy`
- Commit: `d54a57fc51eef7755606a0c0761e7a47adea60d4` (pinned in `navsimu.lock.repos`)
- Files copied unchanged from `maps/warehouse.pgm` and `maps/warehouse.yaml`.
  The upstream README describes these maps as matching the simulator worlds.

## Values

| Property | Value |
|---|---|
| Image | `604 x 1004` pixels, binary P5 PGM (values `0`, `205`, `254`, `255`) |
| Resolution | `0.05` m / cell |
| Origin | `[-15.1, -25.0, 0.0]` (lower-left corner of pixel `(0, 0)`) |
| World extent | x `[-15.10, 15.10]` m, y `[-25.00, 25.20]` m |
| Upstream thresholds | `occupied_thresh: 0.65`, `free_thresh: 0.1`, `negate: 0`, `mode: trinary` |
| Trinary cells | `505,782` free, `22,049` occupied, `78,585` unknown |

Pixel value `255` (present in the upstream PGM) is read as free by
`navsimu_explorer.map_io.read_occupancy_yaml` because its occupancy probability
`(255 - 255) / 255 = 0` is below `free_thresh`.

## Alignment / spawn

The robot spawns at the warehouse centre at world `(0.0, 0.0, yaw 0.0)`
(`navsimu_bringup/config/bringup.yaml`, `sim.launch.py` defaults). No rotation or
translation of the upstream map was needed for that spawn:

- world `(0, 0)` maps to row `500`, column `302` (row 0 = min y after the reader
  flips the PGM) and is FREE;
- clearance from that cell centre to the nearest non-free cell is `1.309` m
  (euclidean distance transform at 0.05 m sampling), well above the measured
  physical footprint radius;
- **Physical footprint radius:** the generated J100 URDF collision geometry
  (chassis `0.42×0.31×0.184 m`, four wheels `r=0.098 m`, lidar/camera boxes)
  has maximum horizontal distance from `base_link` **0.3092 m** at the wheel
  corners (`(±0.229, ±0.208) m`). The acceptance evaluator default is
  `--robot-radius 0.31` m, derived from that geometry (not planner clearance or
  Nav2 inflation). With 0.05 m reference cells, `reachable_free_mask` uses disk
  radius `ceil(0.31 / 0.05) = 7` cells (the same mask as 0.35 m, which also
  rounds to 7 cells);
- reachable-free mask at `robot_radius = 0.31` m (`reachable_free_mask` in
  `navsimu_eval.metrics`, disk radius 7 cells, 8-connected component containing
  the spawn cell): `433,669` cells = `1084.17 m^2` (85.7% of all free cells; the
  rest are disconnected or inside walls/shelves).

When the supplied robot/environment/map repository arrives with its own
warehouse map, replace these files (or pass another `--reference` path to
`ros2 run navsimu_eval evaluate`) and record the new source commit and spawn
transform here. The topic contract does not change.
