# Acceptance attempt 22 (2026-12-26) — RTF-capped non-headless retests (FAILED; plan B3 stop)

**Status: FAILED; plan B3 stop condition; `v0.1.0` not tagged.** After attempt 21, Gazebo physics wall
pacing was capped at `real_time_factor: 0.15` (`bringup.yaml`, generated-world patch + tests) and stale
GUI state cleared per seed. Two completed capped seed-11 retests still failed (TEST-0078/0079).

| Retest | Config | Terminal | Coverage | ATE RMSE (m) | Collisions | Sim (s) | Path (m) | Losses | Maps/artifacts | Passed |
|---|---|---|---|---|---|---|---|---|---|---|
| seed 11 (TEST-0078) | `async_sba=false`, `slam_sync_mode=false` | INCOMPLETE | 77.12% | 2.352 | 0 | 1904.8 | 528.4 | 7 | saved/generated | False |
| seed 11 (TEST-0079) | `async_sba=true`, `slam_sync_mode=true` | INCOMPLETE | 71.61% | 2.594 | 0 | 1947.8 | 486.8 | 36 | saved/generated | False |

- The RTF cap fixed frame-starvation tracking (TEST-0078: 7 losses, 57,300 pairs, 2 RGB drops), but
  occupancy coverage fell to 71–77% even though GT paths physically traversed the warehouse: map-pose
  drift/false loop closures warp the final map (TEST-0078: 10 m map jump at t=1750, final map error
  7.43 m, raw VO drift 4.77 m; TEST-0079: 10 map jumps, 36 losses, map-vs-VO 8.7 m at end).
- `use_slam=false` pure VO drift (~4.8 m live) cannot meet ATE ≤0.25 m; planar constraints (16.39 m
  replay) and `use_motion_model=false` (1.386 m replay) were rejected. No supported cuVSLAM 17.0.1
  setting passes live acceptance; see `docs/acceptance-recovery-b3-report.md` for the B3 stop report
  and proposed planar pose-graph smoother design amendment.
