# Acceptance attempt 23 (2027-01-01) — PASSED 3/3 (final pose-graph config)

**Status: ACCEPTANCE PASS (3/3 seeds); annotated `v0.1.0` tagged at `6db9147` after the held-out oldbag replay and final checks.**
Sequential non-headless GUI acceptance (`scripts/cluster/run_acceptance_gui.sh`, seeds 11/22/33 in one
launcher, GPU 7, domain 91, RTF cap 0.15) with final config `97e947f`: planar pose-graph smoother
(cuVSLAM raw SLAM gated 0.50 m / 0.10 rad + DR consistency guard 0.25 m / 0.03 rad and 20-node
0.08 m / 0.05 rad), LiDAR occupancy mapper without grid warping (obstacle hit +1.20, free margin
0.15 m), obstacle-halo/speckle sealing, bounded cleanup safety net (3 cells / 1.5 m²), frontier-proximity
viewpoint candidate ranking, stall watchdog 25 s / 0.5 m, timeout 75 s, cluster-only retirement,
1 m viewpoint blacklist, no radial dead zones, evaluator radius 0.31 m.

| Seed | Terminal | Coverage | ATE RMSE (m) | Collisions | Sim (s) | Path (m) | Tracking losses | Maps/artifacts | Passed | Test |
|---|---|---|---|---|---|---|---|---|---|---|
| 11 | FINISHED | 99.9894% | 0.116582 | 0 | 812.4 | 301.0 | 0 | saved/generated | True | TEST-0150 |
| 22 | FINISHED | 99.9961% | 0.106200 | 0 | 1150.2 | 440.5 | 0 | saved/generated | True | TEST-0151 |
| 33 | FINISHED | 96.0668% | 0.098196 | 0 | 1371.3 | 496.7 | 0 | saved/generated | True | TEST-0152 |

- Batch output: `ACCEPTANCE PASS (3/3 seeds)` (`runs/accept-accept-gui-final1-gui.stdout`).
- Full run directories (with ground truth, launch logs, native cuVSLAM maps) stay under
  `runs/acceptance-accept-gui-final1/runs/acceptance-20270101T004940Z-seed{11,22,33}/`.
- Archived here per seed: `report.json`, `summary.json`, `map.pgm`, `map.png`, `map.yaml`,
  `replay.mp4`, `trajectory.csv`, `cuvslam_map.txt` (native `data.mdb` inventories + SHA256).
- Diagnostic that validated all gates before the batch: TEST-0149 diag28 (FINISHED, coverage 0.999239,
  ATE 0.098161 m, 0 collisions, 0 losses).
- Held-out oldbag full replay with final config (TEST-0153): PASS, ATE 0.2341 m ≤0.25, tracking 0.9999,
  207 accepted / 1,668 rejected SLAM candidates, limiter respected; 139 unit/config tests pass.
