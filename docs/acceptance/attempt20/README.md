# Acceptance attempt 20 (2026-12-23/24) — final run result

**Status: FAILED gates; not tagged `v0.1.0`.** All three seeds completed with `FINISHED`, zero collisions, both native maps saved, and required `map.png`/`replay.mp4` outputs; coverage and localization gates failed at long-run scale.

Tested commit: `02a32ad` (unique PBR shelf textures) with renderer `e28c452` (jobs 22596/22597/22598).

| Seed | Terminal | Coverage | ATE RMSE (m) | Collisions | Sim (s) | Path (m) | Tracking losses | Maps saved | map.png / replay.mp4 | Passed |
|---|---|---|---|---|---|---|---|---|---|---|
| 11 | FINISHED | 64.18% | 0.620 | 0 | 772.9 | 276.7 | 5 | occupancy=True, cuvslam=True | generated | False |
| 22 | FINISHED | 82.45% | 0.783 | 0 | 1350.0 | 431.0 | 62 | occupancy=True, cuvslam=True | generated | False |
| 33 | FINISHED | 81.88% | 0.395 | 0 | 937.1 | 319.6 | 11 | occupancy=True, cuvslam=True | generated | False |

## Gates

- **Passed:** termination (`FINISHED`), maps saved/loadable, zero collisions.
- **Failed:** coverage ≥95% (64.18%, 82.45%, 81.88%) and localization ATE ≤0.25 m (0.620 m, 0.783 m, 0.395 m).

## Per-seed artifacts

- `seed11/`: `map.png`, `map.pgm`, `map.yaml`, `replay.mp4`, `summary.json`, `report.json`, `trajectory.csv`, `cuvslam_map.txt` (native cuvslam map DB retained in the local run directory; too large for GitHub).
- `seed22/`: `map.png`, `map.pgm`, `map.yaml`, `replay.mp4`, `summary.json`, `report.json`, `trajectory.csv`, `cuvslam_map.txt` (native cuvslam map DB retained in the local run directory; too large for GitHub).
- `seed33/`: `map.png`, `map.pgm`, `map.yaml`, `replay.mp4`, `summary.json`, `report.json`, `trajectory.csv`, `cuvslam_map.txt` (native cuvslam map DB retained in the local run directory; too large for GitHub).

## Known causes / remaining work

- Coverage plateaued because 12 m no-frontier dead zones retired boundary/invalid viewpoints (2/5/4 zones on s11/s22/s33), leaving perimeter areas unexplored; much of the reference reachable area still had valid frontiers only inside those retired zones.
- Long-run cuVSLAM drift/loop-closure corrections under shared-node load accumulated 0.40–0.78 m ATE (with many transient localization losses on s22); earlier live checks at ~500 s were centimetre-accurate, so the remaining issue is long-run loop-closure/drift handling rather than startup/tracking.
- No further acceptance runs were started after attempt 20 per user instruction; the release tag is withheld.
