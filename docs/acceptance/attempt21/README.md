# Acceptance attempt 21 (2026-12-26) — non-headless `slam_sync_mode=true` (FAILED 0/3)

**Status: FAILED acceptance; not tagged `v0.1.0`.** First non-headless GUI acceptance
(`scripts/cluster/run_acceptance_gui.sh`, seeds 11/22/33 sequential), applied config
`slam_sync_mode=true`, `async_sba=true` from the rate-0.5 replay matrix winner (TEST-0073/0074/0075).
All three seeds produced maps and required `map.png`/`replay.mp4` with zero collisions, but failed
termination, coverage and localization (TEST-0076).

| Seed | Terminal | Coverage | ATE RMSE (m) | Collisions | Sim (s) | Path (m) | Tracking losses | Maps/artifacts | Passed |
|---|---|---|---|---|---|---|---|---|---|
| 11 | FAILED_SAFE | 64.86% | 0.690 | 0 | 1440.8 | 64.2 | 483 | saved/generated | False |
| 22 | INCOMPLETE | 37.73% | 0.590 | 0 | 1808.3 | 17.4 | 1213 | saved/generated | False |
| 33 | INCOMPLETE | 40.48% | 0.578 | 0 | 1817.9 | 25.3 | 1018 | saved/generated | False |

**Cause:** non-headless RTF was ~0.37–0.46 (vs ~0.18–0.19 headless), delivering 11–14 camera pairs/s
wall to a single-core adapter that meets ~8 pairs/s on the shared A100; synchronous SLAM blocked the
adapter and `LocalizationHealth` flipped LOST hundreds of times (>0.5 simulated s without pose),
causing PAUSE_RECOVERY churn and 17–64 m paths. Native cuVSLAM DBs stay local under `runs/`.

**Evidence:** `failure.md` TEST-0076; `runs/acceptance-accept-recovery-final1/`.
