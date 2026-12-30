# Test Results Log

This is the permanent record of every check, pass, failure, blocked test, and retest for this project. It lives with the repository so results travel with the code.

**Important:** ROS 2, Gazebo, cuVSLAM, Nav2, and acceptance tests run only on the Ubuntu 24.04 runtime host (ROS 2 Jazzy, Gazebo Harmonic, NVIDIA GPU, cuVSLAM). The Windows authoring machine is not a runtime test host, so nothing in this file is a runtime pass produced there. Pure-logic unit tests (NumPy/SciPy functions and config checks with no ROS/Gazebo) may run locally in the repo's `.venv`; they are labeled with the authoring host and never count as runtime validation.

## Result words

| Result | Meaning |
|---|---|
| `PASS` | The command was run and its real output met the expected result. |
| `FAIL` | The command was run and the output did not meet the expected result. |
| `BLOCKED` | The check cannot be run yet because a named prerequisite is missing (host, repository, package, earlier phase). |
| `NOT RUN` | The check exists in the plan but has not been attempted yet. |

## Rules for this log

1. Append new entries; never delete or edit an old entry to hide a failure. Retests get a new ID and say which entry they retest.
2. Every result names the date, commit, host, plan task or phase, exact command, expected result, actual result, and evidence.
3. `PASS` and `FAIL` need real command output (key lines plus exit code) or a file under `runs/` that holds it. No summary-only passes.
4. A failure entry also records what was tried, the suspected cause, the fix commit if one exists, and the retest ID.
5. Configuration tuning is logged here with before/after values and the metric that changed.
6. Nothing is marked passed because it "should work". A runtime check not executed on the Ubuntu host is `BLOCKED` or `NOT RUN`. A pure-logic unit check is a valid `PASS` only when the exact command, host, and output are recorded and it does not claim ROS/Gazebo/cuVSLAM validation.

## Summary

_Last updated: 2026-12-28_

| Result | Count |
|---|---|
| PASS | 42 |
| FAIL | 73 |
| BLOCKED | 2 |
| NOT RUN | 3 |

## Index

| ID | Date (UTC) | Commit | Host | Plan area | Check | Result |
|---|---|---|---|---|---|---|
| TEST-0090 | 2026-12-23 | 8e35d19 | Windows authoring host (local `.venv`, not runtime) | Tasks 3, 5, 4-config | Pure-logic unit checks for known warehouse-envelope clipping | PASS |
| TEST-0091 | 2026-12-28 | f1533f4 | `jiit-gpu01` PBS jobs 22981/22982/22983 (GPU 5/3/1, 2 cpu/1 gpu, 2 h walltime), Ubuntu 24.04 rootfs, A100 | Dev-bag live-rate replay segment (record offset 7350 s, duration 4800 s ⇒ sim ~1095–1811 s) at `REPLAY_RATE=1.0` (~4.5 frames/s wall = live RTF 0.15 arrival) | `replay_phase0.py --bag <new bag> --rate 1.0 --start-offset 7350 --playback-duration 4800 --skip-save-map` for tuneC / default / mid sigmas | PASS (diagnostic; tuneC default both pass aligned segment ATE: tuneC **0.136 m** max 0.324 final 0.255 with 20,700 pairs/910 drops, 0 rejects/696 accepted, opt 38.6 ms; default **0.088 m** max 0.251 final 0.204 with 21,300 pairs/141 drops; both untrusted false, limiter within rates, 1.0 tracking; mid stronger-wheel config failed at t~1447 with untrusted/rejections; raw stats ATE 17.0 m is unaligned segment-frame offset artifact, aligned start-frame error reported) |
| TEST-0092 | 2026-12-28 | 986ab7c | login node Pixi env (Ubuntu 24.04 runtime not needed for pure config tests) | Sensor mount plan Task 1: zero sensor z offsets on deck (flush) | `pixi run python -m pytest -q`; YAML/compile checks | PASS (local config/tests: 118 passed, 2 new `test_robot_mounts.py` tests, compileall/YAML clean; live flush geometry later failed tracking in TEST-0093 and was replaced by posts fallback) |
| TEST-0093 | 2026-12-28 | 986ab7c | non-headless GUI via `run_acceptance_gui.sh` on `jiit-gpu01` GPU 3, domain 91 (mount-diag1/mount-diag2) | Sensor mount Task 3 live test of flush-on-deck geometry | `SEEDS="11" RUN_TAG=mount-diag1` then `mount-diag2` | FAIL (mount-diag1 Gazebo server segfaulted in transport discovery before spawn; mount-diag2 launched, 0 losses but lowered camera caused repeated VO jumps: 8 vo/raw_map jumps by t=21 s incl. 1.89 m/s, map-vs-GT error 0.95 m at t=21 s vs 0 jumps/0.004 m error with validated extrinsics; aborted; approved fallback = real pinned Clearpath posts) |
| TEST-0094 | 2026-12-28 | 986ab7c + fallback/contact fix | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 3, domain 91 (`mount-post-diag1`); login xacro/SDF checks | Sensor mount fallback: real Clearpath posts (0.20 m camera / 0.25 m LiDAR) + Task 2 geometry/contract/contact verification | `pytest -q`; `xacro`/`gz sdf -p`; live TF/SDF/contract checks in `mount-post-diag1` | PASS (118 tests; camera base z 0.384, camera_0_link 0.3965, lidar base 0.434, laser 0.4814 = pre-mount extrinsics; post_0_mount z 0.20 / post_1_mount z 0.25; contract 7/7 PASS incl. clock+wheel_odom; SDF lump names changed → `bringup.yaml` contact list updated to chassis/post_0/camera_0/post_1; live tracked 0 losses/0 jumps/0 collisions, map error 0.004 m at t≈55 s, contacts empty; aborted at sim ~88 to apply contact config fix; screenshot `runs/mount-verify/gz_follow_crop.png` shows supported sensors; rerun final config as TEST-0095) |
| TEST-0095 | 2026-12-28 | 13cf971 | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 3, domain 91, final post-mount config (`mount-post-diag2`) | Task 3 live diagnostic seed 11 with post mounts + corrected contact config | `CUDA_VISIBLE_DEVICES=3 SEEDS="11" RUN_TAG=mount-post-diag2 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (FAILED_SAFE t=629.0 s: coverage 0.829524 <0.95, **ATE 0.163184 m PASS**, 0 collisions, maps+map.png+replay.mp4 OK; 0 losses until t=536.6 raw VO yaw glitch +0.062 rad at r≈13.6 m → pose-graph map→odom translation pending 0.852 m >0.75 threshold under old metric although physical pose error was ~0.12 m; pending_limit rejected newest SLAM candidate but residual raw-metric pending stayed >0.75 → untrusted/LOST latched, mission waited 60 s then FAILED_SAFE; fixed in 3cf89ea to measure pending on physical map pose + proportional translation/yaw limiter, regression test, 119 tests; rerun TEST-0096) |
| TEST-0096 | 2026-12-28 | 3cf89ea | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 3, domain 91, post-mount final config (`mount-post-diag3`) | Live post-mount diagnostic seed 11 with physical-pending/proportional-limiter fix + tuneC weights | `CUDA_VISIBLE_DEVICES=3 SEEDS="11" RUN_TAG=mount-post-diag3 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (INCOMPLETE t=1941.7 s at 1800 s deadline: coverage 0.906429 <0.95, ATE 9.928 m, 0 collisions, maps+artifacts OK; 0 losses and map error <0.6 m through ~950 s, then 49 brief health-loss/TF-extrapolation events and cuVSLAM raw SLAM diverged (42 jumps max 28 m/s) / raw VO yaw+translation glitches at ~1000–1100 s; tuneC trusted VO and graph followed 14–18 m drift; SLAM gate rejected 1016, accepted 820; pending_timeout popped 57 old SLAM edges; fix = restore default strong wheel/gyro weights, 119 tests; rerun TEST-0098 + oldbag held-out default rate1.0) |
| TEST-0097 | 2026-12-28 | 842bb38 | login node Pixi env + replay evidence review | Production pose-graph weight selection after live diag3 (default vs tuneC) | `pixi run python -m pytest -q`; compare TEST-0087/0091; launch oldbag default rate1.0 replay + live diag4 | PASS (local config/tests: restored default sigmas VO .05/.02, wheel .005/.005, gyro .005; 119 passed, compileall clean; default had full new-bag replay ATE 0.1152 m TEST-0087 and live-rate segment ATE 0.088 m vs tuneC 0.136 m TEST-0091; strong gyro/wheel resists live VO glitches; oldbag held-out default rate1.0 PBS job 23252 + live `mount-post-diag4` launched; not live acceptance) |
| TEST-0098 | 2026-12-28 | 842bb38 | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 0, domain 91 (`mount-post-diag4`) | Live diagnostic seed 11 with default weights + physical pending/limiter | `CUDA_VISIBLE_DEVICES=0 SEEDS="11" RUN_TAG=mount-post-diag4 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (FAILED_SAFE t=353 s: coverage 0.53987, ATE 0.220743 PASS, 0 collisions, maps+artifacts OK; GPU 0 heavily contended: 5,100 pairs vs 10,213 RGB rx (50% drops), max_img_gap=2.172 s, raw SLAM/VO jumps (raw 8 max 7.89; VO 4 max 4.47 m/s) and yaw_gate rejects 0.22→0.63 rad; default weights resisted VO but physical pending hit 0.791 m >0.75 → pending_limit/untrusted/LOST; 250 pending_limit rejects popped SLAM edges; 3 losses, no recovery; 119 tests) |
| TEST-0099 | 2026-12-28 | 892a7b7 | login node Pixi env + live evidence review (TEST-0078) | cuVSLAM Odometry async_sba mode selection for live RTF 0.15 | `pixi run python -m pytest -q`; compare TEST-0078 vs TEST-0096/0098 live logs | PASS (local config/tests: restored `async_sba: false` with `slam_sync_mode: false` and default pose-graph weights; 119 tests pass, compile clean; TEST-0078 async_sba=false live processed 57,300/57,302 RGB frames, 2 drops, max_img_gap 0.594 s, 0 VO jumps, 0.98 m/s VO; its only failure was a late raw SLAM false closure now gated by pose graph; live diag5 launched on GPU 5 as TEST-0100) |
| TEST-0100 | 2026-12-28 | 892a7b7 | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 5, domain 91 (`mount-post-diag5`) | Live diagnostic seed 11 with async_sba=false + default weights + queue cap4 / one-frame-per-tick | `CUDA_VISIBLE_DEVICES=5 SEEDS="11" RUN_TAG=mount-post-diag5 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (FAILED_SAFE t=1001.7 s: coverage 0.765111, ATE 0.098807 PASS, 0 collisions, maps+artifacts OK; excellent map to t~880 s ATE 0.1 m via default weights/async_sba=false; one-frame-per-0.02 s-timer quantization dropped 11% frames (3,310/30,012) and caused brief losses at t833–888 + raw VO yaw glitch ~0.6 rad/pending_yaw 0.622 at t888; pending_limit .756 m >0.75 at t884.7 with no recent accepted candidate → LOST; 849 stale-edge pending_limit pops; fix batch drain `c84f5de`, 119 tests) |
| TEST-0101 | 2026-12-28 | c84f5de | login node Pixi env | Adapter RGB queue throughput fix after TEST-0098/0100 evidence | `pixi run python -m pytest -q`; compare TEST-0078 full-frame live behavior | PASS (local queue tests + full suite: restored bounded **batch** drain of queued RGB frames per timer callback (cap 4 kept) instead of one frame per 0.02 s sim timer; removes timer-grid quantization that dropped 11–50% frames and drove cuVSLAM glitches; updated regression test asserts 4-frame batch drains in one callback, cap bounds drops; 119 tests pass, compile clean; live diag6 launched as TEST-0102) |
| TEST-0102 | 2026-12-28 | c84f5de | non-headless GPU throughput probes on `jiit-gpu01` (GPU 5/3/1/7), login-canceled runs | Post-TEST-0100 GPU selection probes with bounded batch drain | `CUDA_VISIBLE_DEVICES={5,3,1,7} SEEDS="11" TIME_LIMIT=1800` short probes (`mount-post-diag6/7/8/9`) | FAIL (diagnostic probes aborted on slow GPUs: GPU5 diag6 86/686 RGB drops=12.5% at pairs=600; GPU3 diag7 195/495 drops=39% at pairs=300; GPU1 diag8 233/536 drops=43% at pairs=300; GPU7 diag9 9/910 drops=0.99% at pairs=900, service matched full 30 Hz arrival → kept running as TEST-0104) |
| TEST-0103 | 2026-12-28 | c84f5de? no—892a7b7/c84f5de process | direct bwrap replay on `jiit-gpu01` GPU 7 (domain 94) | Held-out oldbag default-weight replay at rate 1.0 | `run_replay_case_gpu.pbs` direct (`oldbag-default-rate1`, old 44 GiB bag, rate 1.0, start-offset 54, timeout 12000, async_sba=false? process running 892a7b7/c84f5de? launched 06:40 with default sigmas + async_sba=true pre-switch) | FAIL (REPLAY_NOT_OK after 10,626 s: ATE 0.6332 m, max 2.49 m, tracking fraction 0.452, 7,297/59,199 RGB drops=12.3%, raw VO jump 1/raw SLAM jumps 30 max 16.39 m/s; accepted SLAM 0 / rejected 1915, 591 pending_limit pops, untrusted=true; contended rate-1.0 replay dropped frames → cuVSLAM glitches; needs rerun at full-frame replay rate/quiet GPU; not a graph-weights verdict) |
| TEST-0104 | 2026-12-28 | c84f5de | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91 (`mount-post-diag9`) | Live diagnostic seed 11 with full-rate GPU7 + batch drain + async_sba=false + default weights | `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag9 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (diagnostic aborted at t≈932 s: 0 losses, 0 pending_limit, 1 pending_timeout, 22 gate rejects (21 xy_gate), 3.5% cumulative frame drops; robot/raw SLAM tracking worked, raw VO error stayed 0.2–0.3 m, **but map error grew steadily 0.23 m at t500 → 0.48 at 598 → 0.99 at 661 → 1.52 at 743 → 1.82 at 814 → 1.81 at 914** because default wheel .005 + SLAM .10 weights followed drifting wheel/raw-SLAM map; would fail ATE; aborted before deadline; asymmetric weights candidate TEST-0105 launched) |
| TEST-0105 | 2026-12-28 | a6a2279 | login node Pixi env + dev-bag sensor characterization | Pose-graph asymmetric weights after TEST-0104 | `pixi run python -m pytest -q`; compare dev-bag sensor error statistics; launch live diag10 | PASS (local config/tests: σ_vo_xy .03, σ_vo_yaw .02, σ_wheel_xy/yaw .05, σ_gyro_yaw .005, gated SLAM .10/.05 unchanged; dev-bag characterization gyro-z yaw corr 0.9998/scale 1.0027, wheel drifts ~1.9 m/-0.30 rad late, VO cm-accurate with rare yaw glitches; 119 tests pass, compile clean; live diag10 launched on GPU 7 as TEST-0106) |
| TEST-0106 | 2026-12-28 | a6a2279 | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91 (`mount-post-diag10`) | Live diagnostic seed 11 with asymmetric weights (VO .03/.02, wheel .05/.05, gyro .005) + async_sba=false + batch drain | `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag10 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (diagnostic aborted at sim t≈981 s: 0 losses, 0 pending_limit, 4 pending_timeout, 411 `xy_gate` + 2 `yaw_gate` + 2 combined rejects, pg 951 nodes / 538 accepted / 412 rejected, 0 untrusted; drops 989/29,489 cumulative but only 0–16 per 10 s during t=495–555; **raw VO path length matched GT (ratio 1.00) while position error grew ~1.35 cm/m from 0.17 m at t495 → 0.99 m at t555 → 1.77 m at t942** (consistent with a small post-drop raw VO yaw offset rotating VO translation); raw SLAM jumped 1.0 m back to **0.14 m error** at t=558.23 (speed 27.19 m/s) but gate rejected it (innovation 1.0 > 0.30) and all later correct raw SLAM (0.09–0.54 m error) for 412 rejections; VO-heavy graph stayed 1.0–1.6 m off; aborted) |
| TEST-0107 | 2026-12-28 | 53748c5 (timing log) + a6a2279 | `jiit-gpu01` GPU 7 twice (non-headless probes `mount-probe1/2`) + 100-frame bag-probe offline microbench | cuVSLAM per-frame timing diagnosis after TEST-0106 | `mount-probe1` (async_sba=false) / `mount-probe2` (async_sba=true) timing_ms at pairs=300; `runs/bench_odom.py` A–D configs on newbag frames t=30–33.3 s | PASS (diagnostic: live `timing_ms=(odom=165.5 slam=0.0 frame=167.2)` with async_sba=false vs `(odom=156.3 slam=0.1 frame=158.1)` with async_sba=true → async_sba does not change track time; offline medians 111–113 ms, means 118–138 ms, p90 148–220 ms for Multisensor depth-stereo on/off, async_sba on/off, RGBD mode; no config speedup; direct-cause = ~110–165 ms/track vs 222 ms live RTF-0.15 full-rate budget; reverted async_sba probe edit to false) |
| TEST-0108 | 2026-12-28 | 8169ce3 | login node Pixi env + YAML/compile | Deterministic RGB intake stride (30 Hz camera → 15 Hz cuVSLAM) | `pixi run python -m pytest -q`; compileall; YAML parse | PASS (local: added `rgb_stride: 2` default in adapter + `cuvslam.yaml` with deadband-free deterministic decimation before image conversion, `rgb_skip` diagnostic counter, periodic input log fields; new `test_rgb_stride_feeds_every_nth_frame_with_zero_drops` + config assertion; **120 tests pass**, compileall/YAML clean; gives 444 ms/frame budget ≈3× observed track time and ≤0.033 m/0.053 rad inter-frame motion at Nav2 limits; live diag11 launched as TEST-0109) |
| TEST-0109 | 2026-12-28 | 8169ce3 | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91 (`mount-post-diag11`) | Live diagnostic seed 11 with `rgb_stride: 2` + asymmetric weights (VO .03/.02, wheel .05/.05, gyro .005) | `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag11 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (aborted at sim t≈1021 s: periodic ATE RMSE **0.116 m through t≤800** (maps 0.01–0.25 m), then shared-node bursts t≈804–858 (drops 69→101, losses 10→28, raw SLAM 27 jumps max 11.4 m/s) warped raw SLAM (yaw 0.157 rad then xy innovation 0.31→1.42 m) which asymmetric VO-heavy graph partly accepted (nodes 759–782, 0.02–0.21 m innovations) then locked out all later correct SLAM (`xy_gate` 109+); map drifted 0.2→1.42 m; 18 `pending_timeout` popped old anchors 50–70 s stale; adapter simultaneously froze 237 s wall (sim 913.8→948.0, `max_img_gap=34.16 s`) during agent-server restart while other nodes ran, mission paused; overall periodic ATE RMSE 0.458 m (0.402 through t≤900), losses 35, drops 112/14,400, accepted 743/923; ATE unrecoverable → aborted; fix = revert to wheel/gyro-dominant default weights + pending recency guard) |
| TEST-0110 | 2026-12-28 | 6faac90 | login node Pixi env + YAML/compile | Pose-graph weights revert + pending timeout recency guard after TEST-0109 | `pixi run python -m pytest -q`; compileall; YAML parse; launch live diag12 | PASS (local: restored TEST-0097 default sigmas VO .05/.02, wheel .005/.005, gyro .005, gated SLAM .10/.05 unchanged, gates/limiter unchanged in `pose_graph.py`/`cuvslam.yaml`/adapter defaults/`test_safety_config.py`; pending `_maybe_reject_if_inconsistent` now only pops an accepted SLAM edge whose stamp is within current pending window (pending_since − 0.5 s), otherwise bounded pending keeps draining and old anchors are preserved; added `test_pending_timeout_keeps_old_anchor_when_no_recent_candidate` + docs; **121 tests pass**, compileall/YAML clean; live diag12 launched on GPU 7 as TEST-0111) |
| TEST-0111 | 2026-12-28 | 9fc9a88 | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91 (`mount-post-diag12`) | Live diagnostic seed 11 with default wheel/gyro weights + `rgb_stride: 2` + pending recency guard | `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag12 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (FAILED_SAFE: **coverage 0.852281 <0.95**, **ATE RMSE 0.150775 PASS**, 0 collisions, maps+map.png+replay.mp4 OK; trajectory ends t=1009.7 s; 0 losses/drops flat 3 until t≈800; contention burst t≈819–1022 raised drops to 149, losses 20, raw SLAM jumps 33 max 11.95 m/s, raw VO err 2.0 m — **map error stayed 0.06–0.52 m** with 1004/1056 accepted; at t≈1010 after a frame-gap loss, a VO propagation jump pushed physical pending to **0.777 m >0.75** → `pending_limit` rejected recent node 950, residual stayed 0.777 → **permanent untrusted latch** → localization LOST at trajectory end; graph later re-converged pending 0.777→0.255→0.000 but latch prevented recovery; mission waited 60 s then `Localization did not recover`; ATE/collisions pass, only coverage/termination fail from terminal latch) |
| TEST-0112 | 2026-12-28 | 7deb0d9 | login node Pixi env + YAML/compile | Untrusted LOST hold recovery after pending returns within hard bound for dwell | `pixi run python -m pytest -q`; compileall; docs; launch live diag13 | PASS (local: `PoseGraphConfig.untrusted_recover_dwell_s: 1.0`; `_maybe_reject_if_inconsistent` while `untrusted` keeps rejecting a recent offending candidate if pending >0.75 m, lets limiter drain, and clears untrusted only after physical pending stays ≤0.75 m continuously for 1.0 s simulated; `LocalizationHealth.clear_untrusted()` added; adapter clears health latch once smoother recovers and logs resumption; fresh continuous poses still required for TRACKING; old anchors still never popped; new tests `test_untrusted_recovers_after_pending_returns_within_bound` and `test_untrusted_pose_graph_holds_lost_until_cleared`; **122 tests pass**, compileall/YAML clean; `docs/design.md` updated; live diag13 launched as TEST-0113) |
| TEST-0113 | 2026-12-28 | 7deb0d9 | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91 (`mount-post-diag13`) | Live diagnostic seed 11 with default weights (VO .05/.02, wheel/gyro .005) + stride 2 + recoverable untrusted | `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag13 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (INCOMPLETE at sim 1904.5 s: **coverage 0.944441 <0.95**, **ATE RMSE 0.896115 >0.25**, 0 collisions, maps+map.png+replay.mp4 OK; **t=0–1053 s excellent: periodic RMSE 0.067 m (0.01–0.17 m), drops flat 2–3, 0 losses, 0 rejects**; from t≈1073 shared-node contention episode (drops 3→99, 18 losses, upstream `rgb_rx` rate 26–28/s vs 30 while IMU 100/s, raw SLAM jumps 39 max 24.03 m/s) cuVSLAM raw VO acquired heading/map offset: raw VO displacement direction rotated −40…−65° vs GT while step-length ratio stayed 1.00, raw SLAM yaw/xy warp; graph accepted transition candidates (innovations 0.13–0.26 m) then locked out SLAM permanently at t≈1224 (`xy_gate+yaw_gate`, innovations 0.69–0.77 m); dead-reckoning map drifted 0.25→2.66 m (periodic RMSE 0.460 m t1050–1500, 1.912 m t1500–1950; overall 0.894 m) due to σ_vo .05 leaking 1% of the rotated VO translation direction; 68 losses, `pending_limit` 5 (recoverable hold worked, untrusted 0), `pending_timeout` 5; raw VO error 33 m at end; late second contention burst t≈1748–1801; coverage just short at 1800 deadline → INCOMPLETE) |
| TEST-0114 | 2026-12-28 | fb0a529 | login node Pixi env + YAML/compile | VO weight reduction for contention-corrupted VO direction + stall diagnostics | `pixi run python -m pytest -q`; compileall; YAML parse; launch live diag14 with system/ROS monitors | PASS (local: production σ_vo_xy .15, σ_vo_yaw .04 (VO variance share ~0.1% translation / ~1.5% yaw), wheel .005/.005, gyro .005, gated SLAM .10/.05, gates 0.30 m/0.10 rad, limiter/pending unchanged; new unit test `test_corrupted_vo_direction_cannot_steer_wheel_gyro_graph` proves a 40°-rotated VO translation chain no longer drifts the wheel/gyro graph (max error <0.12 m vs ~0.64 m under σ_vo .05); adapter diagnostics now log per-window `odom/slam/frame` maxima, frame wall-gap max, RGB stamp-gap max, `vo_yaw`/`map_yaw`, and warn on tracking callback gaps >1500 ms; **123 tests pass**, compileall/YAML clean; `docs/design.md` updated; live diag14 launched as TEST-0115) |
| TEST-0115 | 2026-12-28 | fb0a529 | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91 (`mount-post-diag14`) with sysmon/rosmon monitors | Live diagnostic seed 11 with σ_vo .15/.04 + stride 2 + default wheel/gyro + GUI nice-19 | `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag14 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (diagnostic aborted at sim t≈1254 s: periodic ATE RMSE 0.675 overall; t=0–900 **0.089/0.178/0.109 m** windows, max 0.283; 23 losses, 83 drops, raw jumps 24 max 9.13 m/s, accepted 1047/1178; window_max telemetry located root cause: single `Slam.track` calls blocking **1.6–3.4 s** in contention windows (adapter CPU normal early, later sustained 3–5 cores background SLAM storm), stretching RGB gap to 0.13–0.83 s and causing health LOST; after t≈900 raw SLAM warped smoothly (0.06→0.88 m at jump t=1005, smooth 0.04 m/node accepted within 0.30 gate — reproduced synthetically) pulling graph to 1.0 m by t=957 and 1.9 m by t=1147; raw VO error reached 12 m; VO weight reduction alone insufficient; monitors confirmed wheel factors present? factor counts added later) |
| TEST-0116 | 2026-12-29 | 0035271 | login node Pixi env + YAML/compile + replay probes on `jiit-gpu01` GPU 7 | Throttle cuVSLAM SLAM loop closures (`slam_throttling_time_ms: 10000`) + factor diagnostics; reject worker/queue and sparse-feed alternatives | `pixi run python -m pytest -q`; compileall; YAML; replay probes `probe-factor1/async1/async2/async3/rate1/throttle1` | PASS (local: `SlamConfig(..., throttling_time_ms=self.slam_throttling_time_ms)` with default/yaml `10000`, log line includes throttling; factor counts + `wheel_used/missing` diagnostics added; **123 tests pass**, compileall/YAML clean; rejected experiments documented: concurrent SLAM worker thread/queue violated cuVSLAM single image-context/State lifetime (`Failed to acquire image context from image_manager`, nanobind leaks, 0.12 rad yaw misalignment from alignment lag), sparse node-rate SLAM feeding broke raw SLAM yaw (+0.19–0.23 rad `yaw_gate` rejects; every-frame feed required); replay probe `probe-throttle1` validates every-frame feed restored with throttling and SLAM candidates accepted; live diag15 launched as TEST-0117) |
| TEST-0117 | 2026-12-29 | 0035271 | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91 (`mount-post-diag15`) with sysmon/rosmon | Live diagnostic seed 11 with `slam_throttling_time_ms: 10000` + σ_vo .15/.04 + stride 2 | `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag15 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (diagnostic aborted at sim t≈487 s: periodic ATE RMSE 0.520 overall; t=0–250 **0.038 m**; 0 losses, drops flat 1 startup, `window_max slam_ms=0.1–0.2 ms` → **throttling eliminated Slam.track blocks**, factor counts confirmed wheel present `(vo=449 wheel=447 gyro=449 slam=292)` wheel_missing=2; at t=310.30 raw SLAM loop closure corrected its own 0.36 m drift back to **0.01 m error** (jump 5.44 m/s ~0.36 m) but gate innovation **0.304 m > 0.30 m** → node 294+ all 156 `xy_gate` rejected; graph locked out at 292/450 accepted and dead-reckoned on wheel/gyro+weak VO to map error 0.72–0.98 m (periodic RMSE 250–350 0.430, 350–500 0.890); raw VO error 0.52 m; stopped per plan gate-freeze rule pending user decision on 0.30 m innovation threshold) |
| TEST-0118 | 2026-12-30 | 0400a4c | login node Pixi env + YAML/compile | User-approved pose-graph SLAM innovation gate retune 0.30 → 0.50 m (translation only) | `pixi run python -m pytest -q`; compileall; YAML parse; live diag16 launched | PASS (local: `pose_graph_slam_accept_xy_m: 0.50` in `pose_graph.py` defaults, `cuvslam.yaml`, adapter defaults, `test_safety_config.py`; yaw gate 0.10 rad, pending bounds 0.75 m/5 s, limiter 0.15/0.15, acceptance gates (coverage 0.95, ATE 0.25 m, FINISHED, 0 collisions, radius 0.31 m), seeds and RTF cap 0.15 unchanged; new `test_default_gate_accepts_true_0p30m_correction_and_rejects_false_closure` proves 0.304 m true correction accepted and 10 m false closure rejected; **124 tests pass**, compileall/YAML clean; plan/design amended with user approval; live diag16 launched as TEST-0119) |
| TEST-0119 | 2026-12-30 | 0400a4c | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91 (`mount-post-diag16`) with sysmon/rosmon | Live diagnostic seed 11 with 0.50 m SLAM gate + throttling + σ_vo .15/.04 + stride 2 | `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag16 TIME_LIMIT=1800 TIMEOUT_S=20000 ...` | FAIL (diagnostic aborted at sim t≈677 s: periodic RMSE **0.852 m** overall (0–100 s 0.021, 100–300 s 0.081, 300–460 s 0.637, 460–560 s 1.436, 560–640 s 1.327, 640–677 s 1.285; raw VO RMSE only **0.224 m**); 0 losses, drops flat at 5 startup (`slam_ms` window max 0.6–74 ms, no `Slam.track` blocks), factor counts `(vo=619 wheel=619 gyro=619 slam=528)`; at t=321.49 raw SLAM jump (6.17 m/s) accepted at innovation 0.394 m/0.067 rad dragged graph off truth; then raw SLAM drifted smoothly to **1.67 m error** by t=505 (no raw jump 321→546) while graph accepted tiny innovations (0.01–0.03 m) and followed it; raw SLAM loop-closed back to GT error 0.36 m (t=562.5), 0.30 m (t=573), 0.01 m (t=585.6), but graph (by then 0.78–1.27 m off with 5° yaw error) rejected corrections via `yaw_gate` (innovation_yaw 0.115–0.118 >0.10) and `xy_gate` (0.51→2.11 m); accepted froze at 528/620; graph dead-reckoned to 2.02 m at t=623 (yaw error −4.8° × straight travel) despite raw VO staying 0.25–0.37 m; 0 pending_limit, 3 pending_timeout, untrusted 0) |
| TEST-0001 | 2026-12-22 | n/a (docs baseline) | Windows authoring host | Task 1 / Task 2 — Phase 0 | Simulation bring-up, sensor contract, cuVSLAM tracking gate | BLOCKED |
| TEST-0002 | 2026-12-22 | n/a (docs baseline) | Windows authoring host | Tasks 2–7 | Pure-logic unit checks (initial empty-workspace status) | NOT RUN |
| TEST-0003 | 2026-12-22 | 4b91878 (code on `build/foundation`) | Windows authoring host (local `.venv`, not runtime) | Tasks 2, 3, 4-config, 5, 6-core, 7 | Pure-logic unit tests and static config checks | PASS |
| TEST-0004 | 2026-12-22 | 4b91878 (code on `build/foundation`) | Ubuntu 24.04 runtime host | Tasks 1, 2-ROS, 3-ROS, 4-runtime, 6-ROS, 7-runtime, 8 | ROS 2 build, launches, node integration, Phase 0 gate, acceptance | NOT RUN |
| TEST-0005 | 2026-12-22 | a22a954 (commits 1ee42c3, f006858, a22a954 on `build/foundation`) | Rocky Linux 8.8 authoring host (miniconda Python 3.13; not runtime) | Tasks 1-static/overlay, 2-core, 3, 4-config, 5, 6-core, 7, 8-static | Pure-logic/config suite after bring-up hardening, aligned reference map, and collisions-gate correction | PASS |
| TEST-0006 | 2026-12-22 | a22a954 (code on `build/foundation`) | Ubuntu 24.04 runtime host | Tasks 1, 2-ROS, 3-ROS, 4-runtime, 6-ROS, 7-runtime, 8 | ROS 2 build, launches, overlay/contact/pose bridges, stamped safety chain, Phase 0 gate, acceptance | NOT RUN |
| TEST-0007 | 2026-12-22 | e465d36 | Rocky Linux 8.8 login node, project RoboStack/pixi env (no GPU) | Tasks 1, 2 setup, 7 recording | RoboStack build, simulation bring-up, sensor contract, stamped drive, contact/eval recording | PASS |
| TEST-0008 | 2026-12-22 | e465d36 | `jiit-gpu01` PBS job, Ubuntu 24.04 rootfs + Bubblewrap, A100 | Task 2 GPU smoke | PyCuVSLAM 17.0.1 import, warm-up, Tracker init, synthetic track, save_map | PASS |
| TEST-0009 | 2026-12-22 | e465d36 | `jiit-gpu01` PBS jobs 21990/21992, Ubuntu 24.04 rootfs | Task 2 adapter replay attempts 1–2 | Adapter startup, TF/sensor QoS, recorded-bag replay | FAIL |
| TEST-0010 | 2026-12-22 | e465d36 | `jiit-gpu01` PBS job 21994, Ubuntu 24.04 rootfs, A100 | Task 2 adapter replay retest | Recorded warehouse bag through adapter: TRACKING, pose accuracy, save_map | PASS |
| TEST-0011 | 2026-12-22 | e465d36 | `jiit-gpu01` PBS jobs 21995–21999, Ubuntu 24.04 rootfs, A100 | Task 1 simulation bring-up in chroot | Headless OGRE2 rendering, sim launch, live sensor contract on GPU node | FAIL |
| TEST-0012 | 2026-12-22 | e465d36 | `jiit-gpu01` PBS jobs 22001–22002, Ubuntu 24.04 rootfs, A100 | Task 2 / Phase 0 gate (live) | Live sim + cuVSLAM adapter, out-and-back teleop loop, tracking, TF, save_map | PASS |
| TEST-0013 | 2026-12-22 | 56acdba | `jiit-gpu01` PBS job 22003 (contract phase), Ubuntu 24.04 rootfs, A100 | Task 1 contract retest in chroot | Live simulation sensor contract on GPU node with reliable QoS | PASS |
| TEST-0014 | 2026-12-22 | a6a6802 | `jiit-gpu01` PBS jobs 22004–22006, Ubuntu 24.04 rootfs, A100 | Tasks 3, 4, 6 runtime smoke attempts | Full mission smoke on GPU chroot: CycloneDDS participants, Nav2 costmap params, Nav2 startup gate | FAIL |
| TEST-0015 | 2026-12-22 | a6a6802 | `jiit-gpu01` PBS job 22008, 4 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Tasks 3, 4, 6 full mission smoke (45 s cap) | End-to-end sim + cuVSLAM + mapper + Nav2 + mission + eval recording + save + evaluator | FAIL |
| TEST-0016 | 2026-12-22 | f74fea8 | `jiit-gpu01` PBS job 22010, 4 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 6 smoke retest (120 s cap) | Full mission smoke after save_map concurrency fix; save/maps_saved + evaluator | PASS |
| TEST-0017 | 2026-12-22 | 8d4c063 | `jiit-gpu01` PBS job 22012, 4 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Tasks 3, 4, 6 smoke with TF refresh + faster planner (180 s cap) | Exploration recovery after TF refresh; collision-monitor zone shape | FAIL |
| TEST-0018 | 2026-12-22 | 9370df4 | `jiit-gpu01` PBS job 22016, 4 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Tasks 3, 4, 6 smoke with circular polygons (180 s cap) | Localization drift (ATE 0.615 m), sensor lag/flapping, StopZone deadlock | FAIL |
| TEST-0019 | 2026-12-22 | f7fed6d | `jiit-gpu01` PBS job 22032, 4 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Tasks 3, 4, 6 smoke with 15 Hz camera + symmetric pairing (180 s cap) | Save-map timeout, ATE 0.325 m, stuck at wall on wall-crossing goal | FAIL |
| TEST-0020 | 2026-12-22 | c6c8759 | `jiit-gpu01` PBS job 22048, 4 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2/6 smoke with 30 Hz camera + longer save timeouts (180 s cap) | Save-map reply success; ATE 1.448 m with localization flapping | FAIL |
| TEST-0021 | 2026-12-22 | 2fe8f10 | `jiit-gpu01` PBS job 22069 (aborted), 4 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 adapter input diagnostics (90 s cap, qdel after diagnostic line) | RGB/depth pairing drop counter | FAIL (diagnostic) |
| TEST-0022 | 2026-12-22 | 68eb8ad | `jiit-gpu01` PBS job 22070, 4 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Tasks 2, 3, 4, 6 smoke after pairing fix (60 s cap) | cuVSLAM SLAM startup alignment | FAIL |
| TEST-0023 | 2026-12-22 | 1a970af | `jiit-gpu01` PBS job 22092, 4 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Tasks 2, 3, 4, 6 smoke after SLAM origin aligner (180 s cap) | Startup tracking + Nav2 shelf-corner clearance + mission stuck handling | FAIL |
| TEST-0024 | 2026-12-22 | 1a970af (diag probe harness untracked) | `jiit-gpu01` PBS job 22095, 4 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2/6 diagnostic smoke with RGB/pose probe (22 s cap) | Localization with probe instrumentation + IMU/frame delivery diagnosis | FAIL (short diagnostic; localization 0.074 m PASS) |
| TEST-0025 | 2026-12-22 | 0f81854 | `jiit-gpu01` PBS job 22099, 3 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Tasks 2, 3, 4, 6 smoke after IMU-ordered timer tracking + Nav2 clearance + mission fallback (120 s cap) | Startup yaw bias and goal replacement sequencing | FAIL |
| TEST-0026 | 2026-12-22 | 0c1f2ce | `jiit-gpu01` PBS job 22104, 2 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 minimal live sim+adapter+teleop diagnostic with probe (no Nav2) | Live cuVSLAM accuracy with clean 30 Hz sensor stream; IMU/gravity timing | PASS (diagnostic; ATE 0.0074 m) |
| TEST-0027 | 2026-12-22 | 1a2f2f9 | `jiit-gpu01` PBS job 22107, 2 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 minimal live rotate-first diagnostic with startup gravity gating (clockwise -0.8 rad/s) | Gravity init at rest + CW rotation ATE/yaw | PASS (diagnostic; ATE 0.0195 m, yaw RMSE 0.0058 rad) |
| TEST-0028 | 2026-12-22 | 1a2f2f9 | `jiit-gpu01` PBS job 22109, 2 cpus/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Tasks 2, 3, 4, 6 full-stack smoke with gravity gating + replacement race fix (120 s cap) | Startup gravity init ordering vs SLAM pose graph; localization/exploration | FAIL |
| TEST-0029 | 2026-12-22 | 9af7638 | `jiit-gpu01` PBS job 22117, 1 cpu/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 adapter initialization after Odometry/Slam split | Adapter startup with split cuvSLAM objects | FAIL (code: `cuvslam.Odometry` attribute missing) |
| TEST-0030 | 2026-12-22 | c5005f2 | `jiit-gpu01` PBS job 22118, 1 cpu/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Tasks 2, 3, 4, 6 full-stack smoke with split Odometry/Slam + gravity gating (90 s cap) | Localization drift after split; Nav2/DWB shelf-corner stall | FAIL (localization PASS 0.0285 m; DWB stall) |
| TEST-0031 | 2026-12-22 | 782fd37 | `jiit-gpu01` PBS job 22120, 1 cpu/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Tasks 2, 3, 4, 6 full-stack smoke with tuned local costs + pose-jump diagnostics (90 s cap) | cuVSLAM odometry stability + DWB clearance | FAIL (ATE 0.244 m with 44 VO jump frames; stuck near wall) |
| TEST-0032 | 2026-12-22 | 7f66793 | `jiit-gpu01` PBS job 22126, 1 cpu/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 minimal live rotate-forward diagnostic (sparse startup forced keyframes) | Odometry stability with minimum 20+1 startup keyframes | FAIL (ATE 0.1535 m, 20 VO jump frames) |
| TEST-0033 | 2026-12-22 | eef3fc2 | `jiit-gpu01` PBS job 22131, 1 cpu/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 minimal live rotate-forward with synchronous SBA | Odometry stability with async_sba=false | FAIL (ATE 0.6235 m, 25 VO jump frames) |
| TEST-0034 | 2026-12-22 | 28f5d52 | `jiit-gpu01` PBS job 22135, 1 cpu/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 minimal live rotate-forward visual-only baseline (use_imu=false) | Visual-only cuVSLAM baseline on same trajectory | PASS (diagnostic; ATE 0.0165 m, 0 jumps) |
| TEST-0035 | 2026-12-22 | 2ef1c40 | `jiit-gpu01` PBS job 22138, 1 cpu/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 minimal live rotate-forward with IMU + verbose cuVSLAM | IMU odometry stability with verbose diagnostics | FAIL (ATE 0.1561 m, 9+ jump frames) |
| TEST-0036 | 2026-12-22 | 7d422d9 | `jiit-gpu01` PBS job 22139, 1 cpu/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 minimal live rotate-forward with IMU + rig_from_imu log | IMU odometry stability | FAIL (ATE 0.2873 m, jumps from t=12.67) |
| TEST-0037 | 2026-12-22 | 7d422d9 + working-tree lever-arm toggle (true) | `jiit-gpu01` PBS job 22140, 1 cpu/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 minimal live rotate-forward with IMU (raw IMU/GT logging) | IMU odometry stability and raw sensor health | FAIL (catastrophic divergence, ATE 133.2 m; save_map timeout) |
| TEST-0038 | 2026-12-22 | 9b0624f | `jiit-gpu01` PBS job 22142, 1 cpu/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 minimal live rotate-forward with state diagnostics | Rerun with keyframe/observation diagnostics | BLOCKED (sim boot exceeded 240 s under node CPU saturation) |
| TEST-0039 | 2026-12-22 | 9b0624f (adapter) | `jiit-gpu01` PBS job 22146, 1 cpu/1 gpu/16 GB, Ubuntu 24.04 rootfs, A100 | Task 2 offline replay of recorded bag-1 | Replay current adapter on clean recorded sensors | FAIL (invalid replay input: 4.125 s startup gap/56 frames dropped; ATE 2.9344 m) |
| TEST-0040 | 2026-12-22 | 9b0624f / 186d57e | `jiit-cn01` PBS workq jobs 22153/22154, 8 cpus, no GPU; plus failed login-node attempt | Task 2 CPU-only recording harness for offline replay datasets | Record continuous RGB-D/IMU/GT bag of rotate+forward trajectory | PASS (infrastructure; bag-rotcpu2 and bag-rotcpu3 clean, 33 ms frames) |
| TEST-0041 | 2026-12-22 | d7d5fa1 (+84f59cb) | `jiit-gpu01` PBS job 22173 / 22176, 1 cpu / 1 gpu, Ubuntu 24.04 rootfs, A100 | Task 2 offline replay variants on `bag-rotcpu3` (rate 0.35) | Isolate IMU glitch: base / visual / noise / dense / noforce / async-sba | FAIL (RGB-D-only visual PASS: ATE 0.0115 m, 0 jumps; all IMU cases FAIL) |
| TEST-0042 | 2026-12-22 | 84f59cb | `jiit-gpu01` PBS job 22177, 1 cpu / 1 gpu, Ubuntu 24.04 rootfs, A100 | Task 2 offline replay variants (batch 2) | SLAM off / synchronous SLAM / motion model off | FAIL (all IMU variants glitch; slamsync ATE 57.80 m) |
| TEST-0043 | 2026-12-22 | 84f59cb | `jiit-gpu01` PBS job 22178, 1 cpu / 1 gpu, Ubuntu 24.04 rootfs, A100 | Task 2 offline replay late-force experiment | Delay forced keyframes to pair 250–311 until gravity init | FAIL (partial; 19 jumps, gravity tilted; job cancelled) |
| TEST-0044 | 2026-12-22 | 84f59cb | `jiit-gpu01` PBS jobs 22180–22183, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Task 2 offline replay IMU noise sweep | Inflate IMU noise (10×/100× RealSense, accel-only, gyro-only) | FAIL (all 4 variants glitch: ATE 0.0725–1.1923 m) |
| TEST-0045 | 2026-12-22 | f5fad17 | `jiit-gpu01` PBS job 22303, 1 cpu / 1 gpu, Ubuntu 24.04 rootfs, A100 | Task 2 offline replay with production RGB-D-only default | Verify production cuVSLAM config on `bag-rotcpu3` | PASS (ATE 0.0045 m, max 0.0094 m, 0 jumps, save_map OK) |
| TEST-0046 | 2026-12-22 | f5fad17 | `jiit-gpu01` PBS job 22304, 1 cpu / 1 gpu, Ubuntu 24.04 rootfs, A100 | Tasks 2/6 full-stack smoke with production RGB-D-only default (120 s cap) | Full stack localization, mission, Nav2, collisions, maps, evaluator | FAIL (ATE 1.174 m constant 0.134 rad yaw offset; 1621 collisions; coverage 0.405; INCOMPLETE) |
| TEST-0047 | 2026-12-22 | e787ff1 (working tree adapter fix; old bond_timeout 4 s) | `jiit-gpu01` PBS job 22309, 1 cpu / 1 gpu, Ubuntu 24.04 rootfs, A100 | Tasks 2/6 smoke with startup keyframe gate while 2 seed jobs started | Validate RGB-D-only startup gate | FAIL (invalid due to shared-node CPU stall: camera gap 0.363 s, 4 localization LOST transitions, Nav2 lifecycle bond timeouts at 4 s killed collision_monitor/controller_server) |
| TEST-0048 | 2026-12-22 | e787ff1 (old 4 s bond config loaded) | `jiit-gpu01` PBS jobs 22315/22316/22317, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance seeds 11/22/33 attempt 3 | Three full warehouse runs (1800 s cap) | FAIL (invalid: jobs 22315/22316 both lost collision_monitor heartbeat for 4 s at 20:02:47 UTC when third stack 22317 launched; runs canceled before completion) |
| TEST-0049 | 2026-12-22 | e787ff1 | `jiit-gpu01` PBS jobs 22318/22319, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 4 seeds 11/22 | Two concurrent full-stack runs with 30 s bond timeout | FAIL (aborted after ~11 min stuck at launch: 30/2 log lines, no advance; per-run `setup_path` isolation added in 5db0f3c) |
| TEST-0050 | 2026-12-22 | e787ff1 | `jiit-gpu01` PBS job 22321, 1 cpu / 1 gpu, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 5 seed 22 | Full-stack startup under load | FAIL (spawner FATAL: could not contact /controller_manager/list_controllers within 60 s; controller_manager loaded 19 s later; robot never moved; fallback spawner added fefe36b) |
| TEST-0051 | 2026-12-22 | e787ff1 | `jiit-gpu01` PBS jobs 22320/22323, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 5 seed 11 solo + concurrent seed 22b | Validate startup-keyframe fix live and run seed 11 | FAIL (aborted: localization fix verified live on seed 11 — startup keyframe after 2 pairs, goal 1 reached within 0.18 m — then launching second stack at 20:48:30 starved seed 11: max_img_gap 0.264 s, 3 LOST recoveries, goals 2–4 aborted, 1 viewpoint blacklisted; both canceled at 20:52) |
| TEST-0052 | 2026-12-22 | e787ff1/5db0f3c/aee205d (aborted) | `jiit-gpu01` PBS jobs 22324/22325/22326, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 6 seeds 11/22/33 simultaneous | All three concurrent full warehouse runs with isolated setup, 30 s bond, controller fallback, startup-keyframe gate | FAIL (aborted at sim ~200 s: seed 22 and 33 moving with accurate localization and 0 collisions; seed 11 DWB deadlocked at ±0.042 rad/s due to GoalAlign vs PathAlign conflict near 180°, GoalAlign removed in fd4a955; all killed and restarted as TEST-0053) |
| TEST-0053 | 2026-12-22 | fd4a955 (+2f5b707) | `jiit-gpu01` PBS jobs 22337/22338/22339, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 7 seeds 11/22/33 simultaneous, 1800 s cap | Full warehouse runs after DWB GoalAlign removal | FAIL (aborted ~22:40 UTC: all seeds booted/tracked accurately, 0 collisions, seed 11 deadlock fixed and reached goal 1; all 3 stuck selecting viewpoints inside solid shelves/barriers that LiDAR saw through open visual meshes; fixed by solid visual boxes 9246758) |
| TEST-0054 | 2026-12-22 | 9246758 (+8d6e869) | `jiit-gpu01` PBS jobs 22340/22341/22342, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 8 seeds 11/22/33 simultaneous, 1800 s cap | Full warehouse runs with solid shelf/barrier visual overlays | FAIL (aborted ~23:32 UTC: overlays confirmed in lidar scans; mapped shelf faces still free in `/map`; root cause `mapper_core.integrate_scan` ignored `yaw`, mapping every scan in robot-0 orientation; fixed in 739645e with yaw applied + endpoint free-trace margin; s33 also hit transient multi-process SIGSEGV) |
| TEST-0055 | 2026-12-22 | 739645e + 5287f7b | `jiit-gpu01` PBS jobs 22350/22351/22352, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 9 seeds 11/22/33 simultaneous, 1800 s cap | Full warehouse runs after mapper yaw + endpoint-margin fix | FAIL (aborted ~00:25 UTC: occupancy map fixed — 2600+ occupied cells, shelf faces mapped occupied, 0 collisions; but seed 11 and seed 33 stuck rotating in place at ±0.042 rad/s after goal replacement put a new path behind the robot (DWB 180° PathAlign local minimum); fixed with Nav2 RotationShimController in 5d3804b) |
| TEST-0056 | 2026-12-23 | 5d3804b | `jiit-gpu01` PBS jobs 22358/22359/22360, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 10 seeds 11/22/33 simultaneous, 1800 s cap | Full warehouse runs with Nav2 RotationShimController | FAIL (aborted ~00:49 UTC: rotation shim active but `closed_loop: true` read missing `/odom` velocity (0) so clamped rotation to max_angular_accel*dt = 0.05 rad/s; live `closed_loop=false` override immediately ramped to 0.8 rad/s and drove 0.5 m/s; fixed in d33d9c3 and rerun clean) |
| TEST-0057 | 2026-12-23 | d33d9c3 | `jiit-gpu01` PBS jobs 22361/22362/22363, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 11 seeds 11/22/33 simultaneous, 1800 s cap | Full warehouse runs with open-loop rotation shim and fixed mapper | FAIL (aborted ~02:56 UTC: all seeds navigated and mapped correctly, 0 collisions, coverage 33%→54–72%; seeds 11/22 stuck repeating the same open-boundary viewpoint at the unclosed warehouse doorway y≈-25 with gain~47 m² but zero new cells because LiDAR returns inf outside; retired cluster fix 361a055 and rerun) |
| TEST-0058 | 2026-12-23 | 361a055 (+6c96975) | `jiit-gpu01` PBS jobs 22374/22375/22378, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 12 seeds 11/22/33 simultaneous, 1800 s cap | Full warehouse runs with unproductive cluster retirement | FAIL (aborted ~05:26 UTC: seeds moved/mapped, 0 collisions, coverage 59-65%; s11 retired one 174-cell doorway cluster then kept chasing exterior viewpoints through the open doorway; exterior strip mapping counted as productive progress while interior top half stayed unexplored; s22 also hit spawner fallback bug, fixed 6c96975; added 12 m no-frontier dead zones in cd18204 and rerun) |
| TEST-0059 | 2026-12-23 | cd18204 | `jiit-gpu01` PBS jobs 22459/22460/22461, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 13 seeds 11/22/33 simultaneous, 1800 s cap | Full warehouse runs with dead zones and spawner fix | FAIL (aborted ~08:30 UTC: s22/s33 reached 77.5%/82.4% coverage, s11 72.6%, 0 collisions; s11 stuck at doorway because candidate goals failed `viewpoint became invalid` before completion so zero-progress retirement never fired; invalid failures only blacklisted 1 m point; fixed d6c1a2b to retire cluster + 12 m zone on invalid too) |
| TEST-0060 | 2026-12-23 | d6c1a2b | `jiit-gpu01` PBS jobs 22509/22510/22511, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 14 seeds 11/22/33 simultaneous, 1800 s cap | Full warehouse runs with invalid-viewpoint zone retirement | FAIL (aborted ~10:43 UTC: s22 healthy at 68.9% coverage; s11/s33 reached the open bottom doorway, INF-beam ratio ~50% and walked onto exterior strip via productive-looking goals; s11 coverage stalled/wavered ~62–67%, s33 61.6% heading outward; fixed 5ffead2 with LiDAR INF-beam open-boundary detector adding no-frontier zone around robot) |
| TEST-0061 | 2026-12-23 | 5ffead2 | `jiit-gpu01` PBS jobs 22565/22566/22567, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 15 seeds 11/22/33 simultaneous, 1800 s cap | Full warehouse runs with INF-beam open-boundary zones | FAIL (s22 aborted FAILED_SAFE: LOST recovery window 10 sim s expired while cuVSLAM image gap 0.894 s sim stalled under node load; adapter recovered 1.3 sim s later; recovery_window_s 10→60 in d151832; s11 had 32 transient LOST, s33 0; 0 collisions. Attempt16 jobs 22578-80 superseded during boot by merge with origin envelope commits; rerun as TEST-0062) |
| TEST-0062 | 2026-12-23 | d151832 | `jiit-gpu01` PBS jobs 22581/22582/22583, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 17 seeds 11/22/33 simultaneous, 1800 s cap | Full warehouse runs with envelope clip + INF zones + 60 s recovery | FAIL (aborted ~14:31 UTC: s11/s33 healthy, 0 collisions/losses, coverage 68%/56%; s22 cuVSLAM RGB-D odometry glitched at sim 235–260 with 8 VO jump frames up to 4.64 m/s while facing the flat grey solid shelf box at (8.86,7.06), drifting 2.2 m from GT and stalling; fixed with textured PBR solid visuals in 8dc67c2) |
| TEST-0063 | 2026-12-23 | 8dc67c2 | `jiit-gpu01` PBS jobs 22587/22588/22589, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 18 startup (aborted) | PBR textured solid visuals | FAIL (aborted during startup ~15:02 UTC: Gazebo warned `XML Element[diffuse_map] ... not defined` under `material/pbr/metal`; SDF metal workflow requires `albedo_map`, so boxes remained flat grey; fixed 0eae2ad) |
| TEST-0064 | 2026-12-23 | 0eae2ad | `jiit-gpu01` PBS jobs 22591/22592/22593, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 19 seeds 11/22/33 simultaneous, 1800 s cap | Full warehouse runs with textured shelf visuals + renderer tooling | FAIL (aborted ~17:38 UTC: 0 collisions, 0 VO jumps, 0 tracking losses initially then load losses recovered; live pose errors grew to s11 slam 0.85 m/VO 0.17 m, s22 0.35 m, s33 slam 0.37 m/VO 1.16 m by sim 360–512 — periodic checker on all boxes caused visual aliasing/drift and wrong loop closures; unique non-periodic per-box PBR textures in 02a32ad) |
| TEST-0065 | 2026-12-23/24 | 02a32ad (+e28c452/bf4078d) | `jiit-gpu01` PBS jobs 22596/22597/22598, 1 cpu / 1 gpu each, Ubuntu 24.04 rootfs, A100 | Acceptance attempt 20 seeds 11/22/33 complete 1800 s cap | Final run after unique PBR shelf textures + envelope/INF zones + renderer outputs | FAIL (all 3 FINISHED, 0 collisions, maps saved, map.png+replay.mp4 generated; coverage 64.18%/82.45%/81.88% <95%, ATE 0.620/0.783/0.395 m >0.25 due long-run drift/loop closures and dead-zone coverage plateaus; v0.1.0 not tagged; outputs archived docs/acceptance/attempt20) |
| TEST-0066 | 2026-12-24 | 29ca0b0 (working tree A1–A3) | login node `jiit-master`, repo-local pixi Python 3.12 (pure logic/offline only) | Recovery A1–A3: coverage diff, cluster-only retirement, physical footprint radius | Pure-logic/config checks and attempt-20 coverage diagnostic | PASS (86 pytest; attempt-20 missed components are large unexplored regions inside retired radial dead-zone circles; dead-zone API removed; physical footprint 0.3092 m -> evaluator default 0.31 m, same 7-cell 433,669-cell mask) |
| TEST-0067 | 2026-12-24 | 9ef9e98/08b6a80 (A4) | `jiit-gpu01` PBS job 22696 (3 cpu/1 gpu; 4th cpu unavailable), Ubuntu 24.04 rootfs, A100 | Recovery A4 single diagnostic seed 11, 1800 s cap | Cluster-only retirement + envelope + radius 0.31 | FAIL (INCOMPLETE at sim 1800: coverage 82.22% <95%, ATE 1.925 m >0.25, 34 losses/30 map jumps, save_map timed out at 1200 s wall with 471 MB DB; 0 collisions, occupancy map saved; coverage improved from 64% attempt20 but still 22% short) |
| TEST-0068 | 2026-12-24 | dc2edfe | `jiit-gpu01` PBS job 22699 (3 cpu/1 gpu), Ubuntu 24.04 rootfs, A100 | B2.1 diagnostic full bag capture, seed 11 | `RECORD_BAG=1`, cluster-only retirement + envelope + radius 0.31, save timeout extended | FAIL (INCOMPLETE at 1800 s: coverage 71.24% <95%, ATE 1.489 m >0.25, 157 losses/45 map jumps, 0 collisions, both maps saved; 43.5 GiB MCAP bag captured: 60,226 RGB, 60,235 depth, 60,238 info, 198,787 IMU, 94,660 GT, 3 tf_static) |
| TEST-0069 | 2026-12-24 | c2e4343 + replay options | `jiit-gpu01` PBS job 22740 (2 cpu/1 gpu), Ubuntu 24.04 rootfs, A100 | B2.2 replay smoke, rate 5.3, 45 s wall | Fast replay trial from bag start (no startup wait) | FAIL (invalid accelerated diagnostic: missed startup stationary window and input 30 fps exceeded ~5 fps shared-A100 adapter throughput; 107 poses, ATE 5.456 m, no tracking; fixed by rate 1.0 + start offset + skip-save-map) |
| TEST-0070 | 2026-12-24 | working tree replay options | `jiit-gpu01` PBS job 22741 (2 cpu/1 gpu), Ubuntu 24.04 rootfs, A100 | B2.2 replay validation segment: offset 55 s, duration 200 s, rate 1.0, skip save | `replay_phase0.py --skip-save-map --start-offset 55 --playback-duration 200` | PASS (replay runner works: 1028 poses, ATE 0.0065 m / max 0.016 m over t_sim 17.9-53.6, 99.17% tracking after first, 0 vo/map jumps, 900 pairs, 13/915 RGB drops, 214 s wall; confirms rate 1.0 reproduces live adapter cadence) |
| TEST-0071 | 2026-12-24/25 | 9bebb60 (fix 8207e98) | `jiit-gpu01` PBS job 22742 (3 cpu/1 gpu, stopped at 10:42), Ubuntu 24.04 rootfs, A100 | B2.3 replay matrix at rate 1.0 (baseline, planar, slamsync; stopped before no_async completed) | Full-bag replay rate 1.0 with `replay_phase0.py --skip-save-map --start-offset 54` | FAIL (invalid: adapter throughput ~4.2-5.0 fps vs 5.66 fps bag input dropped 12-47% frames; leaked adapter nodes from prior candidates compounded contention; baseline ATE 16.33 m / 62 map jumps / tracking 0.756; planar 67.10 m / 0.129; slamsync 82.11 m / 0.186; fixed by process-group cleanup + rate 0.5 matrix) |
| TEST-0072 | 2026-12-25 | f73b407 + replay fix 8207e98 | `jiit-gpu01` PBS job 22767 (2 cpu/1 gpu), Ubuntu 24.04 rootfs, A100 | B2.2 rate-0.5 replay validation after process-group cleanup fix | `replay_rate=0.5`, start offset 54 s, 300 s bag prefix (~57 s sim), `--skip-save-map` | PASS (REPLAY_OK; 609.15 s wall; ATE RMSE 0.0105 m, max 0.0204 m, 1581 poses, 100% tracking after first, 0 VO/map jumps, 1502 rgb_rx / 1500 pairs / 1 rgb_drop; adapter process exited rc=0 and `ps` confirmed no orphan adapters) |
| TEST-0073 | 2026-12-25 | 3c6e54a (r05 matrix script a00f5da) | `jiit-gpu01` PBS job 22769 (3 cpu/3 parallel workers on GPUs 1/5/2), Ubuntu 24.04 rootfs, A100 | B2.3 full-bag replay wave 1 at rate 0.5: baseline / planar / slamsync | `replay_phase0.py --skip-save-map --start-offset 54` full bag, rate 0.5 | PASS (replay comparison: baseline ATE 0.3615 m, 16 map jumps; slamsync 0.1062 m, 15 jumps, 99.96% tracking, 17/60017 RGB drops — candidate leader; planar 16.3899 m rejected; wave 2 still running) |
| TEST-0074 | 2026-12-25 | 391e405 (matrix a00f5da/3c6e54a) | `jiit-gpu01` PBS job 22769 (3 cpu; 3 parallel workers, GPUs 1/5/2), Ubuntu 24.04 rootfs, A100 | B2.3/B2.4 wave-2 full-bag candidates + diagnostics; select/apply winner | rate 0.5 full-bag `async_sba=false`, `use_motion_model=false`; 5000 s prefix `use_slam=false` rate 0.5 and baseline rate 0.25 | PASS (replay selection: slamsync remains winner 0.1062 m; no_async 0.2058 m valid but worse; no_motion 1.386 m rejected; diagnostics no loss; applied `slam_sync_mode: true` + adapter default + assertion, 90 tests; confirmation replay job 22801 running) |
| TEST-0075 | 2026-12-25/26 | 391e405/ab865fb | `jiit-gpu01` PBS job 22801 (2 cpu/1 gpu, 7 h walltime), Ubuntu 24.04 rootfs, A100 | B2.4 confirmation full-bag replay with applied `slam_sync_mode=true` defaults (no override params) | `replay_phase0.py --rate 0.5 --skip-save-map --start-offset 54` full bag | PASS (replay confirmation: ATE RMSE 0.2473 m ≤0.25, max 0.4382 m, 15 map jumps, 99.92% tracking, 60,035 poses, 60,019 RX / 18 RGB drops, sync mode logged; wall 21,240.8 s) |
| TEST-0076 | 2026-12-26 | 391e405/4ef30fe (sync_mode=true) | non-headless GUI via `run_acceptance_gui.sh` over SSH X11 on `jiit-gpu01` (GPU 4, domain 91), Ubuntu 24.04 rootfs, A100 | B4 non-headless acceptance attempt 21, seeds 11/22/33 sequential | `TIME_LIMIT=1800 TIMEOUT_S=25200 SEEDS="11 22 33" RUN_TAG=accept-recovery-final1 scripts/cluster/run_acceptance_gui.sh` with applied `slam_sync_mode=true` | FAIL (0/3: seed11 FAILED_SAFE sim 1440.8, coverage 64.86%, ATE 0.690 m, 483 losses; seed22 INCOMPLETE sim 1808.3, coverage 37.73%, ATE 0.590 m, 1213 losses; seed33 INCOMPLETE sim 1817.9, coverage 40.48%, ATE 0.578 m, 1018 losses; 0 collisions, maps saved, map.png/replay.mp4 generated; 547-1256 TRACKING->LOST transitions, paths 17-64 m; sync mode blocks at live RTF 0.37-0.46) |
| TEST-0077 | 2026-12-26 | 32ef091 + RTF cap working tree | non-headless GUI via `run_acceptance_gui.sh` on `jiit-gpu01` GPU 4, Ubuntu 24.04 rootfs, A100 | B4 non-headless seed 11 retry with `async_sba=false`/`slam_sync_mode=false` (aborted) | `SEEDS=11`, 1800 s cap; first launch hung on stale GUI state; second ran at RTF ~0.35-0.40 with 48 localization losses by t_sim 97.5 | FAIL (aborted: 61 TRACKING→LOST, 48 PAUSE_RECOVERY by sim 97.5 s, 2100 pairs/2133 RGB rx/29 drops, max_img_gap 1.812 s; adapter ~8 fps wall capacity vs 11-14 fps camera; stale `/tmp/.gz/gui` hang fixed by per-seed cleanup; added 0.15 RTF physics cap) |
| TEST-0078 | 2026-12-26 | 333b886 (async_sba=false, RTF cap 0.15) | non-headless GUI via `run_acceptance_gui.sh` on `jiit-gpu01` GPU 5, Ubuntu 24.04 rootfs, A100 | B4 non-headless seed 11 with RTF cap 0.15, async_sba=false/sync=false | `SEEDS=11 RUN_TAG=accept-recovery-final3 TIME_LIMIT=1800 TIMEOUT_S=18000` | FAIL (INCOMPLETE sim 1904.8; coverage 77.12% <95%, ATE 2.352 m >0.25, 0 collisions, maps+map.png+replay.mp4 OK; RTF cap fixed tracking: 7 losses/57,300 pairs/2 drops; late 10 m SLAM map jump at t=1750 + 4.8 m VO drift warps map; GT path covered warehouse but map misses west/north) |
| TEST-0079 | 2026-12-26 | e77a020 (sync_mode=true, async_sba=true, RTF cap 0.15) | non-headless GUI via `run_acceptance_gui.sh` on `jiit-gpu01` GPU 5, Ubuntu 24.04 rootfs, A100, domain 91 | B4 non-headless seed 11 retest of replay winner under RTF cap 0.15 | `SEEDS=11 RUN_TAG=accept-recovery-final4 TIME_LIMIT=1800 TIMEOUT_S=18000` | FAIL (INCOMPLETE sim 1947.8; coverage 71.61% <95%, ATE 2.594 m >0.25, 0 collisions, maps+map.png+replay.mp4 OK; 36 losses/59 TRACKING→LOST/10 map jumps; map-vs-VO 8.7 m; 93 tests; B3 stop/report + design amendment; no tag) |
| TEST-0080 | 2026-12-26 | 4d30944 (approved pose-graph docs) | login `jiit-master`, repo-local Pixi Python 3.12 (pure logic/offline analysis) | Task 0 docs/approval + Task 2 pure planar pose-graph core + IMU axis check | `pytest -q` (11 pose-graph tests); offline old-bag gyro-vs-GT analysis | PASS (pure logic/offline: SE2 chain, 2000-node/6000-factor optimize 0.161 s, false 10 m closure rejected, pending/limiter/untrusted tests; old bag 198,787 IMU vs 94,660 GT: gyro-z corr 1.0000, scale 1.005 at 1 s, x/y ~0, sign +; 108 tests at that commit) |
| TEST-0081 | 2026-12-26 | 9bab926 | login `jiit-master`, repo-local Pixi Python 3.12 | Task 3 adapter integration/config + replay diagnostics checks | `pytest -q` (111 tests), compileall, YAML parse | PASS (config pose-graph params parse disabled until replay, async cuVSLAM SLAM/async SBA baseline; pure conversion helpers; single TF broadcaster/wheel subscription/adapter wiring static tests; replay parser + map->odom timeseries helper tests; all 111 passed) |
| TEST-0082 | 2026-12-26 | eeed74f (+ temporary async_sba=false capture runtime) | non-headless GUI via `run_acceptance_gui.sh` on `jiit-gpu01` GPU 1, Ubuntu 24.04 rootfs, A100, domain 92 | Task 1 new long diagnostic bag capture with `/navsimu/wheel_odom` | `EXTRA_ARGS=--record-bag SEEDS=11 RUN_TAG=bag-posegraph2 TIME_LIMIT=1800 TIMEOUT_S=23400`; RTF cap 0.15; pose graph disabled | PASS (capture verified: 39.1 GiB MCAP, 12,307.0 s wall, sim 0.5–1834 s; 55,564 RGB/depth/info, 183,359 IMU, 87,287 `/navsimu/wheel_odom` stamps 1.056–1834.062 overlapping camera 0.510–1834.074, 87,313 GT, 611,359 clock, 3 tf_static; diagnostic run itself INCOMPLETE coverage 58.08% ATE 0.662 m, 0 collisions, maps/outputs OK, 266 losses) |
| TEST-0083 | 2026-12-26 | 7ec4be9 (fix) | `jiit-gpu01` PBS replay jobs 22902/22933 (partial diagnostics) + pure finite-difference check on login node | Pose-graph dev replay diagnostics + Jacobian audit | New-bag posegraph/oldbag posegraph partial runs; analytic vs finite-difference Jacobian | FAIL (diagnostic: SLAM unary y-Jacobian bug wrote y-derivative into x residual row; graph biased ~0.30 m at t250–450, persistent `xy_gate` rejections 0.303–0.311 m, old bag untrusted; domino on finite-diff max error 4.856; fixed in 7ec4be9 with regression test; 113 tests pass; partial runs cancelled/invalid) |
| TEST-0084 | 2026-12-27 | 7ec4be9 (fixed Jacobian) | `jiit-gpu01` PBS jobs 22938/22939/22940 (2 cpu/1 gpu each, new-bag dev prefix 2100 s record ≈310 s sim, rate 0.5) | Pose-graph dev tuning A/B/C after Jacobian fix | `pose_graph_enabled:=true` with default sigmas, looser wheel/gyro, loosest all | PASS (prefix replay gates: A ATE 0.0464 m, B 0.0531 m, C **0.0100 m**; C max 0.025 m, final 0.0095 m, 296 accepted/0 rejected, pending 0, untrusted 0, opt 16.84 ms, max map→odom step xy/yaw 0.00495, tracking 1.0, 0 RGB drops; C frozen, full new-bag C + default backup + old-bag held-out C launched) |
| TEST-0085 | 2026-12-27 | 03fc11c | `jiit-gpu01` PBS job 22932 (2 cpu/1 gpu, GPU 5), Ubuntu 24.04 rootfs, A100 | Task 4 full-bag new-bag baseline replay (`pose_graph_enabled=false`) | `replay_phase0.py --bag <39.1GiB new bag> --rate 0.5 --timeout 25000 --skip-save-map`; baseline 55,560 poses | PASS (REPLAY_OK; ATE RMSE 0.2083 m ≤0.25, max 0.6009 m, final 0.2089 m; tracking 1.0, 55,500 pairs/0 drops, wheel 87,191/0 invalid/0 late; late windows 1200–1500 ATE 0.372 m / 1500–1834 0.281 m with raw jumps at t=1431.21 (6.09 m/s) and t=1609.24 (4.20 m/s); wall 24,626 s) |
| TEST-0086 | 2026-12-27 | 03fc11c | `jiit-gpu01` PBS job 22943 (GPU 2, 7 h walltime, domain 98), Ubuntu 24.04 rootfs, A100 | Task 4 full old-bag held-out replay with frozen tuneC, wheel factor unavailable/disabled | `replay_phase0.py --bag <old 44 GiB bag> --rate 0.5 --start-offset 54 --timeout 21500 --skip-save-map --adapter-param pose_graph_enabled:=true ...tuneC` | PASS (REPLAY_OK; ATE RMSE 0.1210 m ≤0.25, max 0.2287 m, final 0.1483 m; 60,203 poses, tracking 1.0, 8 RGB drops, wheel_rx=0; 1,935 accepted / 0 rejected; pending 0, untrusted 0; opt 26.22 ms; limiter max step xy 0.008676 m / yaw 0.00495 rad = ≤0.15 rates; raw jumps 14 max 5.69 m/s; wall 21,241 s) |
| TEST-0087 | 2026-12-27 | 03fc11c | `jiit-gpu01` PBS job 22941 (GPU 3, 8 h walltime, domain 96), Ubuntu 24.04 rootfs, A100 | Task 4 full new-bag replay, default sigmas backup | `replay_phase0.py --bag <new 39.1 GiB bag> --rate 0.5 --timeout 25000 --skip-save-map --adapter-param pose_graph_enabled:=true` | PASS (REPLAY_OK; ATE RMSE 0.1152 m, max 0.4700 m, final 0.0459 m; 55,562 poses, tracking 1.0, 0 RGB drops, wheel 87,187/0 invalid; 1,790 accepted / 0 rejected, pending 0, untrusted 0; opt 105.54 ms; limiter 0.00495 m & rad; raw jumps 5 max 7.0 m/s; wall 24,624 s) |
| TEST-0088 | 2026-12-27 | 03fc11c | `jiit-gpu01` PBS job 22942 (GPU 1, 8 h walltime, domain 97), Ubuntu 24.04 rootfs, A100 | Task 4 full new-bag replay, frozen tuneC primary | `replay_phase0.py --bag <new 39.1 GiB bag> --rate 0.5 --timeout 25000 --skip-save-map --adapter-param pose_graph_enabled:=true ...tuneC` | PASS (REPLAY_OK; ATE RMSE 0.1185 m ≤0.25, max 0.3424 m, final 0.1160 m; 55,560 poses, tracking 1.0, 0 RGB drops, wheel 87,191/0 invalid/0 late; 1,790 accepted / 0 rejected, pending 0, untrusted 0; opt 104.47 ms; limiter max step 0.00495 m & rad exact 0.15 m/s·0.033 s; raw jumps 3 max 6.57 m/s; wall 24,624 s); tuneC frozen into cuvslam.yaml/adapter defaults/tests |
| TEST-0089 | 2026-12-27 | 6c11ee9 + queue fix | non-headless GUI via `run_acceptance_gui.sh` on `jiit-gpu01` GPU 1, domain 91 (diagnostic seed 11 aborted) + pure queue regression tests | Task 5 live diagnostic seed 11 (`posegraph-diag1`) | `SEEDS="11" RUN_TAG=posegraph-diag1 TIME_LIMIT=1800 TIMEOUT_S=20000` with frozen tuneC enabled | FAIL (diagnostic aborted: 17 localization losses in first ~65 sim s, robot stuck ~0.7 m; root cause live RGB backlog: 4.5 frames/s wall arrival vs ~3.7 tracked/s; multi-frame queue drain blocked health/TF timers >0.5 sim TTL; fixed with max_pending_rgb_frames=4 + one tracked frame per timer callback + tests; 115 tests pass) |
| TEST-0090 | 2026-12-27 | 11b3feb | non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 1, domain 91, seed 11 diagnostic run (`posegraph-diag2`) | Task 5 live diagnostic seed 11 with frozen tuneC | `SEEDS="11" RUN_TAG=posegraph-diag2 TIME_LIMIT=1800 TIMEOUT_S=20000` | FAIL (FAILED_SAFE t=460.6 s, coverage 0.507, ATE 1.166 m, 0 collisions, maps/artifacts OK; 0 queue-loss cascade now, but pending-timeout logic wrongly latched untrusted at t=383 on 0.283 m residual pending after rejecting newest candidate → LOST; separate live VO/SLAM excursion ~1.9 m mid-run; untrusted logic fixed + regression test, 116 tests; investigating frame-rate/false-closure effect with rate-1.0 replay) |

## Entry template

Copy this block for every new test attempt and add a row to the index and summary.

```markdown
### TEST-NNNN — Short title

- **Date (UTC):**
- **Result:** PASS | FAIL | BLOCKED | NOT RUN
- **Commit:**
- **Host:** (name, OS, GPU if relevant)
- **Plan area / phase:**
- **Retest of:** (ID, or "none")
- **Command / check:**
- **Expected:**
- **Actual:** (key output lines and exit code)
- **Evidence:** (inline output, or path inside this repository such as `runs/...`)
- **Cause / fix:** (for failures and blockers; commit of fix if known)
- **Next step / retest ID:**
```

## Entries

### TEST-0001 — Phase 0 simulation and cuVSLAM gate

- **Date (UTC):** 2026-12-22
- **Result:** BLOCKED
- **Commit:** n/a (docs baseline; implementation not started)
- **Host:** Windows authoring host
- **Plan area / phase:** Task 1 bring-up and Task 2 Phase 0 gate
- **Retest of:** none
- **Command / check:** Not attempted. The planned checks are `scripts/check_contract.py`, `/navsimu/localization/status`, `tf2_echo map base_link`, teleoperated loop in the warehouse, and the cuVSLAM `save_map` service.
- **Expected:** All canonical sensor topics pass the contract check; cuVSLAM reports `TRACKING` around a warehouse loop, publishes finite `map → base_link`, and saves a non-empty `cuvslam_map/`.
- **Actual:** Not run. This machine has no Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, CUDA GPU runtime, or cuVSLAM wheel. The simulation overlay code has not been written yet.
- **Evidence:** This entry only; no runtime output exists.
- **Cause / fix:** Prerequisites missing: runtime host, supplied robot/environment/map repositories, overlay implementation.
- **Next step / retest ID:** On the Ubuntu runtime host, complete Task 1 and Task 2, then run the gate under a new ID. A failed Phase 0 gate blocks mapper and planner validation until fixed.

### TEST-0002 — Pure-logic unit checks

- **Date (UTC):** 2026-12-22
- **Result:** NOT RUN
- **Commit:** n/a (docs baseline)
- **Host:** Windows authoring host (checks not attempted)
- **Plan area / phase:** Tasks 2–7 pure-logic tests (`localization_core`, `mapper_core`, `frontier_core`, `mission_core`, `map_io`, evaluator metrics)
- **Retest of:** none
- **Command / check:** Planned: `pytest navsimu_ws/src/navsimu_explorer/test navsimu_ws/src/navsimu_bringup/test navsimu_ws/src/navsimu_eval/test -v`
- **Expected:** All unit tests pass.
- **Actual:** Not run. No implementation or test files exist yet. This authoring machine is not the runtime test host.
- **Evidence:** This entry only.
- **Cause / fix:** Implementation not started.
- **Next step / retest ID:** Write the core modules and tests from `docs/plan.md`; run on the Ubuntu runtime host (or another host with the allowed Python packages) and log a new ID.

### TEST-0003 — Pure-logic unit tests and static config checks

- **Date (UTC):** 2026-12-22
- **Result:** PASS
- **Commit:** 4b91878 (code on branch `build/foundation`; log and `pytest.ini` committed next)
- **Host:** Windows authoring host, Python 3.14.3 in repo-local `.venv` (numpy 2.5.5, scipy 1.18.1, pyyaml 6.0.5, pytest 9.2.0). **Not the runtime host; no ROS 2, Gazebo, cuVSLAM, or Nav2 was executed.**
- **Plan area / phase:** Tasks 2, 3, 4 (config checks only), 5, 6 (pure core + map I/O), 7 (metrics, recorder file writer, evaluator CLI)
- **Retest of:** TEST-0002 (first actual execution of the pure-logic suite)
- **Command / check:**
  - `.\.venv\Scripts\python -m pytest -q`
  - `.\.venv\Scripts\python -m compileall -q navsimu_ws/src scripts`
  - `.\.venv\Scripts\python -c "import yaml, pathlib; files=list(pathlib.Path('navsimu_ws/src/navsimu_bringup/config').glob('*.yaml')); [yaml.safe_load(p.read_text(encoding='utf-8')) for p in files]; print('yaml OK', len(files), 'files')"`
- **Expected:** All pure-logic tests pass; every Python source file compiles; every bring-up YAML file parses.
- **Actual:** `53 passed in 0.73s`, exit code 0; `compileall` exit code 0; `yaml OK 8 files`.
- **Evidence:** Inline command output above from the session. Suites covered:
  - `test_localization_core.py` (5 tests): localization health windows, duplicate/out-of-order stamps, stale decay, depth metres→mm.
  - `test_mapper_core.py` (13 tests): free/occupied evidence, range limits, conservative coarsening, correction thresholds/accumulation, grid rigid shift, grid growth.
  - `test_frontier_core.py` (10 tests): open-room goal, closed-room termination, unreachable frontier, score, ray-cast gain (0.48 m²), no corner cutting, shortest paths, blacklist, cleanup thresholds, planning-grid build.
  - `test_mission_core.py` (7 tests): FSM happy path, deadlines, localization pause/recovery/failure, cleanup return, hysteresis.
  - `test_map_io.py` (4 tests): PGM/YAML roundtrip, row flip, PGM comments, invalid input rejection.
  - `test_safety_config.py` (3 tests): Nav2 map/controller/costmap config, twist_mux priorities/remap, collision-monitor chain and zones.
  - `test_metrics.py` (9 tests): reachable mask, coverage, ATE, start-frame transform, map scores, missing-input gates, CLI exit codes.
  - `test_recorder.py` (2 tests): lazy `collisions.csv` creation (absent contact stream must fail the gate), start-frame pose conversion.
- **Not covered by this pass:** Any ROS message/service/action callback, launch file execution, `colcon build`, plugin loading, cuVSLAM API call, Nav2 behaviour, Gazebo sensor/contact bridge, or acceptance run. Those require TEST-0004 on the Ubuntu host.
- **Cause / fix:** none.
- **Next step / retest ID:** Rerun the same pure-logic command on the Ubuntu runtime host as part of TEST-0004.

### TEST-0004 — ROS 2 build, launches, Phase 0, and acceptance

- **Date (UTC):** 2026-12-22
- **Result:** NOT RUN
- **Commit:** 4b91878 (code on branch `build/foundation`)
- **Host:** Ubuntu 24.04 runtime host with ROS 2 Jazzy, Gazebo Harmonic, NVIDIA GPU, cuVSLAM wheel (required; not this authoring host)
- **Plan area / phase:** Tasks 1, 2 (ROS adapter / Phase 0), 3 (mapper node), 4 (runtime Nav2 + safety chain), 6 (mission node), 7 (recorder + pose relay), 8 (acceptance)
- **Retest of:** TEST-0001 (not yet executed)
- **Command / check:** Planned sequence from `docs/plan.md`:
  - `rosdep install --from-paths navsimu_ws/src --ignore-src -r -y`
  - `colcon build --base-paths navsimu_ws/src --symlink-install`
  - `colcon test --base-paths navsimu_ws/src --packages-select navsimu_explorer navsimu_bringup navsimu_eval`; `colcon test-result --verbose`
  - Task 1 contract check (`check_contract.py`) and evaluation-recording contact/pose check
  - Task 2 Phase 0 cuVSLAM tracking + save-map gate (`/navsimu/localization/status`, `tf2_echo map base_link`)
  - Task 4 navigation/safety-chain runtime checks
  - Task 6 capped smoke run (`time_limit_s:=45.0`, `record_eval:=true`)
  - Task 8 `scripts/run_acceptance.py --seeds 11 22 33 --out-root runs`
- **Expected:** Build succeeds; launches start; all runtime gates pass and are logged under new IDs as real outputs arrive.
- **Actual:** Not run. This machine has no ROS 2 Jazzy, Gazebo, cuVSLAM wheel/GPU runtime. Supplied robot/environment/map repositories and the aligned reference map (`navsimu_ws/src/navsimu_eval/reference/warehouse.yaml`) are still missing. ROS nodes, launch files, `sim.launch.py` relay names, `eval_recording.launch.py` Gazebo topics, the provisional `robot.yaml`, and the seed forwarding path are written but runtime-unverified.
- **Evidence:** Inline summary only; no runtime output exists. Four bring-up YAML files parse and launch files compile (TEST-0003), which does not prove ROS launch or plugin correctness.
- **Cause / fix:** Prerequisites missing: Ubuntu runtime host, supplied repositories, cuVSLAM wheel, real reference map. Runtime validation must fix any integration defects found (especially canonical sensor relays, depth encoding, pose/contact evaluation bridges, Nav2 plugin parameters, and seed handling).
- **Next step / retest ID:** On the Ubuntu runtime host, run the build and Phase 0 gate first, then the capped smoke run, then acceptance; append each result under a new ID.

### TEST-0005 — Pure-logic/config suite after bring-up hardening and evaluator corrections

- **Date (UTC):** 2026-12-22
- **Result:** PASS
- **Commit:** a22a954 (bring-up fixes 1ee42c3, explorer fixes f006858, evaluator/reference fixes a22a954; branch `build/foundation`)
- **Host:** Rocky Linux 8.8 (Linux 4.18.0-477.10.1.el8_8.x86_64), Python 3.13.12 (miniconda), numpy 2.5.3, scipy 1.17.1, PyYAML 6.0.3, pytest 9.1.1. **Authoring host only; no ROS 2, Gazebo, cuVSLAM, Nav2, or GPU was executed.**
- **Plan area / phase:** Tasks 1 (static and generator output only), 2 (pure core), 3, 4 (config checks), 5, 6 (pure core), 7 (metrics/recorder/reference), 8 (static)
- **Retest of:** TEST-0003 (supersedes its recorder/collisions expectation and expands coverage; see corrections below)
- **Command / check:**
  - `~/miniconda3/bin/python -m pytest -q`
  - `~/miniconda3/bin/python -m compileall -q navsimu_ws/src scripts`
  - `~/miniconda3/bin/python -c "import yaml, pathlib; files=sorted(pathlib.Path('navsimu_ws/src/navsimu_bringup/config').glob('*.yaml')); [yaml.safe_load(p.read_text(encoding='utf-8')) for p in files]; print('yaml OK', len(files), 'files')"`
  - Pinned Clearpath generators (`generate_description`, `generate_launch`, `generate_param`) executed locally against `config/robot.yaml` with a local `ament_index_python`/`apt` shim to verify the generated description, launch files, and parameter files (no ROS runtime involved).
- **Expected:** All pure-logic/config tests pass; every Python source compiles; all bring-up YAML files parse; pinned generators accept `robot.yaml` and emit root-namespace (`/`) configs with `enable_ekf: false`, platform `twist_mux use_stamped: True`, and diff-drive `enable_odom_tf: False`.
- **Actual:** `63 passed in 1.22s`, exit code 0 (explorer 42, bringup 7, eval 14); `compileall` exit code 0; `yaml OK 8 files`; generators exited 0 and produced root-namespace configs with `enable_ekf: false`, `use_stamped: True`, `enable_odom_tf: False`. Reference warehouse map loads with shape `(1004, 604)`, resolution `0.05`, origin `(-15.1, -25.0)`, spawn cell `(500, 302)` FREE with `1.309 m` clearance, reachable mask `433,669` cells at radius `0.35 m`; a perfect run built from the reference passes all five evaluator gates.
- **Evidence:** Inline output above; local evidence files under `runs/test-evidence/` (`pytest-continuation.txt`, `compileall.txt`, `yaml-parse.txt`; git-ignored). Suites covered:
  - `test_localization_core.py` (7): tracking windows, gaps, duplicates, stale decay, depth metres→mm, new `DepthFrameBuffer` pairing/expiry.
  - `test_mapper_core.py` (13), `test_frontier_core.py` (10), `test_mission_core.py` (8, incl. `note_no_challenger` streak reset), `test_map_io.py` (4).
  - `test_safety_config.py` (5): Nav2 map/costmap/controller config, stamped chain flags, twist_mux priorities/remap, collision-monitor chain and zones, lifecycle manager node list.
  - `test_overlay.py` (2): overlay xacro is valid XML, idempotent, adds 10 Hz/720-beam LiDAR, 100 Hz IMU, and chassis+wheel contact sensors on the configured topics; rejects input without `</robot>`.
  - `test_metrics.py` (12): reachable mask, coverage, ATE, start-frame transform, map scores, missing/truncated inputs, CLI exit codes, real reference-map alignment, perfect run against the real reference, missing reference fails coverage without raising.
  - `test_recorder.py` (2): both CSV files created with headers at startup; start-frame pose conversion.
- **Corrections made in this continuation (none are runtime claims):**
  1. **Collisions gate / recorder:** TEST-0003 passed with lazy `collisions.csv` creation and a header-only file failing the gate. That contradicted plan Task 7 Step 2/6 ("creates the files/headers at startup"; header-only file on a collision-free smoke run must give `collisions` PASS) and made a zero-collision acceptance run impossible. Now the recorder creates both files with headers at startup, a header-only `collisions.csv` counts as zero contacts (PASS), and a missing/malformed file fails the gate.
  2. **Robot config:** `config/robot.yaml` used `system.ros2.namespace: ""`, which `clearpath_config` rejects ("Namespace cannot be empty"); changed to `/` (root namespace). Added `platform.enable_ekf: false` so no platform EKF competes with cuVSLAM for `odom → base_link`.
  3. **Bring-up launch:** `sim.launch.py` previously declared `seed` but did not forward it, included `clearpath_gz`'s spawn (no overlay hook), and relayed `/platform/odom/filtered` (absent once the EKF is disabled). Now it stages `robot.yaml`, runs the same generator chain, inserts `attach_overlay.py` (10 Hz 360° LiDAR, 100 Hz IMU, contact sensors), patches a repo-local world copy with the Contact system plugin, forwards `--seed <seed>`, and bridges canonical topics directly (`/sensors/camera_0/{image,depth_image,camera_info}`, `/navsimu/scan_gz`, `/navsimu/imu_gz`, `/platform/odom`).
  4. **Evaluation ground truth:** pose now comes from the robot's `PosePublisher` topic `/model/robot/pose` (poses carry `child_frame_id` after bridging) instead of `/world/<world>/pose/info`, whose bridged `TFMessage` has empty `child_frame_id` values (entity names are lost by `ros_gz_bridge`).
  5. **Stamped command chain:** pinned `clearpath_common` platform `twist_mux` runs `use_stamped: True`, so `/cmd_vel` expects `geometry_msgs/TwistStamped`. Nav2 controller/behavior servers, our `twist_mux`, `nav2_collision_monitor` (`enable_stamped_cmd_vel: true`) and mission recovery now all use `TwistStamped`; `docs/design.md` §3.3 records the amendment.
  6. **Nav2 config nesting:** `collision_monitor` and `lifecycle_manager_navigation` sections in `nav2_params.yaml` were nested twice (parameters would not apply to the nodes); fixed to single-level `ros__parameters`. Fixed `max_on_planning_time` typo to `max_on_approach_iterations`.
  7. **cuVSLAM adapter:** aligned to pinned cuVSLAM v18 API/source: `save_map(folder)` returns a `MapWriteRequest` (`result(timeout)` gives the real outcome), `Slam.Config(max_map_size=0)` keeps all keyframes, explicit Pinhole distortion, frames `camera_0_color_optical_frame`/`imu_0_link`, 100 Hz IMU frequency, and RGB/depth pairing via `DepthFrameBuffer`.
  8. **Mission node:** recovery uses `TwistStamped`; arrival settle also requires at least two fresh `/map` messages; active goals are kept while their viewpoint remains passable even when no alternative frontier exists (only invalid viewpoints are cancelled/blacklisted); planning waits for `/navigate_to_pose` readiness instead of consuming/blacklisting candidates; `/save_map` waits up to 10 simulated seconds for service + reply; terminal state shuts the node down after 1 s.
  9. **Reference map:** populated `navsimu_ws/src/navsimu_eval/reference/warehouse.{pgm,yaml}` from `clearpath_nav2_demos` (`jazzy`, commit `d54a57fc51eef7755606a0c0761e7a47adea60d4`), unchanged; alignment and clearance verified in `reference/README.md`. Added `navsimu.repos` and `navsimu.lock.repos`.
- **Not covered by this pass:** any ROS message/service/action/TF callback, launch file execution, `colcon build`, plugin loading (including overlay sensor/contact SDF behavior after fixed-joint lumping), cuVSLAM calls, Nav2 behavior, Gazebo bridging, or acceptance run. Those are TEST-0006 on the Ubuntu host.
- **Cause / fix:** none (PASS); corrections listed above were source-verified integration fixes.
- **Next step / retest ID:** TEST-0006.

### TEST-0006 — ROS 2 build, launches, Phase 0, and acceptance (after bring-up hardening)

- **Date (UTC):** 2026-12-22
- **Result:** NOT RUN
- **Commit:** a22a954 (code on branch `build/foundation`)
- **Host:** Ubuntu 24.04 runtime host with ROS 2 Jazzy, Gazebo Harmonic, NVIDIA GPU, cuVSLAM wheel (required; not available on the authoring host)
- **Plan area / phase:** Tasks 1, 2 (ROS adapter / Phase 0), 3 (mapper node), 4 (runtime Nav2 + safety chain), 6 (mission node), 7 (recorder + pose relay), 8 (acceptance)
- **Retest of:** TEST-0001 and TEST-0004 (still not executed)
- **Command / check:** Planned sequence from `docs/plan.md` and `README.md`:
  - `vcs import navsimu_ws/src/external < navsimu.repos`; `rosdep install --from-paths navsimu_ws/src --ignore-src -r -y`; `colcon build --base-paths navsimu_ws/src --symlink-install`
  - `colcon test --base-paths navsimu_ws/src --packages-select navsimu_explorer navsimu_bringup navsimu_eval`; `colcon test-result --verbose`
  - Task 1: `ros2 launch navsimu_bringup sim.launch.py headless:=true seed:=11`; `ros2 run navsimu_bringup check_contract.py`; teleop with `TwistStamped` on `/cmd_vel`; `eval_recording.launch.py` pose/contact check
  - Task 2 Phase 0 gate: `localization.launch.py`, `/navsimu/localization/status`, `tf2_echo map base_link`, teleop loop, `/navsimu/localization/save_map`
  - Task 4 runtime Nav2/safety-chain checks (goal success, recovery priority, collision-monitor stop/timeout, TF publisher check)
  - Task 6 smoke: `full_mission.launch.py headless:=true seed:=11 run_dir:=runs/smoke-1 time_limit_s:=45.0` and with `record_eval:=true`
  - Task 8: `python3 scripts/run_acceptance.py --seeds 11 22 33 --out-root runs`
- **Expected:** Build succeeds; launches start; the overlay-generated LiDAR/IMU/contact sensors and both bridges behave as documented; all runtime gates pass and are logged under new IDs as real outputs arrive.
- **Actual:** Not run. The authoring host has no ROS 2 Jazzy, Gazebo, cuVSLAM wheel, or GPU; no Ubuntu runtime host is attached. Every runtime-sensitive item added in a22a954 (launch wiring, xacro overlay and fixed-joint lumping/contact collision names, patched world plugin, `--seed` forwarding, canonical topic names, stamped chain, cuVSLAM v18 calls with the installed wheel version, Nav2 parameters, reference-map coverage on real runs) is unverified until executed on the Ubuntu host.
- **Evidence:** Inline summary only; no runtime output exists. `runs/test-evidence/` holds authoring-host check output only.
- **Cause / fix:** Prerequisites missing: Ubuntu 24.04 runtime host with GPU, ROS 2 Jazzy/Gazebo/Nav2, cuVSLAM wheel matching pinned commit `29de341bf59c8cfce5d6d02c854f465c1eec20e0` (v18.0.0), and (if it differs from the fallback) the supplied robot/environment repositories. Runtime verification must fix any integration defects found.
- **Next step / retest ID:** On the Ubuntu runtime host, run the build and TEST-0006 sequence starting with the Task 1 contract check, then the Phase 0 gate, then the capped smoke run, then acceptance; append each result under a new ID.

### TEST-0007 — RoboStack/pixi runtime bring-up, sensor contract, contacts and evaluation recording on the login node

- **Date (UTC):** 2026-12-22
- **Result:** PASS (runtime bring-up scope only; Phase 0 / mapper / Nav2 / mission / acceptance still pending)
- **Commit:** e465d36 (working tree content; committed during this session)
- **Host:** `jiit-master` login node, Rocky Linux 8.8 (glibc 2.28), 32 CPUs in this cgroup, no GPU; project-local RoboStack/pixi env (Python 3.12.16, ROS 2 Jazzy, Gazebo Harmonic 8.10, Nav2, pytest 8); software OpenGL on VNC display `:16.0`; `ROS_DOMAIN_ID=42`, `GZ_PARTITION=navsimu`. Not a native Ubuntu 24.04 host (documented deviation).
- **Plan area / phase:** Task 1 (simulation bring-up and sensor contract), Task 2 environment setup, Task 7 evaluation recording setup
- **Retest of:** first executed runtime bring-up (TEST-0006 runtime items begin here)
- **Command / check:**
  - `pixi run build` and `pixi run build-bringup` (colcon build of overlaid `clearpath_generator_gz clearpath_gz clearpath_control clearpath_description clearpath_platform_description clearpath_sensors_description navsimu_explorer navsimu_eval` and `navsimu_bringup`)
  - `pixi run python -m pytest -q`; `pixi run python -m compileall -q navsimu_ws/src scripts env_shims`
  - `runs/run_launch.sh runs/phase0/sim-1.log navsimu_bringup sim.launch.py headless:=true seed:=11` then `source install/setup.bash && python navsimu_ws/src/navsimu_bringup/scripts/check_contract.py`
  - `runs/run_launch.sh runs/bringup/eval_recording-8.log navsimu_bringup eval_recording.launch.py`; `ros2 run navsimu_eval ground_truth_recorder --ros-args -p run_dir:=$PWD/runs/bringup/eval_test7`; `python runs/drive_test.py` (publishes `TwistStamped` on `/cmd_vel` at 0.45 m/s into an obstacle)
  - Inspect `/navsimu/contacts_raw` vs `/navsimu/contacts`, `runs/bringup/eval_test7/{ground_truth.csv,collisions.csv}`
- **Expected:** Clean build; pure suite passes; `sim.launch.py` spawns the robot and activates controllers; contract checker prints 7 PASS lines; ground truth pose is recorded; obstacle contacts reach the recorder while resting wheel-ground contacts are filtered out.
- **Actual:**
  - Builds succeed; `pytest -q`: `65 passed`; `compileall` exit 0.
  - `sim.launch.py` ready in 15 s; `check_contract.py`: `PASS clock`, `PASS rgb: encoding=rgb8`, `PASS depth: encoding=32FC1`, `PASS camera_info: fx=443.5300081599877`, `PASS imu: finite angular velocity/acceleration`, `PASS scan: span=360.0 deg range_max=25.00`, `PASS wheel_odom: present`.
  - TF from the recorded `/tf_static`: `base_link -> camera_0_color_optical_frame` translation `(0.1306, 0.0325, 0.3965)`, `base_link -> imu_0_link` identity, `base_link -> lidar2d_0_laser` `(0, 0, 0.481)` (approx).
  - 10 s wall-sample on the login node: sim time factor `0.26`; wall rates `scan 2.5 Hz`, `imu 27.0 Hz`, `rgb 7.8 Hz`, `depth 7.9 Hz` (≈ 9.6 / 104 / 30 / 30 Hz of simulated time).
  - Contact sensors: raw `/navsimu/contacts_raw` continuously reports wheel-ground contacts (`ground_plane`); `contacts_filter` drops them and `/navsimu/contacts` contains only obstacle contacts. `runs/bringup/eval_test7/collisions.csv` has 5470 rows (`n_contacts=1`, simulated t 49.269–125.145) beginning at the wall impact; `ground_truth.csv` has 3974 rows and ends at `(-0.040524, -1.471001, yaw -1.570794)` (the robot pushed into the obstacle).
  - Drive via `TwistStamped` on `/cmd_vel` works: robot rotated and moved to `(-0.057, -1.471)` / final `(-0.0405, -1.471)` in world coordinates.
- **Evidence:** `runs/phase0/sim-1.log`; `runs/bringup/eval_recording-8.log`; `runs/bringup/eval_test7/{ground_truth.csv,collisions.csv}`; `runs/phase0/bag-1` (70 s wall, 25.9 s simulated, 787 RGB/depth frames, 2598 IMU samples, 259 scans); `runs/rate_probe.py`.
- **Cause / fix:** Corrections made and committed in e465d36: appended `libgz-sim-contact-system.so` after the world's other system plugins and attached contact sensors to the final lumped SDF collision names (base_link chassis/camera/LiDAR + 4 wheels); added eval-only `contacts_filter`; recorder ignores ground-plane pairs; `Buffer(self.get_clock())` fixed to `Buffer(node=self)`; cuVSLAM adapter ported to v17.0.1 API and anchored `map`/`odom` at the `base_link` start pose.
- **Not covered by this pass:** live cuVSLAM adapter on a live simulation, mapper/Nav2/mission nodes, live Phase 0 gate, acceptance. The login host is not powering cuVSLAM (no GPU, glibc 2.28).
- **Next step / retest ID:** TEST-0008 (GPU smoke), TEST-0010 (adapter replay), then live Phase 0 + full mission on the GPU node.

### TEST-0008 — PyCuVSLAM 17.0.1 GPU smoke inside Ubuntu 24.04 rootfs (Bubblewrap) on `jiit-gpu01`

- **Date (UTC):** 2026-12-22
- **Result:** PASS (GPU/cuVSLAM runtime feasibility only; not a mission test)
- **Commit:** e465d36 (wheel/source pin to cuVSLAM v17.0.1, commit `51631ba358ea51262342f9ae649820d639363eb9`)
- **Host:** `jiit-gpu01` via PBS `gpu` queue, jobs 21988/21989 (1 cpu, 1 gpu, 8 GB, 20 min walltime). 8×A100-SXM4-80GB, driver 525.147.05; Ubuntu 24.04.5 base rootfs under `runs/ubuntu2404` with Bubblewrap; project `.pixi` Python 3.12; host `libcuda`/`libnvidia-ptxjitcompiler`/`libnvidia-nvvm` mounted; CUDA 12 `cublas`/`cusolver`/`cusparse`/`nvJitLink` from NVIDIA wheels under `runs/wheels/cuda_site`.
- **Plan area / phase:** Task 2 GPU prerequisite / Phase 0 precursor
- **Retest of:** none
- **Command / check:** PBS job `runs/gpu-run/cuvslam-smoke.pbs` runs `runs/gpu-run/cuvslam_smoke.py` inside bwrap (GPU picked by lowest utilization, `unset CUDA_VISIBLE_DEVICES`, `CUDA_VISIBLE_DEVICES=<idx>`): `import cuvslam`, `warm_up_gpu()`, build `Rig`/`Camera`/`ImuCalibration`, `Tracker(rig, odom_cfg, slam_cfg)` in `Multisensor` mode (`depth_camera_ids=[0]`, `depth_scale_factor=1000.0`, `max_map_size=0`), register 100 Hz IMU samples, track 8 synthetic 640×480 uint8 RGB + uint16 mm depth frames, call `save_map(tmpdir, callback)`.
- **Expected:** Import, GPU warm-up, tracker construction, `track` and `save_map` calls all succeed without exceptions; callback reports a real save.
- **Actual:**
  - First attempt (job 21988) failed in the **test script** with `ValueError: Timestamps are non-monotonic` because the synthetic IMU loop generated decreasing timestamps; no cuVSLAM fault. Fixed the script to emit oldest-first IMU samples.
  - Job 21989: `cuvslam version: ('17.0.1+51631ba', 17, 0, 1)`, `warm_up_gpu OK`, `Tracker init OK`, `track frame 0..7: est=PoseEstimate pose_present=True slam_pose=True` (`tracking frames with pose: 8 / 8`), `save_map finished: True callback: True files: [('data.mdb', 45056)]`, `BWRAP_RC=0`, `SMOKE_DONE`.
  - Warning printed by cuVSLAM: `Your NVIDIA driver supports CUDA 12.0, but cuVSLAM requires at least CUDA 12.6. Please update the driver to the most recent version.` Operations still completed successfully on driver 525.147.05.
  - Probe job 21987 confirmed `torch 2.11.0+cu126 cuda True 8 NVIDIA A100-SXM4-80GB`, userns/bwrap available, `Xvfb: /bin/Xvfb`.
- **Evidence:** `runs/gpu-run/cuvslam-smoke.log`, `runs/gpu-run/cuvslam_smoke.py`; `runs/gpu-probe/out.txt`.
- **Cause / fix:** e465d36 (cuVSLAM pin switched from `main`/v18.0.0 to tag `v17.0.1` because only v17.0.1 had a compatible public wheel; adapter API ported against the wheel's `tracker.py`/`pycuvslam.pyi`).
- **Next step / retest ID:** TEST-0009 / TEST-0010 (recorded-bag replay through the ROS adapter).

### TEST-0009 — cuVSLAM adapter recorded-bag replay attempts 1–2 (FAIL)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** e465d36 (fixes included after diagnosis)
- **Host:** `jiit-gpu01` PBS jobs 21990 (replay-1) and 21992 (replay-2), Ubuntu 24.04 rootfs + bwrap, 1 CPU/1 GPU; sensor bag recorded on the login node (`runs/phase0/bag-1`: 74.6 s wall, sim 22.9–48.9 s, 787 RGB/depth frames, 2598 IMU, 259 scans, robot drove to `(6.625, 5.839, yaw 1.684)` with 0 contacts).
- **Plan area / phase:** Task 2 / Phase 0 adapter integration
- **Retest of:** none
- **Command / check:** `runs/gpu-run/replay-phase0.pbs` -> `runs/gpu-run/replay_phase0.py --bag /tmp/navsimu-bag --out-dir runs/phase0/replay-N --rate 1.0` (bag play + `ros2 run navsimu_explorer cuvslam_adapter -p use_sim_time:=true` in the chroot; monitor subscribes to status/slam_pose/TF/GT and calls `/navsimu/localization/save_map`).
- **Expected:** TRACKING after acquisition, >10 poses, save_map success, non-empty `cuvslam_map/`, `map->base_link` TF finite.
- **Actual (attempt 1, job 21990):** adapter exited at construction: `TypeError: duration must have sec and nanosec, or nanoseconds` from `Buffer(self.get_clock())` (RoboStack `tf2_ros.Buffer.__init__(cache_time=None, node=None)` — a clock was passed as `cache_time`). No poses, no map. Fixed to `Buffer(node=self)` in `cuvslam_adapter.py` and `occupancy_mapper.py`.
- **Actual (attempt 2, job 21992):** adapter alive and answered the service with `cuVSLAM tracker is not initialized; no map to save`; `status_counts={"INITIALIZING":520}`, `n_poses=0`, TF `base_link->camera/imu` visible to the monitor but adapter never initialized. Diagnosis: (a) the one-shot `/tf_static` samples replayed by rosbag2 were published before DDS discovery matched the adapter; (b) a probe job (21993) showed FastDDS best-effort sensor QoS delivered almost no large image frames on the GPU node inside bwrap: `RX_COUNTS {'imu_sensor':1120,'info_sensor':343,'rgb_sensor':2,'depth_sensor':0,'rgb_default':342,'clock_default':3758}` (reliable default subscription got 342/343 RGB frames).
- **Evidence:** `runs/phase0/replay-1/{gpu.log,adapter.log,stats.json}`, `runs/phase0/replay-2/{gpu.log,adapter.log,stats.json}`, `runs/gpu-run/bwrap-probe.log`.
- **Cause / fix:** e465d36: `Buffer(node=self)`; adapter sensor subscriptions changed to explicit RELIABLE QoS (`rgb/depth/info` depth 5, `imu` depth 500); replay harness reads `/tf_static` from the bag and republishes it transient-local after the adapter is up (equivalent to `robot_state_publisher`'s latched topic in a live run); output poses anchored to `base_link` start frame.
- **Next step / retest ID:** TEST-0010.

### TEST-0010 — cuVSLAM adapter recorded-bag replay retest (PASS)

- **Date (UTC):** 2026-12-22
- **Result:** PASS
- **Commit:** e465d36
- **Host:** `jiit-gpu01` PBS job 21994 (`replay-3`; 1 cpu, 1 gpu, 8 GB), Ubuntu 24.04 rootfs + Bubblewrap, GPU 5 (A100-SXM4-80GB), driver 525.147.05, cuVSLAM 17.0.1+51631ba; `ROS_DOMAIN_ID=77`, `ROS_LOCALHOST_ONLY=1`, FastDDS inside chroot.
- **Plan area / phase:** Task 2 adapter / Phase 0 precursor (recorded data, not live Phase 0 gate)
- **Retest of:** TEST-0009
- **Command / check:** `qsub -v RUN_TAG=replay-3 runs/gpu-run/replay-phase0.pbs` running `runs/gpu-run/replay_phase0.py --bag /tmp/navsimu-bag-21994 --out-dir $PWD/runs/phase0/replay-3 --rate 1.0` on `runs/phase0/bag-1`.
- **Expected:** `TRACKING` after acquisition (≥90% samples), >10 poses, pose close to ground truth after base-start anchoring, `map->base_link` TF, save_map success with non-empty `cuvslam_map/`.
- **Actual:**
  - Adapter: `cuVSLAM Multisensor tracker initialized (640x480, RGB-D + IMU, max_map_size=0, cuVSLAM 17.0.1+51631ba)`; status `INITIALIZING -> LOST -> TRACKING`; `fraction_tracking_after_first_tracking = 1.0` (498/498 samples after first TRACKING; 4 LOST samples during acquisition).
  - Poses: 739 `slam_pose` samples. First pose `[23.463, 0.0, 0.0, 0.0, 0.0]` (identity at start, confirming base-link anchoring). Last pose `[48.840, 6.6295, 5.8488, 0.0131, 1.6824]` vs GT final `(6.625, 5.839, yaw 1.684)`.
  - Accuracy vs `/navsimu/ground_truth/pose`: ATE RMSE `0.0099 m` (raw, start-anchored), final XY error `0.0107 m`, max XY error `0.0153 m`, final yaw error `0.0031 rad`.
  - TF: `map->base_link (6.6295, 5.8488, 0.0131)`, `odom->base_link (6.6296, 5.8488, 0.0131)`, `map->odom (0,0,0)`; `base_link->camera_0_color_optical_frame (0.1306, 0.0325, 0.3965)`; `base_link->imu_0_link (0,0,0)`.
  - Save map service: `success: true`, message `saved cuVSLAM map to .../runs/phase0/replay-3/cuvslam_map`; file `cuvslam_map/data.mdb` (8,372,224 bytes). `bag_rc=0`, `REPLAY_OK` (`REPLAY_EXIT=0`).
  - cuVSLAM printed the driver warning (driver reports CUDA 12.0 vs 12.6 requirement) but tracked normally.
- **Evidence:** `runs/phase0/replay-3/{stats.json,gpu.log,adapter.log,bag_play.log,cuvslam_map/data.mdb}`; bag `runs/phase0/bag-1`; harness `runs/gpu-run/replay_phase0.py`; recording driver `runs/phase0/drive_phase0.py`.
- **Cause / fix:** none (PASS); fixes from TEST-0009 validated.
- **Not covered:** live Phase 0 gate (live sim + adapter + teleop loop + status ≥90% + tf2_echo), mapper/Nav2/mission stack, full acceptance. Replay harness uses a transient-local `/tf_static` republish of the bag's recorded static transforms; live sim has `robot_state_publisher` latched `/tf_static`.
- **Next step / retest ID:** live Phase 0 gate and full mission stack in the GPU-node chroot (TEST-0011+).

### TEST-0011 — Live simulation inside the Ubuntu 24.04 chroot on `jiit-gpu01` (rendering and contract attempts; FAIL)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** e465d36 (fixes confirmed working in TEST-0012)
- **Host:** `jiit-gpu01` PBS jobs 21995–21999 (1 cpu, 1 gpu, 8 GB, 20 min), Ubuntu 24.04 rootfs under Bubblewrap, A100-SXM4-80GB (driver 525.147.05); no native Ubuntu host.
- **Plan area / phase:** Task 1 simulation bring-up on the actual GPU runtime host
- **Retest of:** TEST-0007 (login-node bring-up) extended to the GPU-node rootfs used for acceptance
- **Command / check:** `runs/gpu-run/sim-smoke.pbs`: `bwrap ... --bind runs/ubuntu2404 / --dev-bind /dev /dev ... ros2 launch navsimu_bringup sim.launch.py headless:=true seed:=11`, wait for `Configured and activated platform_velocity_controller`, then `check_contract.py`.
- **Expected:** Sim spawns, controllers activate, `check_contract.py` prints 7 PASS lines and exits 0 inside the chroot.
- **Actual:**
  - Job 21995 (no display, no Mesa): cuVSLAM env was not involved; Gazebo `Ogre2RenderEngine` failed `Unable to load Ogre Plugin[RenderSystem_GL3Plus]` → `unable to find OpenGL 3+ Rendering Subsystem` → SIGSEGV when spawning the robot (`exit code 139`), no controller activation. Also FastDDS inside bwrap initially left `gz_ros_control` stuck on `Waiting for data on 'robot_description'`.
  - Job 21996 (FastDDS replaced by CycloneDDS): robot description/controller manager started; with Xvfb `DISPLAY=:99` present OGRE2 failed with `Unable to load Ogre Plugin[RenderSystem_GL3Plus]` (Mesa vendor libraries missing).
  - Job 21997 (Xvfb started): OGRE2 reached `GLXWindow::create` but failed `Invalid parentWindowHandle (wrong server or screen)`; no Mesa DRI driver inside chroot.
  - Job 21998 (Xvfb + Ubuntu Mesa packages extracted into rootfs): OGRE2 loaded but `OpenGL 3.3 is not supported` / `failed to open /dev/dri/card*: Permission denied` (Xvfb GLX + NVIDIA DRM nodes) → SIGSEGV.
  - Job 21999 (no Xvfb/DISPLAY, `--tmpfs /dev/dri`, `LIBGL_ALWAYS_SOFTWARE=1`, Mesa packages, headless EGL): simulation spawned and controllers activated (`READY after 39s`); `check_contract.py` output: `PASS clock: advanced 10.86 s`, `FAIL rgb: encoding=None`, `FAIL depth: encoding=None`, `PASS camera_info`, `PASS imu`, `PASS scan`, `PASS wheel_odom` (sim ran ~0.2× real time). The two FAIL lines were because `check_contract.py` subscribed BEST_EFFORT while best-effort large-image delivery is dropped on the 1-CPU chroot; the local login-host chroot test with RELIABLE subscriptions (`runs/gpu-run/local-chroot-sim-headless/launch.log`, `READY after 12s`, 7/7 PASS) confirmed headless Mesa EGL rendering works once the subscription uses the canonical reliable QoS.
- **Evidence:** `runs/gpu-run/sim-smoke/gpu.log`, `runs/gpu-run/sim-smoke/launch.log` (job 21999), `runs/gpu-run/local-chroot-sim-headless/launch.log`, `runs/gpu-run/local-chroot-sim/launch.log`.
- **Cause / fix:** e465d36 plus uncommitted-at-test-time fixes committed afterwards: install Ubuntu 24.04 Mesa (`runs/tools/install_ubuntu_pkgs.py`); hide `/dev/dri` from the chroot and use OGRE2 headless EGL software rendering with `LIBGL_ALWAYS_SOFTWARE=1`; use `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` with localhost discovery; change `check_contract.py` to RELIABLE subscriptions (matching the canonical bridges). Also added `ExternalShutdownException` handling and mapped scan subscription to reliable QoS.
- **Next step / retest ID:** TEST-0013 (contract + full mission smoke) and TEST-0014 (acceptance).

### TEST-0012 — Live cuVSLAM Phase 0 gate on `jiit-gpu01` (PASS)

- **Date (UTC):** 2026-12-22
- **Result:** PASS
- **Commit:** e465d36 + uncommitted `check_contract.py`/shutdown fixes
- **Host:** `jiit-gpu01` PBS jobs 22001 (`live-gpu-1`) and 22002 (`live-gpu-2`), Ubuntu 24.04 rootfs under Bubblewrap, A100-SXM4-80GB, cuVSLAM 17.0.1+51631ba, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID=83`, `GZ_PARTITION=navsimu_gpu`, headless Mesa EGL; 1 cpu, 1 gpu, 8 GB.
- **Plan area / phase:** Task 2 Phase 0 gate (live sim + cuVSLAM adapter + teleop loop + map save)
- **Retest of:** TEST-0010 (recorded-bag replay) now executed live; TEST-0011 runtime host
- **Command / check:** `qsub -v RUN_TAG=2 runs/gpu-run/phase0-live.pbs` runs `runs/gpu-run/live_phase0.py --out-dir runs/phase0/live-gpu-2` inside `bwrap_exec.sh`: launches `sim.launch.py headless:=true seed:=11` (ready at 154.8 s), then `localization.launch.py map_save_dir:=...`, waits for `/navsimu/localization/status == TRACKING`, drives `/cmd_vel` (`TwistStamped`) forward 3.0 sim s at 0.45 m/s, rotates ~180° at 0.65 rad/s, drives forward 3.0 sim s back, stops; samples status/slam_pose/TF `map->base_link`; calls `/navsimu/localization/save_map`.
- **Expected:** `TRACKING` after acquisition for ≥90% of samples, TF `map->base_link` finite/updating, robot moves out and back (~2.7 m path, ≥1.3 m from start), `save_map` returns `success: true` and non-empty `cuvslam_map/`.
- **Actual (run `live-gpu-2`, job 22002):**
  - Adapter log: `cuVSLAM Multisensor tracker initialized (640x480, RGB-D + IMU, max_map_size=0, cuVSLAM 17.0.1+51631ba)`; `INITIALIZING -> LOST -> TRACKING` in 10.8 s after localization launch. Only 2 INITIALIZING + 5 LOST samples, then `TRACKING` for 251/251 samples after first TRACKING (`fraction_tracking_after_first_tracking = 1.0`).
  - 383 `slam_pose` samples; first pose `[1.221, 0.0, 0.0, 0.0]`, last `[14.223, 0.0234, 0.2046, 2.9908]`; max distance from start `1.326 m`; path length `2.698 m` (out and back); TF `map->base_link` succeeded 383/383 lookups (`last (0.0234, 0.2046, 0.0002)`).
  - `SAVE_MAP {"called": true, "success": true, "message": "saved cuVSLAM map to .../runs/phase0/live-gpu-2/cuvslam_map"}`; `cuvslam_map/data.mdb` (3,088,384 bytes); `PHASE0_LIVE_OK`, `PHASE0_EXIT=0`.
  - Earlier run `live-gpu-1` (job 22001) also tracked (`TRACKING` 253/253 after acquisition, 380 poses, TF 379/380, save_map success, data.mdb 3,096,576 bytes) and executed the same out-and-back loop; it exited 1 only because the harness's success check required final displacement >0.8 m while the robot correctly returned near its start (measured final displacement 0.22 m, start-to-farthest 1.3 m). Harness criterion fixed to check max distance from start ≥0.8 m and path length ≥2.0 m (documentation fix, not a system gate failure).
  - `adapter.log` prints nanobind "leaked function" notices from cuVSLAM at process teardown (`process has finished cleanly`); simulation `parameter_bridge` bridges also abort on SIGINT during teardown after the gate completed.
- **Evidence:** `runs/phase0/live-gpu-2/{stats.json,gpu.log,sim.log,adapter.log,cuvslam_map/data.mdb}`, `runs/phase0/live-gpu-1/{stats.json,gpu.log,cuvslam_map/data.mdb}`, `runs/gpu-run/live_phase0.py`, `runs/gpu-run/phase0-live.pbs`, `runs/gpu-run/bwrap_exec.sh`.
- **Cause / fix:** none (PASS); harness criterion fixed as noted.
- **Not covered:** mapper node, Nav2/safety chain, mission node, full mission smoke and acceptance.
- **Next step / retest ID:** TEST-0013 (full stack smoke on GPU chroot) and TEST-0014 (acceptance).

### TEST-0013 — Task 1 sensor contract retest inside the GPU-node chroot (PASS)

- **Date (UTC):** 2026-12-22
- **Result:** PASS
- **Commit:** 56acdba
- **Host:** `jiit-gpu01` PBS job 22003 (contract phase), 1 cpu/1 gpu/8 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100, headless Mesa EGL software rendering, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID=84`, `GZ_PARTITION=navsimu_gpu_smoke`, `LIBGL_ALWAYS_SOFTWARE=1`, `/dev/dri` hidden.
- **Plan area / phase:** Task 1 (simulation bring-up and sensor contract) on the GPU-node runtime used for cuVSLAM/acceptance
- **Retest of:** TEST-0011
- **Command / check:** `runs/gpu-run/bwrap_exec.sh bash runs/gpu-run/contract_inside.sh` inside PBS job 22003: `ros2 launch navsimu_bringup sim.launch.py headless:=true seed:=11`, wait for platform controller, `python navsimu_ws/src/navsimu_bringup/scripts/check_contract.py` (reliable subscriptions).
- **Expected:** Sim spawns, controllers activate, 7 PASS lines, exit code 0.
- **Actual:** `READY after 42s`; `PASS clock: advanced 0.50 s`, `PASS rgb: encoding=rgb8`, `PASS depth: encoding=32FC1`, `PASS camera_info: fx=443.5300081599877`, `PASS imu: finite angular velocity/acceleration`, `PASS scan: span=360.0 deg range_max=25.00`, `PASS wheel_odom: present`; `CONTRACT_RC=0`, `CONTRACT_INSIDE_DONE rc=0`, `CONTRACT_WRAPPER_RC=0`.
- **Evidence:** `runs/gpu-run/contract-gpu/contract.txt`, `runs/gpu-run/contract-gpu/launch.log`, `runs/gpu-run/smoke-smoke1/gpu.log` (contract phase).
- **Cause / fix:** `check_contract.py` changed from BEST_EFFORT to RELIABLE subscriptions (commit 56acdba); no other change needed.
- **Next step / retest ID:** TEST-0014 (full mission smoke) / TEST-0015 (acceptance).

### TEST-0014 — Full-stack mission smoke attempts on the GPU-node chroot (FAIL; fixed in a6a6802 + uncommitted gate tweak)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (three startup defects found and fixed; smoke run still incomplete when job was cut for the 4-CPU retest)
- **Commit:** a6a6802 (gates and fixes); working tree also contains the simplified gate (no /map wait)
- **Host:** `jiit-gpu01` PBS jobs 22003 (smoke1), 22004 (smoke2), 22005 (smoke3), 22006 (smoke4), Ubuntu 24.04 rootfs + Bubblewrap, A100, 1 cpu / 1 gpu / 8 GB, headless Mesa EGL, CycloneDDS.
- **Plan area / phase:** Task 3 mapper, Task 4 Nav2/safety chain, Task 6 mission smoke (capped 45 s)
- **Retest of:** none (first full-stack attempts)
- **Command / check:** `qsub -v RUN_TAG=smokeN runs/gpu-run/smoke.pbs` -> `scripts/run_acceptance.py --seeds 11 --time-limit-s 45.0 --timeout-s 1500 --out-root runs/gpu-run/smoke-smokeN/run` inside `bwrap_exec.sh`.
- **Expected:** Full mission starts, cuVSLAM TRACKING, mapper publishes /map, Nav2 activates, mission sends a goal accepted by Nav2, robot drives, 45 s cap saves maps + summary, evaluator runs.
- **Actual:**
  - smoke1 (job 22003): contract phase passed 7/7 (TEST-0013), but full mission aborted at startup with `Failed to find a free participant index for domain 84` from CycloneDDS (`MaxAutoParticipantIndex` default too small for the ~30-node full stack) — joy_node respawned in a loop, bridges/create/spawner died, robot not spawned.
  - smoke2 (job 22004, after adding `runs/gpu-run/cyclonedds.xml` with `MaxAutoParticipantIndex=200`): all nodes started, but `controller_server` aborted with `InvalidParameterTypeException: parameter 'height' has invalid type: Wrong parameter type, parameter {height} is of type {integer}, setting it to {double} is not allowed` (Nav2 Jazzy `costmap_2d_ros` declares `width`/`height` as integers; our YAML had `6.0` floats). `planner_server` would hit the same. Fixed `nav2_params.yaml` to `width: 6`, `height: 6` and added a type assertion to `test_safety_config.py`.
  - smoke3 (job 22005): cuVSLAM TRACKING, mapper initialized `1200x1200` grid, mission entered EXPLORE, sent goal `(-2.95,-1.45)` (score 44.24), but Nav2's bt_navigator rejected with `Action server is inactive`; lifecycle_manager was stuck at `Activating controller_server` because local_costmap activation waited for `map->odom->base_link` TF that only appeared when cuVSLAM started tracking ~70 s after launch; mission blacklisted rejected viewpoints in a loop (replan every ~18 s wall at sim factor ~0.055 on 1 CPU). Local experiments (with and without delayed TF) showed lifecycle bringup works when activation does not start before TF, so `navigation.launch.py` now starts `nav2_startup_gate.py` (waits for `/navsimu/localization/status == TRACKING` and `map->base_link` TF, then calls `/lifecycle_manager_navigation/manage_nodes` STARTUP) and `lifecycle_manager_navigation.autostart` is `false`; gate verified locally (managed nodes active in ~1.6 s after conditions).
  - smoke4 (job 22006): gate requested STARTUP at 1797911286.8, `Managed nodes are active`, `cuVSLAM tracker initialized`, `Occupancy grid initialized`, mission state EXPLORE, `Sending goal seq=1 at (-2.95,-1.45)`, `controller_server: Passing new path to controller`, controller bridge forwarding `TwistStamped` — first successful full-stack startup; job was stopped after validation to rerun with 4 CPUs (sim factor at 1 CPU ~0.055 made the 45 s capped run take ~14 min).
- **Evidence:** `runs/gpu-run/smoke-smoke1/run/*/launch.log` (CycloneDDS participant errors), `runs/gpu-run/smoke-smoke2/run/*/launch.log` (height param), `runs/gpu-run/smoke-smoke3/run/*/launch.log` (lifecycle stuck + rejected goals), `runs/gpu-run/smoke-smoke4/run/*/launch.log` (gate + goal accepted/path), local tests `/tmp/nav_local.log`, `/tmp/nav_gate.log`.
- **Cause / fix:** a6a6802 + gate simplification: add `runs/gpu-run/cyclonedds.xml` (`MaxAutoParticipantIndex=200`) via `CYCLONEDDS_URI` in `bwrap_exec.sh`; integer `width`/`height` in `nav2_params.yaml`; Nav2 startup gate + `autostart: false`; gate only requires TRACKING + TF (Nav2 static layer tolerates a map arriving later). `test_nav2` updated.
- **Next step / retest ID:** TEST-0015 (4-CPU smoke run, job 22008).


### TEST-0015 — Capped full mission smoke on 4 CPUs (end-to-end run; FAIL on cuVSLAM map-save timeout)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (`maps_saved` gate failed because the cuVSLAM save callback timed out; termination/coverage expected to fail at the 45 s cap)
- **Commit:** a6a6802 (tested), adapter/save fix in f74fea8
- **Host:** `jiit-gpu01` PBS job 22008 (select 1:ncpus=4:ngpus=1:mem=16gb, walltime 1 h), Ubuntu 24.04 rootfs + Bubblewrap, A100, headless Mesa EGL, CycloneDDS `MaxAutoParticipantIndex=200`, `ROS_DOMAIN_ID=84`.
- **Plan area / phase:** Tasks 3 (mapper), 4 (Nav2/safety chain), 6 (mission node), 7 (eval recording + saving), 8 (evaluator invocation via `scripts/run_acceptance.py` with `--time-limit-s 45`)
- **Retest of:** TEST-0014
- **Command / check:** `qsub -v RUN_TAG=smoke5 runs/gpu-run/smoke.pbs` -> `scripts/run_acceptance.py --seeds 11 --time-limit-s 45.0 --timeout-s 1500 --launch-timeout-s 300 --out-root runs/gpu-run/smoke-smoke5/run` inside `bwrap_exec.sh`.
- **Expected:** Mission starts, cuVSLAM TRACKING, mapper publishes `/map`, gate activates Nav2, goals accepted, robot drives, 45 s cap saves occupancy + cuVSLAM maps + `summary.json`, evaluator runs. Smoke is capped, so `termination` (INCOMPLETE) and `coverage` are expected to fail; save/maps, collisions and localization gates should pass.
- **Actual:**
  - Full stack ran end-to-end on 4 CPUs: sim ready/spawn, cuVSLAM `TRACKING` (no tracking losses), Nav2 startup gate activated all nodes (`Managed nodes are active`, 1797911415), mapper initialized `1200x1200` grid, mission EXPLORE at 1797911436, goal seq=1 `(-2.95,-1.45)` reached and settled (1797911517–1521), goal seq=2 `(1.05,-6.45)` started; controller reported `Failed to make progress` near `(-2.44,-1.60)` and Nav2 behavior recovery restarted; mission deadline fired at 1797911649.
  - `summary.json`: `terminal_state=INCOMPLETE`, `exit_reason=INCOMPLETE`, `sim_duration_s=49.701`, `path_length_m=4.171`, `known_free_area_m2=444.715`, `tracking_losses=0`, `maps_saved={occupancy: true, cuvslam: false, cuvslam_error: "save_map timed out after 10.0s"}`. Occupancy map written (`map.pgm` 1,440,036 bytes, `map.yaml`), `trajectory.csv` written, `ground_truth.csv` 2437 data rows, `collisions.csv` header only (0 collisions).
  - `cuvslam_map/data.mdb` (8,593,408 bytes) was actually written by cuVSLAM, but the adapter's blocking `done.wait(timeout=10.0)` in the single-threaded executor prevented tracking/progress long enough (and 10 s wall was too short under 4-CPU contention) so the service returned `success=false`; adapter logged `Localization status: TRACKING -> LOST` at 1797911659.86 then `LOST -> TRACKING` at 1797911661.38 after the service unblocked.
  - Evaluator `report.json`: `collisions` PASS (0), `localization` PASS (ATE RMSE 0.047727 m ≤ 0.25 m), `coverage` 0.316119 FAIL (expected at 45 s cap), `termination` INCOMPLETE FAIL (expected at cap), `maps_saved` FAIL only because `summary.json` said `cuvslam=false` (the evaluator's own file check saw `cuvslam_map` loadable). Maps: precision 0.112, recall 0.0025/F1 0.0049 (one small explored area).
  - Sim rate with 4 CPUs: ~0.23× real time (vs ~0.055× with 1 CPU); mission ran 49.7 sim s in ~213 s wall.
  - Adapter process died with SIGSEGV (`exit code -11`) only on launch SIGINT teardown after the run had finished/saved; mission node died `-2` after terminal shutdown message; `parameter_bridge`/gz also abort on teardown.
- **Evidence:** `runs/gpu-run/smoke-smoke5/run/acceptance-20261222T034854Z-seed11/{launch.log,summary.json,report.json,map.pgm,map.yaml,trajectory.csv,ground_truth.csv,collisions.csv,cuvslam_map/data.mdb,evaluate.log}`, `runs/gpu-run/smoke-smoke5/gpu.log`.
- **Cause / fix:** f74fea8: adapter service callback moved to its own `MutuallyExclusiveCallbackGroup` with `MultiThreadedExecutor(num_threads=4)` so tracking continues during save; `save_map_timeout_s` raised to 30 s wall in `cuvslam.yaml` and adapter default. Mission node shutdown fix from earlier commit handles ExternalShutdownException.
- **Next step / retest ID:** TEST-0016 (120 s capped smoke to verify save/maps gate + exploration progress/recovery) and TEST-0017 (full acceptance seeds).


### TEST-0016 — Capped 120 s full mission smoke after save_map fix (PASS for smoke scope)

- **Date (UTC):** 2026-12-22
- **Result:** PASS (smoke scope: mission ends at the 120 s cap, saves both maps and summary, evaluator executes; `termination`/`coverage` are intentionally incomplete at the cap and report `INCOMPLETE` / 0.29)
- **Commit:** f74fea8
- **Host:** `jiit-gpu01` PBS job 22010 (4 cpus / 1 gpu / 16 GB, 1 h), Ubuntu 24.04 rootfs + Bubblewrap, A100, headless Mesa EGL, CycloneDDS config; sim factor ≈ 0.27×.
- **Plan area / phase:** Tasks 3, 4, 6 smoke retest; Task 7 save/eval path
- **Retest of:** TEST-0015
- **Command / check:** `qsub -v RUN_TAG=smoke6,TIME_LIMIT=120 runs/gpu-run/smoke.pbs` -> `scripts/run_acceptance.py --seeds 11 --time-limit-s 120 --timeout-s 1500 --out-root runs/gpu-run/smoke-smoke6/run`.
- **Expected:** Mission reaches the simulated cap, writes occupancy map + cuVSLAM map + `summary.json` with `maps_saved.cuvslam=true`, evaluator runs; collisions 0 and localization ATE ≤ 0.25 m.
- **Actual:** Mission started EXPLORE at 1797911815, reached deadline SAVE at 1797912294 and `Run saved: state=INCOMPLETE occupancy=True cuvslam=True` at 1797912302 (8.3 s wall save while tracking kept running on the MultiThreadedExecutor). `summary.json`: `exit_reason=INCOMPLETE`, `sim_duration_s=125.4`, `path_length_m=2.949`, `known_free_area_m2=410.623`, `tracking_losses=0`, `maps_saved={occupancy:true, cuvslam:true}`. `report.json`: `maps_saved` PASS, `collisions` PASS (0), `localization` PASS (ATE RMSE 0.016618 m); `termination` INCOMPLETE FAIL (cap) and `coverage` 0.290175 FAIL (cap). `collisions.csv` header only (0 obstacle contacts); `cuvslam_map/data.mdb` non-empty; `map.pgm`/`map.yaml`, `trajectory.csv`, `ground_truth.csv` present. `evaluate.log` written.
  - Observation: the robot reached the vicinity of goal seq=1 then stayed at `(-2.315, -1.361)` after `collision_monitor` fired `Robot to stop due to invalid source` (TF extrapolation into the future at scan stamps) and `StopZone polygon`; mapper logged `waiting for map -> scan TF at scan stamps`; controller later reported `Failed to make progress`. Root cause addressed in 8d4c063 (TF refresh timer + planner optimization) and retested in TEST-0017.
- **Evidence:** `runs/gpu-run/smoke-smoke6/run/acceptance-20261222T035542Z-seed11/{launch.log,summary.json,report.json,map.pgm,map.yaml,trajectory.csv,ground_truth.csv,collisions.csv,cuvslam_map/data.mdb,evaluate.log}`, `runs/gpu-run/smoke-smoke6/gpu.log`.
- **Cause / fix:** none for save (f74fea8 verified). Follow-up performance/TF fixes in 8d4c063 (frontier planner component filtering, distance-ordered candidate LOS with early stop, gain cache, vectorized-candidate rewrite; cuVSLAM adapter re-stamps latest map→odom→base_link every 0.02 sim s for up to 0.25 s after the last pose so scan-time TF lookups are bracketed).
- **Next step / retest ID:** TEST-0017 (smoke with 8d4c063) then TEST-0018 (acceptance).


### TEST-0017 — 180 s smoke with TF refresh + optimized planner (FAIL: square StopZone corner deadlock)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (robot deadlocked against a mapped obstacle by the all-around square StopZone; TF invalid-source drops and planner stalls gone)
- **Commit:** 8d4c063 (tested), polygon fix in 9370df4
- **Host:** `jiit-gpu01` PBS job 22012 (4 cpus/1 gpu/16 GB, 1 h), Ubuntu 24.04 rootfs + Bubblewrap, A100, headless Mesa EGL, CycloneDDS config.
- **Plan area / phase:** Tasks 3, 4, 6 smoke (180 s cap) after planner optimization and TF refresh
- **Retest of:** TEST-0016
- **Command / check:** `qsub -v RUN_TAG=smoke7,TIME_LIMIT=180 runs/gpu-run/smoke.pbs` -> `run_acceptance.py --seeds 11 --time-limit-s 180`.
- **Expected:** Robot continues exploring across several goals without collision-monitor deadlock; both maps saved; collisions 0; improved coverage at 180 s cap.
- **Actual:**
  - Planner became much faster: EXPLORE at 1797912591.8 → first goal sent at 1797912592.97 (~1.1 s wall), versus ~6–10 s before; Nav2 gate active before mission start; TF refresh removed the `collision_monitor` "extrapolation into future/invalid source" stops (none logged).
  - Goal seq=1 `(-2.95,-1.45)` reached (1797912646) and completed; seq=2 `(-10.95,-0.95)` replaced by seq=3 `(-1.45,-10.95)` (score 36.82 vs 24.80); robot drove to `(-3.667,-3.866)` at sim 48, then at wall 1797912714 `collision_monitor: Robot to stop due to StopZone polygon`; ground truth stayed frozen at that pose for the rest of the observed run (sim 48→55+, ~7 sim s / 25 s wall) with no `Robot to continue normal operation`.
  - Why: StopZone was a square with vertices `(±0.45, ±0.45)` (corner radius 0.636 m) while the planner's reported clearance is radial 0.5 m (`robot_radius 0.35 + safety_margin 0.15`) on a 0.1 m conservative grid. Passing an obstacle diagonally at 0.50–0.63 m keeps the planner happy but places scan points inside the square's corner; collision_monitor then zeros every commanded velocity, including any rotation/recovery, because the all-around polygon still contains the obstacle → permanent deadlock with zero contacts.
  - Mapper still logs occasional `Mapper waiting for map -> scan TF at scan stamps` (skipped scans are required by the no-extrapolation rule; map still grows). Sim factor ≈ 0.27–0.34× on 4 CPUs. Job was stopped once the deadlock was diagnosed; no summary.json in `smoke7`.
- **Evidence:** `runs/gpu-run/smoke-smoke7/run/acceptance-20261222T040903Z-seed11/{launch.log,ground_truth.csv,collisions.csv}`; `runs/gpu-run/smoke-smoke7/gpu.log`; planner benchmark `choose_goal(0,0)` on smoke5 map: 29.39 s → 3.46 s with identical `(2.05, 6.05, gain 30.92, score 29.554)`; test added in `test_safety_config.py` for polygon radii.
- **Cause / fix:** 9370df4: replaced the square stop/slowdown polygons with 32-gons of radius 0.45 m and 0.65 m (same ±0.45/±0.65 axis extents, so `test_nav2` extents still pass: stop span 0.9 m, slowdown span 1.3 m; every vertex radius ≤ 0.4501/0.6501 m). This makes the stop zone consistent with the planner's radial 0.5 m clearance instead of reaching 0.636 m at corners. Planner optimization (exact same result) and TF refresh committed in 8d4c063.
- **Next step / retest ID:** TEST-0018 (180 s smoke with circular polygons, job 22016), then acceptance.


### TEST-0018 — 180 s full mission smoke with circular collision polygons (FAIL: localization drift caused by RGB/depth pairing + render lag)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (`localization` gate ATE RMSE 0.615 m; robot stuck at wall after StopZone stop; maps/save/collisions passed)
- **Commit:** 9370df4 (tested); fixes in f7fed6d
- **Host:** `jiit-gpu01` PBS job 22016 (4 cpus / 1 gpu / 16 GB, 1 h), Ubuntu 24.04 rootfs + Bubblewrap, A100, headless Mesa EGL, CycloneDDS config, camera xacro still 30 Hz at test time.
- **Plan area / phase:** Tasks 3, 4, 6 smoke (180 s cap)
- **Retest of:** TEST-0017
- **Command / check:** `qsub -v RUN_TAG=smoke8,TIME_LIMIT=180 runs/gpu-run/smoke.pbs` -> `run_acceptance.py --seeds 11 --time-limit-s 180`.
- **Expected:** Robot explores across several goals with 0 collisions, both maps saved, localization ATE ≤ 0.25 m; expected INCOMPLETE/partial coverage at cap.
- **Actual:**
  - Mission ran to deadline: `summary.json`: `exit_reason=INCOMPLETE`, `sim_duration_s=186.798`, `path_length_m=9.933`, `known_free_area_m2=658.148`, `tracking_losses=23`, `maps_saved={occupancy:true, cuvslam:true}`. `collisions.csv` header only (0); `report.json`: collisions PASS, maps_saved PASS, coverage 0.4113 FAIL (cap), termination INCOMPLETE FAIL (cap), **localization ATE RMSE 0.615399 FAIL (≤0.25)**.
  - Trajectory error grew with distance: 0.09 m at 6 s, 0.24 m at ~16 s, 0.52 m at 33.6 s, 0.66 m by 40 s (robot stopped at world `(-7.57,-4.86)`; estimate `(-7.10,-5.33)`).
  - Robot stopped at wall: `collision_monitor` logged `Robot to stop due to StopZone polygon` at 1797913058 and never cleared; ground truth stayed at `(-7.574,-4.863, yaw 2.884)` for the remaining ~145 s simulated. Reference map has an obstacle 0.351 m from that pose; the drifted map thought clearance was ≥0.5 m. Localization status flapped `TRACKING -> LOST -> TRACKING` 23 times (e.g., wall 1797913081/3090/3107/3124/3133, each LOST for 0.2–0.5 s wall) while the robot was stuck; mapper/controller also logged skipped/dropped scans due to TF timestamp mismatches.
  - Two `invalid source` collision-monitor stops remained (1797913008, 1797913041) from instantaneous scan-stamp vs TF lag, though much fewer than before.
- **Evidence:** `runs/gpu-run/smoke-smoke8/run/acceptance-20261222T041359Z-seed11/{launch.log,summary.json,report.json,trajectory.csv,ground_truth.csv,collisions.csv,map.pgm,map.yaml,cuvslam_map/data.mdb,evaluate.log}`, `runs/gpu-run/smoke-smoke8/gpu.log`.
- **Cause / diagnosis:**
  1. **RGB/depth pairing drift:** the adapter's `DepthFrameBuffer.take_match(0.05 s)` accepted a depth frame up to 50 ms away (more than one 30 Hz frame). Under CPU load the separate RGB and depth bridges lag differently, so many RGB frames paired with an adjacent (0.033 s off) depth frame; with motion this misaligns RGB-D and causes steady cuVSLAM scale/orientation drift (6–7 % of path length). Replay from a bag had exact-order frames and ATE 0.0099 m.
  2. **Render/CPU contention:** 30 Hz 640×480 RGB-D software rendering with the heavyweight planner and Nav2 on 4 CPUs delayed sensor timestamps relative to `/clock`, producing localization flapping and dropped scan TF lookups.
  3. **Clearance margin:** the planner's 0.50 m minimum clearance is measured from 0.1 m conservative-grid cell centres (up to 0.05 m optimistic vs obstacle surfaces), leaving almost no margin against the 0.45 m stop zone once DWB/localization error is added.
- **Fix (f7fed6d):**
  - Adapter now buffers pending RGB frames and only tracks a pair with matching depth stamp (`depth_sync_tolerance_s: 0.01` sim s: exact sensor stamp pairs, rejects adjacent 33 ms frame); RGB and depth can arrive in either order, and unmatched pending RGB frames are dropped after 8 frames / when older than the latest depth stamp.
  - Camera overlay lowers the generated `<xacro:intel_realsense update_rate>` from 30 Hz to 15 Hz (`overlay.camera.update_rate_hz: 15.0` in bringup.yaml; still within the 15–30 Hz contract), halving software-render CPU load; `test_overlay.py` verifies the rewrite.
  - Planner `safety_margin_m` tuned 0.15 → 0.25 (`min_clearance_m` 0.50 → 0.60) in `navsimu.yaml`; Nav2 inflation radius 0.65 → 0.85 m (both costmaps) and DWB `BaseObstacle.scale` 0.02 → 0.10 to keep the controller further from obstacles.
- **Next step / retest ID:** TEST-0019 (smoke with f7fed6d, job 22032), then acceptance.



### TEST-0019 — 180 s smoke with 15 Hz camera + symmetric RGB/depth pairing (FAIL: save timeout, ATE 0.325 m, wall deadlock)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** f7fed6d
- **Host:** `jiit-gpu01` PBS job 22032, 4 cpus / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100, headless Mesa EGL, 15 Hz camera overlay.
- **Plan area / phase:** Tasks 3, 4, 6 capped full mission smoke (180 s cap)
- **Retest of:** TEST-0018
- **Command / check:** `qsub -v RUN_TAG=smoke9,TIME_LIMIT=180 runs/gpu-run/smoke.pbs` -> `run_acceptance.py --seeds 11 --time-limit-s 180`.
- **Expected:** No collisions, both maps saved with `cuvslam: true`, localization ATE <= 0.25 m, continued frontier progress to the 180 s cap.
- **Actual:**
  - `summary.json`: `exit_reason=INCOMPLETE`, `sim_duration_s=190.101`, `path_length_m=23.772`, `tracking_losses=0`, `maps_saved={occupancy:true, cuvslam:false, cuvslam_error:"save_map timed out"}`, `blacklisted_viewpoints=[[5.05,10.05],[-1.45,16.05]]`.
  - `report.json`: collisions PASS (0), maps_saved gate PASS on files (`cuvslam_map/data.mdb` 27,340,800 B written), coverage FAIL 0.510108 (cap), termination FAIL INCOMPLETE (cap), **localization FAIL ATE 0.324866 m (<= 0.25)**.
  - Mission log: `Entering SAVE` at wall 1797914313.36, `Run saved` at 1797914341.6 (28.3 s wall, exceeding mission's 10 sim-s save wait); goal seq2 `(5.05,10.05)` and replacement seq4 `(-1.45,16.05)` failed `viewpoint became invalid`; goal seq5 `(1.55,12.05)` never reached — robot stuck near GT `(1.65,7.49)` from sim ~109 s while the goal lay beyond the wall row at y~8.02 (nearest obstacle 0.532 m from stuck pose).
  - Trajectory error grew steadily to ~0.32 m (`dx=-0.12, dy=-0.35` at end) with tightly matched yaw (~0.03 rad), i.e. small accumulated scale/drift, not a jump.
- **Evidence:** `runs/gpu-run/smoke-smoke9/run/acceptance-20261222T042841Z-seed11/{launch.log,summary.json,report.json,trajectory.csv,ground_truth.csv,map.pgm,map.yaml,cuvslam_map/data.mdb,evaluate.log}`, `runs/gpu-run/smoke-smoke9/gpu.log`.
- **Cause / diagnosis:**
  1. Mission `save_map_timeout_s: 10.0` (sim) expired while the adapter's async `save_map` callback took ~28 s wall for a 27 MB DB (adapter timeout was 30 s wall). Fixed in c6c8759: mission 10 -> 180 sim s, adapter 30 -> 120 s wall, confirmed in TEST-0020/TEST-0022 (`cuvslam: true`).
  2. Localization drift with 15 Hz camera was attributed to render/CPU lag and RGB/depth ordering; c6c8759 restored 30 Hz and 68eb8ad fixed pending-RGB pairing. The actual dominant live error was later isolated in TEST-0022.
  3. Stuck-at-wall goal: map/localization drift let the planner see a gap where the wall was; revisit after localization is fixed.
- **Next step / retest ID:** TEST-0020 (30 Hz + save timeout fix), then pairing diagnostics.

### TEST-0020 — 180 s smoke with 30 Hz camera restored and longer save timeouts (FAIL: ATE 1.448 m, 11 tracking losses)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** c6c8759
- **Host:** `jiit-gpu01` PBS job 22048, 4 cpus / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100, 30 Hz camera.
- **Plan area / phase:** Tasks 2, 3, 4, 6 capped full mission smoke (180 s cap)
- **Retest of:** TEST-0019
- **Command / check:** `qsub -v RUN_TAG=smoke10,TIME_LIMIT=180 runs/gpu-run/smoke.pbs` -> `run_acceptance.py --seeds 11 --time-limit-s 180`.
- **Expected:** Save map service returns success (`cuvslam: true`), localization stays TRACKING with ATE <= 0.25 m.
- **Actual:**
  - `summary.json`: `exit_reason=INCOMPLETE`, `sim_duration_s=198.399`, `path_length_m=26.244`, `tracking_losses=11`, `maps_saved={occupancy:true, cuvslam:true, occupancy_error:null, cuvslam_error:null}`.
  - `report.json`: maps_saved PASS, collisions PASS (0), coverage FAIL 0.503335 (cap), termination FAIL INCOMPLETE (cap), **localization FAIL ATE 1.448127 m**; `occupied_iou=0.0012`.
  - `Entering SAVE` 1797915126.17 -> `Run saved` 1797915187.51 (61.3 s wall; cuVSLAM save reply eventually succeeded with 180 sim s / 120 s wall timeouts).
  - 11 `TRACKING -> LOST` episodes in `PAUSE_RECOVERY`; goal seq5 `(-9.95,7.55)` failed status 6 and was blacklisted; `collision_monitor` logged slowdown/failed TF lookups.
- **Evidence:** `runs/gpu-run/smoke-smoke10/run/acceptance-20261222T044049Z-seed11/{launch.log,summary.json,report.json,trajectory.csv,ground_truth.csv}`, `runs/gpu-run/smoke-smoke10/gpu.log`.
- **Cause / diagnosis:** The save-map timeout fix is confirmed (`cuvslam: true`). Accuracy degraded because the 30 Hz live stream exposed the pending-RGB matching bug: in `_drain_pending` an RGB frame was discarded whenever its stamp was older than the newest buffered depth stamp, before trying `take_frame.match`, so a large fraction of RGB frames were dropped / paired poorly. Added input counters in 2fe8f10 to measure it (TEST-0021).
- **Next step / retest ID:** TEST-0021 diagnostics, fix in 68eb8ad, retest TEST-0022.

### TEST-0021 — Adapter input diagnostics run (FAIL: 240/540 RGB frames dropped by pairing logic; run aborted after diagnosis)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (diagnostic run, aborted with `qdel 22069`; no full-run summary)
- **Commit:** 2fe8f10
- **Host:** `jiit-gpu01` PBS job 22069, 4 cpus / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Task 2 cuVSLAM adapter input diagnostics (90 s cap smoke)
- **Retest of:** TEST-0020 diagnosis
- **Command / check:** `qsub -v RUN_TAG=smoke11,TIME_LIMIT=90 runs/gpu-run/smoke.pbs`; inspected first 300-pair diagnostic line, then `qdel 22069`.
- **Expected:** `rgb_drop` near zero (at most a few frames) and IMU samples delivered between camera frames.
- **Actual:** `cuVSLAM input: pairs=300 rgb_rx=540 depth_rx=538 rgb_drop=240 depth_drop=0 imu_rx=1762 imu_sent=1668 imu_late=73 track_none=0 max_img_gap=0.396s max_imu_gap=0.021s`. 44% of received RGB frames were dropped by the pairing loop. No summary/report was produced because the diagnostic job was killed after confirming the bug.
- **Evidence:** `runs/gpu-run/smoke-smoke11/run/acceptance-20261222T045526Z-seed11/launch.log`, `runs/gpu-run/smoke-smoke11/gpu.log`.
- **Cause / diagnosis:** `_drain_pending` checked `stamp_s < self._last_depth_stamp_s - tol` and dropped the RGB entry before calling `take_match`; when RGB arrived a few frames ahead of depth, the buffered matching depth frame was ignored. Fixed in 68eb8ad by always trying `take_match` first and only dropping when the depth stream has moved past the RGB stamp and no match exists in the buffer.
- **Next step / retest ID:** TEST-0022.

### TEST-0022 — 60 s smoke after RGB/depth pairing fix (FAIL: ATE 0.786 m from uninitialized async SLAM origin; save maps now PASS)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** 68eb8ad
- **Host:** `jiit-gpu01` PBS job 22070, 4 cpus / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100, 30 Hz camera.
- **Plan area / phase:** Tasks 2, 3, 4, 6 capped full mission smoke (60 s cap)
- **Retest of:** TEST-0020 / TEST-0021
- **Command / check:** `qsub -v RUN_TAG=smoke12,TIME_LIMIT=60 runs/gpu-run/smoke.pbs` -> `run_acceptance.py --seeds 11 --time-limit-s 60`.
- **Expected:** Pairing drops eliminated, zero tracking losses, save reply success, and localization ATE <= 0.25 m.
- **Actual:**
  - `report.json`: **maps_saved PASS** (`{cuvslam:true, occupancy:true}`), **collisions PASS (0)**, coverage FAIL 0.480297 (60 s cap), termination FAIL INCOMPLETE (cap), **localization FAIL ATE 0.785729 m**.
  - `summary.json`: `exit_reason=INCOMPLETE`, `sim_duration_s=65.301`, `path_length_m=17.242`, `tracking_losses=0`, `maps_saved={occupancy:true, cuvslam:true}`, blacklisted `[-7.95,8.05]`.
  - Adapter counters: `pairs=1800 rgb_rx=1809 depth_rx=1834 rgb_drop=9 depth_drop=0 imu_rx=6037 imu_sent=5497 imu_late=73 track_none=0 max_img_gap=0.294s max_imu_gap=0.090s`. `Entering SAVE` 1797915798.24 -> `Run saved` 1797915816.90 (18.7 s wall, cuVSLAM reply success).
  - Trajectory analysis: the estimate was exactly `(0,0,0)` from t_sim 4.62 to 7.13 while ground truth moved 0.477 m (yaw -0.048 rad); subsequent velocity matched GT (per-3s displacement ratios ~0.97-1.01) with a constant ~0.47 m offset plus ~3.46 deg yaw offset. Similarity fit (scale 0.997, rotation 3.457 deg, translation -0.449/-0.046 m) leaves post-fit RMSE 0.072 m over the 17 m path.
- **Evidence:** `runs/gpu-run/smoke-smoke12/run/acceptance-20261222T045822Z-seed11/{launch.log,summary.json,report.json,trajectory.csv,ground_truth.csv,map.pgm,map.yaml,cuvslam_map/data.mdb,evaluate.log}`, `runs/gpu-run/smoke-smoke12/gpu.log`.
- **Cause / diagnosis:**
  1. The RGB/depth pairing fix worked (9 dropped of 1809, no tracking losses) and map save now succeeds in the mission (`cuvslam: true`).
  2. Root cause of the ATE error: PyCuVSLAM v17 `Tracker.track()` returns `slam_pose = Slam.GetPose()`, and `AsyncSlam::GetSlamPose()` returns the exact identity while its background thread has not yet processed the first keyframe. The first keyframe then defines the SLAM world origin at the robot's current pose; because the mission started driving ~1.3 s after tracker init, the first keyframe was processed only after the robot had moved 0.477 m and yawed 0.048 rad. Those initial 1.1 s were absent from `slam_pose` (though cuVSLAM odometry tracked the motion), shifting/rotating the whole map frame.
  3. Fix 1a970af: new `SlamOriginAligner` in `localization_core.py`. Until the raw SLAM pose first becomes non-identity, the adapter publishes the cuVSLAM odometry pose (same tracker, tracker-start base frame); on the first non-identity SLAM pose it latches the rigid transform aligning it with odometry and applies that fixed transform to all later SLAM poses (preserving SLAM corrections/loop closures). Unit tests added (67 pure-logic tests pass).
- **Next step / retest ID:** TEST-0023 (180 s smoke with 1a970af).


### TEST-0023 — 180 s smoke after async SLAM origin aligner (FAIL: lost first 0.5 m from IMU-drop tracker reset; Nav2 corner-hug deadlock)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** 1a970af
- **Host:** `jiit-gpu01` PBS job 22092, 4 cpus / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Tasks 2, 3, 4, 6 capped full mission smoke (180 s cap)
- **Retest of:** TEST-0022
- **Command / check:** `qsub -v RUN_TAG=smoke13,TIME_LIMIT=180 runs/gpu-run/smoke.pbs` -> `run_acceptance.py --seeds 11 --time-limit-s 180`.
- **Expected:** Zero-loss localization with ATE <= 0.25 m from the SLAM-origin aligner; continue exploration across goals with collision-free navigation.
- **Actual:**
  - `report.json`: maps_saved PASS (`cuvslam:true, occupancy:true`), collisions PASS (0), coverage FAIL 0.357598, termination FAIL INCOMPLETE (cap), **localization FAIL ATE 0.443115 m**.
  - `summary.json`: `sim_duration_s=183.501`, `path_length_m=5.139`, `tracking_losses=0`, blacklisted `[-10.95,-2.95]`.
  - `Entering SAVE` 1797917072.92 -> `Run saved` 1797917088.36 (15.4 s wall, save reply success).
  - Trajectory analysis: estimate stayed exactly `(0,0,0)` until t_sim 6.64 while GT moved 0.512 m and yawed -0.05 rad; then tracked relative motion with constant 0.44 m offset (similarity fit scale 0.968, rotation 0.81 deg, post-fit RMSE 0.036 m). Aligner log shows it latched with offset `(+0.000,-0.000,-0.000)`, i.e. cuVSLAM odometry itself returned identity during the first 1.2 s of motion.
  - Adapter counters at 300 pairs: `imu_rx=978 imu_sent=885 imu_late=60 max_imu_gap=0.609s` (in smoke12 the same counter was `imu_late=65 max_imu_gap=0.090s`). The 60 dropped IMU samples equal the ~0.6 s gap: IMU callbacks were starved while long image callbacks processed frames, then dropped by `stamp < last_image_stamp_ns`. cuVSLAM Multisensor tracking reset and restarted at the current pose, losing the first 0.5 m/0.05 rad.
  - Nav2 corner deadlock: goal seq2 `(-10.95,-2.95)` path led around the end of a shelf; robot drove to GT `(2.24,-1.80)`, which is only ~0.41 m from the reference occupied cell at `(1.83,-1.82)` (inside collision-monitor SlowdownZone 0.65, just inside/at StopZone 0.45). `controller_server` repeatedly aborted `Failed to make progress` and `behavior_server` ran one spin, with the robot barely moving. Nav2's global costmap had `robot_radius: 0.35` (inscribed 0.35) so SMAC allowed paths much closer to obstacles than the mission planner's 0.60 m clearance. After goal timeout (120 sim s), mission could not plan because `_plan_inputs` rejects a robot cell with clearance < 0.60 m, so it stayed in EXPLORE until the 180 s cap (coverage only 0.358).
- **Evidence:** `runs/gpu-run/smoke-smoke13/run/acceptance-20261222T051004Z-seed11/{launch.log,summary.json,report.json,trajectory.csv,ground_truth.csv,map.pgm,map.yaml,cuvslam_map/data.mdb,evaluate.log}`, `runs/gpu-run/smoke-smoke13/gpu.log`.
- **Cause / fix (0f81854):**
  1. Adapter image callbacks no longer process frames inline. RGB/depth/IMU callbacks only buffer; a 50 Hz timer processes pending RGB-D pairs only after an IMU sample at/after the frame stamp has been received (with a 1 s wall fallback timeout), and `_flush_imu` feeds all IMU samples `<= image_stamp`. This keeps IMU delivery ordered and complete; `imu_late` drops from callback reordering are eliminated, and image QoS depth was raised 5 -> 10 with larger RGB/depth buffers. Diagnostic run TEST-0024 confirmed the aligner fix works when odometry tracks (`ATE 0.074 m`), isolating this smoke's loss to the dropped-IMU tracker reset.
  2. Nav2 global costmap `robot_radius` 0.35 -> 0.50 m (SmacPlanner2D treats the inscribed radius as lethal, matching the mission clearance much more closely); local costmap `robot_radius` 0.35 -> 0.40 m. TF refresh window 0.25 -> 0.40 s (still below the 0.5 s loss threshold). Adapter `save_map_timeout_s` 120 -> 600 s wall.
  3. Mission `choose_goal` gained `nearest_start_max_m`: if the robot is transiently inside the 0.60 m planning clearance, it plans from the nearest passable cell within 1.5 m instead of stalling exploration forever. Unit test added (68 pure-logic tests pass).
- **Next step / retest ID:** TEST-0025 (120 s smoke with 0f81854).

### TEST-0024 — 22 s diagnostic smoke with probe instrumentation (FAIL on short-run gates; localization ATE 0.074 m PASS)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (artificial 22 s cap: termination INCOMPLETE, coverage 0.326; localization/cols/save passed)
- **Commit:** 1a970af (diagnostic probe script under `runs/gpu-run/` is untracked)
- **Host:** `jiit-gpu01` PBS job 22095, 4 cpus / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Task 2/6 diagnostic smoke with RGB/pose/cmd probe (`runs/gpu-run/smoke_diag.pbs`, `diag_probe.py`)
- **Retest of:** Diagnostic for TEST-0022/TEST-0023
- **Command / check:** `qsub -v RUN_TAG=diag1 runs/gpu-run/smoke_diag.pbs` -> `run_acceptance.py --seeds 11 --time-limit-s 22` plus background probe subscribed reliably to RGB, GT pose, `slam_pose`, `vo_pose`, status, `/cmd_vel_mux`, `/cmd_vel`.
- **Expected:** Capture RGB frame timing/content, GT vs localization during a normal start; diagnose missing initial motion.
- **Actual:**
  - `report.json`: maps_saved PASS, collisions PASS (0), terminal INCOMPLETE (cap 22 s), coverage FAIL 0.32633 (cap), **localization PASS ATE RMSE 0.07414 m**.
  - Mission progressed through multiple goals; `summary.json` tracking losses 4 (probe added CPU/network load: adapter max_img_gap 0.441 s, status flapped LOST/TRACKING 4 times).
  - Probe: 788 RGB frames at 30 Hz sim time (stamps 1.704-27.7 s), RGB frame-to-frame content changed continuously while robot rotated in place (yaw 0 -> -1.4 rad during sim 3.4-5.3) and then drove; IMU `max_imu_gap=0.021s, imu_late=0`. Localization tracked rotation (with ~0.08 rad early yaw lag) and translation; after the initial rotation the map-frame pose matched GT at 0.07 m RMSE.
  - This run's first goal required an in-place turn before driving; tracking initialized successfully and the SLAM-origin aligner latched at an early pose where odom/SLAM agreed, so no initial offset was lost. Contrast with TEST-0023 where the robot drove straight immediately and had 60 late-dropped IMU samples.
- **Evidence:** `runs/gpu-run/smoke-diag1/run/acceptance-20261222T052632Z-seed11/{launch.log,summary.json,report.json,trajectory.csv,ground_truth.csv,map.pgm,map.yaml,evaluate.log}`, `runs/gpu-run/smoke-diag1/probe/{frames.csv,rgb_small.npz,probe.log}`, `runs/gpu-run/smoke-diag1/gpu.log`.
- **Cause / diagnosis:** Confirms cuVSLAM/SLAM aligner can produce 0.074 m ATE in the full live stack; TEST-0023's failure correlated with 60 late IMU samples/max_imu_gap 0.609 s, driving the callback/ordering fix in 0f81854.
- **Next step / retest ID:** TEST-0025 (0f81854, no probe, 120 s cap).


### TEST-0025 — 120 s smoke after IMU-ordered tracking, wider Nav2 clearance and mission start fallback (FAIL: ~0.10 rad constant yaw bias; goal replacement race)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** 0f81854 (mission replacement-race fix committed during analysis as 2489000)
- **Host:** `jiit-gpu01` PBS job 22099, 3 cpus / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Tasks 2, 3, 4, 6 capped full mission smoke (120 s cap)
- **Retest of:** TEST-0023
- **Command / check:** `qsub -v RUN_TAG=smoke14,TIME_LIMIT=120 runs/gpu-run/smoke.pbs` (script temporarily `ncpus=3` because the node had 3 free CPUs) -> `run_acceptance.py --seeds 11 --time-limit-s 120`.
- **Expected:** No IMU drops/resets, ATE <= 0.25 m, collision-free navigation past shelf corners, and multiple goals explored.
- **Actual:**
  - Adapter input stats clean: `pairs=600 rgb_rx=601 depth_rx=601 rgb_drop=0 depth_drop=0 imu_rx=1997 imu_sent=1989 imu_late=0 imu_wait_timeouts=0 track_none=0 max_img_gap=0.147s max_imu_gap=0.012s`; `tracking_losses=0`.
  - `report.json`: maps_saved PASS (`cuvslam:true, occupancy:true`, `Run saved` 30.6 s wall after `Entering SAVE`), collisions PASS (0), coverage FAIL 0.405028, termination FAIL INCOMPLETE (cap), **localization FAIL ATE 1.013189 m**.
  - `summary.json`: `sim_duration_s=126.6`, `path_length_m=17.925`, blacklisted `[[-1.95,-13.45],[-13.45,-8.95],[-15.95,12.55],[-12.95,12.55]]`.
  - Trajectory analysis: estimate tracked position increments accurately but had a constant yaw bias `dyaw` ~ `+0.09..+0.11 rad` (5-6 deg) from the first in-place rotation onward. At t_sim 5.61 GT yaw -0.036 vs est 0.000; by t=6.4 GT -0.654 vs est -0.545 (`dyaw +0.109`); error stayed ~0.09-0.10 rad for the rest of the run. Position error is this yaw bias rotated about the start origin (0.12 m at 1.5 m, 0.73 m at ~7 m, 1.24 m at ~14 m); similarity fit scale 0.992, rotation 4.73 deg, post-fit RMSE 0.017 m. Raw map occupied IoU remains 0.0013 because the whole map is rotated ~5 deg.
  - Navigation: global `robot_radius: 0.50` removed the wall-corner crawl; robot drove ~18 m exploring across goals at non-degenerate speed with 0 collisions. However goal replacements (`Switching goal` -> `Replacement goal`) immediately ended with status 6 (`aborted`) 3x because mission cancelled the old goal and sent the new goal in the same tick (`bt_navigator` cancel/send race), blacklisting those viewpoints; fixed in 2489000 by waiting for the old goal result before sending the replacement.
- **Evidence:** `runs/gpu-run/smoke-smoke14/run/acceptance-20261222T053506Z-seed11/{launch.log,summary.json,report.json,trajectory.csv,ground_truth.csv,map.pgm,map.yaml,cuvslam_map/data.mdb,evaluate.log}`, `runs/gpu-run/smoke-smoke14/gpu.log`.
- **Cause / diagnosis:** The IMU/frame ordering fix removed the missing first 0.5 m of TEST-0023, but a ~5.5 deg constant heading offset remains from the initial rotate-in-place segment (both `slam_pose` and `vo_pose` identical; `rf_from_imu` and live IMU orientation still under investigation). A focused sim+adapter+teleop rotate-in-place test with probe instrumentation is running as TEST-0026 to compare live IMU/RGB/published pose against ground truth and check when cuVSLAM reports `get_last_gravity()` (IMU gravity initialization needs >=20 keyframes and >=2 s; stationary frames normally do not create keyframes until 60 s).
- **Next step / retest ID:** TEST-0026 (minimal rotate-first live test), then full smoke after fix.


### TEST-0026 — Minimal live sim + cuVSLAM + teleop diagnostic (PASS for diagnostic scope: ATE 0.0074 m; IMU gravity init never completed)

- **Date (UTC):** 2026-12-22
- **Result:** PASS (diagnostic scope only, not an acceptance/Phase 0 acceptance pass; 7.5 s drive profile, no Nav2/mapper/mission)
- **Commit:** 0c1f2ce (adapter with gravity log; untracked `runs/gpu-run/rotate_live.py`, `diag_probe.py`)
- **Host:** `jiit-gpu01` PBS job 22104, 2 cpus / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Task 2 localization diagnostic (isolate live cuVSLAM vs full stack)
- **Retest of:** TEST-0025 diagnosis (untracked minimal reproducer)
- **Command / check:** `qsub -v RUN_TAG=rot1 runs/gpu-run/rotate_test.pbs` -> bwrap `bash runs/gpu-run/run_rotate_with_probe.sh` -> `diag_probe.py` (RGB/IMU/GT/slam/vo/cmd) + `rotate_live.py` (sim.launch + eval_recording.launch + localization.launch; wait TRACKING; wait 1.0 sim s; rotate +0.8 rad/s for 2.5 sim s; drive +0.45 m/s for 3 sim s; stop 1 sim s; save_map service).
- **Expected:** Diagnostic data on live IMU/camera/pose; if live cuVSLAM is accurate with a clean stream, ATE should be well below 0.25 m.
- **Actual:**
  - `SAVE_MAP {"success": true, "message": "saved cuVSLAM map ..."}`, `ROTATE_STATS`: `ate_rmse_m=0.0074`, max xy error 0.0107 m, `yaw_rmse_rad=0.00102`, `yaw_end_rad=-0.0016`, 262 poses.
  - Probe: 342 RGB frames at exactly 30 Hz sim time (max stamp gap 0.033 s), 1129 IMU samples at 100 Hz (max gap 0.012 s). GT yaw integral vs live gyro-z integral: RMS difference 0.00043 rad, confirming the live IMU feed is correctly oriented/timed relative to GT.
  - No `cuVSLAM IMU gravity initialized` log appeared: with automatic keyframe selection the run had <20 keyframes / no gravity initialization, so cuVSLAM used visual-only PnP (`solve_visual`) and was accurate.
  - Conclusion: live sim+camera+IMU+adapter can deliver 0.007 m ATE; the ~0.10 rad heading bias in full-stack runs is consistent with cuVSLAM's IMU gravity/bias initialization (`gravity_estimation_callback`, which runs once after >=20 keyframes & >=2 s and snaps keyframe poses) firing while the robot is already rotating/moving.
- **Evidence:** `runs/gpu-run/rotate-rot1/{adapter.log,sim.log,eval.log,stats.json}`, `runs/gpu-run/rotate-rot1/probe/{frames.csv,rgb_small.npz}`, `runs/gpu-run/rotate-rot1.gpu.log`.
- **Cause / fix (1a2f2f9):** Adapter now sets per-frame `Tracker.Internals.kf_override_frame_selection=True` until `get_last_gravity()` succeeds, and keeps `/navsimu/localization/status` at `INITIALIZING` until then, so cuVSLAM gathers >=20 keyframes over >=2 s while the robot is stationary and completes gravity/bias initialization before TRACKING lets the mission/Nav2 move.
- **Next step / retest ID:** TEST-0027 (minimal rotate test with 1a2f2f9, clockwise rotation -0.8 rad/s), then full-stack smoke.


### TEST-0027 — Minimal live rotate-first test with forced startup keyframes / gravity gating (PASS diagnostic: ATE 0.0195 m, yaw error 0.006 rad)

- **Date (UTC):** 2026-12-22
- **Result:** PASS (diagnostic scope only: 7.5 s drive profile without Nav2/mapper; not an acceptance pass)
- **Commit:** 1a2f2f9
- **Host:** `jiit-gpu01` PBS job 22107, 2 cpus / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Task 2 localization diagnostic; retest of TEST-0026/TEST-0025 root-cause hypothesis
- **Retest of:** TEST-0026
- **Command / check:** `qsub -v RUN_TAG=rot2 runs/gpu-run/rotate_test.pbs` -> same `rotate_live.py` profile as TEST-0026 with `ROT_W=-0.8` (clockwise, like mission startup turns): wait TRACKING, wait 1.0 sim s, rotate -0.8 rad/s x 2.5 sim s, forward +0.45 m/s x 3 sim s, stop 1 sim s, call save_map.
- **Expected:** cuVSLAM IMU gravity initializes while the robot is stationary (before TRACKING/start), CW rotation has no ~0.1 rad heading bias, ATE remains well below 0.25 m.
- **Actual:**
  - Adapter log: `cuVSLAM IMU gravity initialized after 63 pairs: g=(-0.000, +9.810, +0.000)` then `SLAM pose initialized; aligned its origin ... offset (0,0,0)` then `Localization status: INITIALIZING -> TRACKING` (2.1 sim s of forced keyframes while stationary; test waited until TRACKING at sim 4.75).
  - `ROTATE_STATS`: `ate_rmse_m=0.0195`, `yaw_rmse_rad=0.0058`, `yaw_mean_rad=0.0041`, `yaw_end_rad=0.0067`; `SAVE_MAP success=true`; 321 poses. (TEST-0026 without gravity init at rest had ATE 0.0074 m with accurate CCW rotation; the failing full-stack/test mission runs rotated clockwise and exhibited +0.10 rad bias.)
  - Adapter input: `pairs=300 rgb_rx=301 depth_rx=300 rgb_drop=1 depth_drop=0 imu_rx=1002 imu_sent=997 imu_late=0 max_imu_gap=0.012s`.
- **Evidence:** `runs/gpu-run/rotate-rot2/{adapter.log,sim.log,eval.log,stats.json}`, `runs/gpu-run/rotate-rot2/probe/{frames.csv,rgb_small.npz}`, `runs/gpu-run/rotate-rot2.gpu.log`.
- **Cause / fix:** Confirms the prior ~0.10 rad bias came from cuVSLAM IMU gravity/bias initialization running while the robot was already rotating/moving and snapping keyframe poses; forcing startup keyframes until gravity succeeds while stationary removes it (yaw error 0.006 rad over 2 rad CW rotation + 3 s drive, 0.02 m ATE).
- **Next step / retest ID:** TEST-0028 (full-stack 120 s smoke with 1a2f2f9 + 2489000, 2 cpus).


### TEST-0028 — 120 s full-stack smoke with startup gravity gating (FAIL: SLAM pose bursts from forced startup keyframes fed into SLAM; ATE 3.05 m)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** 1a2f2f9 (gravity gating; includes 2489000 replacement sequencing)
- **Host:** `jiit-gpu01` PBS job 22109, 2 cpus / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Tasks 2, 3, 4, 6 capped full mission smoke (120 s cap)
- **Retest of:** TEST-0025 / TEST-0027
- **Command / check:** `qsub -v RUN_TAG=smoke15,TIME_LIMIT=120 runs/gpu-run/smoke.pbs` (script temporarily `ncpus=2`) -> `run_acceptance.py --seeds 11 --time-limit-s 120`.
- **Expected:** Gravity initialized at rest before motion; accurate full-stack localization over multiple goals; collision-free exploration.
- **Actual:**
  - Input stream clean: final diag `pairs=3900 rgb_rx=3901 depth_rx=3901 rgb_drop=0 depth_drop=0 imu_rx=12881 imu_sent=12871 imu_late=0 imu_wait_timeouts=0 track_none=0 max_img_gap=0.075s max_imu_gap=0.012s`; `tracking_losses=0`.
  - Startup log order: `cuVSLAM Multisensor tracker initialized`, then `cuVSLAM SLAM pose initialized ... offset (0,0,0)` at 1797919681.77, **before** `cuVSLAM IMU gravity initialized after 63 pairs: g=(-0.002, +9.810, -0.005)` at 1797919689.60, then `INITIALIZING -> TRACKING` and mission start.
  - `report.json`: maps_saved PASS (both; save 41.5 s wall), collisions PASS (0), coverage FAIL 0.492991, terminal INCOMPLETE (120 s cap), **localization FAIL ATE 3.050 m**.
  - Trajectory: accurate until t_sim ~30 s (err <= 0.046 m, yaw error <= 0.002 rad, including goal1 and the start of goal2). Then **discrete pose bursts**: at t=30.1-30.6 est velocity spikes to 1.2-2.6 m/s (true max 0.5 m/s) and the pose gains ~1.0 m offset; at t=38.7-39.0 spikes up to 8.4 m/s add ~1.6 m; at t=47.0-47.2 spikes up to 8.7 m/s add another ~1.0 m; final offset 3.67 m and yaw bias +0.16 rad. Robot physically stuck at GT `(2.06,-0.785)` from sim ~57 s while its estimated pose was `(5.52,0.44)`; mission replaced goal seq4→seq5 correctly after old cancel (`Switching goal` -> old cancel -> `Replacement goal seq=5`), no status-6 race; then no motion.
  - The 63 forced startup keyframes were fed through `Tracker.track(...)` into **both** odometry and SLAM; the SLAM aligner also latched *before* gravity init (opposite order to TEST-0027), so gravity-init keyframe snaps / SLAM pose-graph updates could inject offsets. Input frames/IMU are clean, so the spikes are pose-output events (odometry/SLAM split needs verification with a long minimal drive).
- **Evidence:** `runs/gpu-run/smoke-smoke15/run/acceptance-20261222T060651Z-seed11/{launch.log,summary.json,report.json,trajectory.csv,ground_truth.csv,map.pgm,map.yaml,cuvslam_map/data.mdb,evaluate.log}`, `runs/gpu-run/smoke-smoke15/gpu.log`.
- **Cause / fix (9af7638):** Adapter now drives `vslam.Odometry` and `vslam.Slam` separately (the same composition as PyCuVSLAM's Python `Tracker` wrapper): forced startup keyframes are passed only to `Odometry`; `Slam.track()` is not called until gravity is ready, so startup keyframes never enter the SLAM pose graph/tail. `SlamOriginAligner` is only updated after gravity init (odometry fallback before that), so any gravity-init snap cannot be baked into a premature SLAM origin offset.
- **Next step / retest ID:** TEST-0029 (minimal long straight-drive diagnostic with 9af7638 comparing `slam_pose` vs `vo_pose` and ATE), then full-stack smoke.


### TEST-0029 — Smoke attempt with split Odometry/Slam adapter (FAIL: cuvslam package namespace)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** 9af7638
- **Host:** `jiit-gpu01` PBS job 22117, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Tasks 2, 3, 4, 6 smoke attempt (90 s cap; aborted after init error)
- **Retest of:** TEST-0028 fix
- **Command / check:** `qsub -v RUN_TAG=smoke16,TIME_LIMIT=90 runs/gpu-run/smoke.pbs` (script temporarily `ncpus=1`)
- **Expected:** Split cuVSLAM Odometry/Slam adapter starts, initializes gravity at rest, and runs the mission.
- **Actual:** Adapter ready but `cuVSLAM tracker initialization failed: module 'cuvslam' has no attribute 'Odometry'`; robot never tracked/moved; job killed after confirming. (A prior minimal 1-cpu rotate attempt `runs/gpu-run/rotate-rot4`, job 22115, was aborted while the adapter waited >2 min for static TF under 1-cpu CPU starvation and is not counted separately.)
- **Evidence:** `runs/gpu-run/smoke-smoke16/run/acceptance-20261222T063417Z-seed11/launch.log`, `runs/gpu-run/smoke-smoke16/gpu.log`.
- **Cause / fix (c5005f2):** The wheel's top-level `cuvslam` exposes `Tracker` plus calibration/pose types only; `Odometry` and `Slam` are in `cuvslam.core` (`pycuvslam`). Adapter now constructs `vslam.core.Odometry` and `vslam.core.Slam` (same objects `Tracker.__init__` uses).
- **Next step / retest ID:** TEST-0030 (smoke17, 90 s cap, 1 cpu).


### TEST-0030 — 90 s full-stack smoke with split Odometry/Slam + gravity-at-rest gating (FAIL overall at cap: localization PASS 0.0285 m; DWB stalls at shelf corner)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (short-run gates: INCOMPLETE and coverage 0.396 at 90 s cap; **localization PASS**, maps both saved, 0 collisions)
- **Commit:** c5005f2 (split `vslam.core.Odometry`/`Slam`, gravity at rest before SLAM starts, aligner gated; includes 2489000)
- **Host:** `jiit-gpu01` PBS job 22118, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100 (1-cpu due to node saturation).
- **Plan area / phase:** Tasks 2, 3, 4, 6 full mission smoke (90 s cap)
- **Retest of:** TEST-0028 / TEST-0029
- **Command / check:** `qsub -v RUN_TAG=smoke17,TIME_LIMIT=90 runs/gpu-run/smoke.pbs` (script temporarily ncpus=1, walltime 2 h, timeout 6000)
- **Expected:** Localization stays accurate past the TEST-0028 divergence times (~30-60 s); exploration continues across multiple goals; DWB navigates around shelf corners.
- **Actual:**
  - Startup order correct: `odometry+SLAM initialized` 1797921634.02 -> `IMU gravity initialized after 63 pairs: g=(-0.000,+9.810,+0.000)` 1797921650.50 -> `INITIALIZING -> TRACKING` 1797921650.52 -> `SLAM pose initialized ... offset (0,0,0)` 1797921650.90. Input clean: pairs 2100+, rgb_drop=0, depth_drop=0, imu_late=0, imu_wait_timeouts=0, track_none=0, max_imu_gap=0.012 s.
  - `report.json`: **localization PASS ATE RMSE 0.028533 m** (max 0.079 m; yaw RMSE 0.0083 rad, yaw error <=0.019 rad; no pose bursts; path length 10.271 m); maps_saved PASS (`occupancy:true, cuvslam:true`, save 30.2 s wall), collisions PASS (0), termination FAIL INCOMPLETE (cap), coverage FAIL 0.396127 (cap).
  - `summary.json`: `tracking_losses=0`, `blacklisted_viewpoints=[]`, `sim_duration_s=92.4`, `known_free_area_m2=649.98`.
  - Navigation: reached goal seq1 `(-2.95,-1.45)` at wall 1797921934.8; switched seq2->seq3 `(-14.45,-5.95)` cleanly at 1797922063.85/1797922063.91 after cancel (no status-6 race). Then robot physically stopped at GT `(-7.15,-3.57)` from t_sim ~40 to ~73, facing yaw ~-2.28..-2.43 toward the NE corner of a wall enclosure (nearest reference obstacle `(-7.82,-3.97)` 0.787 m ahead). `controller_server` logged `Failed to make progress` at 1797922446.68 and 1797922778.31; no collision-monitor stop/slowdown. The robot later crept ~0.3 m while yaw oscillated. Localization estimate matched GT within 2-5 cm throughout the stall, so this is a DWB/local-costmap issue, not localization.
  - Diagnosis: local costmap used `robot_radius: 0.40`, `inflation_radius: 0.85`, `cost_scaling_factor: 3.0` (inflated cost up to ~78 at 0.8 m) and `BaseObstacle.scale: 0.10`; DWB balances path/goal progress against the inflated-cost gradient and stalls before tightening around corners, even though global path clearance is 0.50 m.
- **Evidence:** `runs/gpu-run/smoke-smoke17/run/acceptance-20261222T063806Z-seed11/{launch.log,summary.json,report.json,trajectory.csv,ground_truth.csv,map.pgm,map.yaml,cuvslam_map/data.mdb,evaluate.log}`, `runs/gpu-run/smoke-smoke17/gpu.log`.
- **Cause / fix (782fd37):** Local costmap `robot_radius` 0.40 -> 0.45 m (matches the 0.45 m collision-monitor StopZone; DWB BaseObstacle rejects center cells within inscribed radius), local `inflation_radius` 0.85 -> 0.65 m (matches SlowdownZone; removes wide high-cost halo), `BaseObstacle.scale` 0.10 -> 0.02 (stock DWB weight). Global costmap `robot_radius: 0.50` unchanged.
- **Next step / retest ID:** TEST-0031 (smoke18, job 22120, 1 cpu, 90 s cap); acceptance job 22121 (`runs/acceptance-accept1`) queued for 4 CPUs.


### TEST-0031 — 90 s full-stack smoke with tuned DWB local costs and odometry jump diagnostics (FAIL: 44 VO jump frames, ATE 0.244 m; robot stalls at wall row)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (localization ATE 0.243987 m technically under 0.25 but with 44 odometry jump frames; termination/coverage at cap; robot stalled near wall row)
- **Commit:** 782fd37 (+ b7d83b6 diagnostics)
- **Host:** `jiit-gpu01` PBS job 22120, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Tasks 2, 3, 4, 6 full mission smoke (90 s cap)
- **Retest of:** TEST-0030
- **Command / check:** `qsub -v RUN_TAG=smoke18,TIME_LIMIT=90 runs/gpu-run/smoke.pbs` (script ncpus=1, walltime 2 h, timeout 6000)
- **Expected:** DWB follows global paths past shelf corners; localization remains accurate without VO jumps.
- **Actual:**
  - Startup clean: gravity after 63 pairs `g=(-0.000,+9.810,+0.000)`, TRACKING before SLAM origin latch; input clean throughout (rgb_drop=0, depth_drop=0, imu_late=0, imu_wait_timeouts=0, track_none=0, max_img_gap=0.213 s startup only, max_imu_gap=0.012 s).
  - `report.json`: maps_saved PASS (both; save 56.0 s wall for 95 s mission), collisions PASS (0), termination FAIL INCOMPLETE (cap), coverage FAIL 0.465549 (cap), localization gate PASS at **ATE 0.243987 m** but with clear instability (map occupied IoU 0.0011).
  - Adapter diagnostics: `pairs=900 max_vo_speed=0.82 vo_jumps=0`; between t_sim 32.5-34.0 and pairs 900-1200 the odometry itself jumped (`vo_speed` 1.6-5.18 m/s, `vo_jumps=44`; `map_speed==vo_speed` and map==vo coordinates, so the glitches are in cuVSLAM Odometry, not SLAM). Examples: t=32.54 GT `(0.52,1.55)` est `(0.27,1.62)` err 0.26 m; t=33.20 GT `(0.74,1.76)` est `(0.35,2.42)` err 0.76 m; t=33.53 back near GT `(0.85,1.88)`; t=33.86 err 0.30 m. 44 jump frames over ~1.5 s left ~0.3 m error (t=54 est `(1.74,7.74)` vs GT `(1.58,7.52)`).
  - DWB/local-cost changes fixed the earlier near-corner stall reaching goal seq1 and driving toward goal seq2, then the corrupted map/localization caused goal seq3 `(1.55,9.05)` behind the reference wall row y~8.0 to be selected; robot stalled at GT `(1.58,7.52)` ~0.50 m from obstacle, collision_monitor alternating slowdown/continue, no collisions; goal2/4/5 blacklisted (behind wall/unknown in reference).
- **Evidence:** `runs/gpu-run/smoke-smoke18/run/acceptance-20261222T070520Z-seed11/{launch.log,summary.json,report.json,trajectory.csv,ground_truth.csv,map.pgm,map.yaml,cuvslam_map/data.mdb,evaluate.log}`, `runs/gpu-run/smoke-smoke18/gpu.log`.
- **Cause / diagnosis:** cuVSLAM Multisensor Odometry itself produces intermittent bursts/jumps during straight driving ~32 s after tracker start, despite clean RGB-D/IMU input and despite SLAM being kept separate. The 63 dense forced startup keyframes sent into Odometry during gravity initialization seeded the odometry map/SBA with 60 duplicate stationary keyframes; `sba_service_` runs inertial/regular SBA over recent keyframes and can perturb landmarks/keyframe states. Fix 7f66793: force only the minimum 20 keyframes at startup plus one sparse keyframe at pair>=63 (then sparse retries every 5 frames only if gravity init has not succeeded), avoiding the dense static cluster/SBA backlog while still completing gravity init at rest.
- **Next step / retest ID:** TEST-0032 (minimal live rotate-then-drive test with 7f66793; 1 cpu).


### TEST-0032 — Minimal live rotate-forward test with sparse startup keyframes (FAIL: ATE 0.1535 m, VO glitches persist)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** 7f66793
- **Host:** `jiit-gpu01` PBS job 22126, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Task 2 minimal localizer diagnostic (sim + cuVSLAM adapter + teleop, no Nav2)
- **Retest of:** TEST-0031 hypothesis (dense 63-keyframe startup cluster caused SBA/VO glitches)
- **Command / check:** `qsub -v RUN_TAG=rot5,FWD_S=14.0,ROT_W=0.8 -o runs/gpu-run/rotate-rot5.stdout runs/gpu-run/rotate_gpu.pbs` (default `ROT_S=1.0`), running `runs/gpu-run/rotate_live.py`. Sim rotates 1 s at +0.8 rad/s, drives forward 14 s at 0.45 m/s, stops 1 s, then calls `/navsimu/localization/save_map`.
- **Expected:** Sparse 20+1 startup keyframes complete IMU gravity init at rest; no odometry jump frames; ATE well below 0.25 m; map saved.
- **Actual:** Gravity init completed at rest after 65 pairs with `g=(-0.000,+9.810,+0.000)`; tracking remained `TRACKING`; input clean (`rgb_drop=0, depth_drop=0, imu_rx=1994, imu_sent=1990, imu_late=0, max_img_gap=0.165 s, max_imu_gap=0.012 s`). Odometry still jumped: `vo_jumps=20, map_jumps=20, max_vo_speed=5.51 m/s` with first jumps at t_sim 8.55/8.58 during straight forward motion, `vo==map` (odometry, not SLAM); `ROTATE_STATS ate_rmse_m=0.1535`, `yaw_rmse_rad=0.0135`, `phase_ok=true`, `save_map.success=true` (`cuvslam_map` saved). Exit code 0 (`ROT_EXIT=0`).
- **Evidence:** `runs/gpu-run/rotate-rot5/{gpu.log,adapter.log,stats.json,cuvslam_map/data.mdb}`.
- **Cause / fix:** Sparse startup keyframes did not remove the inertial odometry instability; the same cuVSLAM Multisensor IMU-fusion glitch occurs with clean IMU input and no hardware issue.
- **Next step / retest ID:** TEST-0033 (synchronous SBA diagnostic).


### TEST-0033 — Minimal live rotate-forward with synchronous SBA (FAIL: ATE 0.6235 m)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** eef3fc2
- **Host:** `jiit-gpu01` PBS job 22131, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Task 2 minimal localizer diagnostic
- **Retest of:** TEST-0032 (test async_sba=false to rule out async SBA thread races)
- **Command / check:** `qsub -v RUN_TAG=rot6,FWD_S=10.0,ROT_W=0.8 -o runs/gpu-run/rotate-rot6.stdout runs/gpu-run/rotate_gpu.pbs` with `async_sba: false` in `cuvslam.yaml`.
- **Expected:** Synchronous SBA eliminates odometry glitches.
- **Actual:** Gravity init after 65 pairs at rest `g=(-0.000,+9.810,+0.000)`; clean input (`rgb_drop=0, depth_drop=0, imu_rx=1015, imu_sent=1010, imu_late=0, max_img_gap=0.264 s, max_imu_gap=0.012 s`). Odometry jumps began at t_sim 10.99 (`vo_speed` 1.20-3.47 m/s, `vo==map`), `vo_jumps=25, map_jumps=25, max_vo_speed=2.52 m/s` over pairs=300; `ROTATE_STATS ate_rmse_m=0.6235`, `yaw_rmse_rad=0.0381`, `phase_ok=true`, `save_map.success=true`; exit 0.
- **Evidence:** `runs/gpu-run/rotate-rot6/{gpu.log,adapter.log,stats.json,cuvslam_map/data.mdb}`.
- **Cause / fix:** Sync SBA does not fix the instability (and rotates worse); async thread is not the sole cause.
- **Next step / retest ID:** TEST-0034 (visual-only negative control) and TEST-0035 (verbose IMU diagnostics).


### TEST-0034 — Minimal live rotate-forward visual-only baseline (PASS diagnostic: ATE 0.0165 m, 0 jumps)

- **Date (UTC):** 2026-12-22
- **Result:** PASS (diagnostic negative control only; does not satisfy the RGB-D + IMU requirement)
- **Commit:** 28f5d52
- **Host:** `jiit-gpu01` PBS job 22135, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Task 2 minimal localizer diagnostic (isolate whether glitches require IMU fusion)
- **Retest of:** TEST-0032/0033 (isolate IMU contribution)
- **Command / check:** `qsub -v RUN_TAG=rot7,FWD_S=10.0,ROT_W=0.8 -o runs/gpu-run/rotate-rot7.stdout runs/gpu-run/rotate_gpu.pbs` with `use_imu: false` (`OdometryMode.Multisensor` with one RGB-D camera and no IMU in the rig; IMU samples not registered).
- **Expected:** If the visual/depth pipeline is sound, tracking is accurate with zero jumps.
- **Actual:** Tracking `TRACKING`; `imu_sent=0`; clean RGB-D (`rgb_drop=0, depth_drop=0, pairs=300, max_img_gap=0.264 s`); `vo_jumps=0, map_jumps=0, max_vo_speed=0.71 m/s`; `ROTATE_STATS ate_rmse_m=0.0165`, `yaw_rmse_rad=0.002`, `phase_ok=true`, `save_map.success=true`; exit 0.
- **Evidence:** `runs/gpu-run/rotate-rot7/{gpu.log,adapter.log,stats.json,cuvslam_map/data.mdb}`.
- **Cause / fix:** Confirms RGB-D visual odometry itself is accurate over the same trajectory; the instability is introduced specifically by the IMU-enabled Multisensor path (inertial factor / inertial SBA / gravity state).
- **Next step / retest ID:** TEST-0035 (IMU enabled with verbose diagnostics), then TEST-0037 (raw IMU logging).


### TEST-0035 — Minimal live rotate-forward with IMU and verbose cuVSLAM (FAIL: ATE 0.1561 m)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** 2ef1c40
- **Host:** `jiit-gpu01` PBS job 22138, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Task 2 minimal localizer diagnostic with verbose cuVSLAM
- **Retest of:** TEST-0032/0033 with `use_imu=true`, `cuvslam_verbosity=3`
- **Command / check:** `qsub -v RUN_TAG=rot8,FWD_S=10.0,ROT_W=0.8 -o runs/gpu-run/rotate-rot8.stdout runs/gpu-run/rotate_gpu.pbs`.
- **Expected:** Verbose logs expose IMU warnings; tracking stays clean.
- **Actual:** Gravity init after 65 pairs `g=(-0.000,+9.810,+0.000)`; `rgb_drop=1, depth_drop=0, imu_rx=1001, imu_sent=996, imu_late=0, max_img_gap=0.033 s, max_imu_gap=0.012 s`; jumps from t=9.24 (`vo_speed` 1.28 m/s) and burst at t=11.12 (`vo_speed` 3.47 m/s, `vo_jumps=9, map_jumps=9` over pairs=300, `max_vo_speed=3.47 m/s`); `ROTATE_STATS ate_rmse_m=0.1561`, `yaw_rmse_rad=0.0146`, `phase_ok=true`, `save_map.success=true`; exit 0. cuVSLAM did not emit any IMU warnings; TraceMessage lines were not visible (only warnings).
- **Evidence:** `runs/gpu-run/rotate-rot8/{gpu.log,adapter.log,stats.json,cuvslam_map/data.mdb}`.
- **Cause / fix:** No input warnings; instability is numerical in the IMU-enabled path.
- **Next step / retest ID:** TEST-0036/0037 (add rig_from_imu logging and raw IMU/GT timeline).


### TEST-0036 — Minimal live rotate-forward with IMU, verbose and rig_from_imu log (FAIL: ATE 0.2873 m)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** 7d422d9
- **Host:** `jiit-gpu01` PBS job 22139, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Task 2 minimal localizer diagnostic (rig_from_imu calibration check)
- **Retest of:** TEST-0035
- **Command / check:** `qsub -v RUN_TAG=rot9,FWD_S=7.0,ROT_W=0.8 -o runs/gpu-run/rotate-rot9.stdout runs/gpu-run/rotate_gpu.pbs`.
- **Expected:** Check logged `rig_from_imu` translation against TF `base_link->camera`/`base_link->imu`; stable IMU fusion.
- **Actual:** Logged `cuVSLAM rig_from_imu translation=(+0.032, +0.396, -0.131)` (matches TF: base->camera `(0.1306,0.0325,0.3965)`, base->imu identity, computed IMU origin in camera optical frame `(+0.0325,+0.3965,-0.1306)`). Gravity init after 65 pairs `g=(-0.000,+9.810,+0.000)`. Clean input (`rgb_drop=0, depth_drop=0, imu_rx=996, imu_sent=991, imu_late=0, max_img_gap=0.099 s, max_imu_gap=0.012 s`). Jumps started at t=12.67 (after forward stop phase began) `vo_speed=1.20..2.19 m/s`, `vo_jumps=0` at pairs=300 but later jumps; `ROTATE_STATS ate_rmse_m=0.2873`, `yaw_rmse_rad=0.0075`, `phase_ok=true`, `save_map.success=true`; exit 0. Note: the lever-arm-zero toggle was edited in the working tree while this job was already running and did not affect the running adapter (log shows nonzero lever arm); no zero-lever-arm test actually ran here.
- **Evidence:** `runs/gpu-run/rotate-rot9/{gpu.log,adapter.log,stats.json,cuvslam_map/data.mdb}`.
- **Cause / fix:** Extrinsics correct; jumps persist unchanged with correct lever arm, so extrinsics are not the cause.
- **Next step / retest ID:** TEST-0037 (raw IMU/GT/pose logging).


### TEST-0037 — Minimal live rotate-forward with raw IMU/GT logging (FAIL: catastrophic divergence, ATE 133.2 m)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** 7d422d9 + working-tree `imu_lever_arm` toggle (default true) (uncommitted at start; later committed as part of 9b0624f)
- **Host:** `jiit-gpu01` PBS job 22140, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Task 2 minimal localizer diagnostic with full quaternion/IMU/GT CSV logging
- **Retest of:** TEST-0036 (add raw sensor streams to locate onset)
- **Command / check:** `qsub -v RUN_TAG=rot10,FWD_S=10.0,ROT_S=1.0,ROT_W=0.8 -o runs/gpu-run/rotate-rot10.stdout runs/gpu-run/rotate_gpu.pbs`; `rotate_live.py` extended to save `slam.csv`, `vo.csv`, `gt.csv`, `imu.csv`.
- **Expected:** Raw IMU/GT/pose data shows whether glitches originate in sensor stream; no divergence.
- **Actual:** Raw streams clean: camera frames 33.0 ms median/max after start (pairs=600 `rgb_drop=0, depth_drop=0, imu_rx=1987, imu_sent=1983, imu_late=0, max_img_gap=0.099 s, max_imu_gap=0.012 s`); IMU 2697 samples with dt 6-12 ms (median 9 ms), gyro z integrates to 0.79990 rad vs GT yaw delta 0.79995 rad over 4-6 s, corr(gz, GT yaw rate)=0.99993 at zero lag; accel z=9.80 at rest, x only spikes (±4.9 m/s²) during step accelerate/decelerate; IMU stationary rows `[0,0,9.8]` and gyro `[0,0,0]` during straight driving. Tracking tracked GT within 0.02 m through t=9.6, then odometry began drifting slowly at t≈10.0 (`err 0.075 m`), jumped at t=10.13 (`vo_speed=1.22 m/s`; first `pose jump` warning) and developed runaway: pose `(26.9,102.7)` by t=14.8, `(95.2,145.2)` at pairs=600, `last_slam=(268.8,167.1)` vs GT `(3.11,3.20)`; `vo==map` throughout; `vo_jumps=324` by pairs=600, `max_vo_speed=70.86 m/s`; IMU remained `[0,0,9.8]` / gyro 0 while robot was stationary after t≈15.5. `ROTATE_STATS ate_rmse_m=133.192`, `save_map` call timed out (`success=null` after 120 s wall timeout in harness), exit 0. IMU-only preview at t=10.0-10.25 confirms no sensor discontinuity before onset.
- **Evidence:** `runs/gpu-run/rotate-rot10/{gpu.log,adapter.log,stats.json,slam.csv,vo.csv,gt.csv,imu.csv}`.
- **Cause / diagnosis:** IMU fusion in cuVSLAM Multisensor diverges in the pose/inertial state while raw sensors are clean and time-aligned; the raw IMU has no noise and a 9.80 m/s² gravity magnitude (cuVSLAM assumes 9.81). Not caused by extrinsic calibration, camera pairing, IMU gaps, or time offset. Divergence begins during steady straight forward motion (no IMU event).
- **Next step / retest ID:** Diagnose keyframe/SBA state around onset; TEST-0038 attempted rerun with state logging, blocked by node saturation; offline clean-bag replay tests (TEST-0039/0040+).


### TEST-0038 — Minimal live rotate-forward rerun with state/keyframe diagnostics (BLOCKED: sim boot timed out)

- **Date (UTC):** 2026-12-22
- **Result:** BLOCKED
- **Commit:** 9b0624f
- **Host:** `jiit-gpu01` PBS job 22142, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100 (node 96/96 CPUs assigned; other users' gmx/asr threads oversubscribing).
- **Plan area / phase:** Task 2 minimal localizer diagnostic rerun with per-frame state CSV (keyframe/observations/gravity)
- **Retest of:** TEST-0037
- **Command / check:** `qsub -v RUN_TAG=rot11,FWD_S=10.0,ROT_S=1.0,ROT_W=0.8 -o runs/gpu-run/rotate-rot11.stdout runs/gpu-run/rotate_gpu.pbs`.
- **Expected:** Reproduce onset with `diag_state.csv` and full pose quaternions.
- **Actual:** `rotate_live.py` launched sim, waited 240 s for `Configured and activated platform_velocity_controller`; job never reached controller-ready (`sim_ready=False`, `phase_ok=False`, `save_map.called=false`), so the test was not executed. `sim.log` stopped while Gazebo was still initializing (`generate_description`/sensor adverts); adapter.log empty. `ROT_EXIT=0` after harness timeout cleanup.
- **Evidence:** `runs/gpu-run/rotate-rot11/{gpu.log,sim.log,adapter.log}` (adapter.log empty), `stats.json` (sim_ready false).
- **Cause / fix:** Cluster contention (96/96 CPUs assigned, load from other jobs), not a code regression. Adaptive retry strategy: offline replay on recorded bags (needs only 1 short GPU slot and no sim boot) and workq CPU recording.
- **Next step / retest ID:** TEST-0039/0040 (offline replay + CPU recording harness).


### TEST-0039 — Offline replay of recorded bag-1 with current adapter (FAIL: invalid replay input; ATE 2.9344 m)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (diagnostic; replay harness startup race, not a valid sensor-stream test)
- **Commit:** 9b0624f
- **Host:** `jiit-gpu01` PBS job 22146, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100.
- **Plan area / phase:** Task 2 offline replay validation of current adapter on recorded bag
- **Retest of:** TEST-0010 (old adapter replay) using current split-Odometry/slam, forced-keyframe, gravity-gated adapter
- **Command / check:** `qsub -v RUN_TAG=bag1 -o runs/gpu-run/replay-bag1.stdout runs/gpu-run/replay_test.pbs` → `replay_phase0.py --bag runs/phase0/bag-1 --out-dir runs/gpu-run/replay-bag1 --rate 1.0 --timeout 240` (adapter launched via `ros2 run navsimu_explorer cuvslam_adapter` with `diag_state_csv` + verbosity 3).
- **Expected:** Bag-1 replayed from sim 22.9 with continuous 30 Hz frames; current adapter tracks with low ATE as old replay-4 did (ATE 0.0061 m).
- **Actual:** Adapter startup blocked the executor while CUDA initialized; by the time tracking began, bag playback was at sim 27.027: `diag_state.csv` shows first processed frame 22.902 then next 27.027 (4.125 s gap), `rgb_drop=56`, `max_img_gap=4.125 s`, warnings `Delta between frames at frame 1 is 4125 ms` and `frame 6 is 1914 ms`. Gravity init `g=(-0.003,+9.810,+0.080)`; tracking had repeated LOST transitions (`status_counts INITIALIZING:46, LOST:63, TRACKING:283`, fraction tracking after first=0.8179); jumps from t=32.5 (`vo_speed` 1.41..3.30 m/s), `REPLAY_STATS ate_rmse_m_raw=2.9344`, `max_xy_error_m=3.7193`, `final_xy_error_m=3.306`, `yaw_final_error_rad=-0.7254`; save_map success (12.7 MB map). Exit 1 (`REPLAY_NOT_OK`). A follow-up `bag1b` job 22147 was cancelled while waiting for initialization because rclpy `use_sim_time` timers do not fire before `/clock` is received (harness fixed to publish `/clock` and camera_info during priming).
- **Evidence:** `runs/gpu-run/replay-bag1/{gpu.log,adapter.log,stats.json,diag_state.csv,cuvslam_map/data.mdb}`, `runs/gpu-run/replay-bag1b/gpu.log`.
- **Cause / fix (71fdc10):** Adapter now initializes cuVSLAM from `camera_info` + TF on the tracking timer before images arrive (so CUDA init no longer stalls first-image handling); replay harness (`runs/gpu-run/replay_phase0.py`, untracked) primes `/tf_static`, bag `CameraInfo`, and a fake `/clock` until the adapter logs initialization, then starts bag playback at reduced rate. Need clean replay on a bag with continuous frames.
- **Next step / retest ID:** TEST-0040/0041 (record clean continuous bag on compute node; replay with primed init).


### TEST-0040 — CPU-only sensor recording harness in workq (PASS infrastructure: clean RGB-D/IMU/GT bags)

- **Date (UTC):** 2026-12-22
- **Result:** PASS (infrastructure scope; no cuVSLAM/GPU involved)
- **Commit:** 9b0624f / 186d57e (adapter code not modified by recording); untracked harness under `runs/gpu-run/`
- **Host:** `jiit-cn01` PBS workq jobs 22151 (failed GL attempt), 22153 (`bag-rotcpu2`), 22154 (`bag-rotcpu3`), 8 cpus / 24 GB, no GPU. Also a non-PBS login-node attempt (`jiit-master`, 32-cpu cgroup, load ~407) that failed controller activation.
- **Plan area / phase:** Task 2 offline replay dataset acquisition (sim + eval recording + `ros2 bag record` without cuVSLAM)
- **Retest of:** none (new harness)
- **Command / check:**
  - Built dataset driver `runs/gpu-run/record_rotation.py` (waits on `/clock`, publishes `TwistStamped` on `/cmd_vel`; ROT_S=1.0, ROT_W=0.8, FWD_S=10.0, FWD_V=0.45, 1.0 s stop) and recorder wrapper `runs/gpu-run/login_record.sh` (launches `sim.launch.py headless:=true seed:=11`, `eval_recording.launch.py`, records `/clock /tf_static /navsimu/camera/rgb /navsimu/camera/depth /navsimu/camera/info /navsimu/imu /navsimu/ground_truth/pose`).
  - Login-node attempt: `runs/gpu-run/login_record.sh rot1` failed: `controller_manager: Switch controller timed out after 5 seconds!`, `spawner_joint_state_broadcaster Failed to activate controller`, controller-ready never reached (controller_manager log 1797928473.63; load-induced).
  - Workq attempt 1 (job 22151): `record_cpu.pbs` on `jiit-cn01` failed in Gazebo rendering: `libEGL warning: MESA-LOADER: failed to open swrast: /usr/lib64/dri/swrast_dri.so`, `Ogre2RenderEngine: OpenGL 3.3 is not supported`, gazebo exit -11 (compute nodes lack Mesa swrast driver).
  - Workaround: copied `/usr/lib64/dri/swrast_dri.so`, `kms_swrast_dri.so`, `/lib64/libLLVM-17.so` to `runs/swgl/` (untracked runtime) and set `LD_LIBRARY_PATH`, `LIBGL_DRIVERS_PATH`, `MESA_LOADER_DRIVER_OVERRIDE=swrast`, `LIBGL_ALWAYS_SOFTWARE=1`, `GALLIUM_DRIVER=llvmpipe` in `runs/gpu-run/record_cpu.pbs`.
  - Job 22153 (`rotcpu2`, START_S=5.0): `sim_ready=1` in ~13 s wall; `start sim=6.36 wall=3.0s`, `phase=forward sim=7.39`, `phase=stop sim=17.41`, `done sim=18.45 wall=38.5s`, `drive_rc=0`. Bag `runs/bag-rotcpu2`: 902 MB, 419 RGB/depth/info frames (sim 5.379-19.173, dt median/max 33 ms/33 ms, no gaps), 1381 IMU, 668 GT, 3 `/tf_static`, 4615 `/clock`.
  - Job 22154 (`rotcpu3`, START_S=12.0): `sim_ready=1`; `start sim=12.00 wall=25.1s`, `phase=forward sim=13.01`, `phase=stop sim=23.02`, `done sim=24.07 wall=60.9s`, `drive_rc=0`. Bag `runs/bag-rotcpu3`: 1.40 GB, 651 RGB/depth/info frames (sim 3.333-24.783, dt median/max 33 ms/33 ms, no gaps), 2149 IMU, 1055 GT, 3 `/tf_static`, 7139 `/clock`; robot stationary from 3.33 to 12.0 s, rotates 12.0-13.0, drives forward 13.0-23.0, stops 23.0-24.0 (GT final (3.11,3.21) yaw +0.80 rad).
- **Expected:** A clean, continuous, replayable sensor bag matching the live rotate+forward trajectory, to enable deterministic GPU replay experiments without booting Gazebo in the scarce GPU slot.
- **Actual:** Both clean bags produced; `rotcpu3` has an 8.7 s stationary prefix so replay gravity initialization occurs at rest exactly like live TEST-0037; statistics verified by reading bag metadata and filtered topics.
- **Evidence:** `runs/login-sim-rotcpu2/run.log`, `runs/login-sim-rotcpu3/run.log`, `runs/bag-rotcpu2/metadata.yaml`, `runs/bag-rotcpu3/metadata.yaml`, `runs/record-rotcpu2.stdout`, `runs/record-rotcpu3.stdout`, failed `runs/login-sim-rotcpu1/run.log` and `runs/login-sim-rotcpu1/sim.log`.
- **Cause / fix:** Login node overloaded (load ~407) and compute nodes missing swrast Mesa DRI driver; fixed by providing copied Mesa swrast driver + LLVM-17 via runtime env in `record_cpu.pbs` and using `workq` nodes.
- **Next step / retest ID:** TEST-0041 (GPU batch replay of `bag-rotcpu3`: base/visual/sync/noforce/dense) queued as PBS job 22155 (`runs/gpu-run/replay_batch.pbs` → `runs/gpu-run/batch-rot3/`).

### TEST-0041 — Offline replay of `bag-rotcpu3`: baseline, RGB-D-only, noise, dense startup, no-force, async SBA

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (diagnostic; the RGB-D-only sub-case PASSED)
- **Commit:** d7d5fa1 (`71fdc10`/`186d57e` adapter; later cases loaded `84f59cb` parameter exposure with unchanged defaults)
- **Host:** `jiit-gpu01` PBS jobs 22173 and 22176, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 2 offline cuVSLAM replay experiments to isolate the RGB-D + IMU instability
- **Retest of:** TEST-0037/0039/0040 (offline replay on cleaned continuous `bag-rotcpu3`)
- **Command / check:** `runs/gpu-run/replay_batch.pbs` (job 22173) and `runs/gpu-run/replay_sync.pbs` (job 22176) replay `runs/bag-rotcpu3` (651 RGB-D frames, 2149 IMU samples, rate 0.35) through the real adapter with `ADAPTER_EXTRA_ARGS` per case: `base` none; `visual` `-p use_imu:=false`; `noise_rs` RealSense example noise (gyro 0.006067/rw 3.621e-5, accel 0.03362/rw 9.826e-4); `dense_noise` `-p startup_force_until_pairs:=63` + noise_rs; `noforce` `-p startup_force_enabled:=false`; `dense` `-p startup_force_until_pairs:=63`; `sync` `-p async_sba:=false`.
- **Expected:** Identify a configuration that keeps the track within ~0.02 m of ground truth with zero pose jumps while still completing `save_map`.
- **Actual:** `base` ATE 0.1858 m, max 0.5282 m, final 0.2534 m, 650 poses, 10 jump frames from t=17.19, gravity init pair 65, save_map OK (error grew only while driving, 0 while static; 3–4 s after motion start the odometry yaw dropped ~0.029 rad and position snapped +0.5 m). `visual` (`use_imu:=false`) **PASS**: ATE 0.0115 m, max 0.0216 m, final 0.0213 m, 650 poses, 0 jump frames, save_map OK. `noise_rs` ATE 0.2538 m, max 0.4792 m, final 0.337 m, jumps from 15.84, save OK. `dense_noise` ATE 0.4892 m, max 1.1606 m, final 0.7879 m, jumps from 16.04, save OK. `noforce` ATE 0.0039 m, max 0.0093 m but gravity never initialized (`get_last_gravity()` empty; status stayed INITIALIZING 431 samples, `first_tracking_index=null`, raw frame gaps 0, save_map OK) so it never became usable tracking (exit 1). `dense` (partial; job cancelled) showed natural KF at 12.8/13.8/14.8/16.3/17.4, gravity tilt from 17.19 and 10 jump frames by 17.49. `sync` separate job 22176 ATE 0.4859 m, max 1.2612 m, final 0.7831 m, 650 poses, 11+ jump frames, save OK. Job 22173 killed at 10:01 UTC; 22176 killed at 10:12 UTC.
- **Evidence:** `runs/gpu-run/batch-rot3/{base,visual,noise_rs,dense_noise,noforce,dense}/{stats.json,trajectory.csv,ground_truth.csv,diag_state.csv,adapter.log}`, `runs/gpu-run/replay-sync3/{stats.json,diag_state.csv,adapter.log}`, `runs/gpu-run/batch-rot3/gpu.log`, `runs/gpu-run/replay-sync3/gpu.log`.
- **Cause / diagnosis:** Sensor-stream evidence rules out IMU corruption/extrinsics/timestamps: on `bag-rotcpu3` the IMU is 100 Hz (dt 9/12 ms), stationary accel (0,0,9.8) and gyro 0, gyro z integrates to 0.800 rad vs GT +0.80, `T_cam_imu` matches the URDF, and RGB-D-only tracks to 1 cm. The differential: IMU-enabled Multisensor uses cuVSLAM 17.0.1's experimental inertial pose factor. Frame-by-frame preintegration timing: cuVSLAM uses `dt=1/imu_frequency` (10 ms) for the first IMU sample of each camera interval and only adds later sample stamp differences, ignoring the phase to the camera stamp. For the recorded 30 Hz camera / 100 Hz IMU stream the per-frame preintegrated dt error is −5…+7 ms (std 4.87 ms; pattern −5,−5,+7,−2,−2,+7 ms); injected position error at 0.45 m/s grows only during motion (static error 0.0000 m) and destabilizes the pose after 3–4 s. Non-IMU factors (SLAM, SBA mode, motion model, startup forcing, noise weighting) cannot remove it.
- **Next step / retest ID:** TEST-0042/0043/0044 (SLAM/SBA/motion-model/noise/late-force isolation), then TEST-0045 production RGB-D-only replay.

### TEST-0042 — Offline replay batch 2: no SLAM, synchronous SLAM, motion model off

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** 84f59cb
- **Host:** `jiit-gpu01` PBS job 22177, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 2 offline cuVSLAM IMU glitch isolation
- **Retest of:** TEST-0041
- **Command / check:** `runs/gpu-run/replay_batch2.pbs` (job 22177) on `runs/bag-rotcpu3`, rate 0.35: `noslam` `-p use_slam:=false`; `slamsync` `-p slam_sync_mode:=true`; `nomotion` `-p use_motion_model:=false`.
- **Expected:** If any non-IMU subsystem caused the glitch, disabling/changing it would restore clean tracking.
- **Actual:** `noslam` ATE 0.1083 m, max 0.2919 m, 650 poses, 8+ jump frames (fails by 20 s; `save_map` correctly refuses with "cuVSLAM SLAM is not initialized; no map to save", exit 1). `slamsync` ATE 57.8029 m, max 138.3591 m, final 136.9615 m, 650 poses, 19 jump frames, save OK, exit 0. `nomotion` partial (job killed 10:12 UTC): adapter shows 5 jump frames by t=17.29, diag gravity tilting; no stats.json. RGB-D-only `visual` from TEST-0041 remains clean (0.0115 m, 0 jumps).
- **Evidence:** `runs/gpu-run/batch-rot3b/{noslam,slamsync,nomotion}/{adapter.log,diag_state.csv}`, `noslam/stats.json`, `slamsync/stats.json`, `runs/gpu-run/batch-rot3b/gpu.log`.
- **Cause / diagnosis:** Odometry-only (`use_slam:=false`) still glitches, so SLAM/pose-graph and SLAM thread mode are not the source; `use_motion_model:=false` does not fix it either. The fault is confined to the odometry RGB-D + IMU inertial path.
- **Next step / retest ID:** TEST-0044 (noise sweep), TEST-0045 (RGB-D-only production replay).

### TEST-0043 — Offline replay late forced keyframes (gravity init at pair 311)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (partial; job cancelled once failure was clear)
- **Commit:** 84f59cb
- **Host:** `jiit-gpu01` PBS job 22178, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 2 offline cuVSLAM IMU glitch isolation
- **Retest of:** TEST-0041
- **Command / check:** `runs/gpu-run/replay_lateforce.pbs` on `runs/bag-rotcpu3`, rate 0.35, `ADAPTER_EXTRA_ARGS='-p startup_force_until_pairs:=0 -p startup_retry_from_pair:=250 -p startup_retry_every:=1'`.
- **Expected:** Test whether avoiding forced keyframes during gravity initialization eliminates the inertial glitch.
- **Actual:** Gravity initialized after 311 pairs with g=(+0.088,+9.809,−0.079); 19 `pose jump` warnings by end; final diag gravity tilted to (−0.5949,+9.7661,+0.7113) (181 keyframes total); job 22178 cancelled at 10:12 UTC before stats.json. Exit partial.
- **Evidence:** `runs/gpu-run/replay-lateforce/{adapter.log,diag_state.csv,gpu.log}`.
- **Cause / diagnosis:** Forcing keyframes is not the root cause: delaying gravity initialization until after the motion still glitches, and the gravity tilt confirms divergence in the inertial state after motion starts.
- **Next step / retest ID:** TEST-0044/0045.

### TEST-0044 — Offline replay IMU noise sweep (10×/100× RealSense, accel-only, gyro-only)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** 84f59cb
- **Host:** `jiit-gpu01` PBS jobs 22180–22183, 1 cpu / 1 gpu / 16 GB each, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 2 offline cuVSLAM IMU glitch isolation
- **Retest of:** TEST-0041
- **Command / check:** `runs/gpu-run/replay_exp.pbs` on `runs/bag-rotcpu3`, rate 0.35: `huge` gyro 0.6/rw 0.0036, accel 3.36/rw 0.098 (100× RealSense example); `mid` gyro 0.0607/rw 3.62e-4, accel 0.336/rw 9.83e-3 (10×); `highaccel` accel 3.36/rw 0.098 only; `highgyro` gyro 0.6/rw 0.0036 only.
- **Expected:** If the glitch is caused by over-weighting a clean IMU, inflating noise densities restores visual-dominated stability.
- **Actual:** All four failed: `huge` ATE 0.0725 m, max 0.2085 m, final 0.127 m, 4 jump frames (plus 3.4 cm static drift 7.9–12 s); `mid` ATE 0.1011 m, max 0.2016 m, final 0.1907 m, 4 jumps; `highaccel` ATE 1.1923 m, max 2.1799 m, final 2.1736 m, 11 jumps; `highgyro` ATE 0.2384 m, max 0.632 m, final 0.384 m, 11 jumps. All 650 poses, gravity init at pair 44 pairs? (t≈5.4 s, pair 65), save_map OK, exit 0.
- **Evidence:** `runs/gpu-run/exp3/{huge,mid,highaccel,highgyro}/{stats.json,trajectory.csv,ground_truth.csv,diag_state.csv,adapter.log}`, `runs/gpu-run/exp3/*/gpu.log`.
- **Cause / diagnosis:** Inflating IMU noise reduces but does not eliminate glitches; cuVSLAM 17.0.1's Multisensor per-frame inertial factor uses a hard-coded factor weight (`FactorWeights.inertial = 2e-3`, normalized /6 in `multisensor_pose_estimator.cpp`) independent of the IMU noise calibration, so the per-frame timing-induced prediction error still perturbs the pose; larger noise only changes the SBA weighting and can worsen it.
- **Next step / retest ID:** TEST-0045 — production RGB-D-only default replay (commit f5fad17).

### TEST-0045 — Production RGB-D-only default replay on `bag-rotcpu3` (PASS)

- **Date (UTC):** 2026-12-22
- **Result:** PASS
- **Commit:** f5fad17
- **Host:** `jiit-gpu01` PBS job 22303, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 2 offline replay regression with the chosen production localization configuration
- **Retest of:** TEST-0041 (`visual` sub-case) with the committed production default (`use_imu: false`) and production YAML diagnostics off
- **Command / check:** `qsub -v RUN_TAG=prod,BAG=runs/bag-rotcpu3,RATE=0.35,NAVSIMU_ROS_DOMAIN_ID=110 -o runs/gpu-run/replay-prod.stdout runs/gpu-run/replay_test.pbs` → `replay_phase0.py --bag runs/bag-rotcpu3 --out-dir runs/gpu-run/replay-prod --rate 0.35 --timeout 420` with default adapter parameters (no `ADAPTER_EXTRA_ARGS`).
- **Expected:** Adapter logs `cuVSLAM Multisensor odometry+SLAM initialized (... RGB-D only (IMU not in rig) ...)`, tracks the full rotate+forward trajectory with ATE ≤0.02 m and zero jump warnings, and `save_map` returns success with a non-empty `cuvslam_map/data.mdb`; exit 0 / `REPLAY_OK`.
- **Actual:** `adapter_initialized=True elapsed=15.3s`; log: `cuVSLAM Multisensor odometry+SLAM initialized (640x480, RGB-D only (IMU not in rig), max_map_size=0, cuVSLAM 17.0.1+51631ba)`; status `INITIALIZING -> LOST -> TRACKING` during 0.4 s startup; `REPLAY_OK`; `REPLAY_STATS`: ATE raw 0.0045 m, max XY error 0.0094 m, final XY error 0.006 m, last pose (24.75, 3.1009, 3.2103, yaw 0.8018) vs GT final (3.106, 3.208, yaw 0.8015), 639 poses, `first_tracking_index=4`, `fraction_tracking_after_first_tracking=1.0`, 0 `pose jump` warnings; `save_map` success, `cuvslam_map/data.mdb` 3,264,512 bytes; exit 0 (`JOB_DONE`).
- **Evidence:** `runs/gpu-run/replay-prod/{gpu.log,adapter.log,stats.json,trajectory.csv,ground_truth.csv,status.csv,diag_state.csv,cuvslam_map/data.mdb}`.
- **Cause / fix (f5fad17):** `cuvslam_adapter.py` default `use_imu: False` and `config/cuvslam.yaml` `use_imu: false`, `cuvslam_verbosity: 0`, `diag_state_csv: ''`. cuVSLAM remains the sole localizer in Multisensor mode using RGB-D only; the IMU path remains parameterized (`use_imu:=true`) for diagnostics but is not in the default rig. This is an explicit, documented deviation from the RGB-D + IMU fusion design (see TEST-0041–0044 root cause).
- **Next step / retest ID:** TEST-0046 full-stack smoke with this configuration, then TEST-0047 acceptance seeds 11/22/33.

### TEST-0046 — Full-stack smoke with production RGB-D-only default (FAIL: constant startup yaw offset → 1.17 m ATE, shelf collisions)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** f5fad17 (adapter + cuvslam.yaml RGB-D-only default)
- **Host:** `jiit-gpu01` PBS job 22304, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Tasks 2/3/4/6 full-stack smoke after RGB-D-only default (capped 60 s after EXPLORE / 120 s mission limit)
- **Retest of:** TEST-0016/TEST-0030 family with production localization mode (first full-stack run after f5fad17)
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=smoke-vis1,TIME_LIMIT=120,TIMEOUT_S=2400 -o runs/smoke-smoke-vis1.stdout scripts/cluster/run_smoke_gpu.pbs` → `scripts/run_acceptance.py --seeds 11 --time-limit-s 120 --timeout-s 2400 --out-root runs/smoke/smoke-vis1/runs`.
- **Expected:** Adapter tracks visually with ATE ≤0.02 m, robot drives to frontier goals without contact, both maps save, evaluator reports INCOMPLETE only because of the smoke time cap.
- **Actual:** Localization FAIL ATE 1.174121 m (max 1.328 m at t=63.9 s; evaluator and trajectory-vs-GT agree). `map.pose = R(+0.134 rad) · GT.pose` for the whole run: at t=10.0 map (-2.44,-1.21) vs GT (-2.59,-0.87); after undoing that single constant yaw offset the trajectory RMSE is 0.0247 m. Yaw offset appears exactly when motion starts: trajectory is identity through t=1.683 s while GT yaw already reached −0.141 rad, then map yaw starts at −0.0262 rad and tracks all later rotation increments 0.134 rad behind GT (map yaw −2.83 vs GT −2.96 at t=10 s, etc.). Because the map frame is rotated 7.7°, the mapper's grid is rotated about the origin; mission selected goal seq=2 at (-9.45,-4.95) which physical shelf_big_0 occupies (collision box x∈[−10.05,−7.95], y∈[−22,−4], z 0-6 m; `shelf_big` visual mesh is open shelving). Robot drove into the shelf front at (−9.00,−3.72) and recorded 1621 non-ground contact rows from sim 41.73 to 47.31 s; mission then tried replacement goals (seq 3-6) but Nav2's current location (map (−8.40,−4.91)) was inside the shelf footprint in the map, and the robot stayed wedged. Coverage 0.405182, path_length 10.783 m, sim_duration 122.499 s, terminal INCOMPLETE (time cap; no FINISHED), maps_saved PASS (occupancy+cuvslam `data.mdb` loadable), collisions 0 FAIL (1621), localization FAIL, termination FAIL. 0 tracking losses, 0 jumps, adapter diag at 300-pair intervals: `rgb_drop=0 depth_drop=0 track_none=0 max_img_gap=0.045s`, 1800 pairs by sim ~61 s; SLAM pose initialized at wall t+6 s with offset ~0. Save_map service returned success? (mission log `occupancy=True cuvslam=True`).
- **Evidence:** `runs/smoke/smoke-vis1/runs/acceptance-20261222T185359Z-seed11/{report.json,summary.json,trajectory.csv,ground_truth.csv,collisions.csv,launch.log,map.pgm,map.yaml,cuvslam_map/data.mdb,evaluate.log}`, `runs/smoke/smoke-vis1/gpu.log`.
- **Cause / diagnosis:** cuVSLAM's visual-only Multisensor solver sets the odometry world frame at the first **committed keyframe**, not at the first tracked image; frames before that return identity. In the live full-stack run, no valid keyframe was committed during the initial 1.4 s at rest (early frames processed immediately at sim 0.285-1.45; in replay the same code makes the first frame a keyframe with 448 observations, but live startup images/solver did not establish the origin until sim ≈1.68, 0.23 s after the mission started rotating). The first committed keyframe therefore defined the frame at physical yaw ≈ −0.134 rad, and conjugation by `base_link <- camera_0_color_optical_frame` published every pose as `R(+0.134) · true_pose`. The adapter advertised `TRACKING` from the first odometry pose and the mission began moving at sim ~1.45 (goal seq=1 sent 0.28 s after EXPLORE), before the origin keyframe existed. This is a startup-ordering bug, not sensor drift: after removing the constant rotation the trajectory is accurate to 2.5 cm RMSE, and the replay with stationary prefix has 4.5 mm ATE. The resulting rotated map and plan into a solid shelf collision box explain the collisions; the rotated map also placed the robot's own pose inside the shelf so Nav2 could not recover.
- **Cause / fix (pending TEST-0047):** adapter startup gate for RGB-D-only mode (`_startup_ready`): keep status `INITIALIZING` (mission/Nav2 stopped), hold TF/pose publication, and force keyframes via `Tracker.Internals.kf_override_frame_selection=True` until a keyframe with ≥50 observations and ≥20 landmarks is committed; only then publish poses/SLAM and report `TRACKING`. The robot stays stationary during startup, so the origin keyframe is at the true start pose. Unit tests 68 passed; live validation pending.
- **Next step / retest ID:** TEST-0047 full-stack smoke with startup gate (pending PBS queue); after localization passes, re-check mission goals/shelf avoidance and collisions under accurate map.

### TEST-0047 — Full-stack smoke with RGB-D startup keyframe gate under concurrent seed startup (FAIL: invalid, node CPU stall + 4 s bond timeout)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (invalid test conditions; startup keyframe gate itself initialized correctly)
- **Commit:** working-tree adapter fix (committed e787ff1); `nav2_params.yaml` still had `bond_timeout: 4.0` when the run started
- **Host:** `jiit-gpu01` PBS job 22309, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Tasks 2/6 smoke after startup keyframe gate (TEST-0046 fix)
- **Retest of:** TEST-0046
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=smoke-vis2,TIME_LIMIT=60,TIMEOUT_S=2400 -o runs/smoke-smoke-vis2.stdout scripts/cluster/run_smoke_gpu.pbs` (ran concurrently with seeds 22315/22316, which started during this smoke).
- **Expected:** Startup holds `INITIALIZING` until a valid rest keyframe, then clean visual tracking and collision-free exploration.
- **Actual:** Startup gate worked: `cuVSLAM visual startup keyframe established after 2 pairs: obs=450 landmarks=216` then `INITIALIZING -> LOST -> TRACKING`. But the smoke was invalidated by node CPU starvation: `cuvslam input: pairs=600 ... max_img_gap=0.363s` (camera rendering starved; in TEST-0046 max gap was 0.045 s), four `Localization status: TRACKING -> LOST` transitions, TF errors "Transform data too old" (e.g., data 27.45 s vs transform 25.62 s), and `lifecycle_manager_navigation: CRITICAL FAILURE: SERVER collision_monitor IS DOWN after not receiving a heartbeat for 4000 ms` (19:59:30 UTC) then `SERVER controller_server IS DOWN ... 4000 ms` (20:00:41 UTC); mission goals ended with status 6; job canceled at 20:02 UTC. Ground-truth file reached sim 33.9 s; collision count 0 so far; no valid final report.
- **Evidence:** `runs/smoke/smoke-vis2/runs/acceptance-20261222T195039Z-seed11/{launch.log,ground_truth.csv,collisions.csv}` and `runs/smoke/smoke-vis2/gpu.log`.
- **Cause / fix:** PBS allocation on `jiit-gpu01` is not fully CPU-isolated; co-locating multiple full-stack jobs and starting a third job produced >4 s wall scheduling stalls, tripping Nav2 lifecycle `bond_timeout: 4.0`. Changed `lifecycle_manager_navigation.bond_timeout` to 30.0 s in `nav2_params.yaml` (commit e787ff1) so transient scheduling stalls do not shut down Nav2 nodes. Also `max_img_gap=0.363 s` shows camera rendering can starve when 3 stacks overlap; acceptance must avoid overlapping startup storms (at most 2 concurrent runs, ideally staggered).
- **Next step / retest ID:** TEST-0048/0049 (rerun with 30 s bond timeout, at most two concurrent stacks).

### TEST-0048 — Acceptance attempt 3 seeds 11/22/33 (FAIL: invalid, 4 s Nav2 bond timeout killed collision_monitor when third stack started)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** e787ff1 code (adapter fix active in all jobs), but jobs launched before the `bond_timeout: 30.0` config edit and therefore ran with the old 4.0 s bond timeout
- **Host:** `jiit-gpu01` PBS jobs 22315 (seed 11), 22316 (seed 22), 22317 (seed 33), 1 cpu / 1 gpu / 16 GB each, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 (1800 s mission cap)
- **Retest of:** TEST-0046/0047
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept3-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000 -o runs/acceptance-accept3-s<S>.stdout scripts/cluster/run_acceptance_gpu.pbs` for S=11 (domain 91), 22 (domain 92), 33 (domain 93).
- **Expected:** Three full runs to FINISHED with all gates; at minimum first minutes healthy.
- **Actual:** All three jobs started between 19:56:20 and 20:02:46 UTC. Seed 11 logged `visual startup keyframe established after 2 pairs: obs=448 landmarks=214`, `INITIALIZING -> TRACKING`, no errors until 20:02:47 UTC; seed 22 reached TRACKING + goal 1 similarly. At 20:02:47 UTC, within 1 s of job 22317 (seed 33) starting, **both** seed 11 and seed 22 logged `lifecycle_manager_navigation: CRITICAL FAILURE: SERVER collision_monitor IS DOWN after not receiving a heartbeat for 4000 ms. Shutting down related nodes.` Seed 11 had already had a transient localization LOST at 20:03:01 (seed 11 adapter log `TRACKING -> LOST` at 20:03:01, `LOST -> TRACKING` at 20:03:04) and goals aborted with status 6. With collision_monitor shut down `/cmd_vel` is never published, so both runs cannot complete; all three jobs (22315, 22316, 22317) were canceled at ~20:04 UTC. Seed 11 reached sim ~51 s, GT (2.76,−1.25) and adapter/mission were otherwise running; no collisions recorded. No summary/report produced.
- **Evidence:** `runs/acceptance-accept3-s11/runs/acceptance-20261222T195622Z-seed11/{launch.log,ground_truth.csv,collisions.csv}`, `runs/acceptance-accept3-s22/runs/{launch.log,ground_truth.csv}`, `runs/acceptance-accept3-s33/`, `runs/acceptance-accept3-s*.stdout`.
- **Cause / fix:** Launching a third full stack caused a >4 s wall CPU stall on the shared node, tripping the old 4 s Nav2 lifecycle bond timeout in both running stacks. `nav2_params.yaml` now has `bond_timeout: 30.0` (commit e787ff1). Rerun with the new config and no overlapping startup storm.
- **Next step / retest ID:** TEST-0049 — acceptance attempt 4 (seed 11 and seed 22 launched together with 30 s bond timeout; seed 33 launched after one finishes so at most two stacks run).

### TEST-0049 — Acceptance attempt 4: seeds 11/22 with 30 s bond timeout (FAIL: aborted; no progress past launch for 11 min)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (aborted; invalid/blocked startup conditions on shared node)
- **Commit:** e787ff1 (before per-run setup_path isolation 5db0f3c)
- **Host:** `jiit-gpu01` PBS jobs 22318/22319, 1 cpu / 1 gpu / 16 GB each, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22 attempt 4
- **Retest of:** TEST-0048
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept4-s11,SEEDS=11,...` and `...accept4-s22...` (domains 91/92) via `scripts/cluster/run_acceptance_gpu.pbs`.
- **Expected:** Both full stacks boot and enter exploration with isolated 30 s lifecycle bond timeout.
- **Actual:** Jobs started 20:04:59 UTC, both wrote only 2 launch log lines for ~5 min, then started nodes at ~20:16 but stalled after 30 lines (`generate_launch-26` started) and did not advance for 11 min; neither created ground_truth.csv rows. Both jobs were canceled at 20:16 UTC to stop wasting time. No summary/report. Both had used the shared repo `clearpath_setup/` directory; also both started at the same time on an already 96/96-assigned node.
- **Evidence:** `runs/acceptance-accept4-s11/runs/acceptance-20261222T200501Z-seed11/launch.log`, `runs/acceptance-accept4-s22/runs/acceptance-20261222T200501Z-seed22/launch.log`, `runs/acceptance-accept4-s*.stdout`.
- **Cause / fix:** Startup contention and shared generated setup directory. Added per-run `setup_path:={run_dir}/clearpath_setup` support in `full_mission.launch.py` + `run_acceptance.py` (commit 5db0f3c); later accept6 runs each use isolated directories.
- **Next step / retest ID:** TEST-0050/0051/0052.

### TEST-0050 — Acceptance attempt 5 seed 22: controller spawner 60 s wall timeout (FAIL: robot never moved)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL
- **Commit:** e787ff1 + 5db0f3c
- **Host:** `jiit-gpu01` PBS job 22321, 1 cpu / 1 gpu / 16 GB, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seed 22 attempt 5
- **Retest of:** TEST-0049
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept5-s22,SEEDS=22,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=92,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc5s22 ...`
- **Expected:** Full-stack boot, TRACKING, exploration to FINISHED and all gates.
- **Actual:** Job started 20:21:55; adapter reached TRACKING and mission EXPLORE/sent goal 1 at 20:44 UTC, but the ground-truth pose stayed exactly (0,0,0) for >1 min sim: robot never moved. Launch log shows `spawner_joint_state_broadcaster`: `--controller-manager-timeout 60 ... waiting for service /controller_manager/list_controllers` then `[FATAL] Could not contact service /controller_manager/list_controllers` and process died; only afterwards did `gz_ros_control: Loading controller_manager` and `controller_manager: Initialize hardware` appear (20:43:41-20:43:47). `platform_velocity_controller` was never activated, so `/cmd_vel` twists were ignored. Collision count 0; no summary/report (job canceled at 20:46 UTC).
- **Evidence:** `runs/acceptance-accept5-s22/runs/acceptance-20261222T202201Z-seed22/{launch.log,ground_truth.csv,collisions.csv}`, `runs/acceptance-accept5-s22.stdout`.
- **Cause / fix:** Upstream `clearpath_control/launch/control.launch.py` (read-only external) hardcodes `--controller-manager-timeout 60` wall seconds for spawner; under shared-node CPU starvation controller_manager loaded ~2-4 min after launch. Added repo-local tracked helper `navsimu_bringup/scripts/ensure_controllers.py` to `sim.launch.py`: waits up to 15 min for `/controller_manager/list_controllers`, does nothing if both controllers are already active, else runs the same controller_manager spawner with `--controller-manager-timeout 300` (commit fefe36b).
- **Next step / retest ID:** TEST-0051/0052.

### TEST-0051 — Acceptance attempt 5 seed 11 solo + concurrent seed 22b: startup-keyframe fix verified live, then disturbed by second-stack startup (FAIL: aborted)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (aborted by operator after interference; localization fix itself validated live)
- **Commit:** e787ff1 + 5db0f3c (seed 11 job 22320, started 20:21:55); job 22323 (accept5-s22b) started later with fefe36b fallback spawner
- **Host:** `jiit-gpu01` PBS job 22320 (seed 11), job 22323 (seed 22b), 1 cpu / 1 gpu / 16 GB each, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seed 11 attempt 5
- **Retest of:** TEST-0046 (startup yaw offset fix), TEST-0050
- **Command / check:** `qsub ... RUN_TAG=accept5-s11,SEEDS=11 ...` (domain 91); after missing seed 22, `qsub ... RUN_TAG=accept5-s22b,SEEDS=22 ...` (domain 92) at 20:48:30 UTC while seed 11 was exploring.
- **Expected:** Seed 11 runs solo to FINISHED with all gates; startup keyframe gate removes the 0.134 rad yaw offset seen in TEST-0046.
- **Actual:** Seed 11 booted through a heavily loaded node; adapter logged `cuVSLAM visual startup keyframe established after 2 pairs: obs=450 landmarks=215`, SLAM origin offset (−0.000,−0.000,−0.000), TRACKING, mission EXPLORE at 20:44:36 and goal 1 `(-2.95, -1.45)` at 20:44:39. It drove to the goal with correct world alignment: goal 1 reached at 20:48:47 UTC when ground truth was at (−2.77,−1.44) (0.18 m from the goal, versus the 0.48 m missed goal / 7.7° frame offset of TEST-0046); 0 collisions. It then sent goal 2 at (6.05, 9.55). At 20:48:30 UTC job 22323 (second full stack) started booting on the same node. Seed 11 immediately suffered CPU/render starvation: adapter `pairs=600 ... max_img_gap=0.264s`, 3 `Localization changed TRACKING -> LOST` events (20:49:13, 20:49:59, 20:50:15), recovery pauses, goal 2/3/4 aborted/canceled (`Goal seq=3 ended with status 6`, one viewpoint blacklisted at (6.05,9.55)), collision_monitor transients (`Robot to stop due to invalid source` for a 3 ms TF extrapolation), and mission re-sent goal 5 at (4.55,10.05). Job 22323 itself had a healthy spawner this time (it was booting normally). Both jobs were canceled at 20:51–20:52 UTC (seed 11 had reached sim ~108 s, map pose was still accurate, collision count 0, no summary/report).
- **Evidence:** `runs/acceptance-accept5-s11/runs/acceptance-20261222T202201Z-seed11/{launch.log,ground_truth.csv,collisions.csv}`, `runs/acceptance-accept5-s22b/runs/.../launch.log`, `runs/acceptance-accept5-s22b/gpu.log`.
- **Cause / diagnosis:** The RGB-D-only startup keyframe gate fixed the live yaw-frame bug: with the origin keyframe committed at rest, frame alignment matched ground truth (goal 1 reached within 0.18 m, no 0.134 rad offset). However, starting a second full stack while one was exploring starved the running stack on the shared node: camera rendering gaps up to 0.264 s sim caused localization health LOST and Nav2 goal aborts; this is independent of localization math. Running full stacks concurrently on this node is unreliable even with 30 s lifecycle bond timeout; acceptance must run seeds with minimal concurrent startup interference.
- **Next step / retest ID:** TEST-0052 — launch all three acceptance seeds together with isolated `setup_path` (5db0f3c), 30 s bond timeout (e787ff1), and `ensure_controllers` fallback (fefe36b) so all startup storms happen before any mission is moving, and leave them undisturbed.

### TEST-0052 — Acceptance attempt 6 seeds 11/22/33 simultaneous: DWB GoalAlign/PathAlign deadlock on seed 11 (FAIL: aborted)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (aborted mid-run after fixing a DWB critic deadlock)
- **Commit:** e787ff1 + 5db0f3c + fefe36b/aee205d (runs started 20:52:20 UTC; jobs 22324/22325/22326, domains 91/92/93)
- **Host:** `jiit-gpu01` PBS jobs 22324 (seed 11), 22325 (seed 22), 22326 (seed 33), 1 cpu / 1 gpu / 16 GB each, Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 6
- **Retest of:** TEST-0048/0049/0050/0051
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept6-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc6s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** All three stacks boot (simultaneously so boot load overlaps), establish rest origin keyframes, activate controllers, explore to FINISHED with all gates.
- **Actual:** All three booted concurrently (~37 min wall under node load) and each logged `cuVSLAM visual startup keyframe established after 2 pairs: obs=450 ...` and accurate localization (s22 `pairs=300 vo=(-1.788,-1.115)` vs GT around (-1.7,-1.05), 0 pose jumps, max_img_gap 0.042 s; s33 max_img_gap 2.13 s only during boot gap, then pairs=600 vo=(-2.72,-1.35) matching GT; 0 collisions in all three). Controller fallback rescue was needed for seed 33 (its upstream 60 s spawner timed out 8 s before controller_manager became ready; ran `ensure_controllers.py`/spawner via ssh helper pinned to CPU62 at 21:30:57, activating both controllers; seeds 11 and 22 upstream spawners succeeded normally). Missions: seed 22 reached goal 1 at 21:34:06, then headed to goal 2/3, GT sim >230; seed 33 reached goal 1 and headed to goal 2/3, GT sim >384; **seed 11 never moved**: mission goal 1 (-2.95,-1.45) stayed EXECUTE_GOAL, GT pose remained (0,0) for 15 min wall, `/navsimu/cmd_vel_nav` alternated only between the two smallest nonzero DWB angular samples ±0.042 rad/s (max_vel_theta 0.8 / 19 intervals), local plan was in-place rotation with near-zero translation. `controller_server` repeatedly aborted `follow_path` with `Failed to make progress` every ~20 sim s. All three jobs were canceled at 21:45 UTC (no summaries/reports).
- **Evidence:** `runs/acceptance-accept6-s{11,22,33}/runs/acceptance-20261222T2052*/launch.log`, `ground_truth.csv`, `collisions.csv`; `runs/acceptance-accept6-s*/gpu.log`; probes under `runs/probe_*.py` and `/tmp/opencode_ensure_93.log` on GPU node.
- **Cause / diagnosis:** Verify with probes: global plan from origin to goal starts with heading −2.839 rad (southwest) while mission goal orientation is +0.022 rad (faces frontier centroid east, opposite the approach direction). Seed 11's local costmap had free space around the robot (nearest lethal 0.85 m, footprint radius 0.45 m) but DWB's `GoalAlign` critic (weight 24) pulled heading toward the final goal yaw (+0.022) while `PathAlign` (weight 32) could not overcome it near the 180°-opposed path heading, trapping the planner at the two angular samples nearest zero (±0.042 rad/s); a tiny numeric difference let seeds 22/33 escape while seed 11 deadlocked. Also confirmed `/odom` has no publisher (controller_server subscribes it; adapter odometry twist is zero) but DWB still drives to 0.5 m/s in the healthy runs, so that was not the blocker. Fix (fd4a955): removed `GoalAlign` critic and `GoalAlign.*` entries from `nav2_params.yaml`; `RotateToGoal` still aligns final goal heading. Updated `test_safety_config.py` to assert critics {RotateToGoal, Oscillation, BaseObstacle, PathAlign, PathDist, GoalDist} and no GoalAlign.scale; 68 tests pass.
- **Next step / retest ID:** TEST-0053 — fresh 3-seed acceptance with commit fd4a955 (accept7 jobs 22337–22339).

### TEST-0053 — Acceptance attempt 7 seeds 11/22/33: plausible-map goals inside solid shelves/barriers (FAIL: aborted)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (aborted to fix LiDAR/visual mismatch for solid shelves/barriers)
- **Commit:** fd4a955 (DWB GoalAlign removed); 2f5b707 changed Gazebo console verbosity before jobs; seed33 job 22339 loaded working tree after that. Jobs 22337 (seed 11), 22338 (seed 22), 22339 (seed 33), domains 91/92/93, PBS 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 7
- **Retest of:** TEST-0052
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept7-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc7s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** After removing GoalAlign, DWB tracks paths to all frontier viewpoints; three seeds reach FINISHED with coverage/collision/map/localization gates.
- **Actual:** All three jobs started 21:45:54–21:47:35 UTC, booted in ~22 min with isolated per-run setup dirs, activated controllers (s22 needed fallback spawner; s33 fallback via ensure_controllers? all eventually active), and each logged `cuVSLAM visual startup keyframe established after 2 pairs: obs=448–450 landmarks=213–216` and TRACKING at ~22:08. Localization stayed accurate (adapter SLAM pose matched ground truth within a few cm; s11 pose (0.002,0.009,yaw 0.265) vs GT (0.000,0.000,yaw 0.268); no pose jumps; 0 collisions). The GoalAlign deadlock was fixed: seed 11 rotated and reached goal 1 `(-2.95,-1.45)` at 22:18 UTC (GT `(-2.79,-1.37)`), then drove to goal 2. Seeds progressed: s22 reached `(2.55,-0.66)` then replaced goal to `(-7.45,8.55)`; s33 moved to `(-9.7,4.6)` toward `(-10.45,6.55)`. However by 22:27–22:36 UTC all three became stuck approaching goals inside solid obstacles: s11 at `(-4.58,7.43)` with goal 2 `(-4.95,10.05)` inside `shelf_big_3` (collision box x∈[-5.5,12.5], y∈[7.95,10.05]); s22 at `(-6.72,6.79)` with goal `(-7.45,8.55)`; s33 at `(-9.7,4.6)` with goal `(-10.45,6.55)` at `Jersey Barrier` barrier_2 (`(-10.4,6.5)`). `controller_server` repeatedly aborted `follow_path` with `Failed to make progress` every ~20 sim s; mission goals stayed EXECUTE_GOAL (no summaries; no collisions, 0 `CRITICAL`/heartbeat errors). All three jobs were canceled at 22:40 UTC (s11 sim ~217, s22 ~300, s33 ~?).
- **Evidence:** `runs/acceptance-accept7-s{11,22,33}/runs/*/{launch.log,ground_truth.csv,collisions.csv}`, `runs/acceptance-accept7-s*/gpu.log`; live probes showed `/map` (message 0) marked shelf/barrier footprints free (e.g., s11 map at `(-4.55,7.9)`, `(-4.95,10.05)` = 0 free; s33 map at `(-10.45,6.55)` = 0) while local costmap from live scan had nearest lethal 0.28 m and 113 lethal cells within 0.6 m of the robot at `(-4.55,7.4)`; `/plan` endpoint inside the shelf.
- **Cause / diagnosis:** Upstream `shelf_big`/`shelf` visual meshes are open racks and `Jersey Barrier` mesh has gaps, while their physics collisions are solid boxes (`shelf_big` 2.1×18×6 m, `shelf` 3.6×0.6×1.8 m, barrier upright 4.06542×0.3063×1.143 m + base); Gazebo `gpu_lidar` raycasts visual meshes, so rays pass through rack gaps and clear the solid footprint as free in the occupancy grid. The mapper then picks viewpoints inside those solid footprints (mechanically impossible), the robot drives to the obstacle face, DWB's local-costmap collision prevents entering, and progress aborts. The reference map marks the same footprints as obstacle/unknown and spawn clearance accounts for them. GoalAlign removal fix verified (seed 11 no longer deadlocked; reached goal 1 and moved on; all seeds drove at 0.3–0.5 m/s).
- **Cause / fix (9246758):** Added `navsimu_bringup/scripts/solid_visuals.py` with `add_solid_shelf_visuals(world_sdf)` called in `sim.launch.py` while writing the patched world: for every included `shelf_big`/`shelf`/`Jersey Barrier`, adds a static **visual-only** box matching the model's collision box (no `<collision>`, so physics is unchanged) at the include pose; 17 overlays for the 27-include warehouse world. Updated CMake install, added `test/test_solid_visuals.py` (69 tests pass). This makes LiDAR/camera surfaces match solid collision geometry and the reference map footprint (obstacle boundary, unknown interior behind it).
- **Next step / retest ID:** TEST-0054 — acceptance attempt 8 (jobs 22340–22342, domains 91/92/93) with commit 9246758.

### TEST-0054 — Acceptance attempt 8 seeds 11/22/33: mapper ignored robot yaw; s33 process crash (FAIL: aborted)

- **Date (UTC):** 2026-12-22
- **Result:** FAIL (aborted to fix occupancy mapper ray yaw and free-cell overwrite)
- **Commit:** 9246758 (solid visual overlays); 8d6e869 failure log. Jobs 22340 (seed 11), 22341 (seed 22), 22342 (seed 33), domains 91/92/93, PBS 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 8
- **Retest of:** TEST-0053
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept8-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc8s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** Solid shelf/barrier boxes in the patched world make LiDAR/camera obstacle geometry match collision physics; mapper maps shelves as occupied walls; three seeds explore and reach FINISHED.
- **Actual:** All 3 jobs booted, isolated worlds contained 17 `navsimu_solid_*` models, cuVSLAM startup keyframe gate worked, 0 collisions. Live probe on s22 (domain 92, robot near `(0.95, 6.89, yaw 1.55)`) showed `/navsimu/scan` hitting the new shelf face at `y≈7.93` across 331 rays (ranges 1.0–6.3 m), confirming the overlay is seen by `gpu_lidar`. However `/map` published only ~280–790 occupied cells, marked the shelf face free at nearly all endpoints, and allowed mission goals inside the solid `shelf_big_3` footprint (s22 goal seq 5 `(4.05, 8.05)` inside, robot stopped at `(0.9, 6.9)`; s11 goals `(-8.95,3.05)` etc.; s33 never initialized map). s33 additionally suffered a mass process crash at ~23:08–23:09 UTC (many C++ bridges/Nav2 nodes died `exit code -11` while gz sim/mission survived; `imu_filter` stuck waiting, `occupancy_mapper` never initialized); treated as transient node failure and all jobs canceled ~23:32 UTC.
- **Evidence:** `runs/acceptance-accept8-s{11,22,33}/runs/*/{launch.log,ground_truth.csv,collisions.csv,collisions_filtered.csv,clearpath_setup/worlds/warehouse_navsimu.sdf}`; live probes `runs/probe_{lidar,map2,map3,profile,match,tfscan,scan2,scan_info}.py` outputs in session log; 71 unit tests pass after fix.
- **Cause / diagnosis:** `occupancy_mapper.integrate_scan(origin_xy, yaw, ranges, ...)` accepted `yaw` but computed each world ray angle as `angle_min + idx*angle_increment` without adding `yaw`. Every scan was therefore inserted rotated into the robot's zero-heading orientation regardless of actual heading (s22 yaw ~1.6 rad), scattering obstacles into wrong cells and clearing actual walls/faces as free; probes computing endpoints with real yaw saw hits that the map lacked. A second latent defect: free ray traversal cleared all cells up to the endpoint cell; with localization jitter ±2 cm at 5 cm cell boundaries, rays ending in the adjacent cell erased thin occupied faces (synthetic reproduction showed only 8/317 face cells retained without a margin). Mission therefore picked viewpoints inside mapped-free solid shelves; DWB local costmap correctly refused entry, producing repeated goal replacements/aborts.
- **Cause / fix (739645e):** `mapper_core.integrate_scan` now adds `yaw` to each beam angle; `MapperParams.free_space_margin_m=0.10` (`mapper.yaml`) stops free updates 0.10 m short of each endpoint when a hit exists (endpoint stays occupied). Added unit tests `test_integrate_scan_rotates_beam_by_robot_yaw` and `test_free_space_margin_stops_short_of_endpoint`; pytest 71 passed. Synthetic 15-scan wall test with ±2 cm/±0.01 rad jitter now retains 334–337 face cells across the 18 m face (was 8–12).
- **Next step / retest ID:** TEST-0055 — acceptance attempt 9 with commit 739645e.

### TEST-0055 — Acceptance attempt 9 seeds 11/22/33: occupancy map fixed; DWB 180° path-alignment deadlock (FAIL: aborted)

- **Date (UTC):** 2026-12-22/23
- **Result:** FAIL (aborted to wrap DWB in Nav2 RotationShimController)
- **Commit:** 739645e (mapper yaw + margin), 5287f7b (failure log). Jobs 22350 (seed 11), 22351 (seed 22), 22352 (seed 33), domains 91/92/93, PBS 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 9
- **Retest of:** TEST-0054
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept9-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc9s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** Fixed mapper builds a consistent occupancy map (shelf/barrier faces occupied, interiors unknown, no free paths through obstacles) and DWB drives all missions; three seeds reach FINISHED.
- **Actual:** All 3 jobs booted (s11/s22 ~23:50, s33 ~23:58; s33 queued 4 min until a slot freed), startup keyframe gate and controllers worked; 0 collisions. Mapper fix verified live on s11: `/map` had 2213→2602 occupied cells, shelf_big_3 face occupied at `(4.05,7.95)`/`(0,8.0)`/`(7.0,8.0)`, interior unknown `(3.5,9.0)`, 420/708 current scan endpoints occupied on `/map`; goal selection stayed out of solid shelves. s22 drove normally (path 14.5 m, 0.48 m/s at sim 102). However s11 at sim ~150–196 stayed at `(-2.84,-1.30)` yaw `-2.05…-2.07` and s33 at sim 11–58 stayed near `(-0.39,-0.52)` yaw `3.12`, both after mission replaced the goal with `(10.55,-3.95)` while the robot was still facing the previous viewpoint heading. `/navsimu/cmd_vel_nav` alternated only `±0.042 rad/s` (nearest-to-zero DWB vtheta sample); local plans were pure in-place rotations (x,y constant, yaw creeping ~0.024 rad per plan), global `/plan` had 269 poses heading NE/east; `controller_server` logged `Failed to make progress` + `Aborting handle` every ~20 sim s then restarted the same goal; both localization and map were healthy. s11 also had a transient `TRACKING→LOST→TRACKING` (~5 s wall) when both jobs slowed simultaneously; mission paused and resumed cleanly. Jobs canceled ~00:25 UTC.
- **Evidence:** `runs/acceptance-accept9-s{11,22,33}/runs/*/{launch.log,ground_truth.csv,collisions.csv,clearpath_setup/worlds/warehouse_navsimu.sdf}`; live probes `runs/probe_{planpts,plan,localplan,map_local,map4,match}.py` outputs in session log.
- **Cause / diagnosis:** DWB `PathAlign` scores the lateral distance of a forward point (`0.1 m` along trajectory heading) to the global path; when the robot faces exactly (or nearly) opposite a newly received path, the forward point lies on the backward extension of the path start, so `PathAlign` is ~0 at 180° and **increases** for finite-horizon rotation toward the path; `PathDist`/`GoalDist` are invariant under in-place rotation (position unchanged); `Oscillation` then keeps choosing the near-zero `±0.042` vtheta sample (`vtheta_samples=20` over ±0.8). `GoalAlign` would pull toward the local goal but was intentionally removed in fd4a955 because it conflicts with frontier-facing goal yaw inside XY goal tolerance; removing it makes the 180° start case visible. `RotationShimController` is Nav2's standard wrapper for exactly this DWB limitation: it rotates in place to the rough path heading before handing to DWB and can also take over final goal-heading rotation.
- **Cause / fix (5d3804b):** `controller_server.FollowPath` now uses `nav2_rotation_shim_controller::RotationShimController` with `primary_controller: dwb_core::DWBLocalPlanner`, `angular_dist_threshold: 0.785`, `forward_sampling_distance: 0.5`, `rotate_to_heading_angular_vel: 0.8`, `max_angular_accel: 1.0`, `max_cost_threshold: 254.0`, `simulate_ahead_time: 1.0`, `rotate_to_goal_heading: true`, `use_path_orientations: false`; DWB params/critics unchanged (GoalAlign still omitted, RotateToGoal retained). Updated `test_safety_config.py`; 71 pytest pass.
- **Next step / retest ID:** TEST-0056 — acceptance attempt 10 with commit 5d3804b.

### TEST-0056 — Acceptance attempt 10 seeds 11/22/33: RotationShim closed_loop stalled at 0.05 rad/s (FAIL: aborted)

- **Date (UTC):** 2026-12-23
- **Result:** FAIL (aborted to set `FollowPath.closed_loop: false` and rerun clean)
- **Commit:** 5d3804b (+cb5f5b0 docs). PBS jobs 22358 (seed 11), 22359 (seed 22), 22360 (seed 33; never started, held Q), domains 91/92/93, 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 10
- **Retest of:** TEST-0055
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept10-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc10s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** RotationShimController rotates in place at 0.8 rad/s to new path heading, then DWB drives; mission explores the warehouse.
- **Actual:** Jobs queued ~13 min behind other users; s11 started 00:36 UTC, s22 00:43 UTC, s33 stayed queued (canceled ~00:49 UTC). `controller_server` loaded `nav2_rotation_shim_controller::RotationShimController` and all 6 DWB critics; mission started s11 at 00:38 UTC. Robot remained at `(0,0)` rotating at only 0.04–0.05 rad/s: GT yaw `0 → -0.46 → -0.86 → -1.36 → -1.47` over sim 0–35 s; `/navsimu/cmd_vel_nav` was `linear.x=0, angular.z=0.05`; mission replaced goal 1 with `(3.55,-1.95)` at sim ~24 s; s11 had `TRACKING→LOST→TRACKING` twice during load spikes (`max_img_gap` ~0.3–0.6 s sim) and `Rotation Shim Controller was unable to find a goal point...` during the LOST frame, but recovered. Runtime parameters queried: `rotate_to_heading_angular_vel=0.8`, `max_angular_accel=1.0`, `angular_dist_threshold=0.785`, `forward_sampling_distance=0.5`, `closed_loop` default true. Live parameter override `ros2 param set /controller_server FollowPath.closed_loop false` on both running jobs immediately produced `cmd_vel_nav` `linear.x=0.5` and s11 moved to `(1.34,-0.22)` by sim 45.7 with yaw `-0.17`; s22 started rotating normally. All jobs canceled ~00:49 UTC and resubmitted clean as TEST-0057.
- **Evidence:** `runs/acceptance-accept10-s11/runs/*/{launch.log,ground_truth.csv,collisions.csv,clearpath_setup/worlds/warehouse_navsimu.sdf}`, `runs/acceptance-accept10-s11.stdout`; launcher test log `/tmp/ctrl_test.log`; live probes/session log.
- **Cause / diagnosis:** `RotationShimController::computeRotateToHeadingCommand` with default `closed_loop: true` reads the robot's current angular velocity from the `velocity` argument passed to `computeVelocityCommands`. Nav2 `controller_server` fills that from its `odom_topic` (default `/odom`); this stack has no `/odom` publisher (`bt_navigator` uses `/navsimu/localization/odometry`, and the adapter's odometry twist is zero), so current=0 every cycle and `std::clamp(0.8, 0 - 1.0*0.05, 0 + 1.0*0.05)` yields exactly 0.05 rad/s forever. This is the same missing `/odom` wiring noted earlier, now exposed by the shim.
- **Cause / fix (d33d9c3):** `nav2_params.yaml` `FollowPath.closed_loop: false` makes the shim ramp from its own `last_angular_vel_` (initialized to max → starts at 0.8 rad/s) instead of reading absent odometry; added assertion in `test_safety_config.py`; pytest 71 passed. Verified live via parameter override before canceling. Note: s11's brief LOST events are restored by adapter TF refresh and pause/resume; watch ATE/tracking losses in reruns.
- **Next step / retest ID:** TEST-0057 — acceptance attempt 11 with commit d33d9c3 (jobs 22361/22362/22363).

### TEST-0057 — Acceptance attempt 11 seeds 11/22/33: open-boundary frontier repeat trap (FAIL: aborted)

- **Date (UTC):** 2026-12-23
- **Result:** FAIL (aborted to retire zero-progress frontier clusters; all three rerun as TEST-0058)
- **Commit:** d33d9c3 (+bbe8ce5 docs). PBS jobs 22361 (seed 11), 22362 (seed 22), 22363 (seed 33), domains 91/92/93, 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 11
- **Retest of:** TEST-0056
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept11-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc11s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** Rotation shim rotates in place at 0.8 rad/s, DWB tracks paths, fixed mapper builds the warehouse map, mission explores to FINISHED with coverage ≥95%, 0 collisions, ATE ≤0.25 m.
- **Actual:** All three jobs ran (22361/22362 started 00:49, 22363 00:59); all booted, tracked (s11 6 transient LOST events during shared-node load at ~sim 130–200, 0 for s22/s33), logged startup keyframes, 0 collisions. Rotation shim worked: s11 yaw 0→-2.47 over ~4 sim s (0.8 rad/s) then drove 0.5 m/s to goal 1; s22/s33 similarly. Mapper healthy (s33 `/map` 13k occupied cells by sim 343; shelf faces occupied, interiors unknown; covered 72% of reference reachable free area). Coverage progressed from 33% at start to s11 0.5425 (sim 380→498 flat), s22 0.578 (sim 315→435 flat), s33 0.7199 (sim 343, still growing). s11 and s22 then looped forever on the same bottom-edge viewpoint: s11 repeated `Sending goal ... at (-5.95, -25.00) score=45.79 gain=45.95 d=0.30` (seq 27, 28, 29, 35…) and s22 repeated `(-4.45, -25.40) score=47.11 gain=47.25 d=0.20` every ~60 s wall; each completed (robot already within tolerance), settle waited, map free/occ cell counts unchanged (`315458/8636` at wall 02:52:30 and 02:54:15), and mission sent the identical goal again. Robot GT sat at `(-4.62,-25.09)` / `(-5.81,-24.74)`, just outside the reference map bottom edge (`y≥-25`) through the warehouse doorway gap (reference map wall open x≈-7…9, STL wall has matching opening); LiDAR rays into the open exterior return non-finite ranges, which the mapper ignores (standard; finite beams only), so unknown cells beyond the doorway persist and the planner's virtual scan keeps predicting ~47 m² gain. The same cluster is reselected because `detect_frontiers` still sees its free edge touching UNKNOWN and successful goals were never retired. Jobs killed ~02:56 UTC.
- **Evidence:** `runs/acceptance-accept11-s{11,22,33}/runs/*/{launch.log,ground_truth.csv,collisions.csv,clearpath_setup/worlds/warehouse_navsimu.sdf}`; live probes `runs/probe_{cov,map_region}.py` outputs in session log; reference map/STL wall opening check.
- **Cause / diagnosis:** Exploration assumes every frontier can eventually be observed from a reachable viewpoint; an open doorway into unbounded exterior violates that because no-return LiDAR beams (`inf`) neither mark free cells nor occupied endpoints, so the unknown region beyond remains unchanged after reaching the viewpoint. Virtual gain (`information_gain_m2`) raycasts through unknown and keeps reporting ~45–47 m²; since the map did not change, the same highest-score viewpoint is selected forever. Succeeded viewpoints were not added to the failure blacklist and frontier clusters had no exhausted state.
- **Cause / fix (361a055):** `frontier_core`: `GoalDecision.cluster_world_cells` records the world coordinates of the chosen cluster's free frontier cells; `detect_frontiers`/`choose_goal` accept an `ignored_frontier` boolean mask to exclude retired cells. `mission_core.goal_progress_sufficient(new_known_area_m2, predicted_gain_m2)` requires `max(0.25 m², 0.02 × predicted_gain)`. `mission_node` snapshots known map area (`FREE+OCCUPIED`) at goal dispatch, and on successful settle completion compares the increase; if the goal added too little area, it adds the viewpoint to the blacklist and retires all `cluster_world_cells` of that frontier (applied as `ignored_frontier` in every later `choose_goal` call), logging a warning with new vs predicted area. Legitimate goals add map area while approaching/settling and are unaffected; repeated open-boundary goals add 0 cells and are retired after one visit, after which planning continues with the next unexhausted frontier. Added tests `test_ignored_frontier_cells_retire_cluster` and `test_goal_progress_sufficient_rejects_zero_progress_void_frontier`; 73 pytest pass.
- **Next step / retest ID:** TEST-0058 — acceptance attempt 12 with commit 361a055 (jobs 22374/22375/22376).

### TEST-0058 — Acceptance attempt 12 seeds 11/22/33: open doorway exterior exploration and spawner fallback bug (FAIL: aborted)

- **Date (UTC):** 2026-12-23
- **Result:** FAIL (aborted to add 12 m no-frontier dead zones around zero-progress goals and fix fallback spawner)
- **Commit:** 361a055 (+5f817b6 docs). PBS jobs 22374 (seed 11), 22375 (seed 22), 22378 (seed 33; replacement for first seed-33 job 22376 which was SIGKILLed during startup at 03:15 UTC), domains 91/92/93, 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 12
- **Retest of:** TEST-0057
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept12-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc12s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** Three seeds explore the warehouse interior, retire any zero-progress open-boundary frontier clusters, reach ≥95% reference reachable-free coverage, zero collisions, save both maps, ATE ≤0.25 m, and terminate FINISHED.
- **Actual:** Heavy shared-node load (~190) made startup ~40 min; seed 33's first job lost twist_mux/controller_server to SIGKILL at 03:15 UTC and was resubmitted cleanly as job 22378 (seed 11/22 started missions ~03:29, seed 33 ~03:34). Seed 22's platform_velocity_controller failed to activate: `ensure_controllers.py` fallback invoked `spawner joint_state_broadcaster platform_velocity_controller`, the Jazzy spawner failed configuring already-active `joint_state_broadcaster` (`Controller already loaded, skipping load_controller` / `Failed to configure controller`) and exited before loading `platform_velocity_controller`; host diagnosis showed only joint_state_broadcaster active. I spawned `platform_velocity_controller` manually at 03:40 UTC (Loaded / Configured and activated) and seed 22 began driving. All three seeds then moved and mapped (0 collisions, 0 tracking losses): coverage reached s11 0.643, s22 0.590, s33 0.653 with correct occupied shelf faces/interiors unknown. s11 reached the open bottom doorway (`x≈2.5, y≈-25.1`): at goal 13 `(-4.95,-24.60)` the new progress check fired correctly (`added only 0.02 m2 (predicted 43.61 m2); marking 174 frontier cells exhausted`), but subsequent goals 14/15/16/17 went to `(4.05,-25.60)`, `(5.05,-25.75)`, `(2.55,-25.30)`, `(2.05,-25.20)` just outside/below the doorway and were considered productive because moving along the exterior strip cleared >0.9 m² of new free map cells outside the reference footprint. Reference coverage remained flat at 0.643 from sim ~436 to 572 while the uncovered reference map was the entire upper half (`y>~8` mostly `o` in probe map); s11 would waste the run mapping exterior instead of interior. All jobs killed ~05:26 UTC.
- **Evidence:** `runs/acceptance-accept12-s{11,22,33}/runs/*/{launch.log,ground_truth.csv,collisions.csv,clearpath_setup/worlds/warehouse_navsimu.sdf}`, `runs/acceptance-accept12-s33.stdout`; probes `runs/probe_{cov,covmap,unknown_comp}.py`; session log.
- **Cause / diagnosis:** (1) The first retirement fix only removed the current connected free-cell frontier cluster. At an open doorway into unbounded exterior, moving along the threshold exposes new free cells/exterior unknown, creating fresh frontier clusters; each small exterior step adds known cells and passes the `max(0.25 m², 0.02·gain)` productivity test, while reference interior coverage stops advancing. (2) `ensure_controllers.py` passed all required controllers to one spawner call; an already-active controller causes Jazzy spawner configure failure and aborts the invocation before the missing controller is loaded.
- **Cause / fix:** `6c96975` `ensure_controllers.py` now computes `missing_controllers(state)` and runs the fallback spawner only for non-active controllers (`fallback_command`), with `test_ensure_controllers.py`; 74 tests pass at that commit. `cd18204` adds `dead_zones` support in `frontier_core.generate_viewpoints`/`choose_goal` (viewpoints within a zone radius skipped) and in `mission_node`: when a settled goal adds too little known area, append `(x, y, sensor_range_m=12 m)` as a no-frontier dead zone in addition to retiring the cluster cells; mission logs the zone; `test_dead_zone_removes_viewpoints` added; 75 tests pass. Attempt 13 launched as jobs 22459/22460/22461 on commit `cd18204` (with 6c96975 spawner fix).
- **Next step / retest ID:** TEST-0059 — acceptance attempt 13 with commit cd18204.

### TEST-0059 — Acceptance attempt 13 seeds 11/22/33: invalid-viewpoint doorway loop (FAIL: aborted)

- **Date (UTC):** 2026-12-23
- **Result:** FAIL (aborted to retire cluster/zone when a goal fails `viewpoint became invalid`; rerun clean as TEST-0060)
- **Commit:** cd18204 (+5a0669b docs). PBS jobs 22459 (seed 11), 22460 (seed 22), 22461 (seed 33), domains 91/92/93, 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 13
- **Retest of:** TEST-0058
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept13-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc13s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** All three seeds explore the interior (including upper half), door void retired by dead zones, coverage ≥95%, FINISHED, 0 collisions, both maps saved, ATE ≤0.25 m.
- **Actual:** All 3 booted (node load ~335 at 06:00; ~40 min boot) and ran cleanly (0 collisions; s22 two transient tracking losses recovered; s11/s33 0 losses). Coverage progressed: s11 0.4039→0.4911→0.6179→0.7256 (sim 327→414→508→619; flat at 0.7259 at sim736), s22 0.4346→0.5768→0.7607→0.7748 (sim 381→471→569→775), s33 0.4378→0.6334→0.7443→0.8235 (sim 152→253→352→549). s11 then reached the open bottom doorway again. Goals 10/11/12/13/14 at `(2.55,-24.65)`, `(1.55,-24.50)`, `(2.55,-24.55)`, `(8.55,-25.15)`, `(6.55,-25.15)` all had high predicted gain 44–50 m² but failed with `viewpoint became invalid` (or sat until clearance was lost) before `_complete_success`, so the zero-progress retirement path never ran; each failure only blacklisted the 1 m viewpoint. s11 coverage stayed flat at 0.7259 for ~2 min sim (08:00–08:29 UTC) while repeating doorway candidates. s22/s33 were still making progress but all jobs killed ~08:30 UTC for the fix.
- **Evidence:** `runs/acceptance-accept13-s{11,22,33}/runs/*/{launch.log,ground_truth.csv,collisions.csv}`; live `probe_cov.py` outputs in session log.
- **Cause / diagnosis:** Zero-progress detection was only on successful settle completion. Near the exterior boundary, clearance/map churn invalidates the chosen viewpoint (`_maybe_reconsider_active` → `_fail_active_goal(reason='viewpoint became invalid')`) before Nav2 reaches it, so the goal never completes; `_fail_active_goal` added only a 1 m blacklist entry and did not retire the frontier cluster or a dead zone. Mission then walked around the doorway trying slightly different viewpoints indefinitely.
- **Cause / fix (d6c1a2b):** `mission_node._fail_active_goal` for `reason == 'viewpoint became invalid'` now also adds the active decision's `cluster_world_cells` to `dead_frontier_cells`, appends a `sensor_range_m` (12 m) `dead_zones` entry at the invalid viewpoint, and logs the retired count/zone. Other failure reasons keep the previous 1 m blacklist behavior. 75 pytest pass. Attempt 14 launched as jobs 22509/22510/22511 on commit d6c1a2b.
- **Next step / retest ID:** TEST-0060 — acceptance attempt 14 with commit d6c1a2b.

### TEST-0060 — Acceptance attempt 14 seeds 11/22/33: completing exterior-strip goals bypass zero-progress retirement (FAIL: aborted)

- **Date (UTC):** 2026-12-23
- **Result:** FAIL (aborted to detect open boundaries from INF LiDAR beams; rerun clean as TEST-0061)
- **Commit:** d6c1a2b (+6b687f1 docs). PBS jobs 22509 (seed 11), 22510 (seed 22), 22511 (seed 33), domains 91/92/93, 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 14
- **Retest of:** TEST-0059
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept14-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc14s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** Dead-zone/zero-progress retirement keeps all seeds inside the warehouse, covers ≥95% of the reference reachable area, and finishes cleanly with 0 collisions, saved maps, ATE ≤0.25 m.
- **Actual:** Startup took ~45 min under node load ~293 (jobs started 08:30 UTC, missions moving from ~09:20). All three seeds ran with 0 collisions and 0 tracking losses; coverage at 10:01 UTC was s11 0.563 (sim 252), s22 0.558 (sim 462), s33 0.525 (sim 303). At 10:31 UTC s22 was healthy at 0.637 (sim 563), zones=3, and by 10:40 reached 0.689 (sim 591). s11 (sim 371, coverage 0.669) and s33 (sim 407, coverage 0.609) reached the bottom open doorway; s11 goals 10–12 at `(4.55,-24.45)`, `(-1.95,-24.35)`, `(-3.5,-24.6)` and s33 goals 7–8 at `(-6.95,-25.15)`, `(-5.45,-25.05)` were high-gain doorway/exterior viewpoints. Live scans showed 365/720 (50.7%) and 389/720 (54.0%) non-finite INF beams vs ~13/720 (1.8%) at the interior start; robot centers reached `y=-24.95`/`-25.0` (at/below the doorway threshold). The actions completed (`Goal seq=14 reached; settling…`) rather than failing invalid, and because each short exterior move still cleared >0.9 m² of outside-reference free cells, `goal_progress_sufficient` passed (zones=0 on s11); s11 then targeted `(3.55,-25.95)` and s33 `(-5.45,-25.05)`. Coverage on s11 was not advancing inside (0.621 at sim 405; it had been 0.669 at sim 371) while exterior cells grew. Jobs killed ~10:43 UTC.
- **Evidence:** `runs/acceptance-accept14-s{11,22,33}/runs/*/{launch.log,ground_truth.csv,collisions.csv}`; live probes `runs/probe_{cov,scanstat}.py` and session log.
- **Cause / diagnosis:** The zero-progress and invalid-viewpoint retirement triggers only see map-area delta or failure. Along the doorway exterior, motion itself clears a thin strip of outside free cells (not in the reference footprint), so map-area delta stays above threshold and goals succeed, keeping the mission from ever declaring the region unproductive. The unambiguous sensor signature of the open exterior is the LiDAR INF-beam fraction: interior scans have ≤~25% INF (25 m range vs 50 m diagonal; measured 1.8% at start), while at the doorway/exterior 50–54% of beams have no return.
- **Cause / fix (5ffead2):** `mission_core.nonfinite_beam_fraction(ranges)` computes the INF/NaN fraction; `mission_node` subscribes reliably to `/navsimu/scan` (`scan_topic`) and tracks the latest fraction/timestamp. If a recent scan has fraction ≥ `open_boundary_beam_fraction: 0.35` (`navsimu.yaml`), `_maybe_note_open_boundary_zone` adds a `sensor_range_m` (12 m) dead zone + blacklist at the robot pose once (not repeated if already inside a zone), logging `Open boundary at robot ... INF beams; adding ... no-frontier zone`. This runs in `_maybe_plan`, `_maybe_reconsider_active`, and `_complete_success`; an active goal whose viewpoint falls in a dead zone is failed via `viewpoint in dead zone`, so exterior goals are cancelled and all future viewpoints within 12 m are skipped. Added `test_nonfinite_beam_fraction_flags_open_boundary`; 76 pytest pass. Attempt 15 launched as jobs 22565/22566/22567 on commit 5ffead2.
- **Next step / retest ID:** TEST-0061 — acceptance attempt 15 with commit 5ffead2.


### TEST-0090 — Pure-logic checks for known warehouse envelope clipping

- **Date (UTC):** 2026-12-23
- **Result:** PASS (pure-logic/config checks only; not runtime-validated)
- **Commit:** 8e35d19 (code on `build/foundation`)
- **Host:** Windows authoring host, repo-local `.venv` Python 3.14.3 (not the runtime host; no ROS 2, Gazebo, cuVSLAM, or Nav2 executed)
- **Plan area / phase:** User-directed boundary constraint for Tasks 3/5/4-config (known warehouse envelope)
- **Retest of:** TEST-0003 baseline (76 tests); adds 5 tests
- **Command / check:** `.\.venv\Scripts\python -m pytest -q`; `.\.venv\Scripts\python -m compileall -q navsimu_ws/src scripts`; YAML parse of all 8 files in `navsimu_ws/src/navsimu_bringup/config`
- **Expected:** All pure-logic tests pass; code compiles; config YAML parses.
- **Actual:** `81 passed in 1.33s`, exit code 0; `compileall` exit 0; `yaml OK 8 files`.
- **Evidence:** Session output above. New/changed tests:
  - `test_warehouse_bounds_validation_and_contains` — finite, ordered bounds; inclusive containment; 30.2 x 50.2 m dimensions.
  - `test_clip_occupancy_to_bounds_marks_outside_occupied` — cells outside envelope become OCCUPIED, interior free/unknown preserved, input unchanged.
  - `test_known_area_within_bounds_ignores_clipped_exterior` — artificial exterior occupancy does not inflate known-area progress accounting.
  - `test_clip_planning_grid_to_bounds_removes_exterior_frontiers` — clipping removes exterior frontiers, gives zero exterior information gain, returns no goal, and leaves the original grid unchanged.
  - `test_warehouse_envelope_is_set_identically_for_mapper_and_mission` — mapper.yaml and navsimu.yaml bounds match the warehouse frame (`x in [-15.1, 15.1]`, `y in [-25.0, 25.2]`).
- **What the change does:** `WarehouseBounds` + `clip_occupancy_to_bounds` are applied to published `/map` in `occupancy_mapper` (so Nav2's global costmap cannot plan outside the building) and to the mission planning grid as defense in depth. No interior shelves, room layout, or reference map are exposed to any robot-stack node; only the building envelope rectangle from config is known.
- **Not runtime-verified:** Cluster accept runs, mapper node `/map` behavior, Nav2 geofence enforcement, and possible interaction with the INF-beam dead-zone detector still require the Ubuntu cluster run (next acceptance attempt).
- **Cause / fix:** none (feature requested by user after TEST-0060 open-doorway failure).
- **Next step / retest ID:** Run on the cluster host after pulling `build/foundation`; log a new acceptance ID and check three seeds pass; if the INF dead zone suppresses legitimate interior viewpoints within 12 m of a doorway, tune/remove it now that the envelope clip bounds exterior explorations.

### TEST-0061 — Acceptance attempt 15 seeds 11/22/33: localization-loss recovery window expired under load (FAIL: s22 FAILED_SAFE)

- **Date (UTC):** 2026-12-23
- **Result:** FAIL (s22 `FAILED_SAFE`; fixed recovery window to 60 simulated seconds and rerun; attempt 16 canceled during startup to merge origin commits)
- **Commit:** 5ffead2 (+4771bf6 docs). PBS jobs 22565 (seed 11), 22566 (seed 22), 22567 (seed 33), domains 91/92/93, 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 15
- **Retest of:** TEST-0060
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept15-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc15s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** All three seeds survive load-induced localization gaps within the recovery window, block exterior exploration via INF-beam zones + warehouse envelope, reach ≥95% coverage, FINISHED with 0 collisions, maps saved, ATE ≤0.25 m.
- **Actual:** GPU node load spiked to ~377 during startup/mission; missions started slowly (s11 sim 395, s22 580, s33 192 at 11:43 UTC), 0 collisions. Under the load, s11 accumulated 32 transient `TRACKING→LOST→TRACKING` events (each recovered) and s22 10 events. s22 entered `PAUSE_RECOVERY` (loss #10) at 1798026439.87 wall time; `cuvslam_adapter` logs show `max_img_gap=0.894` sim s, `track_none=0`, `rgb_drop=0`, `imu_wait_timeouts=5`, and adapter `LOST→TRACKING` finally at 1798026619.94 wall — 180 s wall / ~10.8 sim s later. The mission's 10 s simulated recovery window expired at 1798026597.36 (`Localization did not recover within the window; ending safely`), saved both maps (`occupancy=True cuvslam=True`, `sim_duration_s=95.1`, `known_free_area_m2=532.638`, `tracking_losses=10`, path 17.275 m) and entered `FAILED_SAFE`; the adapter recovered 1.3 sim s after the window. Cluster launch shut down on mission exit; job 22566 ended. While diagnosing, I committed `c76465d` (`recovery_window_s: 10.0 → 60.0`); fetch revealed origin/build/foundation had advanced with collaborator commits `8e35d19` (clip map and planning to known warehouse envelope 30.2×50.2 m, 81 tests) and `57012da` (TEST-0090 log). I rebased the recovery change onto origin as `d151832`, resolved no conflicts, confirmed 81 pytest pass, and pushed `d151832`. Attempt 16 jobs 22578–22580 were launched briefly from the pre-rebase tree and canceled during startup; attempt 17 resubmitted with the merged tree.
- **Evidence:** `runs/acceptance-accept15-s{11,22,33}/runs/*/{launch.log,ground_truth.csv,collisions.csv,summary.json,report.json}`; `runs/acceptance-accept15-s22/runs/*/summary.json` (`exit_reason=FAILED_SAFE`, maps saved true); `git log` for rebase `d151832`; 81 pytest pass.
- **Cause / diagnosis:** The localization adapter marks LOST when incoming pose age exceeds 0.5 sim s; extreme host contention caused cuVSLAM input stalls up to 0.894 sim s and LOST periods lasting ~10.8 sim s before frames resumed and tracking recovered. Mission `recovery_window_s=10.0` measured in simulated seconds expired just before recovery, aborting an otherwise healthy run. Increasing the window (still simulated-time, still safe in-place-only recovery capped at 90° with collision monitor gating) tolerates load stalls.
- **Cause / fix (`d151832`, rebased onto `8e35d19`/`57012da`):** `navsimu.yaml mission_node.recovery_window_s: 10.0 → 60.0` with comment. Also merged origin warehouse envelope clipping (`WarehouseBounds`/`clip_occupancy_to_bounds`, mapper `/map`, planning grid, mission known-area within bounds, 5 new tests) and collaborator TEST-0090 log; 81 tests pass. Attempt 17 launched as jobs 22581/22582/22583 on `d151832`.
- **Next step / retest ID:** TEST-0062 — acceptance attempt 17 with commit d151832.

### TEST-0062 — Acceptance attempt 17 seeds 11/22/33: cuVSLAM VO jumps at flat solid shelf box (FAIL: aborted)

- **Date (UTC):** 2026-12-23
- **Result:** FAIL (aborted to add feature texture to solid shelf/barrier visuals; rerun clean as TEST-0063)
- **Commit:** d151832 (+33decaf docs; merged origin envelope clip 8e35d19/57012da and 60 s recovery). PBS jobs 22581 (seed 11), 22582 (seed 22), 22583 (seed 33), domains 91/92/93, 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 17
- **Retest of:** TEST-0061
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept17-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc17s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** With envelope clipping, INF zones, recovery 60 s, and spawner fix, all three seeds stay inside the warehouse, keep cuVSLAM pose error <0.25 m ATE, cover ≥95% reference reachable area, save both maps, 0 collisions, FINISHED.
- **Actual:** All 3 booted after ~25 min; ensure_controllers cleanly loaded both controllers on s33 (fix 6c96975 verified). Missions ran with 0 collisions, 0 tracking losses; coverage at 14:26 UTC: s11 0.684 at sim463, s22 0.488 at sim445 (stalled since sim296), s33 0.556 at sim438. s11/s33 cuVSLAM only logged map-side loop-closure jumps (1 each, vo_jumps=0). s22 cuVSLAM logged **8 VO pose jumps** at sim t=235.62–260.04, speeds 4.01–4.64 m/s (robot max 0.5 m/s; `vo_jumps=6, map_jumps=7` in diagnostics) while passing `(8.86, 7.06)` yaw ~1.8 facing the `shelf_big_3` south face (`y=7.95`) from ~0.9 m. Pose estimate vs GT diverged to ~0.4 m at t235, ~2.2 m by t452: `/navsimu/localization/slam_pose` `(4.021,-1.477,-0.299)` vs GT `(5.791,-2.617,-0.042)`; local plan/odom showed same offset; robot stuck at GT `(5.79,-2.62)` with DWB ±0.042 rad/s because global plan start `(4.0,-1.5)` no longer matched the true robot position. s22 would fail ATE gate and never finish; s11/s33 still healthy but config/material fix requires clean rerun, so jobs canceled ~14:31 UTC.
- **Evidence:** `runs/acceptance-accept17-s{11,22,33}/runs/*/{launch.log,ground_truth.csv,collisions.csv}`; adapter logs `pose jump at t=235.62 ... vo_speed=4.01`, etc.; live probes `probe_{poseerr,planpts,localplan,cov}.py` session log.
- **Cause / diagnosis:** `solid_visuals.py` added the shelf/barrier visual boxes with one flat grey `<material>` (ambient/diffuse 0.45 0.45 0.5). Upstream shelf/barrier meshes provided visual texture for the RGB-D camera; when the robot drove close to the blank solid box, the camera image was nearly featureless and cuVSLAM RGB-D odometry produced an impossible-speed pose jump that persisted as a 2 m localization offset (SLAM follows VO). Other seeds had not yet made a close-up blank-face pass. LiDAR needs the solid box (TEST-0053), so the visual must stay but provide trackable visual features.
- **Cause / fix (`8dc67c2`):** `solid_visuals.write_feature_texture(path, 128, 64)` writes a deterministic high-contrast checker+noise RGB PNG (pure stdlib zlib/struct); `_visual_xml` uses SDF PBR `<material><pbr><metal><diffuse_map>file://...png</diffuse_map><roughness>0.85</roughness><metalness>0.0</metalness></metal></pbr></material>` on every solid box; `sim.launch.py` writes the texture next to the patched world in each run's `clearpath_setup/worlds/` and passes its URI; added `test_feature_texture_png_and_pbr_map`; 82 pytest pass. Attempt 18 launched as jobs 22587/22588/22589 on commit 8dc67c2.
- **Next step / retest ID:** TEST-0063 — acceptance attempt 18 with commit 8dc67c2.

### TEST-0063 — Acceptance attempt 18: wrong SDF PBR texture element (`diffuse_map` vs `albedo_map`) (FAIL: aborted in startup)

- **Date (UTC):** 2026-12-23
- **Result:** FAIL (aborted during startup; fixed element name and rerun as TEST-0064)
- **Commit:** 8dc67c2 (+2cd588a docs). PBS jobs 22587/22588/22589, domains 91/92/93, 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 18
- **Retest of:** TEST-0062
- **Command / check:** `qsub ... RUN_TAG=accept18-s<S> ... run_acceptance_gpu.pbs`.
- **Expected:** PBR diffuse texture loads on solid shelf/barrier visual boxes and gives the RGB-D camera trackable features.
- **Actual:** Jobs booting slowly under node load ~308; generated world contained 42 `diffuse_map` elements and the texture PNG; Gazebo log showed `Warning [Utils.cc:132] [.../visual[@name="shelf"]/material/pbr/metal/diffuse_map]: XML Element[diffuse_map], child of element[metal], not defined in SDF` (metal workflow uses `albedo_map`, not `diffuse_map`), so the texture was ignored and the boxes would remain flat grey. Canceled in startup (~15:02 UTC) before missions ran.
- **Evidence:** `runs/acceptance-accept18-s11/runs/*/launch.log` warning lines; `runs/.../clearpath_setup/worlds/warehouse_navsimu.sdf` line 288.
- **Cause / fix (`0eae2ad`):** Rename `<diffuse_map>` to `<albedo_map>` under `<pbr><metal>`; test asserts `<albedo_map>` present and `<diffuse_map>` absent; 82 pytest pass. Attempt 19 launched as jobs 22591/22592/22593.
- **Next step / retest ID:** TEST-0064 — acceptance attempt 19 with commit 0eae2ad.

### TEST-0064 — Acceptance attempt 19 seeds 11/22/33: periodic checker texture causes cuVSLAM visual drift (FAIL: aborted)

- **Date (UTC):** 2026-12-23
- **Result:** FAIL (aborted to replace periodic checker textures with unique non-periodic per-box textures; rerun clean as TEST-0065)
- **Commit:** 0eae2ad (+a8909e1 docs; renderer e28c452 added at 16:37 after jobs launched). PBS jobs 22591 (seed 11), 22592 (seed 22), 22593 (seed 33), domains 91/92/93, 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 19
- **Retest of:** TEST-0063
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept19-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc19s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33.
- **Expected:** Textured solid boxes give cuVSLAM RGB-D enough features for accurate long-run localization (ATE ≤0.25 m), while envelope/INF zones keep exploration inside and three seeds finish with ≥95% coverage, 0 collisions, both maps saved.
- **Actual:** All 3 seeds booted and ran with 0 collisions; generated worlds contained 21 `<albedo_map>` PBR tags and zero SDF warnings; live camera frame confirmed textured shelf faces (and periodic vertical checker stripes on the close-up rack). No VO pose jumps (`vo_jumps=0` all seeds; s11 2 and s33 3 map-only loop-closure jumps, s22 0). However live `/navsimu/localization/slam_pose` vs ground truth at sim ~360–512 s showed drifting/wrong localization: s11 at t=512.29 GT `(-8.118,-23.072)` slam `(-7.290,-22.876)` err **0.851 m** while vo `(-8.072,-22.910)` err 0.169 m (SLAM loop-closure jumps at t=466.85/503.45 with map_speed 9.79/15.76 m/s); s22 t=444.54 GT `(-13.956,-16.347)` slam=vo `(-13.848,-16.675)` err **0.345 m**; s33 t=359.54 GT `(8.640,-9.277)` slam `(8.853,-8.976)` err 0.369 m, vo `(9.095,-8.206)` err **1.164 m**. Coverage at 17:34 UTC ~57.5%/60.7%/55.9% at sim 508/441/357; under load s11 had 46 transient LOST events (all recovered within new 60 s window), s22 6, s33 2. These errors already exceed the 0.25 m ATE gate and would worsen over 1800 s, so jobs canceled ~17:38 UTC. Also committed offline renderer `scripts/render_replay.py` + harness integration (`e28c452`, 84 tests) during the run, producing required `map.png` and `replay.mp4` outputs.
- **Evidence:** `runs/acceptance-accept19-s{11,22,33}/runs/*/{launch.log,ground_truth.csv,collisions.csv,clearpath_setup/worlds/warehouse_navsimu.sdf}`; `runs/live_camera.png` camera frame; live probes `probe_{poseerr,vopose,cov}.py` session log; cue `pose jump`/`cuVSLAM input` lines; `git show e28c452`.
- **Cause / diagnosis:** `solid_visuals` generated one 128×64 periodic checker PNG and applied the same repeating pattern to every shelf/barrier visual box. Camera frame showed regular vertical checker stripes on the close-up rack and identical pattern on every box; periodic/identical visual structure causes ambiguous feature correspondences in cuVSLAM RGB-D tracking, giving odometry drift (~0.3–1.2 m over 360–510 s) and wrong SLAM loop-closure corrections (e.g., s11 0.85 m map error vs 0.17 m VO). Flat grey boxes avoided drift but caused catastrophic VO jumps on close-up (TEST-0062); periodic checker fixes jumps but aliases; need unique non-periodic texture per object.
- **Cause / fix (`02a32ad`):** `solid_visuals.py`: replaced checker with `_texture_rgb(seed)` generating 128×128 unique non-periodic random colored blocks + small speckles + per-pixel noise; `write_feature_textures(directory, count=24)` writes 24 unique textures; `add_solid_shelf_visuals(..., texture_uris=...)` assigns a different texture URI per included shelf/barrier (modulo count); `sim.launch.py` generates the 24 PNGs into each run's `clearpath_setup/worlds/` and passes URIs. Test updated to require two different texture files/URIs. 84 pytest pass. Attempt 20 launched as jobs 22596/22597/22598.
- **Next step / retest ID:** TEST-0065 — acceptance attempt 20 with commit 02a32ad.

### TEST-0065 — Acceptance attempt 20 seeds 11/22/33: final run (FAIL: coverage and localization gates)

- **Date (UTC):** 2026-12-23/24 (jobs started 2026-12-23 17:38 UTC; completed 2026-12-24)
- **Result:** FAIL (all seeds FINISHED/0 collisions/maps saved/map+replay produced, but coverage <95% and ATE >0.25 m; `v0.1.0` not tagged)
- **Commit:** 02a32ad (unique 24-texture PBR shelf visuals) + e28c452 (map/replay renderer + harness artifact gate) + bf4078d docs. PBS jobs 22596 (seed 11), 22597 (seed 22), 22598 (seed 33), domains 91/92/93, 1 cpu / 1 gpu / 16 GB each.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** Task 8 acceptance seeds 11/22/33 attempt 20 (final run per user)
- **Retest of:** TEST-0064
- **Command / check:** `qsub -l select=1:ncpus=1:ngpus=1:mem=16gb -v RUN_TAG=accept20-s<S>,SEEDS=<S>,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=9<S>,NAVSIMU_GZ_PARTITION=navsimu_gpu_acc20s<S> ... scripts/cluster/run_acceptance_gpu.pbs` for S=11/22/33; evaluator `ros2 run navsimu_eval evaluate <run_dir> --reference ... --robot-radius 0.35 --min-coverage 0.95 --max-ate-rmse 0.25`.
- **Expected:** Three seeds pass all hard gates: FINISHED, coverage ≥95% of reference reachable free area, 0 collisions, both maps saved/loadable, ATE RMSE ≤0.25 m, plus required map.png/replay.mp4 deliverables.
- **Actual:** All three seeds reached `FINISHED`, saved both maps, had 0 collisions, and produced `map.png` + `replay.mp4` via the acceptance harness. Gate results:
  - **seed 11:** FINISHED, sim 772.899 s, path 276.735 m, coverage **0.641771** (fail <0.95), ATE RMSE **0.619611 m** (fail >0.25), collisions 0, tracking losses 5, maps occupancy/cuvslam true; jump warnings 6 (VO jumps 0; map loop-closure corrections).
  - **seed 22:** FINISHED, sim 1350.0 s, path 431.023 m, coverage **0.824534** (fail), ATE RMSE **0.782785 m** (fail), collisions 0, tracking losses 62, maps both true; 38 jump warnings (2 VO jumps, many map corrections under extreme shared-node load).
  - **seed 33:** FINISHED, sim 937.101 s, path 319.557 m, coverage **0.818763** (fail), ATE RMSE **0.395428 m** (fail), collisions 0, tracking losses 11, maps both true; 7 map-side jump warnings (VO jumps 0).
  - Occupancy/map scores: occupied F1 0.096/0.125/0.077; true positives 1526/1693/1337; reachable_free_cells 433669.
- **Evidence:** `runs/acceptance-accept20-s{11,22,33}/runs/*/{launch.log,map.pgm,map.yaml,map.png,replay.mp4,summary.json,report.json,trajectory.csv,cuvslam_map,collisions.csv,ground_truth.csv}`; archived required outputs under `docs/acceptance/attempt20/seed{11,22,33}/` with `docs/acceptance/attempt20/README.md` and native-map checksums. Renderer verified on all three final runs and inside the harness (`render.log`).
- **Cause / diagnosis:** (1) Coverage plateaued below 95% because the 12 m no-frontier dead zones (added for invalid/zero-progress viewpoints) retired large perimeter regions (zones counts 2/5/4 on s11/s22/s33); probe coverage maps showed unexplored left strip/top-left/top pockets, and goals in those zones were skipped even though they included legitimate reachable frontier cells. (2) Long-run localization ATE exceeded 0.25 m: live pose checks at ~500 s were centimetre-accurate after the unique texture fix, but over 770–1350 sim s under shared-node stalls and loop closures the map pose accumulated 0.40–0.78 m error (map-side jumps dominate; s22 also had 2 VO jumps and 62 transient tracking losses). (3) The acceptance harness default `--robot-radius 0.35` expands reachable mask to 433,669 cells vs probe radius 0.45 (412,993), further lowering measured coverage.
- **Not completed / remaining work:** `v0.1.0` intentionally not tagged; no new runs started after attempt 20 per user instruction. Remaining fixes would be: tune dead-zone radius/scope or retire only the specific open-boundary unknown component (not valid perimeter frontiers), and add long-run cuVSLAM drift/loop-closure handling (or improved SLAM settings/validation) to keep ATE ≤0.25 m for 1800 s, then rerun three clean seeds.
- **Next step / retest ID:** none started (final run for now).

### TEST-0066 — Recovery A1–A3: coverage diff, cluster-only retirement, physical footprint radius (PASS: pure logic/offline)

- **Date (UTC):** 2026-12-24
- **Result:** PASS (pure-logic/config checks and offline attempt-20 diagnostic; not runtime acceptance)
- **Commit:** 29ca0b0 plan docs base; A1–A3 code/config in the working-tree commit containing this entry.
- **Host:** login node `jiit-master`, repo-local Pixi Python 3.12 (no ROS/Gazebo/cuVSLAM execution for this check)
- **Plan area / phase:** `docs/plan-acceptance-recovery.md` Workstream A Tasks A1–A3
- **Command / check:** `pixi run python -m pytest -q`; `pixi run python scripts/coverage_diff.py docs/acceptance/attempt20/seed{11,22,33} --robot-radius 0.35 --out runs/coverage-diag/seed*-r0.35.json` and with `--robot-radius 0.45`.
- **Expected:** Coverage diagnostic finds the missed components; radial dead-zone API/config removed with cluster-only retirement and regression tests; robot physical radius measured from generated URDF collision geometry; all tests pass.
- **Actual:**
  - `coverage_diff.py` on archived attempt-20 maps found large missed areas inside the retired dead-zone regions: seed 11 top half 334.12 m² (bbox `[-14.65,14.60]×[5.75,24.85]`) of 388.38 m² missed; seed 22 left strip 87.95 m² (`[-14.50,-6.40]×[-24.65,-1.80]`) and top-left 43.79 m² (`[-14.50,-3.95]×[17.25,24.85]`) of 190.24 m² missed; seed 33 bottom strip 188.32 m² (`[-14.50,14.70]×[-24.65,-11.60]`) of 196.49 m² missed. Radius 0.45 gave the same component structure and ~3–8 m² smaller missed area (start-error difference only). Decision gate: missed areas are unexplored regions adjacent to retired/dead-zone circles, so no stop condition triggered.
  - A2: removed `dead_zones`/`open_boundary_beam_fraction` runtime/config and mission scan subscription; added `mission_core.goal_retirement` pure helper; `_fail_active_goal(viewpoint became invalid)` and zero-progress `_complete_success` now retire only the cluster's specific frontier cells plus 1 m blacklist point; removed `dead_zones` API from `frontier_core`; envelope clip unchanged. New tests: `test_goal_retirement_has_no_radial_zone`, `test_cluster_retirement_keeps_nearby_interior_goal`; config assertion `open_boundary_beam_fraction`/`dead_zones` absent.
  - A3: xacro-expanded generated J100 `robot.urdf.xacro`; parsed all collision geometry link transforms. Max horizontal radius about `base_link` = **0.3092 m** at wheel corners `(±0.229, ±0.208) m` (chassis box corner 0.261 m; camera 0.15 m; LiDAR 0.042 m; front/rear fenders have no collision geometry). Acceptance harness default `--robot-radius` updated `0.35 → 0.31`; reference README records measurement and `433,669` reachable cells (ceil(0.31/0.05)=7 cells, same mask as 0.35); evaluator tests updated to 0.31; perfect-map coverage test still passes.
  - `pytest -q`: **86 passed in 1.75s**; `scripts/coverage_diff.py` compiles/runs; XML xacro parse succeeded.
- **Evidence:** `runs/coverage-diag/seed{11,22,33}-r{0.35,0.45}.{json,txt}`, `runs/coverage-diag/seed11-r0.35.txt` top components; `navsimu_ws/src/navsimu_eval/navsimu_eval/metrics.py::missed_reachable_components`; `scripts/coverage_diff.py`; `navsimu_ws/src/navsimu_explorer/test/test_{frontier_core,mission_core}.py`; `navsimu_ws/src/navsimu_eval/reference/README.md`; `/tmp/opencode/j100.urdf` parsed geometry.
- **Next step / retest ID:** TEST-0067 — Task A4 single diagnostic seed (seed 11) with cluster-only retirement and sequential/dedicated GPU run.

### TEST-0067 — Recovery A4 single diagnostic seed 11 (FAIL: INCOMPLETE; coverage 82.2%, ATE 1.925 m, save timeout)

- **Date (UTC):** 2026-12-24
- **Result:** FAIL (INCOMPLETE at simulated deadline; coverage/localization/maps gates failed; diagnostic only)
- **Commit:** 9ef9e98 (A1–A3) + 08b6a80 (B2 tooling). PBS job 22696 (single job, 3 CPUs/1 GPU because GPU node had 3 free CPUs; no other NaviSimu jobs), domain 84, partition navsimu_gpu_reca4s11.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100
- **Plan area / phase:** `docs/plan-acceptance-recovery.md` Task A4 (Workstream A recovery check)
- **Command / check:** `qsub -l select=1:ncpus=3:ngpus=1:mem=16gb -v RUN_TAG=accept-rec-a4-s11,SEEDS=11,TIME_LIMIT=1800,TIMEOUT_S=40000,NAVSIMU_ROS_DOMAIN_ID=84,NAVSIMU_GZ_PARTITION=navsimu_gpu_reca4s11 scripts/cluster/run_acceptance_gpu.pbs`; evaluator default radius now 0.31.
- **Expected:** FINISHED, 0 collisions, maps saved, coverage ≥95%, ATE ≤0.25 m, required map/replay outputs.
- **Actual:** `INCOMPLETE` at simulated deadline (`sim_duration_s=2081.1`, 1800 s deadline + ~281 s in SAVE); 0 collisions; occupancy map saved/loadable (`map.png`/`replay.mp4` produced); **cuvslam map save timed out** at 1200 s wall (471 MB `data.mdb`; `cuvslam_error="save_map timed out after 1200.0s"`). Coverage **0.822182** (<0.95) with occupied F1 0.0121; missed components: east strip x∈[9.05,14.60],y∈[5.25,24.75] 63.27 m²; x∈[3.90,14.65],y∈[-14.30,3.85] 51.54 m²; x∈[2.00,4.35],y∈[-23.10,-6.10] 20.02 m²; plus lower-east 12.68/11.73 m². Localization **ATE RMSE 1.924917 m** (>0.25), tracking losses 34, 31 pose-jump warnings (`vo_jumps=3`, `map_jumps=30`), map pose drifted from VO by ~4.5 m at end (`vo=(-4.693,16.929) vs map=(-9.14,15.266)`), `max_img_gap=3.558 s`, 63 RGB drops/0 depth drops, 61500 frame pairs. Radial dead zones were removed (`blacklisted_viewpoints` 22 ordinary 1 m entries, no zones). Zero-second save waits diagnosed simultaneously.
- **Evidence:** `runs/acceptance-accept-rec-a4-s11/runs/acceptance-20261224T115924Z-seed11/{launch.log,summary.json,report.json,map.pgm,map.yaml,map.png,replay.mp4,cuvslam_map/data.mdb}`; `runs/coverage-diag/recovery-a4-seed11-r0.31.json`; `runs/acceptance-accept-rec-a4-s11.stdout`; 88 pytest pass.
- **Cause / diagnosis:** Cluster-only retirement improved coverage from 64% to 82% but 1800 s was still exhausted before the east-side interior was covered; ATE is dominated by long-run SLAM map-pose jump/drift (30 map jumps, VO drift only 3 jumps survive, map-vs-VO separation ~4.5 m), confirming B2 replay/planar-constraint work is needed; 471 MB DB save exceeded hard-coded 1200 s wall at RTF ~0.25 under shared load. Also mission `sim_duration_s` includes post-deadline SAVE wait, not extra exploration time.
- **Fix:** `save_map_timeout_s` extended 1200→3600 s wall (adapter/default) and 300→600 s sim (mission) with design note. Proceed to B2.1: capture a representative long MCAP bag and test supported cuVSLAM settings (planar constraints exposed by 17.0.1 API) before final sequential acceptance.
- **Next step / retest ID:** TEST-0068 — B2.1 diagnostic bag capture run (seed 11, `RECORD_BAG=1`).

### TEST-0068 — B2.1 diagnostic full-bag capture, seed 11 (FAIL: INCOMPLETE; 43.5 GiB bag captured)

- **Date (UTC):** 2026-12-24
- **Result:** FAIL (acceptance gates failed; diagnostic run intentionally not for pass/fail; bag capture succeeded)
- **Commit:** dc2edfe (recovery save_map waits 3600 s wall / 600 s sim; bag capture tooling from 08b6a80). PBS job **22699** (single job, 3 CPUs/1 GPU, 3 h wall), domain 85, partition `navsimu_gpu_recbag1`.
- **Host:** `jiit-gpu01` Ubuntu 24.04 rootfs + Bubblewrap, A100 (shared node, load average ~75-90 during run).
- **Plan area / phase:** `docs/plan-acceptance-recovery.md` Task B2.1 (capture one long diagnostic bag).
- **Command / check:** `qsub -l select=1:ncpus=3:ngpus=1:mem=16gb -v RUN_TAG=accept-rec-bag-s11,SEEDS=11,TIME_LIMIT=1800,TIMEOUT_S=40000,RECORD_BAG=1,NAVSIMU_ROS_DOMAIN_ID=85,NAVSIMU_GZ_PARTITION=navsimu_gpu_recbag1 scripts/cluster/run_acceptance_gpu.pbs`.
- **Expected:** Record a full representative run with tracking losses/map jumps into a git-ignored MCAP bag; finish with both maps saved, zero collisions, `map.png`/`replay.mp4` (coverage/ATE still reported for evidence).
- **Actual:** `INCOMPLETE` at simulated deadline; **0 collisions**; both maps saved (`maps_saved.cuvslam=true`, `occupancy=true`; cuVSLAM map save now completed within 3600 s wall); occupancy coverage **0.712419** (<0.95), ATE RMSE **1.488646 m** (>0.25); **157 tracking losses**, 45 map jumps (31 `pose jump` warnings logged; map jumps start at t=435.8 s and cluster through 1229.98 s), 945 signal `max_img_gap=1.551 s`; path length 314.5 m; `sim_duration_s=1986.0`. Recording (`ros2 bag record`, MCAP zstd_fast) wrote **43.5 GiB** over **10,669.7 s wall** (sim t=17.09-2004.93, ~60,236 frames at 30 Hz sim), with extra CPU/IO load worsening mission coverage relative to A4 (82.22% → 71.24%) and losses (34 → 157), as expected for a diagnostic recording run.
- **Bag contents:** `/navsimu/camera/rgb` 60,226; `/navsimu/camera/depth` 60,235; `/navsimu/camera/info` 60,238; `/navsimu/imu` 198,787; `/navsimu/ground_truth/pose` 94,660; `/clock` 666,804; `/tf_static` 3 (33 topics total? listed 7 recorded topics).
- **Evidence:** `runs/acceptance-accept-rec-bag-s11/runs/acceptance-20261224T150005Z-seed11/{bag_record.log,launch.log,summary.json,report.json,ground_truth.csv,bags/sensors/{metadata.yaml,sensors_0.mcap}}`; `runs/acceptance-accept-rec-bag-s11.stdout`; `failure.md` TEST-0067 for A4 baseline.
- **Cause / diagnosis:** Recording 43.5 GiB under shared-node I/O and CPU contention slowed simulation RTF (~0.187 average) and increased tracking losses; bag is intact and suitable for offline replay A/B. Root causes to isolate with replay: long-run map jumps/corrections (45 map jumps vs 2 VO jumps), not raw odometry drift alone.
- **Fix:** Replay tooling extended in TEST-0069/0070 (`--skip-save-map`, `--start-offset`, `--playback-duration`, fast `/tf_static` extraction with topic filter). Full replay matrix to run rate 1.0 per candidate because shared A100 adapter throughput is ~5.1-5.3 fps (rate 5.3 dropped nearly all frames).
- **Next step / retest ID:** TEST-0069 — replay runner smoke.

### TEST-0069 — B2.2 fast replay smoke at rate 5.3 (FAIL: invalid accelerated replay; frames dropped/startup missed)

- **Date (UTC):** 2026-12-24
- **Result:** FAIL (diagnostic invalid; not an acceptance run)
- **Commit:** c2e4343 + working-tree replay options (`--skip-save-map`, `--start-offset`)
- **Host:** `jiit-gpu01` PBS job **22740** (2 CPUs/1 GPU, 30 min wall), Ubuntu 24.04 rootfs, A100
- **Plan area / phase:** B2.2/B2.3 replay pilot
- **Command / check:** `qsub -v RUN_TAG=smoke-rate53-45s,BAG_PATH=<bag>,REPLAY_RATE=5.3,REPLAY_TIMEOUT_S=45,SKIP_SAVE_MAP=1 scripts/cluster/run_replay_case_gpu.pbs`
- **Expected:** Fast replay of bag start through cuVSLAM adapter, tracking without frame loss.
- **Actual:** `REPLAY_NOT_OK`; 107 poses over 22 s sim, ATE 5.456 m, status mostly INITIALIZING/LOST (no TRACKING after first), 0 jumps, adapter processed ~4.8 fps wall while 30 fps sim frames arrived at rate 5.3; adapter initialized after the 4.9 s stationary startup window, anchoring map to a moving robot; bag played from boot with `/clock` 4 s start. No save map requested.
- **Evidence:** `runs/replay-matrix/smoke-rate53-45s/{stats.json,runner.log,adapter.log,error_timeseries.csv}`.
- **Cause / diagnosis:** 44 GiB bag contains 60k RGB-D frames; at rate 1.0 wall playback camera arrives ~5.6 fps wall, matching shared-A100 adapter throughput (~5.1-5.3 fps). Rate 5.3 sends 30 fps wall and overflows the 64-frame buffer; startup must begin before camera frames / stationary window starts.
- **Fix:** Use rate 1.0 and start at bag offset 55 s (just before first CameraInfo at record +58.3 s); skip save-map for matrix; validate in TEST-0070.
- **Next step / retest ID:** TEST-0070 — replay segment rate 1.0 validation.

### TEST-0070 — B2.2/B2.3 replay segment validation at rate 1.0 (PASS: 6.5 mm ATE over 200 s segment)

- **Date (UTC):** 2026-12-24
- **Result:** PASS (replay runner validation; not acceptance)
- **Commit:** working-tree replay options (included in matrix launch commit)
- **Host:** `jiit-gpu01` PBS job **22741** (2 CPUs/1 GPU, 30 min wall), domain 88, partition `navsimu_gpu_replay_smoke2`
- **Plan area / phase:** B2.2 replay validation before matrix
- **Command / check:** `qsub -v RUN_TAG=smoke-r1-seg200,BAG_PATH=<bag>,REPLAY_RATE=1.0,REPLAY_TIMEOUT_S=230,SKIP_SAVE_MAP=1,START_OFFSET=55,PLAYBACK_DURATION=200 scripts/cluster/run_replay_case_gpu.pbs`; `PLAY_CMD ros2 bag play <bag> --rate 1.0 --exclude-topics /cmd_vel --start-offset 55.0 --playback-duration 200.0`.
- **Expected:** Track every delivered frame without overflow; ATE on the segment near the live stable-camera baseline (~1 cm); `REPLAY_OK`.
- **Actual:** `REPLAY_OK`; 1028 poses; `error_timeseries.csv` rows t_sim **17.919-53.559 s**, **ATE RMSE 0.0065 m**, max 0.016 m, final 0.0148 m; statuses `INITIALIZING 4, LOST 5, TRACKING 957` (99.17% tracking after first); `vo_jumps=0`, `map_jumps=0`, max vo/map speed 0.55 m/s; 900 pairs reported, `rgb_rx=915`, `rgb_drop=13` (1.4%, mostly startup), `imu_wait_timeouts=9`; wall 214.08 s for 200 s of bag plus 14 s adapter startup; one stray post-bag pose/TF at t=2925.615 s (ignored by GT clip; sanitize stats first/last later).
- **Evidence:** `runs/replay-matrix/smoke-r1-seg200/{stats.json,error_timeseries.csv,adapter.log,bag_play.log,gpu.log,runner.log}`.
- **Cause / diagnosis:** Rate 1.0 reproduces the live adapter frame cadence; 200 s record at rate 1 takes 214 s wall (approx 0.94x speed including init). Full bag remaining 10,616 s at rate 1 will take ~2.97 h per candidate; shared A100 keeps adapter at ~5.1-5.3 fps, so faster playback would drop frames. Run full-bag candidate settings sequentially in a 24 h GPU job, with diagnostic-only entries on a fixed ~950 s simulated segment (41/45 map jumps) to fit walltime, and log deviations.
- **Fix / next:** Launch `scripts/cluster/run_replay_matrix_gpu.pbs` as TEST-0071: full-bag baseline, planar, slamsync, no-async-sba, no-motion-model; short-long-segment noslam diagnostic and rate-0.5 latency diagnostic.
- **Next step / retest ID:** TEST-0071 — B2.3 replay A/B matrix.

### TEST-0071 — B2.3 replay matrix at rate 1.0 (FAIL: frame-starvation invalidates full-bag runs)

- **Date (UTC):** 2026-12-24 21:37 → 2026-12-25 08:20
- **Result:** FAIL (invalid replay experiments; diagnostic only)
- **Commit:** 9bebb60 + working-tree `run_replay_matrix_gpu.pbs`; fix 8207e98
- **Host:** `jiit-gpu01` PBS job **22742** (3 CPUs/1 GPU, 24 h walltime; qdel at 10:42 elapsed), Ubuntu 24.04 rootfs, A100 shared GPUs
- **Plan area / phase:** B2.3 long-bag replay matrix, rate 1.0
- **Command / check:** `qsub -v REPLAY_TAG=rec-bag-s11-matrix1,BAG_PATH=<44 GiB bag>,... scripts/cluster/run_replay_matrix_gpu.pbs`; each candidate `replay_phase0.py --bag <bag> --rate 1.0 --skip-save-map --start-offset 54` full bag.
- **Expected:** Full-bag replay reproduces live missions' ~60k frame pairs; baseline ATE near live bag capture 1.49 m; candidate settings compared without frame loss.
- **Actual:** Three candidates completed before stop; all had severe frame starvation and divergence:
  - **baseline:** ATE RMSE **16.3335 m**, max 27.60 m, final 27.33 m; `n_poses=44551` (expected ~59.6k), `rgb_rx=46034`, `rgb_drop=1630` (3.5%), `pairs=44400`; tracking fraction **0.7556**; `vo_jumps=15`, `map_jumps=62`, max VO/map speed 5.06/30.03 m/s; trajectory lost at pair ~27,300 (vo stuck at `(14.335,-25.296)`).
  - **planar** (`slam_planar_constraints:=true`): ATE **67.1047 m**, `n_poses=30511`, `rgb_rx=32635`, `rgb_drop=2335`, `pairs=30300`, tracking 0.1294, `vo_jumps=12`, `map_jumps=27`.
  - **slamsync** (`slam_sync_mode:=true`): ATE **82.1105 m**, `n_poses=44043`, `rgb_rx=44738`, `rgb_drop=937`, `pairs=43800`, tracking 0.1863, `vo_jumps=25`, `map_jumps=33`.
  - The job was stopped at 08:20 UTC while `no_async_sba` was running; `noslam`/`rate05` diagnostics never ran.
- **Cause / diagnosis:** Two compounding bugs in the replay harness:
  1. **Orphaned adapter nodes:** `replay_phase0.py` sent SIGINT only to the `ros2 run` CLI wrapper; its Python node child survived and remained on the GPU after each candidate. `ps` showed four live `navsimu_explorer/.../cuvslam_adapter` children under the same PBS job (plus an older orphan PID 3228027 from Dec 24 06:26 UTC, killed during cleanup), each consuming CPU/GPU. Contention escalated from baseline → planar → slamsync.
  2. **Rate 1.0 too fast for shared-GPU throughput:** even the single-adapter baseline processed only ~4.2–5.0 fps wall while the bag delivered 5.66 pairs/s wall (recorded cadence), dropping ~12% of frames from the start and up to ~24% overall; cuVSLAM lost track/diverged. Rate 0.5 gives 2.83 pairs/s with a ~2× margin.
- **Evidence:** `runs/replay-matrix/rec-bag-s11-matrix1/{gpu.log,baseline,planar,slamsync}/{stats.json,error_timeseries.csv,adapter.log,runner.log}`; `ps` evidence recorded in task notes; stopped job 22742.
- **Fix:** commit 8207e98 — adapter and bag launched with `start_new_session=True`; new pure `navsimu_eval.replay.terminate_process_group()` kills the full process group (plus orphan-child regression test, 90 pytest pass); matrix script has stale-adapter cleanup and per-candidate kill sweep. New matrix runs at common playback rate **0.5** (shared-GPU safe), 3 parallel single-GPU workers on 3 CPUs, full bag for all production-candidate settings, diagnostics on a 5000 s-record (~950 s sim, 41/45 map jumps) prefix; rate-0.25 baseline diagnostic replaces the rate-0.5 latency check relative to the new common rate. Docs/README deviation note added with results.
- **Next step / retest ID:** TEST-0072 — rate-0.5 segment validation after process-group fix.

### TEST-0072 — B2.2 rate 0.5 replay validation + process-group cleanup (PASS)

- **Date (UTC):** 2026-12-25
- **Result:** PASS (replay harness validation; not acceptance)
- **Commit:** f73b407 (matrix script) + 8207e98 (session/process-group replay termination)
- **Host:** `jiit-gpu01` PBS job **22767** (2 CPUs/1 GPU, 20 min wall), Ubuntu 24.04 rootfs, A100 shared node
- **Plan area / phase:** B2.2 replay runner after TEST-0071 fix; playback-rate validation for B2.3
- **Command / check:** `qsub -l select=1:ncpus=2:ngpus=1:mem=16gb -l walltime=00:20:00 -v RUN_TAG=smoke-r05-seg300,BAG_PATH=<bag>,REPLAY_RATE=0.5,REPLAY_TIMEOUT_S=640,SKIP_SAVE_MAP=1,START_OFFSET=54,PLAYBACK_DURATION=300,NAVSIMU_ROS_DOMAIN_ID=88 scripts/cluster/run_replay_case_gpu.pbs`
- **Expected:** rate 0.5 gives ~2.83 frame-pairs/s wall, zero frame loss over 10 min; ATE stays cm-level; adapter and bag process groups fully cleaned up.
- **Actual:** `REPLAY_OK`; wall elapsed **609.15 s** for 300 s recorded bag (2× at rate 0.5); **ATE RMSE 0.0105 m**, max 0.0204 m, final 0.0194 m; 1581 poses; statuses `INITIALIZING 3, LOST 1, TRACKING 1024`; **fraction tracking after first = 1.0**; `vo_jumps=0`, `map_jumps=0`, max vo/map speed 0.55 m/s; `pairs=1500`, `rgb_rx=1502`, `rgb_drop=1`, `depth_drop=0`; `adapter_rc=0`, `bag_rc=0`. Immediately after job end `ps` on `jiit-gpu01` showed **no** `cuvslam_adapter`/`replay_phase0`/`ros2 bag play` processes for this user.
- **Evidence:** `runs/replay-matrix/smoke-r05-seg300/{stats.json,error_timeseries.csv,adapter.log,bag_play.log,gpu.log,runner.log}`.
- **Cause / diagnosis:** 12% margin loss at rate 1.0 (5.66 pairs/s input vs ~5 fps GPU time-sliced adapter) is eliminated at rate 0.5 with 2× headroom; process-group cleanup verified. The replay matrix therefore uses common rate **0.5** for A/B, 3 parallel single-GPU workers within one 3-CPU PBS job (full candidates 5.9 h each; wave 1 3 settings, wave 2 2 settings + diagnostics), full bag for production candidates and a 5000 s recorded prefix (~950 s sim = 41/45 map jumps) for diagnostic-only `use_slam=false` and rate-0.25 latency control.
- **Next step / retest ID:** TEST-0073 — 3-worker rate-0.5 B2.3 replay matrix (`run_replay_matrix_r05_gpu.pbs`).

### TEST-0073 — B2.3 rate-0.5 full-bag replay matrix, wave 1 (PASS: slamsync leads; planar rejected)

- **Date (UTC):** 2026-12-25 08:35–14:29 (wave 1); job 22769 continues with wave 2
- **Result:** PASS (replay A/B comparison; not an acceptance gate pass)
- **Commit:** 3c6e54a + a00f5da (`scripts/cluster/run_replay_matrix_r05_gpu.pbs`)
- **Host:** `jiit-gpu01` PBS job **22769** (3 CPUs / 3 parallel single-GPU workers on GPUs 1, 5, 2; 48 GB; 24 h wall), Ubuntu 24.04 rootfs, A100 shared node
- **Plan area / phase:** `docs/plan-acceptance-recovery.md` Task B2.3 (offline cuVSLAM replay A/B), rate 0.5 baseline after TEST-0071/0072
- **Command / check:** `work baseline gpu=1 domain=89 0.5 ...`, `work planar gpu=5 domain=90 0.5 ... slam_planar_constraints:=true`, `work slamsync gpu=2 domain=92 0.5 ... slam_sync_mode:=true`; each `python scripts/cluster/replay_phase0.py --bag <44 GiB bag> --out-dir runs/replay-matrix/rec-bag-s11-r05-matrix1/<name> --rate 0.5 --skip-save-map --start-offset 54` over the full bag.
- **Expected:** Reproduce near-live frame counts (~60k pairs) with no frame starvation; compare long-run ATE/map jumps without tracking loss; select a supported cuVSLAM setting only if it lowers ATE and jumps without losing tracking/frames.
- **Actual:** All three completed cleanly in **21,241 s (5 h 54 m)** wall each, `bag_rc=0`, `adapter_rc=0`, full ~60k frames for baseline/slamsync:
  - **baseline:** ATE RMSE **0.3615 m**, max 0.6136 m, final 0.4676 m; `n_poses=60128`; tracking after first **0.9996** (`INITIALIZING` 3, `LOST` 15, `TRACKING` 37874); `vo_jumps=0`, `map_jumps=16`; max VO/map speed 0.92/8.47 m/s; `pairs=60000`, `rgb_rx=60011`, `rgb_drop=11`; window ATE (0–1000 s sim) **0.1428 m**, (1000–2000 s) **0.4883 m** (drift grows).
  - **`slam_sync_mode:=true`:** ATE RMSE **0.1062 m** (below 0.25 gate in replay), max 0.4355 m, final 0.0707 m; `n_poses=60107`; tracking **0.9996** (`INITIALIZING` 4, `LOST` 15, `TRACKING` 38382); `vo_jumps=1`, `map_jumps=15`; max VO/map speed 2.49/8.78 m/s; `pairs=60000`, `rgb_rx=60017`, `rgb_drop=17`; window ATE **0.1055 / 0.1068 m** (stable across both halves).
  - **`slam_planar_constraints:=true`:** ATE RMSE **16.3899 m**, max 24.5465 m, final 24.5448 m; `n_poses=56592`; tracking 0.9911 (`INITIALIZING` 3, `LOST` 305, `TRACKING` 34151); `vo_jumps=11`, `map_jumps=27`; max VO/map speed 4.1/20.94 m/s; `pairs=56400`, `rgb_rx=56574`, `rgb_drop=174`; window ATE 1.183 / 23.1149 m → **rejected** (worsens tracking/drift).
  - Wave 2 started 14:29:34 UTC in the same job: full-bag `async_sba:=false` (GPU 1, domain 93), full-bag `use_motion_model:=false` (GPU 5, domain 94), and diagnostic prefix (5000 s recorded ≈ 950 s sim, 41/45 map jumps) `use_slam:=false` rate 0.5 (GPU 2, domain 95) followed by baseline rate 0.25 (GPU 2, domain 96); expected finish ~20:25 / ~22:50 UTC.
- **Evidence:** `runs/replay-matrix/rec-bag-s11-r05-matrix1/{gpu.log,baseline,slamsync,planar}/{stats.json,error_timeseries.csv,adapter.log,runner.log,rc}`; wave-2 dirs live under the same job output.
- **Cause / diagnosis:** At rate 0.5 the replay processes the exact recorded frame cadence (~2.83 pairs/s wall vs 5.66 at rate 1.0) with zero starvation (baseline/slamsync `n_poses` within 0.04% of 60k). Blocking/deterministic SLAM updates (`sync_mode=true`) remove the late-run map-jump drift that drives baseline ATE from 0.14 m (first 1000 s) to 0.49 m (last 1000 s), keeping ATE 0.106 m over the full 1988 s. Planar pose-graph constraints destabilize this RGB-D-only setup.
- **Fix / next:** Keep production config unchanged until wave 2 completes; `slam_sync_mode:=true` is the current candidate leader. Then apply winner to `cuvslam.yaml` with a config test, re-confirm replay, and proceed to non-headless sequential acceptance.
- **Next step / retest ID:** TEST-0074 — wave 2 (`async_sba=false`, `use_motion_model=false`) + diagnostics; final candidate selection.

### TEST-0074 — B2.3/B2.4 wave 2, diagnostics and selection of `slam_sync_mode=true` (PASS: replay selection; not acceptance)

- **Date (UTC):** 2026-12-25 14:29–22:50
- **Result:** PASS (replay A/B comparison and candidate selection; not an acceptance gate pass)
- **Commit:** matrix script `a00f5da`/`3c6e54a`; applied winner in `391e405`
- **Host:** `jiit-gpu01` PBS job **22769** (3 CPUs, 48 GB, three parallel workers), Ubuntu 24.04 rootfs, A100 shared node. Wave 1: TEST-0073. Wave 2: no_async_sba GPU 1 / domain 93, no_motion_model GPU 5 / domain 94, diagnostics GPU 2 / domains 95, 96.
- **Plan area / phase:** `docs/plan-acceptance-recovery.md` Tasks B2.3/B2.4 (run matrix; select/apply candidate only if lower ATE and jumps without tracking/frame loss; confirm once).
- **Command / check:** `python scripts/cluster/replay_phase0.py --bag <44 GiB bag> --rate 0.5 --skip-save-map --start-offset 54 [--playback-duration 5000]` (full bag for candidate settings; diagnostic prefix 5000 s record for use_slam=false, rate 0.25 for baseline latency control). `python -m pytest -q`.
- **Expected:** Complete matrix; winner lowers ATE and map-jump count without tracking or frame loss; apply winning settings with config assertion; re-run winning replay once to confirm.
- **Actual:**
  - **`async_sba:=false` (full bag, rate 0.5):** wall 21,241.3 s; ATE **0.2058 m** (<0.25), max 0.7772 m, final 0.0806 m; `n_poses=60168`; tracking **0.9998** (`INITIALIZING` 3, `LOST` 6, `TRACKING` 38560); `vo_jumps=0`, `map_jumps=18`; max VO/map speed 1.11/9.99; `pairs=60000`, `rgb_rx=60018`, `rgb_drop=18`; `bag_rc=0`, `adapter_rc=0`. Valid but worse than `slam_sync_mode=true` on ATE (0.2058 vs 0.1062 m) and map jumps (18 vs 15) → not selected.
  - **`use_motion_model:=false` (full bag):** wall 21,241.1 s; ATE **1.3860 m**, max 2.1273 m, final 2.1253 m; `n_poses=60077`; tracking 0.9993 (`LOST` 27); `vo_jumps=8`, `map_jumps=45`; max speeds 2.95/17.04; `pairs=60000`, `rgb_rx=60015`, `rgb_drop=15` → **rejected**.
  - **`use_slam:=false` (diagnostic 5000 s prefix, rate 0.5):** wall 10,011.8 s; t_sim 17.4–860.5; ATE **0.1754 m**, max 0.3588 m, final 0.2075 m; `n_poses=25552`; tracking **1.0**; 0 VO/map jumps; `pairs=25500`, `rgb_rx=25501`, `rgb_drop=1`. Diagnostic only (not a production candidate).
  - **baseline rate 0.25 latency diagnostic (5000 s prefix):** wall 20,008.9 s; t_sim 17.127–860.574; ATE **0.2041 m**, max 0.64 m, final 0.2949 m; `n_poses=25560`; tracking 1.0 (`LOST` 4); `vo_jumps=1`, `map_jumps=13`; `pairs=25500`, `rgb_rx=25500`, `rgb_drop=0`. Same prefix on full-bag baseline at rate 0.5: ATE 0.1260 m, max 0.3093 m, final 0.1136 m, `n_poses=25552`. Both are frame-loss-free; the slower play changes async SLAM timing (diagnostic only, not a production config), confirming why production uses synchronous SLAM.
  - **Selection:** **`slam_sync_mode:=true`** is the winner from TEST-0073: full bag ATE **0.1062 m** (vs baseline 0.3615 m), max 0.4355 m, final 0.0707 m, map jumps **15** (vs 16), VO jumps 1 (vs 0), tracking **0.9996** (same as baseline), `n_poses=60107`, `rgb_rx=60017`, `rgb_drop=17`, zero frame-loss failure. `async_sba=false` (0.2058 m) passes ATE but has more map jumps and higher ATE; planar 16.39 m and no-motion-model 1.386 m rejected.
  - **Applied in `391e405`:** `cuvslam.yaml` `slam_sync_mode: true` (with evidence comment); adapter default `'slam_sync_mode': True` (replay invokes node without YAML) and init log now includes `slam_sync_mode=True, planar_constraints=False`; `test_safety_config.py` asserts `slam_sync_mode is True` and `slam_planar_constraints is False`; `docs/design.md` §3.3 updated. `pytest -q`: **90 passed**; compileall and YAML parse pass.
  - **Confirm replay:** PBS job **22801** started 22:45 UTC (2 CPUs/1 GPU, walltime 7 h, rate 0.5, offset 54, no `--adapter-param`, domain 98) using the applied defaults; adapter log confirms `slam_sync_mode=True, planar_constraints=False`. Expected completion **~04:45 UTC Dec 26**.
- **Evidence:** `runs/replay-matrix/rec-bag-s11-r05-matrix1/{gpu.log,no_async_sba,no_motion_model,noslam_diag,rate025_baseline_diag,slamsync,planar,baseline}/{stats.json,error_timeseries.csv,adapter.log,runner.log}`; `runs/replay-matrix/confirm-slamsync-full1/{gpu.log,adapter.log}`; run job 22769.
- **Cause / diagnosis:** Full-bag A/B at lossless rate 0.5 shows async SLAM corrections accumulate late-run drift (baseline ATE 0.14 m in first 1000 s → 0.49 m in final 1000 s); synchronous SLAM keeps ATE flat (~0.106 m in both halves) and removes map-jump drift. Slower playback changes async timing but is not frame-limited; synchronous mode is robust and was selected.
- **Next step / retest ID:** TEST-0075 — confirmation full-bag replay with applied config (job 22801); then TEST-0076 non-headless sequential acceptance seeds 11/22/33.

### TEST-0075 — B2.4 confirmation full-bag replay with applied config (PASS: replay ATE 0.2473 m)

- **Date (UTC):** 2026-12-25 22:45 → 2026-12-26 04:39
- **Result:** PASS (confirmation replay with applied production config; not an acceptance gate pass)
- **Commit:** 391e405 (applied config/default/test) + ab865fb (TEST-0074 log)
- **Host:** `jiit-gpu01` PBS job **22801** (2 CPUs/1 GPU, 7 h walltime, domain 98, partition `navsimu_gpu_replay_confirm`), Ubuntu 24.04 rootfs, A100 shared node
- **Plan area / phase:** `docs/plan-acceptance-recovery.md` Task B2.4 (re-run winning replay once to confirm after applying setting)
- **Command / check:** `qsub -l select=1:ncpus=2:ngpus=1:mem=24gb -l walltime=07:00:00 -v RUN_TAG=confirm-slamsync-full1,BAG_PATH=<44 GiB bag>,REPLAY_RATE=0.5,REPLAY_TIMEOUT_S=21500,SKIP_SAVE_MAP=1,START_OFFSET=54,NAVSIMU_ROS_DOMAIN_ID=98 scripts/cluster/run_replay_case_gpu.pbs`; replay invokes `cuvslam_adapter` with **no `--adapter-param`** so the applied config/default (`slam_sync_mode: true`) is exercised; adapter init log reports `slam_sync_mode=True, planar_constraints=False`.
- **Expected:** Full-bag replay with the applied config tracks without frame-loss and keeps ATE ≤0.25 m and low map jumps; `REPLAY_OK`.
- **Actual:** `REPLAY_OK`; wall **21,240.77 s** (5 h 54 m; job ended 04:39 UTC); **ATE RMSE 0.2473 m** (≤0.25), max 0.4382 m, final 0.3566 m; `n_poses=60035` (99.9% of ~60k expected frames), `fraction_tracking_after_first_tracking=0.9992` (`INITIALIZING` 3, `LOST` 28, `TRACKING` 37296); `vo_jumps=0`, `map_jumps=15`, max VO/map speed 0.78/6.46 m/s; `pairs=60000`, `rgb_rx=60019`, `rgb_drop=18`, `depth_drop=0`; `bag_rc=0`, `adapter_rc=0`; `play_cmd` rate 0.5, start offset 54.0, full bag (no playback-duration).
- **Evidence:** `runs/replay-matrix/confirm-slamsync-full1/{stats.json,error_timeseries.csv,adapter.log,bag_play.log,gpu.log,runner.log}`; adapter log line `cuVSLAM Multisensor odometry+SLAM initialized (640x480, RGB-D only (IMU not in rig), max_map_size=0, slam_sync_mode=True, planar_constraints=False, cuVSLAM 17.0.1+51631ba)`.
- **Cause / diagnosis:** Confirms the applied setting on a clean second full-bag pass: 0.2473 m ATE (vs 0.1062 m in the matrix leader run and 0.3615 m baseline), same 15 map jumps, no VO jumps, no frame-loss, all 60k pairs processed. Run-to-run ATE variation (0.106 → 0.247 m) is within the 0.25 m gate; the confirm run overlapped the final 5 min of the matrix diagnostic job on a different GPU. Margin is tight for production acceptance, so the upcoming live non-headless acceptance remains the decisive gate.
- **Next step / retest ID:** TEST-0076 — non-headless sequential acceptance seeds 11, 22, 33 with `slam_sync_mode=true`, evaluator radius 0.31, via `scripts/cluster/run_acceptance_gui.sh`.

### TEST-0076 — B4 non-headless acceptance attempt 21 with `slam_sync_mode=true` (FAIL 0/3: blocking sync SLAM causes 483–1253 tracking losses/seed)

- **Date (UTC):** 2026-12-26 04:41–08:17
- **Result:** FAIL (0/3 seeds; termination/localization/coverage gates failed; maps, collisions and required outputs passed)
- **Commit:** 391e405 (sync_mode=true applied) + 4ef30fe (confirmation/log)
- **Host:** non-headless GUI session over `ssh -Y` X11 forwarding from login `DISPLAY=:16.0` to `jiit-gpu01`, inside Ubuntu 24.04 Bubblewrap rootfs, A100 GPU 4, ROS domain 91; **no PBS reservation** (direct SSH, one seed at a time)
- **Plan area / phase:** `docs/plan-acceptance-recovery.md` Task B4 (final sequential acceptance after B2 selection)
- **Command / check:** `SEEDS="11 22 33" RUN_TAG=accept-recovery-final1 TIME_LIMIT=1800 TIMEOUT_S=25200 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_final1 scripts/cluster/run_acceptance_gui.sh`; adapter config `slam_sync_mode: true`, `async_sba: true`, `use_motion_model: true`, `use_slam: true`, `use_imu: false`; evaluator `--robot-radius 0.31`, coverage ≥0.95, ATE ≤0.25 m.
- **Expected:** Three seeds `FINISHED`, 0 collisions, both maps saved, `map.png`+`replay.mp4` generated, coverage ≥95%, ATE ≤0.25 m.
- **Actual:** **0/3 passed**, all artifacts generated (`map.png`, `replay.mp4`, maps saved, 0 collisions):
  - **seed 11:** `FAILED_SAFE` at `sim_duration_s=1440.798`; coverage **0.648559**, ATE **0.689645 m**; path length **64.209 m**; 483 `Localization lost; entering PAUSE_RECOVERY`, 547 `TRACKING -> LOST`; `max_img_gap=5.142 s`; pairs 28,500, `rgb_rx=28,692`, `rgb_drop=183`, `imu_wait_timeouts=842`; blacklist 1; 0 map jumps logged? (`map_jumps=0`, VO 0); map.png/replay.mp4 generated.
  - **seed 22:** `INCOMPLETE` at `sim_duration_s=1808.301`; coverage **0.377318**, ATE **0.590035 m**; path **17.377 m**; 1213 losses, 1256 TRACKING→LOST; `max_img_gap=1.899 s`; pairs 37,800, `rgb_rx=38,258`, `rgb_drop=451`, `imu_wait_timeouts=1041`, `vo_jumps=3`, `map_jumps=17`, max VO/map speed 6.11/15.95; blacklist 1; maps/artifacts saved/generated.
  - **seed 33:** `INCOMPLETE` at `sim_duration_s=1817.901`; coverage **0.404843**, ATE **0.577882 m**; path **25.348 m**; 1018 losses, 1171 TRACKING→LOST; `max_img_gap=4.554 s`; pairs 39,600, `rgb_rx=40,151`, `rgb_drop=542`, `imu_wait_timeouts=875`, `vo_jumps=1`, `map_jumps=8`; max VO/map speed 2.23/14.72; blacklist 2; maps/artifacts saved/generated.
  - Adapter logs confirm `slam_sync_mode=True, planar_constraints=False` loaded in all seeds.
  - Non-headless runtime was **much faster than replay/headless**: ~1440 s sim in ~3120 s wall (RTF ~0.46) for seed 11, ~0.38 for seeds 22/33, vs ~0.18–0.19 for earlier headless PBS jobs.
- **Evidence:** `runs/acceptance-accept-recovery-final1/runs/acceptance-20261226T044147Z-seed{11,22,33}/{report.json,summary.json,launch.log,map.png,replay.mp4,map.pgm,map.yaml,trajectory.csv,render.log,evaluate.log}`; `runs/acceptance-accept-recovery-final1-gui.stdout`; `runs/coverage-diag/accept-recovery-final1-*json`; failed-run outputs retained (archived below if needed).
- **Cause / diagnosis:** `slam_sync_mode=true` runs SLAM track/optimization synchronously inside the adapter's track callback. At live non-headless frame cadence (RTF 0.37–0.46 → 30 Hz camera = 11–14 fps wall, ~2.5× the replay rate-0.5 wall cadence) blocking sync SLAM steps starve the default callback group (IMU/camera/health timer are mutually exclusive), producing gaps >0.5 simulated seconds → `LocalizationHealth` flips LOST after 0.5 s; mission enters `PAUSE_RECOVERY` hundreds to >1000 times, barely moves (17–64 m paths), and coverage collapses to 38–65%. The slow rate-0.5 replay masked this timing failure (sim clock only 0.09× wall; per-frame tracking fraction 99.96% and zero frame loss) and the 44 GB live headless run had RTF ~0.18. Coverage diff confirms missed regions are whole north/south halves untouched because the robot was stuck recovering, not a new dead-zone or radius issue. Also 842–1041 IMU wait timeouts show the callback starvation.
- **Fix:** Reject `slam_sync_mode=true` for production; revert to `slam_sync_mode=false`. Select the remaining supported replay-under-gate setting **`async_sba=false`** from TEST-0074 (full-bag replay ATE **0.2058 m** ≤0.25, max 0.7772 m, final 0.0806 m, 99.98% tracking, 6 LOST transitions, 60,168 poses, 18/60,018 RGB drops, 18 map jumps vs baseline 16 — satisfies ATE gate but not a map-jump reduction; it is the only remaining supported single setting with long-run replay ATE ≤0.25 m). Update `cuvslam.yaml` (`async_sba: false`, `slam_sync_mode: false`), adapter defaults and init log, config assertion (`test_safety_config.py`), `docs/design.md`. Retest non-headless seed 11 sequentially first; if healthy, run 22/33 to complete B4. If async_sba=false also fails live, plan B3 stop/report applies (no supported cuVSLAM setting meets ATE without tracking loss; propose planar pose-graph smoother design amendment instead of adding SLAM or relaxing gates).
- **Next step / retest ID:** TEST-0077 — non-headless seed 11 with `async_sba=false`/`slam_sync_mode=false`; then seeds 22/33 if healthy.

### TEST-0077 — B4 non-headless seed 11 retry with async_sba=false (FAIL/aborted: GUI stale-state hang then live RTF overloads adapter)

- **Date (UTC):** 2026-12-26 08:20–08:35
- **Result:** FAIL (aborted diagnostic attempt; no completed seed; not a final gate evaluation)
- **Commit:** 32ef091 (async_sba=false config) + RTF-cap/cleanup working tree
- **Host:** non-headless GUI via `ssh -Y` X11 forwarding to `jiit-gpu01` GPU 4, Ubuntu 24.04 Bubblewrap rootfs, A100 shared node, ROS domain 91
- **Plan area / phase:** Task B4 (iteration after TEST-0076 sync-mode rejection)
- **Command / check:** `CUDA_VISIBLE_DEVICES=4 SEEDS="11" RUN_TAG=accept-recovery-final2 TIME_LIMIT=1800 TIMEOUT_S=14400 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_final3 scripts/cluster/run_acceptance_gui.sh`.
- **Expected:** Non-headless seed 11 with applied `async_sba: false`, `slam_sync_mode: false` tracks normally and explores to 1800 s/coverage ≥95%.
- **Actual:**
  - **First launch (08:20:59, partition final2, GPU 6) hung at startup:** `create` repeatedly logged `Requesting list of world names.`; `/tmp/.gz/auto_default.log` showed GUI `requesting list of world names` for >5 min; `gz sim server` sat at 18 MB RSS, 1.5% CPU. Killing and removing stale `/tmp/.gz/gui`/`auto_default.log` fixed startup (stale GUI state from the previous aborted multi-seed run).
  - **Second launch (08:29:07, partition final3, GPU 4)** initialized cleanly:
    `cuVSLAM Multisensor odometry+SLAM initialized (640x480, RGB-D only (IMU not in rig), max_map_size=0, slam_sync_mode=False, async_sba=False, planar_constraints=False, cuVSLAM 17.0.1+51631ba)`; mission started exploring at wall 08:30:18.
  - Within **~t_sim 97.5 s** the run had **48 `Localization lost; entering PAUSE_RECOVERY`**, **61 `TRACKING -> LOST`** transitions, 2100 pairs / 2133 RGB rx / 29 RGB drops, `max_img_gap=1.812 s`; `cuVSLAM adapter` process at ~95% of one CPU core; robot displacement only ~0.8 m. Aborted at 08:35 to avoid wasting wall time.
  - GPU node at that time: all 8 A100s at 93–100% utilization (`nvidia-smi`), shared with other users' jobs.
- **Evidence:** `runs/acceptance-accept-recovery-final2/runs/acceptance-20261226T082059Z-seed11/{launch.log,clearpath_setup/…}` (hung) and `.../acceptance-20261226T082907Z-seed11/{launch.log,clearpath_setup/…}` (aborted; 48 loss lines); command outputs in session notes.
- **Cause / diagnosis:** Two separate issues:
  1. **Stale Gazebo GUI state after an aborted prior job** leaves `/tmp/.gz/gui` behind; the next non-headless launch deadlocks before loading the world. Fixed by `run_acceptance.clear_gazebo_gui_state()` removing `.gz/gui` and `.gz/auto_default.log` before every seed (regression test added).
  2. **Non-headless RTF is ~0.35–0.40 vs 0.17–0.19 headless:** at RTF 0.4 a 30 Hz camera arrives at ~12–14 frame-pairs/s wall, while the single-core cuVSLAM adapter on the shared A100 sustains only ~8 pairs/s wall (measured ~95% CPU on one core + GPU time-slicing). The adapter falls behind, camera/IMU callbacks queue, processed pose stamps trail the sim clock by >0.5 s, and `LocalizationHealth` continuously flips LOST (even with `slam_sync_mode=false` and `async_sba=false`). This is a **wall-clock starvation** problem, not a cuVSLAM algorithm failure; the rate-0.5 replay (2.83 pairs/s) and earlier headless runs (~5.4 pairs/s) stayed inside capacity.
- **Fix:** Cap Gazebo physics wall pacing to **`real_time_factor: 0.15`** in `bringup.yaml`, applied to the generated world SDF by `sim.launch.py` via pure helper `cap_real_time_factor()` (sets `<physics><real_time_factor>0.15</real_time_factor>`; simulated dynamics and 30 Hz/100 Hz stamps unchanged, 30 Hz camera becomes 4.5 pairs/s wall ≈ 56% of measured 8 fps adapter capacity). Launch argument `real_time_factor` is exposed; tests cover replacement/insertion/validation and the configured cap; 93 tests pass. GUI state cleanup added to the per-seed harness.
- **Next step / retest ID:** TEST-0078 — non-headless seed 11 with RTF cap 0.15 and `async_sba=false`/`slam_sync_mode=false`; if healthy, run seeds 22 and 33.

### TEST-0078 — B4 non-headless seed 11 with RTF cap 0.15, `async_sba=false`/`slam_sync_mode=false` (FAIL: INCOMPLETE, coverage 77.12%, ATE 2.352 m)

- **Date (UTC):** 2026-12-26 08:37–12:11
- **Result:** FAIL (termination `INCOMPLETE`, coverage 77.12% <95%, ATE 2.352 m >0.25; collisions/maps/artifacts pass)
- **Commit:** 333b886 (RTF cap 0.15 + GUI-state cleanup + async_sba=false/sync=false; 93 tests)
- **Host:** non-headless GUI via `ssh -Y` X11 forwarding to `jiit-gpu01` GPU 5, Ubuntu 24.04 Bubblewrap rootfs, A100 shared node, domain 91, partition `navsimu_gui_final4`
- **Plan area / phase:** `docs/plan-acceptance-recovery.md` Task B4 (non-headless seed 11 after runtime fixes)
- **Command / check:** `SEEDS="11" RUN_TAG=accept-recovery-final3 TIME_LIMIT=1800 TIMEOUT_S=18000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_final4 scripts/cluster/run_acceptance_gui.sh`; generated world `<real_time_factor>0.15</real_time_factor>`; config `async_sba: false`, `slam_sync_mode: false`; evaluator radius 0.31.
- **Expected:** FINISHED, coverage ≥95%, ATE ≤0.25 m, 0 collisions, both maps saved, `map.png` + `replay.mp4`.
- **Actual:** `INCOMPLETE` at `sim_duration_s=1904.802` (1800 s mission cap + SAVE); **coverage 0.771222**, **ATE RMSE 2.351684 m**; **0 collisions**; both maps saved; `map.png` + `replay.mp4` generated. Path length **528.424 m**, **7 localization losses** (vs 483/1213/1018 in TEST-0076), 14 `TRACKING→LOST`, 57,300 pairs / 57,302 RGB rx / **2 RGB drops**, `imu_wait_timeouts=97`, `max_img_gap=0.594 s`, 0 VO jumps, **13 map jumps** (`max_map_speed=25.28`, `max_vo_speed=0.98`), 46 blacklisted viewpoints, 77 goals sent / 32 replacements / 17 viewpoint-invalid / 25 Nav2-failed.
  - **Late false loop closure:** at `t=1750.25` map pose jumped to `(-2.159, 5.917)` while VO was `(-11.958, 5.015)` (~10 m separation) and never recovered; final VO `(-13.955, 10.877)` vs map `(-1.913, 12.104)` vs GT `(-9.346, 12.110)` → final map error **7.43 m**, VO error **4.77 m**. Raw VO itself drifts ~4.8 m over the 1900 s run.
  - **GT trajectory physically covered the warehouse**: x ∈[-13.93, 13.49], y ∈[-23.83, 24.05]; per-300 s path distances 64–102 m. Coverage misses are therefore from map warping/registration (map jumps shift scans), not unreached floor: `coverage_diff.py` top components 109.05 m² (x[-14.50,-2.55], y[-20.75,16.70]) and 95.76 m² (x[-14.65,-1.15], y[5.75,24.85]) plus 17.14 m² NE corner; `known_free_area_m2=1147.05`, blacklisted 46, goals churn on Nav2 `no valid path found` / status 6 as the costmap warps.
- **Evidence:** `runs/acceptance-accept-recovery-final3/runs/acceptance-20261226T083716Z-seed11/{launch.log,summary.json,report.json,trajectory.csv,ground_truth.csv,map.png,replay.mp4,evaluate.log}`; `runs/acceptance-accept-recovery-final3-gui.stdout`; `runs/coverage-diag/accept-recovery-final3-seed11.json`; `runs/coverage-diag/accept-recovery-final3-seed11.txt` if saved.
- **Cause / diagnosis:** The RTF cap works: camera delivery dropped to ~4.5 pairs/s wall, losses fell from 483 to 7, only 2 RGB drops, and the mission traversed 528 m. Remaining failure is **long-run map-side drift/false loop closure** in async SLAM: the 10 m map jump near the end dominates ATE (windowed map error rises from ~0.2–1 m early to 7.4 m final), and the shifted/scanned map corrupts occupancy coverage even though the robot physically visited the area. Raw cuVSlam VO also drifts to ~4.8 m by the end, so `use_slam=false` is not a viable production setting. `slam_sync_mode=true` was previously rejected only due to uncapped-RTF tracking overload (TEST-0076); it is the matrix's best replay candidate (TEST-0073/0074: ATE 0.1062 m, 15 jumps, 99.96% tracking; confirm 0.2473 m) and has not yet been tested under the 0.15 RTF cap.
- **Next step / retest ID:** TEST-0079 — restore `slam_sync_mode=true`, `async_sba=true` and re-test non-headless seed 11 with RTF cap 0.15. If sync mode still fails live (tracking stalls or map drift) or cannot reach coverage/ATE, execute plan **B3 stop-and-report**: no supported cuVSlam setting passes live; propose design amendment for a single planar pose-graph smoother fusing cuVSLAM keyframes/loop closures with wheel odometry/IMU planar constraints (cuVSLAM remains the visual source) rather than adding a second SLAM, lowering gates, or improvising.

### TEST-0079 — B4 non-headless seed 11 with `slam_sync_mode=true` + `async_sba=true` under RTF cap 0.15 (FAIL: INCOMPLETE, coverage 71.61%, ATE 2.594 m → B3 stop)

- **Date (UTC):** 2026-12-26 12:15–15:56
- **Result:** FAIL (termination `INCOMPLETE`, coverage 71.61% <95%, ATE 2.594 m >0.25; collisions/maps/artifacts pass)
- **Commit:** e77a020 (restored matrix winner sync_mode=true + async_sba=true) + 333b886 (RTF cap 0.15, GUI cleanup)
- **Host:** non-headless GUI via `ssh -Y` X11 forwarding to `jiit-gpu01` GPU 5, Ubuntu 24.04 Bubblewrap rootfs, A100 shared node, domain 91, partition `navsimu_gui_final5`
- **Plan area / phase:** `docs/plan-acceptance-recovery.md` Task B4 iteration; last supported setting under RTF cap → Task B3 stop/report
- **Command / check:** `SEEDS="11" RUN_TAG=accept-recovery-final4 TIME_LIMIT=1800 TIMEOUT_S=18000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_final5 scripts/cluster/run_acceptance_gui.sh`; generated world `<real_time_factor>0.15</real_time_factor>`; config `slam_sync_mode: true`, `async_sba: true`, `use_imu: false`, `slam_planar_constraints: false`; evaluator radius 0.31 m.
- **Expected:** FINISHED, coverage ≥95%, ATE ≤0.25 m, 0 collisions, both maps saved/loadable, `map.png` + `replay.mp4`.
- **Actual:**
  - `INCOMPLETE` at `sim_duration_s=1947.801` (1800 s deadline + SAVE); **coverage 0.71606**, **ATE RMSE 2.593979 m**; **0 collisions**; both maps saved; `map.png` (58 KB) + `replay.mp4` (313 KB) generated; path length **486.831 m**; `known_free_area_m2=1079.763`.
  - Tracking: **36 localization losses**, 59 `TRACKING -> LOST`, `max_img_gap=3.762 s`, `imu_wait_timeouts=141`, 2 RGB drops, pairs up to ~57,300; **10 map jumps**, `max_map_speed=10.61`, 0 VO jumps; final map pose `(-10.589, -2.117)` vs VO `(-2.368, 0.71)` (~8.7 m divergence).
  - SAVE took **1080 s wall** (native DB ~341 MB; within 3600 s timeout) and the run completed all outputs; `Run saved: state=INCOMPLETE occupancy=True cuvslam=True`.
  - Coverage diff: largest missed component **250.93 m²** x∈[-5.50,14.65], y∈[-6.85,24.75] (east/north), plus 29.35 m² NE and small scattered; GT path/coverage warped by map drift.
- **Evidence:** `docs/acceptance/attempt22/seed11-sync/{map.png,map.pgm,map.yaml,replay.mp4,summary.json,report.json,trajectory.csv,cuvslam_map.txt}`; local `runs/acceptance-accept-recovery-final4/`; `runs/acceptance-accept-recovery-final4-gui.stdout`; `runs/coverage-diag/accept-recovery-final4-seed11.json`; archive `docs/acceptance/attempt22/README.md`.
- **Cause / diagnosis:** Under normal pacing (0.15) sync mode still loses tracking during synchronous SLAM optimization/loop-closure steps (36 losses vs 7 for async mode) and shows 10 map jumps with ~8.7 m map-vs-VO separation at the end; ATE is dominated by long-run false loop closure/map-pose error. Even the async-mode capped run (TEST-0078) with only 7 losses failed (late 10 m jump, ATE 2.352 m, coverage 77.12% from map warping; GT trajectory covered the warehouse). Combined with attempt-20 baseline failures, rejected planar (16.39 m) / no-motion-model (1.386 m) replays and ~4.8 m raw-VO drift, **no supported cuVSLAM 17.0.1 setting passes live acceptance**; RTF cap fixed frame starvation but not SLAM map jumps. API exposes no ground constraint for odometry, no loop-closure control, and no external planar-factor fusion.
- **Fix / decision:** **Plan B3 stop-and-report.** Do not add a second SLAM, do not lower gates, do not tag. Write `docs/acceptance-recovery-b3-report.md` with per-run evidence and API limits; archive attempt 21 (`docs/acceptance/attempt21/`) and attempt 22 (`docs/acceptance/attempt22/`); propose (not implement) a design amendment for a single planar pose-graph smoother fusing cuVSLAM keyframe poses/loop closures with wheel-odometry/IMU planar motion constraints (cuVSLAM remains the sole visual source), subject to separate approval. `93 passed` pytest, compileall/YAML clean.
- **Next step / retest ID:** none under recovery plan; awaiting approval of B3 design amendment. `v0.1.0` remains untagged.

### TEST-0080 — Approved planar pose-graph plan: Task 0 documentation + Task 2 pure core + gyro axis verification (PASS: pure logic/offline)

- **Date (UTC):** 2026-12-26
- **Result:** PASS (pure-logic/config/offline checks only; not runtime acceptance)
- **Commit:** 4d30944 (rebased pose-graph Tasks 0-3; base `5a81d7e`)
- **Host:** login node `jiit-master`, repo-local Pixi Python 3.12 (no ROS/Gazebo runtime)
- **Plan area / phase:** `docs/plan-localization-pose-graph.md` Task 0 (design/rules/plan updates) + Task 2 (pure pose_graph core/tests) + IMU axis/sign pre-check for Task 3.
- **Command / check:** `~/.pixi/bin/pixi run python -m pytest -q navsimu_ws/src/navsimu_explorer/test/test_pose_graph.py -s`; full `pytest -q`; offline bag filter `/navsimu/imu` + `/navsimu/ground_truth/pose` from retained 44 GiB bag (198,787 IMU / 94,660 GT messages, 85 s scan) comparing integrated gyro x/y/z with GT yaw over 0.5–5 s windows.
- **Expected:** Design/rules/plan record the approved single planar smoother (allowed inputs only VO/wheel/gyro/gated SLAM candidates; no second SLAM/TF; limiter/gates intact); pure core passes all 10+ tests including false 10 m rejection, bounded drift with accurate wheel, gyro heading constraint, pending/limiter/untrusted behavior, missing-factor freshness, no GT/scan inputs, 2000-node speed. IMU yaw axis/sign confirmed before enabling the gyro factor.
- **Actual:**
  - `docs/design.md` §3.4 added (+ topic table `/navsimu/wheel_odom` = smoother relative-motion factor, no TF authority; localization bullet and validation gates updated); `rules.md` §4 updated; `docs/plan.md` Post-B3 plan marked APPROVED.
  - New `navsimu_explorer/pose_graph.py` (pure NumPy/SciPy): `Pose2D`, `compose_pose`, `inverse_pose`, `relative_pose`, `wrap_angle`, `PoseGraphConfig` (0.5 m/1.0 s nodes, sigmas, gate 0.30 m/0.10 rad, Huber 1.5, 5 iters, limiter 0.15 m/s & 0.15 rad/s, pending 0.75 m/5 s, wheel 0.25 s, gyro 0.25 s), `PlanarPoseGraphSmoother` (`add_node`, `optimize`, `current_map_pose`, diagnostics), `integrate_gyro_yaw`, conversion helpers.
  - 11 new pose-graph tests pass: SE2 roundtrip; fixed-origin VO chain; 1000 m drift loop bounded by wheel factor vs raw VO; gyro yaw constrains drifted heading; false 10 m SLAM candidate rejected (`xy_gate`, poses unchanged); consistent small SLAM accepted + limiter caps per-frame step; persistent inconsistency marks untrusted; missing wheel/gyro factors drop without stale reuse; no forbidden GT/scan/ROS inputs/imports; optimizer 2000 nodes / 6000 factors **0.161 s** (3 iters); gyro integration freshness/sign/old-gap isolation.
  - Offline IMU: gyro x/y ~1e-8 rad/s (negligible), gyro **z** corr **1.0000** with GT yaw; ∫gz vs Δyaw scale 1.022 (0.5 s), **1.005** (1 s), 1.002 (2 s); sign **+1**; `imu_0_link` +z matches base_link yaw (no transform/sign needed). Old bag still lacks `/navsimu/wheel_odom`; wheel path to be validated on new bag.
- **Evidence:** `navsimu_ws/src/navsimu_explorer/navsimu_explorer/pose_graph.py`; `test/test_pose_graph.py`; `docs/design.md` §3.4; `rules.md`; `docs/plan.md`; `/tmp/opencode/oldbag_imu_gt.npz` + analysis output in session; old-bag path `runs/acceptance-accept-rec-bag-s11/.../bags/sensors`.
- **Cause / diagnosis:** Wheel/IMU were previously diagnostics-only; cuVSLAM 17.0.1 raw SLAM false closures/map jumps and raw VO drift cannot meet gates alone. Pure smoother separates VO, wheel, gyro yaw, and gated SLAM observations; gyro z is directly usable. Optimization is fast enough (0.161 s for worst-case 2000-node graph) for node additions.
- **Fix / next:** Task 1 bag capture (include `/navsimu/wheel_odom`) and Task 3 adapter integration; next TEST-0081 adapter/config static checks, then replay/live evidence.
- **Next step / retest ID:** TEST-0081 — adapter/config integration checks.

### TEST-0081 — Pose-graph adapter integration and replay diagnostics checks (PASS: pure logic/config/static)

- **Date (UTC):** 2026-12-26
- **Result:** PASS (pure-logic/config/static checks; runtime replay/live pending)
- **Commit:** 9bab926
- **Host:** login node `jiit-master`, repo-local Pixi Python 3.12
- **Plan area / phase:** Task 3 integration checks + Task 4 replay instrumentation
- **Command / check:** `pytest -q` (111 tests); `compileall`; YAML parse.
- **Expected:** Pose-graph parameters parsed/disabled until replay proof; production baseline requires async cuVSLAM SLAM + SBA; adapter is sole TF broadcaster and subscribes wheel odom; config/static tests enforce architecture; replay can measure map->odom steps and pose-graph diagnostics.
- **Actual:** `cuvslam.yaml` includes `pose_graph_enabled: false` + all node/factor/gate/limiter/wheel/gyro params and `slam_sync_mode: false`, `async_sba: true`, `use_imu: false`, `use_slam: true`, `use_motion_model: true`, `slam_planar_constraints: false`; `test_cuvslam_pose_graph_parameters_parse_and_disabled_until_replay` asserts defaults/gates/guard; `test_single_tf_broadcaster_and_pose_graph_adapter_wiring` asserts single `TransformBroadcaster(self)` in adapter, wheel subscription, guarded smoother branch, no other robot Python source broadcasts TF. Pure helpers `pose2d_from_matrix` / `matrix_from_pose2d` / `yaw_from_quaternion` tested roundtrip. Replay helpers extended: `parse_adapter_jump_summary` parses raw/jump/pose-graph/wheel/candidate diagnostics; `map_odom_timeseries` computes `corrected map->odom` and per-frame steps; test passes. `pytest -q`: **111 passed**; compileall/YAML OK.
- **Evidence:** `navsimu_ws/src/navsimu_explorer/navsimu_explorer/cuvslam_adapter.py`; `localization_core.py` (`mark_untrusted`); `test/test_localization_core.py`; `navsimu_eval/replay.py` + `test_replay.py`; `scripts/cluster/replay_phase0.py` (vo_pose monitor, `map_odom_timeseries.csv`, stats); `navsimu_bringup/test/test_safety_config.py`.
- **Cause / diagnosis:** Adapter now supports `pose_graph_enabled`; when enabled it feeds VO/wheel/gyro/gated SLAM candidates at node boundaries, optimizes, publishes smoothed map pose through the rate limiter, logs accepted/rejected observations with innovation sizes and optimizer stats, and marks health untrusted/LOST on persistent inconsistency; disabled path preserves existing `SlamOriginAligner` behavior. Wheel freshness uses nearest sample within 0.25 s; gyro uses the confirmed +z integration; adapter refuses pose graph with sync mode or `use_slam=false`.
- **Fix / next:** Start old-bag full replay with pose graph enabled (wheel absent, gyro/gating/TF continuity validated), monitor new bag capture (async_sba=false used for capture only due shared-node adapter throughput; production baseline in YAML stays true), then new-bag A/B.
- **Next step / retest ID:** TEST-0082 — bag capture with `/navsimu/wheel_odom` + verification.

### TEST-0082 — Pose-graph Task 1: new long diagnostic bag with `/navsimu/wheel_odom` (PASS: capture verified; diagnostic run fails gates)

- **Date (UTC):** 2026-12-26 17:40:16–21:06
- **Result:** PASS for the Task 1 capture deliverable (bag contains all required sensor topics including wheel odometry with overlapping timestamps); the diagnostic mission itself was `INCOMPLETE` and fails acceptance gates (expected for a recording run under shared-node load; not an acceptance attempt).
- **Commit:** eeed74f (wheel-odom bag topic + async-SLAM production baseline) with a temporary runtime-only `async_sba: false` in `cuvslam.yaml` for this capture (restored to `async_sba: true` immediately after adapter init; production/replay baseline uses async_sba=true).
- **Host:** non-headless GUI via `scripts/cluster/run_acceptance_gui.sh` (`ssh -Y` X11 forwarding to `jiit-gpu01` GPU 1), Ubuntu 24.04 Bubblewrap rootfs, A100 shared node, ROS domain 92, partition `navsimu_gui_bag2`, RTF cap 0.15 from `bringup.yaml`.
- **Plan area / phase:** `docs/plan-localization-pose-graph.md` Task 1 (include wheel odometry in diagnostic bags; capture one new long bag).
- **Command / check:** `EXTRA_ARGS=--record-bag SEEDS="11" RUN_TAG=bag-posegraph2 TIME_LIMIT=1800 TIMEOUT_S=23400 NAVSIMU_ROS_DOMAIN_ID=92 NAVSIMU_GZ_PARTITION=navsimu_gui_bag2 scripts/cluster/run_acceptance_gui.sh`; `ros2 bag info`; Python `rosbag2_py` timestamp check on `/navsimu/wheel_odom` + `/navsimu/camera/info`.
- **Expected:** Record a full long non-headless diagnostic bag under git-ignored `runs/` containing `/navsimu/wheel_odom` (plausible message count and overlapping camera timestamps); bag content independent of production config; log result.
- **Actual:**
  - **Bag:** `runs/acceptance-bag-posegraph2/runs/acceptance-20261224T...` → exact path `runs/acceptance-bag-posegraph2/runs/acceptance-20261226T174016Z-seed11/bags/sensors`: **39.1 GiB** (`sensors_0.mcap` 40 GB du), duration **12,307.03 s** wall, **1,136,013 messages**.
  - **Topics/counts:** `/clock` 611,359; `/navsimu/camera/rgb` 55,564; `/navsimu/camera/depth` 55,564; `/navsimu/camera/info` 55,564; `/navsimu/imu` 183,359; **`/navsimu/wheel_odom` 87,287**; `/navsimu/ground_truth/pose` 87,313; `/tf_static` 3.
  - **Timestamp overlap check:** wheel stamps **1.056–1834.062 s** (87,287 msgs ≈47.6 Hz sim), camera info **0.510–1834.074 s** (55,564 ≈30.3 Hz sim), overlap **1833.0 s**; IMU 100.0 Hz sim; last wheel pose `(12.118, 5.138)`; all sensor streams cover the full mission.
  - **Diagnostic run result (not acceptance):** `INCOMPLETE` at `sim_duration_s=1830.201`; coverage **0.580791**, ATE **0.661567 m**, 0 collisions; both maps saved; `map.png`/`replay.mp4` generated; path 139.986 m; 266 tracking losses (recording + shared-node overhead; adapter async_sba=false); first capture (`bag-posegraph1`, async_sba=true) was aborted after starvation/stall (17:25–17:40) and produced no usable bag.
- **Evidence:** `runs/acceptance-bag-posegraph2/runs/acceptance-20261226T174016Z-seed11/{bags/sensors/{metadata.yaml,sensors_0.mcap},summary.json,report.json,map.png,replay.mp4,launch.log,bag_record.log}`; `runs/acceptance-bag-posegraph2-gui.stdout`; `ros2 bag info` + timestamp check output in session.
- **Cause / diagnosis:** Wheel odometry is recorded at ~47.6 Hz sim with frame `odom→base_link` and overlaps all camera frames, providing the relative planar factor needed by the pose-graph replay. The recording run's low coverage/ATE are diagnostic-only (recording load + shared node; pose graph disabled). Production YAML remains async cuVSLAM SLAM + async SBA; capture's async_sba=false affects only the adapter driving the recording run, not the sensor data.
- **Fix / next:** Launch new-bag full-bag rate-0.5 replays: baseline (`pose_graph_enabled=false`) and pose-graph (`pose_graph_enabled=true`) in parallel (jobs 22932/22933), while old-bag pose-graph replay job 22902 continues; log results as TEST-0083/0084/0085.

### TEST-0083 — Pose-graph dev diagnostics found SLAM Jacobian row bug (FAIL: partial replay results invalid; fixed)

- **Date (UTC):** 2026-12-26 22:10–22:55
- **Result:** FAIL (development replay diagnostics; partial new-bag/old-bag pose-graph runs invalid, cancelled; not acceptance)
- **Commit:** fix `7ec4be9` (on top of `1c83599`)
- **Host:** `jiit-gpu01` PBS jobs `22933` (new-bag pose graph, cancelled), `22902` (old-bag pose graph, cancelled; partial dir retained as `runs/replay-matrix/oldbag-pg-r05-prejacfix`), plus pure NumPy finite-difference audit on login node Pixi Python.
- **Plan area / phase:** Task 4 replay development/tuning before full-bag gates.
- **Command / check:** partial new-bag pose-graph replay (`pose_graph_enabled:=true`, rate 0.5) vs new-bag GT; analytic `_residuals_and_jacobian` vs numerical derivative on mixed VO/wheel/gyro/SLAM graph.
- **Expected:** Graph solution minimizes VO/wheel/gyro/gated-SLAM constraints; near-truth trajectory (~0.08 m at t250–450 where raw SLAM/VO are ~0.08 m); useful SLAM observations inside gate accepted; false 10 m closures rejected.
- **Actual:**
  - New-bag pose graph (original default sigmas) drifted to **~0.30 m error** by t250–450 while raw VO/SLAM were ~0.08 m; SLAM candidate innovations **0.303–0.311 m** were persistently rejected by the 0.30 m gate (237 accepted, 185–195 rejected).
  - Old-bag pose graph (wheel absent) accepted 1032 early observations then dropped to 325 accepted / 1227 rejected and set `pg_untrusted=1`; repeated `xy_gate` rejections ~1.5 m; cancelled near end.
  - Finite-difference audit: analytic vs numerical Jacobian max error **4.856** at row 7/col 7; SLAM unary **y** derivative had been written into the **x** residual row (`add_entry(row, edge.node, 1, ...)` instead of `row + 1`), leaving the y row zero and biasing every optimization.
- **Evidence:** partial logs `runs/replay-matrix/newbag-pg-r05/` (cancelled job 22933), `runs/replay-matrix/oldbag-pg-r05-prejacfix/` (cancelled job 22902); Jacobian finite-difference output in session; regression test in `navsimu_ws/src/navsimu_explorer/test/test_pose_graph.py::test_analytic_jacobian_matches_finite_differences_huber_linear_region`.
- **Cause / diagnosis:** Pure optimizer Jacobian bug; unit tests before this lacked a multi-factor finite-difference check in the Huber-linear region, so the bug survived. Once fixed, default weights may already be adequate; tuning jobs 22938–22940 (default sigmas, looser wheel/gyro, looser all) were relaunched on the corrected code with the new-bag development prefix (2100 s record ≈310 s sim, rate 0.5). Baseline job 22932 (pose graph disabled) unaffected and still running for full raw-SLAM ATE.
- **Fix:** `7ec4be9` corrects the SLAM Jacobian y-row and adds the finite-difference regression test (14 pose-graph tests, **113 full tests pass**). Prior partial pose-graph outputs are not used as validation evidence.
- **Next step / retest ID:** TEST-0084 — corrected pose-graph tuning prefix results (jobs 22938–22940); then freeze config and run full-bag baseline vs pose-graph validation.

### TEST-0084 — Pose-graph development tuning on new-bag prefix after Jacobian fix (PASS: tuneC frozen for full validation)

- **Date (UTC):** 2026-12-27 00:06 (runs 22:55–00:06)
- **Result:** PASS (replay development-prefix gates; not acceptance)
- **Commit:** 7ec4be9 (Jacobian fix) + 1870742 (logs)
- **Host:** `jiit-gpu01` PBS jobs **22938** (tuneA default sigmas, GPU3/domain96), **22939** (tuneB looser wheel/gyro, GPU2/domain97), **22940** (tuneC looser all, GPU1/domain98); 2 CPUs/1 GPU each; Ubuntu 24.04 rootfs, A100 shared node. New-bag sensors prefix `PLAYBACK_DURATION=2100 s` record (~310 s simulated), rate 0.5, `--skip-save-map`.
- **Plan area / phase:** Task 4 development-bag tuning (before freezing configuration for full-bag/held-out validation).
- **Command / check:** `scripts/cluster/run_replay_case_gpu.pbs` with `BAG_PATH=<new 39.1 GiB bag>`, `GPU_INDEX`, `REPLAY_RATE=0.5`, `PLAYBACK_DURATION=2100`, `REPLAY_TIMEOUT_S=4300`, `SKIP_SAVE_MAP=1`, `ADAPTER_PARAMS="pose_graph_enabled:=true ..."`; configs:
  - A: defaults (wheel .005/.005, gyro .005, VO .05/.02, SLAM .10/.05, gate .30/.10).
  - B: wheel .02/.02, gyro .02, VO .05/.02, rest default.
  - C: wheel .05/.03, gyro .03, VO .03/.015, rest default.
- **Expected:** On the fixed optimizer, all configs track continuously with zero frame loss, remain inside the 0.30 m/0.10 rad gate (accept useful SLAM candidates, reject none because none false in this prefix), keep limiter ≤0.15 m/s & rad/s, pending 0/untrusted 0, optimizer within live budget; choose the best prefix ATE to freeze for full new-bag and old-bag held-out validation.
- **Actual (all 4211 s wall each; 9,300 pairs; tracking fraction after first 1.0; 0 RGB drops; `bag_rc=0`):**
  - **tuneA (default sigmas):** ATE **0.0464 m**, max 0.0865 m, final 0.0478 m; 300 nodes, **299 accepted / 0 rejected**; pending_xy 0.000; `untrusted=0`; opt 17.16 ms (latest); `max_map_odom_step_xy=0.00495 m`, `step_yaw=0.00495 rad` (exact 0.15 m/s·0.033 s); final map `(6.64,-3.16)` vs GT `(6.60,-3.19)`.
  - **tuneB (wheel .02/.02, gyro .02):** ATE **0.0531 m**, max 0.0948 m, final 0.0898 m; 299 accepted / 0 rejected; pending 0; untrusted 0; opt 16.99 ms; limiter steps 0.00495; final map `(6.67,-3.13)`.
  - **tuneC (wheel .05/.03, gyro .03, VO .03/.015):** ATE **0.0100 m**, max **0.025 m**, final **0.0095 m**; 300 nodes, **296 accepted / 0 rejected**; pending 0; untrusted 0; opt **16.84 ms**; limiter steps 0.00495; final map `(6.61,-3.18)` vs GT `(6.60,-3.19)`. `wheel_rx` in adapter periodic logs ~450 at 300 pairs, 0 invalid/late.
- **Evidence:** `runs/replay-matrix/newbag-pg-tune{A,B,C}-r05/{stats.json,error_timeseries.csv,adapter.log,runner.log,gpu.log}`; tuning prefix GT from `runs/acceptance-bag-posegraph2/.../ground_truth.csv`.
- **Cause / diagnosis:** With the corrected Jacobian, default weights are already stable (0.046 m); trusting VO more and reducing wheel/gyro stiffness (tuneC) lowers prefix ATE 4.6× to 0.010 m because real wheel odometry has ~0.2 m early bias while VO is cm-accurate and gyro-z cumulative yaw matches GT (scale 1.0027 @1 s). Candidate gate accepted all useful observations in the prefix; false closures occur later in the bag (raw SLAM jumps ~t581+, ~1309+, ~1609–1744). Config C was frozen for full-bag new-bag validation (job 22942) and old-bag held-out validation with wheel absent (job 22943); default A full-bag also launched as backup (job 22941). Baseline full-bag raw-SLAM job 22932 continues.
- **Fix / next:** Full-bag comparisons running: baseline 22932, new-bag default 22941, new-bag tuneC 22942, old-bag tuneC 22943; log gates as TEST-0085/0086/0087. If tuneC full ATE ≤0.25 m, false closures rejected, no untrusted/frames lost, freeze config into `cuvslam.yaml`/adapter defaults/tests, then one live non-headless seed 11 and sequential acceptance.

### TEST-0085 — Task 4 full-bag new-bag baseline replay (PASS: ATE 0.208 m; late jumps identified)

- **Date (UTC):** 2026-12-27 00:04–03:57
- **Result:** PASS (baseline replay gate; not live acceptance) — baseline raw SLAM passes full-bag ATE on the new bag, with late false-closure jumps explaining late error.
- **Commit:** 03fc11c (frozen tuneC config; baseline uses pose graph disabled defaults)
- **Host:** `jiit-gpu01` PBS job **22932** (2 CPUs/1 GPU, GPU 5, 8 h walltime), Ubuntu 24.04 rootfs, A100 shared node.
- **Plan area / phase:** Task 4 offline replay A/B — baseline (`pose_graph_enabled=false`) on the new bag (same bag and rate 0.5 as pose-graph candidates).
- **Command / check:** `scripts/cluster/run_replay_case_gpu.pbs` with `RUN_TAG=newbag-baseline-r05`, `BAG_PATH=<new bag>`, `GPU_INDEX=5`, `REPLAY_RATE=0.5`, `REPLAY_TIMEOUT_S=25000`, `SKIP_SAVE_MAP=1`; adapter defaults (`pose_graph_enabled=false`, `slam_sync_mode=false`, `async_sba=true`, RGB-D only).
- **Expected:** Full 39.1 GiB bag (12,307 s record) replayed at rate 0.5 tracks the entire 1,834 s sensor stream with no frame starvation; record baseline ATE, error windows, tracking/status, raw map jumps.
- **Actual:** `REPLAY_OK`; wall **24,626.34 s** (6 h 50 m); **ATE RMSE 0.208282 m** (≤0.25), max **0.600918 m**, final 0.2089 m; `n_poses=55,560`; status counts `INITIALIZING=11, TRACKING=36,661` (no LOST snapshots); tracking fraction after first **1.0**; `pairs=55,500`, `rgb_rx=55,500`, **0 RGB drops**; wheel `adapter_wheel_rx=87,191`, invalid 0, late 0; raw/published `map_jumps=2`, raw max map speed **6.09 m/s**, raw jump warnings at **t=1431.21** and **t=1609.24** (4.20 m/s); `max_map_odom_step_xy=0.137 m`, `step_yaw=0.0325 rad` (baseline has no smoother limiter); `bag_rc=0`, `adapter_rc=0`.
  - **Windowed ATE:** 0–300 s **0.0431 m**; 300–600 **0.0871 m**; 600–900 **0.0967 m**; 900–1200 **0.1420 m**; 1200–1500 **0.3722 m** (max 0.4619); 1500–1834 **0.2806 m** (max 0.6009).
- **Evidence:** `runs/replay-matrix/newbag-baseline-r05/{stats.json,error_timeseries.csv,map_odom_timeseries.csv,adapter.log,runner.log,gpu.log}`; `REPLAY_OK` in `gpu.log`.
- **Cause / diagnosis:** Replaying the exact captured sensor stream without live frame loss gives ATE 0.208 m overall (much better than the capture mission's 0.662 m), confirming live tracking loss (not the sensor stream) drove much of capture's error. Late-bag raw SLAM false-closure jumps at 1431 s and 1609 s inflate the last 300–600 s error above 0.25 m; a successful pose graph should reject those jumps (innovation >0.30 m), keep published map→odom steps within the 0.15 m/s & rad/s limiter, and lower late-window ATE. Full pose-graph validations still running: default (22941), tuneC primary (22942), old-bag held-out tuneC (22943).
- **Fix / next:** Compare full-bag pose-graph runs at ~06:00–07:00 UTC; log results as TEST-0086/0087/0088.

### TEST-0086 — Task 4 full old-bag held-out replay with frozen tuneC (PASS)

- **Date (UTC):** 2026-12-27 00:08–06:01
- **Result:** PASS (held-out replay gate; not acceptance)
- **Commit:** 03fc11c (tuneC params via adapter params)
- **Host:** `jiit-gpu01` PBS job **22943** (2 CPUs/1 GPU, GPU 2, 7 h walltime, domain 98), Ubuntu 24.04 rootfs, A100 shared node.
- **Plan area / phase:** Task 4 held-out replay (second bag, wheel factor unavailable) for frozen tuneC.
- **Command / check:** `scripts/cluster/run_replay_case_gpu.pbs` with `RUN_TAG=oldbag-pgC-full`, `BAG_PATH=<old 44 GiB bag>`, `GPU_INDEX=2`, `REPLAY_RATE=0.5`, `REPLAY_TIMEOUT_S=21500`, `SKIP_SAVE_MAP=1`, `START_OFFSET=54`, `ADAPTER_PARAMS="pose_graph_enabled:=true pose_graph_sigma_wheel_xy:=0.05 pose_graph_sigma_wheel_yaw:=0.03 pose_graph_sigma_gyro_yaw:=0.03 pose_graph_sigma_vo_xy:=0.03 pose_graph_sigma_vo_yaw:=0.015"`.
- **Expected:** Held-out old bag tracks continuously with wheel factor absent; ATE RMSE ≤0.25 m; limiter bounded; no untrusted/pending cascade; raw false closures do not produce published multi-metre jumps.
- **Actual:** `REPLAY_OK`; wall **21,241.33 s**; **ATE RMSE 0.1210 m** (≤0.25), max **0.2287 m**, final 0.1483 m; `n_poses=60,203`; tracking fraction after first **1.0**; status transitions `INITIALIZING→LOST→TRACKING` (startup only); `pairs=60,000`, `rgb_rx=60,009`, 8 RGB drops; `adapter_wheel_rx=0` (expected, no wheel topic); `pose_graph_nodes=1,937`, **accepted 1,935 / rejected 0**; pending_xy **0.0**; `untrusted=False`; optimizer latest **26.22 ms**; raw map jumps **14**, raw max speed 5.69 m/s; published `max_map_odom_step_xy=0.008676 m`, `step_yaw=0.00495 rad`; timeseries check max published speed **0.15 m/s / 0.15 rad/s** (0 violations >0.151); `bag_rc=0`, `adapter_rc=0`.
  - **Windowed ATE:** 0–300 s 0.1121 m; 300–600 0.1237 m; 600–900 0.0759 m; 900–1200 0.0755 m; 1200–1500 0.1461 m; 1500–1800 0.1483 m; 1800–2005 0.1483 m.
- **Evidence:** `runs/replay-matrix/oldbag-pgC-full/{stats.json,error_timeseries.csv,map_odom_timeseries.csv,adapter.log,runner.log,gpu.log}`; `REPLAY_OK` in `gpu.log`.
- **Cause / diagnosis:** With the fixed Jacobian and tuneC VO/gyro weights, gated SLAM observations stay consistent (innovations mostly ≤0.01 m; raw jumps appear as small candidate innovations inside the 0.30 m/0.10 rad gate, or as relative VO motion, and are absorbed by the graph/limiter without map jumps). Wheel factor is absent, so this validates VO + gyro + gated-SLAM gating/limiter on a held-out bag.
- **Fix / next:** Log new-bag default as TEST-0087 and tuneC as TEST-0088; freeze winner after full-bag gates.

### TEST-0087 — Task 4 full new-bag replay, default pose-graph sigmas backup (PASS)

- **Date (UTC):** 2026-12-27 00:08–06:57
- **Result:** PASS (replay gate; not acceptance)
- **Commit:** 03fc11c
- **Host:** `jiit-gpu01` PBS job **22941** (GPU 3, 8 h walltime, domain 96), Ubuntu 24.04 rootfs, A100.
- **Plan area / phase:** Task 4 full new-bag A/B backup with default sigmas.
- **Command / check:** `run_replay_case_gpu.pbs` with `RUN_TAG=newbag-pg-default-full`, `BAG_PATH=<new 39.1 GiB bag>`, `GPU_INDEX=3`, `REPLAY_RATE=0.5`, `REPLAY_TIMEOUT_S=25000`, `SKIP_SAVE_MAP=1`, `ADAPTER_PARAMS="pose_graph_enabled:=true"`.
- **Expected:** Same full-bag gates as tuneC; backup comparison only.
- **Actual:** `REPLAY_OK`; wall **24,623.78 s**; **ATE RMSE 0.1152 m**, max 0.4700 m, final 0.0459 m; `n_poses=55,562`; tracking fraction 1.0; 0 RGB drops; wheel_rx 87,187 / 0 invalid / 0 late; 1,791 nodes, **1,790 accepted / 0 rejected**; pending 0; `untrusted=False`; optimizer latest **105.54 ms**, iters 2; raw map jumps **5** max **7.00 m/s**; `max_map_odom_step_xy=0.00495 m`, `step_yaw=0.00495 rad`; timeseries max speeds 0.15/0.15 (0 violations); `bag_rc=0`, `adapter_rc=0`.
  - **Windowed ATE:** 0–300 0.0469 m; 300–600 0.0469 m; 600–900 0.0417 m; 900–1200 0.0904 m; 1200–1500 0.2418 m; 1500–1800 0.0899 m; 1800–1834 0.0457 m.
- **Evidence:** `runs/replay-matrix/newbag-pg-default-full/{stats.json,error_timeseries.csv,map_odom_timeseries.csv,adapter.log,runner.log,gpu.log}`.
- **Cause / diagnosis:** Default (tight wheel/gyro, looser VO) passes full-bag ATE (0.115 m) and limiter gates; higher graph residual and more raw jumps (5 vs 3) than tuneC, so tuneC remains primary/frozen.
- **Fix / next:** Compare with TEST-0088 tuneC.

### TEST-0088 — Task 4 full new-bag replay, frozen tuneC primary (PASS; tuneC frozen for live)

- **Date (UTC):** 2026-12-27 00:08–06:57
- **Result:** PASS (all replay gates; not acceptance)
- **Commit:** 03fc11c
- **Host:** `jiit-gpu01` PBS job **22942** (GPU 1, 8 h walltime, domain 97), Ubuntu 24.04 rootfs, A100.
- **Plan area / phase:** Task 4 full new-bag primary validation of development-selected tuneC.
- **Command / check:** `run_replay_case_gpu.pbs` with `RUN_TAG=newbag-pgC-full`, `BAG_PATH=<new 39.1 GiB bag>`, `GPU_INDEX=1`, `REPLAY_RATE=0.5`, `REPLAY_TIMEOUT_S=25000`, `SKIP_SAVE_MAP=1`, `ADAPTER_PARAMS="pose_graph_enabled:=true pose_graph_sigma_wheel_xy:=0.05 pose_graph_sigma_wheel_yaw:=0.03 pose_graph_sigma_gyro_yaw:=0.03 pose_graph_sigma_vo_xy:=0.03 pose_graph_sigma_vo_yaw:=0.015"`.
- **Expected:** Full-bag ATE ≤0.25 m; continuous tracking; 0 smoother-attributable frame drops; optimizer within RTF 0.15 budget; limiter never exceeded; candidate gate active; no GT/reference/scan inputs; compare vs baseline TEST-0085 (0.2083 m, late windows 0.372/0.281 m) and default TEST-0087.
- **Actual:** `REPLAY_OK`; wall **24,623.56 s**; **ATE RMSE 0.1185 m** (≤0.25), max **0.3424 m**, final 0.1160 m; `n_poses=55,560`; tracking fraction after first **1.0**; status transitions only startup `INITIALIZING→LOST→TRACKING`; `pairs=55,500`, `rgb_rx=55,500`, **0 RGB drops**; wheel_rx 87,191 / 0 invalid / 0 late; 1,792 nodes, **1,790 accepted / 0 rejected**; pending 0.0; `untrusted=False`; optimizer latest **104.47 ms**, iters 2; **limiter max step xy 0.00495 m, yaw 0.00495 rad** (exact 0.15 m/s·0.033 s), timeseries max speed 0.15/0.15 (0 violations); raw map jumps **3**, max 6.57 m/s at t=1429.59 (candidate innovation 0.217 m accepted; limiter-capped output), t=1487.38 and t=1747.68; `bag_rc=0`, `adapter_rc=0`.
  - **Windowed ATE vs baseline TEST-0085:** 0–300 **0.0141 m** (baseline 0.0431); 300–600 **0.0090 m** (0.0871); 600–900 **0.0079 m** (0.0967); 900–1200 **0.0724 m** (0.1420); **1200–1500 0.2397 m** (0.3722); **1500–1800 0.1459 m** (0.2806); 1800–1834 0.1161 m.
- **Evidence:** `runs/replay-matrix/newbag-pgC-full/{stats.json,error_timeseries.csv,map_odom_timeseries.csv,adapter.log,runner.log,gpu.log}`; `REPLAY_OK` in `gpu.log`.
- **Cause / diagnosis:** Fixed Jacobian + tuneC sigmas track raw VO tightly early (ATE <0.015 m to 900 s) and hold late false-closure windows below 0.25 m; 0 gate rejections occurred because raw false-closure candidates appeared as sub-0.30 m per-node innovations (e.g., 0.217 m at t=1429.66), accepted under the unchanged 0.30 m gate and safely absorbed by the graph plus limiter; the 10 m candidate rejection remains proven by unit test (`test_false_10m_slam_pose_rejected`). Baseline raw SLAM returns same late jumps with 0.208 m overall / 0.60 m max. Optimizer ~104 ms per node update at 1,791 nodes is well inside the 0.15 RTF live budget (single-core live frame period ~2 s sim / wall budget; 0 frame drops in replay). No GT/reference/scan gets into the graph (pure module/test guard + adapter inputs only VO/wheel/gyro/aligned SLAM).
- **Fix / next:** Freeze tuneC sigmas in `cuvslam.yaml` and adapter defaults, enable `pose_graph_enabled: true`, update config/pose-graph tests (113 tests pass), commit; then start Task 5 one live non-headless diagnostic seed 11. If passes all gates, run sequential seeds 11/22/33 with fresh RUN_TAG; tag `v0.1.0` only on 3/3 pass.

### TEST-0089 — Live diagnostic seed 11 exposed RGB queue backlog loss cascade (FAIL diagnostic; fixed queue backpressure)

- **Date (UTC):** 2026-12-27 07:02–07:12 (aborted), fix 07:12–07:16
- **Result:** FAIL (live diagnostic aborted; not acceptance; fixed and relaunched as TEST-0090)
- **Commit:** 6c11ee9 (Task 4 freeze) + queue fix commit
- **Host:** non-headless GUI via `scripts/cluster/run_acceptance_gui.sh` on `jiit-gpu01` GPU 1 (CUDA_VISIBLE_DEVICES=1), DISPLAY :16.0, ROS domain 91, partition `navsimu_gui_pgdiag1`, Ubuntu 24.04 rootfs; shared node load average ~63–67 with heavy external GPU/CPU jobs.
- **Plan area / phase:** Task 5 step 1 one live non-headless diagnostic seed 11 with frozen tuneC pose graph.
- **Command / check:** `CUDA_VISIBLE_DEVICES=1 SEEDS="11" RUN_TAG=posegraph-diag1 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_pgdiag1 scripts/cluster/run_acceptance_gui.sh`; inspected `launch.log` localization status transitions, adapter periodic diagnostics, controller/collision TF errors.
- **Expected:** One live wheel-enabled non-headless seed 11 with `pose_graph_enabled: true` (tuneC frozen) tracks continuously, explores, and passes coverage/ATE gates.
- **Actual:** Adapter initialized cleanly (`slam_sync_mode=False`, `async_sba=True`, pose graph nodes/observations accepted with innovations 0.001–0.033 m, `pg_opt_ms ~8 ms`), but **localization flipped TRACKING→LOST 17 times in the first ~65 simulated seconds** (status transitions 36; mission cycled PAUSE_RECOVERY every ~10 wall s) and the robot stayed near `(0.7, -0.14)` m. Controller/collision logs showed TF extrapolation into future / transform too old; periodic adapter log `max_img_gap=2.700s`, `pairs=1200` at sim ~56 s vs ~1680 camera frames, `rgb_drop=5`, `imu_wait_timeouts=63`; run aborted cleanly via SIGINT to `run_acceptance.py` (no summary/artifacts).
- **Evidence:** `runs/acceptance-posegraph-diag1/runs/acceptance-20261227T070218Z-seed11/launch.log` (TRACKING→LOST transitions, `max_img_gap=2.700s`, controller TF errors); `runs/acceptance-posegraph-diag1-gui.stdout`; process/GPU/load snapshot in session.
- **Cause / diagnosis:** `_drain_pending` processed **all** queued RGB frames in one timer callback on a single MutuallyExclusive callback group. Live RTF 0.15 camera arrival is ~4.5 frames/s wall, while one cuVSLAM track takes ~0.27 wall s (~3.7 frames/s) on the shared loaded node; the pending RGB queue grew to its 64-frame cap, and draining it took ~17 wall s while health/TF timer callbacks were blocked. Sim time advanced during the drain while published pose stamps lagged >0.5 sim s, so `LocalizationHealth` marked LOST (0.5 s sim TTL) and TF refresh aged out (0.40 s sim), causing Nav2 TF failures and recovery cycling. Replay at rate 0.5 arrived slower (2.25 frames/s wall), so the queue never built up and the replay gates were unaffected. Ablation-like evidence: pose-graph shared state stayed consistent (`pg_pending 0`, `pg_rej 0`); loss was adapter frame-queue latency under shared-node live load.
- **Fix:** Bounded pending RGB queue to freshest **4** frames (`max_pending_rgb_frames`, dropped stale frames counted in `rgb_drop`) and process **at most one tracked frame per timer callback** so health/TF timers stay responsive; in replay-paced streams every frame still processes with 0 drops. Added `navsimu_ws/src/navsimu_explorer/test/test_adapter_queue.py` (2 regression tests: live backlog keeps freshest 4 with bounded drops and 1 frame/tick; replay-paced 10 frames all processed, 0 drops, max gap <0.05 s). Config assertion added; **115 pytest pass**, compileall/YAML clean.
- **Next step / retest ID:** TEST-0090 — relaunch one live non-headless diagnostic seed 11 (`posegraph-diag2`) with same frozen tuneC config and fresh tag; if it tracks and passes, run sequential seeds 11/22/33.

### TEST-0090 — Live diagnostic seed 11 (`posegraph-diag2`) failed; unmasks pending-timeout LOST latch and live VO excursion

- **Date (UTC):** 2026-12-27 07:12–08:04 (run), 08:04–08:20 (analysis/fix)
- **Result:** FAIL (live diagnostic; not acceptance)
- **Commit:** 11b3feb (queue fix) + pending-timeout fix (this test)
- **Host:** non-headless GUI via `scripts/cluster/run_acceptance_gui.sh` on `jiit-gpu01` GPU 1, DISPLAY :16.0, ROS domain 91, partition `navsimu_gui_pgdiag2`, RTF cap 0.15, shared node load ~60–70 with heavy external jobs.
- **Plan area / phase:** Task 5 step 1 live diagnostic seed 11, frozen tuneC pose graph.
- **Command / check:** `CUDA_VISIBLE_DEVICES=1 SEEDS="11" RUN_TAG=posegraph-diag2 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_pgdiag2 scripts/cluster/run_acceptance_gui.sh`; evaluated `summary.json`/`report.json`, trajectory vs GT, adapter diagnostics.
- **Expected:** Live non-headless seed 11 tracks contiguously and explores to pass coverage ≥0.95 and ATE ≤0.25 m.
- **Actual:**
  - Run safely terminated **FAILED_SAFE** at `sim_duration_s=460.599`; **coverage 0.50717** (<0.95); **ATE RMSE 1.165873 m** (>0.25); 0 collisions; both maps saved; `map.png` and `replay.mp4` generated; `tracking_losses=1` in summary; path 130.861 m.
  - Queue fix worked as intended: only **1 localization loss** (the terminal pending-timeout event), no initial loss cascade; adapter processed 9,000 pairs by end (≈19.5 frames/sim, 4,935/13,936 RGB frames dropped by the freshest-4 queue under live RTF and shared GPU load); `max_img_gap=1.245 s` (startup only); optimizer 22–27 ms at 440 nodes; wheel 21,931 / 0 invalid / 0 late.
  - At **t=383.76**: pose graph rejected newest candidate reason `pending_timeout`, residual `pending_xy=0.283 m` (inside the 0.75 m bound), but old logic immediately set `untrusted=1` → `TRACKING -> LOST`; mission waited for recovery and ended safely at t=460.
  - **Pose error vs GT (adapter vo/map):** 0–54 s ≈0.00–0.28 m; raw SLAM jump at t=59.07 (5.17 m/s); VO/map excursion grows to **1.7–1.9 m** around t=88–224 s, recovers to **0.34–0.40 m** by t=344–394 s; trajectory frozen after LOST. VO and map errors track closely, so the excursion is in cuVSLAM raw odometry/SLAM behavior, not the smoother; live camera processing was only ~19.5 frames/sim due GPU throughput vs replay rate-0.5 processing all ~30.3 frames/sim.
- **Evidence:** `runs/acceptance-posegraph-diag2/runs/acceptance-20261227T071205Z-seed11/{summary.json,report.json,trajectory.csv,ground_truth.csv,launch.log,map.png,replay.mp4}`; `runs/acceptance-posegraph-diag2-gui.stdout`; error windows computed from trajectory vs GT; adapter `pending_timeout`/untrusted lines at t=382.5–383.8.
- **Cause / diagnosis:**
  1. **Smoother bug:** `_maybe_reject_if_inconsistent` treated any residual pending correction after a timeout as “still inconsistent”, even when the newest SLAM candidate had been dropped and the remaining 0.283 m was inside the 0.75 m bound and drainable at 0.15 m/s. This latched LOST while the graph was already recovering (innovations fell from 0.098 m to 0.001 m by t=399).
  2. **Live localization excursion:** separate from the smoother latch, cuVSLAM VO/SLAM warped ~1.9 m mid-run after a t=59 raw SLAM jump; the pose graph followed it (tuneC trusts VO/SLAM, wheel sigma 0.05), then recovered. This must be reproduced/tuned on the development bag at live-like frame timing before another live run.
- **Fix:** Pending timeout now:
  - if residual pending still exceeds `max_pending_xy_m` (0.75 m) → untrusted;
  - if newest candidate was rejected and residual pending is inside the bound → clear/restart the pending drain window so the limiter can converge;
  - if no candidate can be rejected and the correction still has not drained within the timeout → untrusted.
  Added regression test `test_pending_timeout_rejecting_newest_candidate_restarts_drain_window`; **116 pytests pass**, compileall clean. No gate changes.
- **Next step / retest ID:** TEST-0091 — development-bag replay at rate **1.0** (same wall arrival/sim rate as live RTF 0.15: ~4.5 frames/s wall, ~0.149 sim/wall) with frozen tuneC and default weights, using the new queue cap; compare VO/map error, frame drops, accepted/rejected SLAM, limiter/untrusted. If live-like frame delivery explains the excursion, tune a robust config on the dev bag at rate 1.0 and freeze; then rerun one live diagnostic seed.

### TEST-0091 — Development-bag rate-1.0 segment replay (live-like frame timing) for tuneC/default/mid

- **Date (UTC):** 2026-12-27 08:10–09:30 (jobs completed; analyzed 2026-12-28 00:55)
- **Result:** PASS (diagnostic dev replay; tuneC and default pass aligned segment ATE <0.25 m; mid config rejected)
- **Commit:** f1533f4 (pending-timeout fix + queue cap)
- **Host:** `jiit-gpu01` PBS jobs **22981** (tuneC, GPU 5/domain 93), **22982** (default, GPU 3/domain 94), **22983** (mid, GPU 1/domain 95), 2 CPUs/1 GPU, 2 h walltime, Ubuntu 24.04 rootfs, A100 shared node.
- **Plan area / phase:** Task 4 follow-up after live TEST-0090: reproduce live-like frame arrival/timing on the development bag moving path.
- **Command / check:** `scripts/cluster/run_replay_case_gpu.pbs` with `BAG_PATH=<new bag>`, `START_OFFSET=7350`, `PLAYBACK_DURATION=4800`, `REPLAY_RATE=1.0` (record duration 4800 s at 1.0 ⇒ ~715 sim s, ~4.5 camera frames/s wall matching live RTF 0.15), `REPLAY_TIMEOUT_S=6000`, `SKIP_SAVE_MAP=1`, `ADAPTER_PARAMS="pose_graph_enabled:=true"` plus:
  - tuneC frozen: VO .03/.015, wheel .05/.03, gyro .03 (GYRO .03).
  - default: VO .05/.02, wheel .005/.005, gyro .005.
  - mid: VO .04/.018, wheel .02/.015, gyro .015.
- **Expected:** Determine whether live-like delivery rate causes VO/pose-graph excursions; passing config should keep aligned segment ATE ≤0.25 m, no untrusted/LOST, limiter within 0.15 m/s & rad/s, and process the moving segment continuously.
- **Actual (wall 4,810 s each; segment sim ~1095–1811 s; GT path length ~130 m including vertical aisle runs and two raw false jumps):**
  - **Frame delivery at rate 1.0:** tuneC processed 20,700 pairs / 21,610 RGB rx = **95.8%** (drops 910, 4.2%); default processed 21,300 / 21,441 = **99.3%** (drops 141, 0.7%); both far above live diag2's 65% (GPU1 contention).
  - **Aligned segment ATE** (replay map frame resets at segment start; rigid start-pose alignment using GT yaw at first sample then position error; raw `stats.json` ATE 17.0 m is unaligned absolute-frame offset artifact, not a localization error):
    - **tuneC:** **ATE 0.136 m**, max **0.324 m**, final 0.255 m; 697 nodes, **696 accepted / 0 rejected**; pending 0, untrusted false; optimizer 38.64 ms; limiter max reported step 0.0297 m / 0.0125 rad (within 0.15 m/s & 0.15 rad/s at the recorded dt); tracking fraction 1.0 after start; status LOST 5 only startup snapshots.
    - **default:** **ATE 0.088 m**, max **0.251 m**, final 0.204 m; 692 nodes, **691 accepted / 0 rejected**; pending 0, untrusted false; optimizer 36.49 ms; limiter 0.02475 m / 0.0087 rad; tracking 1.0; 0 raw SLAM jumps (raw_max 1.43 m/s vs tuneC 2 jumps max 3.68 m/s).
    - **mid (wheel .02/.015, gyro .015, VO .04/.018):** tracking fraction **0.5167**, LOST 6411 snapshots; 681 nodes, **680 rejected / 0 accepted**, untrusted true; pending_limit rejections 412, xy_gate 266; stopped tracking at t~1447 (aligned ATE 0.125 before failure). Rejected as candidate.
  - Note: full-bag rate-0.5 validation remains TEST-0086/0087/0088 (tuneC new bag ATE 0.1185 m, old bag held-out 0.1210 m; default new bag 0.1152 m; all unaligned full-start).
- **Evidence:** `runs/replay-matrix/dev-rate1-{tuneC,default,mid}/{stats.json,error_timeseries.csv,map_odom_timeseries.csv,adapter.log,runner.log,gpu.log}`; aligned ATE recalculated from `error_timeseries.csv` est/gt positions with initial SE(2) start alignment (first est/gt yaw and position).
- **Cause / diagnosis:** On a GPU/CPU allocation where the adapter processes ~4.3 frames/s wall (96–99% at live arrival rate), tuneC and default both pass on the moving dev segment; default is slightly more accurate and robust (tighter wheel/gyro, fewer drops) while tuneC has full old-bag held-out + full new-bag validation and also stays well below 0.25 m. The live diag2 1.9 m excursion occurred on GPU1 where only 65% of frames were processed (2.87 pairs/s wall) due shared-node contention, so GPU selection / frame throughput is the leading contributor; pending-timeout latch was a separate bug fixed in f1533f4. Mid config's tighter wheel/gyro vs VO caused gate/pending overload and is rejected.
- **Fix / next:** Retain frozen tuneC production config (full validation intact); relaunch live non-headless diagnostic seed 11 on **GPU 3** (`posegraph-diag3`) with fixed pending logic + queue cap, verifying early pair throughput/drops; if it passes gates, proceed to sequential acceptance seeds 11/22/33 (fresh tag) and archive/tag only on 3/3 pass.

### TEST-0092 — Sensor mount plan Task 1 local config/tests (PASS: flush config interim)

- **Date (UTC):** 2026-12-28 01:05–01:15
- **Result:** PASS (local config + pure tests only; later superseded by live TEST-0093/fallback posts)
- **Commit:** 986ab7c
- **Host:** login node Pixi environment (pure YAML/pytest checks; no ROS/Gazebo).
- **Plan area / phase:** `docs/plan-sensor-mounts.md` Task 1.
- **Command / check:** `pixi run python -m pytest -q`; `compileall`; YAML parse.
- **Expected:** 116 existing + 2 new mount guard tests pass; camera/lidar sensor models, parents, `xyz` and `rpy` on J100 deck mounts exactly as §2.
- **Actual:** **118 passed** in 4.41 s; compileall clean; YAML OK. `config/robot.yaml` temporarily set camera `front_0_mount` and lidar `default_mount` to `xyz: [0,0,0]`; tests asserted one camera (intel_realsense) and one LiDAR (hokuyo_ust).
- **Evidence:** test output in session; `test_robot_mounts.py`; `robot.yaml` diff in 986ab7c.
- **Cause / diagnosis:** Local checks passed, so the flush geometry was tested live (TEST-0093); it degraded cuVSLAM tracking, triggering the plan's approved fallback.
- **Next step / retest ID:** TEST-0093.

### TEST-0093 — Live test of flush-on-deck camera/LiDAR geometry (FAIL: tracking degradation → posts fallback)

- **Date (UTC):** 2026-12-28 01:10–01:23
- **Result:** FAIL (launch crash attempt + live diagnostic aborted)
- **Commit:** 986ab7c (flush config)
- **Host:** non-headless GUI via `scripts/cluster/run_acceptance_gui.sh` on `jiit-gpu01`, GPU 3, domain 91 (Ubuntu 24.04 rootfs, RTF 0.15, shared node).
- **Plan area / phase:** `docs/plan-sensor-mounts.md` Task 2/3 live validation of chosen flush mount.
- **Command / check:**
  - `mount-diag1`: `CUDA_VISIBLE_DEVICES=3 SEEDS="11" RUN_TAG=mount-diag1 ... scripts/cluster/run_acceptance_gui.sh`.
  - `mount-diag2`: same with `RUN_TAG=mount-diag2`, domain 91/partition `navsimu_gui_mountdiag2`.
- **Expected:** Flush sensors rest on deck; cuVSLAM startup/tracking sustained without new tracking-loss cascade or map jumps.
- **Actual:**
  - `mount-diag1` exited ~30 s after launch with code 0 before summary; `gz sim` server segfaulted (`Segmentation fault` in `gz::transport` discovery/getenv) and launch shut down. No summary/artifacts.
  - `mount-diag2` launched successfully (no crash), generated URDF showed camera bottom `z=0.184`, lidar base `z=0.184`, laser `z=0.2314` (deltas −0.20/−0.25 vs old). **But cuVSLAM raw VO tracking degraded immediately**: `vo_jumps=2, raw_map_jumps=2` at pairs=300 (`max_vo_speed=1.89 m/s`), 8 jumps by t=21 s (speeds 1.2–1.9 m/s; warning lines at t=8.55, 8.88, 13.79, 13.86, 19.80–19.87); map vs GT error **0.27 m at t≈11 s → 0.95 m at t≈21 s** (`map=(-2.96,-0.34)` vs GT `(-2.06,-0.64)`), with only 0.95 m path movement. Old validated extrinsics in the same session (`posegraph-diag3` partial, GPU 3) had `max_vo_speed=0.54`, 0 raw jumps, 0 losses, ~98% frames processed and cm error at comparable time. Run aborted at t≈21 s (no completed summary).
- **Evidence:** `runs/acceptance-mount-diag1/.../launch.log` (gazebo segfault stack); `runs/acceptance-mount-diag2/runs/acceptance-20261228T011150Z-seed11/launch.log` (daemon/pose-jump warnings, adapter periodic line `pairs=300 ... max_vo_speed=1.89 ... vo_jumps=2 raw_map_jumps=2`), `ground_truth.csv`; `runs/acceptance-mount-diag2-gui.stdout` (KeyboardInterrupt on abort); partial old-geometry `runs/acceptance-posegraph-diag3/.../launch.log` (`losses=0`, `vo_jumps=0`).
- **Cause / diagnosis:** At deck height the d435 optical centre (~0.197 m) is only ~1.3 cm above the chassis top plane and behind the chassis front edge, so the low camera view/occlusion by the robot chassis front produces repeated cuVSLAM VO jumps/drift. This matches the plan's explicit fallback condition ("If camera view at deck height causes tracking/coverage degradation, do not put raw z offsets back. Choose a real Clearpath mount/bracket/post (pinned descriptions)"). The old raw z offsets were not restored; instead real Clearpath `post` mounts are configured.
- **Fix:** `config/robot.yaml` uses two pinned Clearpath `post` mounts (`clearpath_mounts_description/urdf/post.urdf.xacro`, single box posts 0.04×0.02 m): `post_0` on `front_0_mount` height **0.20 m** for the camera; `post_1` on `default_mount` height **0.25 m** for the LiDAR. Both sensors keep `xyz: [0, 0, 0]` relative to `post_0_mount`/`post_1_mount` (no free-floating sensor offsets); post collision/visual geometry provides real support. This exactly restores the previously validated sensor extrinsics (camera bottom 0.384 m, camera_0_link 0.3965 m; LiDAR base 0.434 m, laser 0.4814 m). Documented in `docs/design.md` and robot.yaml header; tests updated in TEST-0094.
- **Next step / retest ID:** TEST-0094 (fallback geometry/contract verification).

### TEST-0094 — Real Clearpath posts fallback + Task 2 geometry/contract/contact verification (PASS)

- **Date (UTC):** 2026-12-28 01:15–01:30
- **Result:** PASS (Task 2 geometry/SDF/TF/contract/contact verification; final live rerun tracked as TEST-0095)
- **Commit:** 986ab7c + post-mount/contact config changes (this commit)
- **Host:** login node xacro/SDF checks + non-headless GUI via `run_acceptance_gui.sh` on `jiit-gpu01` GPU 3, domain 91, partition `navsimu_gui_mountpost1` (`mount-post-diag1`), Ubuntu 24.04 rootfs, A100 shared node, RTF 0.15.
- **Plan area / phase:** `docs/plan-sensor-mounts.md` Tasks 1/2/3 fallback implementation and verification.
- **Command / check:**
  - `pixi run python -m pytest -q`; `compileall`; YAML parse.
  - `xacro <fresh clearpath_setup/robot.urdf.xacro>` and `gz sdf -p`; compared old (pre-mount) vs posts URDF/SDF chains.
  - Live inside bwrap on same ROS domain/partition: `verify_tf.py` static/dynamic TF dump, `check_contract.py --timeout 15`, Gazebo GUI `/gui/follow robot` + screenshot (`runs/mount-verify/gz_follow.png`, crop `gz_follow_crop.png`).
- **Expected:** Zero sensor offsets on real posts; camera/LiDAR base/extrinsics unchanged vs validated robot; TF frames present at expected heights; sensor contract all pass; contact SDF lump names verified and bringup config updated if changed; Nav2/collision radii, LiDAR range/rate/beams, planner `sensor_range_m` unchanged; live localization tracks with 0 losses/jumps.
- **Actual:**
  - **Tests:** **118 passed** in 3.68 s; compileall/YAML clean (`test_robot_mounts.py` asserts two `mounts.post` single posts: camera `front_0_mount` height 0.20 and lidar `default_mount` height 0.25; sensors intel_realsense/hokuyo_ust at `post_0_mount`/`post_1_mount` with `xyz=[0,0,0]`, `rpy=[0,0,0]`; only one camera/lidar; zero sensor z).
  - **Generated URDF/SDF chain (base_link):** `post_0_link` z=0.184, `post_1_link` z=0.184 (post geometry 0.04×0.02×0.20 and 0.04×0.02×0.25), `post_0_mount` z=0.384, `post_1_mount` z=0.434, `camera_0_bottom_screw_frame` z=0.384, `camera_0_link` z=0.3965, `lidar2d_0_link` z=0.434, `lidar2d_0_laser` z=0.4814 — identical extrinsics to the pre-mount validated robot (old chain values matched to 4 decimals). Live `/tf_static` confirmed `post_0_link→post_0_mount` (0,0,0.20), `post_1_link→post_1_mount` (0,0,0.25), `post_0_mount→camera_0_bottom_screw_frame` (0,0,0), `post_1_mount→lidar2d_0_link` (0,0,0), plus camera optical frames and lidar2d_0_laser offset 0.0474.
  - **SDF/contact verification:** `gz sdf -p` shows base_link lumped collisions `base_link_fixed_joint_lump__chassis_link_collision`, `..._post_0_link_collision_1`, `..._camera_0_link_collision_2`, `..._post_1_link_collision_3`; the upstream hokuyo_ust has visual-only geometry (no collision element). Adding posts shifted the lump indices, so `config/bringup.yaml` contact target list was updated to those exact four names (test_overlay updated) rather than keeping stale camera `_collision_1`/nonexistent lidar `_collision_2`; chassis/wheel contact names unchanged; all four wheel sensors unchanged. Config verified unchanged: LiDAR rate 10 Hz/720 samples/range 0.10–25.0, mapper/navsimu `sensor_range_m: 12.0`, Nav2 radii 0.45/0.50, StopZone 0.45/SlowdownZone 0.65, evaluator radius 0.31.
  - **Live sensor contract (`check_contract.py --timeout 15`):** **7/7 PASS** — clock advanced 0.50 s, rgb rgb8, depth 32FC1, camera_info fx=443.53, imu finite, scan span 360 deg range_max 25.00, wheel_odom present. (`mount-post-diag1` showed an initial `/clock` forwarding delay/controller_manager no-clock warnings until ROS clock became available; after that all checks passed.)
  - **Live tracking with posts (mount-post-diag1 partial, aborted at sim ~88 s only to apply the contact config update):** 0 localization losses; `cuVSLAM input: pairs=300 ... max_vo_speed=0.53 ... vo_jumps=0 raw_map_jumps=0 ... wheel_rx=510 ... pg_nodes=11 pg_acc=9 pg_rej=0 pg_pending_xy=0.000 pg_untrusted=0`; map vs GT error **0.004 m** at t≈55 s; `collisions.csv` header only (0 collisions); screenshot `runs/mount-verify/gz_follow_crop.png` shows the J100 with grey support post rising from yellow deck to sensor and white wireframe collision box (no free-floating sensor body). Post-mount run had startup clock/init delay (~45 sim s) with no motion during that time; dropped startup backlog frames (`rgb_drop=1344` at pairs=300, not increasing after tracking steady: 1349 at 600, 1349 at 900) and then processed ~98% live frames.
- **Evidence:** test output in session; `/tmp/robot_posts.urdf`, `/tmp/robot_posts.sdf`; `runs/acceptance-mount-post-diag1/runs/acceptance-20261228T011726Z-seed11/{launch.log,ground_truth.csv,collisions.csv,clearpath_setup/robot.urdf.xacro}`; `runs/mount-verify/{gz_follow.png,gz_follow_crop.png,verify_tf.py}`; updated `bringup.yaml`, `test_overlay.py`, `test_robot_mounts.py`, `docs/design.md`.
- **Cause / diagnosis:** Real post mounts satisfy the plan fallback with zero sensor offsets and restore validated tracking; the contact-name shift was a real generator side effect of adding fixed links and is now reflected in bringup contact sensors. No gates changed.
- **Fix / next:** Final live non-headless diagnostic seed 11 with post mounts + corrected contact config launched as `mount-post-diag2` (TEST-0095). If all hard gates pass, proceed to three sequential acceptance seeds 11/22/33, archive, update docs/logs, tag `v0.1.0` only on 3/3 pass.

### TEST-0095 — Live post-mount diagnostic `mount-post-diag2`: ATE PASS 0.163 m, 0 collisions, but false LOST on far-radius yaw glitch and coverage 0.8295 (FAIL)

- **Date (UTC):** 2026-12-28 01:29–02:40 (run); analysis/fix 02:40–02:55
- **Result:** FAIL (live diagnostic hard gates: FAILED_SAFE, coverage 0.8295; ATE PASS 0.163 m; 0 collisions; maps/artifacts OK)
- **Commit:** 13cf971 (post mounts + contact fix; live run), fix **3cf89ea**
- **Host:** non-headless GUI via `scripts/cluster/run_acceptance_gui.sh` on `jiit-gpu01` GPU 3, DISPLAY :16.0, ROS domain 91, partition `navsimu_gui_mountpost2`, Ubuntu 24.04 rootfs, A100 shared node, RTF 0.15.
- **Plan area / phase:** `docs/plan-sensor-mounts.md` Task 3 + active pose-graph Task 5 live diagnostic seed 11.
- **Command / check:** `CUDA_VISIBLE_DEVICES=3 SEEDS="11" RUN_TAG=mount-post-diag2 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost2 scripts/cluster/run_acceptance_gui.sh`; offline evaluator/render via run_acceptance; trajectory vs GT + adapter diagnostics.
- **Expected:** FINISHED, coverage ≥0.95, ATE ≤0.25 m, 0 collisions, both maps/artifacts, continuous tracking.
- **Actual:**
  - **Summary/report:** `exit_reason=FAILED_SAFE`, `sim_duration_s=629.001`, path 198.33 m, `tracking_losses=1`; **coverage 0.829524** FAIL; **ATE RMSE 0.163184 m PASS** (max 0.391 m at t≈402 s); **collisions 0**; maps loadable both (`occupancy`, `cuvslam`), `map.png` + `replay.mp4` generated.
  - **Track/pose quality:** 0 localization losses until t=536.6; 18,600 pairs processed, only 310 RGB drops after startup (0.79 s max startup gap), wheel 29,716 valid / 0 invalid / 0 late; pose graph 610 nodes, 470 accepted / 138 rejected total at end, untrusted at t=536.6. Windowed position ATE: 0–100 s **0.018 m**; 100–200 0.087; 200–300 0.140; 300–400 0.287 (max 0.372); 400–480 0.194; 480–536 **0.068 m**; yaw RMSE <0.012 rad until glitch.
  - **Failure event:** at t=536.48/536.61 raw SLAM map jump warnings (2.98 / 1.47 m/s) and raw VO jump (`vo_speed=1.48`, `vo_jumps=1`); published map yaw error jumped to **+0.062 rad** at t=536.5 (position error still 0.122 m; GT `(5.34,12.57)` vs map `(5.43,12.65)`). At node 523 (t=536.646) candidate innovation `xy=0.101, yaw=0.068` within gate accepted; old pending metric (raw map→odom translation delta) reported `pending_xy=0.852 m > 0.75`; it rejected newest SLAM candidate reason `pending_limit`, residual old-metric pending stayed 0.852 → `untrusted=1` → `TRACKING -> LOST` at t=536.65 (adapter then rejects all subsequent SLAM candidates, 51 old edges popped over 2 s sim; `pg_cost` 71.0). Mission `PAUSE_RECOVERY` waited ~60 s sim; `Localization did not recover within window; ending safely` → `SAVE`/`FAILED_SAFE` at 629.0 s; coverage at that point 0.8295.
  - Note: active exploration only ran 536 s before loss (plus 60 s pause/60 s save); coverage was 0.8295 at termination; mission had not hit time limit.
- **Evidence:** `runs/acceptance-mount-post-diag2/runs/acceptance-20261228T012928Z-seed11/{summary.json,report.json,evaluate.log,trajectory.csv,ground_truth.csv,launch.log,map.png,replay.mp4,map.pgm,map.yaml}`; `runs/acceptance-mount-post-diag2-gui.stdout`; launch lines around wall 1798424988 (pending_limit message `pending_xy=0.852`; status `TRACKING -> LOST`).
- **Cause / diagnosis:** Two coupled issues in the limiter/pending check when a raw yaw glitch occurs far from the map/odom origin (~13.6 m):
  1. `pending_xy` was computed from the raw `map→odom` **translations** (desired_corr − published_corr). A yaw correction Δθ at robot radius r changes that translation by ~r·Δθ even when the physical map pose only shifts by centimetres; here 13.6 m × 0.062 rad ≈ 0.85 m > 0.75 m, so the pending limit fired on a correction whose physical pose error was ~0.12 m. Rejecting the newest SLAM candidate could not remove a VO yaw glitch, so the old-metric pending remained >0.75 and latched `untrusted`/LOST permanently (`LocalizationHealth.mark_untrusted` stays LOST until node restart).
  2. The limiter clamped translation and yaw independently; rotating the map→odom correction at 0.15 rad/s while translating at 0.15 m/s produces a temporary physical pose swing of up to ~r·Δθ because yaw drains much faster than the lever-arm translation.
- **Fix (`3cf89ea`):** `PlanarPoseGraphSmoother` now measures `pending_xy/pending_yaw` on the **physical map pose** at the current robot frame (`compose(desired_corr, odom_pose)` vs `compose(published_corr, odom_pose)`), so the pending limit/LOST still triggers on real >0.75 m pose corrections but not on far-radius yaw lever-arm artifacts. The limiter now moves translation and yaw together by one common fraction (`frac = min(1, max_step_xy/dist, max_step_yaw/|dyaw|)`), so both per-frame map→odom steps remain within the configured 0.15 m/s & 0.15 rad/s caps while avoiding rotation-ahead-of-translation map-pose excursions. Added regression `test_yaw_glitch_far_from_origin_uses_physical_pose_pending` (raw corr delta >0.75 m, physical pending <0.1 m, no untrusted/rejections, limiter steps within caps for 10 s, pending drains, map error <0.25 m); all 16 pose-graph tests and **119 pytest pass**, compileall clean. No gate thresholds or config values changed; all prior pending/persistent-uncorrectable tests still pass.
- **Next step / retest ID:** TEST-0096 — rerun live non-headless post-mount diagnostic seed 11 (`mount-post-diag3`, GPU 3, domain 91) with `3cf89ea`; if FINISHED/coverage ≥0.95/ATE ≤0.25/0 collisions/maps+artifacts all pass, run sequential acceptance seeds 11/22/33 with fresh `RUN_TAG`. Note coverage must be verified over a full 1800 s run (it reached 0.8295 in 536 active seconds before false LOST).

### TEST-0096 — Live post-mount diagnostic `mount-post-diag3` (FAIL: ran to deadline; coverage 0.906, ATE 9.93 after late cuVSLAM VO glitch divergence)

- **Date (UTC):** 2026-12-28 02:49–06:20 (run); analysis 06:30–06:45
- **Result:** FAIL (INCOMPLETE at deadline; coverage 0.906429 <0.95; ATE 9.928156 m >0.25; 0 collisions; maps+artifacts OK)
- **Commit:** 3cf89ea (physical pending + proportional limiter, tuneC weights)
- **Host:** non-headless GUI via `scripts/cluster/run_acceptance_gui.sh` on `jiit-gpu01` GPU 0? No — GPU **3** (`CUDA_VISIBLE_DEVICES=3`), DISPLAY :16.0, ROS domain 91, partition `navsimu_gui_mountpost3`, Ubuntu 24.04 rootfs, RTF 0.15, shared node.
- **Plan area / phase:** `docs/plan-sensor-mounts.md` Task 3 + pose-graph Task 5 live diagnostic seed 11.
- **Command / check:** `CUDA_VISIBLE_DEVICES=3 SEEDS="11" RUN_TAG=mount-post-diag3 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost3 scripts/cluster/run_acceptance_gui.sh`; evaluator/render; trajectory vs GT; adapter diagnostics.
- **Expected:** FINISHED, coverage ≥0.95, ATE ≤0.25 m, 0 collisions, both maps/artifacts, continuous tracking; fix from TEST-0095 survives prior yaw-perturbation window and full run.
- **Actual:**
  - **Summary/report:** `exit_reason=INCOMPLETE` at `sim_duration_s=1941.699` (1800 s exploration deadline then save/render); **coverage 0.906429 FAIL**; **ATE RMSE 9.928156 m FAIL**; collisions 0; maps saved/loadable; `map.png` + `replay.mp4` generated; path 632.1 m; `tracking_losses=49`.
  - **Early phase (0–950 s):** 0 losses, accurate map: position ATE 0–100 s 0.033 m; 100–200 0.041; 200–300 0.140; 300–400 0.189; 400–500 0.168; 500–600 0.093; 600–700 0.157; 700–800 0.202; 800–900 0.150; 900–1000 0.524 m. At t≈567 checkpoint 0 losses, 0 rejections, pending 0, untrusted 0, 0 collisions. The TEST-0095 yaw-perturbation failure did not recur; 0 `pending_limit`, 0 `marking localization LOST`.
  - **Late phase (t≈950–1943 s):** 49 brief `TRACKING→LOST→TRACKING` events began around t≈951 s (first at wall 1798432577; ~0.3–3 s each; TF extrapolation/health gaps; no pending/untrusted log) and continued to t≈1772 s. 57 `pending_timeout` SLAM rejections occurred, each popping the newest accepted SLAM edge even when it was ~50 s old (e.g., at node 949 rejecting edge node 880 t=903; later node 879, 878, …), because raw SLAM had diverged and all new candidates failed `xy_gate`. Raw SLAM jumps escalated: 42 total (max 28.36 m/s; jumps at t=219, 421, 566, 638, 758, 783, 867, 904 11.26 m/s, 989, 1751 …). Raw VO translation jumps 5 (max 3.38 m/s, at t=1022, 1443, 1541, 1752) with large yaw excursions (map yaw error ±0.29 rad at t≈980/1020, +0.49 rad steady from 1040–1140). With tuneC weights (VO yaw σ .015, wheel .05, gyro .03) the graph followed VO yaw drift; map-vs-GT error grew from 0.77 m at t=1000 to **14.0 m at t=1100**, peaked 18.3 m at t=1764; raw VO error reached 25 m. SLAM gate rejected 1,016 candidates (`xy_gate` 361, `xy_gate+yaw_gate` 634, `yaw_gate` 1), accepted 820; end `pairs=53,700`, RGB drops 3,162/56,862 (5.6%), `max_img_gap=1.122 s` (startup 0.684 s), wheel 92,121 / 0 invalid / 0 late, `pg_untrusted=0`.
  - Mission explored to 90.6% coverage despite late map divergence and 1800 s deadline; missed areas/frontier blacklist 57 viewpoints; terminal INCOMPLETE rather than FINISHED.
- **Evidence:** `runs/acceptance-mount-post-diag3/runs/acceptance-20261228T024936Z-seed11/{summary.json,report.json,evaluate.log,trajectory.csv,ground_truth.csv,launch.log,map.png,replay.mp4,map.pgm,map.yaml}`; `runs/acceptance-mount-post-diag3-gui.stdout`; windows/loss timeline computed from trajectory vs GT and launch log.
- **Cause / diagnosis:** Test 0095's physical-pending/proportional-limiter fix worked (no false pending_limit LOST; yaw glitch at radius survived), but production **tuneC weights over-trusted raw cuVSLAM VO** (σ VO .03/.015 vs wheel .05/.03 and gyro .03) and allowed live cuVSLAM VO glitches/drift after ~950 s to steer the graph; with wheel/gyro weakly weighted, the graph followed VO yaw/translation jumps and diverged ~14–18 m from GT. Pending-timeout rejection then popped stale accepted SLAM edges rather than recently accepted candidates (new candidates were already gate-rejected because raw SLAM had diverged), degrading graph anchoring. Default weights (VO .05/.02, wheel .005/.005, gyro .005) make the graph trust accurate relative wheel/gyro motion instead of cuVSLAM VO:
- **Fix / next:** TEST-0097 selected/restored default sigmas in `pose_graph.py`/`cuvslam.yaml`/adapter defaults/config assertions (`842bb38`, 119 tests); launched old-bag held-out default validation at rate 1.0 (PBS job 23252, GPU 7) and live diag4 (`mount-post-diag4`, GPU 0). Expected default weights to suppress late VO yaw/translation glitches; note limiter proportional translation bound still takes up to (radius·Δyaw)/0.15 s for large yaw changes. If diag4 passes, run sequential seeds 11/22/33.

### TEST-0097 — Restore default strong wheel/gyro pose-graph weights after live diag3 (PASS: local config/tests; validation runs launched)

- **Date (UTC):** 2026-12-28 06:30–06:40
- **Result:** PASS (local config/tests only; live revalidation pending TEST-0098 / oldbag replay job 23252)
- **Commit:** 842bb38
- **Host:** login node Pixi env (pure tests) + `jiit-gpu01` job launches.
- **Plan area / phase:** Pose-graph Task 4/5 robustness update after live TEST-0096; sensor mount plan unaffected.
- **Command / check:** `pixi run python -m pytest -q`; compileall; compare existing validation evidence; launch `oldbag-default-rate1` PBS job 23252 (2 cpu/1 gpu GPU 7, rate 1.0, old 44 GiB bag, `pose_graph_enabled:=true`, no wheel) and live `mount-post-diag4` (GPU 0, non-headless, RTF 0.15, post mounts, default sigmas).
- **Expected:** default weights resist live VO yaw/translation glitches while preserving replay ATE gates; held-out oldbag default replay passes; live diag4 passes all hard gates and completes 1800 s/FINISHED.
- **Actual:** `pose_graph.py` defaults, `cuvslam.yaml`, adapter defaults, and `test_safety_config.py` restored to σ_vo_xy .05, σ_vo_yaw .02, σ_wheel_xy/yaw .005, σ_gyro_yaw .005; `test_yaw_glitch_far_from_origin_uses_physical_pose_pending` extended to 40 s drain and passes with default weights (raw corr delta >0.75 m, physical pending small, no untrusted, limiter caps respected each step, map error <0.25 m, final pending <1e-6); **119 passed**, compileall clean. Evidence supporting default: full new-bag replay TEST-0087 ATE 0.1152 m (max 0.470 m, 0 rejected, 0 drops); live-rate segment TEST-0091 ATE 0.088 m max 0.251 m (vs tuneC 0.136 m); prefix tuneA 0.046 m; oldbag held-out default replay launched for explicit validation.
- **Evidence:** `navsimu_ws/src/navsimu_explorer/navsimu_explorer/pose_graph.py`, `navsimu_bringup/config/cuvslam.yaml`, `cuvslam_adapter.py`, `test_safety_config.py`, `test_pose_graph.py`; test output in session; `runs/replay-matrix/oldbag-default-rate1.stdout` (job 23252); `runs/acceptance-mount-post-diag4-gui.stdout`.
- **Cause / diagnosis:** Default weights align with plan §2.2 sensor roles: VO provides continuous relative motion but drifts, wheel/gyro provide accurate relative constraints; tuneC dev replay gains did not transfer to live long-run glitches. Default still satisfies all replay gates.
- **Fix / next:** TEST-0098 — live non-headless `mount-post-diag4` plus oldbag default replay job 23252. If both pass, run sequential non-headless acceptance seeds 11/22/33 with fresh `RUN_TAG`, archive, update docs, tag `v0.1.0` only on 3/3.

### TEST-0098 — Live post-mount diagnostic `mount-post-diag4` (FAIL early: GPU 0 contention corrupted cuVSLAM raw VO; default weights hit physical pending 0.791 m → LOST)

- **Date (UTC):** 2026-12-28 06:38–07:18 (run); analysis 07:18–07:25
- **Result:** FAIL (FAILED_SAFE at t=353 s; coverage 0.53987 <0.95; ATE 0.220743 m PASS; 0 collisions; maps/artifacts OK)
- **Commit:** 842bb38 (default sigmas) + 3cf89ea (physical pending/proportional limiter)
- **Host:** non-headless GUI via `scripts/cluster/run_acceptance_gui.sh` on `jiit-gpu01` **GPU 0** (CUDA_VISIBLE_DEVICES=0), domain 91, partition `navsimu_gui_mountpost4`, RTF 0.15, shared node.
- **Plan area / phase:** pose-graph Task 5 live diagnostic seed 11 revalidation after TEST-0096/0097.
- **Command / check:** `CUDA_VISIBLE_DEVICES=0 SEEDS="11" RUN_TAG=mount-post-diag4 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost4 scripts/cluster/run_acceptance_gui.sh`.
- **Expected:** Default weights resist live cuVSLAM VO glitches; run completes with correct map; no false LOST.
- **Actual:** `FAILED_SAFE` at `sim_duration_s=353.001`; **coverage 0.53987 FAIL**, **ATE 0.220743 m PASS** (max 0.556 m), 0 collisions, maps/artifacts OK; 3 losses; path 60 m. GPU 0 was severely contended: by sim≈356 s adapter processed only 5,100 pairs for 10,213 RGB frames (**50% drops**), `max_img_gap=2.172 s`, `imu_wait_timeouts=156`; raw SLAM jumps 8 (max 7.89 m/s), raw VO jumps 4 (max 4.47 m/s at t=217.37/217.80/218.23/253.21). Pose graph default stayed close to GT (position error 0.04 m early → 0.33–0.55 m by t=200–285; yaw error up to ~0.5 rad near end) and rejected raw SLAM yaw candidates at t=279–281 (innovation_yaw 0.224→0.512, `yaw_gate`). At t=284.46 candidate node 256 rejected `pending_limit` with **physical pending_xy=0.791 m >0.75**; rejection and re-opt still left 0.791 m → `untrusted=1` → LOST at wall 1798441822; no new SLAM candidates accepted (`accepted 0` by end) and 250 `pending_limit` rejections popped 262 accepted SLAM edges; localization never returned TRACKING; mission `Localization did not recover` at t≈353 s → SAVE/FAILED_SAFE.
- **Evidence:** `runs/acceptance-mount-post-diag4/runs/acceptance-20261228T063758Z-seed11/{summary.json,report.json,evaluate.log,trajectory.csv,ground_truth.csv,launch.log,map.png,replay.mp4,map.pgm,map.yaml}`; `runs/acceptance-mount-post-diag4-gui.stdout`; launch log lines around wall 1798441780–1798441830.
- **Cause / diagnosis:** GPU 0 (two long-running external heavy jobs ~30 GB + 9.5 GB) starved cuVSLAM: half the frames dropped and 2.17 s stalls produced large raw VO/SLAM yaw/translation glitches. Default strong wheel/gyro kept graph map error at 0.2–0.55 m, but resisting a ~0.5–0.6 rad raw odom yaw glitch at map radius ~16 m requires a ->0.75 m physical correction; the plan's fail-safe pending_limit correctly could not be cleared by rejecting a SLAM candidate (candidate was already yaw-gated), so it marked LOST per spec. The pending_limit rejection loop then popped 250 old SLAM edges (stale-edge issue also seen in TEST-0096). A separate cuVSLAM setting difference from successful live TEST-0078 was noted: TEST-0078 used `async_sba=false`, delivered 57,300/57,302 frames with 2 drops, max_img_gap 0.594 s, 0 VO jumps, max_vo_speed 0.98 m/s.
- **Fix / next:** TEST-0099 switches cuVSLAM `async_sba: false` (keeping `slam_sync_mode: false` async SLAM + pose graph default weights) and launches live diag5 on GPU 5 (TEST-0100); oldbag held-out default replay continues on GPU 7 (direct run started 06:40 UTC with async_sba=true/default weights; adapter clean at t=463 s, 435 nodes accepted ~all).

### TEST-0099 — Restore `async_sba: false` with pose-graph gating (PASS local config/tests; live validation launched)

- **Date (UTC):** 2026-12-28 07:22–07:25
- **Result:** PASS (local config/tests; live validation TEST-0100 pending)
- **Commit:** 892a7b7
- **Host:** login node Pixi env + `jiit-gpu01` GPU 5 live launch.
- **Plan area / phase:** Task 5 live robustness after TEST-0098; pose-graph gates/limiter unchanged.
- **Command / check:** `pixi run python -m pytest -q`; compileall; live launch `CUDA_VISIBLE_DEVICES=5 SEEDS="11" RUN_TAG=mount-post-diag5 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost5 scripts/cluster/run_acceptance_gui.sh`.
- **Expected:** `async_sba=false` + `slam_sync_mode=false` gives clean full-rate live cuVSLAM VO as in TEST-0078 (0 VO jumps, ~0 drops) while the planar pose graph gates raw SLAM false closures; default weights prevent divergence; pending/limiter safety unchanged.
- **Actual:** `cuvslam.yaml`, adapter default, and `test_safety_config.py` restored `async_sba: false` (both config assertions updated); **119 tests pass**, compileall clean. Evidence: TEST-0078 live with async_sba=false under RTF 0.15: 57,300/57,302 pairs, 2 RGB drops, max_img_gap 0.594 s, 0 VO jumps, max VO speed 0.98 m/s, 7 tracking losses; its sole late failure (false raw SLAM loop closure jump, ATE 2.352 m) is now handled by pose-graph gating/limiter. Live diag5 initialized at 07:22 UTC with `async_sba=False, slam_sync_mode=False`; early `pairs=300/rgb_rx=309/rgb_drop=9`, `vo_jumps=0`, `raw_map_jumps=0`, 0 losses, `pg_pending=0`, `pg_untrusted=0`, 10 nodes/8 accepted.
- **Evidence:** `navsimu_ws/src/navsimu_bringup/config/cuvslam.yaml`, `cuvslam_adapter.py`, `test_safety_config.py`; test output in session; `runs/acceptance-mount-post-diag5/runs/acceptance-20261228T072208Z-seed11/launch.log`; `runs/acceptance-mount-post-diag5-gui.stdout`.
- **Cause / diagnosis:** TEST-0098 showed GPU contention/frame stalls under async_sba=true coincide with raw cuVSLAM VO/SLAM glitches; TEST-0078 shows async_sba=false delivered every frame cleanly under live RTF 0.15, and the only prior objection (late raw SLAM false closure) is now gated by the pose graph rejection gate (0.30 m/0.10 rad) with default strong wheel/gyro weighting.
- **Fix / next:** TEST-0100 — live diag5 on GPU 5; if passes all hard gates, run sequential acceptance seeds 11/22/33 with fresh RUN_TAG; oldbag held-out default replay job continues on GPU 7.

### TEST-0100 — Live post-mount diagnostic `mount-post-diag5` (FAIL late: 11% frame drops from one-per-tick quantization led to raw VO yaw glitch and pending_limit LOST at t≈885 s)

- **Date (UTC):** 2026-12-28 07:22–09:16 (run); analysis 09:16–09:25
- **Result:** FAIL (FAILED_SAFE at t=1001.7 s; coverage 0.765111 <0.95; ATE 0.098807 m PASS; 0 collisions; maps/artifacts OK)
- **Commit:** 892a7b7 (async_sba=false, default weights, physical pending/proportional limiter, cap4 + one frame/tick)
- **Host:** non-headless GUI via `scripts/cluster/run_acceptance_gui.sh` on `jiit-gpu01` **GPU 5**, domain 91, partition `navsimu_gui_mountpost5`, RTF 0.15, shared node.
- **Plan area / phase:** pose-graph Task 5 live diagnostic seed 11 after TEST-0097/0099.
- **Command / check:** `CUDA_VISIBLE_DEVICES=5 SEEDS="11" RUN_TAG=mount-post-diag5 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost5 scripts/cluster/run_acceptance_gui.sh`.
- **Expected:** Async-sba=false + default weights + pose graph gives clean full-rate VO, accurate trajectory, full exploration FINISHED.
- **Actual:** `FAILED_SAFE` at `sim_duration_s=1001.7`; **coverage 0.765111 FAIL**, **ATE 0.098807 m PASS** (max 0.808 m), 0 collisions, maps/artifacts OK; path 305 m; `tracking_losses=34`. Map accuracy was excellent through ~880 s: windowed ATE 0–100 0.034 m; 100–200 0.048; 200–300 0.107; 300–400 0.184; 400–500 0.095; 500–600 0.100; 600–700 0.045; 700–800 0.048; 800–900 0.130 (max 0.808, yawRMSE 0.170 due glitch). Adapter: `pairs=26,100 / rgb_rx=29,369` at end plus dropped; **`rgb_drop=3,310 / 30,012 = 11%`**, `max_img_gap=0.660 s`; raw SLAM jumps 13 (max 6.09 m/s; sequence at t225/227/246/395/531/766/843/849/850), raw VO jump 1 (speed 1.49 m/s at t=843.58; raw VO error grew 0.06 m at t835 → 1.21 m at t889 while graph map stayed 0.11–0.15 m via wheel/gyro). Brief health losses #1–#33 between t=833–888 s (recovered in <1 s each) followed by raw VO yaw glitch: periodic log at t≈888 s `pg_pending_xy=0.062 pg_pending_yaw=0.622`, cost jumped 657→1020. At t=884.7 node 855 accepted innovation .179/.007; at wall 1798448545 pending physical hit **0.756 m > 0.75**, rejected newest edge node855 `pending_limit` but residual stayed 0.756 → `untrusted=1` → LOST (loss #34); mission never recovered, SAVE/FAILED_SAFE at t=1001.7. 849 `pending_limit` past-edge pops followed (down to node2 t=3.2 s), accepted_slam→0.
- **Evidence:** `runs/acceptance-mount-post-diag5/runs/acceptance-20261228T072208Z-seed11/{summary.json,report.json,evaluate.log,trajectory.csv,ground_truth.csv,launch.log,map.png,replay.mp4,map.pgm,map.yaml}`; `runs/acceptance-mount-post-diag5-gui.stdout`; periodic adapter lines t=768–893 s; launch wall around 1798448545.
- **Cause / diagnosis:** `_drain_pending` was limited to **one tracked frame per 0.02 s sim timer callback**. At RTF 0.15 the timer grid is ~0.133 wall s; a cuVSLAM track call (~0.23–0.27 wall s) spans two timer ticks, so service quantized to ~3.7–4.0 frames/s wall instead of the 4.5 frames/s live camera rate — dropping 11% of frames even on GPU 5 (and 50% on GPU 0). Irregular/lost frames coincided with raw VO/SLAM glitches (TEST-0078 with full-frame old queue had 2 drops and 0 VO jumps). The default graph resisted the raw VO yaw glitch, but physical pending crossed 0.75 m (0.756) and fail-safe LOST triggered; no recent SLAM candidate was accepted (raw SLAM glitches gated), so rejecting stale edges could not fix it.
- **Fix / next:** TEST-0101 (`c84f5de`): process the bounded batch (freshest ≤4) per callback — no timer-grid quantization; cap keeps burst latency <0.5 s sim. Live rerun as TEST-0102 (`mount-post-diag6`).

### TEST-0101 — Batch-drain bounded RGB queue per timer callback (PASS local tests; live rerun TEST-0102 launched)

- **Date (UTC):** 2026-12-28 09:25–09:30
- **Result:** PASS (local queue regression + full suite; live validation pending TEST-0102)
- **Commit:** c84f5de
- **Host:** login node Pixi env; live launch on `jiit-gpu01` GPU 5.
- **Plan area / phase:** adapter RGB intake robustness after TEST-0100/0098.
- **Command / check:** `pixi run python -m pytest -q`; compileall; `CUDA_VISIBLE_DEVICES=5 SEEDS="11" RUN_TAG=mount-post-diag6 ... scripts/cluster/run_acceptance_gui.sh`.
- **Expected:** Remove per-tick quantization while preserving bounded queue latency and zero-drop replay behavior; live adapter processes ~99%+ frames like TEST-0078; cuVSLAM raw VO remains clean; pose-graph gates handle raw SLAM false closures.
- **Actual:** Removed the `break` after one tracked frame in `_drain_pending`; loop now drains all currently paired frames in the bounded queue (max 4 kept via `max_pending_rgb_frames`). Updated `test_adapter_queue.py`: fresh-4 batch drains in one callback with drops=6 (frames0–5), replay-paced 10 frames still process all with 0 drops; full **119 tests pass**, compileall clean. Live diag6 launched at 09:28 UTC (GPU 5, domain 91, RTF 0.15, post mounts, async_sba=false, default weights, physical pending/proportional limiter).
- **Evidence:** `navsimu_ws/src/navsimu_explorer/navsimu_explorer/cuvslam_adapter.py`, `test/test_adapter_queue.py`; test output in session; `runs/acceptance-mount-post-diag6-gui.stdout`.
- **Cause / diagnosis:** Bounded batch drain amortizes callback overhead and tracks continuously at 1/track_time; latency bound = queue_cap × track_time (≤4×~0.3 s wall ≈0.18 s sim) safely below 0.5 s TTL, unlike the old 64-frame queue that caused multi-second callback stalls.
- **Fix / next:** TEST-0102 — live `mount-post-diag6` on GPU 5; if passes all hard gates, run sequential acceptance seeds 11/22/33 with fresh RUN_TAG. Held-out oldbag default replay (direct GPU 7, rate 1.0) still running; check on completion.

### TEST-0102 — GPU throughput probes after bounded batch drain (diagnostic; GPU 5/3/1 slow under shared load, GPU 7 full-rate)

- **Date (UTC):** 2026-12-28 09:20–09:41
- **Result:** FAIL (diagnostic probes aborted; GPU 7 selected for full run TEST-0104)
- **Commit:** c84f5de (batch drain + async_sba=false + default weights + post mounts + physical pending/proportional limiter)
- **Host:** non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPUs 5, 3, 1, 7 (sequential probes, domain 91, RTF 0.15, shared node load ~70+).
- **Plan area / phase:** live diagnostic GPU/throughput selection.
- **Command / check:** sequential `CUDA_VISIBLE_DEVICES=N SEEDS="11" RUN_TAG=mount-post-diag{6,7,8,9} TIME_LIMIT=1800 ... scripts/cluster/run_acceptance_gui.sh`; aborted slow probes with SIGINT after pairs=300/600.
- **Expected:** adapter service ≥ live camera arrival (~4.5–4.7 frames/s wall) so full bounded batch drains with ~0 drops (as TEST-0078 old implementation).
- **Actual:**
  - `mount-post-diag6` GPU 5: at pairs=300 `rgb_rx=370 rgb_drop=69` (18.6% drops, max_img_gap .975); at pairs=600 `rgb_rx=686 drops=86` (12.5%); aborted at sim≈32 s.
  - `mount-post-diag7` GPU 3: at pairs=300 `rgb_rx=495 drops=195` (39.4%, max_img_gap 1.242 s); aborted at sim≈17 s.
  - `mount-post-diag8` GPU 1: at pairs=300 `rgb_rx=536 drops=233` (43.5%, max_img_gap .948 s); aborted at sim≈20 s.
  - `mount-post-diag9` GPU 7: tracking initialized 09:37 UTC; `pairs=300/rgb_rx=309/drop=9`; `pairs=600/609/9`; `pairs=900/910/9` with max_img_gap .780 s startup; **only 9 startup drops (~1%), zero ongoing drops, service matching full 30 Hz sim arrival (~4.55 pairs/s wall)**, 0 losses/jumps, pending 0, untrusted 0, 30 nodes/29 accepted/0 rejected at sim≈32 s → kept running as TEST-0104.
- **Evidence:** `runs/acceptance-mount-post-diag{6,7,8,9}/runs/.../launch.log`; `runs/acceptance-mount-post-diag{6,7,8,9}-gui.stdout`; early `cuVSLAM input` lines.
- **Cause / diagnosis:** External heavy GPU/CPU jobs on GPU 0/1/3/5 currently halve or worse cuVSLAM frame throughput below live camera arrival; bounded batch drain cannot prevent drops when service < arrival, and dropped/irregular frames correlate with raw cuVSLAM VO/SLAM glitches (TEST-0098/0100/0103). GPU 7 (stable long-running external job) sustains ~4.6–4.7 pairs/s and keeps up with RTF 0.15 full-rate live frames without ongoing drops.
- **Fix / next:** Keep GPU 7 dedicated to live diagnostic/acceptance; avoid heavy parallel jobs; verify diag9 through the prior t≈833–892 s glitch window and full 1800 s run.

### TEST-0103 — Held-out oldbag default-weight replay at rate 1.0 on contended GPU (FAIL diagnostic; frame drops corrupted cuVSLAM raw pose)

- **Date (UTC):** 2026-12-28 06:40–09:37 (run); analyzed 09:38
- **Result:** FAIL (`REPLAY_NOT_OK`; dev/held-out replay diagnostic; not acceptance)
- **Commit:** launched under `842bb38`/before `892a7b7`(async_sba=true, default weights) with old process code cap4/one-frame/tick? It ran old adapter binary loaded at 06:40 before batch-drain commit (`842bb38` default weights, one frame/tick, async_sba=true)
- **Host:** `jiit-gpu01` GPU 7, ROS domain 94, partition `navsimu_olddef1`, direct `scripts/cluster/run_replay_case_gpu.pbs` (PBS job 23252 queued; canceled; direct bwrap run), old 44 GiB bag, rate 1.0, start offset 54, timeout 12000, `pose_graph_enabled:=true`, skip save map.
- **Plan area / phase:** Task 4 held-out default-weight replay validation after TEST-0097.
- **Command / check:** `env RUN_TAG=oldbag-default-rate1 BAG_PATH=<old bag> GPU_INDEX=7 REPLAY_RATE=1.0 REPLAY_TIMEOUT_S=12000 SKIP_SAVE_MAP=1 START_OFFSET=54 ADAPTER_PARAMS='pose_graph_enabled:=true' NAVSIMU_ROS_DOMAIN_ID=94 ... bash scripts/cluster/run_replay_case_gpu.pbs`.
- **Expected:** Aligned/absolute held-out oldbag ATE ≤0.25 m, continuous tracking, limiter respected, no untrusted.
- **Actual:** `REPLAY_NOT_OK`; wall 10,626.39 s; **ATE RMSE 0.6332 m**, max 2.4875 m, final 2.4875 m; `n_poses=23,677`; tracking fraction after first **0.4521**; adapter `rgb_rx=59,199`, **`rgb_drop=7,297` (12.3%)**, max_img_gap 0.990 s; raw VO jumps 1, raw SLAM jumps 30 (max 16.39 m/s); pose graph 1,916 nodes, **accepted 0 / rejected 1,915**, `pending_limit` rejections 591, `pending_timeout` 25, xy_gate 1,299, yaw_gate 3; `untrusted=true`; max map→odom step 0.094 m / 0.0073 rad; error windows 0–200 s 0.039 m, 200–400 0.063, 400–600 0.168, 600–800 0.726, 800–921 1.515 m.
- **Evidence:** `runs/replay-matrix/oldbag-default-rate1/{stats.json,error_timeseries.csv,map_odom_timeseries.csv,adapter.log,gpu.log,runner.log}`; adapter log ends at t≈2004.5 with repeated 18.16 m/1.57 rad `xy_gate+yaw_gate` rejections and REPLAY_NOT_OK.
- **Cause / diagnosis:** Same frame-drop/contention failure mode as TEST-0098/0100: rate-1.0 replay on busy GPU 7 (while other jobs/replay load) dropped 12.3% frames; cuVSLAM raw VO/SLAM glitched (raw map jumps 30, max 16.4 m/s) and the default graph rejected every SLAM candidate; physical pending/timeouts popped 591 edges and untrusted latched. This is **not** evidence against default weights (earlier clean full-frame replay TEST-0087 gave ATE 0.1152 m with default on new bag; oldbag tuneC clean full-frame gave 0.121 m TEST-0086). It demonstrates replay must run at a rate/GPU where 100% frames process (rate 0.5 with ~2.2 frames/s wall had zero drops).
- **Fix / next:** Rerun held-out oldbag default replay at a full-frame-capable rate (rate 0.5) on a quiet GPU after live diagnostic/acceptance (or in a non-contending window), and never use frame-dropping replay for validation. Live diag9 on GPU 7 currently full-frame (0 ongoing drops).

### TEST-0104 — Live diagnostic `mount-post-diag9` on full-rate GPU 7 with default weights (FAIL: map drifted with wheel/raw-SLAM to 1.8 m; aborted at t≈932 s)

- **Date (UTC):** 2026-12-28 09:36–11:20 (run); analyzed 11:20–11:25
- **Result:** FAIL (diagnostic; aborted before deadline; ATE trajectory on pace to fail >0.25 m; no LOST yet)
- **Commit:** c84f5de (batch drain, async_sba=false, default weights, post mounts)
- **Host:** non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91, partition `navsimu_gui_mountpost9`, RTF 0.15.
- **Plan area / phase:** pose-graph Task 5 live diagnostic seed 11 after batch-drain/GPU selection.
- **Command / check:** `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag9 TIME_LIMIT=1800 TIMEOUT_S=20000 ... scripts/cluster/run_acceptance_gui.sh`; aborted with SIGINT at t≈932 s after periodic map-vs-GT check showed persistent drift.
- **Expected:** Full-rate GPU 7 + batch drain gives clean VO and accurate map; full run FINISHED/coverage/ATE.
- **Actual:** 0 localization losses, 0 `pending_limit`, 1 `pending_timeout`, 22 gate rejects (21 `xy_gate`), 0 untrusted; `max_img_gap=0.780 s` startup; cumulative frame drops modest (3.5%: `rgb_drop=969 / rgb_rx≈27,672` by t≈922); raw VO error stayed **0.2–0.3 m** and map output early accurate (map error 0.13 m at t252, 0.25 m at t402). **But map error then drifted steadily: 0.27 m at 352 s, 0.23 at 504, 0.48 at 598, 0.61 at 618, 0.83 at 650, 0.99 at 661, 1.21 at 682, 1.52 at 743, 1.69 at 753, 1.77 at 804, 1.82 at 814, 1.81 at 914** (raw VO error .2-.3; raw SLAM error grew 0.39 m at t568, 0.56 at t596, 0.82 at t645, 1.72 at t746; 9 raw SLAM jumps max 10.16 m/s). Accepted SLAM count 868/891 nodes; innovations 0.01–0.08 m (raw SLAM drift was accepted gradually within gate) while default wheel .005/yaw .005 tightly weighted; graph followed drifting wheel/raw-SLAM map away from accurate VO. Pose graph cost rose 217→720. Run to 1800 s would fail ATE (window map error ~1.8 m late); aborted at t≈932 s to iterate.
- **Evidence:** partial `runs/acceptance-mount-post-diag9/runs/acceptance-20261228T093656Z-seed11/{launch.log,ground_truth.csv}`; `runs/acceptance-mount-post-diag9-gui.stdout`; periodic adapter lines table in session; raw jump lines at t=246,567.7,587.6,595.7,608.2,644.5,745.5,881.3,901.3 (raw map error 0.12→1.87 m).
- **Cause / diagnosis:** Full-rate GPU 7 + batch drain solved the frame-drop/raw-VO-glitch problem (0 losses to 932 s, clean VO), but default weights over-trusted wheel odometry (.005) and SLAM unary (.10 every node) relative to VO (.05); dev-bag wheel has ~1.9 m/-0.30 rad drift and cuVSLAM raw SLAM false closure drift grew similarly. SLAM gate accepted slow drift increments (0.01–0.08 m) and Huber unary could reinforce graph drift; graph map reached 1.8 m error while raw VO stayed accurate.
- **Fix / next:** TEST-0105 selected asymmetric weights from development-bag sensor characterization: trust **VO translation** σ_xy .03, trust **gyro yaw** very strongly σ .005 (dev gyro-z corr .9998/scale 1.0027), keep **wheel** translation/yaw moderate σ .05/.05 (dev wheel drifts ~1.9 m/-0.30 rad late), keep gated SLAM .10/.05 and gate/limiter unchanged; 119 tests pass; launched live diag10 on GPU 7 (TEST-0106).

### TEST-0105 — Asymmetric production weights: VO translation + strong gyro-yaw + moderate wheel (PASS local tests; live diag10 launched)

- **Date (UTC):** 2026-12-28 11:22–11:26
- **Result:** PASS (local config/tests; live validation pending TEST-0106)
- **Commit:** a6a2279
- **Host:** login node Pixi env; live launch on `jiit-gpu01` GPU 7.
- **Plan area / phase:** pose-graph Task 4/5 weight selection from dev-bag sensor characterization + live full-rate diagnosis.
- **Command / check:** `pixi run python -m pytest -q`; compileall; live `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag10 TIME_LIMIT=1800 TIMEOUT_S=20000 ... scripts/cluster/run_acceptance_gui.sh`.
- **Expected:** Trust accurate cm-level VO translation and near-exact gyro yaw; use wheel only as moderate relative constraint so wheel drift cannot steer map; gated SLAM anchors when consistent; full-rate live frames keep raw VO clean; pass FINISHED/coverage≥.95/ATE≤.25.
- **Actual:** `pose_graph.py` defaults, `cuvslam.yaml`, adapter defaults, `test_safety_config.py` set σ_vo_xy .03, σ_vo_yaw .02, σ_wheel_xy .05, σ_wheel_yaw .05, σ_gyro_yaw .005 (gated SLAM σ .10/.05 and gates/limiter/pending unchanged; async_sba=false, slam_sync_mode=false retained). Dev-bag characterization: gyro-z yaw corr 0.9998/scale 1.0027 (axis +z, sign +), wheel odom error ~0.2 m early → ~1.9 m/-0.30 rad late, RGB-D VO cm-level with occasional glitches. **119 tests pass**, compileall clean. Live diag10 initialized 11:24:53 UTC on GPU 7 (`async_sba=False`, default new weights), tracking by 11:25:22, 0 losses/0 jumps early.
- **Evidence:** `navsimu_ws/src/navsimu_explorer/navsimu_explorer/pose_graph.py`, `navsimu_bringup/config/cuvslam.yaml`, `cuvslam_adapter.py`, `test_safety_config.py`; test output in session; `runs/acceptance-mount-post-diag10-gui.stdout`.
- **Cause / diagnosis:** Symmetric strong wheel default followed wheel/SLAM drift (TEST-0104); symmetric VO tuneC followed raw VO glitches (TEST-0096); asymmetric config uses sensor error structure from the development bag: VO translation and gyro yaw are the accurate observables, wheel only moderates, SLAM gated.
- **Fix / next:** TEST-0106 — live diag10 on GPU 7; monitor map error vs GT through t≈900+ and full 1800 s; if passes, run sequential acceptance seeds 11/22/33.

### TEST-0106 — Live diagnostic `mount-post-diag10` with asymmetric weights (FAIL: raw VO yaw-offset drift steered VO-heavy graph; correct raw SLAM recovery rejected by gate; aborted at t≈981 s)

- **Date (UTC):** 2026-12-28 11:24–13:15 (run); analyzed 13:15–13:55
- **Result:** FAIL (diagnostic; aborted before deadline; map error 1.0–1.6 m from t≈555 onward; 0 losses/untrusted)
- **Commit:** a6a2279 (VO .03/.02, wheel .05/.05, gyro .005, gated SLAM .10/.05, batch drain, async_sba=false, post mounts)
- **Host:** non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91, partition `navsimu_gui_mountpost10`, RTF 0.15, shared node (all GPUs 83–100% loaded during late run).
- **Plan area / phase:** pose-graph Task 5 live diagnostic seed 11 after TEST-0104/0105.
- **Command / check:** `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag10 TIME_LIMIT=1800 TIMEOUT_S=20000 ... scripts/cluster/run_acceptance_gui.sh`; aborted with SIGINT at 13:15 UTC after periodic map-vs-GT analysis.
- **Expected:** Clean full-rate GPU 7 VO + asymmetric weights keeps map error ≤0.25 m and passes gates.
- **Actual:** `runs/acceptance-mount-post-diag10/runs/acceptance-20261228T112453Z-seed11/`: 0 losses, 0 `pending_limit`, 4 `pending_timeout`, 0 untrusted; periodic rejects `411 xy_gate` + 2 `yaw_gate` + 2 combined (pg_rej=412 at last line), 951 nodes / 538 accepted / 412 rejected; `pairs=28,500 / rgb_rx=29,489 (3.4% drops cumulative)`. **Map error was excellent while VO was clean: 0.22 m at t205, 0.07 m at t485, 0.03 m at t495.** Then raw VO error grew smoothly **0.17 m at t495 → 0.24 at 505 → 0.51 at 525 → 0.80 at 545 → 0.99 at 555 → 1.18 at 565 → 1.36 at 660 → 1.77 at 942** while VO path length matched GT displacement (ratio 1.00 each 10 s) and drops were ~0 during t=495–555 — consistent with a small persistent raw VO heading/yaw offset acquired during the t=464/485/495 drop bursts rotating VO's body-frame translation so the VO path curved (~1.35 cm/m lateral error). Raw SLAM followed the drift to 1.12 m error at t=556.25, then jumped at **t=558.23 (27.19 m/s) to 0.14 m GT error (a correct recovery)**, but the pose graph's `xy_gate` rejected it (innovation_xy=1.002 m > 0.30) and rejected every later SLAM observation through t≈981 even though raw SLAM was accurate (GT error 0.09–0.54 m at jumps t=597/641/644/841/843/890/903). Raw VO `vo_jumps=0`, max_vo_speed 0.90 m/s; the VO-heavy graph followed VO's curved path to 1.5–1.6 m error. Aborted at sim t≈981 s; would fail ATE.
- **Evidence:** `runs/acceptance-mount-post-diag10/runs/acceptance-20261228T112453Z-seed11/{launch.log,ground_truth.csv}`; `runs/acceptance-mount-post-diag10-gui.stdout`; per-10 s VO/map error table and reject samples in session.
- **Cause / diagnosis:** Live 30 Hz stream intermittently dropped frames (even 0.5–3% bursts) and cuVSLAM `Odometry.track` costs ~110–165 ms/frame (TEST-0107) vs the 222 ms live RTF-0.15 full-rate budget, so drops occur during contention bursts. Small VO yaw offsets rotate subsequent VO translation increments; trusting VO translation (σ .03) over wheel (σ .05) let the graph curve away from GT. Once graph–SLAM innovation exceeded the frozen 0.30 m gate, the gate locked out raw SLAM corrections even though raw SLAM had recovered to 0.1–0.5 m.
- **Fix / next:** TEST-0107 timing probes + TEST-0108 deterministic `rgb_stride: 2` intake (15 Hz cuVSLAM, 444 ms/frame budget) to eliminate frame drops and raw-VO yaw glitches at the source; keep asymmetric weights (accurate cm-level VO when clean on dev bag) and frozen gates/limiter. Live diag11 = TEST-0109.

### TEST-0107 — cuVSLAM per-frame timing probes and offline config microbenchmark (PASS diagnostic: ~110–165 ms/track; async_sba/depth-stereo/RGBD mode do not speed it up)

- **Date (UTC):** 2026-12-28 13:21–13:36
- **Result:** PASS (diagnostic measurement; explains TEST-0106 frame drops)
- **Commit:** 53748c5 (timer diagnostics) + a6a2279; probe2 working-tree async_sba edit reverted to false
- **Host:** non-headless GUI probes on `jiit-gpu01` GPU 7 (`mount-probe1`, `mount-probe2`, aborted at t≈13 s) and offline bwrap microbench on GPU 7 reading 100 paired newbag frames (bag t=30.03–33.30 s, 640×480 RGB + uint16 depth).
- **Plan area / phase:** live adapter throughput diagnosis (pose-graph Task 5).
- **Command / check:** `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-probe1 ...` (async_sba=false); then temporary async_sba=true in `cuvslam.yaml` + adapter defaults → `mount-probe2`; `runs/bench_odom.py` cases A (Multisensor depth_stereo=T sba=F), B (depth_stereo=F), C (sba=T), D (RGBD mode).
- **Expected:** Identify whether config or node contention causes 110–165 ms tracking and whether a faster cuVSLAM config exists.
- **Actual:** `mount-probe1`: `pairs=300 rgb_rx=310 rgb_drop=10 ... timing_ms=(odom=165.5 slam=0.0 frame=167.2)` (t≈12.9 s); `mount-probe2` (async_sba=true): `pairs=300 rgb_rx=310 rgb_drop=10 ... timing_ms=(odom=156.3 slam=0.1 frame=158.1)` — async_sba does not change odometry time. Microbench (90 timed frames each): A mean 119.1 ms / median 113.1 / p90 148.2 / max 166.2; B 120.1/113.0/151.8/161.0; C 118.1/112.2/149.9/158.0; D RGBD mode 137.7/111.1/219.9/247.3. All cases `none=0`. Node GPUs all 83–100% utilized by external jobs at measurement time.
- **Evidence:** `runs/acceptance-mount-probe1/runs/acceptance-20261228T132158Z-seed11/launch.log`, `runs/acceptance-mount-probe2/runs/acceptance-20261228T132427Z-seed11/launch.log`, `runs/bench_odom.log`, `runs/bench_odom.py`; probe2 config edit reverted via `git checkout`.
- **Cause / diagnosis:** cuVSLAM tracking cost is ~110–165 ms/frame on the shared GPU node (p90 up to ~150–220 ms). At RTF 0.15 the 30 Hz camera arrives every 222 ms wall, leaving little margin for shared-node stalls; when one track exceeds 222 ms the bounded queue starts discarding frames, producing irregular gaps. No OdometryConfig toggle tested gives meaningful speedup.
- **Fix / next:** Deterministic frame stride (TEST-0108) lowers cuVSLAM input to 15 Hz (444 ms/frame budget), keeping the stream regular and drop-free under shared load.

### TEST-0108 — Deterministic RGB intake stride 2 (15 Hz cuVSLAM stream) (PASS local tests; live diag11 launched as TEST-0109)

- **Date (UTC):** 2026-12-28 13:50–14:05
- **Result:** PASS (local config/code tests; live validation pending TEST-0109)
- **Commit:** 8169ce3
- **Host:** login node Pixi env; live launch on `jiit-gpu01` GPU 7.
- **Plan area / phase:** adapter intake robustness (pose-graph Task 5 live iteration).
- **Command / check:** `pixi run python -m pytest -q`; compileall; YAML parse; live `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag11 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost11 scripts/cluster/run_acceptance_gui.sh`.
- **Expected:** Eliminate frame drops/irregular gaps and raw VO yaw-offset drift at the source; regular 15 Hz RGB-D stream; no new `vo_jumps`/raw-map warps; pose graph accepts consistent SLAM; gates unchanged.
- **Actual:** Added `rgb_stride` param (default 2 in adapter defaults + `cuvslam.yaml`); `_on_rgb` counts every input frame in `rgb_rx`, deterministically skips non-stride frames into new `rgb_skip` counter before image conversion/queueing, so skipped frames are not backpressure drops; periodic `cuVSLAM input` line logs `rgb_skip` and `rgb_stride`. Updated `_bare_adapter` and added `test_rgb_stride_feeds_every_nth_frame_with_zero_drops` (5 of 10 frames tracked, 5 skips, 0 drops, 66 ms gap); config assertion `rgb_stride == 2`; updated `docs/design.md` adapter section and queue comments. **120 tests pass**, compileall/YAML clean. At Nav2 limits (0.5 m/s, 0.8 rad/s) inter-frame motion ≤0.033 m / 0.053 rad; frame budget 444 ms at RTF 0.15 vs 113–165 ms observed track time. Asymmetric weights a6a2279, async_sba=false, slam_sync_mode=false, frozen gates/limiter unchanged.
- **Evidence:** `navsimu_ws/src/navsimu_explorer/navsimu_explorer/cuvslam_adapter.py`, `navsimu_ws/src/navsimu_bringup/config/cuvslam.yaml`, `navsimu_ws/src/navsimu_bringup/test/test_safety_config.py`, `navsimu_ws/src/navsimu_explorer/test/test_adapter_queue.py`, `docs/design.md`; test output in session.
- **Cause / diagnosis:** Full-rate 30 Hz at RTF 0.15 exceeds reliable single-callback cuVSLAM throughput on a shared GPU node; bounded queue turned overload into irregular drops, and irregular drops caused small raw VO yaw offsets that accumulated into position drift and gate lockout (TEST-0106).
- **Fix / next:** TEST-0109 live diag11 on GPU 7 with stride 2; monitor zero ongoing drops, raw VO/map error vs GT, SLAM gate behavior through t>950 s and full 1800 s; if passes all gates, run sequential acceptance seeds 11/22/33.

### TEST-0109 — Live diagnostic `mount-post-diag11` with `rgb_stride: 2` + asymmetric weights (FAIL: clean ATE 0.116 m through 800 s, then contention-window raw-SLAM warp accepted/lockout + 237 s adapter freeze; aborted at t≈1021 s)

- **Date (UTC):** 2026-12-28 13:45–15:39 (run); analyzed 15:39–15:55
- **Result:** FAIL (diagnostic; aborted before deadline; periodic-sample ATE RMSE 0.458 m overall, 0.116 m through t≤800 s, then 0.402 m through t≤900 s; unrecoverable to ≤0.25 m)
- **Commit:** 8169ce3 (rgb_stride=2, asymmetric weights VO .03/.02, wheel .05/.05, gyro .005, async_sba=false, post mounts, physical pending/proportional limiter)
- **Host:** non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91, partition `navsimu_gui_mountpost11`, RTF 0.15, shared node heavily loaded (all GPUs 77–100%, load avg ~75, external jobs).
- **Plan area / phase:** pose-graph Task 5 live diagnostic seed 11 after TEST-0108 stride.
- **Command / check:** `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag11 TIME_LIMIT=1800 TIMEOUT_S=20000 ... scripts/cluster/run_acceptance_gui.sh`; aborted with SIGINT at 15:39 UTC.
- **Expected:** Regular 15 Hz intake eliminates drop/glitch corruption; asymmetric weights + gated SLAM keep map ≤0.25 m; full 1800 s FINISHED.
- **Actual:**
  - **Clean phase t=0–800 s:** periodic ATE RMSE **0.116 m** (39 samples, max 0.246 m; windows 0–300 0.081, 300–600 0.140, 600–800 0.134); map error 0.01–0.25 m while raw VO cumulative drift reached 4.4 m and raw SLAM had 13 jumps; **exactly 15.15 pairs/sim-s**, drops stayed at **1 (startup only)** through t≈600 and **69** through t≈790 (`rgb_rx=19,873` / `rgb_skip=9,936`); `rgb_stride=2` confirmed in periodic log; 0 losses until t=610.
  - **Shared-node contention bursts t≈610–709:** 17 brief `TRACKING→LOST→TRACKING` health losses (Nav2/controller also reported TF lookup stalls/missed rates); drops rose 1→69, raw VO error 0.49→4.40 m while map stayed 0.06–0.25 m; pending_limit 0, untrusted 0; raw SLAM yaw-only rejects at t=661–664 (0.117–0.118 rad) then recovered and accepted through node 757.
  - **Second burst t≈804–858:** losses #18–28; raw SLAM yaw glitch 0.157 rad at node 758 (yaw_gate), then innovations 0.13–0.36, raw SLAM jump 4.61 m/s at t=832.6; graph **accepted nodes 759–782 with innovations 0.02–0.207 m / yaw 0.02–0.089 rad** (asymmetric VO-heavy weights let prediction follow), then raw SLAM xy innovation jumped 1.02–1.42 m and was rejected permanently (`xy_gate`); accepted count froze at 750–754; map error 0.20 m at t=809 → **1.10 m at 831 → 1.42 m at 858** (raw VO error 4.4→6.2→9.1 m). 18 `pending_timeout` events popped accepted anchors 50–70 s stale (e.g., t=829 node 780 popped while node ~900) even with `pending_xy≈0.00–0.01 m`.
  - **Adapter freeze 15:27:36–15:31:33 UTC (237 s wall, sim 913.8→948.0):** cuvslam_adapter logged nothing and processed zero frames (`max_img_gap=34.155 s`, `pairs` 13,200→13,500 only after resume) while controller_server/collision_monitor/occupancy_mapper/gazebo kept running; robot braked/stopped (GT stationary t≈915–948) and lost TF; recovery at t≈948 processed a 34 s-stamp jump, losses #29–35; event coincides with the agent/local-server restart that killed the local SSH client (12 s before first post-restart check); not observed before (prior max gap 0.92 s).
  - **End state at abort t≈1021 s:** periodic-sample ATE RMSE **0.458 m** over t≤1021 (48 samples; max 1.419 m); losses 35; `pending_limit=0`; `pending_timeout=18`; `xy_gate` 147 log hits, `yaw_gate` 31, combined 15; accepted **743/923** nodes; cost 874; raw VO error ~12 m; raw SLAM jumps 28 max 13.69 m/s; drops 112 total; final map error oscillated 0.44–1.31 m.
- **Evidence:** `runs/acceptance-mount-post-diag11/runs/acceptance-20261228T134520Z-seed11/{launch.log,ground_truth.csv}`; `runs/acceptance-mount-post-diag11-gui.stdout`; `runs/live_analyze.py`; logs show adapter gap 15:27:36.9→15:31:33.6 wall.
- **Cause / diagnosis:** (1) `rgb_stride: 2` fixed normal-load throughput (zero ongoing drops up to t≈790, ATE 0.116 m), but shared-node stalls still intermittently delayed callbacks > queue latency → frame drops + health losses (0.5 s TTL) and irregular cuVSLAM input → raw VO drift jump 4.4→10.2 m and raw SLAM yaw/xy warps. (2) The asymmetric VO-heavy weights (VO .03 vs wheel .05) let those VO/raw-SLAM warps steer the graph (accepted innovations 0.15–0.21 m) until innovation exceeded the frozen 0.30 m gate, after which correct raw SLAM was locked out and the graph dead-reckoned into 1.0–1.4 m error. Wheel/gyro-dominant default weights (TEST-0087/0091/0100) resist exactly these glitches. (3) Pending-timeout logic popped old accepted anchors irrespective of whether they caused the pending correction. (4) The 237 s adapter-only freeze was a separate infrastructure/desktop-restart event; sim/server remained alive, but stale TF stopped Nav2 until recovery.
- **Fix / next:** TEST-0110 — revert production weights to validated default (VO .05/.02, wheel .005/.005, gyro .005; SLAM .10/.05, gates/limiter unchanged) and add pending-timeout recency guard (only pop a candidate accepted within the current pending window ±0.5 s; bounded residual keeps draining; >0.75 m hard bound still marks untrusted); 121 tests pass; live diag12 = TEST-0111.

### TEST-0110 — Restore wheel/gyro-dominant production weights + pending-timeout recency guard (PASS local tests; live diag12 launched as TEST-0111)

- **Date (UTC):** 2026-12-28 15:52–16:05
- **Result:** PASS (local code/config/tests; live validation pending TEST-0111)
- **Commit:** 0400a4c
- **Host:** login node Pixi env; live launch on `jiit-gpu01` GPU 7.
- **Plan area / phase:** pose-graph weight selection (Task 4/5) + pending correction guard (Task 3/5) after TEST-0109.
- **Command / check:** `pixi run python -m pytest -q`; `python -m compileall -q navsimu_ws/src scripts`; YAML parse; launch `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag12 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost12 scripts/cluster/run_acceptance_gui.sh`.
- **Expected:** Wheel/gyro-dominant graph resists VO/drop glitches and stays within the 0.30 m SLAM gate so accurate raw SLAM is accepted again after bursts; old anchors never silently popped; map ≤0.25 m through full run with zero ongoing drops under stride 2.
- **Actual:** `pose_graph.py` defaults, `cuvslam.yaml`, adapter defaults and `test_safety_config.py` restored to **σ_vo_xy .05, σ_vo_yaw .02, σ_wheel_xy/.yaw .005/.005, σ_gyro_yaw .005, σ_slam .10/.05** (untrusted gates, limiter .15/.15, pending .75/5 s unchanged; async_sba=false, slam_sync_mode=false, rgb_stride=2 retained). Pending `_maybe_reject_if_inconsistent`: `recent_edge` requires newest accepted SLAM edge stamp ≥ `pending_since_s − 0.5 s`; otherwise no edge is popped and the drain window restarts while pending ≤0.75 m (pending >0.75 m still latches untrusted). New test `test_pending_timeout_keeps_old_anchor_when_no_recent_candidate` (old anchor at t=1.25 preserved while a later 0.15 m VO jump pending times out and drains); existing pending/yaw/limiter tests unchanged and passing. **121 tests pass**, compileall/YAML clean. `docs/design.md` §3.4 updated. Live diag12 launched on GPU 7.
- **Evidence:** `navsimu_ws/src/navsimu_explorer/navsimu_explorer/pose_graph.py`, `navsimu_bringup/config/cuvslam.yaml`, `cuvslam_adapter.py`, `test_pose_graph.py`, `test_safety_config.py`, `docs/design.md`; test output in session.
- **Cause / diagnosis:** TEST-0109 showed VO-heavy weights followed drop-burst VO/raw-SLAM glitches while wheel-dominant weights had already passed offline replays and kept live map ~0.1 m through raw VO/SLAM glitches (TEST-0100); pending pops of stale anchors removed useful constraints without fixing current pending.
- **Fix / next:** TEST-0111 live diag12 on GPU 7; monitor early zero drops/losses, map error, and stability through contention windows; if full run passes all gates, run sequential acceptance seeds 11/22/33.

### TEST-0111 — Live diagnostic `mount-post-diag12` with default weights + stride 2 (FAIL: ATE 0.1508 m & 0 collisions PASS, but transient VO-jump pending 0.777 m permanently latched untrusted at t≈1010 s → FAILED_SAFE at coverage 0.852)

- **Date (UTC):** 2026-12-28 15:46–17:56 (run); analyzed 17:56–18:20
- **Result:** FAIL (FAILED_SAFE; **coverage 0.852281 <0.95**; **ATE RMSE 0.150775 m PASS**; collisions 0; maps loadable; `map.png` + `replay.mp4` OK; 20 losses; trajectory ends t=1009.668 s; `sim_duration_s=1131.801`)
- **Commit:** 9fc9a88 (default weights VO .05/.02, wheel .005/.005, gyro .005, gated SLAM .10/.05; rgb_stride=2; pending recency guard; async_sba=false; post mounts; physical pending/proportional limiter)
- **Host:** non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91, partition `navsimu_gui_mountpost12`, RTF 0.15, shared node (load 50–75, GPUs 85–100%).
- **Plan area / phase:** pose-graph Task 5 live diagnostic seed 11 after TEST-0109/0110 fixes.
- **Command / check:** `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag12 TIME_LIMIT=1800 TIMEOUT_S=20000 ... scripts/cluster/run_acceptance_gui.sh`; finished with report/evaluate/render.
- **Expected:** FINISHED, coverage ≥0.95, ATE ≤0.25 m, 0 collisions, both maps + artifacts; wheel-dominant weights resist contention glitches.
- **Actual:**
  - **t≈0–800 s:** excellent — drops flat at 3 (startup only), 15.15 pairs/sim-s, 0 losses, 0 gate rejects, map error 0.01–0.33 m (periodic ATE RMSE 0.116 m through t≤800); 1→11 raw SLAM jumps accepted with small innovations; pending 0/untrusted 0.
  - **Contention burst t≈819–1022 s:** drops rose 3→149 (then flat after t≈1022), 20 brief health losses (losses #1–3 at t≈887–892, #4–20 t≈913–1008), raw SLAM jumps 11→33 (max 11.95 m/s), raw VO error up to 2.02 m; **map accuracy held: periodic map error 0.06–0.52 m**, 1004/1056 nodes accepted, 49 rejects (`xy_gate` 27, `yaw_gate` 7, combined 8, `pending_timeout` 14, `pending_limit` 2), residual 0.46–0.55, cost ~892–1427.
  - **Terminal event t≈1009.7 s:** after health loss #20 (TRACKING→LOST at wall 1798479643.1), next frame `t=1010.163` had SLAM innovation xy 0.119 m/yaw 0.000 (accepted then immediately `pending_limit`-rejected as node 950); a raw VO propagation jump across the frame gap pushed desired-vs-published physical pending to **0.777 m > 0.75 m**. After rejecting the recent candidate, pending remained 0.777 m → `untrusted=True` permanent latch; adapter logged `point graph pending correction rejected newest SLAM candidate and remains inconsistent (pending_xy=0.777 m, reason=pending_limit); marking localization LOST` at wall 1798479648.4. No further poses/TF published; `trajectory.csv` ends t=1009.668 (pose 4.646,15.546 vs GT 4.42,16.02). Graph kept running internally: pending fell 0.777→0.255 (t≈1020)→0.029→0.000 with accepted count 930→1004 and residual ~0.52–0.54, but the health `_untrusted` latch never cleared. Mission waited its 60 s simulated recovery window, logged `Localization did not recover within the window; ending safely` (wall 1798480045), saved maps, evaluated: **coverage 0.852281**, **ATE 0.150775 m**, 0 collisions, 52 blacklisted viewpoints, path 345.656 m.
- **Evidence:** `runs/acceptance-mount-post-diag12/runs/acceptance-20261228T154652Z-seed11/{report.json,summary.json,evaluate.log,trajectory.csv,ground_truth.csv,launch.log,map.png,replay.mp4,map.pgm,map.yaml}`; `runs/acceptance-mount-post-diag12-gui.stdout`; periodic rows/loss/reject timeline in session.
- **Cause / diagnosis:** (1) Major progress: stride-2 + restored wheel/gyro-dominant weights kept localization accurate (**official ATE RMSE 0.1508 m, 0 collisions**) through the severe contention burst and drop storm; the graph rejected corrupted raw SLAM and recovered innovations to 0.02–0.04 m. (2) The sole hard-gate failure was the **permanent untrusted latch**: a transient raw VO jump during a frame-gap health loss made physical pending 0.777 m (0.027 m above the 0.75 m hard bound) even though the graph was consistent (residual ~0.54, map error ≤0.52 m, innovations ~0.02–0.19 m). Rejecting the recent SLAM node could not reduce a pending driven by VO propagation, so untrusted latched forever; mission's recovery window expired and coverage stopped at 0.852.
- **Fix / next:** TEST-0112 — make untrusted a recoverable LOST hold: while untrusted, keep hard-bound rejection active and limiter draining; clear `untrusted` (and `LocalizationHealth.clear_untrusted`) only after pending stays ≤0.75 m continuously for 1.0 s sim; fresh continuous poses still required for TRACKING; never publish a jump (limiter keeps per-frame ≤0.15 m/s, 0.15 rad/s). 122 tests pass; live diag13 = TEST-0113.

### TEST-0112 — Recoverable untrusted LOST hold after pending returns within hard bound (PASS local tests; live diag13 launched as TEST-0113)

- **Date (UTC):** 2026-12-28 18:05–18:20
- **Result:** PASS (local code/config/tests; live validation pending TEST-0113)
- **Commit:** (this commit)
- **Host:** login node Pixi env; live launch on `jiit-gpu01` GPU 7.
- **Plan area / phase:** pose-graph safety/output recovery (Task 3/5) after TEST-0111.
- **Command / check:** `pixi run python -m pytest -q`; `python -m compileall -q navsimu_ws/src scripts`; YAML parse; launch `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag13 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost13 scripts/cluster/run_acceptance_gui.sh`.
- **Expected:** Transient VO-jump pending above 0.75 m stops Nav2 via LOST while limiter drains, then resumes once pending is inside bound for dwell; no permanent latch/FAILED_SAFE from transient pending; map accuracy and gates unchanged.
- **Actual:** Added `PoseGraphConfig.untrusted_recover_dwell_s: float = 1.0` (validated positive). `_maybe_reject_if_inconsistent` now: if `untrusted`, when `too_far` and newest edge is recent (within pending window) reject it and re-optimize; while pending ≤0.75 m accumulate dwell time, clear `untrusted` only after 1.0 s sim continuous within-bound pending (on clear reset pending window, set reason `recovered`); if pending >bound reset dwell. `current_map_pose` keeps stepping the limiter toward desired even while untrusted (per-frame step still ≤0.15 m/s / 0.15 rad/s). `LocalizationHealth.clear_untrusted()` clears the health hold; adapter logs `pose graph pending correction back within bound for 1.0 s ... resuming localization output`, calls `clear_untrusted`, and resumes publishing smoothed pose/TF only after fresh continuous poses satisfy `recover_after_s` (0.5 s sim) before TRACKING. Gates (0.30 m/0.10 rad), pending bounds (0.75 m/5 s), limiter rates, and recency guard unchanged. New tests: `test_untrusted_recovers_after_pending_returns_within_bound` (asserts stays untrusted until ≥1.0 s after pending first within bound, limiter step bounded, eventually clears) and renamed/extended `test_untrusted_pose_graph_holds_lost_until_cleared`; **122 tests pass**, compileall/YAML clean; `docs/design.md` §3.4 updated. Live diag13 launched on GPU 7.
- **Evidence:** `navsimu_ws/src/navsimu_explorer/navsimu_explorer/{pose_graph.py,localization_core.py,cuvslam_adapter.py}`, `navsimu_explorer/test/{test_pose_graph.py,test_localization_core.py}`, `docs/design.md`; test output in session.
- **Cause / diagnosis:** TEST-0111 proved the graph/weights accurate through contention (ATE 0.1508) but the untrusted latch had no exit even after pending returned inside the hard bound (0.255→0.000) and localization was safe to resume behind the limiter.
- **Fix / next:** TEST-0113 live diag13 on GPU 7; require full 1800 s, FINISHED, coverage ≥0.95, ATE ≤0.25 m, 0 collisions, maps/artifacts, ideally with recovery logged if a transient pending jump recurs; then sequential acceptance seeds 11/22/33.

### TEST-0113 — Live diagnostic `mount-post-diag13` with default weights + stride 2 (FAIL: periodic RMSE 0.067 m through t≈1053 s, then contention-corrupted VO heading leaked through σ_vo .05 after raw SLAM lockout; INCOMPLETE coverage 0.944, ATE 0.896)

- **Date (UTC):** 2026-12-28 18:09–21:45 (run); analyzed 21:45–22:15
- **Result:** FAIL (INCOMPLETE at `sim_duration_s=1904.5`; **coverage 0.944441 <0.95**; **ATE RMSE 0.896115 >0.25**; collisions 0; maps + `map.png` + `replay.mp4` OK; trajectory losses 68; path 530.0 m; blacklisted viewpoints 53)
- **Commit:** 7deb0d9 (default weights VO .05/.02, wheel .005/.005, gyro .005, gated SLAM .10/.05, rgb_stride=2, recoverable untrusted, post mounts, async_sba=false)
- **Host:** non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91, partition `navsimu_gui_mountpost13`, RTF 0.15, shared node (load ~46–60, GPUs 85–100%).
- **Plan area / phase:** pose-graph Task 5 live diagnostic seed 11 after TEST-0112 recovery fix.
- **Command / check:** `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag13 TIME_LIMIT=1800 TIMEOUT_S=20000 ... scripts/cluster/run_acceptance_gui.sh`; completed through save/evaluate/render.
- **Expected:** FINISHED, coverage ≥0.95, ATE ≤0.25 m, 0 collisions, maps/artifacts; recoverable untrusted and default weights handle contention.
- **Actual:**
  - **Clean phase t=0–1053 s:** excellent — periodic map error **0.01–0.17 m** (52 samples, periodic RMSE **0.067 m**), drops flat at 2→3 (startup + 1), 0 losses, 0 gate rejects (except one `pending_timeout` at t≈845), 15.15 pairs/sim-s, `odom_ms 158–165 ms`; 1030/1034 nodes accepted; 4 raw SLAM jumps (max 3.09 m/s) handled. First watcher at t≈1004 s showed map error 0.06 m.
  - **Contention burst 1 t≈1073–1247 s (wall ~20:10–20:29 UTC):** upstream RGB delivery rate fell from 30.3 to 26.0–27.9 frames/sim-s while IMU stayed exactly 100/sim-s; adapter queue drops rose 3→99; 18 brief health losses (`TRACKING↔LOST`, t≈1148–1240); raw SLAM jumps 4→16 (max 24.03 m/s in run). Raw SLAM transition candidates were accepted with innovations 0.26, 0.24, 0.24, 0.22, 0.21, 0.13–0.18… then raw SLAM diverged; at t≈1224 `xy_gate` rejects appeared and after t≈1226 (node 1135/1153) **all subsequent SLAM candidates were rejected for the rest of the run** (`xy_gate+yaw_gate`, innovations 0.69→0.77 m and constant 0.768/0.294; accepted froze at 1135/1789, rejects 651).
  - **Post-contention behavior:** map error drifted 0.12 m (t1157) → 0.21 (1202) → 0.41 (1227) → 0.65 (1247) → 0.24–0.77 (1306–1500) → 1.18–2.01 (1542–1686) → **2.66 m at t=1801**; periodic RMSE t1050–1500 **0.460 m**, t1500–1950 **1.912 m**, overall **0.894 m** (matches official **0.896 m**). Analysis of raw VO displacements vs GT: step-length ratio **1.00** throughout, but VO displacement **direction rotated −40.5° (t≈1306–1426) → −55…−65° (t≈1540–1725) relative to GT**; raw VO position error grew 0.96 m (t1227) → 4.75 (1306) → 23.96 (1427) → 33.16 m (1625). The graph held yaw via gyro and mostly followed wheel, but σ_vo_xy .05 still gave VO a 1% translation variance share; with VO direction rotated ~60°, that leaked ~0.9 cm lateral error per meter traveled → ~1.6 m drift over ~200 m of post-lockout travel.
  - **Late burst t≈1748–1801 s:** drops 168→208, 17 more losses (total **68**), raw jumps 39 (max 24.03 m/s), raw VO max speed 1.30; extra 5 `pending_limit` and 5 `pending_timeout` events; recoverable untrusted hold worked (untrusted stayed 0 at run end, no permanent LOST), but coverage finished at **0.944441** (0.56% short) with `exit_reason=INCOMPLETE` at the 1800 s deadline.
  - **Periodic timing:** `odom_ms` 158–171 ms average throughout; `pairs/sim-s` dropped to 11.1–13.5 only in contention windows; 15.1 when clean.
- **Evidence:** `runs/acceptance-mount-post-diag13/runs/acceptance-20261228T180940Z-seed11/{report.json,summary.json,evaluate.log,trajectory.csv,ground_truth.csv,launch.log,map.png,replay.mp4}`; `runs/acceptance-mount-post-diag13-gui.stdout`; periodic table and VO/GT displacement-direction analysis in session.
- **Cause / diagnosis:** (1) The stride-2 + default-wheel/gyro + recoverable-untrusted stack is accurate (periodic RMSE 0.067 m) until a shared-node contention episode drops/irregularizes the camera stream (upstream image_bridge/Gazebo delivery fell to 26–28/s and adapter drops rose) — IMU stayed at 100/s so the sim clock and tiny-message transport were alive. (2) During that episode cuVSLAM raw VO acquired a heading/map rotation offset (direction −40…−65°, scale 1.00) and raw SLAM drifted beyond the frozen 0.30 m gate → permanent SLAM lockout. (3) Under σ_vo_xy .05 the required VO factor still carried 1% translation variance share; corrupted VO direction leaked ~1% of path length as lateral drift, growing map error to 2.66 m and missing ATE/coverage. (4) The VO-always-present factor means pure gate fixes cannot remove this; reducing VO weight is the allowed tuning knob and keeps the factor in the graph. (5) 68 health losses (not permanent) and 5 pending_limit events (recoverable) show the recoverable hold works; no untrusted latch occurred.
- **Fix / next:** TEST-0114 — set production σ_vo_xy **0.15 m**, σ_vo_yaw **0.04 rad** (VO variance share ~0.1% / ~1.5%); wheel .005, gyro .005, gated SLAM .10/.05, gates/limiter/pending unchanged; add a unit test with 40°-rotated VO direction proving bounded drift; add per-window stall diagnostics (`window_max` timings, `vo_yaw`/`map_yaw`, RGB stamp gap, callback-gap warnings); 123 tests pass. For diag14 also add non-invasive monitoring (GPU-host sysmon with GUI nice-19 + independent ROS camera/pose monitor) to localize contention sources. Live diag14 = TEST-0115; held-out replay revalidation of final config still pending.

### TEST-0114 — Lower VO translation/yaw weight for contention-corrupted VO + stall diagnostics (PASS local tests; live diag14 launched as TEST-0115)

- **Date (UTC):** 2026-12-28 22:10–22:40
- **Result:** PASS (local code/config/tests; live validation pending TEST-0115)
- **Commit:** (this commit)
- **Host:** login node Pixi env; live launch on `jiit-gpu01` GPU 7.
- **Plan area / phase:** pose-graph weight tuning from live contention evidence (Task 4/5) + adapter diagnostics.
- **Command / check:** `pixi run python -m pytest -q`; `python -m compileall -q navsimu_ws/src scripts`; YAML parse; launch `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag14 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost14 scripts/cluster/run_acceptance_gui.sh`.
- **Expected:** Corrupted VO direction after a contention episode contributes ≤0.1% of translation variance → late drift bounded (≤~0.2 m over 200 m path), map stays within 0.25 m ATE even if raw SLAM locks out; no behavior change in clean phase (VO still present as required factor; wheel/gyro/SLAM weights/gates unchanged).
- **Actual:** `PoseGraphConfig` defaults, `cuvslam.yaml`, adapter defaults and `test_safety_config.py`: `sigma_vo_xy=0.15`, `sigma_vo_yaw=0.04`, `sigma_wheel_xy=0.005`, `sigma_wheel_yaw=0.005`, `sigma_gyro_yaw=0.005`, `sigma_slam_xy=0.10`, `sigma_slam_yaw=0.05`; gates `slam_accept_xy_m=0.30`, `slam_accept_yaw_rad=0.10`, `max_pending_xy_m=0.75`, `max_pending_time_s=5.0`, limiter `0.15/0.15` unchanged. New test `test_corrupted_vo_direction_cannot_steer_wheel_gyro_graph`: 200-node straight true path, wheel/gyro exact, VO relative translation rotated 40° (step-length ratio 1) → max position error **<0.12 m** (would be ~0.64 m at σ_vo .05). Adapter diagnostics added: per-window `window_max=(odom_ms, slam_ms, frame_ms, wall_gap_ms, rgb_gap_s)` (sums/maxima reset each 300-pair periodic log), periodic `vo_yaw`/`map_yaw`, tracking-callback gap warning >1500 ms wall, `last_rgb_stamp_ns` gap tracked before stride skip; timing average fields preserved; `live_analyze.py` parser still works. **123 tests pass**, compileall/YAML clean; `docs/design.md` §3.4 updated. Operational non-stack helpers for diagnostics: sysmon (GPU-host load/process CPU, renice `gz sim gui` to +19) and independent best-effort ROS camera/pose monitor on domain 91. Live diag14 launched on GPU 7.
- **Evidence:** `navsimu_ws/src/navsimu_explorer/navsimu_explorer/{pose_graph.py,cuvslam_adapter.py}`, `navsimu_bringup/config/cuvslam.yaml`, `test_pose_graph.py`, `test_safety_config.py`, `test_adapter_queue.py`, `docs/design.md`; test output in session.
- **Cause / diagnosis:** TEST-0113 showed a contention-corrupted VO direction (−40…−65° with scale 1.0) leaking 1% of path length into the map through the σ_vo .05 factor; wheel+gyro dead-reckoning alone was ATE 0.28 m over the full dev bag, and cleaner SLAM anchors correct wheel drift in normal operation.
- **Fix / next:** TEST-0115 live diag14 on GPU 7 with monitors and GUI nice-19; check clean-phase accuracy stays ~0.06 m, and whether a contention episode causes bounded drift (VO weight) plus confirm from monitors/timing whether image loss is upstream bridge/Gazebo vs adapter stalls; if diag14 passes all gates (FINISHED, coverage ≥0.95, ATE ≤0.25, 0 collisions, maps/artifacts), run sequential acceptance seeds 11/22/33.

### TEST-0115 — Live diagnostic `mount-post-diag14` with σ_vo .15/.04 + stride 2 + monitoring (FAIL: telemetry pinned 1.6–3.4 s synchronous `Slam.track` blocks driving RGB gaps/health LOST and smooth raw-SLAM warp; aborted t≈1254 s)

- **Date (UTC):** 2026-12-28 21:54–2026-12-29 00:16 (run, aborted); analyzed 00:16–00:50
- **Result:** FAIL (diagnostic aborted at sim t≈1254 s; periodic ATE RMSE **0.675 m** overall — windows 0–300 0.089, 300–600 0.178, 600–900 0.109, 900–1100 0.926, 1100–1300 1.644 m; max 1.906 m; 23 losses, 0 pending_limit, 0 untrusted)
- **Commit:** fb0a529 (σ_vo_xy .15, σ_vo_yaw .04, wheel/gyro .005, gated SLAM .10/.05, gates/limiter unchanged; rgb_stride 2; pending recency guard; recoverable untrusted; post mounts)
- **Host:** non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91, partition `navsimu_gui_mountpost14`, RTF 0.15, shared node; added non-stack monitors `runs/sysmon.py` (5 s load/GPU7/process CPU, renice `gz sim gui` to +19) and `runs/rosmon.py` (independent best-effort ROS camera/pose/status monitor, domain 91).
- **Plan area / phase:** pose-graph Task 5 live diagnostic seed 11 after TEST-0114 VO down-weight; instrumentation to localize contention failures.
- **Command / check:** `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag14 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost14 scripts/cluster/run_acceptance_gui.sh`; aborted 00:16 UTC after RMSE/ATE unrecoverable.
- **Expected:** σ_vo .15/.04 limits corrupted-VO leakage after contention; clean ATE ~0.1–0.15 m; full 1800 s FINISHED.
- **Actual:**
  - **t=0–873 s:** clean — drops flat at 2 (startup), 15.15 pairs/sim-s, map error 0.02–0.28 m (periodic RMSE windows 0.089/0.178), 0 losses until 902; 23 `xy_gate` rejects at t≈427–462 handled and raw SLAM re-accepted; raw VO worsened to 4 m later but map held at 0.05–0.28 m through t≈873 (σ_vo change helped clean/early robustness).
  - **New `window_max` telemetry (TEST-0114 diagnostics) exposed the mechanism:**
    - `slam_ms_max` per 300-pair window was **1.6–3.4 s** in contention windows (t≈815–937: 1730, 1615, 1670, 2666, 2865, 2993 ms; t≈1010: 2794 ms; t≈1137–1160: 3053, 3181 ms; t≈1210–1247: 3350, 3402 ms), while `odom_ms_max` stayed 233–422 ms and `wall_gap_ms` 427–571 ms.
    - Each long `Slam.track` block stretched RGB delivery (`rgb_gap_s` 0.13–0.83 s in those windows, vs 0.033 s clean), raised `rgb_drop` 2→83, and triggered **23 health losses** (first at t≈902.5; next cluster t≈1130–1156; late cluster t≈1209–1234); `max_img_gap` stayed 2.271 s startup.
    - `sysmon` showed load 50–67, GPU7 100%/~45 GB, GUI nice-19 applied (3.8–4.3 cores idle), server ~1.0–1.2, adapter normally 0.4–0.8 cores; from wall 23:55:23 UTC (sim≈1090) adapter CPU jumped to **3–5 cores in sustained 10–60 s stretches** (background SLAM optimization storm) with brief 0.4–0.6 core gaps, matching the late block/loss cluster.
    - `rosmon` independently confirmed camera message counts 15–23 per 5 s (occasionally 4.4/s) and pose 10–12 per 5 s, gap 0.033/0.066 s clean; pauses visible in block windows.
  - **Raw SLAM smooth warp & graph response:** raw SLAM error at jumps: t=925.49 0.16 m, 926.01 0.06 m (accurate), t=1005.35 **0.88 m east** (jumps 8→24 by end, max 9.13 m/s), t=1147.9 1.16 m, t=1151.1 1.25 m, t=1226.05 3.28 m. Graph accepted nodes 885–904 (t≈937–957) with innovations 0.137→0.050 m (no rejects between t≈937–1116), dragging map error 0.21 m (t=937.5) → **1.00 m (t=957.3)** → 1.02 (977) → 0.97–1.48 (1017–1161) → **1.91 m (1181)**; raw VO error reached 12.17 m at abort (pos (-12.169,15.946), map (-6.799,15.940)).
  - **Synthetic reproduction:** feeding pose_graph a 140-node straight wheel/gyro/VO chain with raw SLAM drifting laterally 0.04 m/node for 20 nodes yields 20/20 accepted (innovations 0.04→0.29 < 0.30 gate) and 0.79 m graph error; this is the **smooth warp** failure mode of the approved per-node gate + unary SLAM design (unavoidable by sigma tuning: σ_slam .2/.3 still follow; Huber 0.5/1.0 reduce to 0.62/0.55 m; wheel/VO σ variations still ≥0.6–0.8 m unless gate tightened <0.15, which was not done).
  - **End state at abort t≈1254 s:** losses 23; drops 83; raw jumps 24 max 9.13 m/s; raw VO error 12.2 m; nodes 1178 / accepted 1047 / rejected 128; `pending_limit=0`, untrusted 0; periodic map error 1.6–1.9 m. ATE already >0.25 irrecoverable → aborted.
- **Evidence:** `runs/acceptance-mount-post-diag14/runs/acceptance-20261228T215449Z-seed11/{launch.log,ground_truth.csv}`; `runs/acceptance-mount-post-diag14-gui.stdout`; `runs/sysmon-diag14.csv`; `runs/rosmon-diag14.csv`; synthetic pose-graph reproduction in session.
- **Cause / diagnosis:** Root trigger is **cuVSLAM async SLAM's synchronous coupling in `Slam.track`**: under shared-node load, individual calls blocked 1.6–3.4 s (background PGO/lock contention; one sustained 3–5 core storm), stalling the adapter callback, causing RGB delivery gaps/drops and health LOST, then raw SLAM/VO corruption. The σ_vo .15/.04 change worked as designed while frames were regular (map error ≤0.28 m through t≈873), but once RAW SLAM warped smoothly (0.04 m/node for 20 nodes, all within the 0.30 m per-node gate), the approved unary-SLAM graph followed it to 1.0 m in 20 s; the gate only rejects jumps >0.30 m. Wheel factors were present/healthy (factor counts later added; no pending/untrusted).
- **Fix / next:** TEST-0116 — throttle cuVSLAM loop-closure/PGO spacing via `SlamConfig.throttling_time_ms` (default/yaml 10000 ms) to prevent async SLAM optimization storms/blocking `Slam.track`; add factor-count + wheel_used/missing diagnostics; verify replay; live diag15 = TEST-0117. Negative results recorded: threading/queueing SLAM failed (cuVSLAM single image-context/State lifetime; `Failed to acquire image context from image_manager`, 0.12 rad yaw alignment error, nanobind leaks; probes `probe-async1/2/3`); sparse node-rate SLAM feeding corrupted raw SLAM yaw (+0.19–0.23 rad `yaw_gate` rejects; `probe-rate1`) — every-frame feed + throttling retained.

### TEST-0116 — Throttle cuVSLAM loop-closure/PGO spacing (`slam_throttling_time_ms: 10000`) + factor-count diagnostics (PASS local tests; replay probe & live diag15)

- **Date (UTC):** 2026-12-29 00:50–01:05
- **Result:** PASS (local config/code/tests; replay probe `probe-throttle1`; live validation pending TEST-0117)
- **Commit:** 0035271
- **Host:** login node Pixi env; GPU replay probe / live on `jiit-gpu01` GPU 7.
- **Plan area / phase:** adapter/cuVSLAM SLAM configuration robustness after TEST-0115 root-cause telemetry.
- **Command / check:** `pixi run python -m pytest -q`; compileall; YAML parse; replay `probe-throttle1` (newbag, rate 1.0, offset 60, duration 180, skip save map); launch live diag15.
- **Expected:** Background loop-closure optimizations spaced out so `Slam.track` no longer blocks 1.6–3.4 s under contention; frame stream stays regular; raw SLAM stays clean; replay probe restores every-frame SLAM acceptance (no yaw-gate cascade).
- **Actual (probe):** `probe-throttle1` (newbag rate 1.0, offset 60, 180 s, GPU 7) **REPLAY_OK**: ATE raw 0.0009 m, max XY 0.0025 m, 19 nodes / **18 accepted / 0 rejected** SLAM observations, `factor_counts=(vo=18 wheel=18 gyro=18 slam=18)`, `wheel_used=19 wheel_missing=0`, `slam_ms` window max 0.2 ms, rgb_drop 1, 0 slam errors — confirms every-frame SLAM feed restored with `throttling_time_ms=10000`.
- **Actual (local):** Added `slam_throttling_time_ms` param (default 10000; `cuvslam.yaml: slam_throttling_time_ms: 10000`) passed to `vslam.Tracker.SlamConfig(sync_mode=False, max_map_size=0, planar_constraints=False, throttling_time_ms=...)`; init log prints `throttling_time_ms=10000`. Added `factor_counts=(vo=.. wheel=.. gyro=.. slam=..)` and `wheel_used/wheel_missing` to periodic diagnostics + `test_safety_config` assertion `slam_throttling_time_ms == 10000`. **123 tests pass**, compileall/YAML clean. Negative alternatives rejected/documented: SLAM worker thread + bounded queue (`probe-async1/2/3`) violated cuVSLAM's single image-context/State lifetime (odometry `Failed to acquire image context from image_manager`, nanobind leak warnings, `get_all_slam_poses(1)` returns oldest pose so alignment lagged → 0.12 rad yaw_gate rejects); sparse node-rate SLAM feed (`probe-rate1`) yielded 0.19–0.23 rad raw-SLAM yaw offset (`yaw_gate` rejects) — SLAM requires every-frame odometry states. Replay probe `probe-throttle1` confirms every-frame feed + throttling initializes and accepts candidates with small innovations (details below / rerun log).
- **Evidence:** `navsimu_ws/src/navsimu_explorer/navsimu_explorer/cuvslam_adapter.py`, `navsimu_bringup/config/cuvslam.yaml`, `test_safety_config.py`, `docs/design.md`; replay `runs/replay-matrix/probe-throttle1/`; `runs/replay-matrix/probe-async1..3`, `probe-rate1`.
- **Cause / diagnosis:** TEST-0115 `window_max` showed synchronous `Slam.track` stalls matching background loop-closure/PGO activity; throttling time between loop closure events is the supported Slam.Config knob to prevent continuous PGO storms without disabling cuVSLAM SLAM or changing gates.
- **Fix / next:** TEST-0117 — live diag15 with `slam_throttling_time_ms: 10000` + sysmon/rosmon + GUI nice-19; verify `window_max slam_ms` stays small, zero losses/drops, map ≤0.25 m through 1800 s; if a smooth raw-SLAM warp still occurs within the 0.30 m gate, next step is a documented multi-node consistency guard (tightening, not relaxing, the approved gate).

### TEST-0117 — Live diagnostic `mount-post-diag15` with SLAM loop-closure throttling (FAIL: throttling eliminated `Slam.track` blocks and losses, but a true 0.304 m raw-SLAM loop-closure correction was rejected by the frozen 0.30 m gate at t≈311 s → permanent SLAM lockout; aborted t≈487 s)

- **Date (UTC):** 2026-12-29 00:58–01:53 (run); analyzed 01:53–02:10
- **Result:** FAIL (diagnostic aborted at sim t≈487 s; periodic ATE RMSE **0.520 m** overall — 0–250 s **0.038 m**, 250–350 s 0.430 m, 350–500 s 0.890 m; max 0.976 m; 0 losses, 0 pending_limit, 0 untrusted)
- **Commit:** 0035271 (slam_throttling_time_ms=10000; σ_vo_xy .15, σ_vo_yaw .04; wheel/gyro .005; gated SLAM .10/.05; gates 0.30 m/0.10 rad; rgb_stride 2; recoverable untrusted; post mounts) + monitors `sysmon`/`rosmon`, GUI nice-19
- **Host:** non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91, partition `navsimu_gui_mountpost15`, RTF 0.15.
- **Plan area / phase:** pose-graph Task 5 live diagnostic seed 11 after TEST-0116 throttle fix.
- **Command / check:** `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag15 TIME_LIMIT=1800 TIMEOUT_S=20000 ... scripts/cluster/run_acceptance_gui.sh`; aborted 01:53 UTC after permanent SLAM lockout made ATE unrecoverable.
- **Expected:** Throttled SLAM gives zero `Slam.track` blocks/losses/frame gaps; map stays clean; raw SLAM corrections accepted; full 1800 s.
- **Actual:**
  - **Throttling worked:** `throttling_time_ms=10000` confirmed in init log; all 24 windows show `window_max slam_ms=0.1–0.2 ms` (no 1.6–3.4 s blocks), `odom_ms_max` 244–448 ms, `wall_gap_ms` 425–504 ms, **0 losses**, **drops flat at 1 (startup)**, 0 `tracking callback gap` warnings, 15.15 pairs/sim-s; `factor_counts` confirms wheel factors present (`vo=449 wheel=447 gyro=449 slam=292`, `wheel_used=447/449`, `wheel_missing=2` startup); 0 `pending_limit`, untrusted 0, `pending_timeout` 0.
  - **Clean early accuracy:** map error 0.01–0.08 m through t=258 s (periodic RMSE 0.038 m 0–250 s, max 0.079 m), then 0.16 (t=258) → 0.31–0.39 (t=278–317) → 0.72 (t=337) → 0.77–0.98 (t=357–436) → 0.88 (t=456).
  - **Gate-edge lockout at t≈310.3 s:** raw SLAM map jump speed 5.44 m/s at t=310.30 moved raw SLAM **0.36 m** back to GT (raw map `(0.548,-0.089)` vs GT → **raw error 0.01 m**, a true loop-closure correction of its preceding drift). First rejected observation: `t=311.091 node=294: innovation_xy=0.304 innovation_yaw=0.016 reason=xy_gate` — only **0.004 m** over the frozen 0.30 m gate. Nodes 294–449 all rejected (`xy_gate` count 156); accepted count froze at **292/450** (slam factor count 292). Graph then dead-reckoned on wheel/gyro + weak VO; raw VO error stayed 0.37–0.55 m while graph map error grew to 0.98 m by t=436.
  - **Raw VO/map yaw:** map yaw error only −0.5°→−3.1°→+0.1°; VO yaw error −1.3°→+0.3° — graph orientation remained accurate; drift was translation only.
- **Evidence:** `runs/acceptance-mount-post-diag15/runs/acceptance-20261229T005820Z-seed11/{launch.log,ground_truth.csv}`; `runs/acceptance-mount-post-diag15-gui.stdout`; `runs/sysmon-diag15.csv`; `runs/rosmon-diag15.csv`.
- **Cause / diagnosis:** Throttling solved the `Slam.track` PGO-block failure mode completely (zero blocks/losses/frame gaps over 487 s). The next failure is structural: cuVSLAM raw SLAM accumulates ~0.3–0.5 m drift between loop closures; the loop-closure correction that returns it to truth is a discrete ~0.3–0.5 m jump. The plan-frozen 0.30 m innovation gate rejects any true correction just over 0.30 m (here 0.304 m), locking out SLAM permanently and letting wheel/gyro+VO dead-reckon away (wheel slip on this path: map error 0.36→0.98 m in 125 s after lockout). False closures from the B3 report/old bag are ~8.7–10 m; 0.50 m gate would still reject them by >17×. Per approved plan (`docs/plan-localization-pose-graph.md` §2.2/§11: "If no threshold rejects false closures while accepting useful ones, stop and report — do not widen the gates"), stopped and escalated for a gate-threshold decision instead of widening unilaterally.
- **Fix / next:** BLOCKED on user decision — (a) approve retuning `pose_graph_slam_accept_xy_m` from 0.30 m to 0.50 m (acceptance gates/radius/seeds unchanged; false 10 m closures still rejected; replay revalidation), or (b) keep 0.30 m and stop/report per plan. Acceptance score 0/3; `v0.1.0` untagged.

### TEST-0118 — User-approved retune of pose-graph SLAM innovation gate to 0.50 m (PASS local tests; live diag16 = TEST-0119)

- **Date (UTC):** 2026-12-30 02:10–02:30
- **Result:** PASS (local code/config/tests; live validation pending TEST-0119)
- **Commit:** (this commit)
- **Host:** login node Pixi env; live launch on `jiit-gpu01` GPU 7.
- **Plan area / phase:** pose-graph Task 5 gate-threshold decision after TEST-0117 stop-and-report.
- **Command / check:** `pixi run python -m pytest -q`; compileall; YAML parse; launch live diag16 with `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag16 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost16 scripts/cluster/run_acceptance_gui.sh`.
- **Expected:** Live true raw-SLAM loop-closure corrections of 0.30–0.45 m accepted instead of causing permanent lockout; 8.7–10 m false closures still rejected >17×; yaw gate, pending bounds, limiter, acceptance gates unchanged; clean run passes FINISHED/coverage ≥0.95/ATE ≤0.25 m/0 collisions/maps+artifacts; then seeds 11/22/33 sequential.
- **Actual:** After TEST-0117 stopped per plan stop-and-report rule, user explicitly approved "Retune innovation gate to 0.50 m (Recommended)". Changed `PoseGraphConfig.slam_accept_xy_m` default 0.30→0.50, `cuvslam.yaml: pose_graph_slam_accept_xy_m: 0.50` (with rationale comment), adapter default 0.50, `test_safety_config.py` assertion 0.50. Left `slam_accept_yaw_rad: 0.10`, `max_pending_xy_m: 0.75`, `max_pending_time_s: 5.0`, limiter `0.15/0.15`, sigmas (VO .15/.04, wheel .005/.005, gyro .005, SLAM .10/.05), `slam_throttling_time_ms: 10000`, `rgb_stride: 2`, recoverable untrusted, all acceptance gates/radius/seeds/RTF cap unchanged. Added `test_default_gate_accepts_true_0p30m_correction_and_rejects_false_closure` (0.304 m true correction accepted; 10 m false closure rejected `xy_gate`); **124 tests pass**, compileall/YAML clean. Amended `docs/plan-localization-pose-graph.md` (status + §2.2 note) and `docs/design.md` §3.4 with dated user-approved change and evidence. Non-stack monitors sysmon/rosmon + GUI nice-19 will be used for diag16; held-out replay revalidation with final config still pending.
- **Evidence:** `navsimu_ws/src/navsimu_explorer/navsimu_explorer/{pose_graph.py,cuvslam_adapter.py}`, `navsimu_bringup/config/cuvslam.yaml`, `test_safety_config.py`, `test_pose_graph.py`, `docs/plan-localization-pose-graph.md`, `docs/design.md`; test output in session.
- **Cause / diagnosis:** TEST-0117 live showed a true 0.304 m raw-SLAM loop-closure correction rejected by 0.004 m at the 0.30 m gate, locking out SLAM for the rest of the run; false closures are 8.7–10 m.
- **Fix / next:** TEST-0119 live diag16 with 0.50 m gate + throttling + σ_vo .15/.04 + stride 2; verify no lockout, map ≤0.25 m, zero losses/drops/untuned; if full gates pass (FINISHED, coverage ≥0.95, ATE ≤0.25 m, 0 collisions, maps/artifacts), immediately run sequential seeds 11/22/33 on GPU 7.

### TEST-0119 — Live diagnostic `mount-post-diag16` with 0.50 m SLAM gate + throttling (FAIL: throttling held perfectly and VO stayed 0.22 m RMSE, but raw cuVSLAM SLAM drifted smoothly up to 1.67 m in a long aisle while graph followed dense SLAM anchors; corrections then rejected → graph dead-reckoned to 2.02 m; aborted t≈677 s)

- **Date (UTC):** 2026-12-30 02:17–03:34 (run); analyzed 03:34–04:05
- **Result:** FAIL (diagnostic aborted at sim t≈677 s; periodic graph map RMSE **0.852 m** overall, max 2.021 m; raw VO RMSE **0.224 m**; 0 losses, 0 collisions, 0 pending_limit, 0 untrusted, 3 pending_timeout, 0 gate locks until t≈573)
- **Commit:** 0400a4c (0.50 m SLAM innovation gate, throttling 10 s, stride 2, σ_vo .15/.04, wheel/gyro .005, SLAM .10/.05) + sysmon/rosmon monitors, GUI nice-19
- **Host:** non-headless GUI `run_acceptance_gui.sh` on `jiit-gpu01` GPU 7, domain 91, partition `navsimu_gui_mountpost16`, RTF 0.15.
- **Plan area / phase:** pose-graph Task 5 live diagnostic seed 11 after TEST-0118 gate retune.
- **Command / check:** `CUDA_VISIBLE_DEVICES=7 SEEDS="11" RUN_TAG=mount-post-diag16 TIME_LIMIT=1800 TIMEOUT_S=20000 NAVSIMU_ROS_DOMAIN_ID=91 NAVSIMU_GZ_PARTITION=navsimu_gui_mountpost16 scripts/cluster/run_acceptance_gui.sh`; aborted 03:34 UTC when graph error trend was irrecoverable (2.02 m, SLAM locked out).
- **Expected:** 0.50 m gate accepts true raw-SLAM loop-closure corrections; throttling keeps frame stream regular; graph stays ≤0.25 m over the full 1800 s.
- **Actual:**
  - **Stream/health excellent:** 0 losses, 0 tracking-callback gaps, drops flat at 5 (startup), 15.15 pairs/s, `window_max slam_ms` 0.1–74 ms (no `Slam.track` blocking), 0 `slam_track_errors`, wheel factors present every node (`factor_counts vo=619 wheel=619 gyro=619`, `wheel_used=620 wheel_missing=0`), 0 pending_limit, 3 pending_timeout (t=300.4, 307.8, 332.0), 0 untrusted.
  - **Early clean:** graph error 0.01–0.08 m through t≈270 s (periodic RMSE 0–100 s 0.021 m, 100–300 s 0.081 m), raw VO error ~0.1–0.18 m.
  - **Raw SLAM smooth drift followed:** at t=321.49 raw SLAM produced a 6.17 m/s jump to raw map `(1.031, 14.995)` (raw error 0.47 m); accepted at innovation_xy **0.394 m**, innovation_yaw **0.067 rad** (inside retuned 0.50 m gate); graph yaw then followed raw SLAM to −3…−5° error while raw VO yaw stayed ±1°; from t≈321→545 raw SLAM drifted **smoothly** to 1.67 m error at t≈505 with **no raw jump** (raw jump count stayed 2 until t=545.89), accepted with tiny innovations 0.01–0.03 m; graph followed raw SLAM exactly (graph error 0.21→0.37→0.66→0.69→1.17→1.27→1.42→1.67 m at t=306→346→366→405→445→465→485→505).
  - **Lockout during recovery:** raw SLAM jump t=545.89 (raw error 1.28 m) partial correction; then t=562.52 (raw error 0.36 m), t=572.95 (0.30 m), t=585.55 (0.01 m — near-exact GT). By then graph had 0.78–1.27 m error with ~5° yaw error: candidates rejected at t=573.9+ by `yaw_gate` (innovation_yaw 0.116–0.118 >0.10), then `xy_gate` (0.51→2.11 m; 86 xy_gate + 12 yaw_gate + 5 both); accepted froze at 528/620; graph dead-reckoned 1.27→2.02 m by t=623 while raw VO stayed 0.25–0.37 m; a late candidate at t=672.08 was accepted (0.488/0.096) as graph drifted back.
  - **Periodic graph RMSE by time:** 0–100 s 0.021 m; 100–300 s 0.081 m; 300–460 s 0.637 m; 460–560 s 1.436 m; 560–640 s 1.327 m; 640–677 s 1.285 m; overall 0.852 m. Raw VO overall RMSE 0.224 m.
- **Evidence:** `runs/acceptance-mount-post-diag16/runs/acceptance-20261230T021724Z-seed11/{launch.log,ground_truth.csv}`; `runs/acceptance-mount-post-diag16-gui.stdout`; `runs/sysmon-diag16.csv`; `runs/rosmon-diag16.csv`.
- **Cause / diagnosis:** Throttling fixed `Slam.track` stalls completely (window_max 0.1–74 ms, 0 losses, drops flat), and the 0.50 m gate was not the blocker. The failure is that **dense per-node cuVSLAM SLAM unary factors dominate the graph's long-wavelength solution**: with wheel/gyro relative sigma 0.005 and SLAM unary sigma 0.10/.05 at every node, the optimizer follows a smooth raw-SLAM drift (1.67 m translation + ~5° yaw warp over ~200 nodes) almost exactly (synthetic reproduction: 1.60 m drift followed with 1.58 m node error) even though raw VO stayed 0.22 m RMSE; the resulting yaw error then makes dead-reckoning diverge and causes `yaw_gate`/`xy_gate` lockout when raw SLAM loop-closes back to truth. This is the smooth raw-SLAM warp class seen in TEST-0115, now without any frame drops/losses.
- **Fix / next:** Implement a documented tightening/compatibility guard limiting SLAM factors' influence relative to an independent relative-motion dead-reckoned chain (wheel+gyro+VO) before launch; regression tests for smooth SLAM drift + true loop-closure recovery; replay validation. Keep 0.50 m innovation gate, yaw gate 0.10, pending/limiter, all acceptance gates/evaluator/seed/RTF unchanged.

