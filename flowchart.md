# NaviSimu Flowcharts

Simple diagrams of how the system, mission loop, localization, and acceptance work. Exact details are in `docs/design.md`; the final status is summarized in `approach.md`. **Release `v0.1.0` passed all three acceptance seeds and the held-out replay.**

## 1. System overview

```mermaid
flowchart LR
    subgraph SIM["Gazebo + Clearpath J100"]
        SEN["Sensors<br/>RGB-D camera, 2D LiDAR, IMU, wheel odom"]
        ROB["Robot base + diff-drive controllers"]
    end

    subgraph LOC["Localization: cuVSLAM adapter (only TF owner)"]
        CV["cuVSLAM RGB-D-only<br/>raw visual odometry + SLAM candidates"]
        PG["Planar pose-graph smoother<br/>VO + wheel + gyro + gated SLAM"]
        GATE["Startup keyframe gate<br/>LocalizationHealth"]
        TF["TF: map -> odom -> base_link<br/>/slam_pose, /vo_pose, status"]
        CV --> PG --> GATE --> TF
    end

    subgraph MAP["Mapping: custom"]
        OM["Occupancy mapper<br/>5 cm log-odds, fixed map frame<br/>never warped; obstacle-persistent"]
        MAPMSG["/map clipped to warehouse envelope<br/>unknown / free / occupied"]
        OM --> MAPMSG
    end

    subgraph EXPLORE["Exploration: custom"]
        PLAN["Frontier planner<br/>safe viewpoints + virtual-scan gain<br/>frontier-proximity + cluster retirement"]
        FSM["Mission state machine<br/>EXPLORE / EXECUTE / CLEANUP / SAVE"]
        FSM --> PLAN
    end

    subgraph NAV["Navigation and safety"]
        N2["Nav2: Smac planner<br/>RotationShim + DWB"]
        SAFE["twist_mux -> collision monitor<br/>output /cmd_vel"]
        N2 --> SAFE
    end

    subgraph EVAL["Offline evaluation only - never robot input"]
        REF["Reference map + ground truth"]
        MET["Evaluator:<br/>coverage, ATE, collisions, maps"]
        REF --> MET
    end

    SEN -->|"RGB + depth + camera_info"| CV
    SEN -->|"wheel odom + IMU"| PG
    SEN -->|"/navsimu/scan"| OM
    TF -->|"live map -> scan pose"| OM
    TF -->|"slam_pose"| PLAN
    MAPMSG --> PLAN
    PLAN -->|"NavigateToPose goal"| N2
    FSM -->|"status / control"| N2
    SAFE -->|"/cmd_vel"| ROB
    MAPMSG -.->|"saved run output"| MET
    MET -.->|"reports only"| REPORT["runs/.../report.json + map.png + replay.mp4"]
```

Notes:
- The robot receives only sensor data and the known outer warehouse envelope; never the reference map or ground truth.
- Offline evaluation reads run outputs after the mission; it is not part of the robot control loop.

## 2. Mission and exploration loop

```mermaid
flowchart TD
    WAIT["WAIT_FOR_SENSORS"] -->|"TRACKING + fresh /map + robot cell passable"| EXPLORE["EXPLORE"]
    EXPLORE -->|"frontier goal chosen"| EXEC["EXECUTE_GOAL"]
    EXEC -->|"reached + settle 1 s"| GOOD{"Enough new known<br/>interior area?"}
    GOOD -->|"yes"| EXPLORE
    GOOD -->|"no: zero-progress"| RET["Retire only this frontier cluster's cells<br/>blacklist viewpoint 1 m<br/>no radial dead zone"] --> EXPLORE
    EXEC -->|"aborted / 75 s timeout / 25 s stall / invalid"| FAIL["Blacklist viewpoint 1 m<br/>retire its cluster cells"] --> EXPLORE

    EXPLORE -->|"no reachable normal goal"| CLEAN["CLEANUP - bounded one-pass safety net<br/>clusters >= 3 cells, gain >= 1.5 m2<br/>each goal attempted at most once"]
    CLEAN -->|"cleanup goal chosen"| EXECC["EXECUTE_CLEANUP_GOAL"]
    EXECC -->|"arrived or failed"| CLEAN
    CLEAN -->|"no cleanup goal"| SAVE["SAVE<br/>occupancy map + cuVSLAM map<br/>trajectory + summary"]
    SAVE --> FIN["FINISHED"]

    EXEC -.->|"LOST"| PAUSE["PAUSE_RECOVERY<br/>cancel goal, stop, 60 s bounded recovery"]
    EXPLORE -.->|"LOST"| PAUSE
    CLEAN -.->|"LOST"| PAUSE
    PAUSE -->|"TRACKING returns"| EXPLORE
    PAUSE -->|"recovery window expires"| SAVE2["SAVE partial"] --> FAILSAFE["FAILED_SAFE"]
    EXPLORE -.->|"sim deadline 1800 s<br/>from any active state"| SAVE3["SAVE partial"] --> INC["INCOMPLETE"]

    NOTE["Stopping rule: no reachable, unretired<br/>normal frontier (>=3 cells, >=0.5 m2)<br/>or bounded cleanup goal (>=3 cells, >=1.5 m2)<br/>remains; sub-m2 speckle is ignored"]
    CLEAN -.- NOTE
```

Goal switching uses hysteresis (`switch_margin: 1.25`, 3 confirmations); unproductive/failed goals retire only their specific cluster, never a radial region.

## 3. Localization: final pipeline

```mermaid
flowchart TD
    RGB["RGB-D frames at 30 Hz sim<br/>(adapter feeds 15 Hz)"] --> CV["cuVSLAM 17.0.1 RGB-D-only"]
    CV --> VO["cuVSLAM raw visual odometry<br/>relative motion between nodes"]
    CV --> SL["cuVSLAM raw SLAM pose<br/>candidate observation only"]
    WHEEL["/navsimu/wheel_odom<br/>relative wheel motion"] --> PG["Planar pose-graph smoother<br/>2D nodes (x, y, yaw), fixed origin<br/>VO + wheel + gyro factors"]
    GYRO["/navsimu/imu gyro z<br/>relative yaw increment"] --> PG
    SL --> CHECK{"Graph gate (<= 0.50 m, 0.10 rad)<br/>AND dead-reckoned consistency<br/>(abs <= 0.25 m, 0.03 rad;<br/>20-node displacement <= 0.08 m, 0.05 rad)"}
    CHECK -->|"no: reject, graph unchanged"| REJECT["Log rejection + diagnostics"]
    CHECK -->|"yes: consistent correction"| PG
    PG --> SMOOTH["Optimized map pose<br/>propagate to current frame"]
    SMOOTH --> LIMIT["Rate-limit map -> odom correction<br/>max 0.15 m/s, 0.15 rad/s<br/>max pending 0.75 m / 5 s"]
    LIMIT --> PUB["Publish smooth map -> odom -> base_link<br/>only TF/localization owner remains the adapter"]
    LIMIT -->|"correction cannot be reconciled"| LOST["Mark localization LOST<br/>stop robot safely"]
```

History and validation:
- Earlier raw localization drifted ~4.77 m over ~1900 s and occasionally accepted false ~8–10 m SLAM jumps, warping the map and failing attempts 20–22.
- The pose-graph smoother (plus fixed-frame, non-warping mapping) removed that failure mode. Final live acceptance passed 3/3 seeds with ATE 0.098–0.117 m and zero collisions/losses.
- The old 44 GiB diagnostic bag predates `/navsimu/wheel_odom`; the final held-out replay passed with the wheel factor disabled while still exercising VO, gyro, and SLAM gating. Live runs use VO + wheel + gyro + gated SLAM.

## 4. Acceptance and release flow

```mermaid
flowchart LR
    A["Pull build/foundation<br/>run unit/config tests"] --> B["Sequential live seeds<br/>11, 22, 33<br/>non-headless, RTF 0.15"]
    B --> C["Each run saves map.pgm/yaml,<br/>cuvslam_map, trajectory, summary,<br/>ground truth, collisions, map.png, replay.mp4"]
    C --> D["Offline evaluator"]
    D --> E{"Every seed passes every gate?<br/>FINISHED, coverage >= 95%,<br/>ATE <= 0.25 m, 0 collisions,<br/>both maps loadable, PNG + MP4"}
    E -->|"yes"| F["Archive docs/acceptance/attemptXX<br/>update failure.md, README, CHANGELOG<br/>tag v0.1.0 and push"]
    E -->|"no"| G["Log failure in failure.md<br/>diagnose specific cause<br/>add regression test"]
    G --> H["Replay / unit validation"] --> B
```

## 5. Final decision path

```mermaid
flowchart TD
    A["Attempt 20: 0/3<br/>coverage 64-82%, ATE 0.40-0.78 m"] --> B["Recovery A1-A4: cluster-only retirement,<br/>envelope, physical radius 0.31 m"]
    B --> C["Replay A/B + attempts 21/22<br/>B3 stop: 0/3, no tag"]
    C --> D["Implement planar pose-graph smoother<br/>+ offline replay gates"]
    D --> E["Live diagnostics: mapper no-warp + persistent hits,<br/>obstacle-halo sealing, bounded cleanup,<br/>frontier-proximity viewpoint ranking"]
    E --> F["diag28 PASS<br/>then sequential seeds 11 / 22 / 33"]
    F --> G["ACCEPTANCE PASS 3/3<br/>archive docs/acceptance/attempt23"]
    G --> H["Held-out oldbag replay PASS<br/>139 unit/config tests"]
    H --> I["Tag v0.1.0 at 6db9147<br/>push build/foundation and main"]
```
