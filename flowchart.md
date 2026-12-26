# NaviSimu Flowcharts

Simple diagrams of how the system, mission loop, localization, and acceptance work. Exact details are in `docs/design.md`; the current status is summarized in `approach.md`.

## 1. System overview

```mermaid
flowchart LR
    subgraph SIM["Gazebo + Clearpath J100"]
        SEN["Sensors<br/>RGB-D camera, 2D LiDAR, IMU, wheel odom"]
        ROB["Robot base + diff-drive controllers"]
    end

    subgraph LOC["Localization: cuVSLAM adapter (only TF owner)"]
        CV["cuVSLAM RGB-D-only<br/>raw visual odometry + visual SLAM"]
        GATE["Startup keyframe gate<br/>LocalizationHealth"]
        TF["TF: map -> odom -> base_link<br/>/slam_pose, /vo_pose, status"]
        CV --> GATE --> TF
    end

    subgraph MAP["Mapping: custom"]
        OM["Occupancy mapper<br/>5 cm log-odds grid<br/>0.10 m endpoint margin"]
        MAPMSG["/map clipped to warehouse envelope<br/>unknown / free / occupied"]
        OM --> MAPMSG
    end

    subgraph EXPLORE["Exploration: custom"]
        PLAN["Frontier planner<br/>safe viewpoints + virtual-scan gain<br/>cluster-only retirement"]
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
    SEN -->|"/navsimu/scan"| OM
    TF -->|"map -> base_link pose"| OM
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
- Grey/offline evaluation reads run outputs after the mission; it is not part of the robot control loop.

## 2. Mission and exploration loop

```mermaid
flowchart TD
    WAIT["WAIT_FOR_SENSORS"] -->|"TRACKING + fresh /map + robot cell passable"| EXPLORE["EXPLORE"]
    EXPLORE -->|"frontier goal chosen"| EXEC["EXECUTE_GOAL"]
    EXEC -->|"reached + settle 1 s"| GOOD{"Enough new known<br/>interior area?"}
    GOOD -->|"yes"| EXPLORE
    GOOD -->|"no: zero-progress"| RET["Retire only this frontier cluster's cells<br/>blacklist viewpoint 1 m<br/>no radial dead zone"] --> EXPLORE
    EXEC -->|"aborted / timeout / invalid viewpoint"| FAIL["Blacklist viewpoint 1 m<br/>if invalid: retire its cluster cells"] --> EXPLORE

    EXPLORE -->|"no reachable frontier"| CLEAN["CLEANUP - one pass<br/>tiny clusters + leftover gain"]
    CLEAN -->|"cleanup goal chosen"| EXECC["EXECUTE_CLEANUP_GOAL"]
    EXECC -->|"arrived or failed"| CLEAN
    CLEAN -->|"no cleanup goal"| SAVE["SAVE<br/>occupancy map + cuVSLAM map<br/>trajectory + summary"]
    SAVE --> FIN["FINISHED"]

    EXEC -.->|"LOST"| PAUSE["PAUSE_RECOVERY<br/>cancel goal, stop, bounded recovery"]
    EXPLORE -.->|"LOST"| PAUSE
    CLEAN -.->|"LOST"| PAUSE
    PAUSE -->|"TRACKING returns"| EXPLORE
    PAUSE -->|"recovery window expires"| SAVE2["SAVE partial"] --> FAILSAFE["FAILED_SAFE"]
    EXPLORE -.->|"sim deadline 1800 s<br/>from any active state"| SAVE3["SAVE partial"] --> INC["INCOMPLETE"]

    NOTE["Stopping rule: no reachable, unretired<br/>interior frontier yields a safe goal<br/>after one cleanup pass"]
    CLEAN -.- NOTE
```

## 3. Localization: current failure and proposed fix

### 3.1 Current pipeline (B3 stop)

```mermaid
flowchart TD
    RGB["RGB-D frames at 30 Hz sim"] --> CV["cuVSLAM 17.0.1 RGB-D-only"]
    CV --> VO["Raw visual odometry<br/>smooth, but drifts ~4.77 m over 1900 s"]
    CV --> SL["Async visual SLAM pose<br/>sometimes accepts false loop closure"]
    SL --> JUMP["Map jump ~8-10 m<br/>warped map"]
    VO --> POSE["map -> odom = SLAM pose * inverse(VO pose)<br/>published to Nav2, mapper, mission"]
    JUMP --> POSE
    POSE --> BAD["Warped occupancy map<br/>low measured coverage<br/>large ATE"]
    BAD --> STOP["B3 STOP: 0/3 acceptance, no v0.1.0"]
```

### 3.2 Proposed single planar pose-graph smoother (awaiting approval)

```mermaid
flowchart TD
    RGB["RGB-D frames"] --> CV["cuVSLAM RGB-D-only"]
    CV --> VO["cuVSLAM raw visual odometry<br/>relative motion between nodes"]
    CV --> SL["cuVSLAM raw SLAM pose<br/>candidate observation only"]
    WHEEL["/navsimu/wheel_odom<br/>relative wheel motion"] --> PG["Planar pose graph smoother<br/>2D nodes (x, y, yaw), fixed origin<br/>cuVSLAM VO + wheel + gyro factors"]
    GYRO["/navsimu/imu gyro z<br/>relative yaw increment"] --> PG
    SL --> CHECK{"Consistent with current<br/>graph prediction?<br/>within 0.30 m, 0.10 rad"}
    CHECK -->|"no: e.g. false 10 m jump"| REJECT["Reject + log<br/>graph unchanged"]
    CHECK -->|"yes: small consistent correction"| PG
    PG --> SMOOTH["Optimized map pose<br/>propagate to current frame"]
    SMOOTH --> LIMIT["Rate-limit map -> odom correction<br/>max 0.15 m/s, 0.15 rad/s<br/>max pending 0.75 m / 5 s"]
    LIMIT --> PUB["Publish smooth map -> odom -> base_link<br/>only TF/localization owner remains the adapter"]
    LIMIT -->|"correction cannot be reconciled"| LOST["Mark localization LOST<br/>stop robot safely"]
```

Note: the existing 44 GiB diagnostic bag has no `/navsimu/wheel_odom`; one new long bag must be recorded with wheel odometry before the smoother's replay gate is final.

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

## 5. Current decision path

```mermaid
flowchart TD
    A["Attempt 20: 0/3<br/>coverage 64-82%, ATE 0.40-0.78 m"] --> B["Recovery A1-A4: cluster-only retirement,<br/>envelope, physical radius 0.31 m"]
    B --> C["Replay A/B + attempts 21/22<br/>B3 stop: 0/3, no tag"]
    C --> D{"Plan approved / in progress?<br/>docs/plan-localization-pose-graph.md"}
    D -->|"yes (Task 1 bag tooling started)"| E["Design amendment docs/rules<br/>record bag with wheel_odom"]
    E --> F["Implement + unit-test planar pose graph"]
    F --> G["Offline replay gates:<br/>ATE <= 0.25 m, no tracking cascade,<br/>no unphysical map jump"]
    G --> H["One live seed, then three sequential seeds"]
    H --> I["Tag v0.1.0 only if 3/3 pass"]
    D -->|"no"| J["Stay at documented B3 stop<br/>no further acceptance runs"]
```
