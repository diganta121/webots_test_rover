# Program flow and autonomy decisions

How the program starts, what runs on which thread, what happens in one control tick, and how the rover decides what
to do (mission -> navigator -> search -> safety). The diagrams are Mermaid: GitHub and VS Code (with a Mermaid
preview) draw them. Names in `code` are the real functions / states, so you can search for them.

Related: README.md (what and why), USAGE.md (how to use it), CLAUDE.md (working on the code).

---

## 1. Start-up

```mermaid
flowchart TD
    A["main_real.py / main_sim.py / Webots controller"] --> B["load_config()"]
    B --> B1["config/robot.yaml"]
    B1 --> B2["profile overlay: profiles.hardware / webots"]
    B2 --> B3["config/user_overrides.yaml (dashboard edits, per profile)"]
    B3 --> B4["command-line overrides (--stage, --lidar, ...)"]
    B4 --> B5["inject_world(): markers, start pose, tasks, arena -> internal frame"]
    B5 --> B6["features from the stage + features: + slam/depth/yolo/vo.enabled"]
    B6 --> C["adapter: HardwareIO.connect() / WebotsIO / SimIO"]
    C --> D["App(cfg, io)"]
    D --> D1["AutonomyCore (filter, SLAM, vision worker, navigator, mission, safety)"]
    D --> D2["memory: load data/ (map, obstacles, markers.json; bad files ignored)"]
    D --> D3["Dashboard HTTP server, SelfTest, AutoTuner, PatternRunner, RunLogger"]
    D1 --> E["App.run_forever(runtime.control_hz)"]
    D2 --> E
    D3 --> E
    E --> F["tick() every 20 ms (50 Hz), deadline scheduled"]
```

Changing the stage, a feature or a flip on the dashboard calls `App.rebuild()`: it saves memory, reloads the config
with the same overrides and builds a new core. The IO stays connected. Sliders and Setup edits change `cfg` in place.

---

## 2. Threads and rates (rover)

Every part runs at its own rate. Data carries the time it was **measured** (`time.monotonic()`), and late results are
moved to "now" with the odometry history (`core.hist`, `channels.PoseHistory`) before they are used.

```mermaid
flowchart LR
    subgraph T1["camera thread (Webcam), 30 fps"]
        CAM["grab -> retrieve<br/>stamp = grab time - camera.latency_s"]
    end
    subgraph T2["serial reader threads"]
        SB["sensor board: LiDAR points + BNO055 lines<br/>~3000 lines/s, every IMU sample queued"]
        MB["motor ESP32: HELLO / ack / ENC"]
    end
    subgraph T3["vision worker thread, as fast as it can"]
        VW["AprilTag (ROI first, 4 threads)<br/>GroundVO + VisualGyro"]
    end
    subgraph T4["control loop, 50 Hz"]
        TICK["App.tick(): read_frame -> core.step -> apply"]
    end
    subgraph T5["motor sender, 20 Hz"]
        TX["DRIVE,seq,l,r (protocol unchanged)"]
    end
    CAM -- "newest frame" --> TICK
    SB -- "scan + IMU batch" --> TICK
    MB -- "link_ok, encoders" --> TICK
    TICK -- "Mailbox (newest frame wins, never queues)" --> VW
    VW -- "result + capture time" --> TICK
    TICK -- "DriveCommand" --> TX
```

In the simulator, Webots and the tests, the vision worker runs **inline** (same thread), so runs are repeatable.

---

## 3. One control tick (`App.tick` -> `AutonomyCore.step`)

```mermaid
flowchart TD
    R["io.read_frame(): SensorFrame<br/>image + image_t, imu_batch, wheels, lidar, depth, mech, manual, link_ok"] --> S["core.step(frame)<br/>(any exception: fault the mission, drive zero)"]
    S --> I["IMU: ImuHeading + ImuMotion over the whole batch<br/>attitude, yaw, velocity, slip / stall / tilt"]
    I --> O["odometry choice (_odometry)<br/>distance: encoders > IMU velocity > command model<br/>heading: IMU > camera gyro (only while pivoting) > command model"]
    O --> P["PoseUKF predict + IMU yaw update"]
    P --> V["vision: submit frame to worker, poll finished result"]
    V --> V2["move result from capture time to now (PoseHistory)"]
    V2 --> V3["tag fix -> filter update, IMU re-zero (close tags), SLAM priors<br/>MarkerMemory.observe, CoverageMap.mark"]
    V3 --> L["LiDAR: deskew, latency compensation<br/>landmarks, scan match -> filter, keyframes, loop closure<br/>map update only with a good pose and slow turning"]
    L --> DY["depth + YOLO -> ObstacleMap -> grid.blind"]
    DY --> M["Mission.step -> Navigator.step -> (v, w, mech action)"]
    M --> SF["SafetySupervisor.filter (always last)"]
    SF --> AP["io.apply(cmd): mixer -> PWM -> motor ESP32"]
    AP --> T["status / telemetry -> dashboard graphs, run log"]
```

---

## 4. Mission (`mission.py`)

Two plans. **tour** visits each tag in `mission.tour` (the default when the mechanism is off). **cycle** repeats
excavation tag -> dig -> dump tag -> dump, `cycles_total` times (the default at stage 6). The mechanism steps are
skipped when the mechanism feature is off.

```mermaid
stateDiagram-v2
    [*] --> STOPPED
    STOPPED --> GOTO: Start (step 1 of the plan)
    GOTO --> PAUSE: navigator ARRIVED (tour)
    GOTO --> SETTLE: navigator ARRIVED (cycle)
    GOTO --> FAULT: NOT_FOUND / NO_PATH / bad task point
    PAUSE --> GOTO: next tag after tour_pause_s
    SETTLE --> EXC_ARM_DOWN: next step is excavate
    SETTLE --> DUMP: next step is dump
    SETTLE --> GOTO: next step is goto
    EXC_ARM_DOWN --> EXC_ADVANCE: arm DONE
    EXC_ADVANCE --> EXC_ARM_UP: advanced advance_m (or time-out)
    EXC_ARM_UP --> EXC_RETREAT: arm DONE, retreat on
    EXC_ARM_UP --> SETTLE: arm DONE, retreat off
    EXC_RETREAT --> SETTLE: back the same distance
    DUMP --> SETTLE: dump DONE
    SETTLE --> DONE: plan finished (tour_loop restarts a tour)
    EXC_ARM_DOWN --> FAULT: mechanism error / time-out
    DUMP --> FAULT: mechanism error / time-out
    FAULT --> GOTO: Retry
    DONE --> GOTO: Start again
    state "any state" as ANY
    ANY --> MANUAL: CH5 > 1500 while running
    MANUAL --> RECOVER_ARM: CH5 back to auto, mechanism on
    MANUAL --> GOTO: CH5 back to auto, mechanism off (current step restarts)
    RECOVER_ARM --> GOTO: ARM_UP done (current step restarts)
```

`GOTO` hands the target (a tag id or a task point `p:name`) to the navigator with `Navigator.begin()` and waits for
`ARRIVED`. A task point needs the pose filter (stage 4+).

---

## 5. Navigator: what to do this tick (`Navigator.step`)

```mermaid
flowchart TD
    A["Navigator.step(ctx)"] --> G["SpinGuard.update: count rotation on this spot"]
    G --> F{"ARRIVED / NOT_FOUND / NO_PATH?"}
    F -- yes --> Z["(0, 0)"]
    F -- no --> K{"target kind"}
    K -- "task point + trusted pose" --> TP["target = point"]
    K -- "task point, no pose" --> LOST["target invalid: look for ANY tag"]
    K -- "tag in view" --> TV["target from vision (smoothed normal)"]
    K -- "tag not in view, pose + map ok" --> TM["target from map"]
    K -- "nothing new" --> TD["dead-reckon the last target"]
    TP --> U
    TV --> U
    TM --> U
    TD --> U
    LOST --> U
    U{"target usable?<br/>map / point, or held < hold_s,<br/>or blind: age < max_blind_s and seen < max_blind_dist_m"}
    U -- yes --> AP["_approach (section 6)"]
    U -- no --> SE["_search (section 7)"]
    AP --> CAP
    SE --> CAP
    CAP{"over search.spin_cap_deg (720) here<br/>and the command is a pivot?"}
    CAP -- yes --> ARC["replace by an arc: v >= 0.05 m/s,<br/>radius >= arc_min_radius_m (0.5)"]
    CAP -- no --> OUT["(v, w) to the mission"]
    ARC --> OUT
```

---

## 6. Approach (`Navigator._approach`)

```mermaid
flowchart TD
    A["_approach: distance d, bearing beta to the stand-off point"] --> B{"stage 5 avoidance on and<br/>path to the stand-off blocked > avoid_trigger_s?"}
    B -- "yes, A* finds a path" --> AV["AVOID: follow the A* path, replan every 1 s,<br/>grow obstacles if stuck, back off if blocked"]
    B -- "yes, no path, nose blocked > 1.5 s" --> BO["AVOID with back-off 0.25 m, then replan"]
    B -- "no path for avoid_timeout_s" --> NP["NO_PATH (mission faults, Retry possible)"]
    B -- no --> C{"d < tolerance?"}
    AV -- "path done" --> C
    C -- yes --> AL["ALIGN: turn on the spot to face the tag squarely"]
    AL -- "heading error < htol" --> AR["ARRIVED"]
    C -- no --> D{"abs(beta) > turn_only_deg?<br/>(exit at turn_exit_frac: hysteresis)"}
    D -- yes --> PV["pivot toward the stand-off (search turn PWM on the rover)"]
    D -- no --> DR["drive: trapezoid speed (v_max, brake curve)<br/>x cos(beta)^2, PID steering with D on the measured yaw rate,<br/>keep the tag in the camera view"]
    PV --> M["mode = VISUAL (tag in view) / MAP (map, point) / BLIND (dead reckoning)"]
    DR --> M
```

---

## 7. Search and recovery (`Navigator._search`, `_recover`, `_plan_spot`)

The rover lost the target or never saw it. Pivoting digs a skid-steer into sand, so it never turns more than **720
degrees on one spot** (`SpinGuard`); the count resets only after `spot_reset_m` (0.8 m) of commanded driving.

```mermaid
flowchart TD
    N["_new_search"] --> Q1{"tag seen on this leg<br/>and breadcrumbs exist?"}
    Q1 -- yes --> RT["RETRACE: drive back along own path<br/>to where it was last seen"]
    Q1 -- no --> Q2{"hint: pose + remembered tag<br/>(markers.json) or layout?"}
    Q2 -- yes --> AIM["SEARCH_AIM: turn so the expected bearing<br/>is swept first"]
    Q2 -- no --> SW0["sweep toward the side it was last seen"]
    RT -- "done / blocked" --> DW
    AIM --> DW["SEARCH_DWELL: hold still look_s (camera settles)"]
    SW0 --> DW
    DW --> SW["SEARCH_SWEEP: one direction, never faster than<br/>min_frames_in_view camera frames per tag pass"]
    SW -- "tag seen" --> FOUND["found: back to the approach"]
    SW -- "max_sweep_deg turned, or 720 deg cap" --> REC["_recover: remember this spot"]
    REC --> MAX{"more than max_recoveries?"}
    MAX -- yes --> NF["NOT_FOUND (mission faults, Retry possible)"]
    MAX -- no --> PS["_plan_spot: next spot, at least 0.8 m from all earlier spots"]
    PS --> P1{"1. tag remembered<br/>(confirmed in markers.json)?"}
    P1 -- "yes (first time)" --> VP["vantage point: free spot 1.2-2.8 m in front of the tag,<br/>facing it; good past viewpoints count extra"]
    P1 -- no --> P2{"2. open space not tried yet?"}
    VP -- "none free" --> P2
    P2 -- yes --> OS["open space: 0.8-2.5 m away, most room<br/>(away from walls, rocks and the dug-up sand)"]
    P2 -- no --> P3["3. explore: spot showing the most floor the camera<br/>has not seen (CoverageMap), bonus near the expected tag"]
    OS -- "none free" --> P3
    VP --> GS["GOTO_SPOT: A* path (or straight line), spot_speed_mps"]
    OS --> GS
    P3 -- "found" --> GS
    P3 -- "nothing new left" --> OLD["old fallback: turn toward the expected stand-off<br/>(or zig-zag outward) and move recover_step_m"]
    GS -- "arrived / blocked / time-out" --> N
    OLD --> DW
```

Marker memory (`marker_memory.py`) learns real tag positions from sightings made with a good pose (std < 0.3 m) and
confirms a tag after 3 consistent sightings. It feeds **only** the search above, never the pose filter.

---

## 8. Safety (`SafetySupervisor.filter`, always the last step before the motors)

```mermaid
flowchart TD
    A["command from the mission"] --> E{"e-stop?"}
    E -- yes --> Z["zero"]
    E -- no --> M{"manual (CH5 > 1500)?"}
    M -- yes --> Z
    M -- no --> L{"motor link lost?"}
    L -- yes --> Z
    L -- no --> H{"hold (tilt stop, fault)?"}
    H -- yes --> Z
    H -- no --> S{"LiDAR required and scan older than max_scan_age_s?"}
    S -- yes --> Z
    S -- no --> C{"obstacle in the corridor<br/>(LiDAR / depth / YOLO points)?"}
    C -- "very close" --> ST["v = 0, 'obstacle ahead / behind'"]
    C -- "near" --> SL["slow down to stop in the free distance"]
    C -- "turning, no room for the body" --> NW["no turn"]
    C -- clear --> RA
    ST --> RA["slew limits: accel / decel ramps (trapezoid)"]
    SL --> RA
    NW --> RA
    RA --> P["pivot PWM override only for pure turns"]
    P --> OUT["io.apply -> mixer -> DRIVE,seq,l,r"]
```

The self-test and tuner raw-PWM mode skips the mixer but not the e-stop: the dashboard e-stop cancels it.

---

## 8b. v5: command chain, watchdog, guards

```mermaid
flowchart LR
    NAV["Navigator / Mission<br/>want v, w, mode"] --> SAF["SafetySupervisor.filter<br/>limits (clearance, tilt, stale LiDAR, estop, manual, watchdog hold)"]
    SAF --> RAMP["trapezoid ramps (accel / decel)"]
    RAMP --> MIX["mixer.mix: PWM L/R<br/>swap / invert / trim / pivot override"]
    MIX --> WR["MotorEsp32 wheel ramps"] --> LINE["DRIVE,seq,l,r (20 / 50 Hz)"]
    CH["status.chain (dashboard)"] -.records.-> NAV
    CH -.-> SAF
    CH -.-> RAMP
    CH -.-> MIX
    CH -.-> LINE
    WD["Watchdog: heartbeats<br/>motor sender, sensor reader, IMU, LiDAR, camera, vision worker"] -->|critical silent > 1 s| SAF
    WD -->|critical silent| MIS["Mission FAULT with the worker name"]
    WD -->|camera / vision silent| NOTAG["tags treated as missing"]
    TG["turnguard: wrong sign > 10 deg / cap |goal|+45 / stop lead"] --> NAV
```

Closed-loop turns (search AIM / SWEEP / TURN / MOVE_TURN, approach pivots, ALIGN) go through the guards: a wrong sign or a runaway rotation ends in `TURN_FAULT` (the mission faults with the reason), a pivot that does not rotate for `search.pivot_stall_s` uses up the spot's 720-degree budget, `search.max_time_s` ends a long search in `NOT_FOUND`. `search.recovery_order` decides which recovery option `_plan_spot` tries first.

Mission steps (v5): `goto`, `excavate`, `dump`, `pause`, `goto_waypoint` (`w:name`), `follow_route` (`r:name`); a plan in `mission.plan` replaces the generated tour / cycle plan. A route drives its waypoints as point targets (`Navigator.begin(point=..., point_tol, pass_through)`); a pass-through waypoint hands over to the next one without stopping.

## 9. Where the pose comes from

(The filter drawn as "UKF" is the default `ekf.kind`; the EKF, a particle filter, shadow / fuse / chain modes and the tag calibration are in section 11b.)

```mermaid
flowchart LR
    ENC["wheel encoders (when ENC lines arrive)"] --> ODO
    IMUV["IMU velocity"] --> ODO
    CMD["command model (v_gain, w_gain, lag)"] --> ODO
    IMUY["IMU yaw (no magnetometer)"] --> HEAD
    VG["camera gyro (only while pivoting)"] --> HEAD
    CMD --> HEAD
    ODO["distance: best healthy source"] --> UKF["PoseUKF predict"]
    HEAD["heading: best healthy source"] --> UKF
    TAG["AprilTag fix (moved to now)"] --> UPD["UKF update"]
    SCAN["LiDAR scan match / landmarks"] --> UPD
    UKF --> UPD
    UPD --> POSE["pose + std -> navigator, map, marker memory"]
```

Yaw uncertainty grows with time since the last tag, because there is no magnetometer (the rulebook forbids it).
A close tag (< 3 m) also re-zeroes the IMU heading offset.

## 10. Navigator states, as the Behaviour tab draws them (`fsm_spec.py`) and the timeline

The navigator is in exactly one node (`Navigator.node()`); every change is recorded with its reason in `core.timeline` and replayed on the Behaviour tab.
`any` = from every state (a new target: `begin()`), `found` = from every search state when the target is usable again.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> START: begin(target)
    START --> VISUAL: tag in the frame
    START --> MAP: map / task point
    START --> SEARCH_AIM: no target, hint
    START --> SEARCH_SWEEP: no target, no hint
    VISUAL --> MAP: not seen for hold_s, pose trusted
    VISUAL --> BLIND: not seen for hold_s
    BLIND --> VISUAL: seen again
    MAP --> VISUAL: seen
    VISUAL --> ALIGN: d < arrival_tol_m
    ALIGN --> ARRIVED: heading error < heading_tol_deg
    VISUAL --> AVOID: blocked avoid_trigger_s
    AVOID --> VISUAL: path done
    BLIND --> RETRACE: lost for good, seen on this leg
    BLIND --> SEARCH_AIM: lost for good, hint
    BLIND --> SEARCH_SWEEP: lost for good, no hint
    RETRACE --> SEARCH_DWELL: breadcrumbs done / blocked
    SEARCH_AIM --> SEARCH_DWELL: facing the bearing
    SEARCH_DWELL --> SEARCH_SWEEP: look_s over
    SEARCH_DWELL --> SEARCH_TURN: stepped mode
    SEARCH_TURN --> SEARCH_DWELL: step done
    SEARCH_SWEEP --> GOTO_SPOT: max_sweep_deg / spin_cap_deg, a spot exists
    SEARCH_SWEEP --> MOVE_TURN: same, no spot (step_move)
    MOVE_TURN --> RECOVER_MOVE: turned
    RECOVER_MOVE --> SEARCH_DWELL: moved
    GOTO_SPOT --> SEARCH_AIM: arrived: a fresh look-around (SWEEP / TURN without a hint)
    SEARCH_SWEEP --> NOT_FOUND: max_recoveries / max_time_s
    SEARCH_SWEEP --> VISUAL: found
    VISUAL --> TURN_FAULT: turn guard (wrong sign / too far)
```

Differences from older drawings of this: after `GOTO_SPOT` the search starts a new look-around (`_new_search`: AIM when a hint exists, else SWEEP / TURN), not a plain DWELL; `MOVE_TURN` (turn before a step recovery) and `RECOVER_MOVE` (the step itself) are separate states from `GOTO_SPOT` (driving to a planned spot); `NO_PATH` is drawn but not reachable today (see CLAUDE.md, open items).

Mission states (`Mission.state`): `STOPPED -> GOTO | PAUSE | EXC_ARM_DOWN | DUMP` (kind of the first step, through `_enter_step`), `GOTO -> PAUSE | SETTLE` (navigator ARRIVED), `EXC_ARM_DOWN -> EXC_ADVANCE -> EXC_ARM_UP -> EXC_RETREAT | SETTLE`, `DUMP -> SETTLE`, `PAUSE | SETTLE -> next step`, any running state `-> MANUAL` (CH5) `-> RECOVER_ARM -> the same step`, any state `-> FAULT | STOPPED`, last step `-> DONE`.

## 11. A11 - A13: vision models, zone readout, filter bank, potential-field map

### 11a. Vision: tags, YOLO models, zone

```mermaid
flowchart LR
    CAM["camera thread (30 fps)"] --> VW["vision worker thread"]
    VW -->|"vision.pass_mode: fallback"| ONE["one tuned pass, extra passes only on a miss"]
    VW -->|"vision.pass_mode: all"| POOL["thread pool: gray / clahe / sharpen / morph / gamma"]
    POOL --> MERGE["merge by tag id: best margin, lowest error; passes agreeing = confidence"]
    ONE --> TAGS["TagObs (moved to now with PoseHistory)"]
    MERGE --> TAGS
    CAM --> YS["YoloManager.submit: rate check + hand-over (never waits)"]
    YS --> R1["thread: rocks / craters (your weights)"]
    YS --> R2["thread: pothole -> crater"]
    YS --> R3["thread: COCO objects"]
    R1 --> POLL["core._yolo_poll: result of capture time t, moved to now"]
    R2 --> POLL
    R3 --> POLL
    POLL --> OBS["ObstacleMap (people expire)"]
    POLL --> SAF["safety corridor, one source per model"]
    POLL --> SEEN["labels: camera view + narrative"]
    TAGS --> PC["PoseCheck: tag where the pose says? expected tags seen?"]
    LID["LiDAR scan"] --> PC
    POSE["pose + std"] --> ZM["ZoneMap: zone + confidence"]
    PC --> NARR["narrative: Position ... ; Pose doubtful ... ; Camera sees ..."]
    ZM --> NARR
```

Missing `ultralytics` / `torch` / weights: that model reports why (Vision tab table, Connections problems) and is skipped; nothing else changes.
The camera view with boxes and labels is drawn by the HTTP threads at most `dashboard.overlay_hz` times a second, never in the vision or control path.

### 11b. Pose filters (`ekf.mode`)

```mermaid
flowchart TB
    IN["predict (odometry) / IMU yaw / tag fix / scan match / landmark / loop closure"] --> BANK["FilterBank (core.ekf): the same call goes to every member"]
    BANK --> U["UKF"]
    BANK --> E["EKF"]
    BANK --> P["particle filter (300)"]
    U --> OUT{"ekf.mode"}
    E --> OUT
    P --> OUT
    OUT -->|single| S1["only ekf.kind runs: the plain filter object, no bank"]
    OUT -->|shadow| S2["ekf.kind drives, the others are compared"]
    OUT -->|fuse| S3["covariance intersection of the members"]
    OUT -->|chain| S4["first healthy member of ekf.chain drives; a lost one hands over and is re-seeded from the new head"]
    BANK --> CAL["FilterCalibrator: every tag fix vs each member BEFORE the update: error, NIS -> verdict + suggested noise_scale"]
    S1 --> EST["pose + std -> navigator, map, marker memory"]
    S2 --> EST
    S3 --> EST
    S4 --> EST
```

LOST (chain) = the member's tag gate rejected the last `chain_lost_rejects` (2) close-range fixes in a row, or its position std is above `chain_lost_std_m`. The particle filter accepts a fix when ANY particle supports it and injects a cluster around a rejected close-range fix, so it recovers from a wrong start pose in two consistent fixes (the Kalman re-initialisation rule needs three).

### 11c. Planning on the potential field (`lidar.map_mode: potential`)

```mermaid
flowchart LR
    SC["LiDAR scan + SLAM pose"] --> OG["occupancy evidence (log-odds + prior walls / rocks / poles + craters): SLAM and memory use this"]
    OG --> DT["distance transform rho (m)"]
    DT --> LETH["lethal mask: rho <= body radius + margin (the old inflation): forbidden"]
    DT --> REP["U_rep = 0.5 eta (1/c - 1/rho0)^2 outside it"]
    REP --> COST["A* step cost 1 + cost_gain * U_rep / U_rep(rho_min)"]
    LETH --> ASTAR["A*: global route, lethal cells blocked"]
    COST --> ASTAR
    ASTAR --> PRUNE["line-of-sight pruning that never drags the path back into costly cells"]
    PRUNE --> PF["PathFollower: pure pursuit + repulsive steering (away vector x U_rep, capped)"]
    REP --> IMG["dashboard map: heat map of the field + the planned path"]
    LETH --> SAFE["safety supervisor still reads the LiDAR corridor directly"]
```

`lidar.map_mode: binary` restores the old dilated binary mask (same code path, same cells blocked).
