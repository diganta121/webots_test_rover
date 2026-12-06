# Runtime Flow

## Startup

```mermaid
flowchart TD
    Entry[main_real.py / main_sim.py / Webots] --> Config[load_config]
    Config --> Base[robot.yaml]
    Base --> Profile[hardware or webots profile]
    Profile --> Overrides[user_overrides.yaml]
    Overrides --> CLI[entry-point overrides]
    CLI --> World[inject_world]
    World --> Adapter[create adapter]
    Adapter --> App[construct App]
    App --> Core[construct AutonomyCore]
    Core --> Dashboard[start dashboard]
    Dashboard --> Tick[run control loop]
```

Stage, feature and flip changes rebuild the core while the adapter stays connected. Live sliders and setup edits mutate the current configuration and may refresh the world.

## One control tick

1. `App.tick()` calls `read_frame()` on the adapter.
2. `AutonomyCore.step(frame)` derives the timestamp and filters stale or invalid data.
3. The IMU batch is converted to heading and motion state.
4. Odometry source selection supplies translation and heading estimates.
5. The pose filter predicts and applies available measurements.
6. Vision results are submitted/polled and moved to present odometry time.
7. LiDAR is deskewed and used for mapping, matching, landmarks and loop closure.
8. Depth and YOLO observations update obstacles and learned map evidence.
9. The mission calls the navigator and obtains a `(v, w, mechanism)` request.
10. `SafetySupervisor.filter()` returns the final admissible command.
11. The adapter applies the command and publishes status.

## Mission

The mission owns the high-level plan.

- `tour`: visit tags or task points in sequence
- `cycle`: excavation, advance/retreat and dumping steps
- `GOTO`: begin navigation and wait for `ARRIVED`
- mechanism states: arm down, advance, arm up, retreat and dump
- fault states: mechanism errors, bad targets, no path and other unrecoverable conditions

Manual RC takeover stops or suspends the active mission while CH5 remains in manual mode.

## Navigator

The navigator decides the immediate behavior for the mission target:

- use a tag currently visible to the camera
- use a map/tag estimate while the tag is lost
- dead-reckon a recent target briefly
- approach and align to the tag stand-off point
- avoid obstacles with A* and recovery motion
- search for the target in one of the SEARCH, RETRACE or recovery states

The search node never pivots beyond the configured 720-degree spin limit at one spot. A turn at the cap becomes a wider arc.

## Approach

```mermaid
flowchart TD
    Target[Target usable] --> Distance{At tolerance?}
    Distance -->|yes| Align[Align heading]
    Align --> Arrived[ARRIVED]
    Distance -->|no| Avoid{Obstacle block?}
    Avoid -->|yes| Plan[A* or back-off]
    Avoid -->|no| Drive[Trapezoidal speed and steering]
    Plan --> Target
```

Approach uses stand-off distance, target bearing and measured yaw rate. Obstacle avoidance is used for blocked routes when the feature is enabled.

## Safety

The last filter checks:

- dashboard E-STOP
- CH5 manual mode
- dead motor or sensor links
- worker/watchdog hold state
- stale LiDAR or depth when that sensor is required
- tilt, clearance and obstacle constraints
- speed and steering slew limits

The filter returns zero or a bounded command. It does not require the navigator or mission to behave correctly.

## Multi-thread timing

Late measurements are not applied as current data. Pose-history compensation moves vision and slow-perception results to the control-loop time before they update the filter or maps.

On hardware, the camera, serial readers and vision worker run independently. In the simulator, Webots and tests, vision runs inline to keep results repeatable.

## Coordinate frames

- internal/core: x right, y up, yaw counter-clockwise, radians, metres
- robot: x forward, y left
- layout/display: x right, y down, headings in degrees
- camera pitch: positive down
- timestamps: `time.monotonic()` on hardware

Conversion between layout/display and internal coordinates belongs in `autonomy/world.py`, setup/UI boundaries and world-generation tools, not in perception or planning modules.

## Status and observability

The dashboard exposes mission state, navigator state, command chain, timing budgets, serial traffic, graphs, log events and run summaries. A run log contains the world snapshot, samples and events needed for replay and plotting.
