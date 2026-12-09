# CAC 2027: rules and build analysis

Written 2026-12-04. Source of the rules: [`CAC 2027 PS Updated.pdf`](CAC%202027%20PS%20Updated.pdf) (12 pages, "Caterpillar Autonomy Challenge", Shaastra 2026 branding; this file is a summary, the PDF is the authority). Text and the arena diagram were extracted from it; the cover page is decoration only.

Scope: what the event requires, what this repository actually builds, and where the two disagree. Everything about the code was checked against `caterpillar_autonomy/config/arena.yaml`, `config/robot.yaml`, `autonomy/mission.py` and the stack's own docs; nothing was run on a rover.

---

## 1. The task in one paragraph

Build a **berm** (a pile of sand) in a marked target area, then show autonomy while doing it. The rover starts in a 2 m start zone at a random position and orientation, crosses an obstacle field (rocks and craters, none of which may be touched or crossed), digs sand in the excavation zone on the far side, **carries** it back across the field to the construction zone and dumps it on the berm target. Scoring is berm volume per minute, divided by robot mass and by energy used, plus separate autonomy points.

## 2. Arena

![CAC 2027 arena](assets/cac2027_arena.png)

| Item | Value (PDF p.2 and diagram) |
|---|---|
| Arena | about 9 m x 5 m, about 30 cm of tilled dry sand |
| Start zone | 2 m wide, top-left; **no rocks or craters inside** |
| Obstacle zone | 5.5 m wide; at least 3 boulders (30-40 cm) and 3 craters (up to 40-50 cm wide) |
| Excavation zone | 1.5 m wide, right side; rocks may be moved and craters filled **here only** |
| Construction zone | 2 m x 1.5 m, bottom-left; berm target 1.25 m x 0.9 m |
| Berm midpoint | X = 1 m, Y = 4.25 m from the top-left corner of the start zone (approximate; exact values on the day) |
| Layout | strictly a reference; rock and crater positions change every run |

## 3. Robot limits

- Envelope 1.5 m x 0.75 m x 0.75 m at start; may extend up to 1.75 m extra in height after start. Mass at most **80 kg**, including any beacons (self-powered).
- **Banned:** GPS, compasses (analog or digital), rubber pneumatic tires, ultrasonic proximity sensors, hydraulics, touch sensors for obstacle sensing. An IMU is allowed but the compass feature must be off and the team must explain that to the judges.
- **E-STOP:** one unmodified COTS red button, at least 40 mm, that physically disconnects the batteries from all controllers (forklift type), needs a second deliberate action to reset. Only an onboard laptop on its own internal battery may stay powered.
- **Energy:** a COTS data logger (e.g. PZEM-051) wired between battery and kill switch, mounted high and visible; a laptop on board is measured with a hardware monitor program such as HWiNFO. Wrong wiring costs 30 points of the energy score.
- **Comms:** dual-band 802.11 router, assigned SSID, WPA2/3, 2.4 GHz at 20 MHz only, average link at most **4,000 Kbps**. No line-of-sight operation: only autonomous or NLOS telerobotic. No Wi-Fi is provided; teams bring their own router.

## 4. Operation rules that shape the software

- Run time: prelims 5 min setup + **10 min run** + 5 min removal; finale 7 + **15** + 5. One attempt only.
- The robot must move within **5 minutes** of the timer start or the run ends.
- Start position and facing are chosen by the judges just before the run (the "forward" arrow on the robot is only a reference for them).
- **Walls:** may not be used for mapping, navigation or collision avoidance ("there are no walls on the Moon"), touch sensors are banned, and the team must prove the sensors do not use the walls. Ramming a wall costs **50 points** twice; the third time the run is cancelled.
- **Sand:** must come from the excavation zone only; it must be **carried** (even a small lift), never bulldozed or dragged; the sand may not be altered; no anchoring.
- **Obstacles:** may not be moved in the obstacle zone and may not be pushed into the excavation zone; craters may not be filled.
- No obstacle-location data may be loaded into the autonomy program, and orientation data cannot be sent to the robot during an autonomous period.
- **Hands-free:** during an autonomy attempt nobody touches any control; the team must announce the start and end of each attempt to the Mission Control Judge. No announcement means zero points for that attempt.

## 5. Scoring

| Item | Points |
|---|---|
| Berm productivity, mass | berm volume in target zone / (run minutes x robot kg) |
| Berm productivity, energy | berm volume in target zone / (run minutes x Wh) |
| Arena camera use | no camera +120; 1st camera 120-60 (up to 60 s of viewing); 2nd camera 120-2x60 |
| Excavation automation | 75 |
| Dump automation | 50 |
| Travel automation | 250 (start zone to excavation zone and on to the construction zone, hands-free; -30 once for touching a rock or crossing a crater; -50 if attempted after crossing the obstacle zone by remote control) |
| Full autonomy | 450 for one hands-free cycle, **600** for two cycles in one hands-free run with berm points; -30 per rock touch or crater crossing in the obstacle zone, capped at -90 |

"Point and traverse" navigation is explicitly discouraged for travel automation: the rules name localization over the whole arena, object detection relative to the robot, and planning on location plus obstacles as the skills being tested.

## 6. Beacons and markers

Allowed only during the 10-minute setup and removed in the 5-minute takedown. **Only in the starting zone**, only on the wall/frame attached to the start zone (2 sides), tape or clamps or rods, no screws. At most **25 cm x 25 cm** each, within **60 cm of height**, one tag per marker, non-sharp and non-glare. Fiducials (AprilTag, ArUco) are allowed. Lasers must be Class I/II or under 5 mW with eye-safe documentation. Markers must be declared at inspection. No real-time human interpretation of markers.

---

## 7. What this repository builds

| Part | What it really is | State |
|---|---|---|
| `caterpillar_autonomy/` (~27,000 lines of Python/JS) | The only real rover software: one core (`autonomy/core.py`) with a navigator, mission, safety supervisor, SLAM, pose filters, tag/depth/YOLO vision, record and replay, and a web dashboard (standard-library `http.server`). Front ends: hardware, Webots, kinematic simulator. | Tested in simulation (about 320 tests, 3 failures and 2 errors on the last run, see `.CLAUDE/CLAUDE.md`). Not run on the real rover in its merged form. |
| `caterpillar_autonomy/firmware/` | ESP32 sketches: `motor_esp32` (the owner's protocol, do not change), `lidar_imu_esp32` (LiDAR + BNO055, magnetometer off), `mechanism_esp32` (arm + dump servo), plus test variants. | Only the motor sketch is proven. The other two were never compiled; mechanism servo angles are placeholders and it NACKs everything until `LIMITS_CONFIRMED = true`. |
| `rover-waypoints-code/` | Older click-waypoint driver with its own protocol. | Superseded. |
| `esp-ARM-dump-automation/` | Standalone PCA9685 + time-of-flight scoop/dump sketch (123 lines). | Experimental. |
| `webots-sim1..4`, `components/`, `simulations/` | Copies of the first Webots controller and a PythonRobotics-style library. | Not used by the stack. Do not edit. |
| Not in the repo | Branches `rules-2026` and `calib-lab` (friend's laptop only). See `BRANCHES.md`. | The friend's best code, including 2026 rule handling and arena-edge protection, is missing. |

Hardware as configured (friend's `CONTEXT.md`): Windows laptop on the rover, motor ESP32 on COM9, sensor ESP32 (Delta2C-PRO LiDAR + BNO055) on COM3, Intel RealSense D435i, FlySky RC for manual (CH5 above 1500 = manual). Dashboard on `127.0.0.1:8765`, no authentication. Mission cycle: `goto excavation -> excavate -> goto dump -> dump`, with a 1-DOF arm and a dump servo.

## 8. Fit against the rules (gap table)

Severity: **High** = would fail inspection or lose many points; **Med** = loses points or needs proof; **Low** = process.

| # | Finding | Evidence | Severity |
|---|---|---|---|
| 1 | **Markers break the marker rules.** Config has 40 cm tags centred at 0.45 m (top edge at 0.65 m), and two of three (ids 1 and 2) sit in the construction and excavation zones. Rules: at most 25 cm, below 60 cm, start zone only. | `config/arena.yaml` markers; `robot.yaml` `tag_size_m: 0.40` | High |
| 2 | **Walls are used as a sensor.** `lidar_walls: true` compares LiDAR ranges with the arena walls; SLAM sees walls too. Rules forbid walls for mapping or navigation and require proof. | `robot.yaml` line 90 | High |
| 3 | **Random start is not planned for.** Config has one fixed start pose (0.8, 0.8, 45 deg, sigma 0.15 m / 8 deg) and the filter starts from it. Judges choose position and facing at the last moment; recorded filter tests show it does not recover from a wrong start pose (0.8 m / 25 deg gave 0.4-1.3 m error at the end). | `arena.yaml` `start_pose`; `CLAUDE.md` open items | High |
| 4 | **Craters are invisible to the main sensor.** A 2D LiDAR does not see them, and each crossing costs 30 points. Depth and YOLO are the answer but depth was only checked on a desk, no crater weights exist and the pothole model was trained on road photos. | `arena.yaml` comment; `CONTEXT.md` section 5 | High |
| 5 | **Carry-not-drag is unproven.** The mission has `excavate` and `dump` steps but the mechanism is a 1-DOF arm with placeholder angles and uncompiled firmware. "Sand collection index" is described as an uncalibrated heuristic. | `firmware/mechanism_esp32`; `CLAUDE.md` | High |
| 6 | **Tag positions are placeholders** and refer to a 2026-style layout. With tags only in the start zone the rover cannot re-localize once it leaves, so the localization strategy for the far side (odometry, VO, IMU, SLAM) has to carry the whole trip. | `arena.yaml`; `CONTEXT.md` (2026 rules are on the missing branch) | High |
| 7 | **E-STOP, battery isolation, energy logger** are hardware and process requirements. The software e-stop (dashboard) does not satisfy the physical rule. | Nothing in this repo | Med (hardware) |
| 8 | **Link budget and telemetry path.** The dashboard serves on localhost with no authentication. If the laptop is on the rover, the operator at the Mission Control Center has no view of it; if it moves off the rover, the 4,000 Kbps average cap and the "no orientation data to the robot" rule apply. This is the gap the ROS GUI work addresses (see `ROS_GUI_PLAN.md`). | `app.py`, `dashboard.py` | Med |
| 9 | **Wall-ram penalty (-50 twice, then cancelled).** The friend's wall clearance and arena-edge protection exist only on `calib-lab`; stage 1 (camera only) is documented as not wall-safe. | `CONTEXT.md` | Med |
| 10 | **Running the full 10/15-minute run.** Only one attempt, 5-minute "must move" rule. Test suite takes about 20-25 minutes and has known flaky tests; nothing measures a full mission against the clock on hardware. | `CLAUDE.md` Testing | Med |
| 11 | **Magnetometer and IMU explanation.** Firmware has the magnetometer off (matches the rule); the explanation to judges is not written anywhere. | `CLAUDE.md` | Low |
| 12 | **Hands-free handling** is mostly a process (announce start/end). The software has an explicit Start; the rover does not move until Start is pressed. This fits, but nothing records the declarations. | `CLAUDE.md` Preflight gate 1 | Low |

What already fits: a skid-steer rover of the right size class, an IMU with the magnetometer off, no GPS or ultrasonic sensors, fiducial navigation, LiDAR plus camera plus depth fusion, a safety supervisor that overrides everything, a mission cycle with the same four steps the rules score, an arena zone layout that matches the PDF (2 + 5.5 + 1.5 m, berm at 1.0 / 4.25 m), and record/replay for tuning.

## 9. Priorities (proposal)

1. **Get the missing branches** (`rules-2026`, `calib-lab`) so the start-zone-only tags, wall clearance and arena-edge work are in the repo.
2. **Decide the localization story for the random start** and the far side of the arena, with markers limited to the start zone and walls not used as a sensor (gaps 1, 2, 3, 6).
3. **Make craters visible**: depth plus a crater detector, tested on sand (gap 4).
4. **Prove the carry mechanism** on the bench, then in sand (gap 5).
5. **Decide the control architecture** (laptop on the rover or a Jetson on the rover with a laptop in the operator's hand) against the 4,000 Kbps limit and the hands-free rules (gap 8). See `ROS_GUI_PLAN.md`.
6. Hardware compliance list: physical E-STOP, energy logger wiring, battery containers, arrows, marker declaration (gap 7).

## 10. Open questions for the owner

- Does the laptop ride on the rover in the plan, or stay at the MCC? (Rules allow both; the stack currently assumes on board.)
- Is the 2026 arena (acrylic walls, raised platform) still the practice setup, or has it changed for 2027?
- Which rover is used in 2027: the current skid-steer with the 1-DOF arm, or a new build?
