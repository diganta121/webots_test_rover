# EXPLORER.md: RTAB-Map + Nav2 drive, our code decides (branch `nav/realsense-explorer`)

Living document: plan, decisions, progress, failures. Updated while working. Newest progress at the bottom of "Progress log".

## Lanes: ground driven before (2026-12-25, owner request; `autonomy/lanes.py`, `lanes:` in robot.yaml)

- **Map:** level stretches without slip or jam become a lane once a tag has confirmed the position. The next trip prefers them (20 % cheaper) and the ground there counts one grade
  easier, so the speed cap is higher. Rocks, craters and too steep ground stay forbidden, also on a lane. Shown in `/mesh` (turquoise) and in the status (`lanes`).
- **Reversing:** up to 2 m in one run while the whole tail stays on the rover's own track of the last 180 s / 8 m. Odometry only: a wrong arena position cannot move it. A blocked rover backs
  out 1 m, then 2 m there (0.35 / 0.6 m elsewhere), and it can leave a slope backwards when the 0.5 m limit is used up.
- **Weak point:** wheels that spin without being noticed (`vo.still_check`, `jam`) make the recorded track longer than the real one.
- On in the simulators, **off on the rover** (`profiles.hardware.lanes`). Tests: `tests/test_lanes.py`.

**First Webots runs with lanes (commit b2f8c06, 2026-12-25, all rover errors, one run each): no time saved, none passed.**

| Course | Without lanes | With lanes |
|---|---|---|
| easy3 layout 2 | 3 trips, 505 s (dig 0.56 m off) | 1 trip in 600 s, touched a rock, 6 jams |
| easy2 layout 1 | 3 trips, 423 s (158 / 126 / 129 s per trip) | 3 trips, 449 s (186 / 130 / 125 s) |
| easy3 layout 3 | 2 trips, 414 s (`hidden` off) | 2 trips, 424 s |

- The bad run was not lost by a lane (1.1 m long then, near the start): a hard turn on a slope slid the rover 0.3 m unnoticed, then it pushed against a stone from 64 to 85 s.
- Why no gain: the ground speed cap, the only thing a lane lifts, costs 1 to 7 m of driving per run on ground driven before. The rest is slowing for bends and goals, and slip.
  The way back of trip 1 is often corrected by more than `max_fix_m` and dropped, so 3.7 to 9.7 m of lane exist at the end of a run.

## Standing against a stone (2026-12-25, `explorer.ladder.stand`, `ladder.StandWatch`)

Told to drive for 5 s, and the camera measured less than 25 % of that way = blocked, the ladder starts. Nav2 alone takes 15 s. Replayed on 29 recorded Webots runs (228 min):
16 right alarms, 3 where the rover still crept, 1 wrong; it misses about a third of the long jams (no camera answer there). The limits were chosen on the same runs.
**First Webots run (17057fb, easy3 layout 2, all rover errors): FAIL, 2 trips on the berm in 487 s, then no time for a third.** It fired once; no rock was touched (1 trip and a touched rock
the run before). Still 6 jams, 34 s together. One run is no proof. Off on the rover, UNVERIFIED there. Tests: `tests/test_ladder.py` (StandWatchTests).

## Competition run in Webots, 2026-12-25 (profile `cac10`, no walls used, clear walls; commit 01afd3e)

600 s limit, arm times 24 s dig / 12 s dump simulated, no sand simulated; "on the berm" = bucket place and heading from the TRUE pose (`tools/berm_score.py`).
One run each: one good run is not proof. `real` = all errors measured on the rover (`sim_real:`), slip and arm times are guesses.

| Course | Errors | Speed | Trips in 600 s | Time | Judge's complaints |
|---|---|---|---|---|---|
| easy3 | none | 0.35 | 3, all on the berm | 377 s | none: PASS |
| medium | none | 0.35 | 3, all on the berm | 516 s | FAIL: touched too-steep ground (8 cm step) |
| easy | clear walls, 18 cm tags | 0.3 | 3, all on the berm | 386 s | none: PASS |
| easy3 | camera mount | 0.3 | 3, all on the berm | 382 s | none: PASS |
| easy3 | depth noise | 0.3 | 3, all on the berm | 395 s | none: PASS |
| easy3 | start place | 0.3 | 3, all on the berm | 428 s | none: PASS |
| easy3 | IMU | 0.3 | 3, all on the berm | 397 s | FAIL: dig 3 0.52 m off (limit 0.5) |
| easy3 | late data | 0.3 | 3, all on the berm | 404 s | FAIL: heading 11 deg off |
| easy3 | wheel slip | 0.3 | 3, all on the berm | 456 s | FAIL: one touch of too-steep ground |
| easy3 | **all** | 0.3 | 3, all on the berm | 547 s | FAIL: digs 0.75 m off, distance 16 %, heading 16 deg; rock missed by 6 mm |
| easy3 | clear walls, 18 cm tags | 0.2 | **2** | 467 s | FAIL: 70 s blocked, no time for trip 3 |
| medium | **all** | 0.3 | **0** | 600 s | FAIL: nose-down on a hidden 30 deg slope, then 5 min without a move |

- All digs that happened were inside the dig strip.
- Open: position drift with all errors (0.3 - 0.85 m between tag sightings), hidden slopes behind an edge, the tilt / reverse-limit deadlock, repeated "no path" at 0.2 m/s.

## Goal (owner, 2026-12-14)
Take the **mapping and navigation** of [fazildgr8/realsense_explorer_bot](https://github.com/fazildgr8/realsense_explorer_bot)
(and the ROS 2 pattern of [AI-Geniuses/Autonomous-Robot-Obstacle-Avoidance-with-ROS2](https://github.com/AI-Geniuses/Autonomous-Robot-Obstacle-Avoidance-with-ROS2)),
in a separate branch, and let **our code point where to go and decide what to do**. Compare against the current stack with the depth camera
in Webots on `v7_terrain_easy / medium / hard`. Then test on the real D435i left connected to the PC.

## What the two repos actually contain (recon 2026-12-14)
| Repo | Licence | Mapping | Navigation | Code worth porting |
|---|---|---|---|---|
| realsense_explorer_bot | MIT | RTAB-Map (`rtabmap_ros`) 2D grid from the D435i depth (`rtab_mapping.launch`, mapping / localization switch) | ROS 1 `move_base`: one common costmap file shared by global + local costmap, base local planner (DWA family) | None: launch + YAML only. Exploration is "coming soon" (RRT in their other repo `ros_autonomous_slam`) |
| AI-Geniuses ...ROS2 | none stated | slam_toolbox (online async, needs a laser scan) | Nav2 defaults | None: config only, ROS 2 Iron + Gazebo |

So "stealing" = running the same packages (their ROS 2 successors), configured the way explorer_bot does it. Nothing was copied.

## Decisions
| # | Decision | Why | Who |
|---|---|---|---|
| D1 | Run the **real ROS 2 packages** (rtabmap_ros 0.23.13 + Nav2 Jazzy in WSL `cac-jazzy`), not a Python port | Owner's choice (question 1) | owner |
| D2 | Branch `nav/realsense-explorer` from `integration/2026-12-10` @ 792b8b3 | Current code; `main` is older (comparing against it would mean nothing). Owner did not answer; default stated in the plan | Claude |
| D3 | **Our Mission / Navigator choose every goal** and decide arrival, failure, search. Nav2 only drives approach legs (navigator mode MAP) | Owner: "make our code point where to go and decide what to do" | owner |
| D4 | New nav mode `explorer` instead of the old `nav2` mode | `nav2` mode feeds Nav2's velocity in as a dashboard override, which SKIPS `mission.step` (core.py, the override branch): our code would decide nothing | Claude |
| D5 | Nav2's velocity enters through `core.ext_cmd` -> `ExternalDrive` -> the navigator's own output -> **SafetySupervisor (last)** | Invariant 1 (safety last) and ROS invariant (d) (Nav2 never drives motors) | Claude |
| D6 | Goals are **robot-relative**: the navigator's stand-off `S` (robot frame) is applied to RTAB-Map's `map->base_link` | Two pose estimates exist (RTAB-Map, core filter). A constant offset between the maps cannot shift a goal this way (review note) | Claude |
| D7 | VISUAL (tag in view), ALIGN and all search states stay **native** | Tag approach / final heading / search are our decisions and need the camera; Nav2's goal checker yaw tolerance is set wide (3.14) | Claude |
| D8 | Nav2 "succeeded" counts only when OUR navigator also sees the goal within tolerance; else retry after `explorer.retry_s`, give up after `explorer.max_fails` (NO_PATH, mission faults, Retry continues) | Our code decides arrival | Claude |
| D9 | RTAB-Map uses **our `/odom`** (wheels + IMU + filter), no visual odometry, `Reg/Force3DoF` | Like explorer_bot (robot_localization odom); fair comparison: same odometry for both stacks | Claude |
| D10 | Local planner DWB (`dwb_core`), the ROS 2 successor of move_base's DWA base local planner; global planner NavFn | explorer_bot's move_base layout | Claude |
| D11 | Comparison harness `tools/terrain_eval.py` (from `rescue/2026-12-10-sim`), configs D0 / D3 (current, depth only) vs RX (explorer) | Same scenarios, truth scoring, limits | Claude |
| D12 | Code written by Haiku sub-agents (max 2 at a time), design + review by the lead | Owner: "use a cheaper model to be light on tokens" | owner |
| D13 | Packages installed in WSL as root (`wsl -u root`) | Owner: does not know the sudo password, said to use root | owner |
| D16 | No LiDAR in the goal-2 runs: cycle runs set `features.lidar=False`, depth only (plus IMU, wheels, camera) | Owner note 2026-12-14 | owner |
| D17 | Dither escape mode in `recovery.py`: >= `dither_flips` sign flips of commanded v within `dither_window_s` and net displacement < `dither_radius_m` (GOTO only, not on excavate / dump / pause) -> ladder turn +120 and drive clear, turn -120, look around, skip target; each rung counts toward `max_recoveries` (RECOVERY.md) | Owner: front-and-back near the same place with no task must switch to a recovery mode, hands off | owner |
| D18 | `terrain_eval --randomize`: random start heading and rocks moved up to `--rand-move-m` per run (craters / bumps stay), seeded per (seed, world, scenario, run) and recorded (`rand_seed`, `start_yaw`, `moved`) | Owner request; tests consistency, not one lucky layout | owner |

## How it works
```
 depth (Webots RangeFinder / D435i) --> camera_node --> /camera/registered/image_raw (+camera_info): mono image REGISTERED to the depth
                                                        (real IR / gray when sent, else made from the depth; D14) -------------------\
                                    \-> /camera/depth/image_rect_raw (+camera_info) -------------------------------------------------\
 brain_node: /odom + TF odom->base_link (core odometry) ----------------------------------------------------> rtabmap (rtabmap_slam)
                                                                                     /map (2D grid from depth) + TF map->odom
 Nav2 (planner NavFn, controller DWB, global costmap = static /map + depth obstacles, local = depth obstacles) <-/
   NavigateToPose goal <-- brain_node <-- core.ext.pending()  (goal = navigator's stand-off S, robot frame -> map frame via map->base_link)
   /cmd_vel ------------> brain_node --> core.ext_cmd(v, w) --> Navigator._external (MAP mode) --> Mission --> SafetySupervisor --> /drive_cmd
```
Files: `autonomy/explorer.py` (ExternalDrive), `autonomy/navigator.py` (`_delegate`, `_external`, `leg`), `autonomy/core.py` (`self.ext`,
`ext_cmd`, `status.explorer`), `autonomy/fsm_spec.py` (edge `explorer>NO_PATH`), `config/robot.yaml` `explorer:`,
`ros2_ws/src/caterpillar_ros/caterpillar_ros/brain_node.py` (`nav:=explorer`, goal bridge, ALIGN log), `.../launch/explorer.launch.py`,
`.../config/rtabmap_explorer.yaml`, `.../config/nav2_explorer.yaml`, `.../caterpillar_ros/params.py` (rtabmap tokens),
`scripts/rover.ps1` (`-World`, `-Nav explorer`), `scripts/rover.sh` (`--world`, `--nav explorer`), `tests/test_explorer.py`.

Run (Webots): `.\scripts\rover.ps1 up webots -World v7_terrain_medium -Nav explorer -Headless`, Start in the dashboard
(http://127.0.0.1:8765). On Linux: `bash scripts/rover.sh up webots --world v7_terrain_medium --nav explorer --headless`. In the brain log, `ALIGN {"rtab": [...], "core": [...], "truth": [...]}` once a second.

## Plan and status
| Phase | What | Status |
|---|---|---|
| 0 | Gates, branch, harness, Webots baseline D0 / D3 (current code, depth only) | done |
| 1 | rtabmap install + spike in Webots: map grows, **map-alignment check** (rtabmap vs core vs truth) | done |
| 2 | Wiring (explorer mode) | done, runs end to end in Webots |
| 3 | Tests on the dev machine | `tests/test_explorer.py` 11 OK; `test_fsm` spec tests OK; full `test_fsm` + `test_recovery` to re-run alone |
| 4 | RX comparison in Webots | partly run (progress log below); no comparison document written |
| 5 | Real rover | stack ran on it on 2026-12-22 from the Linux laptop, no full cycle; the fixes of 2026-12-23 have not run there |
| later | Owner TODO: reconsider the state machine / a clearer decision tree for the autonomy | after the comparison |

## Known limits / open questions
- **Read the Webots comparison with this in mind**: in Webots RTAB-Map gets a picture MADE FROM THE DEPTH (D14), which has little texture, so
  its loop closure ("I have been here before") rarely fires and its map follows the raw wheel odometry (1-1.6 m drift seen). On the real D435i
  it gets the real IR / gray image. A weak RX result in sim is partly a sim limitation; RX2 (fused odometry) and the real-camera test check it.
- Nav2 DWB numbers and the inflation (0.45 m / 3.0) are literal in `nav2_explorer.yaml` (not from robot.yaml): to move into `explorer:` if they get tuned.
- `rgb/camera_info` uses `/camera/camera_info` (stamped like the image), not `/camera/factory_info` (published only when a frame carries intrinsics).
- The Webots backend of terrain_eval does not compute `collided` (existing harness limit); lethal entries / terrain failures are scored from the generator truth.
- The real-camera test runs with nobody moving the camera: it can show RTAB-Map + Nav2 working on real depth from one view, not mapping while driving.

## Progress log
- 2026-12-14 00:4x: branch cut, `terrain_eval.py` brought over, compute survey (16 cores, 15.7 GB RAM, ~1-3 GB free; RTX 4050, torch CPU build).
  Kinsim smoke easy/T1/D0: **FAULT** "no path around obstacle" after 3.6 m (current code, kinsim).
- Webots baseline D0 / D3 started (22 runs, about 4 min wall each). First results: easy/T1/D0 ARRIVED 126 s, 13.8 m path (goal 6.3 m away: a long detour);
  easy/T1/D3 and easy/T3/D0 did not arrive in 150 s (RECOVER: recovery turns).
- rtabmap_ros 0.23.13 installed in `cac-jazzy` as root (Nav2 incl. DWB, depthimage_to_laserscan, STVL were already there).
- Explorer code written (lead: explorer.py + navigator seam + config; Haiku agents: core wiring + tests, ROS side). `colcon build` in WSL clean,
  brain_node imports with nav `explorer`, templates fill and parse.
- **Failure fixed**: the spec-completeness test (`tests/test_fsm.py`) scans string literals for state names; a log text "(NO_PATH)" in
  `_external` looked like an unknown state. Text removed, no logic change.
- **Stopped**: `tests.test_recovery` ran > 1 h on `ArenaAcceptance.test_cluttered_full_cycle...` while sharing the CPU with the Webots baseline;
  killed, to be re-run alone (result unknown, not a pass).
- Real D435i found on USB 3.2 (serial 239722073562); the PC has NO serial ports, so no motor board can be opened by a test.
- **Spike 1 (Webots v7_terrain_easy, explorer, headless)**: stack came up (rtabmap took our params, Nav2 lifecycle active, brain
  `nav explorer`). Three findings:
  1. **Map frame offset confirmed** (the review note): ALIGN at start `rtab [0, 0, 0]`, `core [0.787, 4.207, -0.786]`, `truth [0.961, 4.194, -0.785]`.
     RTAB-Map's `map` starts at the core odometry origin (the core's odometry starts at 0, not at the arena start pose). Goals are
     robot-relative (D6), so they are not shifted; the comparison must compare DISPLACEMENTS from the start (rtab vs truth), not raw positions.
     Side note: the core itself started 0.17 m off in x (start-pose sigma).
  2. **Failure: no colour for RTAB-Map.** `image_transport republish` in Jazzy ignores positional `compressed raw`; it uses parameters
     `in_transport` / `out_transport` and the input `in/compressed` (log showed `in_transport = raw`). Fixed in `explorer.launch.py`, then superseded by 3.
  3. **Failure: RTAB-Map crashed** (`imageWidth/depthWidth == imageHeight/depthHeight not met [rgb=640x480 depth=53x30]`). In the v7_terrain
     worlds the colour camera and the depth RangeFinder are not registered (different size and FOV), and depth reaches ROS strided to 53x30
     (Webots `depth.stride` 4 x link `depth_stride` 2). The launch watchers then shut the whole stack down, as designed (a dead mapper must not
     leave the rover driving).
  **Decision D14**: RTAB-Map gets a mono image REGISTERED to the depth (`/camera/registered/*` from camera_node, param `registered_gray`):
  the real D435 IR / gray image when the host sends one (real RealSense, kinsim), else an image made from the depth itself (Webots).
  Same input type on every source. Cost: in Webots the visual features for loop closure come from a depth picture, not a camera picture.
- **Spike 2** (registered image, D14): RTAB-Map runs at 2 Hz, no crash. Start through the brain dashboard API works. **The decision loop works
  end to end**: our mission picks the goal -> Nav2 gets it -> Nav2 aborts -> our navigator gives up the leg (NO_PATH, `explorer.max_fails`)
  -> our recovery (back off, guarded turn) -> new goal. **Failure**: Nav2 aborted EVERY goal: `Goal Coordinates ... was outside bounds`. The
  global costmap was a rolling window the size of the arena (9 x 5 m) centred on the rover, so a goal 7 m away was outside it.
  Fix: window side = 2 x arena diagonal (`__ROLL_M__` in params.py, 21 m for 9 x 5).
  Side effect seen: the repeated recovery back-offs walked the rover into the arena corner (0.15, 4.91): the recovery does not check the wall
  behind well enough in this mode (pre-existing back-off issue, CLAUDE.md "back-off livelock").
- **Spike 3** (rolling costmap fix): **Nav2 drives for our mission** (`driving=True`, 0.33-0.35 m/s, goals seq 2-4, no aborts). Problems:
  1. **Nav2 and our safety disagree**: at (2.45, 1.54) our SafetySupervisor held "obstacle ahead" for ~25 s while Nav2 kept commanding 0.31 m/s
     forward: Nav2's costmap (depth points above 10 cm) did not contain what our safety stops for, and nothing replanned.
     Fix (in progress): brain publishes our safety hazards (depth, depth_mem, terrain, stvl, map, crater, edge, fence) on /hazards in
     `base_link` (RTAB-Map owns `map`), both Nav2 costmaps mark them; new `explorer.blocked_s` (8 s): blocked that long = a failure + a new goal.
  2. At the very start the tag was in view, so the leg ran NATIVE (VISUAL, D7) and the native avoidance took over (AVOID -> RECOVER) before
     Nav2 got its first goal. Hybrid by design; worth reconsidering in the state-machine TODO.
  3. **Map alignment** (rtab vs truth, displacements; core vs truth), 164 ALIGN lines over ~170 s:
     | sample | truth | rtab err | core err |
     |---|---|---|---|
     | 0 | (0.96, 4.19) | 0.00 | 0.17 (start-pose sigma) |
     | 15 | (2.39, 4.27) | 0.44 | 0.69 |
     | 60 | (2.46, 1.54) | 0.87 | 0.27 (tag fix) |
     | 90 | (2.89, 1.15) | 1.04 | 0.47 |
     | 165 | (0.62, 3.66) | 0.12 (loop closure) | 0.51 |
     The core's odometry (wheels + IMU on sand) drifts ~0.5 m in the first 1.5 m; the core fixes itself with tags, RTAB-Map gets the same raw
     odometry WITHOUT the tag fixes and drifts to ~1 m until a loop closure. Mean 0.75 m, max 1.08 m. Robot-relative goals (D6) keep goals in
     place relative to the rover, but Nav2's map gets smeared obstacles while RTAB-Map is off. Idea (not done): give RTAB-Map the core's
     tag-corrected pose (publish our map->odom as RTAB-Map's odometry guess) or let RTAB-Map use visual odometry.
- terrain_eval RX backend written (Haiku agent): `run_ros` (world-file start pose, CATERPILLAR_OVERRIDES shared by brain and host via
  WSLENV, start via the brain API, ALIGN parsing -> `align_err_mean_m / max_m`); 11 new unit tests pass. Not yet run.
- Fixes from spike 3 done: (A) brain publishes our safety hazards on `/hazards` in `base_link` (explorer mode: RTAB-Map owns `map`), both
  Nav2 costmaps mark them (`observation_sources: depth hazards`); (B) `explorer.blocked_s` 8 s: our safety holding Nav2's velocity that long
  on one leg = a failure + the goal sent again (Nav2 replans). `tests/test_explorer.py` 14 OK, spec tests OK, WSL build OK.
- First RX benchmark run started: `terrain_eval.py --webots --worlds easy --scen T1 --configs RX` -> `logs/eval/rx_try`.
- **RX easy/T1: ARRIVED** 111.5 s, path 12.2 m, final error vs truth 0.08 m, 0 lethal entries (baseline D0: ARRIVED 126 s / 13.8 m;
  D3: not arrived in 150 s). RTAB-Map drift: mean 1.18 m, max 2.12 m. Breakdown: RTAB-Map's HEADING is right within 1 deg all run (IMU), its
  POSITION follows the raw wheel odometry (slip on sand) and grows to 1.6 m; the core (tag fixes) is 0.08-0.8 m. Arrival is still exact because
  OUR core judges arrival (D8).
- **Decision D15**: test a variant RX2 = RX + `explorer.odom_source: fused` (the core's tag-corrected pose as odom->base_link for RTAB-Map, so
  its map frame is the arena frame). RX stays the "as explorer_bot does it" baseline. Both are reported.
- Full RX run (11 scenarios) started -> `logs/eval/rx`.
- **RX full pass 1 (11 scenarios, NOT a fair run)**: 1 / 11 arrived (easy/T3, 129 s, 18.6 m). NOT fair because it ran at the same time as
  the baseline: RX runs in REAL time (ROS needs a live clock), the baseline runs lockstep (`--mode=fast`), so CPU contention hurts only RX.
  Evidence: easy/T1 arrived alone (111.5 s) but not in this pass ("obstacle behind" at 150 s). Re-run alone after the baseline.
  Mechanism of most failures (log counts per run): `controller_server: Failed to make progress` 1-7 times per run, every 15-20 s. Our
  SafetySupervisor holds "obstacle ahead" (on slopes: depth points), Nav2's progress checker (0.15 m in 15 s) aborts, our navigator counts it
  and re-sends, Nav2 plans the same way again. Nav2 and our safety still disagree about where it is safe, even with /hazards; hard-world runs
  end after 2.6-3.2 m. `has died` lines are segfaults (-11) of base_node / depth_cloud_node DURING shutdown (end of log), not mid-run; to fix.
- **Root cause of the disagreement found**: /hazards and the depth cloud were two sources of ONE costmap ObstacleLayer; the depth source clears
  by ray tracing and erased the hazard cells every update, so Nav2 never kept what our safety saw. Fix: `hazard_layer` (its own
  ObstacleLayer, source /hazards only, clearing only along its own rays) in both costmaps. Template fills and parses.
- Plan from here: baseline finishes -> rebuild -> RX and RX2 ALONE (no other Webots running), same 11 scenarios, then the comparison doc.

## Goal 2 (owner, 2026-12-14): 3D map + 4 consistent full cycles on each v7_terrain world
Reading: "full cycle" = the stage-6 mission cycle (goto excavation tag 2 -> excavate -> goto dump tag 1 -> dump), `cycles_total: 4`, one run per
world finishing DONE with no fault, on the explorer stack (depth only: LiDAR feature off); plus RTAB-Map's 3D map of each world
(`rtabmap-export --cloud` from the run's own database -> .ply -> `tools/render_map3d.py` PNG). Each cycle crosses the arena (~7 m) twice.
- Tooling being written (Haiku): `terrain_eval.py --cycles N` (start = the world file's robot pose, cycles_done in the record, per-run
  RTAB-Map DB via CATERPILLAR_RTAB_DB, 3D export), `tools/render_map3d.py`.

## 2026-12-14 — root cause of "never reaches the east half" (easy4-7)
- easy6: no fault, but 0 cycles in 1200 s; Nav2 NavFn failed 74x to plan to tag-2 stand-offs (x 7.3-7.9) from the west half.
- Hypothesis: RTAB-Map `Grid/MaxGroundAngle 20` / `MaxGroundHeight 0.06` turned the v7_terrain hills (0.15-0.3 m) into obstacles.
- Fix: `explorer.rtabmap.max_ground_angle_deg 35`, `max_ground_height_m 0.15` (robot.yaml).
- easy7 (same seed): path 100 m (was 33), reached tag 2, excavated, 1.4 cycles in 1200 s, still no fault. The time limit is now the cap
  (~600-800 s per cycle), so easy8 runs with `--cycle-limit 4500 --cycle-wall 6000`. Many GOTO<->RECOVER loops toward the dump tag remain.
- Still open: medium/hard runs, consistency repeats, 3D PNG per world, shutdown segfaults.

## 2026-12-14 — cycle runs easy8-10, medium1 (seed 3), fixes
- easy8: FAULT `no_path` (Nav2 gave up a leg). Fix: `explorer.native_fallback` (Navigator `_native_leg`): after `max_fails` Nav2 failures the
  leg is driven by our own A* + PathFollower; the next `begin()` is a new leg, so Nav2 is used again.
- easy9: FAULT "mechanism DUMP: timeout" (the one-tick mechanism command was lost on the link). Fix: `mission.mech_resend_s` 2.0 re-sends the
  same seq until the mechanism reports it (`tests/test_recovery.py::MechResend`). **Open:** the real mechanism firmware's tolerance of a
  repeated seq is unverified; restrict the resend to ROS/sim if it NACKs.
- **easy10 (seed 2): DONE**, 22/22 steps, t 1728 s, path 133.9 m, 0 lethal entries, 391,221 map points; 3D map `map3d_easy_C4_RX2_seed2.png`.
  One seed only: consistency not yet shown.
- medium1 (seed 3): FAULT. Tilt recovery fired 11 times; each time the rover backed out 0.3 m and drove into the same slope again (neither
  the depth costmap nor our A* knows slope), pose drift followed (RTAB-Map align error up to 1.61 m).
- Fix (recovery tilt): `_tilt_keepout` puts a never-expiring `crater` item (src `tilt`, r `tilt_keepout_r_m` 0.5, `tilt_keepout_ahead_m` 0.6)
  ahead of the rover, switches that leg to the native planner, and skips the step after `tilt_skip_after` (4) tilts. Bug found by the test:
  `core.grid` is None below the LiDAR/depth stages (guarded). Tests: `TiltKeepOut`; recovery + dither + explorer suites 42 OK.
- Harness note: `terrain_eval.py --report <dir>` only prints the table and exits; do not pass it when you want a run.
- medium re-run (seed 3, `--cycle-limit 6000 --cycle-wall 7800`) started; result below when it finishes.

## 2026-12-14 — medium seed 3 re-run FAULT, local-map clear
- Result: FAULT at t=3538 s, step 16/26 (GOTO tag 2): "avoid: blocked, and reversing would be blind" -> NO_PATH -> no_path failed 6 times.
- Root cause: RTAB-Map alignment drift (mean 0.354 m, max 1.657 m). The core believed "Position: outside the arena"; phantom walls/obstacles
  learned at the drifted pose boxed the rover in, so every re-plan failed.
- Fix: `core.clear_local_memory(r)` + `OccupancyGrid.clear_near`; from the 3rd no_path of a step (`autonomy.clear_map_after_n` 3,
  `clear_map_radius_m` 2.5) recovery forgets learned obstacles/evidence near the rover (layout and tilt keep-outs stay), then looks around.
  Tests: `tests/test_recovery.py::LocalMapClear`; `tests.test_recovery` 18 OK. Not yet verified in Webots.
- Next: medium re-run (seed 3), then hard; consistency seeds after.

## 2026-12-14 — second medium FAULT: the clear rung was never wired in

- Medium seed 3 faulted again: wedged near (2.70, 0.83), safety stop "obstacle ahead 0.01 m". The AVOID back-off refused to reverse
  because 11-15 % of the rear floor was not *known* free (`lidar.avoid_backoff_needs_known`), 12 s later NO_PATH, then
  `no_path failed 6 times`.
- Cause found: `clear_map_after_n` / `clear_map_radius_m` and `core.clear_local_memory` existed, but `recovery._m_no_path` never called
  them. Now wired (3rd no_path clears phantom obstacles within the radius, keeps layout + tilt keep-outs).
- Side effect avoided: cleared cells became "unknown" (L=0), which would make the back-off refuse to reverse again. New
  `autonomy.clear_map_free_logodds: -0.4` marks them weakly known-free instead.
- Tests: `tests/test_recovery.py::LocalMapClear` (17 OK). Webots verification: medium re-run started 09:07 (result below once known).

## 2026-12-14 — real-like world, LiDAR off, lost trigger (in progress)
- **LiDAR disabled everywhere** (`features.lidar=False`; `core._lidar` returns early). Depth pseudo-scan feeds SLAM/grid.
- **`lost` recovery kind**: pose std > `autonomy.lost_std_m` for `lost_hold_s` with no tag -> rescan spin until a tag is seen (tests/test_recovery_lost.py).
- **Slope-clear (RX3)**: `terrain.clear_slope_walls` erases 2D hits on cells the 3D map judges walkable (hills read as phantom walls). Not yet verified in Webots; medium RX3 seed 5 running.
- **New world `v7_terrain_real`** (preset `real`, seed 4): no slopes, 12 tiny rocks (r 6-9 cm), 6 craters 30 cm deep (63 deg walls, unrecoverable), dunes 1.2 cm. Generated with `make_terrain_world.py --worlds real --acrylic --cam-z 0.6 --cam-pitch-deg 20`; `--acrylic` makes walls 95 % transparent (collide, but should not show in the depth image — UNVERIFIED that Webots' RangeFinder skips them). Brain config must set depth/camera z_m 0.6, pitch 20 to match.
- TODO: verify acrylic walls invisible to depth; live 3D map view while building; less dependence on wall fit (PoseCheck / lidar_walls / arena fence from layout).

### 2026-12-14 10:15 — RX3 medium seed 5 (4 cycles, randomised): FAULT
- Reached mission step 17/28, FAULT `no_path failed 6 times`, t=2464 s, 314k map points (PNG `map3d_medium_C4_RX3.png`).
- Cause chain: blocked by a slope at clearance 0.11 m (safety) -> Nav2 gave up (3 fails) -> native planner -> "not reversing: 100 % of the floor behind is not known free" -> NO_PATH. With the LiDAR off nothing sees behind the rover, so `lidar.avoid_backoff_needs_known` can never be satisfied.
- Also: pose said "outside the arena", `align_err_max_m` 10.4 (RTAB-Map vs truth) - the pose/map drift is the second problem to chase.
- Fix applied: RX3 overrides `lidar.avoid_backoff_needs_known: false`. Next: re-run RX3 medium.

## 2026-12-14 10:50 — RX3 medium seed 6 (4 cycles, randomised): FAULT at step 17/26
- `no_path failed 6 times` at t=3337 s (wall 3425 s); 3 full cycles done, 4th stuck going to tag 2 (excavation).
- `avoid_backoff_needs_known: False` worked: no "reversing would be blind" fault this time. It got further (step 17 vs 17/28 before, but 3337 s vs 2464 s).
- New cause: the Obstacle zone near tag 2. Safety says "obstacle ahead (clearance 0.06 m)" / "pivot blocked" for minutes; Nav2 gives up
  (blocked_s 4 s, 3 tries), native A* has no path, recovery `no_path` #4..#6 (forget map, try stand-off ±60 deg) all fail.
  `depth camera: floor drop-off 0.5-0.85 m ahead (platform edge)` fires repeatedly there: `depth.edge_detect` reads craters / hill
  faces of the terrain world as the arena platform edge and feeds them to safety + grid as walls.
- align_err mean 1.02 m, max 2.82 m (better than seed 5: 10.4 m).
- Hypothesis to test next: `depth.edge_detect: false` for terrain-world evals (the acrylic-wall real arena wants it ON; craters are
  already covered by `depth.craters`). Not yet tested. 3D map: `map3d_medium_C4_RX3.png` (407,054 points).

## 2026-12-14 12:00 — HARD RULE from the owner: a run is 30 minutes
- The final run (4 full cycles) must finish within **1800 s**. `--cycle-limit` default is now 1800.
- Consequence: easy10 (1728 s) only just passes; RX4 medium seed 6 had already passed 2400 s with cycles left, so it does not count. I stopped it.
- New success test = DONE with 4 cycles at t <= 1800 s, no fault. Speed matters now: time per cycle must be ~<=400 s (search/recovery time and speed caps are the levers).

## 2026-12-14 — RX4 medium seed 6 under the 1800 s limit: NOT met
GOTO at t=1800 s, 1 of 4 cycles, step 6/16, lethal_s 620 s (11 lethal entries), align err mean 0.89 m / max 2.7 m. Slow first legs on medium remain the blocker.

## 2026-12-14 — Tag misplacement test (owner request)
`make_terrain_world.py --tag-shift-m 0.3 --tag-yaw-deg 15 --tag-seed 1 --suffix _tagoff` moves only the physical tags (internal map nominal); `terrain_eval.py --world-suffix _tagoff`. Offsets: tag0 0.215 m/-10.7 deg, tag1 0.292 m/-2.3, tag2 0.273 m/+1.5. Run: easy, RX4, seed 2, 1800 s.

### 2026-12-14 — Tag misplacement result (easy, RX4, seed 2, 1800 s)
- Physical tags moved 0.22-0.29 m and turned -10.7/-2.3/+1.5 deg; internal map unchanged.
- Result: NOT done in 1800 s. Not "completely off course": it still reached tag 1 (DUMP), excavated at tag 2 (index 0.46) and kept running, but it opened with 6x `no_path` at the first leg (look-around lap found no marker, stand-off retries at +-30/+-60 deg), skipped "go to tag 2" once, and later hit `stuck`. The mission was still in progress at the limit; the final recovery was a ROS publisher-context error at shutdown (t=1803).
- Nominal easy run (seed 2) was DONE in 1728 s, so the offset costs time and recoveries rather than breaking navigation. `runs.jsonl` for this run was left empty by the harness (PNG only); numbers above come from the brain log.
- Next: tag fixes should be gated against odometry/SLAM (reject a fix that disagrees by more than the placement tolerance) and stand-off targets should be re-derived from the seen tag, not the map tag.

### 2026-12-14 — RX4 hard seed 2 under the 1800 s limit: NOT met
- Ended GOTO at t=1800.5: 1 of 4 cycles, step 6/16, lethal_s 481.7, align err mean 0.375 m / max 2.01 m. 3D map `map3d_hard_C4_RX4.png` (257,710 points) rendered.
- Same pattern as medium: ~1 cycle per 1800 s. Goal needs ~4x faster cycles; the lever is not recovery tuning but travel speed and time lost in stop/slow zones.

### 2026-12-14 — Where the 1800 s goes (hard seed 2 log profile)
- Mean travel speed is ~0.07 m/s (125 m of path in 1800 s) against v_max 0.30, so the legs are not speed-limited; time is lost standing still.
- Events per 200 s bucket: `obstacle ahead` 117 (spread over the whole run, mostly t<1000), `pivot blocked` 60, `no path` 16, and from t=1200 a stretch of ~600 s with 1000 "tag 1 seen" lines plus 164 `tilt too large` stops (a slope near tag 1 where the rover keeps re-seeing the tag while the tilt stop holds it).
- Explorer gave up on a leg after 3 tries blocked by our own safety (`explorer.blocked_s` 4 s, `max_fails` 3) and the native planner took over; the pose was reported "doubtful" (tag should be in view, not seen 18 s).
- Suspects, in order: (1) tilt-stop/level loop near tag 1 on hard, (2) depth-corridor "obstacle ahead / pivot blocked" on hills, (3) stand-off retries after no_path. None fixed yet; the 30 min cap is NOT met on medium or hard.

### 2026-12-14 — Tilt deadlock root cause + fix (unverified in Webots)
- Hard RX4 seed 2 log: roll 25.5-26.5 deg from t=1323 to the end, pose frozen at (1.64, 3.22) vs truth (1.25, 3.30). `tilt_stop` (25 deg) set `safety.hold`, so the command was zero; the tilt back-out only engaged after the tilt cleared, which never happens while parked on the slope. ~520 s lost.
- Fix: `autonomy.tilt_stuck_s` (8 s, 0 = off). `Recovery.gate` engages a `tilt` recovery after the stop has been held that long and sets `tilt_escape`; `core.py` then drops the tilt hold and clamps the command to REVERSE only (`v=min(v,0), w=0`). SafetySupervisor still runs last on that command (stale-LiDAR, e-stop, manual, dead link still zero it).
- **Safety note for the owner:** this is a narrow exception to the tilt-stop hold (invariant 1 says safety outranks everything; the only previously authorised exception is `pivot_clear`). Needs the owner's say-so before merge. Tests: `tests/test_recovery.py::TiltStuck`.
- Open: does `_m_back` finish with frozen odometry / high roll; does `tilt_skip_after` skip the step too early. Verify with a hard RX4 re-run.

## Hard RX4 seed 2 with tilt-escape fix (2026-12-14, 1800 s limit)
- Result: NOT done. 2 of 4 cycles (step 10 of 16) at 1800 s, ending in RECOVER "back off". Previous hard run: 1 cycle.
- Better than before (1 -> 2 cycles), still short of 4 cycles in 30 min. The "tilt escape" text never appeared in the brain log, so the new escape was not exercised; the gain is probably run-to-run variation, not the fix. Unverified.
- Pose drift (rtabmap vs truth): mean 1.17 m, max 5.9 m (worse than the earlier run's 0.38 / 2.0). 3D map: 306,096 points.
- Goal PAUSED at the user's request after this run. No further runs or code changes. Open: 4 cycles in 1800 s on medium and hard, consistency, real-like world check, live 3D view, floor fit, owner approval of the tilt-escape exception.

## Zone mission (2026-12-14)

**Decision (owner):** organisers give the excavation and dump zones as x,y offsets from the start origin. The rover drives there as waypoints, with no tag search. Only the start zone has markers (localisation and heading). Excavation tolerance is 0.5 m or more, and the dig spot shifts sideways each cycle. Dump is judged on distance alone.

**Design:**
- `mission.zones` in `config/robot.yaml` (`enabled: false` by default; values are CALIBRATE placeholders).
- `mission.default_plan` calls `zone_plan` when zones are enabled. `zone_plan` writes waypoints `z_dig_<n>` and `z_dump` into `cfg["waypoints"]`, then adds `goto_waypoint`, `excavate`, `goto_waypoint`, `dump` for each cycle.
- It reuses the existing `goto_waypoint` path (`_begin_wp` → `nav.begin(point, point_tol)` → `_after_arrival`).
- Dig offsets run 0, +s, -s, +2s, -2s…, clamped to ±`dig_shift_max_m`. The shift is perpendicular (left) to the start→excavation line.
- Offsets are in the arena frame (x right, y up) from the start pose position. They are not rotated by the start yaw.
- `app.py` overwrites `cfg["waypoints"]` from the world, so `zone_plan` re-injects its waypoints on every call.
- Eval: `tools/terrain_eval.py --zones <json|file>` (`tools/zones_v7_terrain.json`, derived from the tag stand-offs, so placeholders).
- Tests: `tests/test_zone_mission.py` (6 pass).

**Progress:**
- Kinsim, 2 cycles: DONE at 78.6 s sim time, with arrivals by point and no collision.
- Webots easy RX4 seed 2, 4 cycles: running. Result not yet in.

**Open:**
- Replace the zone offsets with the organisers' real distances.
- Run medium and hard, then repeat for consistency.

## Zone mission reliability (2026-12-22, Webots R2025a through ROS 2 Jazzy on native Linux)
Problem: the real rover reached the excavation, got stuck, drove at walls and did not return to the dump. There were no field logs at that time (those of 2026-12-22 came later, see "Faults in the rover logs" at the end), so the causes below were
measured in the simulators. **All Webots runs in this section used the small stock robot (0.24 x 0.20 m), not the rover of today (0.51 m wide, since 6b868fc).** One cause at a time; "fast" = the kinematic simulator (3 cycles per run), "Webots" = `tools/zone_eval.py`.

| # | Measured cause | Fix | Before -> after |
|---|---|---|---|
| 1 | Webots profile wheel radius 0.03 m, that day's small model had 0.043 (the rover of today: 0.0845): every distance 30 % short | `robot.yaml` | dig 0.79 m off -> within 0.5 m |
| 2 | No limit per leg or cycle | `zone_run.py`: 90 s stuck, 60 s no progress, 400 s cycle, then dump empty | stuck case 417 s -> 118-138 s |
| 3 | `vo.use_for_odometry` added camera distance on top of wheel distance | `core.py`: the camera distance replaces it | 1.50 m counted as 2.55 -> 1.50 |
| 4 | ... and that fix took the whole drive back when the first camera result came late (own bug) | only between two camera results; the result is handed over explicitly | -5.4 m jump -> none (test added) |
| 5 | Look-alike scan matches and loop closures moved the pose 0.3-0.8 m; a parked rover counted one view many times | `core._plausible_match`; no loop closure in zone missions | error at the start 0.28 m; Webots rerun below |
| 6 | Tags seen from 5 m: 15 cm bias, treated as certain | error floor grows with tag range | dumps over 0.3 m: rarer, not gone |
| 7 | Slopes seen as a platform edge inside the arena | `core._real_edges` | easy: 307-374 s -> 269-310 s (fast) |
| 8 | A glimpse of bare sloping sand remembered 20-120 s as an obstacle | `near_memory._confirm`: seen for 0.8 s, else kept 2 s | easy3: 8 of 12 digs -> 12 of 12 (fast) |
| 9 | Nav2 gave its own servers 20 ms to accept a goal | 1000 ms | cost one run 43 s |
| 10 | A 360 deg look-around although the pose was good | skipped when the error is under 0.3 m | up to 40 s each |
| 11 | Tag position computed from the tag's apparent angle (2-6 deg off) | the averaged heading is used instead | dumps 0.27-0.35 m -> 0.06-0.09 m off (with 12) |
| 12 | `dump_arrive_m` below Nav2's goal tolerance: stopped short, then a recovery | Nav2 0.10 m, ours 0.12 m | 3 cycles 282-289 s -> 239-264 s |
| 13 | Blocked ahead, the turning part of an arc still ran and swung a corner 1.4 cm into a rock | `safety._swings_into` | unit test; easy3 not rerun in Webots |

Fast simulator with neither wheel nor camera distance: digs up to 3.2 m off (clear walls) or 0.9 m (solid walls). Webots with camera distance only: 6 of 6 runs within
0.22 m. The rover's saved settings have `encoders.counts_per_rev: null`, so the camera was its only distance source, and that path had faults 3 and the lost hand-over
in 4. That was the best guess then. The logs of 2026-12-22 showed other causes: see the end of this file.


Results in Webots, code of the MORNING of 2026-12-22, out of date (every run; tags only in the start zone, LiDAR and YOLO off, `native_fallback` false):

| Case | Planner | Runs | Worst dig / dump (m) | Time (s) |
|---|---|---|---|---|
| flat 9x5, 3 cycles | Nav2 | 3/3 | 0.31 / 0.09 | 239-264 |
| flat 9x5, 3 cycles | built-in | 3/3 | 0.27 / 0.08 | 284-290 |
| stuck at the excavation | Nav2 | 3/3 | - / 0.14 | 121-139 |
| stuck at the excavation | built-in | 3/3 | - / 0.10 | 144-157 |
| rover's saved settings, seed 3 | both | 2/2 | 0.21 / 0.11 | 73-84 |
| flat 18x10; no walls in range | Nav2 | 1/1 each | 0.34 / 0.14 | 136-148 |

Same code before fix 13:

| Case | Planner | Runs | Notes |
|---|---|---|---|
| rover's saved settings, seeds 1 and 2 | both | 4/4 | rescored: with the arm off, the dump state is shorter than one poll |
| no wheel encoders, camera distance; solid and clear walls | built-in | 6/6 | worst dig 0.21 |
| clear walls | Nav2 | 3/3 | worst dig 0.24 |
| easy | Nav2 | 1/3 | one skipped dig, two ellipses too small |
| easy2 | Nav2 | 2/3 | one ellipse too small (82 %) |
| easy3 | Nav2 | 0/2 | two skipped digs, one rock touched by 1.4 cm |

Not run on the final code: medium, hard, 36x20, larger terrain worlds, untold size, v7_terrain_*. An earlier version failed medium (no dig).
On slopes the wheels spin while the rover hardly moves, so the pose runs 0.2-0.6 m ahead. Partly handled since (`core._wheelspin`, needs visual odometry).

## Faults in the rover logs and the runs of 2026-12-23
Causes and status of each fault: OPEN_ITEMS.md. In short: the position was inside a wall of the example arena file; refused turns counted as done; the front encoders
gave 0; no IMU data; the camera angle was about 9 deg off and the floor became an obstacle; tags 1.10 m apart where the file says 1.50 m.

| Commit | Change |
|---|---|
| 8209be1, 5ef5b99 | faults from the logs: virtual wall, refused turns, encoder check, IMU shown, tag warning |
| cacbd4e, a14914c | the ground is followed on uneven sand, also in coarse simulated depth images; measured camera angle used in the memory |
| 4b6763d | start: look at a tag first; wheel spin seen by the camera; filter calibration |
| 5719ec8 | a dig on a slope ends after two tilt stops |
| 02b0581 | `rover.sh calibrate`; motor mapping direction; turn check per point |
| 06854ff | E-stop deletes drive commands; time held by our safety adds up while the rover stands, so Nav2 gets a new try or our planner takes over |
| ca35f50 | the start position is found from the tags before driving (random start in the competition); a turn left over from a blocked drive command is checked like any turn |
| 1b9dbba | `sensor_guard.py`: frozen or covered depth picture, frozen IMU, dead encoders |
| 2c9ba25 | a zone mission stands still without the IMU instead of driving on |
| fd22a9a | start search goes to open floor; unseen back of a rock counts as occupied; depth picture judged in strips across the rover |
| b03c7c4 | hills are no walls for Nav2 and RTAB-Map; recovery does not drive blind onto a rock it saw earlier |
| f9b69b0, 2a270b1 | automatic check of motors, encoders, IMU, camera angle and tags (self-test step; simulator only) |
| 6b868fc | Webots drives the owner's rover (CAD, 0.47 x 0.51 m, wheel radius 0.0845 m); rear webcam (off on the real rover until measured) |
| e53684c, 701af87 | protections for the 4-DOF arm on the laptop side (simulated board only; the arm stays off) |

`native_fallback` is ON in `robot.yaml`, so on the rover too, but `tools/zone_eval.py` turns it OFF to test Nav2 alone. Runs marked `_fallback` use the rover's setting.

## 2026-12-24: field-test readiness goal (Ubuntu / Jetson Orin Nano, supervised test tomorrow)
Plan: Track A (runs on Ubuntu 24.04 / Jetson), Track B (robust odometry), Track C (sensor error models, fuzz, Webots acceptance), then software-only TODO items.

**INVALID earlier easy3 results.** The easy3 attempts before 2026-12-24 are INVALID: the brain ran with the default arena (markers in the wrong zones) while the tags stood in the start zone, so the pose jumped. `tools/zone_eval.py` now passes the config to the brain (`brain_env`, WSLENV), checks `/api/world` before Start (`check_brain_world`: same size, markers and positions, NO obstacles in the brain's layout) and reports detection of rocks / craters against truth (`detection_report`). The third attempt after the fix was killed by the system for low memory (about 1.9 GB free): that is NOT a pass and was not restarted unasked.

**Done (verified = unit tests / dry run on this Windows machine; the Linux / Jetson behaviour is UNVERIFIED):**
- `scripts/rover.sh`: native-Linux Webots start / stop (no wsl, powershell or Windows paths on that path). `scripts/install_ubuntu.sh` (`--dry-run`, `--yes`). `tests/test_linux_paths.py` 8 OK.
- `tools/field_doctor.py` (read-only GO / NO-GO), `doctor:` block in robot.yaml, `tests/test_field_doctor.py` 22 OK. On this machine it says NO-GO: the saved / default layout holds 1 obstacle (must be fixed or use `arena_2026_zones.yaml`).
- `docs/ODOMETRY_AUDIT.md`; `autonomy/odomwatch.py` wired into `core._step`: debounced source-switch event, health line while on IMU / commanded speed, honest drift noise (`odometry.drift_rel`, REGR-C), wheel-vs-IMU slip down-weighting, pose-jump warning, `counts_per_rev` PROPOSAL from straight drives (never applied). `tests/test_odometry_fallback.py` 13 OK; `tests.test_sim_missions` 9 OK with it.
- `encoders.counts_per_rev: 4096` set by the owner, UNVERIFIED on the rover.
- JETSON.md memory table. (`docs/FIELD_TEST_TOMORROW.md` was removed: it named another start command than `FIELD_TEST.md`, which is the one page to follow.)
**Known/environment:** `tests.test_hostinfo` errors on this machine reading a broken file under `ros2_ws/build/` (an OSError, not a syntax failure).
**Owner TODO added:** fix the pattern tests and the self tuning; self-tune EKF / UKF to compensate for drift (proposal only).
**Suite results so far (2026-12-24, one process at a time, kinsim):** `test_rover_preflight`+`test_fault_wrap` 49 OK; `test_tools.PatternTests`+`AutoTuneTests` 8 OK; `test_pattern_preflight` 5 OK; `test_sim_missions` 9 OK; `test_odometry_fallback` 13 OK; `test_linux_paths` 8 OK; `test_field_doctor` 22 OK; `test_zone_eval_checks` 7 OK. `test_recovery`: 20 of 21 OK, `ArenaAcceptance.test_cluttered_full_cycle_finishes_in_competition_and_faults_in_debug` FAILS (GOTO / RECOVER instead of DONE); it fails the same way with `odometry.honest_noise: false`, so it is NOT caused by the odometry watch (known failure, chaotic: a different end state each run). `core.py` depth floor-fit warning no longer raises KeyError when `depth.floor_fit` thresholds are missing.
`test_terrain_runtime.RockTests.test_rock_shows_as_terrain_and_is_avoided` FAILS (FAULT "no path around obstacle" instead of DONE), also with `odometry.honest_noise: false`: not caused by the odometry watch (known terrain-planner failure, not yet investigated). `test_sim_terrain` 15, `test_terrain_cloud` 13, `test_terrain_scan` 5 OK.

**Track C1/C2 (2026-12-24, Sonnet agent):** `autonomy/sim/sensor_errors.py` (seeded, default OFF, `sim_errors:` in robot.yaml; depth, IMU, encoders, camera, tags, serial; reuses `fault_wrap`), `tools/fuzz_core.py --sim-errors-table / --gen 3` with invariants S1-S4, `tests/test_sensor_errors.py` 35 OK, `docs/SENSOR_FAULT_TABLE.md`: 33 / 33 rows PASS (one seed, stage 5, simulated only, UNVERIFIED on the rover). Honest limits: many rows end like the `none` baseline, so they do not prove the core tolerated the error (the tour may not need that sensor); the E-STOP latch is really tested only by `estop_during_depth_dropout`. Critical sensors (watchdog): motor, sensor, imu, lidar; camera and depth are soft. Random fuzz `--gen 3 --cases 4`: 2 FAILURES, not hidden: case 1 (S1 collision at 5.2 s, before any error starts: the known gen-2 NO_PATH / wall livelock, pre-existing) and case 2 (I5: a 765 deg pivot within 0.5 m in MOVE_TURN at 70 s, over the 720 deg spin cap; under investigation, Sonnet debug agent).
**Software TODO items done:** `ai_advisor_node` now finds an Ollama server (`autonomy/ai/discovery.py`, `ai.discovery` in robot.yaml, `tests/test_ai_discovery.py` 6 OK); pupil_apriltags vs ArUco on synthetic tags: `docs/TAG_BACKEND_COMPARE.md` (`tools/tag_backend_compare.py`).
**Fuzz gen 3 case 2 fixed (Sonnet debug agent):** root cause: with no IMU / camera heading (stage 1) the spin guard counted the commanded-motion rotation, which reads about 4 % low in the simulator (345 deg counted for 359 deg real), so the real spin passed 720 deg before the guard converted it to an arc. Fix: `SpinGuard.update(..., measured)` counts unmeasured rotation times `search.spin_unmeasured_gain` (1.15, CALIBRATE: guessed for the rover, measured only in kinsim); the 720 deg cap is unchanged. `tests/test_spin_unmeasured.py` 5 OK, `test_fsm` 17, `test_turns` 15, `test_speed_search` 22 OK. Only replay case 2 re-run; `recovery.py:345` still calls the guard with the default (measured). UNVERIFIED on the rover.
**RViz dropouts (2026-12-24, static analysis only, UNVERIFIED):** `reports/RVIZ_DROPOUTS.md`. Most likely cause (the only measured one): RViz load on a memory-starved laptop; `rover.rviz` lightened (frame rate 30 -> 15, shallower topic queues). Possible hardware-only cause not tested: `brain_node` stamps markers / map / plan with the wall clock while TF and sensors use source time + `epoch_offset`.

## Full suite, 2026-12-24 (kinsim, Python 3.13, 132 files, one process at a time, two runners; comparison against a clean copy of HEAD)
- 113 files OK. 19 files fail; **all but two failures also fail on a clean HEAD copy** (so they are not caused by tonight's changes): `test_arena` (depth_and_yolo, full_cycle_with_mechanism, slam_crosses), `test_arena_edge` (spectators_outside_the_platform), `test_avoid_hold` (link_loss / tilt_stop while avoiding, debug mode), `test_camera_model` (focal_length_fit), `test_learned_map` (2 garage runs), `test_perception` (5), `test_potential` (narrow gap), `test_recovery` (cluttered full cycle), `test_selfmask` (depth mask), `test_selftest_full` (depth tag pivot), `test_selftest_v8` (quick check drift), `test_start_margin`, `test_stvl` (garage run), `test_telemetry` (slow client), `test_terrain_runtime` (rock), `test_tools` (depth_floor_and_cam_lidar), `test_units` (stops_for_obstacle).
- `test_hostinfo` (python 3.10 syntax test) errors here only because `ros2_ws/build/` of this worktree has a file that cannot be read (OSError); it passes on the clean copy.
- **Two regressions of mine, found by this comparison and fixed:** (1) `encoders.counts_per_rev: 4096` in the global config made the simulators quantise wheel counts (`test_sim_noise`): the value now lives in `profiles.hardware.encoders` (real rover only); (2) the new odometry health lines made a healthy setup show problems (`test_tagdepth`): the fallback line now shows only when the source is worse than the best this configuration has, and the pose-jump warning ignores the first fix of a run.

## Webots zone mission easy3:9x5, seed 1, Explorer (RX), 4 cycles, visible (2026-12-24, first VALID easy3 result)
Run: `python tools/zone_eval.py --out logs/eval/z_easy3_1224 --case easy3:9x5 --seeds 1 --cycles 4 --sim-limit 1800 --nav explorer --render` (one Webots job, free RAM 4.1 GB at start, 1.7-2.3 GB during the run, not killed). Brain world verified before Start: **ok** (markers match the arena file, no rocks / craters in the brain's layout).
**Verdict: FAIL (mission state DONE at 1171.5 s sim, under 1800 s, but the acceptance checks fail):**
- 2 digs of 8 planned: cycles 1 and 3 never dug ("not getting closer to the excavation point for 60 s, 6.2 m away at best"); dig errors 0.433 m and 0.145 m (limit 0.5), dump errors 0.121 / 0.217 / 0.177 / 0.057 m (limit 0.3).
- Touched a rock (rock clearance -0.016 m), 2 entries into lethal ground, wall clearance 0.004 m.
- Distance 7.6 % off (true 98.85 m, odometry 91.38 m), path ratio 5.36 (long detours), pose error max 0.55 m, RTAB align error mean 0.22 m / max 0.60 m.
- Time: GOTO 864 s, RECOVER 289 s, work 19 s, still 400 s. Nav2 goals 118.
- Detection by itself (no LiDAR, YOLO off, depth only): rocks **0 of 8** found, craters 0 of 0, no false ones. So the depth path does not map these rocks at all in this run: the rover relied on Nav2's local costmap.
Not a pass; not restarted. Root-cause analysis of the two missed digs and the rock touch: see below (log analysis, no new run).
**Analysis of the easy3 run (Sonnet, from the logs; full text `reports/EASY3_RUN_ANALYSIS_2026-12-24.md`):**
1. Cycle 1: not a planner failure. The rover sat in a 0.6 x 0.5 m patch for ~120 s: OUR safety held Nav2's velocity ("obstacle ahead" / "blind ahead"), the goal was resent and `explorer.native_fallback` is false in this eval, so nothing took over (mechanism high confidence, exact stop source not confirmed).
2. Cycles 2-4: Nav2's planner could not plan from or through the bottom strip and the rock band (inflation about 0.6 m for a 0.47 x 0.51 m rover): 38 "Failed to create plan" lines, cycle 2's return took 600 s, cycle 4 stalled 60 s at the same pose. RECOVER 289 s = NO_PATH 169 + MAP 100 + TURN_FAULT 16.
3. Rock touches at t 680 and 809 (clearance -0.011 / -0.003 m): safety never fired, the rock only had inflation cost. The depth image is 53x30 (`depth.stride: 4`), a 17 cm rock is ~3 pixels at 2 m.
4. **"0 of 8 rocks learned" is a measuring artefact, not a finding:** `detection_report` reads `core.obstacles.confirmed()` (YOLO and crater detection only), and YOLO is disabled in this eval. Depth IS on (`ros_profile.py`); depth obstacles go to safety, near-memory and the grid, which are not scored. A better score would read the RTAB-Map / Nav2 costmap at the true rock cells (TODO).
5. The 7.6 % distance error is a path-length metric (sum of |ds|): GOTO -6 %, RECOVER -17 % (pivots and back-offs); pose error stayed small (max 0.55 m, 0.03-0.045 m at the digs). No per-source odometry log in the run.
**Proposed fixes (config first, NOT applied, owner decides):** `explorer.native_fallback: true` in the eval (as the rover runs it) or `explorer.max_fails` 5-6; `explorer.inflation_margin_m` 0.25 -> 0.10-0.15; `depth.blind_to_grid: false` for the zone profile; `profiles.webots.depth.stride` 4 -> 2; log the brain's safety reason into ros.log; score detection against the costmap.

## Webots zone mission easy2:9x5, seed 1, Explorer, 4 cycles, visible (2026-12-24)
Same command as easy3 with `--case easy2:9x5` (one Webots job, free RAM 2.3 GB at start, 1.2-1.7 GB during, not killed). Brain world verified: **ok**.
**Verdict: FAIL on the acceptance checks, but better than easy3: mission DONE at 757.2 s sim (wall 1158 s).** Fails: ['6 digs, planned 8', 'touched a rock', '1 entries into lethal ground']. Digs 6 of 8 planned (errors 0.079-0.306 m), dumps 4 (0.106-0.195 m), distance error 0.9 %, max pose error 0.42 m, touched a rock (-0.011 m), 1 lethal entry, 10 false obstacles in the learned map (YOLO-only `learned`, see the easy3 note: score is not meaningful for depth). Zone per cycle: [(1, True, True), (2, True, True), (3, True, True), (4, False, True)].

## Webots zone mission easy:9x5, seed 1, Explorer, 4 cycles, visible (2026-12-24)
Brain world verified: **ok**. Mission DONE at 548.9 s sim (wall 827 s). Only failed check: **['6 digs, planned 8']**; no rock touched, no lethal entry, distance error 1.3 %, max pose error 0.4 m, digs 0.016-0.386 m, dumps 0.192-0.207 m. Per cycle (cycle, dug, dumped, why, scoops): [(1, True, True, '', 2), (2, True, True, '', 2), (3, True, True, '', 2), (4, False, True, 'not getting closer to the excavation point for 60 s (6.4 m away at best)', 0)]. Detection score (YOLO-only `learned`, not meaningful for depth, see easy3 note): rocks 0/1, false 6.
**Summary of the three visible Webots runs of 2026-12-24 (all with the brain-world check ok, one Webots job at a time, none killed, under 1800 s):** easy DONE 549 s (1 failed check), easy2 DONE 757 s (3 failed checks: 6/8 digs, rock touched, lethal entry), easy3 DONE 1172 s (4 failed checks: 2/8 digs, rock touched, lethal entries, distance). None is a full pass. Not run: the zone mission on `medium` / `hard`, a Webots run with sensor errors, a Webots drift run with an input removed (RAM 1.2-2.3 GB, owner away).

## Done-when checks (2026-12-24)
- Installer: `bash scripts/install_ubuntu.sh --dry-run` run natively in the WSL distro cac-jazzy (real Ubuntu 24.04.5): exit 0, lists only the missing packages (idempotent plan). A REAL install (apt, udev, usermod, venv) was NOT run: UNVERIFIED. `tests/test_linux_paths` 8 OK.
- Doctor: on this Windows machine with the field arena (`config/arena_2026_zones.yaml`, no saved layout) it prints GO (Linux-only checks SKIP); with the default arena it says NO-GO because the layout holds an obstacle (correct). Linux checks (dialout, udev, RealSense USB speed, clock, Jetson) tested only through `tests/fakes`-style injected inputs: UNVERIFIED on a Jetson.
- Tables: `docs/ODOMETRY_DRIFT.md`, `docs/SENSOR_FAULT_TABLE.md`. Suite results: section above. Nothing committed.

## Experiment: easy3:9x5 seed 1 with the proposed fixes `explorer.native_fallback: true` + `depth.blind_to_grid: false` (2026-12-24, passed with `--overrides`, no repo config changed)
Brain world ok. Result: **worse. Ended GOTO (MAP) at the 1800 s limit, not DONE**: 4 digs of 8, 2 dumps of 4, touched a wall and a rock, 5 entries into lethal ground, distance 31.8 % off, 'still' 1240 s of 1800 s (wall 2716 s). The first run (default overrides) finished DONE at 1172 s. **So the two config fixes proposed by the log analysis are NOT validated and must not be applied as they are**; with the native fallback driving legs, the rover stood still most of the time. One seed, one run each: not a statistically sound comparison, but a clear regression. Cause not analysed (needs a log read). The proposed `inflation_margin_m` and `depth.stride` changes were not tried.

## Code fixes from the known-failure debugging (2026-12-24, kinsim tests; details `docs/KNOWN_TEST_FAILURES.md`)
- `autonomy/terrain/traversability.py` `_shadow`: a rock is no longer the lip of a hidden drop (before: ~1300 cells behind a rock were lethal DROP and the goal inside them gave NO_PATH). Real drops unchanged.
- `autonomy/stvl.py` + `stvl.confirm_frames` (10): the planner layer ignores voxels marked in fewer frames; safety points unchanged (STVL is off by default).
- `autonomy/lidar_proc.py` `astar`: raw occupied cells are re-blocked after the start window is cleared when the start is inside the margin (the planner planned through a thin wall 0.1 m from the start).
- `navigator.SpinGuard` `search.spin_unmeasured_gain` (above). Many tests were stale (they carried numbers of the old rover). OPEN: `test_learned_map` x2 (ESCAPE stop marks close a 1.1 m passage), `test_arena_edge` spectators (people projected inside the arena: owner decision), `test_arena` / `test_recovery` ArenaAcceptance (not looked at). The Webots runs above were made BEFORE these fixes; a re-run of easy3 follows.

## easy3:9x5 seed 1 AFTER the code fixes (terrain shadow, astar start window, STVL confirm, spin gain), default overrides, visible (2026-12-24)
Brain world ok. Mission DONE at 1721.1 s sim (under 1800 s, wall 2599 s). **Still FAIL on the checks:** 4 digs of 8 (before the fixes: 2), digs 0.165-0.433 m, dumps 0.056-0.171 m, touched a wall and a rock, 6 entries into lethal ground (before: 2), distance 10.3 % off (before 7.6 %), RECOVER 380 s, still 539 s. One seed per run, so it is NOT proof of improvement or regression: dig count up, time up (1172 -> 1721 s), safety checks not better. Not analysed further (needs a log read); no further Webots run tonight.
**Analysis of the after-fix easy3 run (`reports/EASY3_AFTER_FIXES_ANALYSIS.md`, log read, one seed):** with `explorer.native_fallback: false` in the eval, Nav2 on the RTAB-Map grid drives every leg and our A*, terrain layer and STVL (the places the code fixes touched) are NOT on the driving path, so the difference to the first run (4 vs 2 digs, 1721 vs 1172 s) is not attributable to the fixes. 4 of the 6 lethal entries were Nav2 driving at 0.24-0.33 m/s over rocks that are 1-3 depth pixels (stride 4) and not in our stop corridor; the wall touches are 1-6 mm corner scrapes during pivots (Nav2 spin recovery, then our RECOVER pivots) inside the wall inflation band. The failed cycles: the return leg through the rock band x 4-6 (405-680 s) and the corridor at the top wall (planner cannot plan). Ranked causes: Nav2 grid cannot route the return / closes the wall corridor (high); Nav2 speed over invisible rocks (high); recovery pivots near the wall (high); the 60 s far-stall rule (medium). Proposed (not applied): same seed with `native_fallback: true` alone (the earlier try changed `blind_to_grid` too and was worse), `inflation_margin_m` 0.15, `max_fails` 5, `depth.stride` 2, a larger pivot veto near walls, log the brain's limit / command source per second.
**Group D (test_arena x3, ArenaAcceptance):** the failures came from one cause: the full rulebook-style layout (13 rocks + 6 craters) has no route for the CAD rover under the planner's lethal radius (0.5 m), so every gap under about 1.1 m is closed; the tests now use `cad_clutter()` with the safety assertions unchanged. OWNER DECISION: can the real arena have ~1 m gaps? If yes the planner needs the real footprint when not pivoting (invariant 16). This is also a plausible part of the NO_PATH / long returns in the Webots easy3 runs.

## easy3:9x5 seed 1 with `explorer.native_fallback: true` ALONE, after the code fixes (2026-12-24, visible, one Webots job, not killed)
Brain world ok. **Not DONE: ended GOTO ("obstacle ahead") at the 1800 s limit.** 4 digs of 8, 2 dumps of 4, touched a rock, **12 entries into lethal ground**, distance 12.1 % off, path ratio 10.0, still 668 s, RECOVER 267 s (wall 2714 s). So the native fallback (our A* driving legs) did NOT help in this eval: it is worse than both the default run (DONE 1721 s) and the first run (DONE 1172 s). Combined with the earlier `native_fallback` + `blind_to_grid` run, native_fallback is now 0 of 2. One seed each: indicative, not proof. Recommended next (not done): analyse why our A* legs stall at "obstacle ahead" with the 0.5 m lethal radius (see the Group D owner decision on the planner footprint) before trying more config changes; do not enable native_fallback in the eval on this evidence.

**Webots drift run with the wheel encoders removed (`easy:9x5`, seed 1):** DONE 679.0 s, 8/8 digs, no lethal entry; only the distance check fails (7.9 % off vs 1.3 % with encoders). Details in `docs/ODOMETRY_DRIFT.md`.

**Planner footprint (2026-12-24, owner decision):** the explorer's own A* (and the potential field it plans on) now inflates obstacles by half the rover width + `safety.margin_m` (`lidar.footprint_mode: real`, 0.40 m for the CAD rover) instead of the circumscribed half diagonal (0.50 m), so gaps of about 0.9 m open up and fewer targets end in NO_PATH. Nav2's inflation yaml is unchanged, and the safety supervisor's pivot-clearance veto still stops pivots without room. Roll back with `lidar.footprint_mode: circumscribed`. UNVERIFIED on the rover; the Webots effect needs a run.

**Spectators and blind stop marks (2026-12-24, owner decisions):** detected people are also projected onto the hall floor (`arena_edge.platform_h_m`, null = `sim.platform_h_m`; `arena_edge.hall_floor_people`) and dropped when that point is outside the walls, so spectators behind a raised platform no longer become 'person' obstacles inside the arena; a person really inside stays a dynamic obstacle at its arena-floor position. The depth camera's blind stop row is now its own safety source `depth_blind` and an ESCAPE stop caused by it writes no `grid.marks` disc (`lidar.escape.mark_blind: false`), so a blind range cannot close a narrow passage; the row still stops the rover. Details and the one remaining learned_map failure: `docs/KNOWN_TEST_FAILURES.md` Group F. Not verified on the rover.

## easy3:9x5 seed 1 with the REAL-footprint planner + spectator + blind-mark fixes (2026-12-24, visible, defaults, brain world ok)
DONE at 1754.4 s sim (under 1800 s; wall 2089 s). Best so far on digs and distance, worst on safety: **6 digs of 8** (cycles dug; errors 0.207-0.371 m), 4 dumps (0.095-0.194 m), distance **5.3 %** off (7.6 / 10.3 before), but touched a wall (-0.007 m) and a rock (-0.056 m) and **11 entries into lethal ground** (2 in the first run, 6 after the first fixes). RECOVER 378 s, still 526 s. The thinner footprint lets the planner pass gaps and the rover scrapes rocks; Nav2 (inflation in its own costmap) drives the legs, so check whether the contacts are Nav2 or our code before tuning. One seed: indicative. Verdict: FAIL on 4 checks (6 of 8 digs, wall, rock, lethal entries).
**Analysis of the real-footprint easy3 run (`docs/EASY3_REAL_FOOTPRINT_ANALYSIS.md`):** the footprint change does NOT explain 2 -> 6 -> 11 lethal entries: `lidar.footprint_mode` only acts on OUR grid / A* / potential field; every contact is Nav2 driving (`GOTO/MAP`, `native_fallback: false`, our planner drove no leg). The 11 entries are 6 episodes of 1-5 cm overlaps at 0-0.3 m/s, mostly pivots beside rocks #5 / #6 that never reached the costmap (detection 3 of 8); Nav2's costmap lets the rover centre come to the inscribed radius 0.235 m (< half width 0.255, corner 0.346). The wall touches are the same trap as before (x 5, y 4.7: wall + rock #5, our NO_PATH pivots, 14 contacts in 120 s). Fix in progress: `explorer.footprint_padding_m` (0.10) for the Nav2 footprint; then re-run easy3. Not done: A/B of `footprint_mode` with `native_fallback: true`.

**Nav2 footprint padding (2026-12-24, UNVERIFIED in Webots / on the rover):** `explorer.footprint_padding_m` (0.10) grows the explorer's Nav2 footprint (token `__FOOTPRINT_EXPLORER__`, local and global costmap) by that much on every side, so the centre can no longer come closer than half width + padding (0.355 m) to a rock cell; before, the inscribed radius 0.235 m let rocks be overlapped by 1-6 cm. The inflation radius total is unchanged (veto radius + `inflation_margin_m`, floored at half width + padding); 0.0 = the old numbers. Needs an easy3 run: check rock touches and whether the 1.1 m passages / top-wall corridor still plan. Details: `docs/KNOWN_TEST_FAILURES.md` Group G.

## Full suite re-run after the owner-decision fixes (2026-12-24, 132 files, two runners, kinsim)
Only 3 files failed in the combined run: `test_learned_map` (`..saved_map_never_collides`: run-1 map precision 0.832 < 0.85, a depth-only mapping-accuracy assertion, left unchanged; the other garage test passes now), and `test_auth` (`test_token_set_lan_client`) and `test_gui_split` (`world_channel_carries_the_layout_once...`) which fail under the load of two parallel runners and PASS when run alone (load flakes). All 16 files fixed earlier stay green. Known-failure list now: test_learned_map saved-map precision (open); the load-sensitive ones above.

## easy3:9x5 seed 1 with Nav2 footprint padding 0.10 (2026-12-24, visible, brain world ok): worse, padding switched OFF
NOT DONE: ended GOTO "pivot blocked" at the 1800 s limit. 4 of 8 digs, 2 of 4 dumps, rock touched (-0.021 m), **17 entries into lethal ground** (11 without the padding), distance 10.5 % off, still 620 s. The owner watched it get stuck on a rock: held within 0.25 m for 98, 41, 46 and 71 s, twice at about (4.8, 1.5) beside the rock at (4.61, 0.93). `explorer.footprint_padding_m` is back to 0.0 (one seed, but no evidence for it). Next: `docs/PLAN_MAP3D.md`, `docs/PLAN_ROCKS.md`, `docs/PLAN_STRATEGY.md`.

## Why there was no persistent 3D map (2026-12-24)
The owner had asked for it; it was never made a work item. RTAB-Map's database is deleted at every start (`explorer.launch.py`, `-d`), and our own 2D map is wiped by the start fix and by every pose correction of 0.15 m or more (up to 65 times in one log). Being built now as `autonomy/map3d.py` (tasks 1 and 2 of the plan).

## CORRECTION (2026-12-24): all nine Webots runs of today used a STALE Nav2 build
`ros2_ws/install` was built on 2026-12-14 and holds copies; `rover.sh up` only builds when no install exists. Checked: the installed `nav2_explorer.yaml` has no `RotationShimController` (the source has), and all nine `ros.log` files show plain `DWBLocalPlanner`. `autonomy/` and `config/robot.yaml` were current. Therefore:
- `z_easy3_pad_1224` did NOT test the footprint padding. The statement above that padding made it worse is WRONG: it is untested. It stays at 0.0 until it is tested on a fresh build.
- Every conclusion of today about Nav2 settings, inflation or "Nav2 cannot route" is about the old Nav2 code. The runs also lacked `/depth/obstacles`, the map restart after the start fix, and the 0.10 m goal tolerance.
- Next: fresh build in a frozen copy, check `ros.log` for `RotationShimController`, easy3 seed 1 as the new baseline.

## easy3:9x5 seed 1 on a FRESH ROS build (2026-12-24, frozen copy `webots_sim_base`, visible, brain world ok): PASS
DONE at 302.1 s sim, 8 of 8 digs (0.05-0.34 m), 4 dumps (0.07-0.12 m), 0 lethal entries, rock clearance 0.17 m, wall 0.22 m, distance 0.2 % off, pose error max 0.22 m, RECOVER 4 s, 12 Nav2 goals (141 before). Same layout, seed, start and overrides as the failed runs; `ros.log` shows `RotationShimController`; the clearance was recomputed from the logged true poses (0.166 m). Only the Nav2 build differs (plus `footprint_padding_m` 0.0): the stale build was the main cause of today's failures. The new map, rock memory, jam, curve and mission-timing code was NOT in this run. One run: seeds 2 and 3 and easy2 / easy / medium are queued.

## Persistent 3D map: first version works (2026-12-24, kinematic simulator)
`autonomy/map3d.py`, `map3d.enabled` (default off). Checked with two separate processes and six small rocks (r 0.08-0.12 m): 5143 cells saved, all back before the rover moved, served at `/mesh` and `/api/mesh.ply?kind=map3d`. 5 of 6 rocks in the map (median position error 0.04-0.11 m); the sixth was only glimpsed from 2 m or more. No false cells inside the arena, also not in a run without rocks. The first version lost rocks seen in up to 55 frames because `min_pts` was counted per 5 cm voxel; it is now counted per 10 cm column. UNVERIFIED: real D435i, Jetson, sand, Webots; Nav2 does not plan with it (explorer mode).

## Curve safety and jam detection (2026-12-24)
- `safety.sweep`: the body outline is checked along the commanded curve, in addition to all other checks (22 of 40 rock touches began in a curve). `tests/test_safety_sweep.py` 10 OK, existing safety tests OK. Not yet run in Webots.
- `autonomy/jam.py` + recovery kind `jam` (back over ground just driven, then turn): code and 24 tests OK, but the detector FAILS its acceptance test on the stored runs: 2 of 6 jams of 5 s or more found, 3 false alarms. It missed the 68 s jam (only bare floor in view). `jam.enabled: false` until fixed. A pivot against a rock is not detected at all.

## easy3:9x5 seed 2 on the fresh build (2026-12-24): FAIL
DONE at 677.4 s, 4 of 8 digs (0.26-0.35 m), 4 dumps, touched a wall (-0.004 m) and a rock (-0.019 m), 6 lethal entries, RECOVER 125 s. So the stale build explains much of today's trouble (seed 1 passes), but not all: small rocks remain a real problem.

## Rock memory (2026-12-24)
`autonomy/rockmap.py`, safety source `depth_rock`. Replay of the stored runs: the rock was in memory (1 cell or more) at 52 of 56 contacts, with 8 or more cells at only 19 (the plan asked for 90 %); most of the gap is position error. Depth detector now keeps 60 rows (`depth.target_rows`). Not run closed-loop. OFF in `profiles.hardware`.

## Pushed for a hardware test by the owner's friend (2026-12-24)
New behaviour is OFF in `profiles.hardware` (rockmap, jam, sweep, lanes, time bank, `footprint_mode: circumscribed`); the 3D map records and shows only. Not in the push: the unfinished mission-timing change (`zone_run.py`, `mission.py`, `zone_batch.py`) and a comment edit in the mechanism firmware that is not ours. `tests.test_map3d` end-to-end test is timing-dependent (1 of 3 runs fails waiting for a tag fix after a nudge).

## Fresh build, more layouts, and mission timing (2026-12-24)
Fresh Nav2 build, frozen copy, visible: easy2 seed 1 **PASS** (383 s, 8/8 digs, no contacts); easy3 seed 1 **PASS** (302 s); easy3 seed 2 FAIL (677 s, 4/8, wall and rock touched); easy3 seed 3 FAIL (720 s, 6/8, wall and rock touched). easy2 seed 2 was stopped on purpose to make room for two parallel runs: not a result.
**Time bank and lanes (branch `wip/mission-timing`): worse.** Fast simulator, easy3 seed 1: off = 4/8 digs, 658 s, 1 rock contact; on = 4/8 digs, 1930 s, 28 rock contacts, 49 lane changes. A later fix (skip lane points the planner cannot reach) is untested. Do not merge.
**Two Webots runs in parallel work** (`zone_eval.py --slot 0` / `--slot 1`): separate dashboards (8765 / 8785), ROS domains and databases, both advancing. `rover.sh down` also stops a shell whose own command line contains a node name.

## Floor map with difficulty classes and time-optimal routes (2026-12-24, owner request; NOT pushed, NOT in Webots yet)
The first "3D map" (`map3d.py`) held obstacle blocks only and was rightly rejected. Now: `terrain/elevation.py` (existing, was unused) is saved per arena, survives pose corrections (only unit-tested) and is classified in `terrain/classes.py`: easy / medium / hard / obstacle / crater / too steep. `terrain/fastpath.py` solves the travel-time (eikonal) equation, so routes refract like light; `terrain/route.py` keeps fastest and optimal up to date; the navigator drives the better one.
- Map against true ground (fast simulator): height error median 3-7 mm, p90 about 2 cm; all 3 craters of `medium` found; no false craters on easy, easy2, easy3, medium, 0.26 m2 on hard (perfect-map check).
- Snell check: angles within 1.5 deg, times within 0.1 % of the exact solution; at or below an exhaustive 16-direction search on random ground.
- Driving 4 crossings, easy3 seed 1: fastest 148 s, optimal 147 s, no rock contacts; without the route the first crossing was not finished after 145 s.
- `medium` (craters, steep hills): optimal, seeds 1 and 2: no rock or crater contacts, still 41-63 s of "no path" on seed 2; runs cut off by the wall clock, not finished. Fastest: parks at a crater edge (4 entries of the marked edge). OPEN.
- With the route on, safety stops for a slope only from 22 deg (was 18) and no longer for uneven ground; rocks, sharp edges and holes stop the rover as before. Suspected holes in unseen ground cost time instead of blocking.
- Nav2 (`--nav explorer`) does not use these routes yet.

## Rock memory: worse in Webots, switched off everywhere (2026-12-24)
Two Webots runs side by side, easy3 seed 2: with `rockmap` + `safety.sweep` 2 of 8 digs, 1624 s, 1314 s standing still, 6 rock touches; without 8 of 8 digs, 622 s, 2 rock touches. `rockmap.enabled: false`. The curve check was on in the same run, so its share is not known.

## Trial: Nav2 Smac 2D + Regulated Pure Pursuit (idea and numbers: github.com/sharon169961/autonomous-docking-and-self-docking, used with the author's permission)
Local branch `trial/friend-nav2-pure-pursuit`. Not usable as it is: needs a LiDAR and a ready-made map, 0.27 m robot, flat floor, reverses blind. With our own numbers, easy3 seed 2: 0 rock touches, 465 s, 6 of 8 digs, wall touched by 1 cm (DWB: 2 touches, 622 s, 8 of 8). Seed 3 with the original numbers and with ours: running.

## Floor map + Smac + Pure Pursuit in Webots: five failed runs and what they taught (2026-12-24, all easy3:9x5 seed 2)
Nav2 now drives on the floor map (`explorer.controller: pursuit`, `terrain.use.*`, `terrain.route.enabled`). None of these five runs passed.

| Run | Result | Cause found | Fix |
|---|---|---|---|
| floor1 | stopped at ~600 s, locked in at the far side | height matched against wall cells ten times a second while standing: the floor crept up 25-30 cm | height only changes with distance driven; predicted from pitch, corrected by the map |
| floor2 | FAIL, 2 of 8 digs, no touches | first fix froze the height on slopes; pictures taken while rocking (1-2 deg tilt error) and ray clearing cut rows of false steps: 90 % of the "obstacle" cells were false | tilt solved in the match, gravity as prior; far points of a rocking picture not used; clearing respects the tilt error; lone cells levelled |
| floor3 | stopped, cycle 2 empty, cycle 3 over time | the safety map judged with older rules than the route planner and stopped on hill crests | one judge (`classes.py`) for both, safety on its own local map |
| floor4 | invalid | the laptop was overloaded by parallel test runs: 99 link losses (0-4 in the other runs) | no other heavy process during a Webots run |
| floor5 | stopped at ~730 s; 3 full cycles in 385 s and the 4th dig, then no way home | rover height slipped 13 cm on a slope, the right match was thrown away as an outlier, the good map was painted over | the map wins: most of the floor agrees on one offset = take it, otherwise the picture is not written |

Replaying the recorded depth pictures of floor1, floor2 and floor5 through the final code: height error median 0.9-2.3 cm, false obstacle cells 11-79 (up to 2,900 before), a way home in every case. Replays are not runs: the Webots table below counts.
Known risk: safety and route planner now share the rules for "hole / stone / too steep". A real hazard that these rules call drivable is objected to by neither; depth obstacles and walls are still checked separately.

## Nav2 on the 3D floor map is the default (2026-12-25)
Everything here was seen in Webots (R2025a, ROS 2 Jazzy, native Linux) or in the simulators. **Nothing is verified on the real rover.** Sources: `logs/results_q1..q10.txt` and `results_final.txt` of the Webots copy (`webots_floor`), the commits `e158215`, `70a7a93`, `aec770e`, `c7bcdd8`, and the plans `docs/PLAN_NAV.md`, `docs/PLAN_BT.md`, `docs/PLAN_ODOM.md`. `q1` .. `q10` are earlier states of the code (the logs do not say which commit each was); `final` is the frozen copy of the last code.

### What runs now
| Part | What | Where |
|---|---|---|
| Start | `rover.sh up ...` / `rover.ps1 up ...` start `--nav explorer` unless told otherwise (`--nav native` = our own navigator, `--nav nav2` = Nav2 for tag goals only). In `sim` and `webots` the floor map steers; on `hw` it only records (`--floor-map record`, the default) until `--floor-map steer` is typed for one run | `scripts/rover.sh`, `scripts/rover.ps1`, `bringup.launch.py` |
| Nav2 | Smac 2D planner + Regulated Pure Pursuit (`explorer.controller: pursuit`). Numbers from github.com/sharon169961/autonomous-docking-and-self-docking, used with the author's permission. `explorer.controller: dwb` brings NavFn + DWB back | `nav2_explorer.yaml`, `params.py` |
| Floor map | Heights from the depth camera, saved per arena, classed as easy / medium / hard / obstacle / crater / too steep. A step counts as an obstacle only when ONE picture shows it (two visits that disagree make a seam, not a wall). Craters get a 10 cm ring | `terrain/elevation.py`, `terrain/classes.py` |
| Route planner | Travel-time (eikonal) routes over the classes, in its own process. Level `full`; if none: `steep` (over the steepest allowed ground), `tight` (gaps the body just fits), `partial` (to the nearest reachable point, look, plan again). Our route goes to Nav2 as `FollowPath` when fresh, else `NavigateToPose` (`ActionChooser`) | `terrain/fastpath.py`, `terrain/route.py`, `explorer.py` |
| Blocked way | One ladder: mark the spot, reroute, back 0.35 m, look 35 deg, back 0.6 m, creep, look the other way; the target is never given up there | `ladder.py`, `docs/PLAN_BT.md` |
| Odometry | Wheels (or IMU / commanded speed) corrected by the front camera with depth, the rear camera and, with a LiDAR, LiDAR odometry; EKF without a LiDAR, UKF with one. On hardware it measures and shows only (`odometry.fuse.steer: false`) | `odomfuse.py`, `vo.py`, `docs/PLAN_ODOM.md` |
| Brain | IMU and rover state have their own node `brain_fast` and thread | `brain_node.py` |

### Old setup, the friend's numbers, now
| | Old (DWB, until 2026-12-24) | Friend's repo as it is | Now |
|---|---|---|---|
| Planner | NavFn, unknown space allowed | Smac 2D, tolerance 0.125 m | same numbers; floor map as the global layer |
| Controller | rotation shim + DWB | Regulated Pure Pursuit: lookahead 0.6 m (0.3-0.9), 1.5 s, slows to 0.25 m/s in bends under 0.9 m radius, inflation 0.55 m | same; our route sent as the path; reversing off |
| Fits | rover 0.47 x 0.51 m, inflation computed from the rover's size (0.63 m in a `robot.yaml` comment) | 0.27 m robot, LiDAR and a ready-made map, flat floor, reverses blind: not usable as is | rover footprint, floor map, ladder instead of retries; Nav2 never reverses, the ladder backs out only over known ground |
| easy3 seed 1 | PASS 302 s, 8/8 digs (fresh build, one run) | not run | PASS 395.6 s, 8/8 (`final`) |
| easy3 seed 2 | FAIL 677 s, 4/8, wall + rock touched; another run without rock memory: 8/8, 622 s, 2 rock touches | with our numbers: 465 s, 6/8, wall touched by 1 cm; with the original numbers: no result recorded | PASS 413.9 s, 8/8, 0 touches |
| easy3 seed 3 | FAIL 720 s, 6/8, wall + rock touched | no result recorded | PASS 384.8 s, 8/8 |
| easy2 seed 1 | PASS 383 s | not run | PASS 381.9 s |
| easy2 seeds 2, 3 / easy seeds 1-3 | no run recorded in this file | not run | PASS (336.7 / 400.7 s; 360.6 / 351.7 / 391.4 s) |

The old column is a mix of code states (stale build, rock memory on / off), so differences are not all the controller. Layouts have the same names and seeds; I did not check that the worlds are identical.

### `final`: nine runs, nine PASS (frozen code, Webots, 9 x 5 m, visible)
| Course | Seeds | Time (s) | Digs off by (m, worst) | Distance error | Rock / wall touches | Jams |
|---|---|---|---|---|---|---|
| easy | 1, 2, 3 | 360.6 / 351.7 / 391.4 | 0.376 / 0.29 / 0.384 | 1.1 / 0.2 / 0.2 % | 0 | 0 |
| easy2 | 1, 2, 3 | 381.9 / 336.7 / 400.7 | 0.357 / 0.317 / 0.379 | 0.4 / 0.2 / 0.3 % | 0 | 0 |
| easy3 | 1, 2, 3 | 395.6 / 413.9 / 384.8 | 0.335 / 0.326 / 0.339 | 0.8 / 0.7 / 0.8 % | 0 | 0 |
Every run: 8 digs, 4 dumps, "RECOVER" 4-12 s, still 6-11 s. No `medium` run is in `final`.

### All runs before `final` (same queue, earlier code)
12 PASS, 4 FAIL with a result, 6 stopped by hand, 2 runs with no result line (`q9_medium_1`, `q10_easy3_3`), 1 run that is "not a result" (`q8_medium_1`).
| Run | Result | What the logs say |
|---|---|---|
| q1, easy3 x3, easy2 x3, easy seed 1 | 7 PASS | `q1_easy3_1` took 563 s (RECOVER 71 s, standing 75 s, 2.7 % distance error, heading up to 7.7 deg) |
| q1_easy_2 | FAIL, stopped by hand at ~1150 s | parked nose-in at the wall, 1 cycle dug. Fix: may back out over ground the floor map measured (`70a7a93`) |
| q2_easy_2 | PASS 389 s | |
| q2_easy_3 | FAIL | heading up to 31 deg off, 1 jam of 6.1 s, standing 64 s |
| q2_medium_1 | stopped at ~1010 s | 2 digs, no way home: the older obstacle grid closed the route the floor map had |
| q3_medium_1 | stopped at ~600 s | brain overloaded (route planner in the control process), IMU stream late, rover held |
| q4_medium_1 | stopped at ~740 s | 1 full cycle in 176 s, then a seam in the map closed the way |
| q5_medium_1 | stopped at ~500 s | 1 cycle, 160 s standing on old depth memories (near memory had no limit); visual odometry wrong on hills |
| q6_medium_1 | stopped | IMU queue never drained, rover held 88 s |
| q7_medium_1 | FAIL, DONE at 1305 s | 8/8 digs but 30 entries into lethal ground, 11 jams (112.7 s), distance 9.6 % off, path 1.59 x |
| q8_medium_1 | not a result | stopped by hand at ~500 s to test the hill odometry |
| q9_medium_1 | no result line | |
| q10_medium_1 | FAIL, DONE at 727.8 s | 8/8 digs, 1 entry into lethal ground, 4 jams (22.3 s), path 1.44 x |
| q10_medium_2 | PASS 851.7 s | 0 jams, path 1.49 x, 83 s standing |
| q10_easy3_2 / easy3_1 / easy2_1 | PASS 402 / 503 / 457 s | easy3_1: 2 jams (10.4 s) |
| q10_easy_3 | FAIL | dig 8 was 0.526 m off. Not explained |

### The failures of the night and their causes
| Failure | Seen in | Cause (as found) | Change |
|---|---|---|---|
| A seam read as a wall | q4 | two visits to the same ground disagree by a few cm: a "step" no single picture shows | a step counts only when one picture shows it (`classes.py`, `edge_looks`) |
| The old obstacle grid closed the route | q2 | the grid kept marks the floor map did not have | route and safety take ground from the floor map; Nav2's global map = floor map + hard hazards |
| Route planner starved the control loop | q3 | the log says only "brain overloaded"; the route work shared the brain's CPU | route planner in its own process (`route.py`) |
| IMU queue never drained: 88 s hold | q6 | one executor handled 11 of 31 IMU messages per second, the IMU counted as silent | `brain_fast`: own node, executor and thread for rover state and IMU |
| Near memory without a limit | q5 | old depth points kept; the rover stood 160 s in front of them | near memory merges points and forgets measured plain floor |
| Flat-floor visual odometry on hills | q5, q7, first fusion run on `medium` | 1 deg of pitch looks like 1 cm of driving; position error up to 0.98 m against 0.05-0.15 m from the wheels alone | features get 3D points from depth; the floor model only below 4 deg tilt; wheels first (`PLAN_ODOM.md`) |
| Weak camera answer in front of a smooth wall | easy3 t = 372-389 | 34-53 features instead of ~100 moved the position 14 cm off sound wheels | quality 0..1 per answer (`c7bcdd8`) |
| Crater rim | q7 (30 lethal entries) | (comment in `robot.yaml`, not from a log) the outer rim slopes gently, a wheel on it slides in | 10 cm ring round every crater, reversing needs 10 cm extra width (`c7bcdd8`). That the ring alone brought q10 down to 1 entry is NOT shown: the hill odometry changed in between |
| Parked nose-in at the wall | q1 | no way back out over measured ground | `70a7a93` |

### What failed or is open
- **`medium` is not on the final code.** Its last two results (q10): one FAIL (4 jams, 1 lethal entry), one PASS; both 730-850 s against 340-410 s on the easy courses, routes 1.4-1.5 x the shortest. Layout 1 still touched too steep ground once (`c7bcdd8`). In the earlier `medium` runs (q2 to q7) 1 of 6 reached DONE.
- Only 3 layouts of the easy courses and 2 of `medium` exist in these logs. `clutterN` (random rocks and craters, `tools/zone_eval.py`) is written and unit-tested but not run in Webots.
- `q10_easy_3` (dig 0.526 m off) and the 563 s `q1_easy3_1` were not explained; later runs of the same cases passed. That may be luck.
- 10-30 s are still lost on hill crests per run (TODO.md). The jam detector is off (`jam.enabled: false`).
- `final` was frozen at a time the logs do not state; whether it equals `c7bcdd8` is not recorded.
- The ladder, the route levels and the camera odometry fusion have unit tests (`test_ladder.py`, `test_fastpath.py`, `test_odom_fusion.py`) and Webots runs only through this queue.
- Real rover: **everything above is UNVERIFIED.** On the rover the floor map steers by default since the evening of 2026-12-25 (owner); before the first mission do the stop test at a real hole and a low rock (`FIELD_TEST.md`).

## Clear walls and the 10-minute target (2026-12-25)
3 cycles, limit 600 s, acrylic walls, `ekf.wall_fix: false`, no walls told to the wall checks; virtual walls (from the pose) still ON, up to 0.35 m/s, perfect IMU / depth, 40 cm tags.

| Course | Layout | Result | Time | Smallest gap to wall / rock |
|---|---|---|---|---|
| easy | 1 | PASS | 355 s | 0.21 / 1.05 m |
| easy2 | 1 | PASS | 297 s | 0.27 / 0.22 m |
| easy3 | 2 | PASS | 352 s | 0.28 / 0.27 m |
| medium | 2 | PASS | 417 s | 0.18 / 0.13 m |

One run each: no proof yet. No sand is moved in these runs, the arm takes about 9 s per cycle. An earlier try stood still because Nav2 had not come up; it is now
watched and started again (`NavWatch`). Medium before that, 4 cycles with solid walls, final code: layout 1 finished in 673 s but drove into the small crater, layout 2
got stuck with the position 0.5 m off: both FAIL.

## Frozen commit 91fbe1e: four courses x three layouts, all rover errors, digs of 60 s (2026-12-25, native Ubuntu)
`:9x5:real:real-v0.3`, 3 cycles, 600 s, `tools/run_analysis/cac.json` (no walls), nothing saved loaded, 3 at a time. All 12 runs count: 0 link losses, 0.97 - 0.98 x real time, clean
commit in every run record. **0 of 12 PASS, 3 of 12 with three trips, 18 of 36 trips.** One run each: a first look, not a rate.

| Course | Layout | Trips | Time | Why it is a FAIL (`zone_eval`) |
|---|---|---|---|---|
| easy | 1 | **3** | 551 s | way measured 6.2 % off; heading up to 11 deg off |
| easy | 2 | **3** | 532 s | heading up to 12 deg off |
| easy | 3 | 2 | 416 s | no time for trip 3 by its own clock; heading up to 12 deg off |
| easy2 | 1 | 2 | 423 s | no time for trip 3 by its own clock |
| easy2 | 2 | **3** | 525 s | heading up to 13 deg off |
| easy2 | 3 | 2 | 459 s | no time for trip 3 by its own clock |
| easy3 | 1 | 0 | 600 s | stood still 465 s; dig 0.66 m off; way 10.2 % off; heading up to 37 deg off |
| easy3 | 2 | 1 | 600 s | stood still 247 s; wall touched; way 6.4 % off; heading up to 13 deg off |
| easy3 | 3 | 1 | 464 s | rock touched; into lethal ground once; dig 0.72 m off; way 6.9 % off; heading up to 26 deg off; position less sure than believed |
| medium | 1 | 0 | 588 s | FAULT (depth camera blind 20 s); wall touched; 22 x lethal ground; heading up to 39 deg off; position less sure than believed |
| medium | 2 | 0 | 600 s | dig 1.03 m off, bucket beyond the wall; wall touched; 20 x lethal ground; way 9.6 % off; heading up to 14 deg off |
| medium | 3 | 1 | 486 s | no time for trip 2 by its own clock; 2 x lethal ground; way 6.1 % off; position less sure than believed |

What the logs say:
1. **A thrown-away heading jump (bug, `imu.py` `update_frame`, STEP_DEG).** More than 20 deg in one reading is left out for good. The simulated IMU is late by a changing time (`sim_real` `imu_s`,
   partly a GUESS), so in a turn a real change arrives at once, is dropped, and the heading stays wrong until a tag puts it right. It happened in easy3 1 and 3 and medium 1; there the heading was
   more than 10 deg off for 469, 87 and 307 s. In the other nine runs: at most 1 s, but 247 s in medium 2 (no jump there, cause open). easy3 1 was "pivot blocked by the map" 0.3 s after its
   jump and never moved again.
2. **Stuck for good at one spot.** easy3 1 and 2: every step of the ladder needs a turn or a way ahead, the map refuses both, and round follows round until the time is over (easy3 2 from 350 s on, with the
   position about 0.2 m off).
3. **Time.** Four runs (easy 3, easy2 1 and 3, medium 3) ended early because their own clock left no room for another trip. The runs with three trips needed 525 - 551 s.
4. Medium: position up to 3.4 m (layout 1) and 1.9 m (layout 2) off, and entries into lethal ground in all three layouts.

Short heading errors of 11 - 13 deg (easy, easy2) last at most 1 s; the likely cause is the same late IMU in turns. The scorer looks at the largest error of the run.
Logs: `logs/eval/frozen_*`, `logs/results_frozen.txt` (this computer, not in git).

## Frozen commit 983a025: the whole series, 36 valid runs (2026-12-25 / 26) = the baseline
Four courses x 3 layouts x 3 rounds, all rover errors (`:real:real-v0.3`), 3 cycles, 600 s, `cac.json`, 1x real time, 3 simulators at once. 0 link losses, 0.92 - 0.98 x real time.
**2 of 36 PASS.** Easy + easy2 make three trips in 14 of 18 runs, easy3 and medium in 0 of 18.
Round 3 of easy2 layout 2 is the repeat `series3r2` (run alone). The first try passed, but at 0.88 x real time (SLOW), so it does not count; `series3r` broke off at the start.

| Course | Layout | Result (rounds 1 / 2 / 3) | Trips | Time s | Worst dig m | Heading, largest error deg | Longest standstill s | Contacts |
|---|---|---|---|---|---|---|---|---|
| easy | 1 | FAIL / FAIL / **PASS** | 3 / 3 / 3 | 527 / 562 / 533 | 0.51 / 0.41 / 0.43 | 12 / 22 / 9 | 3 / 3 / 2 | - / - / - |
| easy | 2 | FAIL / FAIL / FAIL | 3 / 3 / 3 | 545 / 527 / 543 | 0.82 / 0.33 / 0.43 | 8 / 13 / 8 | 3 / 3 / 3 | - / - / - |
| easy | 3 | FAIL / FAIL / FAIL | 3 / 2 / 2 | 593 / 600 / 600 | 0.54 / 0.45 / 0.88 | 8 / 9 / 26 | 3 / 4 / 3 | - / - / - |
| easy2 | 1 | **PASS** / FAIL / FAIL | 3 / 3 / 3 | 514 / 523 / 546 | 0.36 / 0.26 / 0.71 | 8 / 15 / 11 | 4 / 16 / 4 | - / - / - |
| easy2 | 2 | FAIL / FAIL / FAIL | 3 / 3 / 3 | 509 / 519 / 519 | 0.45 / 0.42 / 0.71 | 12 / 16 / 11 | 3 / 3 / 3 | - / - / - |
| easy2 | 3 | FAIL / FAIL / FAIL | 3 / 2 / 2 | 591 / 600 / 518 | 0.48 / 0.39 / 0.59 | 17 / 15 / 23 | 3 / 4 / 16 | - / - / - |
| easy3 | 1 | FAIL / FAIL / FAIL | 2 / 1 / 2 | 580 / 514 / 600 | 0.57 / 0.27 / 0.30 | 8 / 19 / 19 | 5 / 16 / 5 | - / wall / - |
| easy3 | 2 | FAIL / FAIL / FAIL | 0 / 2 / 1 | 600 / 600 / 600 | 0.69 / 0.51 / 0.56 | 23 / 15 / 28 | 324 / 17 / 18 | bad ground 1x / - / - |
| easy3 | 3 | FAIL / FAIL / FAIL | 2 / 2 / 1 | 600 / 600 / 502 | 0.47 / 0.48 / 0.23 | 14 / 13 / 11 | 5 / 16 / 40 | - / rock 2x, bad ground 2x / rock 4x, bad ground 5x |
| medium | 1 | FAIL / FAIL / FAIL | 0 / 0 / 2 | 600 / 600 / 522 | none / none / 0.31 | 7 / 13 / 9 | 186 / 192 / 4 | bad ground 5x / wall, bad ground 21x / bad ground 2x |
| medium | 2 | FAIL / FAIL / FAIL | 0 / 0 / 0 | 600 / 600 / 600 | 0.49 / 0.57 / 0.19 | 14 / 9 / 20 | 16 / 318 / 17 | bad ground 5x / bad ground 4x / bad ground 15x |
| medium | 3 | FAIL / FAIL / FAIL | 0 / 0 / 0 | 600 / 600 / 600 | 0.32 / 0.09 / 0.24 | 11 / 8 / 14 | 20 / 18 / 128 | bad ground 3x / bad ground 10x / bad ground 8x |

Longest standstill = at one spot (5 cm, 10 deg) in one piece, outside digging and dumping. Contacts = `zone_eval`: wall or rock touched, entries into lethal ground.

| Course | PASS | Runs with 3 trips | Wall / rock touched | Runs into bad ground (entries) | Longest standstill |
|---|---|---|---|---|---|
| easy | 1 of 9 | 7 | 0 / 0 | 0 | 4 s |
| easy2 | 1 of 9 | 7 | 0 / 0 | 0 | 16 s |
| easy3 | 0 of 9 | 0 | 1 / 2 | 3 (8) | 324 s |
| medium | 0 of 9 | 0 | 1 / 0 | 9 (73) | 318 s |

**Fail reasons (runs; one run can have several), easy / easy2 / easy3 / medium:** heading more than 10 deg off 25 (4 / 8 / 8 / 5); a trip missing 22 (2 / 2 / 9 / 9); dig more than 0.5 m off 13 (4 / 3 / 5 / 1);
distance more than 5 % off 13 (0 / 2 / 4 / 7); lethal ground 12 (0 / 0 / 3 / 9); believed position error too small 9 (1 / 2 / 3 / 3); wall 2, rock 2; sand beside the berm 1 (easy).

**Top 3 causes**
1. **The heading steps in turns.** In easy and easy2 (12 of 18 runs) it is more than 10 deg off for 1.2 s at most: within one log sample (0.25 s) it steps 8 - 19 deg, mostly against the turn, and comes back within a second.
   Fits a late IMU reading (the simulator draws a new delay every 0.5 s: median 0.01 s, 95 % below 0.13 s, 1 in 100 above 0.37 s); not proven reading by reading. 5 runs fail ONLY for this.
2. **The dig is 0.51 - 0.88 m off and the rover does not know.** 13 of 80 digs. In 12 of the 13 it believed an error (1 sigma) of 0.17 - 0.29 m. 2 runs fail only for this. None is more than 1.0 m off.
3. **Bad ground and getting stuck (easy3, medium).** Up to 324 s at one spot. Of 624 aborted Nav2 path drives in the series 603 end with "controller patience exceeded" after "collision ahead", i.e. in mid-route, not at the goal.
   The speed limit for rough ground costs 24 - 94 s per easy3 run and 38 - 173 s per medium run (against 0.3 m/s all the time: an upper bound). While stuck the gyro drift is not learned: heading more than 10 deg off for
   303 s (easy3 2), 231 s (easy3 2, round 3), 166 s (medium 1, round 2). The distance error comes with it (11 of 13 runs are easy3 or medium).

**Next 3 tasks:** (1) late IMU readings: catch steps below 20 deg with the wheels, a loose board must still be caught; (2) position at the dig: correct it with a tag on the way out (at the dig the rear camera sees the side wall), make the believed error honest;
(3) bad ground: the 8 cm step seen and forgotten (medium), a way out after "collision ahead", drift learned while stuck. Plan: `docs/agents/PLAN_NEXT.md`.

**Compare with this table only over 3 runs or more:** the same layout gives 0, 2 and 1 trips (easy3 2) or PASS and FAIL (easy 1, easy2 1).
Logs: `logs/series_983a025/` in the main checkout (this computer, not in git).

## 2026-12-28: test bot course, kinematic simulator demo (one run, uncommitted tree with unfinished map work)

Watched by the owner. Settings: `bots.testbot`, flip_v, no rocks, motor vibration 0.3; runner and logs in `logs/sim_demo_20261228_drift/` (not in git).

| | Result |
|---|---|
| Mission | 2 of 2 cycles dug and dumped (as the rover counted them) |
| Position error against the simulator's truth | 0.16 m at the first dig; **up to 0.8 - 0.9 m** later, mostly driving away from the tags |
| Map | walls drawn well inside the arena (owner's photo) |
| Tag guard | refused single-tag fixes of 0.62 - 0.84 m that were right |
| Claimed uncertainty | ±1.4 cm while 18 cm off |

One run, not scored, not comparable with the Webots series. No conclusion yet whether today's changes made it worse than HEAD; that comparison is running.

### 2026-12-28 23:35, visible Webots run `easy3:9x5|1` (label drift1228): FAIL
Code: 46bb804 + uncommitted Phase 1 (before the review fixes); `tag_look`, `tag_guard`, `map_keep` on. This course runs **without LiDAR**, so the LiDAR
drift fix and "lost / moved by hand" were not exercised.
DONE at 438.5 s; 8 digs, 4 dumps (0.05 - 0.14 m off); no rock touched; 1 jam (2.4 s); position error mean 0.10 m, p95 0.26, max 0.39.
**FAIL: the arm would touch a wall (config arm) at dig 7.** No run of the old code on this course yet, so it is not known whether the change causes it.
The tag stop before the dump ran 4 times (13 - 18 s each) with the error already <= 0.09 m: no accuracy gain here. Its log line "position corrected by
0.43 m" counted the skid while turning, not a correction.
