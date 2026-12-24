# Plan: parallel simulations and mission strategy (2026-12-24, plan only, nothing implemented)

Data: the 9 zone runs `logs/eval/z_*_1224` (seed 1, 4 cycles), their brain logs `logs/20261224_*_stage6_webots.jsonl` (file names are UTC), and two kinsim trials run from a scratch script.
All times are simulated seconds unless marked wall. "Unverified" marks everything not measured.

## 0. Read first: today's ROS runs used an old Nav2 build

`ros2_ws/install` was last built on 2026-12-14. The nodes and the Nav2 config are COPIES made by `colcon build` (`scripts/rover.sh:185`, no symlink install), and `rover.sh up` builds only when no install exists (`rover.sh:287`).

Proof: all 9 `ros.log` files say `Created controller : FollowPath of type dwb_core::DWBLocalPlanner`; the source has had `RotationShimController` since commit 2527b2e (2026-12-23). So none of the 9 runs had:

| In the source, not in the runs | Likely effect |
|---|---|
| Footprint padding 0.10 m (`params.py`) | `z_easy3_pad_1224` did not test padding at all |
| `/depth/obstacles` (height above local ground); the runs used raw `/depth/points` | Hills were walls for Nav2, a candidate for the "no path" failures |
| Restart of RTAB-Map and the costmaps after the start fix (`brain_node._restart_maps`) | Nav2's map kept the pose from before the fix |
| Rotation shim | Twitching when the path starts behind the rover |
| Goal tolerance 0.10 (was 0.15; our dump arrival is 0.12) | "Nav2 reached its goal but ours is still out of tolerance" recoveries |
| Inflation from config (was fixed 0.45), goal timeout 1000 ms (was 20) | Paths closer to rocks, lost goals |

`autonomy/` and `config/robot.yaml` are read from the source folder, so our own code WAS current.

**Do now, with no run active:** `bash scripts/rover.sh build` in WSL, check that `ros.log` says `RotationShimController`, then run easy3 seed 1 again as the new baseline. Conclusions about Nav2 settings from today's runs do not hold. The strategy gains below are upper bounds until that baseline exists.

## 1. Parallel simulations

### 1.1 What stops two runs today

| Conflict | Where | Effect |
|---|---|---|
| Dashboard port 8765 | `zone_eval.py:341`; `brain_node._start_dashboard` only warns when the port is taken | Run 2 polls run 1's brain and can send it Start. Results mix silently |
| Link ports 8780-8783 | `robot.yaml:1530`, `roslink.py:26`; a new connection replaces the old one (`roslink.py:184`) | Controller 2 can take over run 1's nodes |
| ROS domain always 42 | `rover.sh:33`; `brain_env` (`zone_eval.py:314`) does not pass it into WSL | `/cmd_vel`, `/tf`, `/map` of both runs mix |
| pids file | `rover.sh:35-36`; `up` stops the groups recorded there (`:293-299`) | Starting run 2 kills run 1 |
| Name-pattern kills | `rover.sh:39-56`, `:395` | One `down` kills every run |
| `webots.pid` | `rover.sh:236`, `:385` | `down` can stop a Webots started through `rover.ps1` |
| Brain log folder | `CATERPILLAR_LOG_DIR` is sent (`zone_eval.py:316`), only the Webots controller reads it; `app.py:353` uses `logs/` | Logs mixed; two starts in the same second share a file. Also why earlier analyses found no brain events |

No conflict: the RTAB-Map database (one per run, `zone_eval.py:316`), Webots temp, config and data folders (`webots_launch.py:167`, `:194`), Nav2 parameter files (`mkdtemp`, `params.py`). `data_ros/webots` is shared, but these runs do not autosave or load a map.
Webots' own port 1234 is not set by us. Webots should pick the next free one (unverified), so the slot sets it.

### 1.2 Minimal change: run slot N (0 = exactly as today)

| Item | Slot N |
|---|---|
| Dashboard | 8765 + 20 N |
| Link ports | 8780..8783 + 20 N |
| `ROS_DOMAIN_ID` | 42 + N |
| Webots `--port` | 1234 + 10 N |
| `RUN_DIR`, `webots.pid` | suffix `_slotN` when N > 0 |
| Kill rule | only processes whose environment has the same `CATERPILLAR_SLOT` (unset = 0) |

Ports go in through the overrides JSON that the brain and the Webots controller already share, so both sides stay on one config. No launch file changes.

### 1.3 Capacity

Measured during the padding run:
- CPU about 20 % of 16 threads. The brain alone uses 1.09 cores (one Python process); WSL load 1.4.
- WSL 1.7 GB used of its 12 GB. Webots 0.6 GB and its controller 1.2 GB private memory, but only about 0.25 GB of that resident.
- 3.0-4.6 GB free on Windows WITH the run active.

| Setup | Verdict |
|---|---|
| 2 ROS + Webots runs | Realistic when at least 4 GB is free after the first one is up. Must pass the A/A test (task A) |
| 3 or more | No: memory, and three single-thread-bound brains |

**Speed:** seven of the nine runs went at 0.66-0.68x real time with the CPU mostly idle, so pacing looks like the limit, not computing. Hypothesis (unverified): the 32 ms world step is rounded up to three 15.6 ms Windows timer ticks (47 ms = 0.68x). Test: `--mode=fast` for the ROS run; the controller already holds itself to the wall clock (`run_io_server` in `caterpillar_controller.py`). If it works, 1800 s takes 30 instead of 45 minutes. Risk: the brain needs more CPU per wall second, so check its tick time (now 14-20 ms of a 50 ms budget).

### 1.4 Cheap parallel work

| Method | Cost | Proves | Cannot prove |
|---|---|---|---|
| **kinsim batch** (native navigation, depth, terrain, no ROS) | 1.6x real time per process, measured with two at once beside the Webots run. 4-6 processes should fit (unverified) | Mission logic, time bank, lanes, route replay, recovery loops, statistics over many seeds | Nav2, RTAB-Map, ROS timing, real contact and slip |
| **Native Webots, lockstep** (`terrain_eval.py --webots`, one `--port` per process) | About 0.5x real time (`robot.yaml:1159`): NOT faster than a ROS run, but CPU load does not change the result | Our navigation with Webots physics and depth | Nav2, RTAB-Map, link delays |
| **ROS + Webots, 2 slots** | 0.67x each | The complete stack | Anything, if the A/A test fails |

The kinsim trials show the batch is useful: easy gave 8 of 8 digs in 347 s; **easy3 gave 4 of 8 digs, two empty cycles and a rock touch in 658 s (404 s wall)**, the same failure as Webots, without Nav2. One seed each.

## 2. Mission strategy

### 2.1 Where time and digs go

Lost digs: 28 of 72 in 9 runs. 26 come from 13 cycles where OUR rule sent the rover to dump empty; 2 belong to a cycle never reached.

1. **The rule gives up early.** `zone_run.py:258-263` and `no_more_tries` (`:421-425`) end the dig leg after 60 s without progress or a second "no path". In 12 of 13 cases at least 699 of the 1800 s were left. Easy ended at 549 s with 2 digs missing. This also breaks the owner's "never give up a target".
2. **The point was not blocked, the way was.** In 12 of 13 cases the rover was 3.5 m or more from the dig point. Moving the point 0.25 m (`zone_run.py:369-383`) cannot help there.
3. **The way back is the big loss on easy3.** After the first trip, outbound legs that arrived took a median of 55 s. The 7 return legs that arrived took 281-651 s, mean 444 s; five more never arrived.
4. **A good lane exists and is not reused.** Nearly every fast easy3 outbound leg crossed x = 4.5 at y 1.4-1.7 and x = 6.0 at y 1.0-1.4. Returns tried y 2-3.6 and crossed x = 6 up to 11 times.
5. **The same spot is tried again.** 66 "no path" recoveries came within 0.35 m and 60 s of the previous one: 1381 s in 8 runs (padding run not counted).
6. **Most standing still is short-term depth memory** (`depth_mem`): 1624 s of "obstacle ahead" in 5 easy3 runs. For 547 s of it (34 %) there was no true rock or wall within 0.8 m ahead. Hills were not counted, so part of this may be justified.

### 2.2 What already exists

- `RETRACE` (`core.py:1666`, `navigator.py:1217`): follows our breadcrumbs, only to find a lost TAG. Zone legs never use it. Its follower can be reused.
- `core.trail` (`core.py:2152`): used only to allow short reverses (`rear_on_trail`).
- Alternative stand-off poses (`recovery.py:_m_no_path`): tags only, not zone points.
- Cycle limit 400 s with a way-back reserve (`zone_run.py:257-263`): per cycle; unused time is not passed on.
- Re-queueing failed targets (`mission.py:379`): zone steps bypass it (`zone_run.on_skip`).
- Pass-through waypoints and inserting a step before a leg (`zone_run.py:126-131`): enough to build lanes.

### 2.3 Proposals, by value

| # | Idea | Gain from the data (upper bound) |
|---|---|---|
| S1 | **Time bank.** One clock for the run. An empty dump is allowed only when the remaining time is needed for the remaining dumps | The 26 digs lost to the rule become reachable |
| S2 | **Give up the lane, not the target.** "No path" more than 2 m from the point bans that lane for the leg and goes through another one (south, middle, north) | Works with S1 on the same 13 cycles; most of the 1381 s of repeats |
| S3 | **Proven route.** Record each leg that arrived, cut out its loops, drive it again, in reverse order for the way back (nose first) | At 60 s per leg after a proven one: 511, 991, 274 and 973 s on four easy3 runs, 89-179 s on easy. 12 of the 28 lost digs had a proven way out available |
| S4 | **Last 0.5 m driven by our navigator**, not Nav2 | 0-69 s per run; the rebuild may already fix it |

**Not worth doing now:**
- Choosing between dig or dump approach poses: 0 of 13 failures happened within 2 m of the dig point.
- More than 2 scoops per trip to make up lost ones: a scoop costs only 4-16 s on site, but whether the bin holds it and the rules allow it is an owner decision.

**Limits of S3:**
- A proven route is not proven clear. In truth, 3 of the 17 loop-free easy3 tracks touched a rock (-0.063 to 0.000 m). Live safety stays on, and a route that gets stopped is dropped.
- The pose differed between passes by 0.03-0.21 m (median) and up to 0.44 m (90th percentile), worst without encoders. The real rover has `USE_ENCODERS=false`, so replay is allowed only while the pose error is small.
- It needs one success first: 14 of the 28 lost digs came before any proven route. S1 and S2 cover those.

## 3. Tasks

**Step 0 (one person, first):** rebuild (section 0), then add ALL keys below to `config/robot.yaml` in one commit. After that no task edits `robot.yaml`, and the tasks share no files.

```yaml
mission.zones.limits:
  run_s: 1800.0            # whole mission; empty dump only when the rest is needed for the way back
  bank: true               # false = the old per-cycle rules
  leg_reserve_s: 90.0      # planned time per remaining dump leg
  dump_reserve_s: 15.0     # planned time per remaining dump
mission.zones.lanes:
  enabled: true
  offsets_m: [0.0, -1.2, 1.2]   # sideways from the line dump -> dig, at its middle; clipped to the arena
  wall_m: 0.8              # a lane point stays this far from a known wall
  tol_m: 0.5
  far_m: 2.0               # failure farther from the target than this = the lane is bad, not the target
route:
  enabled: false           # on after the acceptance test
  step_m: 0.10
  join_m: 0.15             # loop cutting: driven points this close count as connected
  max_std_m: 0.25          # no replay with a worse position
  blocked_s: 3.0           # stopped this long on the route = drop it for this leg
  handover_m: 0.6          # the normal approach takes over this close to the goal
  start_max_m: 0.8         # the route must begin this close to the rover
  keep: 3
zone_eval:
  slot_port_step: 20
  slot_webots_step: 10
  slot_min_free_mb: 4000
```

### Task A: time bank and lanes (S1 + S2). Highest value
- **Files:** `autonomy/zone_run.py`, `autonomy/mission.py`, new `tests/test_zone_bank.py`.
- **Functions:**
  - `ZoneRun.time_left(t)` and `ZoneRun.reserve_s()`: every remaining dump leg + dump. Manual and link-lost time COUNTS here, because the competition clock runs.
  - `tick`: with `bank` on, the `stuck_s`, `far_stall_s` and `cycle_s` limits change the lane; only `time_left < reserve_s` calls `go_dump`.
  - `no_more_tries` / `on_skip`: far from the target -> `_next_lane()`, which inserts a pass-through `goto_waypoint` (`phase` unchanged, `via: true`) before the leg. Near the target -> today's 0.25 m shift. All lanes used -> start the list again, never give up.
  - Same rule for the dump leg, instead of `dump_tries` ending the cycle.
  - `tick` and `on_skip` must treat a `via` step as part of its leg: no arrival at the dig point, no new cycle clock.
- **Tests:** far failure changes the lane and leaves the dig point alone; near failure shifts the point; no empty dump while the bank has time; empty dump when it has not; lanes start again; lane points stay inside the arena; `bank: false` behaves as before; existing `test_zone_mission`, `test_zone_pose`, `test_fsm`, `test_recovery` pass.
- **Accept:** kinsim easy3, 10 seeds: at least 7 of 8 digs on average (seed 1 today: 4), 4 dumps in every run, no run over 1800 s, no more rock contacts than before.

### Task B: proven route (S3)
- **Files:** new `autonomy/route_memory.py`, `autonomy/navigator.py`, `autonomy/core.py`, `autonomy/fsm_spec.py`, new `tests/test_route_memory.py`.
- **Functions:**
  - `RouteMemory.update(t, pose, std, blocked, target, state)`: records; stores the track when the mission goes GOTO -> SETTLE at a dig or dump waypoint; deletes it when the pose jumps more than 0.3 m.
  - `RouteMemory.get(start, goal)`: same or reversed direction, loops cut, fewest stops first.
  - `Navigator._follow_route`: new node `ROUTE`, asked in `_approach` BEFORE `_delegate`. Uses `PathFollower.step(..., grid=c.grid)` and turns towards the route first. Forward only.
  - Blocked for `blocked_s`, pose too poor, or no room to turn -> drop the route for this leg and continue as today.
  - Add the `ROUTE` node and edges to `fsm_spec.py`, or `test_fsm` fails.
- **Safety:** output goes through `SafetySupervisor` like any navigator command. The core already cancels the Nav2 goal when the navigator stops delegating (`core.py:2013`).
- **Tests:** loop cutting; reversed route; rejected on pose jump or bad std; blocked -> dropped and Nav2 or A* takes over; v never negative; off = commands identical to today.
- **Accept:** kinsim easy3, 10 seeds, on against off: median leg after a proven one at most 90 s, no more contacts. Then one easy3 Webots run after the rebuild: mean return leg under 120 s.

### Task C: run slots and stale-build check
- **Files:** `tools/zone_eval.py`, `scripts/rover.sh`, `autonomy/app.py` (one line), new `tests/test_zone_slots.py`.
- **Functions:**
  - `zone_eval`: `--slot N`; `slot_overrides(n)` merged into `ov` before both the brain and `WebotsRun` get it; `port` read from `ov`; Webots `--port` through `WebotsRun(rc=...)`.
  - `brain_env(text, tmp, slot)` also passes `ROS_DOMAIN_ID` and `CATERPILLAR_SLOT` through `WSLENV`. `down` (`zone_eval.py:413`) must get the same environment; today it gets none.
  - Refuse to start when a slot port is in use or memory is below `slot_min_free_mb`.
  - `rover.sh`: slot suffix for `RUN_DIR` and `WEBOTS_PID_FILE`; replace the `pkill` loop by pids whose `/proc/<pid>/environ` has the same slot; same filter in `status`.
  - `rover.sh up`: stop with a clear message when the package source differs from `install/` (compare contents, ignore CR).
  - `app.py:353`: `log_dir or os.environ.get("CATERPILLAR_LOG_DIR") or ROOT/logs`.
- **Tests:** slot 0 changes nothing; slots 0-2 share no port; both sides get the same ports; WSLENV holds all variables; `bash -n scripts/rover.sh`.
- **Accept:** (1) `down` in slot 1 leaves slot 0 running. (2) A/A test: easy seed 1 alone, then twice in parallel; speed within 5 % of the run alone and brain tick p95 under 50 ms in both. If it fails, run ROS evaluations one at a time and use task D.

### Task D: kinsim batch
- **Files:** new `tools/zone_batch.py`, new `tests/test_zone_batch.py`.
- **Functions:** `run_case(case, seed, overrides)`: `zone_eval.make_run` for the world, `SimIO` with the truth config, `AutonomyCore` with only what the rover is told, `zone_eval.score` for the result. `ProcessPoolExecutor(--jobs)`, `--ab @file.json` for paired on / off runs, a table with digs, dumps, time, contacts and leg times.
- **Pitfalls found in the trial:** the simulator config needs `depth.enabled` as well, else the mission ends with "depth camera stale". `score` needs `mission.idx` as the step. Set `zones.dig.seed`, or runs do not repeat.
- **Accept:** same seed twice gives the same digs and dumps; 10 seeds of easy3 with 4 jobs finish within 45 minutes; easy3 seed 1 still shows empty cycles with the current code.

**Order:** D and C are independent and small. A needs D for its acceptance test, B needs D too. If only one task fits before the deadline, take A, after the rebuild.

## 4. Not verified
- Everything in section 2.3 is calculated from old runs, not simulated. The nine runs share one seed and only three rock layouts, so they are not nine independent tests.
- Speed hypothesis, Webots port choice, two ROS runs at once, 4-6 kinsim processes.
- Real scoop time: the simulated scoop takes 3 s at most; the real arm may need up to `dig.timeout_s` (60 s), 8 times per run.
- Nothing here was tried on the rover.
