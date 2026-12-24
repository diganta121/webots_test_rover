# PLAN v9 (2026-12-07): ROS 2 on this machine, Webots bridge, RViz + STVL, self-fix proof, GUI split, rover readiness

Written before any code, as the owner asked ("use careful extensive planning for each part in great detail, add it to the todo").
Owner goal 2026-12-07 (6 hours): do all the work that is still TODO; set up ROS on this machine with WSL; ROS wrappers and bridges; RViz for the data and STVL;
pull it up in ROS; make it ready for real-bot testing; confirm the self-fixing in Webots by doing things to it and logging it; Webots ROS bridge;
separate the GUI from the code (rover streams all data, the GUI / AI-VLM run elsewhere, faster UI).
Working rules from the owner: Sonnet agents write the code, I review and give feedback, a stronger model debugs when the direction is wrong,
at most 4 agents at a time, TODO.md updated as work moves.

## 0. Facts found today (2026-12-07), these shape every decision

| Fact | Evidence | Consequence |
|---|---|---|
| WSL2 cannot start on this laptop | `wsl -d Ubuntu --exec ...` -> `HCS_E_HYPERV_NOT_INSTALLED`; "Virtual Machine Platform" missing and `VirtualizationFirmwareEnabled = False`; not an administrator | Needs the owner: admin PowerShell `wsl --install --no-distribution`, CPU virtualization on in the BIOS, reboot. I cannot and must not do that. A distro "Ubuntu" (version 2, never started) is registered. |
| Webots R2025a is installed | `C:\Program Files\Webots` (resources/version.txt `R2025a`) | Webots runs here (headless possible); `tools/webots_calib_check.py` already launches it from Python (read it first). |
| Memory is the scarce resource | Windows: 0.8 to 4.7 GB available of 16 GB, 32 GB committed of 40 GB; Claude Code reaped background jobs three times | At most 2 simulation / Webots processes at once, check `Get-Counter '\Memory\Available MBytes'` > 1500 before a heavy run, one `python -m unittest` file at a time. |
| Disk 115 GB free | PowerShell | A 3 to 6 GB ROS install is fine. |
| The stack already has the pieces | `ros_bridge/` (convert, bridge, client, node, launch, rviz), `ground_station/`, `autonomy/telemetry.py`, `autonomy/stvl.py`, `autonomy/terrain/`, kinematic-sim recovery tests (`tests/test_recovery.py`), Webots controller reading env vars (`CATERPILLAR_STAGE`, `_OVERRIDES`, `_PORT`, `_LOG_DIR`) | Most of this plan is wiring, measuring and proving, not new algorithms. |
| Today is rover day | TODO "Physical rover (2026-12-07)", `ROVER_DAY.md` | Part 7 is time-critical: a usable preflight + debug-mode start before the owner goes to the rover. Hardware safety rules in CLAUDE.md stay binding: no motor command to a real serial port without the owner's confirmation that the wheels are raised. |

## 1. Decisions (with the reason, so they can be reversed)

* **D1 ROS runtime.** WSL2 is blocked by something only the owner can change, so three paths, in this order:
  1. **Native Windows ROS 2 (Humble) from RoboStack through pixi**: user space, no admin, no reboot, `rviz2` opens a real window on the GPU. Downside: RoboStack's Windows build is less polished.
  2. **A second, separate WSL1 distro** (`wsl --import ros2-wsl1 ... --version 1` from the Ubuntu 22.04 cloud rootfs): WSL1 needs no virtualization, shares the Windows network (localhost works both ways), RViz through Xvfb + x11vnc + noVNC in the browser. The owner's existing "Ubuntu" distro is never touched.
  3. **WSL2** (what the owner asked for): `scripts/setup_ros_wsl.sh` is written and tested as far as it can be (shellcheck, dry run in WSL1), ready for the day the owner enables virtualization.
  The owner asked for WSL; this is disclosed in the final report. Path 1 is tried first because it gives the best visualization; path 2 only if path 1 fails.
* **D2 Webots <-> ROS.** The Webots controller already runs the whole autonomy core, so it only needs to **stream telemetry** (env var `CATERPILLAR_TELEMETRY`, no code path change in the core); the existing `ros_bridge` consumes it. This replaces `webots_ros2` (official package: needs a ROS install next to Webots, thin Windows-host support). The official package is a stretch item only if everything else is done.
* **D3 STVL and terrain in ROS.** Telemetry gets two new optional channels (`stvl` voxel centres, `terrain` elevation grid), the bridge publishes `/caterpillar/stvl` (PointCloud2) and `/caterpillar/terrain_mesh` (visualization_msgs/Marker TRIANGLE_LIST) plus `/caterpillar/path`, `/caterpillar/obstacles` (MarkerArray), `/caterpillar/status` (diagnostic_msgs). Rover cost when no client is connected stays zero (existing rule).
* **D4 Self-fix proof in Webots.** One `FaultWrap` around the I/O adapter (Webots and sim), driven by a schedule in config (`faults:`, default empty = no effect), the same fault kinds the kinematic recovery tests use. A scenario runner launches headless Webots, injects, and writes a table to `SELFFIX_WEBOTS.md` (what, when, detected how, ladder steps, outcome, time to recover) from the rover's own event log.
* **D5 GUI split.** Measure first (rover tick time and CPU with and without the dashboard rendering, bytes per second per channel), then move the rendering of derived views (camera overlay, depth colour map, map PNG, plots, mesh) into the ground station, so the rover sends raw / compact data only. The VLM stays a separate server (AI_LAN.md).

## 2. Team and schedule (6 hours, 4 agents at most, worktrees `C:/Users/dutta/projects/v7wt/v9<name>`, branches `v9/<name>` cut from `v7-realsense-3d` at d696b98)

| Wave | Time | Agents (Sonnet unless noted) | Lead (me) |
|---|---|---|---|
| 1 | 0:00 to ~1:30 | **ENV** (part 1), **WEB** (part 2), **SPLIT** (part 5, measure + design note), **SW** (part 6, docs + small software items) | review design notes, answer questions, merge finished branches |
| 2 | ~1:30 to ~3:30 | **VIZ** (part 3, needs ENV for the RViz check), **FAULT** (part 4, needs WEB), **SPLIT** (part 5 build), **ROVER** (part 7) | debug with a stronger model where an agent stalls |
| 3 | ~3:30 to ~5:30 | **REGR-C** (stronger model, own investigation), integration of ROS + Webots + STVL end to end, SPLIT finish | full suite file by file, docs |
| 4 | last 30 min | none | merge, per-file suite, report; push / PR only with the owner's OK |

Rhythm per agent: (a) **design note first** (what it found, exact files, the steps, how it will test), I read it and answer before it codes, (b) code with tests first, (c) report with numbers, (d) I re-run the tests myself and read the diff. If the direction is wrong or it fails twice, a stronger-model agent (Opus) debugs, not a third Sonnet attempt.
Agent rules (copied into every prompt): Python 3.10 compatible; no hardcoded parameters (config `robot.yaml`, commented); the safety supervisor stays last; tests isolated (never `config/user_overrides.yaml` or `data/`); at most 2 simulation processes at once and `Available MBytes` > 1500; no `taskkill` of anything broad; background commands always with a timeout; never touch `webots-sim1..4`, `components/`, `simulations/`; one commit per change with the trailers; no push, no merge.

## 3. Parts

### Part 1: ROS 2 on this machine (agent ENV)
**Goal.** `ros2 topic list`, our bridge node and `rviz2` all run on this laptop, fed by the rover / simulator telemetry.
**Steps.**
1. Probe: Python versions, `pixi` / `conda` / `winget` availability, free disk, proxy. Download `pixi.exe` into `C:\Users\dutta\tools\pixi` (user space, no admin), add to the user PATH only for the session (a `ros2.ps1` wrapper script does the activation, no registry changes).
2. `pixi init ros2_win` in `C:\Users\dutta\projects\ros2_win` with channels `robostack-humble`, `conda-forge`; install `ros-humble-desktop` (rviz2, rclpy, tf2, geometry/sensor/nav/visualization msgs, cv_bridge optional). Expect 3 to 5 GB, 10 to 30 min.
3. Smoke test: `ros2 doctor`, `ros2 run demo_nodes_cpp talker` + `listener` (or the Python demo), `ros2 topic echo`.
4. Run `python -m ros_bridge.node` (repo `caterpillar_autonomy/`) against `python main_sim.py --telemetry --no-dashboard`; check `/caterpillar/odom`, `/tf`, `/caterpillar/scan`, `/caterpillar/map`; open `rviz2 -d ros_bridge/rviz/caterpillar.rviz` and save a screenshot (`tools` script, PNG in `docs/img/`). Verify the unverified list in ROS_BRIDGE.md: rclpy start, QoS (map latched, scan best effort), launch file, roll / pitch signs, depth registration.
5. Fix bridge bugs found (small, with tests); everything ROS-specific stays inside `ros_bridge/node.py` (rclpy imported only in `main()`).
6. Write `scripts/setup_ros_wsl.sh` (path 3) and `scripts/ros2.ps1` (activation) and `ROS_SETUP.md` (what was installed where, how to remove it: delete the pixi folder).
**Files.** `ros_bridge/*`, `scripts/*`, `ROS_SETUP.md` (new), `ROS_BRIDGE.md`.
**Success.** The four topics above show data in `ros2 topic hz`, RViz renders the map + scan + robot model from the sim, the screenshot exists, `python -m unittest tests.test_ros_bridge` still OK.
**Fallback.** If RoboStack fails (missing Windows packages, DLL errors): switch to path 2 (WSL1 distro) and report the pixi error. If both fail: deliver the scripts + the exact owner step for WSL2 and say so.
**Risks.** Large download; memory during the solve (pixi uses ~1 to 2 GB); `rviz2` GPU drivers.

### Part 2: Webots telemetry and the ROS bridge (agent WEB)
**Goal.** Webots (headless, R2025a) runs the rover world with the autonomy core streaming telemetry; `ros_bridge.client` / the ground station / ROS see it.
**Steps.**
1. Read `controllers/caterpillar_controller/caterpillar_controller.py`, `tools/webots_calib_check.py` (how it launches Webots, env vars, ports), `adapters/webots_io.py`, `main_sim.py` (how `--telemetry` starts the server).
2. Add env switches to the controller: `CATERPILLAR_TELEMETRY=1`, `_TELEMETRY_HOST`, `_TELEMETRY_PORT` (config keys, not literals), start the telemetry server like `main_sim.py` does; the dashboard switch (`CATERPILLAR_DASHBOARD`) stays.
3. `tools/webots_run.py`: launch `webots.exe --mode=fast --no-rendering --batch --minimize <world>` with the env, wait for the telemetry port, return handles + a stop function (reuse calib_check code, do not copy-paste: extract a shared helper if needed).
4. Test: a headless run of `worlds/lunar_arena.wbt` for 60 s of sim time; connect `ros_bridge.client` (pure Python), assert pose / scan / grid / camera messages arrive at the expected rates and the pose follows the Webots truth within a bound; save the numbers.
5. If Part 1 is ready: the same with the bridge node and `ros2 topic hz`.
**Files.** `controllers/caterpillar_controller/caterpillar_controller.py`, `tools/webots_run.py`, `tests/test_webots_launch.py` (skips when Webots is missing), `ROS_BRIDGE.md` (Webots section), `docs`.
**Success.** `python tools/webots_run.py --world lunar_arena --secs 60 --telemetry` prints rates; the test passes (or skips cleanly without Webots).
**Risks.** Webots needs a GPU / OpenGL context even with `--no-rendering` on some Windows setups; a hung Webots must be stopped by its own PID only.

### Part 3: STVL + terrain in telemetry and ROS, RViz layout (agent VIZ; starts after part 1 has `ros2` running, the telemetry side can start earlier)
**Goal.** In RViz: robot, map, scan, depth point cloud, **STVL voxels as a PointCloud2 coloured by age**, the planned path, confirmed obstacles, the terrain mesh, status text.
**Steps.**
1. Telemetry: new optional channels `stvl` (voxel centres + age at `telemetry.stvl_hz`, default 2) and `terrain` (elevation grid at `telemetry.terrain_hz`, default 0.5), also `path` and `obstacles` if missing; documented in TELEMETRY.md; zero cost when no client asks (same subscription mechanism as `camera` / `depth`).
2. `ros_bridge/convert.py`: pure functions (no rclpy) for PointCloud2 (xyz + intensity = age), Marker TRIANGLE_LIST (terrain), MarkerArray (obstacles), `nav_msgs/Path`, `diagnostic_msgs`; unit tests with a hand-built message.
3. `node.py` publishes them; QoS: stvl / mesh volatile, path reliable.
4. `rviz/caterpillar.rviz`: displays for each, fixed frame `odom`, a second `rviz/stvl.rviz` focused on the voxel layer with a decay colour map. Screenshots in `docs/img/`.
5. Check the age colours against the STVL decay (`stvl.*` in robot.yaml) in the simulator garage run.
**Files.** `autonomy/telemetry.py`, `ros_bridge/{convert,bridge,node}.py`, `ros_bridge/rviz/*`, `tests/test_ros_bridge.py`, `tests/test_telemetry.py`, TELEMETRY.md, ROS_BRIDGE.md.
**Success.** Tests green; in RViz the voxel cloud grows while the rover maps the garage and fades as voxels expire; screenshot stored.
**Risks.** Bandwidth (voxel count): cap `stvl.max_points` per message; message sizes are measured and written into TELEMETRY.md.

### Part 4: Self-fix proof in Webots (agent FAULT; needs part 2)
**Goal.** In Webots, with competition mode on, inject faults and log how the rover recovers; a table the owner can read.
**Steps.**
1. Read `RECOVERY.md`, `autonomy/recovery.py`, `tests/test_recovery.py` (how each fault is injected there), `adapters/webots_io.py`.
2. `adapters/fault_wrap.py`: `FaultWrap(io, schedule)` with faults: `lidar_silence(t, dur)`, `link_loss(t, dur)` (motor link down), `tilt(t, dur, deg)`, `imu_silence`, `camera_blackout`, `turn_overshoot(factor)`, `blocked_standoff` (needs a world change: done by a variant world file from `tools/make_world.py`, a box placed by the runner), `estop` (must never auto-clear); config `faults:` in robot.yaml (default `[]` = untouched I/O); unit tests against the kinematic sim first (same outcomes as `test_recovery`).
3. `tools/webots_selffix.py`: for each scenario, run headless Webots (part 2 helper), collect `recovery` events from the log dir, final mission state, counters, time from fault to recovery; write `SELFFIX_WEBOTS.md` (table + raw log excerpts) and a JSON.
4. Include a debug-mode control run per fault (must fault and wait, not recover) so the table shows both modes.
**Files.** `adapters/fault_wrap.py`, `tools/webots_selffix.py`, `config/robot.yaml`, `tests/test_fault_wrap.py`, `SELFFIX_WEBOTS.md`.
**Success.** At least 6 fault kinds, each: detected, ladder steps logged, mission finishes (competition) or faults (debug); E-STOP stays latched; numbers in the doc. Anything that does not recover is reported as a finding, not hidden.
**Risks.** Webots wall-clock speed (fast mode makes the vision thread timing different, see REGR-E); each scenario 2 to 5 minutes, so 12 runs ~ 40 min, one Webots at a time.

### Part 5: Separate the GUI from the rover (agent SPLIT; design note first)
**Goal.** The rover only senses, thinks and streams; every view is built elsewhere, so the control tick is lighter and the UI is faster.
**Steps.**
1. **Measure** (kinematic sim, then Webots): control tick time and CPU with the dashboard on / off / telemetry on; bytes per second per telemetry channel; what `dashboard.py` still computes on the rover (`camera_jpeg` / `render_camera`, `_png_bytes`, overlays, plots, mesh) and how often. Write the numbers into `GUI_SPLIT.md`.
2. **Design note** to me: which computations move, the telemetry changes (raw depth already 16-bit; camera JPEG stays on the rover because raw video is too big; overlays move: the rover sends the overlay *data* (tag corners, boxes, path) and the ground station draws it), compatibility (the old dashboard keeps working).
3. Build: ground station renders the camera overlay, depth colour map, map image, plots and mesh from streamed data; a rover `dashboard.render: lazy | off` switch so nothing is rendered without a viewer; `main_real.py --headless-rover` preset (= `--telemetry --no-dashboard` + lowest cost).
4. AI-VLM: confirm the VLM client runs on the ground station side (AI_LAN.md): the ground station can host the advisor and send hints back over the authenticated command channel (design only if it is more than a day of work).
5. Re-measure; write before / after.
**Files.** `autonomy/dashboard.py`, `autonomy/telemetry.py`, `ground_station/*`, `main_real.py`, `main_sim.py`, `GUI_SPLIT.md`, tests.
**Success.** Same screens in the ground station without the rover rendering them; the control tick time with `--headless-rover` is measurably lower (numbers in the doc); all dashboard / ground-station tests green.
**Risks.** Overlay data must be time-aligned with the frame (every datum carries its time); the token (AUTH) must still gate every channel.

### Part 6: The remaining software TODO (agent SW; one at a time, smallest first)
1. `TERRAIN.md` (planned in PLAN_v7, never written): how the layer works, every key, how to set the risk / limits (read `autonomy/terrain/__init__.py` DEFAULTS, `traversability.py`).
2. `requirements.txt`: add `matplotlib` (or guard `tools/plot_run.py`), constrain majors (`numpy`, `opencv-python`, `pyyaml`, `pyserial`); `requirements-jetson.txt` check; test `tests.test_runlog`.
3. **REGR-F hardening** (found 2026-12-07): write the depth-blind stop row into the grid (or keep `blind_pts` for `depth.memory_s`) so a replan after back-off does not cut the same unseen corner (`core.py` `_depth` ~960, `near_memory.py` 82-98); test: a box corner that is never in view; also run the garage with the D435i FOV (87 deg) and the 0.5 x 0.45 m robot.
4. REGR-B (bad stand-off goal, retry after REGR-C), REGR-D (YOLO crater debias, needs real camera data: only the plan), REGR-E (deterministic vision stepping for tests: investigate `VisionWorker` timing; propose).
5. Terrain planner output -> navigator: design note first; implement only behind `terrain.steer: false` (default off) with tests; no behaviour change by default.
6. "Stop tracking personal state" (`user_overrides.yaml`, `data/*`): needs the friend's agreement; prepare `user_overrides.example.yaml` and the `.gitignore` change in a separate commit, not applied to tracking.
**Success.** Each item: tests + doc, one commit.

### Part 7: Ready for the real bot (agent ROVER; time-critical, today)
**Goal.** The owner can walk to the rover with a checked, safe, step-by-step start.
**Steps.**
1. `tools/rover_preflight.py`: no motor commands ever; lists serial ports, tries the HELLO handshakes **read-only** (HELLO / IDENT? only), RealSense present, config sanity (`check_value` on the hardware profile, `CALIBRATE` placeholders still in use, `LIMITS_CONFIRMED`, `autonomy.mode`), free disk, Python version, token env; prints GO / NO-GO with reasons. Fake-board tests (`tests/fakes.py`).
2. `main_real.py --mode debug|competition` (a flag, default from config) and a printed banner of the active mode, stage, camera source, token state; a dry run `python main_real.py --stage 0` must start without any device and not move anything (verify, document).
3. Update `ROVER_DAY.md` from the real code (every step: command, expected output, what to do when it is not); add the "wheels lifted + power cut-off reachable" checkpoint as the first line.
4. Tonight's checklist in TODO.
**Success.** `python tools/rover_preflight.py` runs without hardware (reports NO-GO with the missing devices) and with the fake boards (GO); ROVER_DAY.md matches the flags; nothing sends a motor line.

### Part 8: Integration and wrap-up (lead)
1. End-to-end: Webots (headless) -> telemetry -> ROS bridge -> RViz with STVL, plus the ground station on the same stream; screenshots + the numbers.
2. Suite: every test file one process at a time (`regr_list.sh` pattern, per-file summary), failures explained.
3. Merge branches in dependency order into `v7-realsense-3d`, update README / docs index / CLAUDE.md, TODO, log.
4. Report. **Push and PR only with the owner's OK** (the earlier approval covered the first push only).

## 4. What I cannot do (so it is not a surprise)
* Enable WSL2: administrator + BIOS virtualization + reboot. Exact steps are in `ROS_SETUP.md` once written (admin PowerShell: `wsl --install --no-distribution`; BIOS: Intel Virtualization Technology on; reboot).
* Move the real rover or open a real serial port to a motor board. Preflight is read-only.
* Verify anything on real hardware; each part says what stays untested.

## 5. Tracking
TODO.md section "v9 (2026-12-07)" holds one checkbox per part with the agent, branch and state; `.CLAUDE/CLAUDE-LOG.md` gets one entry per merged branch with the numbers.
