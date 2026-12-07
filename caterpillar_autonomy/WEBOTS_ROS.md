# Webots telemetry (PLAN_v9 part 2): design note (2026-12-07)

Status: IMPLEMENTED (phase B, branch v9/web): the user-facing text with the measured rates is the "Webots" section of `ROS_BRIDGE.md`; this note keeps the design and
the phase A measurements (section 3 was taken with the dashboard ON, simulation at 0.5x; with it off the simulation runs at about 2.2x). Measured on this laptop (Webots R2025a, `C:/Program Files/Webots/msys64/mingw64/bin/webots.exe`,
a launcher that starts the child `webots-bin.exe`; `webots --version` = "Webots version: R2025a"; OpenGL = NVIDIA RTX 4050, 4.6).

## 1. How tools/webots_calib_check.py launches Webots
* Command: `[WEBOTS_EXE or the path above] --batch --mode=fast --stdout --stderr --no-rendering <tmp>/worlds/test.wbt` (`--minimize` only with WEBOTS_RENDER).
* Temp dir (`tempfile.mkdtemp`): copy of `protos/` (Rosbot.proto is NOT in this repo: taken from `../webots-sim*/protos`), copy of `aprilTags/`, the world text
  written as `worlds/test.wbt`, and a 3-line wrapper `controllers/caterpillar_controller/caterpillar_controller.py` that `exec`s the real controller with ROOT replaced.
  `worlds/lunar_arena.wbt` cannot run in place (needs `../protos/Rosbot.proto`; other EXTERNPROTOs come from raw.githubusercontent.com R2025a: network or Webots cache).
* Env: CATERPILLAR_CONFIG_DIR / _DATA_DIR (temp), _AUTOSTART=0, _PORT (dashboard), _STAGE, _OVERRIDES (JSON). Log dir is NOT set (goes to repo `logs/`, gitignored).
* Ready = polls `GET /api/state` on the dashboard port every 1 s, up to 120 s. There is no "finished": the caller drives the dashboard API and stops Webots.
* Stop = `taskkill /PID <pid> /T /F` (tree of the PID it started only). Needs from the controller: dashboard on + CATERPILLAR_PORT. No telemetry.

## 2. How telemetry gets wired
`main_sim.py`: overrides `{"telemetry": {"enabled": True, host?, port?}}` -> `load_config` -> `App(...)` -> `app.start_dashboard(); app.start_telemetry()`
(`App.shutdown` already stops it). The Webots controller never calls `start_telemetry()` and has no telemetry env keys: Phase B adds the env -> overrides
mapping (CATERPILLAR_TELEMETRY / _TELEMETRY_HOST / _TELEMETRY_PORT, one helper) and the one `app.start_telemetry()` call. The dashboard switch stays.

## 3. Proof run (scratch script, not committed; production code untouched)
calib_check's `Webots` class + the wrapper patched to call `start_telemetry()`, flags `--batch --mode=fast --no-rendering --minimize --stdout --stderr`, autostart on.
* Webots starts headless without a window or OpenGL problem; telemetry port accepted **11 s** after launch. Process tree: webots.exe -> webots-bin.exe; both gone after `taskkill /PID /T /F`; no leftovers.
* 20 s wall of stream (`ros_bridge.client`): state 270, viz 72, scan 118, grid 29, camera 118, event 8, app 2, hello 1, cfg 1 (no depth: depth off in stage 6 here).
  Rover time covered 9.7 s: the sim ran at ~0.49x real time (fast mode, no rendering, 64 ms vision/control period). 60 s of sim time ~ 2 min wall + 11 s start.
* The streamer is paced by WALL time, so rates per wall second are what to compare with `telemetry.*_hz`: state 13.5/s (cfg 20), viz 3.6 (5), scan 5.9 (10), grid 1.5 (2), camera 5.9 (10).
  All under the caps, so assertions will be "at least X% and at most 110% of cfg rate, per wall second" plus "n per sim second >= lidar period" (not equality).
* The controller's stdout does not reach `webots.log` (empty even with `--stdout`): the "controller log" to check is the RunLogger `.jsonl` (set CATERPILLAR_LOG_DIR to a temp dir). Seen: 3 WARN (encoder yaw vs IMU, slip suspected), no exceptions.

## 4. Files (Phase B)
* `controllers/caterpillar_controller/caterpillar_controller.py`: env -> overrides via `adapters/webots_env.py::overrides_from_env(environ)` (pure, unit tested), `app.start_telemetry()`,
  optional `CATERPILLAR_MAX_SIM_S` (clean `simulationQuit` after N sim seconds, so a run ends by itself; default off).
* `tools/webots_launch.py` (new shared helper): find exe, build the temp world dir (extracted from calib_check), env, `start()` / `wait_port()` / `stop()` (PID tree, timeout, only our PID).
  `tools/webots_calib_check.py` is changed to use it (no copy). `tools/webots_run.py` = CLI `--world lunar_arena --secs 60 --telemetry`, prints measured rates.
* `config/robot.yaml`: a commented `webots_run:` block (exe path default, ready timeout, stop timeout, ports 0 = pick a free one). Env var WEBOTS_EXE stays.
* `tests/test_webots_launch.py`: unit tests always run (env mapping, tree stop of a dummy process, free-port pick); the 60 s run is `unittest.skipUnless` exe + world + Rosbot.proto exist.
* Docs: `ROS_BRIDGE.md` "Webots" section, `TELEMETRY.md` "Stream from Webots", numbers from the real test run. Python 3.10 syntax.

## 5. Risks
* Webots runs the controller with `python` from PATH (3.13 here, numpy and cv2 present): if PATH changes the controller dies silently (stdout lost): check the jsonl and a wait timeout with a clear message.
* Slow sim (0.49x) and 11 s start: tests are slow (~2.5 min); timeouts must be generous and in config.
* Port clashes: dashboard 8765 / telemetry 8770 defaults would clash with a rover or sim running in parallel: the runner picks free ports and passes them by env.
* First run needs the EXTERNPROTO URLs (network or cache): not yet tested offline. `--no-rendering` worked with this GPU; other machines untested.
* Firewall: keep `telemetry.host` 127.0.0.1 (loopback never prompts); no non-loopback bind unless the config says so.
* Memory: one Webots + one Python at a time; available was 5.3 GB after the run.
