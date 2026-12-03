# TODO

Legend: 🔴 bug / rule violation · 🟡 incomplete feature · 🟢 not started

## In Progress
- [ ] Document the project for AI sessions — `.CLAUDE/CLAUDE.md` filled in, root `README.md` and `TODO.md` rewritten (2026-12-03).

## Done
- [x] Add the Claude rules library (`.CLAUDE/`, `tools/`, `.gitignore`, `LICENSE`, `VERSION`) — commit 81137d2.
- [x] Fix ESP32 motor firmware — commit 5917842.
- [x] Webots search / moving-camera fix: stop averaging poses across moving frames; slow bounded search sweep; stop in `TARGET_NOT_FOUND` (Nov 2026, see `caterpillar_autonomy/README.md`).
- [x] SmartElex 10D serial backend + `tools/test_smartelex10d.py` + marker-order test build 0 → 1 → 2.
- [x] Untrack committed `__pycache__/*.pyc` files (now gitignored) — 2026-12-03.

## Not Started

### 🔴 Bugs / inconsistencies
- [ ] Tag size mismatch: `robot.yaml` `mission.tag_size_m` is 0.40 (Webots estimate) but the printed A4 tags are 0.190 m. Make the sim and real values explicit and separate, or document which applies where. Measure the real tag.
- [ ] `caterpillar_autonomy/README.md` contradicts itself on mission IDs (top: 0=start, 2=excavation, 1=dump; config and test build: 0→1→2, 1=excavation, 2=dump). Confirm the intended roles with the owner, then fix the README. `main_real.py` comment says dump follows marker 1 — check it too.
- [ ] `main_real.py` hardcodes `AprilTagVision` args (`min_votes=1` etc.) instead of reading `mission.minimum_filter_votes` / `confirm_frames` from `robot.yaml` (Development Rule 1).
- [ ] `main_real.py` has a no-op `if … pass` block (~line 178) and a bare `except Exception` in `camera_params`.

### 🟡 Incomplete features
- [ ] Mechanism ESP32: confirm servo wiring (GPIO25/26), mechanical endpoints and angles, then set `MECHANISM_ENABLED = true`. Add limit switches or position feedback.
- [ ] Wheel encoders: define pins, counts-per-revolution and quadrature mode; enable `USE_ENCODERS` and `physical_drive.encoder_enabled`; replace the timed 0.30 m advance.
- [ ] Camera calibration: run `tools/calibrate_camera.py` on the real webcam (`camera_calibration.yaml` is a placeholder) and verify range against a tape measure.
- [ ] Calibrate `open_loop_rpm_calibration` and `axle_track_m` on the real robot under load.
- [ ] Coordinate calibration (`coordinates.yaml`): verify with two known non-collinear field points.
- [ ] Wi-Fi/TCP transport (same line protocol) — needs SSID, addressing and ESP32 firmware.
- [ ] SmartElex 10D safety: no watchdog or telemetry — add a host-side stale-command guard and test it.
- [ ] Obstacle avoidance (phase 2; currently disabled by design).

### 🟢 Housekeeping
- [ ] Add `tests/` with `pytest` for pure logic (navigator state machine, coordinate transform, SmartElex frame encoding, vision filters) and configure `ruff`/`flake8`.
- [ ] Move machine-specific values (`smartelex_port: COM23`, `camera.index: 1`) out of the committed `robot.yaml` (local override file or CLI), and fix the venv/pins: `requirements.txt` uses `>=` only; add a requirements file for `rover-waypoints-code/`.
- [ ] Decide the fate of the older stacks: `rover-waypoints-code/` (own protocol, hardcoded `Config`), `caterpillar_autonomy/controllers/robot_controller/`, and the unused `RobotBackend` in `hardware/base.py`.
- [ ] Decide what to do with `webots-sim1..4` and `components/` (near-identical duplicates; `components/` is not imported by the main stack). **Owner says do not modify them for now — document only.**
- [ ] Restore or document the missing Webots assets for `caterpillar_autonomy/worlds/` (`catterpillar-rover.wbt`, `../aprilTags`, `../protos`).
- [ ] Log file location: `CLAUDE-COMMON.md` says root `Claude_log.md`; this repo uses `.CLAUDE/CLAUDE-LOG.md`. Recorded as a project override in `.CLAUDE/CLAUDE.md`; revisit if desired.
- [ ] Consider migrating to `uv` (planned per `PROJ_STARTER.md`).
