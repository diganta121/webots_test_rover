# CLAUDE.md

> **IMPORTANT:** Read `CLAUDE-COMMON.md` first — it contains general must-follow instructions (companion files, deployment model, workflow, template structure). This file contains repo-specific instructions. Anything here overrides `CLAUDE-COMMON.md`.
>
> **Also read `PROJ_STARTER.md`** — it contains the owner's personal preferences (interaction rules, coding standards, tech stack choices, commit style).
>
> `CLAUDE-COMMON.md` is a shared file from another repo — do not edit it; tell the owner if a change is needed.

---

## Project Overview

**What it is.** An autonomous rover for a "Caterpillar Challenge" style competition. The rover finds and drives to AprilTag (family `tag36h11`) markers in a fixed order, digs at one marker and dumps at another. The same navigation logic runs in a **Webots simulation** and on a **real four-wheel skid-steer robot** driven from a laptop over USB serial.

**Mission (test build).** Marker **0** (start) → **1** (excavation) → **2** (dump). Each marker has a standoff waypoint (`mission.marker_offsets`, 1.00 m along the tag normal). At excavation: arm down → advance 0.30 m (timed) → arm up. At dump: dump servo opens, waits, closes.

**Author / owner:** kl mithunvel. **Licence:** see `LICENSE` (kept from the template repo at the owner's request). **Version:** `VERSION` = 0.1. **Python:** 3.11 venv recommended (README); the committed `.pyc` files were built with 3.13 and are now untracked.

### Repository map

| Path | What it is | Status |
|------|------------|--------|
| `caterpillar_autonomy/` | **Main, current stack.** Marker navigation, vision, hardware drivers, mechanisms, dashboard, ESP32 firmware, calibration tools. Has its own detailed `README.md`, `ESP32_INTEGRATION.md`, `TEST_BUILD_NOTES.md`. | Active (last commits Nov 2026) |
| `rover-waypoints-code/` | **Earlier, separate approach**: click waypoints on a map, drive with encoder + heading odometry. `rover-waypoints.py` (Webots *or* physical, `Config.USE_PHYSICAL`), `test_hardware.py`, and three microcontroller sketches (`rover-movement`, `rover-encoders`, `rover-arm-dump-esp`). Uses a different serial protocol (`IDENT?` / `M,l,r`) from `caterpillar_autonomy` (`HELLO,1` / `DRIVE,...`). | Older; not wired into `caterpillar_autonomy` |
| `esp-ARM-dump-automation/` | Standalone sketch: PCA9685 servo board, one DC motor, time-of-flight sensor that stops scooping. | Experimental |
| `webots-sim1` … `webots-sim4` | **Four near-identical snapshots** of an earlier Webots project (world + `robot_controller` + protos + AprilTag PNGs + a copy of `components/`). sim2 additionally has `RectangleArena.proto` and a second world `catterpillar-rover2.wbt`. | **Duplicates — see Known Technical Debt. Do not edit.** |
| `components/` | PythonRobotics-style library: LQR/MPC/MPPI/Stanley/pure-pursuit control, splines, Kalman/particle-filter localisation, grid/NDT mapping, lidar detection, four-wheel vehicle model. **No sign that `caterpillar_autonomy` imports it** (it has its own `core/`). Copies of it live under each `webots-sim*/controllers/robot_controller/components/`. | Reference / unused by the main stack |
| `simulations/` | Matplotlib demo scripts (+ GIFs) that exercise `components/`. | Reference |
| `.CLAUDE/` | AI-assistant rules, index, log, skills. | — |
| `tools/compute_survey.py` | CPU/RAM/disk/GPU survey (from the template). | Template tooling |

---

## Preflight Gates

Cleared **in order** before writing or changing the code a gate covers. Record the outcome in `.CLAUDE/CLAUDE-LOG.md`. Re-run a gate when its inputs change.

1. **Physical safety before any motor command.** Wheels raised, lowest practical speed, a physical motor power cut-off within reach, and the run started in camera-only mode (`--motor-backend none`) first. *Why:* the SmartElex 10D has no watchdog or telemetry, and USB disconnect is not an emergency stop.
2. **Confirm marker facts.** Marker family, IDs (0 start / 1 excavation / 2 dump), and the **measured** black-square size match `mission.tag_size_m`. *Why:* monocular range scales directly with tag size; the config says 0.40 m but the printed A4 tags are 0.190 m.
3. **Confirm hardware wiring before enabling an actuator.** Servo pins/angles and encoder wiring are provisional until verified. *Why:* the mechanism firmware ships with `MECHANISM_ENABLED = false` and `USE_ENCODERS = false` for exactly this reason.
4. **Confirm where it runs.** Webots (sim wheel radius 0.04 m) vs physical (wheel Ø 0.160 m, 50 RPM max) vs vision-only. *Why:* the two geometries are deliberately independent; reusing one for the other breaks timed travel.

---

## Running the System

All commands from `caterpillar_autonomy/` (PowerShell). Activate the venv first.

```powershell
cd caterpillar_autonomy
py -3.11 -m venv .venv                  # one-time
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt         # one-time
```

**Simulation (Webots)**
1. Open `worlds/catterpillar-rover.wbt` (see Platform Constraints — the `.wbt`, `../aprilTags` and `../protos` are **not** all tracked in this folder; they exist in `webots-sim*`).
2. Robot controller field = `caterpillar_controller`. Start the world; diagnostics print to the Webots console (`[VISION] visible_ids=…`).
3. `pupil_apriltags`, `numpy`, `opencv-python` must be importable by the interpreter Webots uses.

**Real robot / laptop (hardware last — see Deployment Notes)**
```powershell
python main_real.py --camera 0 --motor-backend none        # vision/nav only (do this first)
python main_real.py --camera 0 --motor-backend esp32       # ESP32 motor board, auto-discovered
python main_real.py --camera 0 --motor-backend smartelex10d --motor-port COM7
python main_real.py --camera 0 --headless                  # no OpenCV window
```
`ESC` quits and sends STOP. Dashboard: `http://127.0.0.1:8765`.

**Calibration and bench tools**
```powershell
python tools/calibrate_camera.py --camera 0 --cols 9 --rows 6 --square-m 0.018
python tools/calibrate_marker.py --camera 0 --tag-id 0 --size-m 0.190
python tools/generate_a4_apriltags.py --ids 0 2 1 --size-mm 190
python tools/test_smartelex10d.py --port COM7 --baud 115200   # wheels raised; asks for typed RUN
python tools/check_coordinates.py
```

**Lint / tests.** There is **no test suite yet** (see TODO). Until there is: `python -m py_compile` on changed files; `flake8`/`ruff` are not configured.

**Older stack:** `python rover-waypoints-code/rover-waypoints.py` (needs `pyserial`, `opencv-python`, `numpy`; `Config.USE_PHYSICAL` toggles Webots vs physical).

---

## Architecture

### Module responsibilities (`caterpillar_autonomy/`)

| File | Role |
|------|------|
| `main_real.py` | Laptop runtime loop: webcam → vision → navigator → device manager; runs excavation/dump sequences; OpenCV overlay; pushes state to dashboard. |
| `controllers/caterpillar_controller/caterpillar_controller.py` | Webots controller (same navigator, Webots motors/encoders/IMU/camera). |
| `controllers/robot_controller/robot_controller.py` | Older Webots controller kept in this package (a copy of the sample the stack was built from). |
| `core/navigation.py` | `MarkerNavigator` — mission state machine, temporary landmark map, dead reckoning. |
| `core/config.py` | `load_config(path)` — YAML loader. |
| `core/coordinates.py` | `CoordinateTransform` — competition ↔ Webots axis swap/sign/origin (config only; the marker navigator does not use it). |
| `vision/apriltag_vision.py` | `AprilTagVision` — `pupil_apriltags` wrapper with five image-filter passes. |
| `hardware/serial_devices.py` | `SerialDevice`, `DeviceManager` — USB serial auto-discovery by role handshake, drive/stop/action commands, RC state. |
| `hardware/base.py` | `RobotBackend` abstract interface (`set_wheel_speeds`, `emergency_stop`, …). Not used by `main_real.py` (see debt). |
| `mechanisms/excavation_sequence.py` | `ExcavationSequence` (arm down → timed 0.30 m advance → arm up) and `DumpSequence`. |
| `dashboard/server.py` | Flask dashboard (`Dashboard.start/update`): `/`, `/api`, `/video`. |
| `firmware/motor_esp32/` | ESP32 #1: 4× MDD10A PWM/DIR, FlySky iBUS CH5 override, 300 ms host watchdog. |
| `firmware/mechanism_esp32/` | ESP32 #2: arm + dump servos (`ESP32Servo`). Disabled until wiring confirmed. |
| `config/robot.yaml` | **All tunables** for mission, camera, Webots devices, control, hardware, mechanism, dashboard. |
| `config/coordinates.yaml`, `config/camera_calibration.yaml` | Axis mapping; camera intrinsics (placeholder until calibrated). |

### Data flow

```
 USB webcam / Webots camera
          │ frame
          ▼
 AprilTagVision.detect() ── 5 filter passes, highest-margin same-frame pose (never averaged across moving frames)
          │ detections {tag_id: pose}
          ▼
 MarkerNavigator.update(detections, manual) ──► (left, right, status)
   states: SEARCH → DRIVE → EXCAVATION_READY / DUMP_READY → … → FINISHED
           BACKOFF, TARGET_NOT_FOUND, MANUAL
          │                    │ status
          │                    ▼
          │        Excavation/DumpSequence ──► DeviceManager.action(ARM_DOWN|ARM_UP|DUMP)
          ▼
 DeviceManager.drive(left,right,seq) ──USB serial──► ESP32 #1 (motors) / SmartElex 10D
                                      ──USB serial──► ESP32 #2 (mechanism)
 FlySky RC ─► ESP32 #1 ──RC,ch5,l,r──► laptop (CH5>1500 ⇒ MANUAL: host stops commanding)
```

### Modes

- **Webots** vs **real** vs vision-only: `hardware.mode` (`auto|webots|real|sim`) and `--motor-backend esp32|smartelex10d|none`.
- **Real mode threading:** main loop is single-threaded; `DeviceManager.start_discovery()` runs a background discovery worker; dashboard runs in its own thread.
- **Manual override:** ESP32 #1 enforces it locally (fresh CH5 > 1500). The laptop never fights RC and aborts any active mechanism sequence on manual.

### Serial protocols (line-oriented, `\n`)

| Board | Laptop → board | Board → laptop |
|-------|----------------|----------------|
| Motor ESP32 | `HELLO,1`, `DRIVE,seq,l,r` (−255..255), `STOP,seq`, `PING,seq` | `HELLO_ACK,1,ESP32_ROVER,1`, `RC,ch5,l,r` |
| Mechanism ESP32 | `HELLO,1`, `ACTION,seq,ARM_DOWN\|ARM_UP\|DUMP`, `CANCEL,seq` | `HELLO_ACK,1,ESP32_MECHANISM,1`, `ACK`/`DONE`/`NACK,seq,…` |
| SmartElex 10D | `*<M1dir><M1 speed 0-9><M2dir><M2 speed 0-9>#` (no spaces; dir 1=fwd) — **no handshake, never probed** | none |

---

## Key Modules

- **`MarkerNavigator(cfg)`** — `update(detections, manual=False, odom_delta=None) -> (left, right, status)` with normalised wheel fractions. Also `retry_search()`, `release_excavation_waypoint()`, `release_dump_waypoint()`, property `active_id`. Search is a slow bounded sweep that stops in `TARGET_NOT_FOUND` rather than spinning forever; if a marker vanishes at short range it briefly reverses (`BACKOFF`). Keeps a temporary landmark map (dead reckoning; re-anchored on each fresh detection). It does **not** drive blindly to a stale mapped marker.
- **`AprilTagVision(family, tag_size_m, camera_params, min_votes, max_pose_disagreement_m, …)`** — `detect(frame) -> {tag_id: {tag, pose_t, votes, passes, held, …}}`; `last_seen_ids`. Passes: grayscale, CLAHE, adaptive threshold, sharpen, brightness. Holds the previous pose for `dropout_hold_frames` misses.
- **`DeviceManager(cfg)`** — `start_discovery()`, `drive(l, r, seq)`, `stop(seq)`, `action(name, seq)`, `cancel_action(seq)`, `rc_state() -> (mode, l, r)`, `pop_action_event(seq)`, `close()`; attributes `motor`, `mechanism` (None when absent). Only accepts a board whose `HELLO_ACK` role matches `motor_role` / `mechanism_role`.
- **`ExcavationSequence(cfg, devices)` / `DumpSequence(devices)`** — `start()`, `update(manual=False) -> state` (`IDLE|…|DONE|ERROR|SKIPPED`), `.error`. The 0.30 m advance is **timed open-loop** from wheel geometry (≈2.7 s at fraction 0.35 × calibration 0.75).
- **`Dashboard(host, port)`** — `start()`, `update(status_dict, frame)`.
- **`load_config(path)`** — returns the YAML dict; `main_real.py` applies CLI overrides on top.

---

## Data Files

| File | Tracked? | Notes |
|------|----------|-------|
| `caterpillar_autonomy/config/robot.yaml` | yes | Machine-specific values inside: `camera.index`, `hardware.smartelex_port` (currently `COM23`). |
| `config/camera_calibration.yaml` | yes | Placeholder intrinsics until `calibrate_camera.py` is run on the real webcam. |
| `config/coordinates.yaml` | yes | Reference only. |
| `rover-waypoints-code/waypoints.json`, `webots-sim*/…/waypoints.json`, `settings.json` | sim copies yes | Runtime-written by the waypoint tools. |
| `*.pdf`, `*.png`, `*.gif` | yes | Printable AprilTags/chessboard, marker images, demo GIFs. |
| `__pycache__/`, `*.pyc` | **no** | Were tracked; untracked 2026-12-03 and gitignored. |
| `.env`, `data/` | never | No secrets are used today. |

---

## Platform Constraints

- **Dev machine:** Windows 11, PowerShell, PyCharm; Python 3.11 recommended (3.13 bytecode seen). Serial ports are `COMx`.
- **Webots** supplies `controller`; scripts that may run without Webots guard it (`try: from controller import Robot … except ImportError`).
- **Libraries:** `pupil_apriltags`, `opencv-python`, `numpy`, `pyyaml`, `pyserial`, `flask` (see `requirements.txt`). The ESP32 sketches need the Arduino ESP32 core (3.x LEDC API, legacy for 2.x) and the `ESP32Servo` library.
- **Webots world gap:** `caterpillar_autonomy/worlds/` tracks only `.catterpillar-rover.wbproj`. The `.wbt`, `../aprilTags` and `../protos` the README expects are not all present here; working copies are in `webots-sim1..4`. (World filename is spelled `catterpillar` — keep the spelling.)
- **Geometry kept separate:** Webots ROSbot wheel radius 0.04 m, axle ≈0.22 m; physical wheel Ø 0.160 m, 50 RPM max.

---

## Deployment Notes

| | Dev machine | Deployment target |
|--|-------------|-------------------|
| OS | Windows 11 | Same laptop rides on / tethered to the rover |
| Hardware | Webots, USB webcam | 2× ESP32, 4× Cytron MDD10A (or SmartElex 10D), FlySky FS-iA10B RX, servos, USB webcam |
| Entry point | Webots world | `python main_real.py --camera 0 …` |

- **Transport:** USB serial only. Wi-Fi/TCP is *designed* (same line protocol) but **not implemented** — no firmware or credentials.
- **Motor ESP32 pins:** FL PWM5/DIR17, FR 16/4, RL 18/12, RR 21/22, FlySky iBUS RX GPIO13.
- **Mechanism ESP32 pins (provisional):** arm GPIO25, dump GPIO26. Use an external regulated 5–6 V servo supply with common ground.
- **Firmware upload:** Arduino IDE / `arduino-cli`; compile-time switches `USE_ENCODERS` (motor) and `MECHANISM_ENABLED` (mechanism) are both `false`.
- **Pre-deploy checklist (dev machine):** `py_compile` clean; Webots run reaches `FINISHED` for 0→1→2; `--motor-backend none` run shows correct `[VISION]`/`[NAV]` output; dashboard loads.
- **Hardware smoke test, in order:** (1) wheels raised, `tools/test_smartelex10d.py` or ESP32 `HELLO,1` handshake; (2) camera-only run; (3) low-speed motor run; (4) mechanism only after pins/angles are verified. Fix discrepancies on the dev machine, never on the device.

---

## Known Technical Debt

Numbers refer to Development Rules below.

1. **Rule 1 (no hardcoded parameters):** `rover-waypoints-code/rover-waypoints.py` has a hardcoded `Config` class (baud, arena size, wheel radius 0.1, axle 0.4, speeds) and `WAYPOINT_FILE`. `main_real.py` hardcodes `min_votes=1`/`confirm` args to `AprilTagVision` and `'config/robot.yaml'`-relative paths.
2. **Rule 6 (duplicates):** `webots-sim1..4` are near-identical copies, each containing a full copy of `components/`; `components/` itself is unused by `caterpillar_autonomy`. **Owner instruction (2026-12-03): do not change any duplicated files.** Document only.
3. **No tests** — no `tests/`, no `pytest`, no lint config.
4. **Dead abstraction:** `hardware/base.py` `RobotBackend` is not used; `main_real.py` talks to `DeviceManager` directly.
5. **Stale/contradictory docs:** the `caterpillar_autonomy/README.md` top section says mission IDs are 0=start, **2**=excavation, **1**=dump; `robot.yaml` and the test-build section use 0→1→2 with 1=excavation, 2=dump. `main_real.py` comments say "dump after marker 1". README's "marker size 0.40 m" vs printed 0.190 m. `main_real.py` has a no-op `if … pass` block (~line 178) and a bare `except Exception` in `camera_params`.
6. **Provisional values** (Rule 4): servo pins/angles, `tag_size_m`, camera intrinsics, `open_loop_rpm_calibration`, `axle_track_m`.
7. **Single-point open-loop:** 30 cm excavation advance is timed, not measured; SmartElex has no watchdog; stale-command safety relies on ESP32 300 ms timeout only for the ESP32 backend.
8. **Machine-specific config committed:** `smartelex_port: COM23`, `camera.index: 1`.
9. **`requirements.txt` uses `>=` lower bounds only** (numpy, opencv-contrib-python, pupil-apriltags, PyYAML, pyserial, Flask, reportlab, Pillow) — no upper/major pin, so a future major release can silently break it. `rover-waypoints-code/` has no requirements file at all.
10. **Two `robot_controller.py` + two protocols:** `caterpillar_autonomy/controllers/robot_controller/` and `rover-waypoints-code/` are older approaches; they are not integrated.

---

## Development Rules

1. **No hardcoded parameters.** Every tunable lives in `config/robot.yaml` (source: `CLAUDE-COMMON.md`).
2. **Dev machine first, hardware last** — Webots / `--motor-backend none` before any motor (source: `CLAUDE-COMMON.md` → Deployment Model).
3. **Safety defaults:** a robot that cannot see its required marker stops (`TARGET_NOT_FOUND`); the laptop never issues drive commands while RC is `MANUAL`; the ESP32 stops 300 ms after the last host command. Obstacle avoidance must never silently block marker navigation (`obstacles.enabled: false`, phase 2).
4. **Provisional values must be labelled** in code/config comments and docs until verified on hardware (servo pins/angles, tag size, intrinsics).
5. **Do not average poses across moving frames.** Only same-frame filter passes may be combined (fixed Nov 2026; do not regress).
6. **Do not edit duplicated files** (`webots-sim1..4`, `components/`, `simulations/`) without the owner's say-so; changes go in `caterpillar_autonomy/`.
7. **Sim and physical geometry stay separate** (`webots.*` vs `physical_drive.*`); never reuse one for the other.
8. **Update docs in the same commit** as the code change (`CLAUDE-COMMON.md` → Documentation Discipline).

---

## Project TODO List

Legend: 🔴 Bug / rule violation  |  🟡 Incomplete feature  |  🟢 Not started  |  ✅ Done

The live list is in `TODO.md` (repo root). Highlights: 🔴 tag-size mismatch (0.40 vs 0.190 m) and README mission-ID contradiction; 🟡 mechanism hardware hookup, encoders, Wi-Fi; 🟢 `tests/`, obstacle avoidance.

---

## User Rules

> Copied verbatim from `CLAUDE-COMMON.md` → Standard User Rules, then `PROJ_STARTER.md`. Project-specific overrides are at the very end.

## Standard User Rules (from CLAUDE-COMMON.md)


### Companion Files

Claude must maintain two files in every project root alongside `CLAUDE.md`. Create them on the first session if they do not exist.

#### `TODO.md` — Task Tracker

Tracks what has been done and what still needs doing. Update it whenever a task is started, completed, or discovered.

```markdown
# TODO

## In Progress
- [ ] <task>

## Done
- [x] <task> — <brief note on outcome>

## Not Started
- [ ] <task>
```

Rules:

- Move items from **Not Started → In Progress → Done** as work progresses. Never delete entries; they are the audit trail.
- Add newly discovered tasks immediately — do not hold them until the end of a session.
- Link to the relevant commit hash next to Done items where possible.

#### `Claude_log.md` — Session Log

Records what was actually done, session by session. Append a new entry at the start of every session and fill it in as work proceeds.

```markdown
# Claude Log

## YYYY-MM-DD — <one-line session summary>
- <action taken and outcome>
- <files changed and why>
- <decisions made and rationale>
- <anything left incomplete and why>
```

Rules:

- One dated entry per session. Multiple entries on the same date are allowed if there are distinct work blocks.
- Keep entries factual and concise — not a stream of consciousness. Focus on *what changed* and *why*.
- Both files must be committed alongside any code changes they describe. Never let them drift out of sync.

---

### Documentation Discipline

These rules apply to every session. Documentation is not optional — it is part of completing a task.

#### What must be documented

- **Finalized decisions:** Whenever something is discussed and agreed upon (approach, architecture, tool choice, naming convention, etc.), record it immediately in the relevant file. A decision not written down does not exist.
- **Incidental information:** If useful facts, constraints, or context surface during a prompt (e.g. a hardware pin-out, an API limit, a naming rule), document them in the same session — do not defer to a follow-up.
- **Multi-phase plans:** Any plan with two or more phases must be written down in full before execution begins. Each phase should list: goal, steps, files affected, and success criteria.

#### Where to store things

- **Prefer existing files.** Before creating a new file, check whether the information belongs in `CLAUDE.md`, `CLAUDE-COMMON.md`, `PROJ_STARTER.md`, `TODO.md`, or `Claude_log.md`. Only create a new file if the content genuinely does not fit anywhere existing.
- **If no suitable file exists**, create a `docs/` folder in the repo root and store the document there. Do not scatter files across the repo.
- **One file per concern.** Do not create multiple small files for related topics — consolidate into one document unless the content is clearly distinct.

#### Priority rule

Maintaining accurate documentation takes priority over speed. If a task is complete but the docs are not updated, the task is not done. Update docs in the same commit as the code change — never as a follow-up.

---

### Secrets & Credentials

- **Keys, tokens, and passwords live only in a gitignored `.env` file** (or the OS secret store). Never in source code, `config.yaml`, commits, logs, or chat. Never ask the user to paste a secret into the conversation.
- **Commit a `.env.example`** that lists every variable name with a placeholder value, so a new machine knows what to set.
- **Read secrets from the environment** (`os.environ`, or `python-dotenv` to load `.env`). When one is missing, fail with a message that names the variable — never print its value.
- **Projects that use an external service should ship a small setup-check script** that confirms the variables are present (and, where cheap, makes one live call) so a new machine can be verified in one command.
- **If a secret is ever committed, treat it as compromised.** Rotate it. Removing it from git history is not enough.

---

### Preflight Gates

Some projects have steps that must be completed — with the outcome written down — before any code is written or changed. These are *gates*.

Rules:

- **Each project defines its own gates** in its `CLAUDE.md` under `## Preflight Gates`, in the order they apply. Delete the section if the project has none.
- **Claude must not write or modify the code a gate covers until that gate is cleared** and its outcome recorded in `Claude_log.md` (and in `docs/` if it is a durable decision).
- **Every gate carries a one-line "why this exists"** — the cost that was paid without it. A gate with no evidence behind it is only a suggestion.
- **Re-run a gate when its inputs change** — a new data source, a new machine, a new deployment target.

Generic example gates. Adopt, adapt, or replace them:

1. **Understand the existing state before changing anything.** Before touching anything that reads or transforms existing data (a database, an API, a dataset, a legacy codebase), build a factual picture of what actually exists and write it down:
   - **Inventory:** what is there, where it lives, how much, in what format.
   - **Provenance:** where it came from and how far it can be trusted. Every result built on it inherits that caveat.
   - **Coverage gaps:** what it does *not* contain. State this explicitly so results never imply more than the data supports.
   - **Environment dependence:** which values only hold for this scale, device, or setup and will not transfer.
   - **Read-only sources stay read-only.**
2. **Survey the environment before development.** Run `tools/compute_survey.py` (CPU, RAM, disk, GPU) and record the output. Then check that the code will actually use what is there (e.g. a GPU that a default CPU-only install silently ignores) and does not assume anything that is not.
3. **Confirm where it will run, first.** Before choosing a platform, framework, or architecture, answer and record:
   - Where does it run in the end — cloud, on-prem server, laptop, single-board computer, microcontroller? Online or offline?
   - What are the target's limits — latency, CPU/GPU, memory, storage?
   - Which artifacts must be exportable, and does the chosen platform let them leave? (A hosted tool that only exposes an API is a dead end for an offline target.)
   - What is the fallback if the first candidate is too heavy for the target?

---

### Deployment Model

**The hard rule: write and test on the development machine first. Hardware comes last.**

This applies to every project that has a hardware target (Raspberry Pi, Arduino, embedded Linux, remote server). It is not optional.

#### Stages — always in this order

1. **Code on dev machine** — write all logic, module interfaces, and data flows on the laptop/desktop. The dev machine is Windows or Linux; it has no GPIO, no I2C, no serial ports.
2. **Test on dev machine** — run the full test suite (`pytest`). Verify the feature works end-to-end using the simulation/dev stack (fake sensors, mock hardware, local SQLite). Fix all failures before moving on.
3. **Review for hardware impact** — before touching the device, explicitly state which parts of the change touch real hardware (GPIO pins, I2C addresses, serial ports, baud rates) and which parts are pure logic.
4. **Deploy to hardware** — only after steps 1–3 are complete. Transfer code via `git pull`, `rsync`, `scp`, or `arduino-cli` as appropriate for the project. Run the hardware smoke test.
5. **Verify on hardware** — run the hardware-specific test or verification script. Note any behaviour difference from simulation. If there is a discrepancy, fix it on the dev machine (step 1) and repeat — never patch directly on the device.

#### Rules that follow from this

- **Every hardware driver must have a simulated equivalent** that runs on the dev machine and produces the same data shape and exceptions. Code written without a simulation path cannot be tested in stage 2 and breaks the workflow.
- **Never hardcode hardware addresses, port names, or pin numbers in driver files.** They go in `config.yaml` and are passed as parameters. This lets the same code run in simulation (with dev values) and on hardware (with real values).
- **When proposing a change**, always separate it into: (a) logic that can be fully verified on the dev machine, and (b) hardware-specific parts that need device testing. State both explicitly so the user knows what to test where.
- **Never instruct the user to "just run it on the device"** as a substitute for a dev-machine test. If a test cannot be run on the dev machine due to a hardware dependency, say so clearly and explain what the device test will verify.

---

### Commands & Workflow

- **Always activate the project virtualenv before running any Python command.** Use `source venv/bin/activate` (Linux/macOS) or `venv\Scripts\activate` (Windows). Never invoke `python` or `pip` bare without the venv active.
- **No hardcoded parameters.** Thresholds, paths, device indices, ports, hyperparameters, URLs, and every other tunable live in a `config.yaml` and are passed in as parameters — never inline in code. This applies to every project, not only those with hardware.
- Track all dependencies in `requirements.txt`. Pin at least the major version. Run `pip freeze > requirements.txt` after installing anything new.
- A migration to `uv` is planned. Flag `uv` as a recommended replacement whenever suggesting new tooling or packaging steps.
- Run lints (`python -m py_compile` at minimum, `flake8` or `ruff` if configured) and the test suite before every commit.

---

---

## Personal Preferences (from PROJ_STARTER.md)

## Interaction Rules

- **Always open every response with "ok KLM"** followed by a one-line statement of what you are about to do or answer. Examples: "ok KLM, to answer your question —", "ok KLM, let me do this —", "ok KLM, here's what I found —". Never skip this opener, even for short replies.

- **Every git commit must include a co-author trailer** for `kl mithunvel <klm@smtw.in>`. Add the following line at the end of every commit message body (after a blank line):

  ```
  Co-authored-by: kl mithunvel <klm@smtw.in>
  ```

- **Always explain before acting.** Before making any code changes, edits, or file writes, describe exactly what you are going to do and wait for explicit confirmation from the user. List every file that will be changed and what will change in each. Do not proceed until the user says to go ahead.

---

## Software Engineering Preferences

- **DRY (Don't Repeat Yourself):** Extract shared logic into reusable functions. Avoid copy-pasting code blocks.
- **Testing is important:** Write tests for new functionality. Cover the happy path and key failure modes. Use `pytest`; tests live in `tests/`.
- **Consider edge cases:** Think about nulls, empty inputs, boundary values, and concurrent access. Clarify with me if requirements are ambiguous.
- **Explicit over implicit and clever:** Write clear, readable code. Avoid magic numbers, obscure one-liners, and hidden side effects. If someone has to puzzle over what it does, rewrite it.
- **Proper error handling:** Handle errors at the right level. Return meaningful messages. Don't silently swallow exceptions.
- **Deprecation:** Never use deprecated APIs, functions, or modules. If found, rewrite to avoid them after consulting me.

---

## General Principles

- **Simplicity first:** Minimal, straightforward code. No over-engineering.
- **Explain always:** Document your code and decisions. Explain choices and how things work.
- **Backend-heavy:** Prefer logic in the backend; keep frontends thin.

---

## Tech Stack Preferences

| Layer | Choice | Notes |
|-------|--------|-------|
| Languages | Python (latest stable), JavaScript/TypeScript | |
| Backend frameworks | Flask, FastAPI | Flag when FastAPI would be a better fit than Flask |
| Frontend frameworks | Vanilla JS / lightweight frameworks | Keep it simple |
| Python GUI | Tkinter | When a desktop UI is needed |
| Database | SQLite (preferred for local/app data) | Never write to read-only external sources |
| Python packaging | pip + venv | Planned migration to `uv` — flag when recommended |
| Configuration | YAML | For all settings and config files |
| Infrastructure | Windows, Debian/Raspberry Pi OS, Ubuntu LTS | Guard any OS-specific code behind checks |

---

## Commit Message Style

Use imperative mood, short subject line (≤ 72 chars), no trailing period:

```
Add CLAUDE.md for project X
Update TODO list after database integration
Fix Key Conventions section for encoding bug
Add Schema Reference for new data source
```

Do not use vague messages like `update`, `fix stuff`, or `changes`.

---

### Project-Specific Overrides

- **Log file location:** the session log lives at `.CLAUDE/CLAUDE-LOG.md` (not root `Claude_log.md` as `CLAUDE-COMMON.md` says). `TODO.md` stays in the repo root.
- **Duplicated files are read-only:** do not modify `webots-sim1..4`, `components/` or `simulations/` (owner instruction, 2026-12-03). Document them instead.
- **Hardware commands:** never run anything that sends motor commands to a real serial port without the owner explicitly confirming the wheels are raised and a power cut-off is reachable.
- **Commit trailer:** the Claude Code session attribution line and the `Co-authored-by: kl mithunvel <klm@smtw.in>` trailer both go on commits.
