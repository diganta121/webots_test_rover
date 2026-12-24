> Reference, moved here word for word from `.CLAUDE/CLAUDE.md` on 2026-12-25 to keep the files every agent loads short. Load only the section you need (search for the
> heading). Short version and rules: `/AGENTS.md`. When a fact changes, change it here; when a RULE changes, change it in `AGENTS.md` too.

# Project details (reference)

> **IMPORTANT:** Read `CLAUDE-COMMON.md` first — it contains general must-follow instructions (companion files, deployment model, workflow, template structure). This file contains repo-specific instructions. Anything here overrides `CLAUDE-COMMON.md`.
>
> **Also read `PROJ_STARTER.md`** — the owner's personal preferences (interaction rules, coding standards, tech stack, commit style).
>
> **Then read `../caterpillar_autonomy/CLAUDE.md`** before touching any code in the main stack. It is the stack's developer handover (architecture, frames and units, 23 invariants, "where to change things", testing). This file does not repeat it.
>
> `CLAUDE-COMMON.md` is a shared file from another repo — do not edit it; tell the owner if a change is needed.


---

## Project Overview

**What it is.** Autonomy stack for a Caterpillar / Lunabotics-style rover (about 1.5 × 0.75 m, skid steer, 1-DOF arm + dump servo) competing in a 9 × 5 m arena with three AprilTag markers (`tag36h11`), rocks and craters. A laptop (later possibly a Jetson Orin Nano) runs the Python core; ESP32 boards drive the motors, read a LiDAR + IMU and run the mechanism. **One core, three front ends:** the real rover (default), Webots, and a fast kinematic simulator.

**Who.** The code was written by the owner's friend (GitHub `diganta121`, remote `origin`); `kl mithunvel` (the owner of this brief) is taking the project over. **Licence:** `LICENSE` (kept from the Claude template). **Version:** `VERSION` = 0.1 (not maintained by the friend's work).

**History in one line.** v1 marker follower (`main`) → v3 `autonomy/` rewrite → v4 multi-rate/UKF → v5.1 Behaviour tab/YOLO/filter bank → v6 record-replay/Jetson → `ai-vlm` (local VLM, mono depth, RealSense). All of v3–`ai-vlm` is merged here. `rules-2026` and `calib-lab` (the friend's best code) are local branches on this laptop and are contained in **`v7-realsense-3d`** (V7 RealSense / terrain / VIO + the v8 work of 2026-12-06, `docs/archive/PLAN_v8.md`). `v7-realsense-3d` is on GitHub since 2026-12-06 (carrying the other two); its work now lives on **`nav/realsense-explorer`** (the working branch since 2026-12-14; `main` = `20883de` is an ancestor of it, so the pull request is a fast-forward and is still to be opened) — see `docs/BRANCHES.md`.

### Repository map

| Path | What it is | Status |
|------|------------|--------|
| `caterpillar_autonomy/` | **The stack.** `autonomy/` (core, navigator, mission, safety, SLAM, filters, vision, dashboard; `sim/` simulator, `ai/` VLM + mono depth, `web/` dashboard UI), `adapters/` (hardware, Webots, RealSense, replay), `firmware/` (ESP32 sketches), `config/` (`robot.yaml` ~600 lines, `arena.yaml`), `tools/`, `tests/` (33 files), `worlds/`, `models/`, `data/`, `ai_results/`. Entry points: `main_real.py`, `main_sim.py`, `main_replay.py`, `controllers/caterpillar_controller/` (Webots). | Active |
| `rover-waypoints-code/` | Older click-waypoint driver with its own serial protocol (`IDENT?`, `M,l,r`) and 3 sketches. | Superseded, undocumented |
| `esp-ARM-dump-automation/` | Standalone PCA9685 + time-of-flight scoop/dump sketch. | Experimental |
| `webots-sim1` … `webots-sim4` | Near-identical snapshots of the first Webots controller + worlds + protos, each with a copy of `components/`. | **Duplicates — do not edit** |
| `components/`, `simulations/` | PythonRobotics-style library and demos; not imported by the stack. | Reference |
| `docs/` | `README.md` (index of every doc), `BRANCHES.md` (merge record), `CAC2027_BUILD_ANALYSIS.md` (2027 rules vs this build), `ROS_GUI_PLAN.md` (ROS 2 GUI plan), `archive/` (v2 docs). | New |
| `reference/ROS_LAB/` | **Git submodule** of `KL-Mithunvel/ROS_LAB` (the owner's ROS 2 work; reference for the ROS GUI). Read-only; init with `git submodule update --init reference/ROS_LAB`, **not** `--recursive`. | Reference |
| `.CLAUDE/` | AI rules, index, log, skills. | — |
| `tools/compute_survey.py` | Compute survey from the template. | Template tooling |

Documentation index: `docs/README.md`.

---

## Preflight Gates

Cleared **in order** before writing or changing the code a gate covers; record the outcome in `.CLAUDE/CLAUDE-LOG.md`.

1. **Physical safety before any motor command.** Wheels lifted, a physical power cut-off within reach, lowest practical speed, dashboard E-STOP and RC channel CH5 (> 1500 = manual) working. The rover never moves until **Start** is pressed (or `--autostart`). Run the dashboard **Self-test** top to bottom on a new rover. *Why:* the friend found a closed-loop turn with no sign check that spun until timeout, and a wrong IMU sign that wiggled for 90 s.
2. **Read the invariants.** `caterpillar_autonomy/CLAUDE.md` → Invariants (safety supervisor is the last step before the motors; any exception stops the rover; motor firmware protocol is the owner's; tests must not touch `user_overrides.yaml` or `data/`). *Why:* each exists because breaking it hurt in testing.
3. **Confirm which branch/code the rover will run.** The current code is `nav/realsense-explorer` (contains `v7-realsense-3d`, `rules-2026`, `calib-lab`; see `docs/BRANCHES.md`); `main` is 117 commits behind it. Do not assume `main` is what ran on the rover. *Why:* the friend's CONTEXT.md says the rover was last run from a different checkout.
4. **Survey the environment before compute-heavy work** (`tools/compute_survey.py`) — YOLO/VLM/mono-depth are GPU-hungry; the stack targets Python 3.10 (Jetson) as a hard floor and runs on 3.13 here.
5. **Confirm where it runs** — laptop + USB (default), Jetson (untested), Webots, kinematic sim. Hardware last (see `CLAUDE-COMMON.md` → Deployment Model).

---

## Running the System

PowerShell, from `caterpillar_autonomy/`. Create/activate a venv first (`py -3.10` or `py -3.13` both exist here; the stack must stay 3.10-compatible).

```powershell
cd caterpillar_autonomy
python -m venv .venv ; .\.venv\Scripts\Activate.ps1
pip install -r requirements.txt            # numpy, opencv-python, pyyaml, pyserial (+ optional extras, see file)
# optional: pupil-apriltags, ultralytics (YOLO), pyrealsense2 (RealSense), see requirements.txt / models/README.md

python main_sim.py                         # kinematic simulator, rulebook arena, stage 6, dashboard
python main_real.py                        # REAL rover, stage 1 (camera); dashboard http://127.0.0.1:8765
python main_real.py --stage 5 --lidar tcp://192.168.4.1:8888 --motor-port COM7
python main_replay.py                      # replay a recorded run
python tools/run_part.py imu               # one part on its own: lidar imu camera depth map motors calibrate pattern tune
python -m unittest discover -s tests       # v7-realsense-3d: 674 tests, ~28 min, 3 known failures (TODO.md -> REGR)
python -m unittest tests.test_realsense    # one file
```

Webots: open `worlds/lunar_arena.wbt` (or `catterpillar-rover.wbt`), robot controller `caterpillar_controller`. `tools/make_world.py` regenerates the world from the layout.

**Stages 0–6** add capability: 0 nothing moves · 1 camera · 2 + IMU · 3 + encoders · 4 + pose filter · 5 + LiDAR + SLAM · 6 + mechanism. Depth, YOLO, visual odometry and the AI modules are switches on top (all AI off by default).

Calibration order and measured accuracy: `caterpillar_autonomy/CALIBRATION.md`. Step-by-step use of every part: `USAGE.md`.

---

## Architecture

Full detail in `caterpillar_autonomy/CLAUDE.md` and `FLOW.md`. Summary:

```
 adapters/ (hardware | webots_io | sim | replay)           autonomy/app.py  App.tick():
   SensorFrame {image, imu, wheels, lidar, depth, mech,  ──►  frame = io.read_frame()
                manual, link_ok, truth, aux}                    cmd   = core.step(frame)
                                                                io.apply(cmd)
 AutonomyCore.step (autonomy/core.py):
   IMU heading/motion → odometry choice → PoseUKF (EKF/PF via FilterBank)
   → VisionWorker thread: tag detect + ground VO + visual gyro (results moved to "now" via PoseHistory)
   → SLAM (landmarks, scan match, loop closure) → OccupancyGrid / potential field
   → depth + YOLO (several models) → ObstacleMap
   → Navigator (inside Mission) → SafetySupervisor → DriveCommand   (safety is ALWAYS last)
```

- **Config is one dict:** `config/robot.yaml` → profile overlay (`webots|hardware`) → `config/user_overrides.yaml` (written by the dashboard) → code overrides → world injection. Code checks `core.f[...]` features, never the stage number.
- **Default navigation (2026-12-25):** `rover.sh up` / `rover.ps1 up` start `--nav explorer`: Nav2 (Smac 2D + Regulated Pure Pursuit) drives on our 3D floor map (`autonomy/terrain/`, own-process route planner, `autonomy/ladder.py` for a blocked way); `--nav native` = our own navigator. The floor map steers in the simulators and only records on `hw` (`--floor-map record|steer`). Results and failures: `caterpillar_autonomy/EXPLORER.md`. Real rover: UNVERIFIED.
- **Multi-rate:** camera thread, vision worker thread, serial reader threads and the control loop run at their own rates; every datum carries its measured time.
- **Frames:** internal x right / y up / yaw CCW rad; layout/display y down. Most bugs come from here — read "Frames and units" in the stack's `CLAUDE.md`.
- **Hardware:** ESP32 #1 motors (`motor_esp32.ino`, `HELLO,1` / `DRIVE,seq,l,r` / `STOP,seq` / `RC,ch5,l,r`, CH5 > 1500 = manual; **protocol is the owner's, do not change**); ESP32 #2 Delta2C-PRO LiDAR + BNO055 IMU (magnetometer **off**, rulebook) (`lidar_imu_esp32`); mechanism ESP32 NACKs every action until servo angles are set and `LIMITS_CONFIRMED = true`. SmartElex is no longer supported ("ESP32-only hardware").
- **Dashboard:** standard-library `http.server` (`ThreadingHTTPServer`, no Flask) in `autonomy/dashboard.py` + `autonomy/web/`; tabs Dashboard · Setup · Sensors & graphs · Vision/SLAM · Behaviour · Tools · Connections · Log · Runs. **No authentication** — keep `dashboard.host` at 127.0.0.1.

---

## Key Modules

Do not duplicate the module list here — the authoritative per-module map is `caterpillar_autonomy/CLAUDE.md` ("Where to change things" and the v5 / A11 / v6 / A12–13 / ai-vlm addition paragraphs) and the tree in `caterpillar_autonomy/README.md`. Entry points to know: `autonomy/app.py` (`App`, `PARAMS`, `TOGGLES` = dashboard sliders/switches), `autonomy/core.py` (`AutonomyCore.step`), `autonomy/navigator.py` + `fsm_spec.py` (search/approach/avoid state machine and its spec), `autonomy/mission.py`, `autonomy/safety.py`, `adapters/hardware.py`, `adapters/webots_io.py`.

---

## Data Files

| File / dir | Tracked? | Notes |
|------------|----------|-------|
| `caterpillar_autonomy/config/robot.yaml` | yes | Every tunable, commented; `CALIBRATE` marks placeholders. |
| `caterpillar_autonomy/config/arena.yaml` | yes | Arena drawing; **tag positions are placeholders** (rulebook gives zones, not poses). |
| `caterpillar_autonomy/config/user_overrides.yaml` | **no** (untracked since 2026-12-10) | Personal live settings written by the dashboard. Start a machine from `user_overrides.example.yaml`; the rover from `user_overrides.field.yaml` (both tracked). Never commit / reset it. |
| `caterpillar_autonomy/data/*` | **no** (only `data/.keep` is tracked) | Runtime pose/map memory (`last_pose.json`, `grid.npz`, `layout.json`, …). Tests redirect it via `CATERPILLAR_DATA_DIR`. |
| `caterpillar_autonomy/logs/` | no (gitignored) | Run logs, `.jsonl` etc. |
| `caterpillar_autonomy/models/` | partly | YOLO weights, licences and checksums in `models/README.md`; rock/crater weights not supplied. |
| `caterpillar_autonomy/ai_results/` | yes | VLM experiment outputs (one 3,300-line JSON). |
| `__pycache__/`, `*.pyc` | no | Untracked 2026-12-03. |
| `.env`, `/data/` (repo root) | never | No secrets used today. |

---

## Platform Constraints

- Dev machine: Windows 11, PowerShell; Python 3.13.7 and 3.10 installed. Serial ports are `COMx`; Windows timer boost is used for the 20–200 Hz control loop.
- **Python 3.10 compatibility is a hard requirement** (Jetson); `tests/test_hostinfo.py` fails on newer syntax.
- Libraries are optional-by-guard: `pupil_apriltags` (falls back to OpenCV), `ultralytics`, `pyrealsense2`, Webots `controller` (adapters guard the import).
- NVIDIA GPU optional for YOLO (CUDA torch install command in `models/README.md`); Jetson TensorRT/V4L2/GStreamer paths are **untested on a Jetson**.
- Hardware verified only partly (friend's notes): both new ESP32 sketches are **uncompiled**; RealSense D435i tested on a desk only; 2026 arena-edge protections only in simulation.

---

## Deployment Notes

| | Dev machine | Rover |
|--|-------------|-------|
| OS | Windows 11 | Windows laptop (current) / Jetson Orin Nano (planned) |
| Hardware | none; Webots + kinematic sim | Motor ESP32 (COM9 last seen), sensor ESP32 LiDAR+BNO055 (COM3), Intel RealSense D435i, FlySky RC, mechanism ESP32 |
| Entry point | `main_sim.py` / Webots | `main_real.py` |

- Transport: USB serial; the sensor board also speaks TCP port 8888.
- Pre-deploy (dev machine): `python -m unittest discover -s tests` with only the known failures; `python main_sim.py` completes a mission; `python tools/run_part.py <part>` for any part you touched.
- On the rover, in this order (friend's CONTEXT.md §6): Connections tab (motor, sensor, camera, empty problems list) → depth switch + "Depth floor calibration" self-test on a flat floor → "Turn direction and size" and "Camera focal length" self-tests → for the 2026 arena `arena_edge.walls: acrylic` (from `calib-lab`, in `v7-realsense-3d`) → record runs with `--record`. For the v8 code follow `caterpillar_autonomy/ROVER_DAY.md` (debug mode first).
- Fix discrepancies on the dev machine, never on the device.

---

## Known Technical Debt

1. **`main` is behind:** all v7 and later work (incl. `rules-2026`, `calib-lab`) is on `nav/realsense-explorer` (117 commits ahead of `main`, which is its ancestor); pull request not yet opened. `perf/terrain-step` (same tip) and `update-main-2026-12-24` also wait for one (`docs/BRANCHES.md`).
2. **Personal state** (`config/user_overrides.yaml`, `data/*`) is untracked since 2026-12-10 and `user_overrides.example.yaml` exists. Old clones may still hold the tracked copies: copy them away before merging.
3. **Tests.** Historical full run on the merged branch (2026-12-03): 319 tests, 3 failures, 2 errors, 723 s. Rechecked selected items on Python 3.13.17 on 2026-12-12: `matplotlib` is in `requirements.txt`; `tests.test_runlog` passes 3/3; the old VO-scale and stage-1 standoff failures both pass. `test_imu_mount_calibration_on_a_rotated_imu` still fails: estimated mount matrix is 10.13° from truth vs an 8° limit. Investigate the calibration estimator; do not relax the threshold without a better estimate.
4. **Back-off livelock next to a wall** (open item 1 in CONTEXT.md; reproduce with `tools/fuzz_core.py`, in `v7-realsense-3d`); Stage 1 is not wall-safe. `NO_PATH` reaches the mission since v8 (LEAD2 recovery, competition mode).
5. **Provisional values:** `camera.pitch_deg` (-10°, never measured), `vision.tag_size_m` 0.2683 (probably a FOV compensation; printed tag must be measured), `depth.z_m/pitch_deg` defaults must equal the camera mount, tag positions in `arena.yaml`, mechanism servo angles/`LIMITS_CONFIRMED`, encoder feed (`USE_ENCODERS=false`).
6. **Unverified on hardware:** ESP32 sketches uncompiled, BNO055 gyro units (self-test checks), Jetson, sunlight/sand for RealSense, YOLO pothole model (trained on road photos).
7. **Duplicates:** `webots-sim1..4` and `components/` (copied into each sim). Owner instruction 2026-12-03: **do not edit them**; document only.
8. **Superseded code kept:** `rover-waypoints-code/` (hardcoded `Config`, own protocol, no requirements file, no docs) and `esp-ARM-dump-automation/`.
9. **Doc drift** (fixed 2026-12-06 on `v7-realsense-3d`: stack README doc list and test count, `docs/README.md` index; `CALIB_LAB.md`, `FINDINGS_FUZZ.md`, `RL_NOTES.md` are present there). `main` still has the old lists until the PR. Finished reports moved to `caterpillar_autonomy/reports/` on 2026-12-24; `TASKS_v7.json`, `PROMPT_v7_AUTONOMOUS.md` and code comments still name them without a path.
10. **No `requirements.txt` pins** — `numpy`, `opencv-python`, `pyyaml`, `pyserial` unpinned (`requirements-jetson.txt` exists).
11. **Root-level `VERSION`/`LICENSE`** come from the Claude template and say nothing about the rover.
12. **Webots marker 1 is not visually detected during the tag tour.** In an 80-second temporary Webots run (physical rocks/craters removed; internal arena map left unchanged), tags 0 and 2 were detected but tag 1 was never observed. The mission still marked the map standoff for tag 1 as arrived and completed, so completion does not prove every marker was seen. Check marker 1's placement/facing and camera visibility, and consider requiring a visual tag confirmation before counting a marker-tour step as complete. The same run produced no depth crater cells or newly learned obstacles after adding the local-floor fit band; real-camera noise remains unverified.

---

## Development Rules

1. **The stack's invariants in `caterpillar_autonomy/CLAUDE.md` are binding** (safety supervisor last; any core exception stops the rover; spin cap ≤ 720°; turn guards; pose-filter API parity; YOLO never blocks; tests isolated; …). Do not weaken one without the owner.
2. **No hardcoded parameters** — everything tunable is in `config/robot.yaml` (commented) and, if useful live, `app.PARAMS` / `app.TOGGLES`.
3. **Dev machine first, hardware last** (`CLAUDE-COMMON.md` → Deployment Model).
4. **The motor firmware protocol is the owner's — do not change it.** If you change the sensor-board protocol, change `firmware/lidar_imu_esp32/*.ino`, `autonomy/delta2c.py` and `tests/test_imu.py::ParseTests` together.
5. **Label provisional values** (`CALIBRATE` in `robot.yaml`) until measured on the rover.
6. **Do not edit duplicated files** (`webots-sim1..4`, `components/`, `simulations/`) without the owner's say-so.
7. **New branches are cut from `main`** (the friend's rule was "from cac-autonomy-v4"; `main` now contains it). Never push to `main` directly — use a PR.
8. **Docs in the same commit as the code**, indexed in `docs/README.md` and `.CLAUDE/CLAUDE_INDEX.md`.

---

## Owner Directives for `nav/realsense-explorer` (binding, repeated by the owner; 2026-12-14)

1. **No LiDAR anywhere.** Use depth camera, IMU, wheels, tags and a **real 3D map / 3D SLAM** (rtabmap + Nav2), then floor fit. A 2D lidar slice produced phantom walls (they were hills). Real arena walls are acrylic (not reliably seen by lidar or depth): be **less dependent on wall fit**.
2. **Lost behaviour:** spin around and explore until a marker is found, then localise from it.
3. **Dither detector:** going front/back in the same place with no task must switch to a different recovery mode and truly recover, hands-off.
4. **Real-life sim assumptions:** high camera; many tiny obstacles and craters (smaller than the bot); no steep slopes; a crater deeper than about 30 cm is unrecoverable. Preset: `worlds/v7_terrain_real.wbt` (unverified). Human-placed tags are slightly shifted and rotated: test it.
5. **Zone mission:** zones come as x,y offsets from the start origin; drive there as waypoints (no tag search); excavation tolerance 0.5 m or more and the dig spot shifts sideways each cycle; dump judged on distance alone; markers only in the start zone.
6. **Hard limit: 4 full cycles (excavate then dump) DONE within 1800 s**, consistently, on v7_terrain easy, medium and hard, with a 3D map export. Randomise start orientation and rocks (`--randomize`).
7. **Verify by watching the behaviour** in a visible run (`tools/terrain_eval.py --webots --show`), not only by tests. Keep `EXPLORER.md` current. Never commit unless asked.

(Also saved in the Claude memory files `explorer-owner-directives` and `explorer-run-state`.)

---

## Project TODO List

Legend: 🔴 Bug / rule violation  |  🟡 Incomplete feature  |  🟢 Not started  |  ✅ Done

Live list: `TODO.md` (repo root). Top items: 🟡 PR `nav/realsense-explorer` (contains v7 / v8 / `rules-2026` / `calib-lab` / the Nav2 default) into `main`; 🟡 `medium` on the final code in Webots; 🔴 first rover run of the new navigation (everything UNVERIFIED); 🟡 first rover run of the merged code (verify friend's "next steps"); 🟢 fix the known failing tests.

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
