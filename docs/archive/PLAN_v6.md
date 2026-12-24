# v6 plan (main branch): Jetson + GPU, record / replay, run trace + path drawing, pose-filter selector

Written 2026-11-30 before any code. The AI / vision-language work is a separate branch with its own plan: `PLAN_AI.md`.
CLAUDE.md invariants apply to everything here (safety last, core exception stops the rover, motor protocol unchanged,
tests never touch `config/user_overrides.yaml` / `data/`, no magnetometer, 720 deg spin cap).

Decisions from the owner (2026-11-30):
* **No password on any dashboard.** (The REVIEW.md item "dashboard token auth" is dropped; keep `dashboard.host` at 127.0.0.1 or a trusted network.)
* Everything must run later on a **Jetson Orin Nano** too; refinements that help both (GPU etc.) are welcome.
* Record and replay of runs.
* Pose filters: one switch between the filters that work; **drop the particle filter if it is not reliable** for this use.
* Logging the owner AND Claude can read: what the rover tries to do, and a **drawing of the path it actually drove**.

---

## C1. Jetson Orin Nano + GPU (laptop and Jetson)

Requirements
* The same code runs on Windows x86-64 (laptop, RTX 4050, CUDA) and Linux aarch64 (Jetson Orin Nano, JetPack 6, Python 3.10).
* No Python syntax newer than 3.10 (JetPack 6 ships 3.10). Checked by a test (compile every file with `feature_version=(3, 10)`).
* GPU used automatically when present: YOLO on CUDA with fp16; on the Jetson optionally a TensorRT engine (exported once, cached).
* Windows-only pieces (timer boost, DirectShow / MSMF) stay guarded; Linux gets V4L2 and an optional GStreamer pipeline (CSI camera `nvarguscamerasrc`, or a USB camera through `v4l2src`).
* A platform report (OS, arch, Jetson model, JetPack, CUDA, GPU, RAM, CPU count) in the health panel / log, and suggested settings per platform.

How
* `autonomy/platform.py`: `info()` (cached, never raises), `is_jetson()`, `overlay(cfg)` = settings for the detected platform from `platforms.<name>` in robot.yaml (applied in `load_config` when `platform.auto: true`, BEFORE user overrides so the user still wins).
* `platforms.jetson`: YOLO `imgsz` 416 / `half` / `engine: tensorrt`, `vision.nthreads 4`, `runtime.control_hz 50`, camera backend `v4l2`.
* `yolo.py`: `half: auto` (fp16 on CUDA), `engine: off | tensorrt | auto` -> `ultralytics export(format="engine", half, imgsz)` to `<weights>.<imgsz>.engine` once; on any failure fall back to the .pt and say why.
* `adapters/hardware.py`: backend `v4l2` and `gstreamer` (`camera.gstreamer` pipeline string with `{index} {width} {height} {fps}`), auto = DirectShow/MSMF on Windows, V4L2 on Linux.
* `requirements-jetson.txt` + `JETSON.md` (JetPack 6 setup, NVIDIA torch wheel, pupil-apriltags build, `nvpmodel` / `jetson_clocks`, serial port names, camera, first checks, what was NOT tested: no Jetson here).
* Laptop: install the CUDA build of torch (cu132 wheel matching torch 2.15) and measure YOLO on the GPU (`tools/bench_vision.py --yolo`).

## C2. Record and replay

Requirements
* Record every control tick: the `SensorFrame` (images JPEG-compressed, only when new), the command sent, and a small status snapshot (pose, mode).
* Replay through a fresh core with the SAME or a CHANGED config (try a new setting on yesterday's rover run), as fast as possible (tool) or at recorded speed with the dashboard (App on a replay adapter).
* Compare: the replayed commands / poses against the recorded ones (first divergence, RMS).
* Never slows the control loop: writing on a background thread with a bounded queue (drops and counts if the disk is slow).
* Start / stop from the dashboard (switch) and `--record` on the command line; size limit (`record.max_mb`).

How
* `autonomy/recorder.py`: `Recorder(dir, cfg)` -> `recordings/<time>_<profile>/` with `meta.json` (config snapshot, git rev, platform) and `ticks.pkl` (pickle stream of dicts; image as JPEG bytes). `RecordingReader` iterates it.
* `adapters/replay_io.py`: `ReplayIO(path, speed, loop)` implements the adapter interface (`read_frame` returns the recorded frames, `apply` keeps the replayed command); `main_replay.py` = App + dashboard on a recording.
* `tools/replay.py rec_dir [--set k=v]`: offline replay, prints divergence statistics, writes a new run log (so C3 can draw both).
* App hook: in `tick()` after `core.step`, `recorder.add(frame, cmd, status)`.

## C3. Run trace + path drawing

Requirements
* The existing run log (`logs/*.jsonl`, status samples at 5 Hz + events) stays the source; add what is missing for "what is it trying to do": the planned route, the current goal point, the node, the narrative (already), commands (already).
* `tools/plot_run.py log.jsonl`: one PNG: arena + markers + obstacles, the estimated path coloured by what the rover was doing (approach / search / avoid / goto ...), the true path (simulator / Webots), tag sightings, events (faults, safety stops, mode changes) as numbered pins with a legend, plus time plots (speed, turn rate, pose error, tag range). `--summary` prints a text timeline that Claude can read (mode changes, faults, distances, pose error statistics).
* Dashboard **Runs** tab: list the logs, pick one, draw the path on the arena with a time slider; the narrative / mode / command at the slider time.
* Works on the old logs (rover logs of 2026-11-26 included).

How
* `autonomy/runlog.py`: parse a log file into arrays (t, pose, truth, mode, node, target, cmd, tags) + events; decimate; used by the tool and the dashboard (`/api/runs`, `/api/run?name=`).
* Status sample gets `plan` (the current route points, rate-limited) and `goal` (target point in the world).

## C4. Pose filters: one selector, PF decision

Requirements
* Measure the particle filter against the UKF / EKF on many seeds and scenarios (normal run, wrong start pose, long tag-less stretch, slip). Drop it if it is not clearly reliable.
* One selector in the dashboard (Live tab, Pose filter group) listing only what works: e.g. `UKF`, `EKF`, `UKF + EKF shadow`, `fuse UKF+EKF`, `chain UKF -> EKF`.

How
* `tools/bench_filters.py --seeds 20` (extend) and a few `run_mission` runs with `ekf.kind: pf`; numbers into this file.
* If dropped: remove `PosePF` from `filters.py`, its config keys, sliders, tests; `FilterBank` keeps EKF / UKF members.

## C5. Docs and tests
* Tests: platform (no syntax > 3.10, overlay precedence), recorder round trip + replay determinism in the kinematic simulator, runlog parsing + plot on a synthetic log, filter selector.
* README / USAGE / CLAUDE / CALIBRATION updated; REVIEW.md todo ticked.

## Status (2026-11-30, end of the session)

| Item | State | Where / numbers |
|---|---|---|
| No dashboard password | done (nothing added; the REVIEW.md auth item is dropped) | keep `dashboard.host` 127.0.0.1 or a trusted network |
| C1 Python 3.10 | done | all 106 files compile under a real CPython 3.10.22 (uv), 99 tests of 9 files pass under 3.10 (819 s); `tests/test_hostinfo.py` keeps it so (ast `feature_version=(3, 10)` + a tokenizer check for 3.12-only f-string quotes) |
| C1 platform overlay | done | `autonomy/hostinfo.py` (named so, not platform.py: it would shadow Python's module); `platform:` / `platforms:` in robot.yaml; applied for the hardware profile after the profile and before user_overrides (tests: precedence, auto off, webots untouched); host info in the first log line and `status.host` |
| C1 YOLO GPU | done, measured | laptop RTX 4050 with CUDA torch: yolov8n 640 px fp16 6-9 ms (CPU 416 px: 508 ms median), pothole v8s 8-12 ms (CPU 663 ms); 74 MB VRAM. Through the app's backend (thread + pre/post-processing) ~60-75 ms median: the Python side, not the GPU, dominates. Newer ultralytics renamed `half` to `quantize=16` (warned on every call): `yolo.fp16_kwargs()` picks the right one |
| C1 TensorRT | written, NOT tested (no tensorrt here) | `yolo.engine: tensorrt` exports `<weights>.<imgsz>[.fp16].engine` once, falls back to the .pt with the reason in the model's note |
| C1 camera on Linux | written, NOT tested (no Linux camera here) | `camera.backend: v4l2 | gstreamer`, `camera.gstreamer` pipeline (default: Jetson CSI `nvarguscamerasrc`) |
| C1 docs | done | `JETSON.md`, `requirements-jetson.txt` |
| C2 record / replay | done | `autonomy/recorder.py`, `adapters/replay_io.py`, `tools/replay.py`, `main_replay.py`, `--record`, dashboard REC button; tests: 400 ticks, 0 dropped, replay pose RMS < 0.05 m, a changed setting diverges |
| C3 trace + drawing | done | world record + `status.trace` (node, goal, plan) in the run log; `autonomy/runlog.py`, `tools/plot_run.py` (PNG + `--summary`), dashboard Runs tab; works on the old rover log 2026-11-26 |
| C4 filter selector | done | Vision tab preset: UKF / EKF / UKF+EKF shadow / fuse UKF+EKF / chain UKF>EKF (+ "custom"), `POST /api/filters {action: preset}` |
| C4 particle filter | **dropped from every choice** | `tools/filter_eval.py`, 4 seeds x 4 scenarios x 3 filters, position RMS (m): normal UKF 0.045-0.064, EKF 0.045-0.055, PF 0.038-0.076; clutter all 0.017-0.046; slip UKF 0.049-0.105, EKF 0.055-0.056, PF 0.056-0.099; wrong start (0.8 m / 25 deg) UKF 0.50-0.71, EKF 0.37-0.58, PF 0.24-0.57. Never clearly better, worst in 2 of 8 normal / slip runs, and its one promise (recovering from a wrong start) does not show: it uses the same tag measurements as the Kalman filters and has no scan-likelihood model. The class stays in `filters.py` (filter API / tests) but `ekf.kind: pf` is unsupported and no longer offered |

Found on the way (not fixed, worth doing next):
* **No filter recovers from a wrong start pose**: 0.8 m / 25 deg off at the start still leaves 0.4-1.3 m error at the end of the tour (the missions finish because the tag approach is visual). Probably the tag gate rejects the large corrections; look at `ekf.tag_gate*` / the re-init rule (< 3 m) with `tools/filter_eval.py --scen wrong_start`.
* **Webots tags were hard to decode** (fixed in `tools/make_world.py`, the world file itself NOT regenerated): the AdvertisingBoard proto resets `frameThickness` < 0.1 to 0.6 m and recesses the display 6 cm behind a 10 cm frame; seen 15+ deg off-axis the frame hides part of the tag border. That is also the "boards sit 0.24 m in front of the pole" open item (0.6 / 2 - 0.06). `make_world.py --markers flat` (now the default) draws a flat printed tag with a white quiet zone at the exact layout position. Offline decode (the stack's detector) on probe frames: boards 5 of 28 views with a tag in sight, flat tags 12 of 43 views with the whole tag in sight. To use it: `python tools/make_world.py` (rewrites worlds/lunar_arena.wbt from catterpillar-rover.wbt; your call).
* **pupil_apriltags misses small / oblique tags that OpenCV's ArUco reads** (640x480 Webots frames, 3.7-4.3 m or > 30 deg): of 9 such misses, `quad_decimate 1` + `quad_sigma 0.8` gets 4, a 2x upscale more, ArUco nearly all. An ArUco fallback pass in `vision.passes` is a cheap win to try on the rover's 1280x720 camera.

