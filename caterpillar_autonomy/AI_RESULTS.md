# AI branch results (`ai-vlm`): local vision-language models and monocular depth, measured in Webots

Plan: docs/archive/PLAN_AI.md. Everything here was measured on this laptop (RTX 4050 Laptop, 6 GB; about 1.5 GB of it used by the desktop),
in headless Webots with the FLAT tags (`tools/make_world.py` style, `Webots(flat_tags=True)`), with the truth from the
simulator. The AI is OFF by default (`ai.enabled`, `ai.monodepth.enabled`): the main stack is unchanged when it is off.
Raw numbers: `ai_results/` (small files, tracked) and `data_ai/` (images, logs; not tracked, regenerate with the tools).

## 0. Short answer

| Question | Answer |
|---|---|
| Can a small local VLM see the marker board? | **Yes**: qwen2.5vl:3b finds a board in 86 % of the frames that have one (precision 0.96), bearing error 1.5 deg median, 1.6 s per image. The classic decoder READS a tag in only 25 % of those frames (far / oblique / partly hidden). |
| Can it tell WHICH marker? | **No.** It cannot read the id. With 3 boards in the arena, most sightings during a search are the wrong board unless the map says where the target should be. |
| Does the VLM search guide help the rover? | **Not in these Webots runs.** With the gates it is neutral (same successes, a few seconds slower); without them it chased the wrong board and failed runs the classic stack finished. In the kinematic simulator with a truthful (mock) model it does help (35.8 s vs 42.5 s), so the idea works; this 3 B model's sightings are too often the wrong board. Default OFF. |
| Can the VLM drive alone, camera only ("blind")? | **No.** 0 of 6 runs; it answers "drive far forward" for almost every image and never says "done"; it drove into the walls. |
| Can monocular depth replace the LiDAR? | **For a safety stop: yes. For avoidance: no.** Without obstacle sensing the rover pushed a rock for 2 minutes; with mono depth it never touched one (closest 0.15 m), but its 60 deg view + pose drift made the avoidance loop (C2: 14 m driven, not arrived). The LiDAR (S3) did all 4 scenarios. |
| Jetson Orin Nano? | Mono depth: realistic (TensorRT). VLM: 2-4 s per image at best (estimate), fine for a search hint every few seconds, too slow for driving. |

## 1. Models tried (Ollama portable, `%LOCALAPPDATA%\ollama-portable`; transformers)

100 Webots frames from random poses (`tools/ai_probe.py collect`), 56 with a marker board visible (truth: in the camera field
of view, not hidden behind a rock), 43 with the whole board in view. Question: "is there a marker board, where" (JSON).
Scored: detection (precision / recall), bearing error where both truth and the model say "marker", latency
(`tools/ai_probe.py ask / report`, `ai_results/vlm_probe_report.txt`).

| Model, prompt | acc | precision | recall | bearing err median / p90 | ms median |
|---|---|---|---|---|---|
| AprilTag decoder (classic, reads the id) | 0.58 | 1.00 | 0.25 | - | - |
| **qwen2.5vl:3b, hybrid** (detect + `bbox_2d`) | **0.90** | **0.96** | 0.86 | **1.5 / 3.3 deg** | 1570 |
| qwen2.5vl:3b, percent (x position in %) | 0.90 | 0.93 | 0.89 | 9.5 / 24.7 deg | 1388 |
| qwen2.5vl:3b, box ("locate ...") | 0.65 | 0.96 | 0.39 | (scored before the coordinate fix) | 1280 |
| qwen3-vl:2b-instruct, percent | 0.69 | 0.64 | 1.00 | 2.4 / 6.8 deg | 928 |
| qwen3-vl:2b-instruct, hybrid | 0.57 | 0.57 | 1.00 | 0.1 / 3.0 deg | 877 |
| qwen3-vl:2b (thinking build) | - | - | - | empty answers: it spends the token budget thinking | 3600 |
| moondream | 0.56 | 0.56 | 1.00 | 29.5 / 50.7 deg | 432 |

Findings:
* **qwen2.5vl:3b with the hybrid prompt is the choice** (`ai.backend`, `ai.prompt: hybrid`). It says "no marker" when there is
  none (42 of 44), and its box is accurate.
* Asking for a percent position gives "50" most of the time (bearing 9.5 deg median). Asking it to "Locate ..." makes it say
  "none" too often (recall 0.39). Detection wording + its native `bbox_2d` gives both.
* **Box coordinates**: Ollama's qwen2.5vl answers in about 0..1000 of the width (fit x / 1026, residual 0.5 % of the width),
  NOT in pixels of the 640 px image it was sent. `OllamaBackend.coords()` says "norm1000" for Qwen models (test in tests/test_ai.py).
* qwen3-vl:2b-instruct and moondream answer "marker" for nearly every image (precision 0.56-0.64): useless as a detector
  although qwen3's boxes are precise when there IS a board.
* Running out of VRAM made the Ollama runner restart and answer empty (85 of 100 in the first run): one model at a time,
  `OLLAMA_MAX_LOADED_MODELS=1`, `OLLAMA_NUM_PARALLEL=1`, `OLLAMA_CONTEXT_LENGTH=2048`, `OLLAMA_KV_CACHE_TYPE=q8_0`,
  `OLLAMA_FLASH_ATTENTION=1`; the backend retries an empty answer once.

## 2. Monocular depth (Depth Anything V2 Small), offline accuracy

`autonomy/ai/monodepth.py`: relative inverse depth -> robust fit `disp = a / Z + b` on the lowest 30 % of the rows (the floor,
whose true depth is known from the camera height and pitch) -> metric depth -> 3D -> points higher than 6 cm above the floor
are obstacles -> per image column the nearest one (a "LiDAR ring" over the camera's 60 deg). No model needed for the geometry
tests (`tests/test_ai.py::MonoDepthGeometryTests`). Truth: ray casting against the rocks, the tag plates and the arena walls
(`tools/ai_monodepth_eval.py`, `ai_results/monodepth_result.json`, picture `ai_results/monodepth_f004.jpg`).

100 frames, 16 000 columns, "obstacle closer than 3 m":

| recall | precision | range error median / p90 | relative error median | ms per image (laptop GPU, fp16) |
|---|---|---|---|---|
| 0.80 | 0.99 | 0.19 m / 1.02 m | 12 % | 54 model + ~90 geometry (median 142 total) |

By distance (signed error = mono - truth):

| truth range | median signed | abs median | abs p90 |
|---|---|---|---|
| 0-1 m | +0.08 | 0.14 | 0.28 |
| 1-2 m | +0.12 | 0.14 | 0.68 |
| 2-3 m | +0.31 | 0.32 | 2.32 |
| 3-4 m | +0.73 | 0.78 | 1.63 |

Good to 2 m, reads too FAR beyond. So the map takes mono-depth points only up to `ai.monodepth.map_max_m` (2.5 m); the safety
corridor takes them to 4 m. Flat craters (Webots: visual discs) are correctly floor.

## 3. Staged runs in Webots (`tools/ai_eval.py`)

Scenarios (target, start): B1 tag 1 from (3.0, 1.3) facing away; C1 tag 1 from (6.2, 3.4), 6.7 m; B2 tag 2 from (6.0, 2.1) facing
away; C2 tag 2 from (2.6, 3.7), 6.4 m with rocks between. Stages: S0 = stage 1 camera only, S1 = + IMU, S2 = stage 4
(+ wheel encoders + pose filter), S3 = stage 5 (+ LiDAR). "+ai" = VLM search guide (qwen2.5vl:3b, hybrid prompt, asked every 1.5 s
while searching; lockstep: the simulator waits, the answer is applied after its measured latency of SIM time). "+md" = mono depth.
"unknown" = the core starts with a confidently WRONG pose (arena centre, yaw 0). 150 s limit.

### 3a. Camera only (S0), with and without the VLM search guide, decoder as in Webots (reads to 7 m)

| config | start pose | runs | done | mean time (s) | mean path (m) | AI legs (mean) |
|---|---|---|---|---|---|---|
| S0 | known | 4 | 3 | 58.3 | 3.0 | - |
| S0 + VLM guide | known | 4 | 3 | 62.2 | 3.0 | 0.0 |
| S0 | wrong | 4 | 3 | 58.6 | 3.0 | - |
| S0 + VLM guide | wrong | 4 | 3 | 70.3 | 4.7 | 0.5 |
| S1 (+ IMU) | known / wrong | 4 / 4 | 3 / 3 | 64.8 / 65.2 | 2.9 / 3.0 | - |

The failure in every row is C2: a rock lies on the straight line to tag 2 and stages 1-2 have nothing that senses it, so the
rover pushes it until the 150 s limit (see 5: the new camera stall check on the main branch stops that). The decoder in Webots
reads the flat tags from far, so the search is short and the guide is rarely asked; when it is (B2, wrong start: 2 legs), it
costs time (61.8 s vs 25.4 s).

### 3b. Decoder limited to 3.5 m (`--decoder-m 3.5`, like the real webcam: pupil missed tags beyond ~3.7 m)

| config | runs | done | mean time (s) | spin (deg) | AI legs |
|---|---|---|---|---|---|
| S0 | 4 | 2 | 88.5 | 668 | - |
| S0 + VLM guide | 4 | 2 | 85.0 | 968 | 0.8 |

Same 2 successes (B1, B2), same 2 failures (C1: never reads tag 1 from 6.7 m and the search budget runs out; C2: the rock).
In C1 the guide was asked 79 times and never sent the rover: its sightings were all gated (another board, or away from the map
bearing). So the guide only helps when the model's board IS the target, which it cannot know.

**Before the gates** (`ai_results/runs_eval_S0ai_before_gates.jsonl`): the guide drove 4 legs toward tag 2 while the map said
tag 1 was behind (B1 at 3.5 m reach: failed, classic did it in 26 s), chased tag 2 in C1 with a wrong start (failed, classic 34 s),
and a re-aim bug made the turn guard fault ("turn sign mismatch", B2).

### 3c. Mono depth instead of the LiDAR (S2 = encoders + IMU + filter, no LiDAR)

| config | runs | done | mean time (s) | mean path (m) | closest to a rock (m) | C2 (rock on the line) |
|---|---|---|---|---|---|---|
| S2 | 4 | 3 | 64.7 | 3.0 | 0.10 (touching) | pushed the rock to the time limit |
| S2 + mono depth | 4 | 3 | 86.6 | 6.5 | 0.15 | avoid loop, 14.3 m, not arrived |
| S3 (+ LiDAR) | 4 | **4** | **41.1** | 4.9 | 0.29 | done in 50.3 s |

Paths: `ai_results/path_S2_C2.png`, `path_S2_md_C2.png`, `path_S3_C2.png`. Mono depth stops the rover in front of rocks (the safety
corridor works with it), but the map it builds is only as good as the pose and only covers 60 deg ahead: when the A* path swings
the rock out of view it is planned through again, safety blocks, back off, replan (the loop). A wider view (two cameras) or the
LiDAR is needed for avoidance.

Harness note: the first stage >= 2 runs were wrong. The core started before the robot was teleported, so its IMU zero belonged to
the old pose (heading ~130 deg off, pose error 3.9 m). `ai_eval.py` now sends `reset_pose` after the teleport; those runs were
repeated (old ones in `data_ai/old/`).

## 4. The VLM as the only driver ("blind": camera image -> action)

`tools/ai_drive.py`: 6 random starts, up to 25 steps; each step the model gets the image, the goal and its last actions and
answers left / right (30 deg) / forward (0.5 m) / forward_far (1.5 m) / done. Still through the safety supervisor.

| runs | success | said "done" | actions | final distance to the nearest board |
|---|---|---|---|---|
| 6 | **0** | 0 | 21-23 of 25 were `forward_far` in 5 runs | 1.64, 0.17, 0.05, 0.17, 2.69, 2.04 m |

It does not use what it sees: "see_marker" was true in 22 of 25 steps of one run while it kept driving forward past it, and
it ended against the arena walls (the 0.05-0.17 m "near a board" ends are arena corners, not approaches). A 3 B model is not a
policy. Kept as a tool for later, bigger models; not wired into the core.

## 5. What was changed because of these runs

* `autonomy/ai/prompts.py`: the hybrid prompt (detect + `bbox_2d`); boxes read in 0..1000 for Qwen (`backends.coords()`).
* Navigator `AI_AIM` gates (tests in `tests/test_ai.py::GuideGateTests`):
  * a "marker" within `ai.known_tag_gate_deg` (12) of a tag the decoder reads as another id is ignored;
  * a "marker" more than `ai.hint_gate_deg` (40) from the map bearing of the target is ignored (when the map knows one);
  * a re-aim during the turn is a NEW guarded turn (it kept the old rotation and faulted as "turn sign mismatch"); at most 2
    re-aims, and an answer more than 30 deg from the current aim counts as a miss (2 misses = give up the leg).
* Mono depth: points go to the map only up to `ai.monodepth.map_max_m` (2.5 m); the model loads on its own thread (it blocked the
  Webots controller for up to 90 s); a failed floor fit (rover close to a wall) reuses the last fit for `fit_hold_s` (2 s).
* Main branch (cac-autonomy-v4), from the same runs: `safety.camera_stall_s`: driving while every tag in view keeps its range
  = stuck -> stop and fault (the 2-minute rock push; a wall bump costs 50 points in the competition).

## 6. Jetson Orin Nano (8 GB, shared memory) notes

* Mono depth: Depth Anything V2 Small is about 25 M parameters; with TensorRT fp16 it is commonly run at 15-30 fps on Orin-class
  boards; here once every 0.3 s is enough. transformers on the Jetson works too (slower, still < 0.3 s expected). Not measured.
* VLM: Ollama has an arm64 / JetPack build; a 3 B q4 model needs ~3 GB of the shared 8 GB next to YOLO and the stack, and will
  take several seconds per image (estimate 2-4x the laptop). `ai.latency_scale: 3` replays that latency in the simulators.
  Use it only as a slow search hint, never in the control path (that is how it is built: thread, stamped answers, gates).
* Nothing here was run on a Jetson.

## 7. How to run

```
# models (portable, nothing system-wide): Ollama zip in %LOCALAPPDATA%\ollama-portable, then
ollama pull qwen2.5vl:3b
pip install transformers accelerate                       # mono depth (torch CUDA build: see models/README.md)
python tools/ai_probe.py collect --n 100                  # Webots frames + truth -> data_ai/probe
python tools/ai_probe.py ask --backend ollama:qwen2.5vl:3b --prompt hybrid
python tools/ai_probe.py report
python tools/ai_monodepth_eval.py                         # mono depth vs truth on the same frames
python tools/ai_eval.py --configs S0 S0+ai --scen B1 C1 B2 C2 --unknown both [--decoder-m 3.5]
python tools/ai_eval.py --configs S2 S2+md S3 --scen B1 C1 B2 C2 --unknown no
python tools/ai_drive.py --starts 6                       # the blind driver
python tools/ai_eval.py --report data_ai/eval             # tables again
```
On the rover: `ai.enabled: true` (VLM search guide) and / or `ai.monodepth.enabled: true` in config/robot.yaml (or the
Setup editor); the AI card in the Vision tab shows the model, calls, latency and the last answer.
