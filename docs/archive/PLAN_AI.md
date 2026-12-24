# AI branch plan (`ai-vlm`): vision-language models, monocular depth, staged experiments in Webots

Written 2026-11-30 BEFORE the branch exists. Main-branch work (PLAN_v6.md) lands first; this branch starts from it.
The owner's brief: try AI models to make the rover better; think how vision-language models (VLMs) would work; local
models only; Webots for testing; first **camera only ("blind")**, then stages with more sensors; log the bot's data and
look at the error. It may not run well on the Jetson Orin Nano, but design for it anyway.

## 1. What a VLM can and cannot do for this rover (the thinking)

Facts that shape the design:
* **Latency.** A small local VLM answers in 0.3-3 s per image on the laptop GPU (RTX 4050, 6 GB, ~3.4 GB free with the
  display), slower on the Jetson Orin Nano (8 GB shared, ~1/3 of the laptop). The control loop runs at 50 Hz and the
  tag detector at 30 Hz. So a VLM can never close a control loop. It can only be a **slow advisor** (0.3-2 Hz) whose
  answers are stamped with the capture time and moved to now (`core.hist`), exactly like YOLO / tag results.
* **Strength.** VLMs recognise things from context with no training on our arena: "a black-and-white square board on a
  pole", "a hole in the sand", "a wall right in front", "the path is blocked by rocks". They can do this at sizes where
  the AprilTag decoder fails (a tag 15 px wide is visible as a board, not decodable). Some (Qwen2.5/3-VL, moondream,
  Florence-2) can **point / give boxes**, which gives a bearing.
* **Weakness.** Metric distances, exact angles, consistency between calls, hallucination ("I see a marker" when there is
  none), and they know nothing about our map. Every answer must be treated as a noisy measurement with a confidence
  gate, never as ground truth, and never in the safety path (invariant 1 stays).

So the useful roles, best first:
1. **Search guide ("where is the marker?")**: when the tag is not decoded, ask the VLM whether a marker board is in view
   and where (box / bearing). The navigator turns toward it and drives closer until the decoder takes over. Expected
   gain: shorter searches, fewer full spins, finding the tag from farther away. Measurable.
2. **Hazard / traversability check ("is it safe ahead?")**: a second opinion to YOLO for rocks, holes, walls, people;
   advisory: slows down or adds a soft cost on the planner, never drives. Measurable (collisions, crater falls).
3. **Camera-only driver (the "blind" experiment)**: the VLM picks discrete actions (turn left / right 30 deg, forward 0.5 m,
   stop) from the image + goal + a short memory of its last actions. Expected to be slow and worse than the classic stack
   with a tag in view, but it is the purest test of "can it drive with the camera alone" and it shows what the model
   understands. The classic camera-only stack (stage 1) is the baseline.
4. **Narrator for the log**: one-line scene descriptions in the run log so the owner (and Claude) can see what the
   camera saw when something went wrong. Cheap, useful for debugging rover runs.

And one non-VLM model that probably helps more than any VLM for camera-only driving:
5. **Monocular depth (Depth Anything V2 Small, 25 M params, Apache-2.0)**: a dense relative depth image at 10-30 Hz on
   the GPU, made metric with the known camera height / pitch (the floor rows fix scale and shift). Gives camera-only
   obstacle points (a pseudo-LiDAR scan) and **holes** (depth deeper than the floor plane = crater) without LiDAR.

## 2. Models (local, small, licence checked when downloaded)

| Role | First choice | Fallbacks | Why |
|---|---|---|---|
| VLM (search guide, hazards, driver, narrator) | Qwen-VL family 2-3 B through **Ollama** (`qwen2.5vl:3b` / `qwen3-vl:2b`, q4) | moondream / gemma3:4b in Ollama; SmolVLM via transformers | Ollama runs on Windows and on the Jetson (official arm64 build), handles quantisation and GPU, one HTTP API; Qwen-VL can output boxes as JSON |
| Open-vocabulary boxes (fast) | Florence-2-base (0.23 B, MIT) via transformers | - | 50-150 ms; "<OD>" / phrase grounding "marker board" |
| Monocular depth | Depth Anything V2 Small (transformers) | MiDaS small | Fast, good on outdoor-like scenes; TensorRT export on the Jetson |

Installation: Ollama as the portable Windows zip (no installer, nothing system-wide) in `%LOCALAPPDATA%\ollama-portable`,
models in its own folder; Python: `transformers`, `accelerate` (pip). All optional: if a backend is missing the
advisor reports why and the rover runs as before (same rule as YOLO, invariant 17).

## 3. Software design

```
autonomy/ai/
  backends.py    VlmBackend API: ask(image_bgr, prompt, want_json) -> Answer(text, data, ms, error)
                 OllamaBackend (HTTP /api/chat, images base64, format=json, keep_alive), FlorenceBackend,
                 MockBackend (tests: canned answers / truth-driven), all never raise
  prompts.py     prompt templates + JSON schemas + robust parsing (boxes 0..1000 or pixels, left/centre/right words)
  advisor.py     VlmAdvisor: one worker thread, latest-job-wins, own rate per task (search / hazard / narrate);
                 outputs Advice(t_capture, task, marker_seen, marker_bearing, marker_box, conf, hazard, free, text, ms)
                 lockstep mode for simulators: inline call, result released at t_capture + latency * latency_scale (sim time)
  monodepth.py   MonoDepth: model -> relative depth -> floor-plane fit (scale/shift) -> metric points (robot frame),
                 hole cells; output like a LidarScan (src "mono") + crater candidates
  policy.py      VlmDriver: the camera-only action policy (discrete actions executed by a small closed-loop executor
                 that uses the camera gyro / IMU for turns when present, time-based otherwise; turn guards apply)
```
Core integration (all behind `ai.enabled` and per-role switches; default OFF, so the main stack is unchanged):
* `core._ai_poll()` next to `_yolo_poll()`: advice moved to now; `marker_bearing` -> world direction -> navigator.
* Navigator: a new search sub-state `AI_AIM` (turn toward the VLM's bearing, then drive a short leg toward it; give up
  after `ai.aim_timeout_s` or when the bearing disagrees twice). Through `_sub()` + `fsm_spec` (the spec test enforces it);
  spin limit and turn guards unchanged.
* Hazard advice -> `safety` speed cap only (`ai.hazard_slow`), never a stop by itself, never bypassing the supervisor.
* Mono depth -> obstacle points into the occupancy grid / safety corridor as a separate source (`depth` path reused).
* Narrator -> `core.log(..., cat="ai")` every `ai.narrate_every_s`.
* Status: `status.ai` (backend, model, last answer, latency p50/p95, calls, parse failures); dashboard card.

## 4. Experiments in Webots (`tools/ai_eval.py`)

World: `worlds/lunar_arena.wbt` copy in a temp dir (never edited in place), headless (`--batch --mode=fast --no-rendering`,
the camera still renders), controller env `CATERPILLAR_OVERRIDES` sets the stage / AI config, the scenario moves the robot
with the supervisor. Same harness style as `tools/webots_calib_check.py`.

Scenarios (each with 3+ start poses / seeds):
* **A. tag in view**: start 3-4 m from marker 1 facing it. Approach and stop at the stand-off.
* **B. tag behind**: start facing away (needs a search).
* **C. far and blocked**: start across the arena with rocks between.

Stages of sensing (the owner's "blind first, then more data"):
| Stage | Sensors given to the core | Classic | + AI |
|---|---|---|---|
| S0 | camera only (no wheel odometry, no IMU, no LiDAR) | stage 1 | + VLM search guide, + mono depth, and separately the VLM driver alone |
| S1 | + IMU | stage 2 | + VLM search guide |
| S2 | + wheel encoders + pose filter | stage 4 | + VLM search guide + hazard |
| S3 | + LiDAR (full stack) | stage 6 | + VLM hazard / narrator |

Metrics per run (from the run log + Webots truth): success (stand-off reached within tolerance), time, path length,
total spin, collisions (truth distance to a rock < its radius + half width), crater entries, pose error (est - truth:
RMS, max), VLM calls, latency p50/p95, VLM false-marker rate (said "marker" with none in the truth field of view), and
the bearing error of the VLM's marker (truth). Every run keeps its log, a path PNG (`tools/plot_run.py`) and the AI
answers, so the error can be inspected run by run.

Latency honesty: in lockstep mode the simulator waits for the model; the answer is applied only after the measured
latency (x `latency_scale`, e.g. 3 for a Jetson estimate) of SIM time, so the rover keeps driving on stale knowledge as it
would for real.

## 5. Order of work (stop points)

1. Ollama portable + 2-3 candidate VLMs; latency + quality probe on Webots frames with known truth (marker present /
   absent, bearing). Pick the model. **Stop if no model gets the marker question right well above chance.**
2. `backends.py`, `prompts.py`, `advisor.py` + tests with the mock backend.
3. Navigator `AI_AIM` + core integration + fsm spec; simulator tests with a truth-driven mock (does the logic help when the
   advice is right? does it stay safe when the advice is wrong?).
4. `tools/ai_eval.py` + Webots runs: S0 classic vs S0 + search guide; then S1-S3.
5. Mono depth (if time): camera-only obstacles; S0 scenario C.
6. VLM driver experiment (if time).
7. Report: `AI_RESULTS.md` (tables, plots, what helped, what did not, Jetson notes), docs.

## 6. Risks
* VRAM: 3.4 GB free; a 3 B model at q4 (~2.5-3 GB) fits, YOLO on the GPU at the same time may not. Measure.
* Webots headless render is dim (tag decision margin ~24): the VLM may also see little; the probe in step 1 shows it.
* Models hallucinate: the gates (confidence, two agreeing answers, bearing inside the field of view, timeout) matter more
  than the prompt.
* Jetson: Ollama arm64 runs 2-3 B models at ~1-3 s per image; mono depth via TensorRT is the realistic part there.

## 7. Status (2026-11-30): all 7 steps done; results and numbers in AI_RESULTS.md

1. Probe: done. qwen2.5vl:3b with the hybrid prompt (detect + bbox_2d): precision 0.96, recall 0.86, bearing 1.5 deg median,
   1.6 s. Well above chance, so the work went on. qwen3-vl:2b(-instruct) and moondream say "marker" to almost everything.
2. backends / prompts / advisor + tests: done (`tests/test_ai.py`).
3. AI_AIM + core + fsm spec + simulator tests: done; gates added after the Webots runs (another decoded board, map bearing,
   re-aim as a new guarded turn).
4. Webots runs: done (`tools/ai_eval.py`). The guide does not help with this model in Webots (neutral with the gates, harmful
   without); it helps in the simulator with a truthful model. Default OFF.
5. Mono depth: done (`autonomy/ai/monodepth.py`, `tools/ai_monodepth_eval.py`): 0.14 m median error below 2 m; stops the rover
   in front of rocks, but the avoidance loops with a 60 deg view; the LiDAR stays necessary.
6. VLM driver: done (`tools/ai_drive.py`): 0 of 6, always "forward". Not wired into the core.
7. Report: AI_RESULTS.md; AI card in the Vision tab.

Not done: hazard / narrate tasks are implemented but not evaluated; nothing ran on a Jetson; Florence-2 backend untested.
