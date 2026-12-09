# AI over the LAN: VLM hint server

The vision-language model (VLM) runs on the laptop GPU (Ollama, `qwen2.5vl:3b`). The rover core, on the laptop or later on the Jetson,
asks it for slow hints (marker in view and where, way ahead free, one-sentence narration). The advisor (`autonomy/ai/advisor.py`) is
unchanged: only its backend differs.

    rover / Jetson core --(remote backend, advisor thread)--> POST /hint --> tools/vlm_server.py --> Ollama --> GPU

## Run laptop only (everything on one machine)
1. Ollama running (`ollama list` shows `qwen2.5vl:3b`).
2. `python tools/vlm_server.py` (127.0.0.1:8771; loads the model in the background, `GET /health` says `warm: true` when ready).
3. Core: `ai.enabled: true`, `ai.backend: "remote"`, `ai.server.url: "http://127.0.0.1:8771"` (or keep `ollama:qwen2.5vl:3b`, no server).

## Run Jetson -> laptop
1. Laptop: `python tools/vlm_server.py --host 0.0.0.0` (or `ai.server.host`). **Set `CATERPILLAR_TOKEN` first** (see SECURITY below); without it there is no authentication and a WARN is printed
   (the rover's own Wi-Fi), and allow TCP 8771 in the Windows firewall for that network only.
2. Jetson: `ai.enabled: true`, `ai.backend: "remote"`, `ai.server.url: "http://<laptop-ip>:8771"`, `ai.latency_scale` irrelevant (real clock).
3. Check from the Jetson: `curl http://<laptop-ip>:8771/health`.
UNTESTED: no Jetson and no second machine were used; only loopback.

## Run the model inside the ground station (v9, `ai.backend: ground_station`)
The rover asks nothing: no frame copy, no JPEG/base64, no HTTP on its advisor thread. `python ground_station.py --rover <host>:8770` starts an advisor
(`ground_station/advisor.py`) that is idle unless the rover's config says `ai.enabled: true` and `ai.backend: "ground_station"`. Then:
1. The rover publishes in its state which questions it would ask now (`ai.want`: marker while searching, hazard while the mission runs, narrate) and streams the camera.
2. The ground station asks its model (`ai.ground_station.backend`, same spec as `ai.backend`; `remote` = this laptop's `tools/vlm_server.py`) about the newest frame at the
   rover's own `every_s` pace and sends `{"cmd": "hint", task, img_t, seen, bearing_deg, conf, ms, free, near, obstacle, text}` over the telemetry socket it already has.
3. The rover (`TelemetryServer.on_command` -> `core.ai_inject`) takes it ONLY when the client is authenticated (the token gate comes first: a `hint` before auth closes the
   connection) AND `ai.backend == "ground_station"` (otherwise counted `ignored`). The age is judged with `img_t`, the frame's capture time in ROVER time, against `ai.max_age_s`
   (older = `stale`, dropped; from the future or malformed = `bad`), so no clocks have to agree. A good hint becomes an `Advice` and goes through `_ai_poll` exactly like a local
   answer (bearing moved to now with the odometry history). Advisory only: the safety supervisor is untouched. Counts: `GET /api/telemetry` -> `hints`.
Not verified: a real model on a real link (tests use a mock model and loopback); a hint's end-to-end age is camera frame + model latency (1.5 to 3 s on this laptop) + link.

## Behaviour
* Server: one request in flight per client address (second gets 429), one model call at a time (queue wait over `queue_timeout_s` gives 503),
  body capped (`max_body_mb`), failures are `{ok:false,error}` answers. Hints: marker `{seen,conf,xfrac,bearing_deg,box}`, hazard
  `{free,near,obstacle}`, narrate `{text}`. The rover's pose/target go along as `context` (only used in the prompt when `context_in_prompt`).
* Client (`RemoteBackend`): runs on the advisor thread, so the control loop never waits. Failure -> advisor status `online:false` +
  `off_reason`, back-off `backoff_s` doubling to `backoff_max_s` without touching the network, then a `/health` probe (auto-retry). 429/503 are
  "busy", not "down". Answers older than `ai.max_age_s` are dropped (`status.stale`), also when used by the navigator.
* Everything is in `ai.server` of `config/robot.yaml`.

## Measured (this laptop, RTX 4050 6 GB, loopback, qwen2.5vl:3b, `tools/ai_lan_eval.py`, `ai_results/lan_eval_qwen2.5vl-3b.json`)
12 poses -> 24 synthetic sim scenes, 72 questions (marker per scene, hazard with and without a drawn rock). Scenes are simple (flat floor, drawn
cylinder rocks); not field accuracy.
* Latency per question over HTTP: p50 1.46 s, p95 2.29 s, max 2.86 s (includes JPEG/base64/loopback; model was warm).
* GPU memory: 5.5 GB used before the run and 5.6 GB during (other processes also use the GPU, so this is not the model's own footprint; the model
  was already resident).
* Marker yes/no: 17 of 24 correct; when a tag was truly visible and found, median bearing error 1.1 deg.
* Hazard (way free yes/no): 17 of 48 correct: WORSE than chance on these scenes (it mostly answers "free" for a rock ahead). Do not rely on the hazard
  task from this model/prompt; the marker task is the useful one.
* Only one model was available (`qwen2.5vl:3b`), so no per-model comparison. Not measured: Jetson, real Wi-Fi latency, real arena images.
* Control loop with the server stalled 4 s (`tests.test_ai_remote`): slowest core step 10-17 ms over 299 steps; the advisor just reports failures.

## SECURITY

Set the same environment variable on the laptop (server) and on the rover / Jetson (client): `CATERPILLAR_TOKEN`, or the name in
`ai.server.token_env`. The server answers 401 to `/health` and `/hint` without `Authorization: Bearer <token>` (clients on this computer's
loopback address are exempt); `RemoteBackend` sends the header by itself. Unset on both = open, as before. The token is never in yaml or logs.
Details and limits: SECURITY in `GUI_SPLIT.md`.

## The AI tab and the server address (dashboard, v10)
The dashboard has an **AI** tab: the last questions with the picture that was sent (the parsed answer drawn on it), the raw answer, latency,
the outcome (used by the navigator / ignored and why / error / too old), and counters. Under it, the settings: backend, server address, model,
timeout, on/off. **Apply** takes effect at once (only the vision advisor is rebuilt, the core keeps running) and is saved per profile in
`config/user_overrides.yaml`. **Test connection** asks the server once (`/health` or `/api/tags`) and shows latency, the model list or the
reason in plain words. Nothing is sent to any computer until the switch is on.

Addresses are checked before anything is saved: `http://` or `https://`, a host, port 1-65535, no user name or password, no `?` or `#` part.
Refused examples: `192.168.1.20:8771` (no scheme), `http://user:pass@host`, `ftp://...`, `http://host:70000`.

### Two-machine setup, step by step (model on the laptop, rover or Jetson asks)
1. **Laptop (model host):** install and start Ollama, then `ollama pull qwen2.5vl:3b`.
2. **Laptop:** choose a token and set it for this terminal only, e.g. PowerShell `$env:CATERPILLAR_TOKEN = "<long random text>"`. Use the same
   value on the rover. Never write it into a file in the repo.
3. **Laptop:** start the hint server on all interfaces:
   `python tools/vlm_server.py --host 0.0.0.0` (port 8771 by default; `--port` to change). It prints `WARN ... NO authentication` when no token is set.
4. **Laptop firewall:** allow inbound TCP 8771 on the rover's network only (Windows Defender Firewall, Private profile). Do not open it on public Wi-Fi.
5. **Laptop, check locally:** `curl http://127.0.0.1:8771/health` answers `{"ok": true, ...}`.
6. **Rover / Jetson, check the link:** from another terminal on that machine, `curl -H "Authorization: Bearer <token>" http://<laptop-ip>:8771/health`.
   `401` = the token differs; no answer = the firewall or the address.
7. **Rover dashboard, AI tab:** backend `VLM hint server (remote)`, server address `http://<laptop-ip>:8771`, timeout 20 s, tick **on**, then
   **Apply**, then **Test connection** (it should say `server reachable, model ... ready`).
8. The rover's dashboard must be reachable from your browser; if it listens on 127.0.0.1 only the panel says so (set `dashboard.host` on a trusted network only).

The token is read from the environment variable named in `ai.server.token_env` (default `CATERPILLAR_TOKEN`) by both sides. It is never
shown in the panel, in `/api/ai`, in the logs or in `user_overrides.yaml`.

Tested here: `tools/vlm_server.py --host 0.0.0.0 --backend mock` starts, `/health` answers, the no-token warning prints (2026-12-10).
Not tested: a second computer, a real Wi-Fi link, a real Jetson.
