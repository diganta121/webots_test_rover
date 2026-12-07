# GUI split (V8 GUI workstream)

The rover process measures, decides and streams (`autonomy/telemetry.py`, protocol in `TELEMETRY.md`). `ground_station.py` (package
`ground_station/`) runs on any computer, mirrors the stream and serves the SAME web UI (`autonomy/web`) and the same `/api/*`.

## How to run both
```
# rover (or simulator): no local web rendering, streaming on 127.0.0.1:8770
python main_sim.py --telemetry --no-dashboard          # real rover: python main_real.py --telemetry --telemetry-host 0.0.0.0 --no-dashboard
# ground station (any computer that can reach the rover; reconnects by itself)
python ground_station.py --rover 127.0.0.1:8770        # then open http://127.0.0.1:8780
```
Without `--no-dashboard` both the old dashboard (8765) and the stream work at the same time. Everything is off by default
(`telemetry.enabled: false`).

## What runs where
* Rover: control loop, core, and (only when a client is connected) one streamer thread that serialises state, zlib's grid / depth and JPEG-encodes
  the camera; a writer + reader thread per client. The control loop has no hook into it.
* Ground station: draws `/map.png`, `/lidar.png`, `/frame.jpg`, `/video`, `/depth.jpg` itself (the dashboard's own `render_*` code on a mirrored
  core, potential field recomputed from the streamed grid). `/api/state` comes from the mirror; state is pushed by SSE (`/api/stream`, the page
  falls back to polling if the stream is missing).
* Forwarded to the rover on demand (`rpc`, executed by the same `api_get` / `api_post`): fsm, filters, log, traffic, runs, ports,
  and every POST (settings, commands, self-test, tuner). Those are computed on the rover only when a browser asks. Not moved: `/api/run*`
  (needs matplotlib and the rover's log files), the mesh export, the Behaviour tab's `/api/fsm`.
* **Since v9 (second step, see "After" below):** `/api/world` is built on the ground station from the new `world` channel (`autonomy/worldview.py`),
  `/api/series*` from a buffer the ground station fills from the state stream, the camera overlay is drawn on the frame its tags were found in
  (`img_t` / `t_img`, a ring of 8 frames), the rover encodes only channels somebody subscribed to, `dashboard.render: off` + `main_*.py --headless-rover`
  make the rover render nothing, and the model of the VLM advisor can run inside the ground station (`ai.backend: ground_station`, AI_LAN.md).

## Measurements (headless kinematic simulator, stage 5, 20 Hz control loop, 30 s per run, two runs per mode, Windows laptop, everything on one machine)
`tools/gui_bench.py --mode none|inproc|split --hz 20 --seconds 30`. The "browser" polls/streams state, /map.png + /lidar.png every 500 ms,
/frame.jpg every 125 ms.

| mode | tick p50 / p95 / max ms | overruns (of ~592) | rover CPU s/s | state age at browser p50 / p95 ms |
|---|---|---|---|---|
| none | 13.3 / 53.9 / 108.7 ; 19.0 / 53.8 / 97.1 | 48, 44 | 0.97, 1.05 | - |
| inproc dashboard + polling | 13.4 / 47.8 / 95.8 ; 14.7 / 51.1 / 102.0 | 24, 38 | 1.08, 1.19 | 35.5 / 80.1 ; 39.2 / 86.5 |
| streamer + ground station (other process) | 16.2 / 53.7 / 94.5 ; 16.7 / 51.8 / 108.7 | 43, 35 | 1.03, 1.07 | 74.4 / 114.1 ; 59.2 / 121.0 |

Honest reading: run-to-run noise (baseline p50 13 vs 19 ms, overruns 44-48 vs 24-38) is larger than any difference between the modes, and the
tick is dominated by the core (SLAM scan match bursts; p95 ~50 ms with a 50 ms period). So this benchmark does NOT show a measurable
saving or cost for the rover tick from the split. It shows the split costs nothing visible (rover CPU about the same), not that it saves
something; a saving would need a heavier browser load (several tabs / the 720p camera) or the Jetson. Not measured: Jetson, LAN/Wi-Fi.
State age at the browser is HIGHER with the split (SSE throttle `--sse-hz` 10 adds up to 100 ms; the rover-to-ground-station leg alone is
p50 ~1 ms, p95 ~2 ms measured by the ground station on the same machine). Raise `--sse-hz` for lower latency.
At 50 Hz the core itself overruns (p95 ~70-80 ms), with or without GUI: not a GUI matter.

Bandwidth of the stream (kB/s, one client, sim, 20 Hz loop; sum ~244 kB/s ~ 2 Mbit/s): state 133, camera 60 (520 px JPEG q70, 10 Hz),
scan 22, app 16.5, grid 8.4, viz 3.1, hello/cfg/event ~1; depth 0 (the simulator has none). Mean streamer-thread cost per message (ms):
state 0.29, app 1.8, cfg 1.0, grid 0.64, camera 1.65, scan 0.07, viz 0.08. No messages dropped, no streamer errors in these runs.
`state` is the largest channel (the whole status dict at 20 Hz); `telemetry.state_hz` lowers it.

## Measured 2026-12-07 (PLAN_v9 part 5, before the second split step)

`tools/bench_gui_split.py` (`--all --modes abcdefg --repeats 3 --seconds 30 [--depth]`): the rover process is the kinematic simulator + `App` at a
fixed 20 Hz in real time, stage 5, only `app.tick` is timed; the viewer is ALWAYS another process (so its parsing does not take the rover's GIL);
modes alternate in order per repeat. Besides tick time it reports the rover process CPU and the CPU (`time.thread_time`) spent in every view-only
function (`dashboard.api_get` per path, `render_*`, JSON sending, series buffer, status-dict build, telemetry encoders). Windows quantises
`thread_time` to 15.6 ms ticks, so a per-call CPU figure is only good as a sum over many calls (per-call wall times are in the JSON).
The "browser" is what `autonomy/web/app.js` asks for on the Dashboard tab: `/api/state` 3.3/s, `/api/world` 1.7/s, `/frame.jpg` 8/s (the MJPEG
stream), `/lidar.png` 2/s, `/map.png` 2/s, `/depth.jpg` 2.5/s, `/api/log` 1/s. Machine: this laptop, 5 GB free RAM, one process at a time.

| mode | depth | runs | tick mean ms (range of runs) | tick p95 ms | tick max ms | overruns of 600 | rover process CPU s/s | view-only CPU in the rover ms/s | telemetry thread CPU ms/s |
|---|---|---|---|---|---|---|---|---|---|
| a dashboard off, telemetry off (baseline) | no | 3 | 21.1 (17.4-28.3) | 60 | 130 | 54 | 0.88 | 0 | 0 |
| b dashboard on, no browser | no | 3 | 22.0 (17.4-30.2) | 65 | 150 | 57 | 0.90 | 0 | 0 |
| c dashboard on + simulated browser | no | 3 | 20.7 (18.3-23.2) | 59 | 111 | 45 | 1.13 | 296 | 0 |
| d telemetry on, client subscribed to all | no | 6 | 18.9 (17.8-21.1) | 53 | 109 | 35 | 0.88 | 0 | 29 |
| e telemetry on, client subscribed to nothing | no | 3 | 19.8 (19.0-20.6) | 54 | 105 | 42 | 0.89 | 0 | 28 |
| f dashboard + telemetry on, nobody connected | no | 3 | 20.3 (19.7-21.0) | 54 | 103 | 43 | 0.90 | 0 | 0 |
| g telemetry + ground station (other process) + browser on it | no | 3 | 19.0 (18.7-19.1) | 52 | 108 | 33 | 0.85 | 36 | 33 |
| c (as above), simulated depth camera on | yes | 2 | 25.0 (24.7-25.3) | 67 | 128 | 58 | 1.20 | 228 | 0 |
| d / e / g with the depth camera on | yes | 2 | 24.6 / 24.4 / 25.6 | 67 / 66 / 70 | 135 / 138 / 128 | 61 / 58 / 61 | 0.96 / 0.93 / 0.99 | 0 / 0 / 35 | 30 / 25 / 33 |

What the numbers say (and do not say):
* **Tick time does not separate the modes.** The tick is dominated by the core (SLAM scan-match bursts, p95 ~50-60 ms against a 50 ms period) and
  the run-to-run spread of the SAME mode (a: 17.4 to 28.3 ms mean; the first run of a series is always slower) is larger than any difference. No
  mode is measurably worse for the control tick on this laptop at 20 Hz. Do not claim a tick-time gain from the split; the claim that holds is CPU.
* **An idle dashboard costs nothing** (b = a, f = d without a client): every picture / JSON is built only when a request arrives.
* **An open browser costs the rover ~0.25-0.3 of a CPU core** (c: process CPU 1.13 vs 0.88; view-only functions 296 ms/s, 228 with depth): camera
  overlay + JPEG 85-90 ms/s (`render_camera` ~22 ms per fresh frame, cached at `dashboard.overlay_hz` 6), `/map.png` 48-54, `/lidar.png` 46-51 (pixel
  loop in Python), `/depth.jpg` 5-58, `/api/world` 33 (`world_json`, 21 ms per call, holds `app.lock` the whole time so the next tick waits for it),
  JSON sending 8. Only `/frame.jpg` is cached; maps, lidar and depth are redrawn per request, so N tabs cost N times.
* **With the ground station (g) the rover still computes `/api/world`** (35 ms/s + the lock; `LOCAL` in `ground_station/web.py` does not contain
  it) next to the streamer: view-only 36 ms/s instead of 296 (-88 %). Behaviour / Sensors / Runs tabs add `/api/fsm`, `/api/series`, `/api/traffic`
  the same way (not in this benchmark).
* **The streamer works for nobody** (e): its thread CPU is the same as with a full-rate client (25-28 ms/s vs 29-30) and every channel is still
  encoded 5 to 20 times a second (state 5.2 ms/s, camera JPEG 10.6, app 2.6, cfg 2.2, grid 0.9) because `_cycle` encodes first and `_Client.push`
  drops it afterwards. A client with `subscribe` for one channel pays for all of them. Also: `subscribe` with an empty list means ALL.
* **Telemetry to a ground station costs 0.03 core** (streamer ~25-29 ms/s + writer 6 ms/s) and ~270-310 kB/s (~2.2-2.5 Mbit/s); with the browser's
  rpc traffic on top (g) 326-350 kB/s.
* **Always, in every mode:** building the status dict `core._publish` 14 ms/s CPU (1.3 ms per call at 10 Hz) and `RunLogger.sample` 1 ms/s,
  series flatten 0.5-0.9 ms/s: 1.5 % of a core; the status dict feeds the run log, so it stays.

Bytes per second per telemetry channel (one client, 20 Hz loop, 640x480 sim camera at 520 px, 160x120 sim depth; messages per second in brackets):

| channel | kB/s | | channel | kB/s |
|---|---|---|---|---|
| state | 141-147 (19.9) | | grid | 8.4-8.7 (2) |
| camera | 59-61 (9.7) | | viz | 3.1-3.3 (5) |
| app | 31-34 (1) | | depth (sim, 160x120 stride 2) | 20 (5) |
| scan | 21-22 (6.5) | | hello / cfg / event | 0.2-0.7 |
| total | 270 (no depth), 292 (depth) | | + rpc of a browser on the ground station | +57 |

Streamer cost per message (wall ms, 640x480 sim): state 0.24, app 1.2-1.6, cfg 1.0-1.1, grid 0.5-0.6, camera 1.1-1.6, depth 0.4-0.7, scan 0.05, viz 0.06.
Micro-benchmark of the real camera sizes (synthetic image): 1280x720 resize to 520 px + JPEG q70 = 1.7 ms (so ~17 ms/s at 10 Hz); depth 848x480
stride 2 + zlib level 1 = 5.9 ms (~29 ms/s at 5 Hz, noise-like data is the worst case); `colorize` 848x480 = 4.6 ms.
Not measured: Jetson, Webots, a real RealSense, Wi-Fi.

## After the second split step (v9, measured 2026-12-07)

Same benchmark, same machine, same session: the code BEFORE the step (commit 63e4200, a separate worktree) against the code after it, 3 repeats of 30 s
(`tools/bench_gui_split.py --all --modes abcdefgh --repeats 3`; modes a to g as above, **h** = `--headless-rover` preset + ground station + a browser that also
polls the graphs). 16 logical cores, one benchmark process at a time, but the laptop is shared with other work, so the tick time drifts between runs
(a, the same code both times: 16.1 ms and 16.1 ms here, 21 to 28 ms in the earlier, busier table above).
**The headline is CPU and bytes, not tick time** (tick time is noise-limited, see above): CPU of the view-only work, of the streamer, rover process CPU, kB/s.

| mode | tick mean ms before / after | rover CPU s/s before / after | view-only CPU in the rover ms/s before / after | streamer thread CPU ms/s | streamer encode wall ms/s | stream kB/s |
|---|---|---|---|---|---|---|
| a nothing | 16.1 / 16.1 | 0.82 / 0.80 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| b dashboard, no browser | 16.1 / 15.2 | 0.75 / 0.76 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| c dashboard + browser (rover draws) | 15.5 / 15.7 | 0.94 / 1.03 | 231 / 235 | 0 / 0 | 0 / 0 | 0 / 0 |
| d telemetry, client subscribed to all | 15.9 / 15.8 | 0.79 / 0.72 | 0 / 0 | 34 / 25 | 27 / 20 | 270 / 273 |
| e telemetry, client subscribed to nothing | 15.9 / 16.7 | 0.83 / 0.73 | 0 / 0 | 27 / **2** | 27 / **0** | 0 / 0 |
| f dashboard + telemetry, nobody connected | 16.0 / 17.3 | 0.75 / 0.71 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| g ground station + browser on it | 15.6 / 18.3 | 0.77 / 0.80 | 27 / **0** | 32 / 26 | 26 / 20 | 330 / **278** |
| h headless preset + ground station + browser with graphs | n/a / 19.1 | n/a / 0.81 | n/a / 0 | n/a / **16** | n/a / **11** | n/a / **138** |

Reading it:
* **e: a client that wants nothing costs nothing now** (streamer 27 to 2 ms/s). **g: the rover no longer builds `/api/world` for the ground station's browser**
  (27 to 0 ms/s of view-only CPU, and the 21 ms `app.lock` hold per call is gone), and the ~57 kB/s of rpc traffic is gone. **h: the headless preset halves the
  stream** (138 vs 278 kB/s: state 10 Hz, camera 5 Hz q60 at 424 px, depth 2 Hz, grid / app / world 1 Hz) and the streamer CPU (16 vs 26 ms/s).
  The graphs (`/api/series`) cost the rover nothing (rpc count unchanged, test) because the ground station keeps them.
* **An open browser on the rover's own dashboard (c) still costs about 0.2 of a core (rover CPU 1.03 vs 0.80)**: that is unchanged by design (`dashboard.render: lazy`
  is today's behaviour); the saving is to NOT use it: g / h have the rover at baseline CPU (0.80 / 0.81 vs a 0.80) while the same browser is open.
  The shared render cache (`dashboard.render_cache_hz`) only helps with several tabs.
* Rover CPU s/s moves by +-0.1 between runs (a: 0.80, d 0.72), so only the view-only / streamer columns (summed `thread_time` of the named functions and threads) are
  precise to a few ms/s.
* **Tick time: still no difference at 16 cores** (a to g within 16 to 18 ms; the 2 ms rise in g / h is drift, a and b ran at 16 in the same minutes).
* Bytes per channel with the preset (h, kB/s): state 69, app 19, scan 14, camera 14, grid 4, viz 2.7, world 1.0, rpc 5.5 (the graphs / log polling).
  Default (d): state 143, camera 61, app 31, scan 22, grid 8.6, world 2.2, viz 3.3.

**Stress variant** (`--pin 1`: the whole rover process, with its simulator, confined to ONE core; the browser, the ground station and the client run on the other
cores). This is a crude stand-in for a weaker CPU. It is NOT a Jetson measurement: no Jetson was used and I make no Jetson claim.

| mode (rover on 1 core) | tick mean / p95 / max ms | rover CPU s/s | browser request latency p50 / p95 ms: /api/state, /api/world |
|---|---|---|---|
| a nothing (before-code run) | 20.6 / 61 / 124 | 0.39 | - |
| c dashboard + browser (before-code run) | 27.0 / 92 / 192 | 0.58 | 19 / 59, 44 / 132 |
| g ground station + browser (before-code run) | 20.9 / 61 / 135 | 0.43 | 17 / 26, 40 / 83 |
| a nothing (after-code run, busier machine) | 61.7 / 189 / 306 | 0.46 | - |
| c dashboard + browser | 127.8 / 389 / 789 | 0.65 | 50 / 172, 144 / 440 |
| g ground station + browser | 63.2 / 177 / 309 | 0.51 | 9 / 37, 38 / 52 |
| h headless + ground station + browser with graphs | 66.7 / 188 / 301 | 0.50 | 8 / 36, 37 / 52 |

With one core the tick gain DOES appear, in both runs, **inside each run**: the browser on the rover's own dashboard makes the tick 31 % (first run) and 107 % (second,
busier run) longer than the baseline, with a p95 of 389 ms and a worst tick of 789 ms against a 50 ms period, and its pages answer in 50 to 440 ms; the same browser on the
ground station leaves the tick at the baseline (20.9 vs 20.6; 63 vs 62) and its pages in 9 to 52 ms. The two runs must not be compared with each other (a: 20.6 vs 61.7 ms:
the machine was much busier during the second). Two repeats per row only.

UI latency on the ground station (16 cores, mode g, browser request time, p50 / p95 ms): `/api/state` 17 / 31, `/frame.jpg` 23 / 45, `/api/world` 31 / 50 (before: 40 / 60,
the rover did it); mode c (the rover's own dashboard): 15 / 31, 22 / 44, 33 / 62. With free cores both are fast; the ground station's latency does not depend on the rover's load.
Not measured: Wi-Fi, a real phone browser, a Jetson, a real RealSense stream, Webots.

**What moved, in one list:** `/api/world` (S2), `/api/series*` (S7), the overlay time alignment (S5, S6), the VLM model (S8, opt-in); **what is cheaper on the rover:**
no encoding for channels nobody wants (S1), `render: off` and the headless preset (S3, S4), a render cache shared by tabs (S3). **Unchanged:** the camera JPEG encode (1.0 to 1.7 ms
per frame; raw video is too big), the status dict the core builds at 10 Hz (14 ms/s, it feeds the run log), `/api/run*`, `/api/fsm`, the mesh export.

## SECURITY

One optional shared token (`autonomy/auth.py`). Set the SAME environment variable in every process that talks to the rover: the name is
`security.token_env` in `config/robot.yaml` (default `CATERPILLAR_TOKEN`; the VLM server and its client read `ai.server.token_env`, same default).
The value is never in a yaml file, a log line or git; `.env.example` lists the name. Not set = no authentication (as before), and binding a
non-loopback host with no token prints one `WARN` at start.

* **Dashboard / ground-station web (HTTP):** `Authorization: Bearer <token>` or `?token=<token>`; 401 otherwise. Clients on 127.0.0.1 / ::1 are
  always allowed. The HTML and JS files (`/`, `/app.js`, ...) are served without a token (they hold no rover data); every `/api/*`, picture and
  stream needs it. In a browser open `http://<rover>:8765/?token=<token>` once: `web/auth.js` keeps it in `sessionStorage` (this tab), removes it
  from the address bar and adds it to fetch, EventSource, pictures and download links. The ground station checks its own web port the same way
  and sends the token to the rover on its telemetry connection.
* **Telemetry stream:** with a token set, the first frame of a client must be `{"cmd": "auth", "token": "..."}`; anything else, a wrong token, or
  silence for `security.auth_timeout_s` (5 s) closes the connection, and no data (not even hello) is sent before it. No loopback exemption here.
  `ground_station` and `ros_bridge` read the same variable and send the frame first. `estop` works for an authenticated client as before.
* Comparisons use `hmac.compare_digest`. This is a shared secret over plain HTTP / TCP: it keeps casual LAN clients out, it does not encrypt,
  and anyone who can sniff the network can read the token. Not tested on a real LAN or with a phone browser (loopback and a faked LAN peer only).

## Not verified
Real rover, Wi-Fi/LAN, Jetson, depth channel with a real RealSense (only synthetic frames), more than one ground station at once, phone browser.
