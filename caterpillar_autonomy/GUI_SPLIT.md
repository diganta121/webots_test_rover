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
* Forwarded to the rover on demand (`rpc`, executed by the same `api_get` / `api_post`): world, fsm, filters, series, log, traffic, runs, ports,
  and every POST (settings, commands, self-test, tuner). Those are computed on the rover only when a browser asks. Not yet moved: `/api/run*`
  (needs matplotlib and the rover's log files).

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
