# Telemetry stream (rover -> ground station / ROS bridge), v1

Goal: the rover process only measures, decides and streams; everything heavy for humans (map pictures, camera overlay, graphs, 3D views)
is rendered by a separate ground-station program on the receiving computer. The same stream feeds the ROS 2 bridge.

## Transport
* TCP, rover side listens on `telemetry.host:telemetry.port` (default 127.0.0.1:8770; LAN only when set; optional shared token since v8 AUTH (`security.token_env`, SECURITY in GUI_SPLIT.md): without one, same rule as the
  dashboard: never expose beyond a trusted network). Many clients allowed; each has its own bounded send queue (drop-oldest per
  channel, never blocks the control loop).
* Frame = 4-byte big-endian length N, then N bytes: 1 byte kind ('J' = JSON utf-8, 'B' = binary), then for 'J' the JSON object, for
  'B' a 2-byte big-endian header length H, H bytes JSON header, then the payload bytes.
* Every message has `ch` (channel), `t` (rover monotonic time of the data), `seq` (per channel).

## Channels (rover -> client)
| ch | kind | rate | content |
|---|---|---|---|
| `hello` | J | on connect | protocol 1, profile, stage, features, robot dims, camera model (w, h, fx, fy, cx, cy, dist), depth mount, lidar mount, arena + markers (world_snapshot) |
| `state` | J | control rate / N (default 20 Hz) | the flattened status dict (`app.flatten_status`) + pose, cmd chain, nav node, mission step |
| `event` | J | as they happen | log events (level, cat, msg, t) |
| `scan` | B | per scan | header {n, angle0, dang | or xy}, payload float32 xy (robot frame) |
| `grid` | B | on grid.rev change, <= 2 Hz | header {nx, ny, res, ox, oy, rev}, payload zlib(uint8 occupancy 0..255) + optional terrain / lethal layers |
| `camera` | B | <= telemetry.camera_hz (default 10) | header {w, h, enc: "jpeg"}, payload JPEG (encoded on the streamer thread, quality telemetry.jpeg_q) |
| `depth` | B | <= telemetry.depth_hz (default 5) | header {w, h, fx, fy, cx, cy, scale}, payload zlib(uint16 mm), downsampled by telemetry.depth_stride |
| `world` | J | `telemetry.world_hz` (2) | v9: `{layout, flips, extras}`: the Setup layout (WorldMap.L, only when it changed, else null) and the map data only the rover knows (route, learned obstacles / markers, breadcrumbs, SLAM path, search spots, coverage bits) in the internal frame, from `autonomy/worldview.py`; the ground station builds /api/world from it + its own grid / scan / pose (a rover without it: rpc). Announced by `world_hz` in `hello.rates`. |
| `imu` | J | batched 10 Hz | list of (t, gyro, acc, q) |
| `tags` | J | per vision result | detections (id, range, bearing, corners) |
| `terrain` | B | on map rev, <= 1 Hz | elevation grid float16 + known mask (when terrain.enabled) |

## Commands (client -> rover), JSON frames with `cmd`
`estop` (always honoured, from any client), `start`, `stop`, `retry`, `param {path, value}`, `toggle {name, on}`, `subscribe {channels}`, `hint {task, img_t, seen, bearing_deg, conf, ms, free, near, obstacle, text}` (v9: a VLM answer computed by the ground station; accepted only when `ai.backend` is `ground_station` and age-checked with `img_t`, AI_LAN.md).
**`subscribe`:** no subscribe or `channels: []` means ALL channels (ros_bridge and the ground station rely on it), `["hello"]` means nothing (hello and rpc are always delivered); since v9 the rover encodes a channel only while at least one connected, authenticated client subscribed to it.
Commands go through the same `App` methods as the HTTP dashboard (same validation, same safety: the SafetySupervisor stays last).
ROS `cmd_vel` is NOT a channel in v1 (manual driving stays on the RC transmitter).


## As implemented (v8 GUI workstream; code: `autonomy/telemetry.py`, `ground_station/`)
* Channels sent today: `hello` (protocol, profile, stage, features, the whole config as plain JSON, camera model, rates), `cfg` (the config +
  camera model again whenever either changed), `state` (core.status + calibration narrative + `wall` = rover time.time() for latency; the
  `tags` list is inside it), `app` (the App-level part of /api/state: settings, toggles, self-test, tuner, connections; only when it
  changed, <= `telemetry.app_hz`), `viz` (EKF pose, trail, planned path, target, tag/LiDAR geometry, YOLO boxes: what the map and camera
  pictures need), `event`, `scan`, `grid`, `camera`, `depth`, `rpc`.
* `grid` payload = zlib( float16 log-odds L | packed bits prior | blind | terrain ); header nx, ny, res, ox, oy, rev, extra, scans,
  prior_version. The ground station rebuilds a real `OccupancyGrid` from it and computes the potential field itself.
* `camera`: JPEG of the picture shrunk to `telemetry.camera_max_w`; the header carries the camera's own w/h, the ground station scales it
  back so tag pixels, boxes and the overlay fit. `depth`: zlib(uint16 mm), every `depth_stride`-th pixel, header scale = 0.001.
* NOT implemented yet (reserved): `imu` (the imu block is in `state`), `tags` (in `state`), `terrain`.
* `rpc` (client -> rover `{cmd: "rpc", id, method: GET|POST, path, query, body}`; answer = binary frame `{ch: "rpc", id, code, ctype}` + body):
  the rover runs the very same `dashboard.api_get` / `api_post` the HTTP dashboard runs, so every /api/* answer is identical. A thread
  per request (at most 8 in flight per client), the reader thread stays free for `estop`.
* Commands handled on the reader thread: `estop` (never queued behind anything), `start`, `stop`, `retry` (= POST /api/cmd), `param`
  (= POST /api/param, same validation), `toggle` (= the `feature` command), `subscribe`. A failing command is counted in
  `TelemetryServer.errors` and logged as a WARN event; it never reaches the control loop.
* Queues: per client and channel a deque (`telemetry.queue_len`, events `event_queue_len`); a full queue drops its OLDEST message
  (counted per channel). A client that accepts nothing for `send_timeout_s` is disconnected. Priority when sending: rpc, event, hello, cfg,
  state, app, viz, scan, grid, camera, depth.
* Cost to the rover: the control loop never calls the server (no hook in `App.tick`). The streamer thread sleeps on an Event while no
  client is connected. The streamer reads the core's live objects without locks (like the HTTP dashboard did); a snapshot taken while the core
  changes it is skipped and counted (`errors`), the next cycle sends a fresh one.
* `GET /api/telemetry` (rpc or the rover's own dashboard) = per-channel messages / bytes / dropped / mean encode ms.
* ROS 2: `ros_bridge/` is a client of this stream (ROS_BRIDGE.md); it only ever sends `subscribe` and `estop`.

## Streaming from Webots (v9)

The Webots controller streams like `main_sim.py --telemetry`. Switch it with environment variables (`adapters/webots_env.py`): `CATERPILLAR_TELEMETRY=1`, `CATERPILLAR_TELEMETRY_HOST`
(default 127.0.0.1), `CATERPILLAR_TELEMETRY_PORT`, or any `telemetry.*` key through `CATERPILLAR_OVERRIDES` (JSON). `python tools/webots_run.py --telemetry` does it for a headless run and
prints the rate of every channel. Measured over 60 s of simulated time (ROS_BRIDGE.md "Webots"): state 19.8 / s (20), viz 5.0 (5), scan 9.9 (10), camera 9.9 (10, about 143 kB/s of JPEG),
grid 2.0 (2); the rates are per WALL second, so they do not change with the simulation speed. The channels in Webots carry `t` = the Webots simulation time (`robot.getTime()`),
and `state.st.truth` is the supervisor position, which the real rover does not have. `depth` appears when `depth.enabled` is on (override).
## Time alignment (v9 GUI split)
Every picture and every overlay datum carries the rover time it was captured, so the ground station can put them together without guessing.
* `camera` header `img_t` = capture time of the JPEG's frame (`core.last_frame_ref`, one (time, image) tuple read once); `ts` stays the time it was streamed.
  `depth` header `ts` = the depth frame's capture time.
* `state.tags[*].t_img` = capture time of the frame the tag was found in (pixel `px` / `corners` belong to THAT frame); `viz.dets[*].t_img` = the frame
  each YOLO model processed (models run at their own pace, so boxes of different models can differ).
* The ground station keeps the last `telemetry.frame_ring` (8) camera frames by `img_t`, draws the tags on the frame closest to their `t_img` (else the
  newest) and prints the offset next to a tag or box when it is larger than `telemetry.overlay_tol_s` (0.25 s), e.g. `ID1 1.2m +3deg (-100ms)`.
  A rover without these fields (older) is drawn as before: newest frame, no offsets.
* Times are the rover's own clock; nothing here needs the two computers' clocks to agree (`state.wall` is only used to print the latency on one machine).
