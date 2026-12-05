# Telemetry stream (rover -> ground station / ROS bridge), v1

Goal: the rover process only measures, decides and streams; everything heavy for humans (map pictures, camera overlay, graphs, 3D views)
is rendered by a separate ground-station program on the receiving computer. The same stream feeds the ROS 2 bridge.

## Transport
* TCP, rover side listens on `telemetry.host:telemetry.port` (default 127.0.0.1:8770; LAN only when set; no auth today, same rule as the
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
| `imu` | J | batched 10 Hz | list of (t, gyro, acc, q) |
| `tags` | J | per vision result | detections (id, range, bearing, corners) |
| `terrain` | B | on map rev, <= 1 Hz | elevation grid float16 + known mask (when terrain.enabled) |

## Commands (client -> rover), JSON frames with `cmd`
`estop` (always honoured, from any client), `start`, `stop`, `retry`, `param {path, value}`, `toggle {name, on}`, `subscribe {channels}`.
Commands go through the same `App` methods as the HTTP dashboard (same validation, same safety: the SafetySupervisor stays last).
ROS `cmd_vel` is NOT a channel in v1 (manual driving stays on the RC transmitter).
