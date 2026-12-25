"""The ground station's copy of the rover: connects to the telemetry stream, keeps the latest of every channel and presents it as an
object shaped like `App` (cfg, core.*, snapshot()), so the dashboard's own drawing code (autonomy/dashboard.py render_map / render_lidar /
render_camera / api_get) runs here, on this computer, unchanged. Things that need the rover's own objects (series, log, fsm, filters,
traffic, world, runs, ports) are asked for with `rpc` when a browser asks, and POSTs / commands are forwarded the same way."""
import json
import socket
import threading
import time
import zlib
from collections import deque
from types import SimpleNamespace

import numpy as np

from autonomy import auth
import cv2  # noqa: E402  (after autonomy: it picks the OpenCV that works on Ubuntu)
from autonomy.app import flatten_status
from autonomy.lidar_proc import OccupancyGrid
from autonomy.logger import SeriesBuffer
from autonomy.telemetry import PROTOCOL, ALL_CHANNELS, pack_json, read_frame
from autonomy.vision import CameraModel
from autonomy.world import WorldMap


class _Yolo:
    def __init__(self):
        self.dets = []

    def recent_dets(self, t, max_age=1.5):
        return list(self.dets)


class Mirror:
    def __init__(self, host, port, retry_s=1.0, channels=None, token=None):
        self.token = auth.get_token(None) if token is None else token      # env CATERPILLAR_TOKEN (security.token_env); "" = none
        self.host, self.port, self.retry_s = host, int(port), retry_s
        self.channels = list(channels) if channels else None
        self.cond = threading.Condition()
        self.connected = False
        self.hello = None
        self.cfg = None
        self.st = {}                                           # the rover's status dict (state channel)
        self.appd = {}                                         # App-level part (app channel)
        self.seq = 0                                           # bumps on every state / app message (what SSE waits for)
        self.wall = None                                       # rover time.time() when the last state was sent (same-machine latency)
        self.t_state = None                                    # ground-station clock of the last state message
        self.events = deque(maxlen=500)
        self.rx_bytes = {ch: 0 for ch in ALL_CHANNELS}
        self.rx_msgs = {ch: 0 for ch in ALL_CHANNELS}
        self.lat_ms = deque(maxlen=200)                        # rover sends 'wall' (time.time()) in state: same-machine latency only
        self.reconnects = 0
        self._sock = None
        self._send_lock = threading.Lock()
        self._rpc_id = 0
        self._pending = {}
        self.series = SeriesBuffer(6000)                       # the graphs' history, built here from the state stream (flatten_status), not asked from the rover
        self._series_t = -1e9
        self.frames = deque(maxlen=8)                          # (capture time, image) of the last camera frames: the overlay is drawn on the frame its tags belong to
        self.wm = None                                         # WorldMap rebuilt from the `world` channel (None = the rover has none: /api/world by rpc)
        self.world_extras = {}
        self._json_cache = (None, b"")
        self._stop = False
        self.core = SimpleNamespace(
            last_image=None, last_scan=None, last_depth=None, trail=[], t_prev=None, status=self.st, grid=None, yolo=_Yolo(),
            ekf=SimpleNamespace(initialised=False, x=np.zeros(3), pos_std=0.0),
            nav=SimpleNamespace(target=None, tr=SimpleNamespace(valid=False, S=None, tag=None), follower=SimpleNamespace(path=[])),
            cam=CameraModel(640, 480, 500.0, 500.0, 320.0, 240.0), frame_for_overlay=self._frame_for_overlay)
        self.app = _MirrorApp(self)

    # ------------------------------------------------------------------ connection
    def start(self):
        threading.Thread(target=self._run, daemon=True, name="gs-mirror").start()
        return self

    def stop(self):
        self._stop = True
        try:
            self._sock.close()
        except (OSError, AttributeError):
            pass

    def _run(self):
        while not self._stop:
            try:
                s = socket.create_connection((self.host, self.port), timeout=3.0)
                s.settimeout(None)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._sock = s
                if self.token:
                    s.sendall(pack_json(dict(cmd="auth", token=self.token)))             # must be the first frame when the rover has a token
                with self.cond:
                    self.connected = True
                    self.cond.notify_all()
                if self.channels:
                    self.send(dict(cmd="subscribe", channels=self.channels))
                while not self._stop:
                    msg, payload = read_frame(s)
                    self._on(msg, payload)
            except (OSError, ValueError, ConnectionError):
                pass
            finally:
                try:
                    self._sock.close()
                except (OSError, AttributeError):
                    pass
                with self.cond:
                    if self.connected:
                        self.reconnects += 1
                    self.connected = False
                    for p in self._pending.values():
                        p["done"].set()
                    self.cond.notify_all()
            time.sleep(self.retry_s)

    def send(self, msg):
        data = pack_json(msg)
        with self._send_lock:
            if self._sock is None or not self.connected:
                raise ConnectionError("rover not connected")
            self._sock.sendall(data)

    # ------------------------------------------------------------------ incoming
    def _on(self, h, payload):
        ch = h.get("ch")
        if ch in self.rx_msgs:
            self.rx_msgs[ch] += 1
            self.rx_bytes[ch] += (len(payload) if payload else 0)
        fn = getattr(self, "_on_" + str(ch), None)
        if fn:
            fn(h, payload)

    def _set_cfg(self, cfg, cam):
        self.cfg = cfg
        n = max(int((cfg.get("telemetry") or {}).get("frame_ring", 8)), 1)
        if n != self.frames.maxlen:
            self.frames = deque(self.frames, maxlen=n)
        c = self.core.cam
        c.width, c.height, c.fx, c.fy, c.cx, c.cy = cam["w"], cam["h"], cam["fx"], cam["fy"], cam["cx"], cam["cy"]
        c.dist, c.note = np.asarray(cam["dist"], float), cam.get("note", "")
        n_series = int((cfg.get("log") or {}).get("series_len", 6000))
        if n_series != self.series.maxlen:
            self.series = SeriesBuffer(n_series)
        c.rev += 1
        try:
            self.core.grid = OccupancyGrid(cfg)
        except Exception:
            self.core.grid = None

    def _on_hello(self, h, _):
        if h.get("protocol") != PROTOCOL:
            raise ValueError(f"telemetry protocol {h.get('protocol')} != {PROTOCOL}")
        self.hello = h
        self.wm = None                                          # the rover sends the layout again right after hello
        self._set_cfg(h["cfg"], h["camera"])

    def _on_cfg(self, h, _):
        if self.cfg is not None and h["cfg"] == self.cfg:
            return
        self._set_cfg(h["cfg"], h["camera"])

    def _on_state(self, h, _):
        st = h["st"]
        with self.cond:
            self.st = st
            self.core.status = st
            self.core.t_prev = h.get("t")
            self.t_state = time.monotonic()
            self._add_series(st)
            self.wall = h.get("wall")
            if h.get("wall"):
                self.lat_ms.append((time.time() - h["wall"]) * 1000.0)
            self.seq += 1
            self.cond.notify_all()

    def _add_series(self, st):
        """One sample of every graph signal per 0.1 s of rover time (the rover did this itself at 10 Hz before)."""
        t = st.get("t")
        if t is None or t - self._series_t < 0.1:
            return
        self._series_t = t
        try:
            self.series.add(t, flatten_status(st, self.appd.get("health")))
        except Exception:
            pass

    def _on_app(self, h, _):
        with self.cond:
            self.appd = h["app"]
            self.seq += 1
            self.cond.notify_all()

    def _on_viz(self, h, _):
        c = self.core
        e = h["ekf"]
        c.ekf = SimpleNamespace(initialised=e["initialised"], x=np.array(e["x"] if e["x"] else [0, 0, 0], float), pos_std=e["pos_std"])
        c.trail = [tuple(p) for p in h["trail"]]
        tr = h["tr"]
        c.nav = SimpleNamespace(target=h["target"], tr=SimpleNamespace(valid=tr["valid"], S=tr["S"], tag=tr["tag"]),
                                follower=SimpleNamespace(path=[tuple(p) for p in h["path"]]))
        c.yolo.dets = [SimpleNamespace(**d) for d in h["dets"]]

    def _on_world(self, h, _):
        """The Setup layout (only when it changed) + the rover-only map extras (autonomy/worldview.py)."""
        lay = h.get("layout")
        if lay is not None:
            lay["markers"] = {int(k): v for k, v in lay["markers"].items()}
            self.wm = WorldMap(lay, *h["flips"])
        elif self.wm is not None:
            self.wm.flip_h, self.wm.flip_v = bool(h["flips"][0]), bool(h["flips"][1])
        self.world_extras = h["extras"]

    def _on_scan(self, h, payload):
        xy = np.frombuffer(payload, np.float32).reshape(-1, 2)
        self.core.last_scan = SimpleNamespace(xy=xy, t=h.get("ts", 0.0))

    def _on_camera(self, h, payload):
        img = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        if img.shape[1] != h["w"]:                              # back to the camera's own size: tag pixels, boxes and the overlay then fit
            img = cv2.resize(img, (h["w"], h["h"]), interpolation=cv2.INTER_LINEAR)
        self.core.last_image = img
        t = h.get("img_t")                                      # an older rover has no img_t: the time it streamed the frame is the best there is
        self.frames.append((float(t if t is not None else h.get("ts", 0.0)), img))

    def _frame_for_overlay(self, tags=None):
        """(image, its capture time, skew) for the camera view: the frame the newest tags were found in (closest capture time in the ring),
        else the newest frame. skew = frame time - tag time (0 when there is no tag): the overlay prints it when it is larger than telemetry.overlay_tol_s."""
        frames = list(self.frames)
        if not frames:
            return None
        ts = [t["t_img"] for t in (self.core.status.get("tags") if tags is None else tags) or [] if t.get("t_img") is not None]
        if not ts:
            return frames[-1][1], frames[-1][0], 0.0
        tref = max(ts)
        t, img = min(frames, key=lambda f: abs(f[0] - tref))
        return img, t, t - tref

    def _on_depth(self, h, payload):
        mm = np.frombuffer(zlib.decompress(payload), np.uint16).reshape(h["h"], h["w"])
        self.core.last_depth = SimpleNamespace(depth=mm.astype(np.float32) * h["scale"])

    def _on_grid(self, h, payload):
        g = self.core.grid
        if g is None or (h["nx"], h["ny"]) != (g.nx, g.ny):
            return
        raw = zlib.decompress(payload)
        n = g.nx * g.ny
        g.L = np.frombuffer(raw[:n * 2], np.float16).astype(np.float32).reshape(g.ny, g.nx)
        nb = (n + 7) // 8
        off = n * 2
        for name in ("prior", "blind", "terrain"):
            bits = np.unpackbits(np.frombuffer(raw[off:off + nb], np.uint8))[:n].astype(bool).reshape(g.ny, g.nx)
            setattr(g, name, bits)
            off += nb
        g.extra, g.scans, g.prior_version = h["extra"], h["scans"], h["prior_version"]
        g.rev = h["rev"]
        g._inflated = None

    def _on_event(self, h, _):
        self.events.extend(h["events"])

    def _on_rpc(self, h, payload):
        p = self._pending.get(h.get("id"))
        if p is not None:
            p["res"] = (h.get("code", 500), payload or b"", h.get("ctype", "application/json"))
            p["done"].set()

    # ------------------------------------------------------------------ for the web server
    def wait_update(self, seq, timeout):
        with self.cond:
            if self.seq == seq:
                self.cond.wait(timeout)
            return self.seq

    def snapshot(self):
        st = dict(self.st)
        st.update(self.appd)
        st["gs"] = dict(connected=self.connected, age_s=None if self.t_state is None else round(time.monotonic() - self.t_state, 2),
                        rover=f"{self.host}:{self.port}", reconnects=self.reconnects, rover_wall=self.wall)
        return st

    def state_json(self):
        """/api/state body, serialised once per update and shared by every browser / SSE client."""
        key = (self.seq, self.connected)
        if self._json_cache[0] != key:
            from autonomy.dashboard import _default
            self._json_cache = (key, json.dumps(self.snapshot(), default=_default).encode())
        return self._json_cache[1]

    def rpc(self, method, path, query="", body=None, timeout=15.0):
        """The rover's own answer to a GET / POST of the HTTP dashboard -> (code, bytes, content type)."""
        with self.cond:
            self._rpc_id += 1
            rid = self._rpc_id
            p = self._pending[rid] = dict(done=threading.Event(), res=None)
        try:
            self.send(dict(cmd="rpc", id=rid, method=method, path=path, query=query, body=body or {}))
            if not p["done"].wait(timeout) or p["res"] is None:
                return 504, b'{"error":"rover did not answer"}', "application/json"
            return p["res"]
        except ConnectionError:
            return 503, b'{"error":"rover not connected"}', "application/json"
        finally:
            self._pending.pop(rid, None)

    def stats(self):
        out = dict(connected=self.connected, reconnects=self.reconnects, rx=dict(msgs=dict(self.rx_msgs), bytes=dict(self.rx_bytes)))
        if getattr(self, "advisor", None) is not None:
            out["advisor"] = self.advisor.status()
        return out


class _MirrorApp:
    """What dashboard.api_get / render_* need from `app`."""

    def __init__(self, m):
        self.m = m
        self.lock = threading.RLock()

    @property
    def cfg(self):
        return self.m.cfg

    @property
    def core(self):
        return self.m.core

    @property
    def cam_overlay(self):
        return bool(self.m.appd.get("overlay"))

    @property
    def series(self):
        return self.m.series

    def snapshot(self):
        return self.m.snapshot()

    def world_json(self):
        """/api/world built here from the mirrored grid / scan / pose and the rover's `world` extras: the rover is not asked."""
        from autonomy.worldview import world_view
        return world_view(self.m.wm, self.m.core, self.m.world_extras)
