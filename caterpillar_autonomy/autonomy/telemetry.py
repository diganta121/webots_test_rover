"""Telemetry stream: the rover side (TelemetryServer) and the framing shared with the ground station (see TELEMETRY.md).

The rover only measures, decides and streams. A thread of its own (the streamer) reads the core's latest data at the configured rates,
serialises / compresses / JPEG-encodes it and puts it in a bounded per-client queue; one writer thread per client sends it. The control
loop never calls into this module: no hook in App.tick, no lock taken, nothing computed while no client is connected (the streamer
sleeps on a condition). Anything that goes wrong here is counted and logged here, it never reaches the control loop.

Frame = 4-byte big-endian length N, then N bytes: kind 'J' + JSON, or kind 'B' + 2-byte header length H + JSON header + payload.
"""
import json
import socket
import struct
import threading
import time
import zlib
from collections import deque

import cv2
import numpy as np

from . import auth

PROTOCOL = 1
MAX_FRAME = 64 * 1024 * 1024
# Map-layer channels (v9 VIZ): OPT-IN. A client gets them only when its `subscribe` names them, and the streamer builds one only while at least
# one connected client asked for it, so they cost nothing when nobody does (TELEMETRY.md "Map layers").
LAYER_CHANNELS = ("path", "obstacles", "stvl", "terrain")
CH_ORDER = ("rpc", "hello", "event", "cfg", "state", "app", "viz", "world", "scan", "grid", "camera", "depth") + LAYER_CHANNELS      # send priority, high first
ALL_CHANNELS = ("hello", "cfg", "state", "app", "viz", "world", "event", "scan", "grid", "camera", "depth", "rpc") + LAYER_CHANNELS
DEFAULT_CHANNELS = tuple(c for c in ALL_CHANNELS if c not in LAYER_CHANNELS)             # what a client that never subscribes receives


def _default(o):
    if isinstance(o, np.floating):
        return float(o)
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)


def dumps(obj):
    return json.dumps(obj, default=_default, separators=(",", ":")).encode("utf-8")


def pack_json(obj):
    body = b"J" + dumps(obj)
    return struct.pack(">I", len(body)) + body


def pack_bin(header, payload=b""):
    h = dumps(header)
    body = b"B" + struct.pack(">H", len(h)) + h + bytes(payload)
    return struct.pack(">I", len(body)) + body


def _recv_exact(sock, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(min(n - len(buf), 1 << 20))
        if not chunk:
            raise ConnectionError("closed")
        buf += chunk
    return bytes(buf)


def read_frame(sock):
    """One frame from a blocking socket -> (header dict, payload bytes or None). Raises ConnectionError / ValueError."""
    (n,) = struct.unpack(">I", _recv_exact(sock, 4))
    if n < 1 or n > MAX_FRAME:
        raise ValueError(f"bad frame length {n}")
    body = _recv_exact(sock, n)
    return parse_body(body)


def parse_body(body):
    kind = body[:1]
    if kind == b"J":
        return json.loads(body[1:].decode("utf-8")), None
    if kind == b"B":
        (h,) = struct.unpack(">H", body[1:3])
        return json.loads(body[3:3 + h].decode("utf-8")), body[3 + h:]
    raise ValueError(f"bad frame kind {kind!r}")


def strip_cfg(cfg):
    """The config as plain JSON data (no private objects): what the ground station renders from."""
    return json.loads(json.dumps({k: v for k, v in cfg.items() if not str(k).startswith("_")}, default=str))


class _Client:
    """One connected ground station: a bounded queue per channel (drop-oldest), a writer thread and a reader thread."""
    authed = True                                              # instances of a server with a token start False and flip on a valid auth frame

    def __init__(self, server, sock, addr):
        self.server, self.sock, self.addr = server, sock, addr
        self.cond = threading.Condition()
        tc = server.tc
        self.q = {ch: deque(maxlen=int(tc["event_queue_len"]) if ch == "event" else (64 if ch == "rpc" else int(tc["queue_len"])))
                  for ch in ALL_CHANNELS}
        self.subs = set(DEFAULT_CHANNELS)
        self.alive = True
        self.authed = not server.token                         # with a token set, nothing is sent until the first frame {cmd: auth, token}
        self.greeted = False                                   # True once the hello frame is queued: no data channel may overtake it
        self.dropped = {ch: 0 for ch in ALL_CHANNELS}
        self.sent_bytes = {ch: 0 for ch in ALL_CHANNELS}
        self.sent_msgs = {ch: 0 for ch in ALL_CHANNELS}
        self.rpc_busy = 0
        self.t_connect = time.time()
        sock.settimeout(float(tc["send_timeout_s"]))
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.wt = threading.Thread(target=self._writer, daemon=True, name="telemetry-w")
        self.rt = threading.Thread(target=self._reader, daemon=True, name="telemetry-r")
        self.wt.start()
        self.rt.start()

    def push(self, ch, data):
        """Queue an encoded frame; the oldest one of that channel is dropped when the queue is full. Never blocks."""
        if not self.authed or (ch not in ("hello", "rpc") and (not self.greeted or ch not in self.subs)):
            return
        with self.cond:
            q = self.q[ch]
            if len(q) == q.maxlen:
                self.dropped[ch] += 1
            q.append(data)
            self.cond.notify()

    def close(self):
        self.alive = False
        with self.cond:
            self.cond.notify_all()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)               # Linux: close() alone does not end the connection while the reader thread waits in recv
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass
        self.server._forget(self)

    def _next(self):
        with self.cond:
            while self.alive:
                for ch in CH_ORDER:
                    if self.q[ch]:
                        return ch, self.q[ch].popleft()
                self.cond.wait(0.5)
        return None, None

    def _writer(self):
        try:
            while self.alive:
                ch, data = self._next()
                if data is None:
                    break
                self.sock.sendall(data)
                self.sent_bytes[ch] += len(data)
                self.sent_msgs[ch] += 1
        except (OSError, ValueError):
            pass
        finally:
            self.close()

    def _reader(self):
        try:
            if not self.authed:
                self.sock.settimeout(self.server.auth_timeout_s)      # a silent connection does not hold a slot for ever
                msg, _ = read_frame(self.sock)
                if not isinstance(msg, dict) or msg.get("cmd") != "auth" or not auth.tokens_match(msg.get("token"), self.server.token):
                    self.server.auth_failures += 1
                    self.server.auth_rejected(self)
                    return
                self.authed = True
                self.server.greet(self)
            self.sock.settimeout(None)
            while self.alive:
                msg, _ = read_frame(self.sock)
                self.server.on_command(self, msg)
        except (OSError, ValueError, ConnectionError):
            pass
        finally:
            self.close()


class TelemetryServer:
    def __init__(self, app):
        self.app = app
        self.tc = app.cfg["telemetry"]
        sec = app.cfg.get("security")
        self.token = auth.get_token(sec)                          # "" = no authentication
        self.auth_timeout_s = float((sec or {}).get("auth_timeout_s", 5.0))
        self.auth_failures = 0
        self.clients = []
        self.lock = threading.Lock()
        self.have_client = threading.Event()
        self._run = False
        self.sock = None
        self.port = None
        self.errors = 0
        self.last_error = None
        self.hints = dict(accepted=0, stale=0, bad=0, ignored=0)       # `hint` commands of a ground station that hosts the VLM (core.ai_inject)
        self.seq = {ch: 0 for ch in ALL_CHANNELS}
        self.encode_ms = {}                                           # channel -> [count, total ms] (streamer-thread cost)
        self._last = {}                                               # channel -> (time of last send, identity of the data)
        self._cfg_json = None
        self._ev_id = 0
        self._app_json = None
        self._world_json = None                                       # the layout last sent on the world channel

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        auth.warn_if_open("telemetry", self.tc["host"], self.token)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.tc["host"], int(self.tc["port"])))
        self.sock.listen(4)
        self.port = self.sock.getsockname()[1]
        self._run = True
        threading.Thread(target=self._accept, daemon=True, name="telemetry-accept").start()
        threading.Thread(target=self._stream, daemon=True, name="telemetry-stream").start()
        return self

    def stop(self):
        self._run = False
        self.have_client.set()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)                   # Linux: wakes accept(); without it the port stays taken
        except (OSError, AttributeError):
            pass
        try:
            self.sock.close()
        except (OSError, AttributeError):
            pass
        for c in list(self.clients):
            c.close()

    def _accept(self):
        while self._run:
            try:
                s, addr = self.sock.accept()
            except OSError:
                break
            try:
                c = _Client(self, s, addr)
                with self.lock:
                    self.clients.append(c)
                if not self.token:                             # with a token the reader thread greets after the auth frame (c.authed may already be True here)
                    self.greet(c)
            except Exception as e:
                self._fail("accept", e)

    def greet(self, c):
        """The client may receive data now (at once without a token, after its auth frame with one): hello first, then every channel."""
        c.push("hello", self._hello())
        c.greeted = True
        self._forget_sent()                                           # a new client gets every channel again at once
        self.have_client.set()

    def _forget_sent(self):
        """Every channel is due again and the de-duplicated ones (cfg, app, grid) are re-sent: used when a client arrives or subscribes."""
        self._last.clear()
        self._cfg_json = None
        self._app_json = None
        self._world_json = None

    def wanted(self, ch):
        """True when at least one authenticated, connected client subscribed to `ch`: nothing is encoded for a channel nobody listens to."""
        return any(c.authed and c.alive and ch in c.subs for c in list(self.clients))

    def auth_rejected(self, c):
        """A first frame that is not a valid auth: logged (never the token), the connection is closed by the caller."""
        self.app.core._event(f"telemetry: rejected {c.addr[0]} (no valid auth frame)", "WARN", "telemetry")

    def _forget(self, c):
        with self.lock:
            if c in self.clients:
                self.clients.remove(c)
            if not self.clients:
                self.have_client.clear()

    def _fail(self, where, e):
        self.errors += 1
        self.last_error = f"{where}: {e!r}"

    # ------------------------------------------------------------------ commands from clients
    def on_command(self, client, msg):
        """Runs on the client's reader thread. estop is handled right here, on the spot, never behind another request."""
        cmd = msg.get("cmd")
        app = self.app
        try:
            if cmd == "estop":
                self._post("/api/cmd", dict(name="estop"))
            elif cmd in ("start", "stop", "retry"):
                self._post("/api/cmd", dict(name=cmd))
            elif cmd == "param":
                self._post("/api/param", dict(path=msg["path"], value=msg["value"]))
            elif cmd == "toggle":
                self._post("/api/cmd", dict(name="feature", arg=dict(name=msg["name"], on=bool(msg["on"]))))
            elif cmd == "hint":                                           # only reaches here after the auth frame; accepted only when ai.backend == ground_station
                r = app.core.ai_inject(msg)
                self.hints[r] += 1
            elif cmd == "subscribe":
                chs = set(msg.get("channels") or DEFAULT_CHANNELS)             # an empty list = everything except the opt-in layers; "nothing" is ["hello"] (TELEMETRY.md)
                client.subs = (chs & set(ALL_CHANNELS)) | {"hello", "rpc"}
                self._forget_sent()                                       # a channel nobody wanted until now is sent again at once
            elif cmd == "rpc":
                if client.rpc_busy >= 8:
                    client.push("rpc", pack_bin(dict(ch="rpc", id=msg.get("id"), code=429, ctype="application/json"), b'{"error":"too many requests"}'))
                else:
                    client.rpc_busy += 1
                    threading.Thread(target=self._rpc, args=(client, msg), daemon=True, name="telemetry-rpc").start()
        except Exception as e:
            self._fail(f"command {cmd}", e)
            app.core._event(f"telemetry command {cmd} failed: {e!r}", "WARN", "telemetry")

    def _post(self, path, body):
        from .dashboard import api_post
        return api_post(self.app, path, body)

    def _rpc(self, client, msg):
        """GET / POST of the HTTP dashboard through the stream: same functions (dashboard.api_get / api_post), same answers."""
        from .dashboard import api_get, api_post, render_refused
        rid = msg.get("id")
        try:
            refused = None if str(msg.get("method", "GET")).upper() == "POST" else render_refused(self.app, msg.get("path", ""))
            if refused is not None:
                code, body, ctype = refused[0], dumps(refused[1]), refused[2]
            elif str(msg.get("method", "GET")).upper() == "POST":
                code, ans = api_post(self.app, msg.get("path", ""), msg.get("body") or {})
                body, ctype = dumps(ans), "application/json"
            else:
                r = api_get(self.app, msg.get("path", ""), msg.get("query", ""))
                if r is None:
                    code, body, ctype = 404, b'{"error":"not found"}', "application/json"
                else:
                    code, b, ctype = r
                    body = dumps(b) if isinstance(b, (dict, list)) else (b.encode("utf-8") if isinstance(b, str) else b)
        except Exception as e:
            code, body, ctype = 500, dumps(dict(error=repr(e))), "application/json"
        finally:
            client.rpc_busy -= 1
        client.push("rpc", pack_bin(dict(ch="rpc", id=rid, code=code, ctype=ctype), body))

    # ------------------------------------------------------------------ streamer
    def _send(self, ch, frame):
        for c in list(self.clients):
            c.push(ch, frame)

    def _hdr(self, ch, **kw):
        self.seq[ch] += 1
        return dict(ch=ch, t=self._t(), seq=self.seq[ch], **kw)

    def _t(self):
        t = self.app.core.t_prev
        return float(t) if t is not None else 0.0

    def _hello(self):
        app = self.app
        cam = app.core.cam
        h = self._hdr("hello", protocol=PROTOCOL, profile=app.profile, stage=app.cfg["stage"], features=app.cfg.get("features"),
                      cfg=strip_cfg(app.cfg), camera=dict(w=cam.width, h=cam.height, fx=cam.fx, fy=cam.fy, cx=cam.cx, cy=cam.cy,
                                                           dist=list(cam.dist), note=cam.note),
                      rates={k: self.tc[k] for k in self.tc if k.endswith("_hz")})
        return pack_json(h)

    def _due(self, ch, now, hz):
        last = self._last.get(ch)
        return last is None or now - last[0] >= 1.0 / max(float(hz), 0.1)

    def _timed(self, ch, fn):
        t0 = time.perf_counter()
        r = fn()
        e = self.encode_ms.setdefault(ch, [0, 0.0])
        e[0] += 1
        e[1] += (time.perf_counter() - t0) * 1000.0
        return r

    def _stream(self):
        base = min(1.0 / max(float(self.tc[k]), 0.5) for k in self.tc if k.endswith("_hz"))
        while self._run:
            self.have_client.wait()                                    # no client: asleep, zero work
            if not self._run:
                break
            t0 = time.monotonic()
            try:
                self._cycle(t0)
            except Exception as e:                                     # a snapshot taken while the core mutates it: try again next cycle
                self._fail("stream", e)
            time.sleep(max(0.002, base - (time.monotonic() - t0)))

    def _cycle(self, now):
        tc, app, core = self.tc, self.app, self.app.core
        if not self.clients:
            return
        want = {ch: self.wanted(ch) for ch in ALL_CHANNELS}                # S1: a channel nobody subscribed to is not even encoded
        if want["state"] and self._due("state", now, tc["state_hz"]):
            self._last["state"] = (now, None)

            def state():
                st = dict(core.status)
                app.calib_narrative(st)
                return pack_json(self._hdr("state", st=st, wall=time.time()))
            self._safe("state", state)
        if any(want[c] for c in ("app", "cfg", "event")) and self._due("app", now, tc["app_hz"]):
            self._last["app"] = (now, None)
            if want["app"]:
                def appd():
                    d = app.app_snapshot()
                    body = dumps(d)
                    if body == self._app_json:
                        return None
                    self._app_json = body
                    return pack_json(self._hdr("app", app=d))
                self._safe("app", appd)
            if want["cfg"]:
                self._safe("cfg", self._cfg_frame)
            if want["event"]:
                self._events()
        if want["viz"] and self._due("viz", now, tc["viz_hz"]):
            self._last["viz"] = (now, None)
            self._safe("viz", self._viz)
        if want["world"] and self._due("world", now, tc["world_hz"]):
            self._last["world"] = (now, None)
            self._safe("world", self._world)
        scan = core.last_scan
        if want["scan"] and scan is not None and self._due("scan", now, tc["scan_hz"]) and self._last.get("scan", (0, None))[1] is not scan:
            self._last["scan"] = (now, scan)
            self._safe("scan", lambda: self._scan(scan))
        g = core.grid
        if want["grid"] and g is not None and self._due("grid", now, tc["grid_hz"]):
            key = (g.rev, round(g.extra, 4), g.prior_version, g.scans > 0)
            if self._last.get("grid", (0, None))[1] != key:
                self._last["grid"] = (now, key)
                self._safe("grid", lambda: self._grid(g))
            else:
                self._last["grid"] = (now, key)
        ref = core.last_frame_ref or ((None, core.last_image) if core.last_image is not None else None)     # (capture time, image) read once
        img = ref[1] if ref else None
        if want["camera"] and img is not None and self._due("camera", now, tc["camera_hz"]) and self._last.get("camera", (0, None))[1] is not img:
            self._last["camera"] = (now, img)
            self._safe("camera", lambda: self._camera(img, ref[0]))
        d = core.last_depth
        if want["depth"] and d is not None and d.depth is not None and self._due("depth", now, tc["depth_hz"]) and self._last.get("depth", (0, None))[1] is not d:
            self._last["depth"] = (now, d)
            self._safe("depth", lambda: self._depth(d))
        self._layers(now)

    def _safe(self, ch, fn):
        try:
            fr = self._timed(ch, fn)
            if fr is not None:
                self._send(ch, fr)
        except Exception as e:
            self._fail(ch, e)

    def _cfg_frame(self):
        c = dumps(strip_cfg(self.app.cfg))
        if c == self._cfg_json:
            return None
        self._cfg_json = c
        cam = self.app.core.cam
        return pack_json(self._hdr("cfg", cfg=json.loads(c), camera=dict(w=cam.width, h=cam.height, fx=cam.fx, fy=cam.fy, cx=cam.cx, cy=cam.cy,
                                                                          dist=list(cam.dist), note=cam.note)))

    def _events(self):
        lg = self.app.logger
        ev = lg.query(self._ev_id, "INFO", None, "", 200)
        if ev:
            self._ev_id = ev[-1]["id"]
            self._send("event", pack_json(self._hdr("event", events=ev)))

    def _viz(self):
        core = self.app.core
        e = core.ekf
        tr = core.nav.tr
        fol = getattr(core.nav, "follower", None)
        dets = []
        if core.yolo is not None and core.t_prev is not None:
            timed = core.yolo.recent_dets_timed(core.t_prev) if hasattr(core.yolo, "recent_dets_timed") else [(None, d) for d in core.yolo.recent_dets(core.t_prev)]
            dets = [dict(box=list(d.box), kind=d.kind, name=d.name, conf=d.conf, model=d.model, t_img=None if tt is None else round(float(tt), 3)) for tt, d in timed]
        return pack_json(self._hdr("viz", ekf=dict(initialised=bool(e.initialised), x=list(e.x) if e.initialised else None, pos_std=float(e.pos_std)
                                                   if e.initialised else 0.0),
                                   trail=core.trail, path=[list(p) for p in (getattr(fol, "path", None) or [])], target=core.nav.target,
                                   tr=dict(valid=bool(tr.valid), S=list(tr.S) if tr.valid else None, tag=list(tr.tag) if tr.valid else None),
                                   dets=dets))

    def _world(self):
        """The map data only the rover knows (autonomy/worldview.py): the Setup layout when it changed, the extras every time. The ground
        station draws /api/world from this plus its own copy of the grid, scan and pose. No app lock (like every channel here: the control loop never
        waits for the streamer); a snapshot taken while the core changes it raises, is counted in `errors` and is sent again next cycle."""
        from .worldview import world_extras
        app = self.app
        wm = app.cfg["_world"]
        layout = dumps(dict(wm.L, markers={str(k): v for k, v in wm.L["markers"].items()}))
        ex = world_extras(app.core)
        flips = [bool(wm.flip_h), bool(wm.flip_v)]
        send_layout = layout != self._world_json
        self._world_json = layout
        return pack_json(self._hdr("world", layout=json.loads(layout) if send_layout else None, flips=flips, extras=ex))

    def _scan(self, scan):
        xy = np.ascontiguousarray(scan.xy, np.float32)
        return pack_bin(self._hdr("scan", n=int(len(xy)), ts=float(scan.t)), xy.tobytes())

    def _grid(self, g):
        L = g.L.astype(np.float16)
        parts = [L.tobytes()] + [np.packbits(m.astype(bool).ravel()).tobytes() for m in (g.prior, g.blind, g.terrain)]
        return pack_bin(self._hdr("grid", nx=g.nx, ny=g.ny, res=g.res, ox=g.ox, oy=g.oy, rev=g.rev, extra=float(g.extra), scans=int(g.scans),
                                  prior_version=g.prior_version), zlib.compress(b"".join(parts), 1))

    def _camera(self, img, img_t=None):
        tc = self.tc
        h0, w0 = img.shape[:2]
        im = img
        mw = int(tc["camera_max_w"])
        if w0 > mw:
            im = cv2.resize(img, (mw, int(round(h0 * mw / w0))), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, int(tc["jpeg_q"])])
        if not ok:
            return None
        return pack_bin(self._hdr("camera", w=w0, h=h0, enc="jpeg", ts=float(self.app.core.t_prev or 0.0),
                                       img_t=None if img_t is None else round(float(img_t), 4)), buf.tobytes())

    def _depth(self, d):
        s = max(int(self.tc["depth_stride"]), 1)
        a = np.nan_to_num(np.asarray(d.depth, np.float32)[::s, ::s], nan=0.0)
        mm = np.clip(a * 1000.0, 0, 65535).astype(np.uint16)
        return pack_bin(self._hdr("depth", w=mm.shape[1], h=mm.shape[0], scale=0.001, ts=None if getattr(d, "t", None) is None else round(float(d.t), 4)), zlib.compress(mm.tobytes(), 1))

    # ------------------------------------------------------------------ map layers (opt-in channels, v9 VIZ)
    def _wanted(self, ch):
        """True while at least one connected, authenticated client subscribed to `ch`."""
        return any(ch in c.subs and c.authed for c in list(self.clients))

    def _layers(self, now):
        """path / obstacles / stvl / terrain: each is built only when someone subscribed, at most at telemetry.<ch>_hz, and only when its source
        changed (key). A source that does not exist (stvl.enabled false, terrain.enabled false) has key None: nothing is built or sent."""
        for ch, key_fn, build in (("path", self._path_key, self._path), ("obstacles", self._obstacles_key, self._obstacles),
                                  ("stvl", self._stvl_key, self._stvl), ("terrain", self._terrain_key, self._terrain)):
            if not self._wanted(ch) or not self._due(ch, now, self.tc[ch + "_hz"]):
                continue
            key = key_fn()
            prev = self._last.get(ch, (0, None))[1]
            self._last[ch] = (now, key)
            if key is not None and key != prev:
                self._safe(ch, build)

    def _path_key(self):
        nav = self.app.core.nav
        path = getattr(getattr(nav, "follower", None), "path", None) or []
        ends = tuple(round(float(v), 2) for p in (path[:1] + path[-1:]) for v in p[:2])
        return (len(path), ends, nav.target)

    def _path(self):
        """The planned path (world x, y list) and the target id: what the navigator's follower is following right now."""
        nav = self.app.core.nav
        path = [[float(p[0]), float(p[1])] for p in (getattr(getattr(nav, "follower", None), "path", None) or [])]
        return pack_json(self._hdr("path", path=path, target=nav.target))

    def _obstacles_key(self):
        return tuple((o["kind"], round(float(o["x"]), 2), round(float(o["y"]), 2), round(float(o["r"]), 2)) for o in self.app.core.obstacles.confirmed())

    def _obstacles(self):
        """The confirmed obstacle landmarks (rocks, craters, people) in the world frame: kind, x, y, radius, source, hits."""
        obs = [dict(kind=o["kind"], x=o["x"], y=o["y"], r=o["r"], src=o["src"], hits=o["hits"], label=o.get("label", ""), dyn=bool(o.get("dyn")))
               for o in self.app.core.obstacles.confirmed()]
        return pack_json(self._hdr("obstacles", obstacles=obs))

    def _stvl_key(self):
        s = self.app.core.stvl
        return None if s is None else s.rev

    def _stvl(self):
        """Voxel centres + age (t_now - last mark, s) of the spatio-temporal voxel layer. Payload = zlib( float32 [x, y, z, age] x n ), at most
        telemetry.stvl_max_points voxels (every k-th over the cap; the header says how many there really are)."""
        s = self.app.core.stvl
        t_now = self._t()
        snap = s.snapshot(t_now, int(self.tc["stvl_max_points"]))
        if snap is None:                                                # the control thread swapped the arrays while we read them
            return None
        body = np.concatenate([snap["xyz"], snap["age"][:, None]], 1).astype(np.float32).tobytes()
        return pack_bin(self._hdr("stvl", n=int(len(snap["age"])), total=int(snap["total"]), res=float(s.res), decay_s=float(s.c["decay_s"]),
                                  rev=int(s.rev), t_now=t_now), zlib.compress(body, 1))

    def _terrain_key(self):
        tr = self.app.core.terrain
        return None if tr is None else tr.emap.rev

    def _terrain(self):
        """The elevation map: header {nx, ny, res, ox, oy, rev, z0}, payload = zlib( float16 height (m, NaN = never measured) per cell, row = y |
        packed bits of the lethal (not traversable) cells, empty when the traversability step has not run )."""
        tr = self.app.core.terrain
        e = tr.emap
        rev = e.rev
        h = np.where(e.seen, e.h, np.nan).astype(np.float16)
        lethal = tr.lethal_world
        bits = np.packbits(np.asarray(lethal, bool).ravel()).tobytes() if lethal is not None and lethal.shape == h.shape else b""
        return pack_bin(self._hdr("terrain", nx=int(e.nx), ny=int(e.ny), res=float(e.res), ox=float(e.ox), oy=float(e.oy), rev=int(rev),
                                  z0=float(e.z0) if e.z0 is not None else 0.0, lethal=bool(bits)), zlib.compress(h.tobytes() + bits, 1))

    # ------------------------------------------------------------------ numbers
    def stats(self):
        """Per channel: messages, bytes, dropped (summed over clients) and the mean streamer-thread cost per message (ms)."""
        cl = list(self.clients)
        out = {}
        for ch in ALL_CHANNELS:
            e = self.encode_ms.get(ch)
            out[ch] = dict(msgs=sum(c.sent_msgs[ch] for c in cl), bytes=sum(c.sent_bytes[ch] for c in cl),
                           dropped=sum(c.dropped[ch] for c in cl), encode_ms=round(e[1] / e[0], 3) if e else None)
        return dict(clients=len(cl), errors=self.errors, last_error=self.last_error, hints=dict(self.hints), channels=out)
