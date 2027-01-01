"""Zero-dependency web dashboard (standard library + OpenCV). Open http://127.0.0.1:8765 (port in config dashboard.port)."""
import glob
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

from . import auth

WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")


def _default(o):
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)


def det_label(d):
    """Text on a YOLO box: the model's class name (a bare number is the single class of a one-class model: say what the map calls it)."""
    name = d.name if (d.name and not str(d.name).isdigit()) else d.kind
    if d.kind == "crater" and d.model and d.model != "rocks" and name == "crater":
        name = f"crater ({d.model})"
    return f"{name} {d.conf:.2f}"


BOX_COLORS = {"rock": (200, 170, 120), "crater": (40, 140, 255), "obstacle": (60, 60, 240), "unknown": (60, 60, 240), "label": (90, 200, 90)}


def _cached(app, key, hz, make):
    """`make()` at most `hz` times a second, shared by every browser tab / request (hz <= 0: always fresh). One lock per picture, so a slow
    map does not hold up the camera. The vision and control threads never call this: only an HTTP request (or an rpc) does."""
    if hz <= 0:
        return make()
    locks = app.__dict__.setdefault("_render_locks", {})
    lock = locks.setdefault(key, threading.Lock())
    with lock:
        cache = app.__dict__.setdefault("_render_cache", {})
        now = time.monotonic()
        c = cache.get(key)
        if c is not None and now - c[0] < 1.0 / hz:
            return c[1]
        v = make()
        cache[key] = (now, v)
        return v


def render_cache_hz(app):
    return float(app.cfg["dashboard"].get("render_cache_hz", 0.0))


# The pictures and the map data the rover draws only when somebody asks. With dashboard.render: off they answer 503 (a ground station draws them itself).
RENDERED = ("/frame.jpg", "/video", "/lidar.png", "/map.png", "/depth.jpg", "/rear.jpg", "/api/world")


def render_refused(app, path):
    """(code, body, content type) when this rover renders nothing (dashboard.render: off) and `path` is one of RENDERED, else None."""
    if path in RENDERED and str(app.cfg["dashboard"].get("render", "lazy")) == "off":
        return 503, dict(error="rendered on the ground station: dashboard.render is off on this rover (run python ground_station.py)", render="off"), "application/json"
    return None


def camera_jpeg(app):
    """The rendered + encoded camera view. Drawing and JPEG encoding happen at most `dashboard.overlay_hz` times a second and are shared by
    every browser tab: the dashboard can be slow, the vision and control threads never wait for it (they do not call this)."""
    hz = max(float(app.cfg["dashboard"].get("overlay_hz", 6.0)), 0.5)

    def make():
        ok, buf = cv2.imencode(".jpg", render_camera(app), [cv2.IMWRITE_JPEG_QUALITY, app.cfg["dashboard"]["jpeg_quality"]])
        return buf.tobytes()
    return _cached(app, "camera", hz, make)


def render_camera(app):
    core = app.core
    img = core.last_image
    frame_t = skew = None
    pick = getattr(core, "frame_for_overlay", None)            # the ground station: the frame the tags were found in (its ring of frames); the rover: the one image
    if pick is not None:
        r = pick()
        if r is not None:
            img, frame_t, skew = r
    tol = float((app.cfg.get("telemetry") or {}).get("overlay_tol_s", 0.25))
    if img is None:
        out = np.full((360, 480, 3), 30, np.uint8)
        cv2.putText(out, "no camera image", (110, 185), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (180, 180, 180), 2)
        return out
    k = 1.0
    if img.shape[1] > 520:                                     # shrink FIRST (720p): drawing and encoding are then cheap
        k = 520.0 / img.shape[1]
        img = cv2.resize(img, (520, int(round(img.shape[0] * k))), interpolation=cv2.INTER_AREA)
    if img.ndim == 2:
        out = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    elif img.shape[2] == 4:
        out = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    else:
        out = img.copy() if k == 1.0 else img
    h, w = out.shape[:2]
    cv2.line(out, (w // 2, 0), (w // 2, h), (90, 90, 90), 1)
    tgt = core.nav.target
    for t in core.status.get("tags", []):
        u, v = int(t["px"][0] * k), int(t["px"][1] * k)
        col = (0, 255, 0) if t["id"] == tgt else (0, 200, 255)
        cv2.circle(out, (u, v), 14, col, 2)
        ag = t.get("agree", 1)
        late = f" ({skew * 1000:+.0f}ms)" if skew is not None and abs(skew) > tol else ""       # this frame is not the one the tag was found in
        cv2.putText(out, f"ID{t['id']} {t['range']}m {t['bearing']:+.0f}deg" + (f" x{ag}" if ag > 1 else "") + late, (max(u - 40, 2), max(v - 22, 14)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
    if core.yolo is not None and core.t_prev is not None:
        for d in core.yolo.recent_dets(core.t_prev):                 # YOLO boxes of every model: rocks grey-blue, craters orange, obstacles red, labels green
            x1, y1, x2, y2 = (int(v * k) for v in d.box)
            col = BOX_COLORS.get(d.kind, (200, 200, 200))
            cv2.rectangle(out, (x1, y1), (x2, y2), col, 2)
            dt_img = getattr(d, "t_img", None)
            late = f" ({dt_img - frame_t:+.1f}s)" if frame_t is not None and dt_img is not None and abs(dt_img - frame_t) > tol else ""
            cv2.putText(out, det_label(d) + late, (x1, max(y1 - 4, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
    if getattr(app, "cam_overlay", False):
        from .overlay import draw_overlay
        draw_overlay(out, core.cam, app.cfg["camera"], core.status.get("tags", []), k, tgt)
    st = core.status
    cv2.putText(out, f"{st.get('mission', '')}  {st.get('nav', '')}", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    return out


def render_lidar(app, size=420, rng=None):
    core, cfg = app.core, app.cfg
    rng = rng or min(cfg["lidar"]["max_range_m"], 5.0)
    img = np.full((size, size, 3), 22, np.uint8)
    c = size // 2
    sc = (size / 2 - 10) / rng
    for r in range(1, int(rng) + 1):
        cv2.circle(img, (c, c), int(r * sc), (55, 55, 55), 1)
        cv2.putText(img, f"{r}m", (c + 3, c - int(r * sc) + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (110, 110, 110), 1)
    cv2.line(img, (c, 0), (c, size), (45, 45, 45), 1)
    cv2.line(img, (0, c), (size, c), (45, 45, 45), 1)

    def px(x, y):                      # robot x forward -> up, y left -> left
        return int(c - y * sc), int(c - x * sc)
    rb = cfg["robot"]
    hl, hw = rb["length_m"] / 2, rb["width_m"] / 2
    cv2.rectangle(img, px(hl, hw), px(-hl, -hw), (200, 160, 60), 2)
    cv2.arrowedLine(img, px(0, 0), px(hl + 0.25, 0), (200, 160, 60), 2, tipLength=0.3)
    scan = core.last_scan
    if scan is not None and len(scan.xy):
        pts = scan.xy
        for x, y in pts[:: max(1, len(pts) // 800)]:
            u, v = px(x, y)
            if 0 <= u < size and 0 <= v < size:
                img[v, u] = (60, 230, 90)
                if u + 1 < size:
                    img[v, u + 1] = (60, 230, 90)
    tr = core.nav.tr
    if tr.valid:
        cv2.drawMarker(img, px(*tr.S), (0, 140, 255), cv2.MARKER_CROSS, 16, 2)
        cv2.circle(img, px(*tr.tag), 6, (0, 255, 255), -1)
    cv2.putText(img, "robot view (forward = up)", (8, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (160, 160, 160), 1)
    return img


def _paint_field(img, g, px, size, core):
    """Blend the potential-field heat map of the occupancy grid into the map picture (same world -> pixel mapping)."""
    w, h = size
    fi = g.field().image(None)
    u0, v1 = px(g.ox, g.oy)
    u1, v0 = px(g.ox + g.nx * g.res, g.oy + g.ny * g.res)
    if u1 - u0 < 4 or v1 - v0 < 4:
        return
    big = cv2.resize(cv2.flip(fi, 0), (u1 - u0, v1 - v0), interpolation=cv2.INTER_NEAREST)
    xa, ya, xb, yb = max(u0, 0), max(v0, 0), min(u1, w), min(v1, h)
    if xb <= xa or yb <= ya:
        return
    sub = big[ya - v0:yb - v0, xa - u0:xb - u0]
    img[ya:yb, xa:xb] = cv2.addWeighted(img[ya:yb, xa:xb], 0.25, sub, 0.75, 0)


def render_map(app, w=560, h=360):
    core, cfg = app.core, app.cfg
    img = np.full((h, w, 3), 22, np.uint8)
    mk = cfg["markers"]
    xs = [m["x"] for m in mk.values()] + [cfg["start_pose"]["x"]]
    ys = [m["y"] for m in mk.values()] + [cfg["start_pose"]["y"]]
    if cfg["profile"] == "webots" or True:
        a = cfg["sim"]["arena"]
        xs += [a["cx"] - a["w"] / 2, a["cx"] + a["w"] / 2]
        ys += [a["cy"] - a["h"] / 2, a["cy"] + a["h"] / 2]
    x0, x1, y0, y1 = min(xs) - 0.5, max(xs) + 0.5, min(ys) - 0.5, max(ys) + 0.5
    sc = min((w - 20) / (x1 - x0), (h - 20) / (y1 - y0))

    def px(x, y):
        return int(10 + (x - x0) * sc), int(h - 10 - (y - y0) * sc)
    g = core.grid
    if g is not None and g.scans and g.map_mode == "potential":
        _paint_field(img, g, px, (w, h), core)
    elif g is not None and g.scans:
        occ = (g.L > g.thresh).astype(np.uint8)
        ys_, xs_ = np.nonzero(occ)
        for iy, ix in zip(ys_[::2], xs_[::2]):
            wx, wy = g.cell_to_world(ix, iy)
            cv2.circle(img, px(wx, wy), 1, (80, 80, 200), -1)
    if cfg["profile"] == "webots":
        a = cfg["sim"]["arena"]
        cv2.rectangle(img, px(a["cx"] - a["w"] / 2, a["cy"] - a["h"] / 2), px(a["cx"] + a["w"] / 2, a["cy"] + a["h"] / 2), (70, 70, 70), 1)
    tgt = core.nav.target
    for mid, m in mk.items():
        n = (math.cos(m["normal_yaw"]), math.sin(m["normal_yaw"]))
        t = (-n[1], n[0])
        col = (0, 255, 0) if mid == tgt else (0, 190, 255)
        cv2.line(img, px(m["x"] - t[0] * 0.2, m["y"] - t[1] * 0.2), px(m["x"] + t[0] * 0.2, m["y"] + t[1] * 0.2), col, 3)
        cv2.arrowedLine(img, px(m["x"], m["y"]), px(m["x"] + n[0] * 0.6, m["y"] + n[1] * 0.6), col, 1, tipLength=0.3)
        cv2.putText(img, str(mid), px(m["x"] + 0.1, m["y"] + 0.1), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
    for i in range(1, len(core.trail)):
        cv2.line(img, px(*core.trail[i - 1]), px(*core.trail[i]), (120, 90, 40), 1)
    path = list(getattr(getattr(core.nav, "follower", None), "path", None) or [])
    for a_, b_ in zip(path[:-1], path[1:]):                      # the planned path (A* over the potential field)
        cv2.line(img, px(*a_), px(*b_), (60, 220, 255), 2)
    e = core.ekf
    if e.initialised:
        p = px(e.x[0], e.x[1])
        cv2.circle(img, p, 6, (255, 200, 80), 2)
        cv2.arrowedLine(img, p, px(e.x[0] + 0.5 * math.cos(e.x[2]), e.x[1] + 0.5 * math.sin(e.x[2])), (255, 200, 80), 2, tipLength=0.35)
        cv2.circle(img, p, max(3, int(e.pos_std * sc)), (120, 100, 50), 1)
    tr = core.status.get("truth")
    if tr:
        p = px(tr[0], tr[1])
        cv2.drawMarker(img, p, (255, 255, 255), cv2.MARKER_TILTED_CROSS, 10, 1)
    cv2.putText(img, "potential field (blue low .. red high, white = forbidden); cyan = estimated pose, white x = truth" if (g is not None and g.map_mode == "potential")
                else "world map (cyan = estimated pose, white x = simulator truth)", (8, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (160, 160, 160), 1)
    return img


_RUN_CACHE = {}


def _run_path(app, name):
    """A log file of app.log_dir by its bare name (no folders: nothing outside the log folder can be read)."""
    name = os.path.basename(name or "")
    if not name.endswith(".jsonl"):
        return None
    p = os.path.join(app.log_dir, name)
    return p if os.path.isfile(p) else None


def _load_run(p):
    from .runlog import Run
    key = (p, os.path.getmtime(p), os.path.getsize(p))
    r = _RUN_CACHE.get(p)
    if r is None or r[0] != key:
        r = (key, Run(p))
        _RUN_CACHE.clear()                       # one run at a time: logs can be large
        _RUN_CACHE[p] = r
    return r[1]


def _png_bytes(img):
    ok, buf = cv2.imencode(".png", img)
    return buf.tobytes()


DOWNLOADS = {"/api/series.csv": "signals.csv", "/api/log/download": "events.jsonl"}       # served as file downloads


def api_get(app, path, query=""):
    """Every GET endpoint except the page files and the /video stream, as (code, body, content type); body = dict / list (JSON), str or
    bytes. Shared by the HTTP dashboard (Handler) and the telemetry stream (autonomy/telemetry.py 'rpc'), so a ground station gets the
    very same answers. None = unknown path."""
    q = parse_qs(query or "")
    if path == "/api/world":
        with app.lock:
            return 200, app.world_json(), "application/json"
    if path == "/api/runs":
        from .runlog import list_runs
        return 200, dict(runs=list_runs(app.log_dir), current=os.path.basename(app.logger.path)), "application/json"
    if path in ("/api/run", "/api/run.png"):
        p = _run_path(app, q.get("name", [""])[0])
        if p is None:
            return 404, dict(error="no such log"), "application/json"
        if path == "/api/run":
            return 200, _load_run(p).to_json(), "application/json"
        import tempfile
        from tools.plot_run import draw                       # matplotlib (optional: pip install matplotlib)
        fd, out = tempfile.mkstemp(suffix=".png")
        os.close(fd)
        try:
            draw(_load_run(p), out)
            with open(out, "rb") as f:
                return 200, f.read(), "image/png"
        finally:
            os.remove(out)
    if path == "/api/series/names":
        return 200, app.series.names(), "application/json"
    if path == "/api/series":
        names = [n for n in q.get("names", [""])[0].split(",") if n]
        since = float(q["since"][0]) if "since" in q else None
        return 200, app.series.get(names, since, int(q.get("max", ["800"])[0])), "application/json"
    if path == "/api/series.csv":
        return 200, app.series.to_csv(), "text/csv"
    if path == "/api/log":
        cats = [c for c in q.get("cat", [""])[0].split(",") if c]
        lg = app.logger
        ev = lg.query(int(q.get("since", ["0"])[0]), q.get("level", ["INFO"])[0], cats or None, q.get("q", [""])[0], int(q.get("limit", ["800"])[0]))
        return 200, dict(events=ev, cats=lg.categories(), counts=dict(lg.counts), last=lg.next_id - 1), "application/json"
    if path == "/api/log/download":
        return 200, "\n".join(json.dumps(e, default=_default) for e in list(app.logger.events)), "application/x-ndjson"
    if path == "/api/ports":
        io = app.io
        out = dict(serial=io.list_ports() if hasattr(io, "list_ports") else [], hardware=hasattr(io, "connect_motor"))
        if getattr(app, "dashboard_refuses", None):               # real rover under ROS: the hardware host owns the ports
            from .ros_profile import USE_MAIN_REAL
            out["note"] = f"Ports, camera setup and calibration are {USE_MAIN_REAL}."
        if q.get("cams") and hasattr(io, "probe_cameras"):
            out["cameras"] = io.probe_cameras()
        out["video"] = sorted(glob.glob("/dev/v4l/by-id/*-video-index0"))      # stable names for the rear camera (Linux; empty elsewhere)
        return 200, out, "application/json"
    if path == "/rear.jpg":                                      # the webcam that looks backwards (under ROS: the small picture of aux rear_jpg, RosIO.rear_image)
        def rear_jpg():
            img = getattr(app.io, "rear_image", None)
            if img is None:
                img = getattr(getattr(app.io, "rear", None), "image", None)
            if img is None:
                img = np.full((120, 160, 3), 30, np.uint8)
                cv2.putText(img, "no rear picture", (18, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (160, 160, 160), 1)
            img = cv2.resize(img[:, :, :3], (480, int(480 * img.shape[0] / img.shape[1])))
            return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()
        return 200, _cached(app, "rear", render_cache_hz(app), rear_jpg), "image/jpeg"
    if path == "/depth.jpg":
        def depth_jpg():
            from .depth import colorize
            d = app.core.last_depth
            img = colorize(d.depth, app.cfg["depth"]["max_range_m"]) if d is not None else np.full((120, 160, 3), 30, np.uint8)
            if d is None:
                cv2.putText(img, "no depth", (40, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (160, 160, 160), 1)
            img = cv2.resize(img, (480, int(480 * img.shape[0] / img.shape[1])), interpolation=cv2.INTER_NEAREST)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
            return buf.tobytes()
        return 200, _cached(app, "depth", render_cache_hz(app), depth_jpg), "image/jpeg"
    if path in ("/api/mesh.ply", "/api/mesh/status"):            # v8 MAP: 3D mesh export (autonomy/terrain/mesh_service.py)
        kind = q.get("kind", ["map"])[0]
        svc = getattr(app, "_mesh_service", None)
        if svc is None:
            from .terrain.mesh_service import MeshService
            svc = app._mesh_service = MeshService(lambda: app.core, lock=app.lock)
        r = svc.get(kind, wait_s=float(q.get("wait", ["8"])[0]))
        if path == "/api/mesh/status":
            return 200, dict(state=r["state"], info=r["info"], kinds=list(svc.KINDS)), "application/json"
        if r["state"] == "ready":
            return 200, r["data"], "application/octet-stream"
        return (404 if r["state"] == "unavailable" else 503), dict(state=r["state"], info=r["info"]), "application/json"
    if path == "/api/arm":                                        # v8 ARM: arm config / state (Arm tab)
        with app.lock:
            return 200, app.arm_state(), "application/json"
    if path == "/api/selftest_report":                         # v8 CAL: calibration report (what was measured when, CALIBRATE placeholders)
        return 200, app.selftest.report(), "application/json"
    if path == "/api/telemetry":
        return 200, (app.telemetry.stats() if getattr(app, "telemetry", None) else dict(clients=0, enabled=False)), "application/json"
    if path == "/api/state":
        return 200, app.snapshot(), "application/json"
    if path == "/api/traffic":
        with app.lock:
            return 200, app.traffic(int(q.get("since_motor", ["0"])[0]), int(q.get("since_sensor", ["0"])[0])), "application/json"
    if path == "/api/traffic.txt":
        which = q.get("which", ["motor"])[0]
        tap = None
        if hasattr(app.io, "motor") or hasattr(app.io, "sensor_link"):
            link = (app.io.motor.link if (which == "motor" and app.io.motor is not None) else
                    app.io.sensor_link if (which == "sensor" and app.io.sensor_link is not None) else None)
            tap = link.tap if link is not None else None
        else:
            tap = app.sim_tap
        return 200, tap.text_dump() if tap is not None else "", "text/plain; charset=utf-8"
    if path == "/api/fsm":
        return 200, app.fsm_state(since=int(q.get("since", ["0"])[0]), epoch=int(q.get("epoch", ["0"])[0])), "application/json"
    if path == "/api/filters":
        return 200, app.filters_state(), "application/json"
    if path == "/api/ai":                                          # AI panel: settings, counters, history (autonomy/ai, ai_state)
        return 200, app.ai_state(), "application/json"
    if path == "/api/ai/image":                                    # one question's thumbnail (?id=N)
        try:
            img = app.ai_image(q.get("id", ["0"])[0])
        except ValueError:
            img = None
        if img is None:
            return 404, dict(error="no thumbnail for that question"), "application/json"
        return 200, img, "image/jpeg"
    if path == "/lidar.png":
        return 200, _cached(app, "lidar", render_cache_hz(app), lambda: _png_bytes(render_lidar(app))), "image/png"
    if path == "/map.png":
        return 200, _cached(app, "map", render_cache_hz(app), lambda: _png_bytes(render_map(app))), "image/png"
    if path == "/frame_raw.png":                       # the last camera image as the vision worker got it (full size, no drawing): calibration checks
        img = app.core.last_image
        if img is None:
            return 404, {"error": "no image"}, "application/json"
        return 200, _png_bytes(img), "image/png"
    if path == "/frame.jpg":
        return 200, camera_jpeg(app), "image/jpeg"
    return None


def api_post(app, path, body):
    """Every POST endpoint: returns (code, answer dict). Shared by the HTTP dashboard and the telemetry stream (same validation, same
    e-stop semantics: an e-stop also cancels raw PWM, the self-test, the tuner and the pattern test)."""
    refuses = getattr(app, "dashboard_refuses", None)          # set by the ROS brain node on the real rover (autonomy/ros_profile.py)
    why = refuses(path, body) if refuses else None
    if why:
        app.core._event(why, "WARN", "core")
        return 200, {"ok": False, "error": why, "msg": why}
    if path == "/api/cmd":
        ok = app.command(body["name"], body.get("arg"))
        if body["name"] == "estop":
            app.raw_pwm = None
            app.selftest.cancel()
            app.tuner.cancel()
            app.pattern.cancel()
        if body["name"] == "arena_reset":                      # returns what was cleared (the Arena card shows it)
            return 200, {"ok": bool(ok.get("ok")), "result": ok}
        return 200, {"ok": ok}
    if path == "/api/filters":
        return 200, app.filters_action(body)
    if path == "/api/ai":
        return 200, app.ai_action(body)
    if path == "/api/arm":
        return 200, app.arm_action(body)
    if path == "/api/param":
        v = app.set_param(body["path"], body["value"], persist=body.get("persist", True))
        return 200, {"ok": True, "value": v}
    if path == "/api/pattern":
        p, a = app.pattern, body.get("action")
        if a == "start":
            r = p.start(body.get("name", "square"), float(body.get("size", 1.0)), float(body.get("speed", 0.12)),
                        float(body.get("turn", 0.5)), int(body.get("repeats", 1)))
        elif a == "cancel":
            p.cancel()
            r = True
        elif a == "measured":
            r = p.set_measured(float(body["dx"]), float(body["dy"]), float(body.get("dyaw", 0))) is not None
        else:
            r = False
        return 200, {"ok": r}
    if path == "/api/tune":
        t, a = app.tuner, body.get("action")
        if a == "run":
            r = t.run(body.get("ids", []))
        elif a == "cancel":
            t.cancel()
            r = True
        elif a == "answer":
            t.answer(body.get("value"))
            r = True
        elif a == "apply":
            r = t.apply()
        elif a == "save":
            r = t.save()
        elif a == "setting":
            r = t.set_setting(body["exp"], body["key"], body["value"])
        else:
            r = False
        return 200, {"ok": r}
    if path == "/api/fsm":
        return 200, app.fsm_action(body)
    if path == "/api/selftest_report":
        return 200, app.selftest.report()
    if path == "/api/selftest":
        st, a = app.selftest, body.get("action")
        if a == "run":
            r = st.run(body.get("step", "all"), resume=bool(body.get("resume", False)), turn=bool(body.get("turn", True)))
        elif a == "skip":
            r = st.skip(body["step"]) or True
        elif a == "disable":
            r = st.disable(body["step"]) or True
        elif a == "answer":
            st.answer(body.get("value"))
            r = True
        elif a == "cancel":
            st.cancel()
            r = True
        elif a == "save":
            r = st.save()
        elif a == "discard":                                   # v8 CAL: undo a proposed / applied fix
            r = st.discard(body.get("value"))
        elif a == "quick":                                     # v8 CAL: read-only quick check
            r = st.run_quick()
        elif a == "still":                                     # all standing-still measurements at once, in front of a tag it looks for itself
            r = st.run_still(turn=bool(body.get("turn", True)))
        elif a == "full":                                      # v10 GUI: full self-test without hands (allow_small: pivots of 20-35 deg)
            r = st.run_full(allow_small=bool(body.get("allow_small", False)))
        elif a == "apply_proposals":                           # v10 GUI: the one confirmed button of the full self-test
            r = st.apply_proposals()
            return 200, {"ok": bool(r.get("ok")), "result": r}
        else:
            r = False
        if not r and a in ("run", "quick", "still", "full"):
            return 200, {"ok": False, "msg": st.last_refusal or "not started"}
        return 200, {"ok": r}
    return 404, {"error": "not found"}


# Pages and scripts carry no rover data (they are the open-source UI): served without a token so the browser can load them, then the
# page's own script (auth.js) adds the token to every data request. Everything else needs the token (see autonomy/auth.py).
PUBLIC_PATHS = ("/", "/index.html", "/app.js", "/runs.js", "/arm.js", "/ai.js", "/auth.js", "/mesh", "/mesh.html", "/mesh.js")


class Handler(BaseHTTPRequestHandler):
    app = None
    token = ""                      # shared token (security.token_env); "" = no authentication
    protocol_version = "HTTP/1.1"

    def _peer(self):
        return self.client_address[0]

    def _blocked(self, path):
        """True (after answering 401) when this request lacks the token. Loopback clients and PUBLIC_PATHS always pass."""
        if path in PUBLIC_PATHS or auth.http_allowed(self.token, self._peer(), self.headers, self.path):
            return False
        self._send(401, {"error": "unauthorized: send 'Authorization: Bearer <token>' or ?token=<token>"}, headers={"WWW-Authenticate": "Bearer"})
        return True

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json", headers=None):
        if isinstance(body, (dict, list)):
            body = json.dumps(body, default=_default).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (headers or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        app = self.app
        u = urlparse(self.path)
        path = u.path
        try:
            if self._blocked(path):
                return
            refused = render_refused(app, path)
            if refused is not None:
                return self._send(*refused)
            if path in ("/", "/index.html"):
                with open(os.path.join(WEB, "index.html"), "rb") as f:
                    self._send(200, f.read(), "text/html; charset=utf-8")
            elif path in ("/app.js", "/runs.js", "/arm.js", "/ai.js", "/auth.js"):
                with open(os.path.join(WEB, path[1:]), "rb") as f:
                    self._send(200, f.read(), "application/javascript; charset=utf-8")
            elif path in ("/mesh", "/mesh.html", "/mesh.js"):                    # v8: hand-written WebGL mesh viewer
                name = "mesh.js" if path == "/mesh.js" else "mesh.html"
                with open(os.path.join(WEB, name), "rb") as f:
                    self._send(200, f.read(), "application/javascript; charset=utf-8" if name.endswith(".js") else "text/html; charset=utf-8")
            elif path == "/video":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                period = 1.0 / max(app.cfg["dashboard"]["video_fps"], 1)
                while True:
                    buf = camera_jpeg(app)
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(buf)).encode() + b"\r\n\r\n" + buf + b"\r\n")
                    time.sleep(period)
            else:
                r = api_get(app, path, u.query)
                if r is None:
                    self._send(404, {"error": "not found"})
                else:
                    hd = {"Content-Disposition": f"attachment; filename={DOWNLOADS[path]}"} if path in DOWNLOADS else None
                    self._send(r[0], r[1], r[2], hd)
        except _GONE:
            pass
        except Exception as e:
            try:
                self._send(500, {"error": repr(e)})
            except Exception:
                pass

    def do_POST(self):
        try:
            if self._blocked(urlparse(self.path).path):
                return
            n = int(self.headers.get("Content-Length", 0))
            body = json.loads(self.rfile.read(n) or b"{}")
            code, ans = api_post(self.app, self.path, body)
            self._send(code, ans)
        except Exception as e:
            self._send(500, {"error": repr(e)})


_GONE = (ConnectionAbortedError, ConnectionResetError, BrokenPipeError)


class _Server(ThreadingHTTPServer):
    """A browser that closes a connection mid-request (page reload, a closed camera stream; Windows: WinError 10053) is normal, not
    an error: the stock server printed a full traceback into the console for each one."""

    def handle_error(self, request, client_address):
        import sys
        if isinstance(sys.exc_info()[1], _GONE):
            return
        super().handle_error(request, client_address)


class Dashboard:
    def __init__(self, app, host, port, token=None):
        self.app, self.host, self.port = app, host, port
        self.token = auth.get_token(app.cfg.get("security")) if token is None else token
        Handler.app = app
        self.handler = type("DashHandler", (Handler,), dict(app=app, token=self.token))
        self.httpd = None

    def start(self):
        auth.warn_if_open("dashboard", self.host, self.token)
        self.httpd = _Server((self.host, self.port), self.handler)
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True, name="dashboard").start()

    def stop(self):
        if self.httpd:
            self.httpd.shutdown()
