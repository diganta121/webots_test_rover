"""The ground station's web server: the SAME pages and the SAME /api/* as the rover's own dashboard (autonomy/web, dashboard.api_get),
answered from the mirror. Pictures are drawn here from the streamed data; everything else is forwarded to the rover."""
import json
import os
import threading
import time
from urllib.parse import urlparse

from autonomy import auth
from autonomy import dashboard as D

LOCAL = ("/api/state", "/map.png", "/lidar.png", "/frame.jpg", "/frame_raw.png", "/depth.jpg", "/api/series/names", "/api/series", "/api/series.csv")      # answered from the mirror (api_get)


def _pct(vals):
    v = sorted(vals)
    return dict(p50=round(v[len(v) // 2], 2), p95=round(v[int(len(v) * 0.95)], 2), n=len(v)) if v else None


class Handler(D.Handler):
    mirror = None
    sse_hz = 10.0

    def _need_rover(self):
        if self.mirror.cfg is None:
            self._send(503, {"error": "waiting for the rover (no hello yet)", "rover": f"{self.mirror.host}:{self.mirror.port}"})
            return True
        return False

    def do_GET(self):
        m = self.mirror
        u = urlparse(self.path)
        path = u.path
        try:
            if self._blocked(path):
                return
            if path in D.PUBLIC_PATHS:
                return D.Handler.do_GET(self)
            if path == "/api/stream":
                return self._sse()
            if path == "/api/gs":
                return self._send(200, dict(m.stats(), latency_ms=_pct(m.lat_ms)))
            if path == "/api/state":
                return self._send(200, m.state_json())
            if self._need_rover():
                return
            if path == "/video":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                period = 1.0 / max(m.cfg["dashboard"]["video_fps"], 1)
                while True:
                    buf = D.camera_jpeg(m.app)
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(buf)).encode() + b"\r\n\r\n" + buf + b"\r\n")
                    time.sleep(period)
            if path in LOCAL or (path == "/api/world" and m.wm is not None):
                r = D.api_get(m.app, path, u.query)
            else:
                code, body, ctype = m.rpc("GET", path, u.query)
                r = (code, body, ctype)
            hd = {"Content-Disposition": f"attachment; filename={D.DOWNLOADS[path]}"} if path in D.DOWNLOADS else None
            self._send(r[0], r[1], r[2], hd)
        except D._GONE:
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
            if body.get("name") == "estop" and self.path == "/api/cmd":      # the fast path, own frame: never behind another request
                try:
                    self.mirror.send(dict(cmd="estop"))
                    return self._send(200, {"ok": True})
                except ConnectionError:
                    pass                                                       # not connected: let the rpc path answer 503
            code, data, ctype = self.mirror.rpc("POST", self.path, "", body)
            self._send(code, data, ctype)
        except Exception as e:
            self._send(500, {"error": repr(e)})

    def _sse(self):
        """Server-Sent Events: the state is pushed when it changes (at most sse_hz), a comment every 5 s keeps the connection alive."""
        m = self.mirror
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        seq, last, beat = -1, 0.0, time.monotonic()
        period = 1.0 / self.sse_hz
        while True:
            new = m.wait_update(seq, 1.0)
            now = time.monotonic()
            if new != seq and now - last >= period:
                seq, last, beat = new, now, now
                self.wfile.write(b"data: " + m.state_json() + b"\n\n")
            elif now - beat > 5.0:
                beat = now
                self.wfile.write(b": keep-alive\n\n")
            elif new != seq:
                time.sleep(period - (now - last))
            self.wfile.flush()


class Web:
    def __init__(self, mirror, host, port, sse_hz=10.0, token=None):
        self.token = auth.get_token(None) if token is None else token      # the same environment variable the rover reads
        self.handler = type("GSHandler", (Handler,), dict(mirror=mirror, app=mirror.app, sse_hz=sse_hz, token=self.token))
        self.host, self.port = host, port
        self.httpd = None

    def start(self):
        auth.warn_if_open("ground station", self.host, self.token)
        self.httpd = D._Server((self.host, self.port), self.handler)
        self.httpd.daemon_threads = True
        self.port = self.httpd.server_address[1]
        threading.Thread(target=self.httpd.serve_forever, daemon=True, name="gs-web").start()
        return self

    def stop(self):
        if self.httpd:
            self.httpd.shutdown()
