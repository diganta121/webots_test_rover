"""VLM hint server (laptop side). The rover / Jetson streams camera frames here over the LAN and gets small JSON hints back; the model
(Ollama qwen2.5vl by default, or any backend of autonomy/ai/backends.py) runs on this machine's GPU.

    python tools/vlm_server.py                       # 127.0.0.1:8771 (laptop only); --host 0.0.0.0 only when the owner decides (no authentication!)

Endpoints (JSON, stdlib http.server):
    GET  /health   -> {ok, model, backend, warm, available, error, inflight, calls, fails, busy_rejects, ms_p50, ms_p95, uptime_s}
    POST /hint     body {image_b64 (JPEG), task: marker|hazard|narrate, prompt?, context?: {...}, hfov_deg?, want_json?}
                   or a raw JPEG body (Content-Type image/jpeg) with ?task=marker&hfov_deg=60
                   -> {ok, task, model, ms, queue_ms, text, data, hint: {...}, error}
                      hint (marker): {seen, conf, xfrac, bearing_deg (+ = left), box}      (hazard): {free, near, obstacle}   (narrate): {text}
Rules: one request in flight per client address (a second one gets 429 at once, so a slow model can never pile up a queue from one rover),
one model call at a time overall (the GPU; a request that waits longer than `queue_timeout_s` gets 503), the body is size-capped,
and the model is warmed up in the background at start (the first real question otherwise pays the model load). Never raises into the
socket: every failure is an {ok: false, error} answer.
"""
import base64
import json
import math
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

from .. import auth
from .backends import make_backend
from .prompts import HAZARD_PROMPT, MARKER_HYBRID_PROMPT, NARRATE_PROMPT, parse_hazard, parse_marker

TASK_PROMPTS = dict(marker=MARKER_HYBRID_PROMPT, hazard=HAZARD_PROMPT, narrate=NARRATE_PROMPT)

SERVER_DEFAULTS = dict(
    host="127.0.0.1", port=8771, token_env=auth.DEFAULT_TOKEN_ENV, backend="ollama:qwen2.5vl:3b", warmup=True, max_body_mb=4.0,
    queue_timeout_s=10.0, context_in_prompt=False, hfov_deg=60.0, model_timeout_s=120.0, warmup_tries=3,
)


def server_config(cfg_ai):
    """ai.server of robot.yaml over the defaults above (cfg_ai = the `ai` section, or None)."""
    c = dict(SERVER_DEFAULTS)
    c.update(dict((cfg_ai or {}).get("server") or {}))
    return c


def decode_jpeg(data):
    import cv2
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError("image is not a decodable JPEG/PNG")
    return img


class HintService:
    """The server's brain, separate from HTTP so tests (and tools/ai_lan_eval.py) can call it directly."""

    def __init__(self, backend, cfg_ai=None, server_cfg=None):
        self.be = backend
        self.c = dict(server_cfg or server_config(cfg_ai))
        self.cfg_ai = cfg_ai or {}
        self.gpu = threading.Semaphore(1)                  # one model call at a time
        self.lock = threading.Lock()
        self.clients = set()                               # addresses with a request in flight
        self.calls = self.fails = self.busy_rejects = 0
        self.ms = deque(maxlen=200)
        self.t0 = time.monotonic()
        self.warm, self.warm_error = False, ""
        self.token = auth.get_token(dict(token_env=self.c.get("token_env")))     # "" = no authentication

    # ---------------------------------------------------------------- warm-up
    def warmup(self):
        """One tiny question so the model is loaded before the first real frame. Runs on a thread at start (see serve())."""
        try:
            ok, why = self.be.available()
            if not ok:
                self.warm_error = why
                return
            img = np.full((64, 64, 3), 127, np.uint8)
            for _ in range(int(self.c.get("warmup_tries", 3))):     # the first call loads the weights: it may time out once
                with self.gpu:
                    ans = self.be.ask(img, "Reply with the single word ok.", want_json=False)
                self.warm, self.warm_error = (not ans.error), ans.error
                if self.warm:
                    break
        except Exception as e:                             # never kills the server
            self.warm_error = f"{type(e).__name__}: {e}"

    # ---------------------------------------------------------------- one hint
    def hint(self, req, client="local"):
        """req: dict (see module doc). Returns (http_status, response dict)."""
        t_in = time.perf_counter()
        with self.lock:
            if client in self.clients:
                self.busy_rejects += 1
                return 429, dict(ok=False, error="a request from this client is already in flight")
            self.clients.add(client)
        try:
            return self._hint(req, t_in)
        except Exception as e:
            self.fails += 1
            return 500, dict(ok=False, error=f"{type(e).__name__}: {str(e)[:160]}")
        finally:
            with self.lock:
                self.clients.discard(client)

    def _hint(self, req, t_in):
        task = str(req.get("task") or "marker")
        if task not in TASK_PROMPTS:
            return 400, dict(ok=False, error=f"unknown task {task!r} (marker | hazard | narrate)")
        try:
            if req.get("image_b64"):
                img = decode_jpeg(base64.b64decode(req["image_b64"]))
            elif req.get("image_raw") is not None:
                img = decode_jpeg(req["image_raw"])
            else:
                return 400, dict(ok=False, error="no image (image_b64 or a raw JPEG body)")
        except Exception as e:
            return 400, dict(ok=False, error=f"bad image: {e}")
        prompt = str(req.get("prompt") or TASK_PROMPTS[task])
        ctx = req.get("context")
        if ctx and self.c.get("context_in_prompt"):
            prompt += "\nContext from the rover (may help, may be wrong): " + json.dumps(ctx, separators=(",", ":"))[:400]
        want_json = bool(req.get("want_json", task != "narrate"))
        if not self.gpu.acquire(timeout=float(self.c["queue_timeout_s"])):
            self.fails += 1
            return 503, dict(ok=False, error="model busy (queue timeout)")
        t_run = time.perf_counter()
        try:
            ans = self.be.ask(img, prompt, want_json=want_json)
        finally:
            self.gpu.release()
        queue_ms = (t_run - t_in) * 1000.0
        ms = float(ans.ms or (time.perf_counter() - t_run) * 1000.0)
        self.calls += 1
        out = dict(ok=not ans.error, task=task, model=ans.model, ms=round(ms, 1), queue_ms=round(queue_ms, 1), text=ans.text[:600],
                   data=ans.data, error=ans.error, coords=self.be.coords() if hasattr(self.be, "coords") else "auto")
        if ans.error:
            self.fails += 1
            return 200, out
        self.ms.append(ms)
        hfov = float(req.get("hfov_deg") or self.c.get("hfov_deg", 60.0))
        if task == "marker":
            sw = self.be.sent_size(img)[0] if hasattr(self.be, "sent_size") else img.shape[1]
            p = parse_marker(ans, sw, img.shape[0], hfov, self.be.coords() if hasattr(self.be, "coords") else "auto")
            out["hint"] = dict(seen=bool(p["seen"]), conf=p["conf"], xfrac=p["xfrac"], bearing_deg=p["bearing_deg"], box=p["box"])
        elif task == "hazard":
            p = parse_hazard(ans)
            out["hint"] = dict(free=p["free"], near=bool(p["near"]), obstacle=str(p["obstacle"] or ""), xfrac=p["xfrac"])
        else:
            out["hint"] = dict(text=(ans.text or "").strip().replace("\n", " ")[:200])
        return 200, out

    # ---------------------------------------------------------------- health
    def health(self):
        ok, why = self.be.available()
        ms = sorted(self.ms)
        return dict(ok=bool(ok), backend=self.be.describe(), model=getattr(self.be, "model", ""), warm=self.warm, available=bool(ok),
                    error=why or self.warm_error, inflight=len(self.clients), calls=self.calls, fails=self.fails,
                    busy_rejects=self.busy_rejects, ms_p50=round(ms[len(ms) // 2]) if ms else None,
                    ms_p95=round(ms[min(len(ms) - 1, int(len(ms) * 0.95))]) if ms else None, uptime_s=round(time.monotonic() - self.t0, 1))


def make_handler(service):
    max_body = int(float(service.c["max_body_mb"]) * 1024 * 1024)
    token = service.token

    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *a):                    # quiet: the rover asks once a second
            pass

        def _send(self, code, obj):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except OSError:                                # the rover gave up (its timeout) before the answer was ready
                self.close_connection = True

        def _peer(self):
            return self.client_address[0]

        def _denied(self):
            """True (after a 401) when a token is set and this non-loopback client did not present it."""
            if auth.http_allowed(token, self._peer(), self.headers, self.path):
                return False
            self.send_response(401)
            self.send_header("WWW-Authenticate", "Bearer")
            body = json.dumps(dict(ok=False, error="unauthorized: send 'Authorization: Bearer <token>'")).encode()
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return True

        def do_GET(self):
            if self._denied():
                return
            if urlparse(self.path).path == "/health":
                try:
                    self._send(200, service.health())
                except Exception as e:
                    self._send(500, dict(ok=False, error=str(e)))
            else:
                self._send(404, dict(ok=False, error="GET /health or POST /hint"))

        def do_POST(self):
            if self._denied():
                self.close_connection = True                   # the unread body must not be taken for the next request
                return
            u = urlparse(self.path)
            if u.path != "/hint":
                self._send(404, dict(ok=False, error="GET /health or POST /hint"))
                return
            try:
                n = int(self.headers.get("Content-Length") or 0)
                if n <= 0 or n > max_body:
                    self.rfile.read(min(max(n, 0), max_body))
                    self._send(413 if n > max_body else 400, dict(ok=False, error=f"body of {n} bytes (limit {max_body})"))
                    return
                raw = self.rfile.read(n)
                if (self.headers.get("Content-Type") or "").startswith("image/"):
                    q = {k: v[0] for k, v in parse_qs(u.query).items()}
                    req = dict(q, image_raw=raw)
                    if "hfov_deg" in req:
                        req["hfov_deg"] = float(req["hfov_deg"])
                else:
                    req = json.loads(raw)
                    if not isinstance(req, dict):
                        raise ValueError("body must be a JSON object")
            except Exception as e:
                self._send(400, dict(ok=False, error=f"bad request: {e}"))
                return
            code, out = service.hint(req, client=self.client_address[0])
            self._send(code, out)

    return H


class VlmServer:
    def __init__(self, service, host=None, port=None):
        self.service = service
        auth.warn_if_open("vlm server", host or service.c["host"], service.token)
        self.httpd = ThreadingHTTPServer((host or service.c["host"], int(port if port is not None else service.c["port"])), make_handler(service))
        self.httpd.daemon_threads = True
        self.th = None

    @property
    def port(self):
        return self.httpd.server_address[1]

    def start(self, warmup=None):
        """Serve on a thread (tests, tools). The warm-up runs on its own thread too."""
        self.th = threading.Thread(target=self.httpd.serve_forever, daemon=True, name="vlm-server")
        self.th.start()
        if self.service.c["warmup"] if warmup is None else warmup:
            threading.Thread(target=self.service.warmup, daemon=True, name="vlm-warmup").start()
        return self

    def serve_forever(self):
        if self.service.c["warmup"]:
            threading.Thread(target=self.service.warmup, daemon=True, name="vlm-warmup").start()
        self.httpd.serve_forever()

    def stop(self):
        self.httpd.shutdown()
        self.httpd.server_close()
