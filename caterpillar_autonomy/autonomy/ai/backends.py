"""Vision-language model backends. One API: `ask(image_bgr, prompt, want_json) -> Answer`, never raises (errors go in
Answer.error), so a missing or crashed model can never stop the rover (same rule as YOLO, invariant 17).

    make_backend("ollama:qwen2.5vl:3b", cfg)   local Ollama server (http://127.0.0.1:11434), images as base64 JPEG
    make_backend("florence:base", cfg)         Florence-2 through transformers (open-vocabulary boxes, fast)
    make_backend("remote:http://laptop:8771")  a VLM hint server on the LAN (tools/vlm_server.py), for the rover / Jetson
    make_backend("mock", cfg)                  tests: answers from a callable (truth-driven) or canned text

Ollama runs on Windows (portable zip) and on the Jetson (official arm64 build); see PLAN_AI.md / AI_RESULTS.md.
"""
import base64
import json
import os
import time
import urllib.error
import urllib.request

from .. import auth


class Answer:
    __slots__ = ("text", "data", "ms", "error", "model")

    def __init__(self, text="", data=None, ms=0.0, error="", model=""):
        self.text, self.data, self.ms, self.error, self.model = text, data, ms, error, model

    def __repr__(self):
        return f"Answer({self.text[:60]!r}, ms={self.ms:.0f}, error={self.error!r})"


def jpeg_bytes(img, max_side=640, quality=85):
    """BGR image shrunk so its longer side is at most max_side, as JPEG bytes (also used for the dashboard's AI thumbnails)."""
    import cv2
    h, w = img.shape[:2]
    k = min(1.0, float(max_side) / max(h, w))
    if k < 1.0:
        img = cv2.resize(img, (int(w * k), int(h * k)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    return buf.tobytes()


def _jpeg_b64(img, max_side=640, quality=85):
    return base64.b64encode(jpeg_bytes(img, max_side, quality)).decode("ascii")


def _json_from_text(t):
    """The first {...} object in the text (models wrap JSON in prose or ```json fences)."""
    if not t:
        return None
    s = t.strip()
    if "</think>" in s:                                  # a reasoning model: the answer follows its thinking
        s = s.split("</think>", 1)[1].strip()
    if s.startswith("```"):
        s = s.strip("`")
        s = s[4:] if s.lower().startswith("json") else s
    try:
        return json.loads(s)
    except Exception:
        pass
    i = s.find("{")
    while i >= 0:
        depth = 0
        for j in range(i, len(s)):
            if s[j] == "{":
                depth += 1
            elif s[j] == "}":
                depth -= 1
                if depth == 0:
                    try:
                        return json.loads(s[i:j + 1])
                    except Exception:
                        break
        i = s.find("{", i + 1)
    return None


class OllamaBackend:
    """Local Ollama server. `cfg`: url, timeout_s, keep_alive, max_side, temperature, num_predict."""

    def __init__(self, model, cfg=None):
        c = cfg or {}
        self.model = model
        self.url = str(c.get("url") or os.environ.get("OLLAMA_HOST_URL") or "http://127.0.0.1:11434").rstrip("/")
        self.timeout = float(c.get("timeout_s", 30.0))
        self.keep_alive = c.get("keep_alive", "30m")
        self.max_side = int(c.get("max_side", 640))
        self.opts = dict(temperature=float(c.get("temperature", 0.0)), num_predict=int(c.get("num_predict", 160)))
        if c.get("num_ctx"):
            self.opts["num_ctx"] = int(c["num_ctx"])

    def describe(self):
        return f"ollama {self.model} @ {self.url}"

    def coords(self):
        """How this model writes box coordinates. Measured on the Webots probe (tools/ai_probe.py): Ollama's qwen2.5vl:3b answers in
        ~0..1000 of the width (fit: x / 1026, residual 0.5 % of the width), NOT in pixels of the 640 px image it got; Qwen3-VL too."""
        m = self.model.lower()
        return "norm1000" if ("qwen" in m or "gemma3" in m) else "auto"

    def sent_size(self, img):
        h, w = img.shape[:2]
        k = min(1.0, float(self.max_side) / max(h, w))
        return int(w * k), int(h * k)

    def available(self):
        try:
            tags = json.loads(urllib.request.urlopen(self.url + "/api/tags", timeout=3).read())
            names = [m.get("name", "") for m in tags.get("models", [])]
            if self.model in names or (self.model + ":latest") in names:
                return True, ""
            return False, f"model {self.model} not pulled (ollama pull {self.model}); have: {', '.join(names) or 'none'}"
        except Exception as e:
            return False, f"no Ollama server at {self.url} ({type(e).__name__})"

    def ask(self, img, prompt, want_json=False, system=None):
        t0 = time.perf_counter()
        msgs = ([dict(role="system", content=system)] if system else []) + [dict(role="user", content=prompt, images=[_jpeg_b64(img, self.max_side)] if img is not None else [])]
        body = dict(model=self.model, messages=msgs, stream=False, keep_alive=self.keep_alive, options=self.opts)
        if want_json:
            body["format"] = "json"
        try:
            req = urllib.request.Request(self.url + "/api/chat", data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
            text = ""
            for attempt in range(2):                     # an empty answer = the runner restarted (seen under GPU memory pressure): once more
                r = json.loads(urllib.request.urlopen(req, timeout=self.timeout).read())
                text = (r.get("message") or {}).get("content", "") or ""
                if text.strip():
                    break
            if not text.strip():
                return Answer("", None, (time.perf_counter() - t0) * 1000.0, "empty answer from the model (twice)", self.model)
            return Answer(text, _json_from_text(text) if want_json else None, (time.perf_counter() - t0) * 1000.0, "", self.model)
        except urllib.error.HTTPError as e:
            try:
                msg = e.read().decode()[:200]
            except Exception:
                msg = ""
            return Answer("", None, (time.perf_counter() - t0) * 1000.0, f"HTTP {e.code} {msg}", self.model)
        except Exception as e:
            return Answer("", None, (time.perf_counter() - t0) * 1000.0, f"{type(e).__name__}: {str(e)[:160]}", self.model)


class FlorenceBackend:
    """Florence-2 (microsoft/Florence-2-base or -large) through transformers: open-vocabulary detection / grounding.
    The prompt is a phrase ("marker board"); data = {"boxes": [[x1,y1,x2,y2] px], "labels": [...]}. Loads lazily."""

    def __init__(self, size="base", cfg=None):
        self.name = f"microsoft/Florence-2-{size}"
        self.cfg = cfg or {}
        self.m = self.proc = None
        self.err = ""

    def describe(self):
        return f"florence {self.name}"

    def _load(self):
        if self.m is not None or self.err:
            return
        try:
            import torch
            from transformers import AutoModelForCausalLM, AutoProcessor
            self.dev = "cuda" if torch.cuda.is_available() else "cpu"
            self.dtype = torch.float16 if self.dev == "cuda" else torch.float32
            self.m = AutoModelForCausalLM.from_pretrained(self.name, trust_remote_code=True, torch_dtype=self.dtype).to(self.dev).eval()
            self.proc = AutoProcessor.from_pretrained(self.name, trust_remote_code=True)
        except Exception as e:
            self.err = f"{type(e).__name__}: {str(e)[:200]}"

    def available(self):
        self._load()
        return (self.m is not None), self.err

    def ask(self, img, prompt, want_json=True, system=None):
        t0 = time.perf_counter()
        self._load()
        if self.m is None:
            return Answer("", None, 0.0, self.err, self.name)
        try:
            import cv2
            import torch
            from PIL import Image
            task = "<CAPTION_TO_PHRASE_GROUNDING>" if not prompt.startswith("<") else prompt.split(">")[0] + ">"
            phrase = prompt if not prompt.startswith("<") else prompt.split(">", 1)[1]
            pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            inp = self.proc(text=task + phrase, images=pil, return_tensors="pt").to(self.dev, self.dtype)
            with torch.inference_mode():
                ids = self.m.generate(input_ids=inp["input_ids"], pixel_values=inp["pixel_values"], max_new_tokens=128, num_beams=1, do_sample=False)
            text = self.proc.batch_decode(ids, skip_special_tokens=False)[0]
            parsed = self.proc.post_process_generation(text, task=task, image_size=(pil.width, pil.height)).get(task, {})
            data = dict(boxes=[list(map(float, b)) for b in parsed.get("bboxes", [])], labels=list(parsed.get("labels", [])))
            return Answer(json.dumps(data), data, (time.perf_counter() - t0) * 1000.0, "", self.name)
        except Exception as e:
            return Answer("", None, (time.perf_counter() - t0) * 1000.0, f"{type(e).__name__}: {str(e)[:160]}", self.name)


class RemoteBackend:
    """Client of tools/vlm_server.py (the model runs on another computer). Used on the rover / Jetson.

    * ask() is called from the advisor's worker thread (never the control loop) and always returns within `timeout_s`.
    * Server down / timeout / HTTP error: the failure is counted, `online` goes False with the reason in `off_reason`, and for the next
      `backoff_s` (doubling up to `backoff_max_s`) ask() answers at once with an error, without touching the network.
      After the back-off one cheap GET /health decides whether to go on (auto-retry); a good answer clears everything.
    * cfg (ai.server): url, timeout_s, backoff_s, backoff_max_s, max_side, jpeg_quality, hfov_deg.
    """
    wants_context = True

    def __init__(self, url, cfg=None, clock=time.monotonic):
        c = cfg or {}
        sc = dict(c.get("server") or {})
        self.url = str(url or sc.get("url") or "http://127.0.0.1:8771").rstrip("/")
        self.timeout = float(sc.get("timeout_s", c.get("timeout_s", 20.0)))
        self.backoff0 = float(sc.get("backoff_s", 2.0))
        self.backoff_max = float(sc.get("backoff_max_s", 30.0))
        self.max_side = int(c.get("max_side", 640))
        self.quality = int(sc.get("jpeg_quality", 80))
        self.hfov_deg = sc.get("hfov_deg")
        self.model = "remote"
        self.token = auth.get_token(dict(token_env=sc.get("token_env")))      # shared token (env var), "" = none
        self.clock = clock
        self.online, self.off_reason = True, ""
        self.down_until, self._backoff = 0.0, self.backoff0
        self.fail_streak = 0
        self.last_health = {}
        self._coords = "auto"
        self.context = None                              # set by the advisor per question (pose, target, ...); sent along, may be None

    def describe(self):
        return f"remote {self.url}" + ("" if self.online else f" (OFF: {self.off_reason})")

    def coords(self):                                    # how the server's model writes boxes (told by the server with every answer)
        return self._coords

    def sent_size(self, img):                            # the server parses boxes against the image it received
        h, w = img.shape[:2]
        k = min(1.0, float(self.max_side) / max(h, w))
        return int(w * k), int(h * k)

    def _headers(self, h=None):
        h = dict(h or {})
        if self.token:
            h["Authorization"] = "Bearer " + self.token
        return h

    def available(self):
        try:
            h = json.loads(urllib.request.urlopen(urllib.request.Request(self.url + "/health", headers=self._headers()),
                                                  timeout=min(3.0, self.timeout)).read())
            self.last_health = h
            return bool(h.get("available", h.get("ok"))), str(h.get("error") or "")
        except Exception as e:
            return False, f"no VLM server at {self.url} ({type(e).__name__})"

    def _fail(self, why):
        self.fail_streak += 1
        self.online, self.off_reason = False, why
        self.down_until = self.clock() + self._backoff
        self._backoff = min(self._backoff * 2.0, self.backoff_max)

    def _ok(self):
        self.online, self.off_reason, self.fail_streak = True, "", 0
        self._backoff = self.backoff0

    def ask(self, img, prompt, want_json=False, system=None, task=None):
        t0 = time.perf_counter()
        now = self.clock()
        if now < self.down_until:                        # backing off: no network, no waiting
            return Answer("", None, 0.0, f"VLM server off: {self.off_reason} (retry in {self.down_until - now:.0f} s)", "remote")
        if not self.online:                              # back-off over: is it back? (cheap check before sending a frame)
            ok, why = self.available()
            if not ok:
                self._fail(why)
                return Answer("", None, (time.perf_counter() - t0) * 1000.0, f"VLM server off: {why}", "remote")
        req = dict(image_b64=_jpeg_b64(img, self.max_side, self.quality), prompt=prompt, want_json=bool(want_json),
                   task=task or _task_of(prompt))
        if self.context:
            req["context"] = self.context
        if self.hfov_deg:
            req["hfov_deg"] = float(self.hfov_deg)
        try:
            r = urllib.request.Request(self.url + "/hint", data=json.dumps(req).encode(), headers=self._headers({"Content-Type": "application/json"}))
            d = json.loads(urllib.request.urlopen(r, timeout=self.timeout).read())
        except urllib.error.HTTPError as e:
            try:
                d = json.loads(e.read())
            except Exception:
                d = {}
            msg = f"server HTTP {e.code} {str(d.get('error', ''))[:120]}"
            if e.code in (429, 503):                     # busy, not broken: no back-off, just this answer lost
                return Answer("", None, (time.perf_counter() - t0) * 1000.0, msg, "remote")
            self._fail(msg)
            return Answer("", None, (time.perf_counter() - t0) * 1000.0, msg, "remote")
        except Exception as e:
            why = f"{type(e).__name__}: {str(e)[:120]}"
            self._fail(why)
            return Answer("", None, (time.perf_counter() - t0) * 1000.0, why, "remote")
        self._ok()
        ms = (time.perf_counter() - t0) * 1000.0            # whole round trip: what the rover really waited
        if not d.get("ok", False):
            return Answer(str(d.get("text") or ""), None, ms, str(d.get("error") or "server error"), str(d.get("model") or "remote"))
        self._coords = str(d.get("coords") or self._coords)
        return Answer(str(d.get("text") or ""), d.get("data"), ms, "", str(d.get("model") or "remote"))


def _task_of(prompt):
    """The task of an advisor prompt (the server answers with a parsed hint for it); unknown prompts are 'narrate' (free text)."""
    from . import prompts as P
    if prompt in (P.MARKER_PROMPT, P.MARKER_BOX_PROMPT, P.MARKER_HYBRID_PROMPT):
        return "marker"
    if prompt == P.HAZARD_PROMPT:
        return "hazard"
    return "narrate"


class MockBackend:
    """Tests / simulator: `fn(img, prompt) -> (text or dict)`, or a fixed text. `latency_ms` is reported, not slept."""

    def __init__(self, fn=None, text='{"marker": false}', latency_ms=500.0):
        self.fn, self.text, self.latency = fn, text, float(latency_ms)
        self.calls = 0

    def describe(self):
        return "mock"

    def available(self):
        return True, ""

    def ask(self, img, prompt, want_json=False, system=None):
        self.calls += 1
        try:
            out = self.fn(img, prompt) if self.fn else self.text
            if isinstance(out, dict):
                return Answer(json.dumps(out), out, self.latency, "", "mock")
            return Answer(str(out), _json_from_text(str(out)) if want_json else None, self.latency, "", "mock")
        except Exception as e:
            return Answer("", None, self.latency, f"{type(e).__name__}: {e}", "mock")


class GroundStationBackend:
    """ai.backend: ground_station. The model runs inside the ground station (ground_station/advisor.py), which sends its answers back as `hint`
    commands over the authenticated telemetry socket. The rover never asks anything itself: ask() is never called (VlmAdvisor.hosted)."""
    hosted = True

    def describe(self):
        return "ground station (hints over the telemetry socket)"

    def available(self):
        return True, ""

    def ask(self, img, prompt, want_json=False, system=None):
        raise RuntimeError("ai.backend ground_station: the model runs on the ground station, the rover does not ask")


def make_backend(spec, cfg=None):
    """'ollama:<model>' | 'florence[:base|large]' | 'remote[:<url>]' | 'ground_station' | 'mock'."""
    kind, _, rest = str(spec).partition(":")
    if kind == "ground_station":
        return GroundStationBackend()
    if kind == "ollama":
        return OllamaBackend(rest or "qwen2.5vl:3b", cfg)
    if kind == "florence":
        return FlorenceBackend(rest or "base", cfg)
    if kind == "remote":
        return RemoteBackend(rest or ((cfg or {}).get("server") or {}).get("url"), cfg)
    if kind == "mock":
        return MockBackend()
    raise ValueError(f"unknown VLM backend {spec!r} (ollama:<model> | florence[:base] | remote:<url> | ground_station | mock)")
