"""VlmAdvisor: asks a vision-language model slow questions about camera frames and hands back stamped answers.

* One worker thread (hardware) or inline + latency release (simulators: `lockstep`), latest-job-wins, never blocks the control
  loop, never raises (invariant 17 style).
* Tasks: "marker" (is a marker board in view, where), "hazard" (is the way ahead free), "narrate" (one sentence for the log).
  Each has its own period (`ai.every_s.<task>`); "marker" is only asked while the navigator is searching (the caller decides).
* Every Advice carries the CAPTURE time; the core moves it to now with the odometry history before the navigator sees it.
* lockstep: the model is called inline (the simulator waits for it) and the answer is released when the SIM clock reaches
  t_capture + measured latency * latency_scale, so the rover keeps driving on old knowledge exactly as it would for real
  (latency_scale 3 = rough Jetson Orin Nano estimate).
* History (dashboard AI panel): every question gets a bounded record (`ai.history` entries): the thumbnail that was sent (made
  here, on the worker thread, with the parsed answer drawn on it), the prompt, the raw answer, the parsed result, latency, the
  backend in use and the OUTCOME: the core calls `note()` when the navigator used the answer, ignored it (and why) or dropped it.
  Records never hold a secret (the token lives only in the backend object) and the thumbnails are JPEG bytes, so the memory is
  bounded by `history` x `thumb_px`.
"""
import math
import threading
import time
from collections import deque

from .backends import MockBackend, jpeg_bytes, make_backend
from .control import plain_error
from .prompts import HAZARD_PROMPT, MARKER_BOX_PROMPT, MARKER_HYBRID_PROMPT, MARKER_PROMPT, NARRATE_PROMPT, parse_hazard, parse_marker

TASKS = ("marker", "hazard", "narrate")
PROMPTS = dict(marker=MARKER_PROMPT, hazard=HAZARD_PROMPT, narrate=NARRATE_PROMPT)


class Advice:
    __slots__ = ("task", "t", "t_ready", "ms", "seen", "bearing", "conf", "free", "near", "obstacle", "text", "error", "raw", "rid")

    def __init__(self, task, t):
        self.task, self.t, self.t_ready, self.ms = task, t, t, 0.0
        self.seen, self.bearing, self.conf = False, None, 0.0
        self.free = self.near = None
        self.obstacle = self.text = self.error = self.raw = ""
        self.rid = 0                                   # id of this answer's history record (0 = none yet)

    def as_dict(self):
        return {k: getattr(self, k) for k in self.__slots__}


def _box_frac(box, coords, sw, sh):
    """A model's box as fractions of the image (x1, y1, x2, y2 in 0..1), or None. 'norm1000' = Qwen-style thousandths; values <= 1 are
    already fractions; anything else is pixels of the image the model was sent (sw x sh)."""
    if not isinstance(box, (list, tuple)) or len(box) != 4:
        return None
    try:
        b = [float(v) for v in box]
    except (TypeError, ValueError):
        return None
    if coords == "norm1000":
        f = [v / 1000.0 for v in b]
    elif max(b) <= 1.0:
        f = b
    else:
        f = [b[0] / max(sw, 1), b[1] / max(sh, 1), b[2] / max(sw, 1), b[3] / max(sh, 1)]
    return [min(max(v, 0.0), 1.0) for v in f]


def draw_answer(thumb, parsed, task):
    """Draw the parsed answer on the thumbnail (in place): marker bearing as a line, the box, a caption. Plain OpenCV, no fonts needed."""
    import cv2
    h, w = thumb.shape[:2]
    if parsed.get("error"):
        caption = "no answer"
    elif task == "marker":
        if parsed.get("box_frac"):
            x1, y1, x2, y2 = parsed["box_frac"]
            cv2.rectangle(thumb, (int(x1 * w), int(y1 * h)), (int(x2 * w), int(y2 * h)), (80, 220, 80), 2)
        if parsed.get("seen") and parsed.get("xfrac") is not None:
            x = int(min(max(parsed["xfrac"], 0.0), 1.0) * (w - 1))
            cv2.line(thumb, (x, 0), (x, h - 1), (0, 220, 255), 2)
        if parsed.get("seen"):
            b = parsed.get("bearing_deg")
            caption = f"marker {b:+.0f} deg" if b is not None else "marker seen"
            caption += f" conf {parsed.get('conf', 0.0):.2f}"
        else:
            caption = "no marker seen"
    elif task == "hazard":
        caption = f"way free: {parsed.get('free')}" + (f" ({parsed['obstacle']})" if parsed.get("obstacle") else "")
    else:
        caption = "narrate"
    cv2.putText(thumb, caption, (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
    cv2.putText(thumb, caption, (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)


def make_thumbnail(img, parsed, task, px, quality):
    """JPEG bytes of the image shrunk to `px` on the long side, with the parsed answer drawn on it. Never raises (None on failure)."""
    try:
        import cv2
        h, w = img.shape[:2]
        k = min(1.0, float(px) / max(h, w))
        small = cv2.resize(img, (max(int(w * k), 1), max(int(h * k), 1)), interpolation=cv2.INTER_AREA)
        draw_answer(small, parsed, task)
        return jpeg_bytes(small, max_side=px, quality=quality)
    except Exception:
        return None


class VlmAdvisor:
    def __init__(self, cfg, hfov, log=None, backend=None, lockstep=False, context_fn=None):
        self.c = cfg
        self.hfov = float(hfov)
        self.log = log or (lambda *a, **k: None)
        self.lockstep = bool(lockstep)
        self.context_fn = context_fn               # () -> small dict (pose, target ...) sent to a remote server with the question
        try:
            self.be = backend or make_backend(cfg.get("backend", "ollama:qwen2.5vl:3b"), cfg)
            self.err = ""
        except Exception as e:
            self.be, self.err = MockBackend(text="{}"), f"backend: {e}"
        self.hosted = bool(getattr(self.be, "hosted", False))   # the model runs on a ground station: answers arrive by inject(), the rover asks nothing
        self.want = {}                                          # hosted: which tasks the rover would ask for right now (the ground station reads it from the state)
        self.last_t = {k: -1e9 for k in TASKS}
        self.job = None
        self.ready = deque()                   # finished, waiting for their release time
        self.out = deque(maxlen=50)
        self.lock = threading.Lock()
        self.ev = threading.Event()
        self.calls = self.fails = self.parse_fail = self.stale = 0
        self.ms = deque(maxlen=50)
        self.last = {}
        self.busy = False
        self.stop = False
        self.th = None
        # dashboard history: bounded ring of question records (see the module docstring)
        self.hist = deque(maxlen=max(int(cfg.get("history", 16)), 1))
        self.thumb_px = int(cfg.get("thumb_px", 320))
        self.thumb_quality = int(cfg.get("thumb_quality", 70))
        self.rid = 0
        self.used = 0
        self.ignored = {}                      # reason key -> count (the gates, replaced answers, ...)
        if not self.lockstep:
            self.th = threading.Thread(target=self._loop, daemon=True, name="vlm")
            self.th.start()

    # ---------------------------------------------------------------- control loop side
    def due(self, task, t):
        if self.hosted:
            return False
        every = float((self.c.get("every_s") or {}).get(task, 0.0) or 0.0)
        return every > 0.0 and t - self.last_t[task] >= every and not self.busy

    def submit(self, task, img, t, t_now=None):
        """Hand a frame over (never waits). Returns True when taken."""
        if img is None or task not in TASKS or self.busy or self.hosted:
            return False
        self.last_t[task] = t if t_now is None else t_now
        if self.lockstep:
            self._run(task, img.copy(), t, t_now if t_now is not None else t)
            return True
        with self.lock:
            self.job = (task, img.copy(), t, t_now if t_now is not None else t)
        self.busy = True
        self.ev.set()
        return True

    def inject(self, a):
        """An answer computed elsewhere (a ground station): released at the next poll; the core judges its age with the capture time a.t."""
        a.t_ready = -1e18
        self.calls += 1
        self.ms.append(a.ms)
        with self.lock:
            self._append(a, prompt="", raw=a.raw or a.text, model="ground station", thumb=None,
                         parsed=dict(seen=a.seen, conf=a.conf, bearing_deg=None if a.bearing is None else math.degrees(a.bearing), free=a.free,
                                     obstacle=a.obstacle, text=a.text))
            self.ready.append(a)
            self.last[a.task] = a
        self.out.append(a)

    def poll(self, t_now):
        """Advice whose release time has come (lockstep) or that has finished (thread)."""
        out = []
        with self.lock:
            while self.ready and self.ready[0].t_ready <= t_now:
                out.append(self.ready.popleft())
        return out

    # ---------------------------------------------------------------- history
    def _append(self, a, prompt, raw, model, thumb, parsed):
        """One record per question (caller holds self.lock). The record's id goes into the Advice so the core can report the outcome."""
        self.rid += 1
        a.rid = self.rid
        if a.error:
            state, outcome = "error", plain_error(a.error)
        elif a.task == "marker":
            state = "recorded"
            outcome = (f"marker seen at {parsed['bearing_deg']:+.0f} deg, confidence {a.conf:.2f}" if parsed.get("seen") and parsed.get("bearing_deg") is not None
                       else "marker seen, no bearing" if parsed.get("seen") else "no marker seen")
        elif a.task == "hazard":
            state = "recorded"
            if a.free is None:
                outcome = "answer unclear"
            elif a.free:
                outcome = "way ahead free"
            else:
                outcome = f"way ahead NOT free: {a.obstacle or 'obstacle'}" + (" (near)" if a.near else "")
        else:
            state, outcome = "recorded", (a.text or "(empty answer)")
        rec = dict(id=a.rid, task=a.task, t=round(float(a.t), 2), ms=round(float(a.ms)), backend=self.be.describe(), server=getattr(self.be, "url", "") or "",
                   model=model or "", prompt=(prompt or "")[:500], raw=(raw or "")[:400], parsed=parsed, error=(a.error or "")[:200],
                   state=state, outcome=outcome, thumb=thumb)
        self.hist.append(rec)
        if a.error:
            self.fails += 1
        return rec

    def note(self, rid, state, text, reason=None):
        """The outcome of question `rid` as the core saw it: state used | ignored | stale | replaced..., `text` in plain words, `reason` a short key
        counted in the panel (e.g. known_tag_gate). Unknown ids (already dropped from the ring) are ignored."""
        with self.lock:
            for rec in reversed(self.hist):
                if rec["id"] == rid:
                    rec["state"], rec["outcome"] = state, str(text)[:200]
                    break
            else:
                return
            if state == "used":
                self.used += 1
            elif state == "ignored":
                key = reason or "other"
                self.ignored[key] = self.ignored.get(key, 0) + 1
            elif state == "stale":
                self.stale += 1

    def view(self, limit=None):
        """The history, newest first, without the image bytes (`has_thumb` says whether /api/ai/image?id= has one)."""
        with self.lock:
            recs = list(self.hist)
        if limit is not None:
            recs = recs[-int(limit):]
        out = []
        for r in reversed(recs):
            d = {k: v for k, v in r.items() if k != "thumb"}
            d["has_thumb"] = r["thumb"] is not None
            out.append(d)
        return out

    def image(self, rid):
        """JPEG bytes of one question's thumbnail, or None (dropped from the ring, or no image: a ground station answer)."""
        with self.lock:
            for rec in reversed(self.hist):
                if rec["id"] == rid:
                    return rec["thumb"]
        return None

    # ---------------------------------------------------------------- worker
    def _loop(self):
        while not self.stop:
            self.ev.wait(0.5)
            self.ev.clear()
            with self.lock:
                job, self.job = self.job, None
            if job is None:
                continue
            try:
                self._run(*job, threaded=True)
            finally:
                self.busy = False

    def _run(self, task, img, t, t_now, threaded=False):
        w0 = time.perf_counter()
        prompt = PROMPTS[task]
        if task == "marker":
            prompt = dict(box=MARKER_BOX_PROMPT, hybrid=MARKER_HYBRID_PROMPT).get(self.c.get("prompt", "percent"), prompt)
        if getattr(self.be, "wants_context", False) and self.context_fn is not None:
            try:
                self.be.context = self.context_fn()
            except Exception:
                self.be.context = None
        ans = self.be.ask(img, prompt, want_json=(task != "narrate"))
        wall = (time.perf_counter() - w0) * 1000.0
        a = Advice(task, t)
        a.ms = float(ans.ms or wall)
        a.raw = (ans.text or "")[:240]
        a.error = ans.error
        self.calls += 1
        self.ms.append(a.ms)
        parsed = {"error": True}                       # the failure is counted once, in _append
        if ans.error:
            pass
        elif task == "marker":
            sw = self.be.sent_size(img)[0] if hasattr(self.be, "sent_size") else img.shape[1]
            sh = self.be.sent_size(img)[1] if hasattr(self.be, "sent_size") else img.shape[0]
            coords = self.be.coords() if hasattr(self.be, "coords") else "auto"
            p = parse_marker(ans, sw, img.shape[0], math.degrees(self.hfov), coords)
            a.seen, a.conf = p["seen"], p["conf"]
            a.bearing = None if p["bearing_deg"] is None else math.radians(p["bearing_deg"])
            if ans.data is None:
                self.parse_fail += 1
            parsed = dict(seen=a.seen, conf=a.conf, bearing_deg=p["bearing_deg"], xfrac=p["xfrac"], box_frac=_box_frac(p["box"], coords, sw, sh))
        elif task == "hazard":
            p = parse_hazard(ans)
            a.free, a.near, a.obstacle = p["free"], p["near"], str(p["obstacle"] or "")
            if p["free"] is None:
                self.parse_fail += 1
            parsed = dict(free=a.free, near=a.near, obstacle=a.obstacle)
        else:
            a.text = (ans.text or "").strip().replace("\n", " ")[:200]
            parsed = dict(text=a.text)
        # the thumbnail is made here (worker thread / simulator inline), never in the control loop
        thumb = make_thumbnail(img, parsed, task, self.thumb_px, self.thumb_quality)
        # release: thread = when it finished (core clock is time.monotonic on hardware); lockstep = sim time + latency
        scale = float(self.c.get("latency_scale", 1.0))
        a.t_ready = (t_now + a.ms / 1000.0 * scale) if self.lockstep else t_now
        with self.lock:
            self._append(a, prompt=prompt, raw=ans.text or "", model=ans.model, thumb=thumb, parsed=parsed)
            self.ready.append(a)
            self.last[task] = a
        self.out.append(a)

    # ---------------------------------------------------------------- status
    def status(self):
        ms = sorted(self.ms)
        last = {k: dict(seen=v.seen, bearing_deg=None if v.bearing is None else round(math.degrees(v.bearing), 1), conf=round(v.conf, 2),
                        free=v.free, obstacle=v.obstacle, text=v.text or v.raw[:120], ms=round(v.ms), error=v.error[:80])
                for k, v in self.last.items()}
        online = getattr(self.be, "online", True)          # a remote backend: False while its server is unreachable (it retries by itself)
        return dict(backend=self.be.describe(), error=self.err, online=online, off_reason="" if online else getattr(self.be, "off_reason", ""), calls=self.calls, fails=self.fails, parse_fail=self.parse_fail, stale=self.stale,
                    used=self.used, ignored=dict(self.ignored),
                    ms_p50=round(ms[len(ms) // 2]) if ms else None, ms_p90=round(ms[int(len(ms) * 0.9)]) if ms else None,
                    busy=self.busy, lockstep=self.lockstep, hosted=self.hosted, want=dict(self.want), last=last)

    def close(self):
        self.stop = True
        self.ev.set()
