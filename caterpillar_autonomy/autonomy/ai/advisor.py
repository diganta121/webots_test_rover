"""VlmAdvisor: asks a vision-language model slow questions about camera frames and hands back stamped answers.

* One worker thread (hardware) or inline + latency release (simulators: `lockstep`), latest-job-wins, never blocks the control
  loop, never raises (invariant 17 style).
* Tasks: "marker" (is a marker board in view, where), "hazard" (is the way ahead free), "narrate" (one sentence for the log).
  Each has its own period (`ai.every_s.<task>`); "marker" is only asked while the navigator is searching (the caller decides).
* Every Advice carries the CAPTURE time; the core moves it to now with the odometry history before the navigator sees it.
* lockstep: the model is called inline (the simulator waits for it) and the answer is released when the SIM clock reaches
  t_capture + measured latency * latency_scale, so the rover keeps driving on old knowledge exactly as it would for real
  (latency_scale 3 = rough Jetson Orin Nano estimate).
"""
import math
import threading
import time
from collections import deque

from .backends import MockBackend, make_backend
from .prompts import HAZARD_PROMPT, MARKER_BOX_PROMPT, MARKER_HYBRID_PROMPT, MARKER_PROMPT, NARRATE_PROMPT, parse_hazard, parse_marker

TASKS = ("marker", "hazard", "narrate")
PROMPTS = dict(marker=MARKER_PROMPT, hazard=HAZARD_PROMPT, narrate=NARRATE_PROMPT)


class Advice:
    __slots__ = ("task", "t", "t_ready", "ms", "seen", "bearing", "conf", "free", "near", "obstacle", "text", "error", "raw")

    def __init__(self, task, t):
        self.task, self.t, self.t_ready, self.ms = task, t, t, 0.0
        self.seen, self.bearing, self.conf = False, None, 0.0
        self.free = self.near = None
        self.obstacle = self.text = self.error = self.raw = ""

    def as_dict(self):
        return {k: getattr(self, k) for k in self.__slots__}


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
        if ans.error:
            self.fails += 1
        elif task == "marker":
            sw = self.be.sent_size(img)[0] if hasattr(self.be, "sent_size") else img.shape[1]
            p = parse_marker(ans, sw, img.shape[0], math.degrees(self.hfov), self.be.coords() if hasattr(self.be, "coords") else "auto")
            a.seen, a.conf = p["seen"], p["conf"]
            a.bearing = None if p["bearing_deg"] is None else math.radians(p["bearing_deg"])
            if ans.data is None:
                self.parse_fail += 1
        elif task == "hazard":
            p = parse_hazard(ans)
            a.free, a.near, a.obstacle = p["free"], p["near"], str(p["obstacle"] or "")
            if p["free"] is None:
                self.parse_fail += 1
        else:
            a.text = (ans.text or "").strip().replace("\n", " ")[:200]
        # release: thread = when it finished (core clock is time.monotonic on hardware); lockstep = sim time + latency
        scale = float(self.c.get("latency_scale", 1.0))
        a.t_ready = (t_now + a.ms / 1000.0 * scale) if self.lockstep else t_now
        with self.lock:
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
                    ms_p50=round(ms[len(ms) // 2]) if ms else None, ms_p90=round(ms[int(len(ms) * 0.9)]) if ms else None,
                    busy=self.busy, lockstep=self.lockstep, hosted=self.hosted, want=dict(self.want), last=last)

    def close(self):
        self.stop = True
        self.ev.set()
