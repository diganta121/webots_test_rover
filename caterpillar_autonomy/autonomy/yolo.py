"""YOLO detection (several models) -> ground-plane landmarks.

Pipeline:  image --(model backends, one worker thread EACH)--> boxes --(class map)--> kinds --(GroundProjector)--> robot-frame discs
           --(moved to now with the odometry history)--> world ObstacleMap + safety points + camera labels

Models (all optional, each with its own switch, confidence, rate limit, device, input size and class map; see config yolo.*):
  rocks     layer 1a, `yolo.model`            your own rock / crater weights (models/rocks_craters.pt, not supplied)
  pothole   layer 1b, `yolo.models.pothole`   YOLOv8s pothole detector; its class ("0") is mapped to a CRATER
  objects   layer 2,  `yolo.models.objects`   general COCO detector (YOLOv8n): people and unknown things in the path are OBSTACLES,
                                              everything it sees gets a LABEL on the camera view / in the narrative
Backends:  'ultralytics' (real; `pip install ultralytics`, weights in models/), 'sim' (ground truth projected into the image: tests the
           whole pipeline with no weights; then ONLY the simulated detector runs), 'none'.
Nothing here ever blocks the control loop: submit() is a rate check + a hand-over, inference runs on the model's own thread, results carry
the CAPTURE time and are moved to the robot frame of "now" by the core (PoseHistory), exactly like tag sightings.
Missing ultralytics / torch / weights never raise: the model reports why (YoloManager.models_status(), shown on the dashboard) and the rest runs.
Calibration: GroundProjector.calibrate_pitch(v_px, true_forward_m) from one object at a tape-measured distance.
"""
import json
import math
import os
import threading
import time

import numpy as np

KINDS = ("rock", "crater", "obstacle")
BOX_KINDS = ("rock", "crater", "obstacle", "unknown", "label")      # what a class map may produce ("unknown" = obstacle only if it is in the path)
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
UNKNOWN_POLICY = {"obstacle_in_path": "unknown", "obstacle": "obstacle", "label": "label", "ignore": None}
PRIMARY = "rocks"


class Detection:
    __slots__ = ("kind", "conf", "box", "name", "model", "cut")

    def __init__(self, kind, conf, box, name="", model=""):
        self.kind, self.conf, self.box, self.name, self.model = kind, float(conf), tuple(float(b) for b in box), name, model
        self.cut = False                  # set by GroundProjector: box bottom at the image edge (floor contact not visible)


def map_class(name, class_map, unknown="ignore"):
    """Model class name -> kind (one of BOX_KINDS) or None (ignored).
    Lookup order: the exact name, the lower-case name, the '*' wildcard, then the `unknown` policy
    (ignore | label | obstacle | obstacle_in_path). A map value of ignore / none / '' / null / anything unknown drops the class."""
    cm = class_map or {}
    n = str(name).strip()
    for k in (n, n.lower()):
        if k in cm:
            v = cm[k]
            break
    else:
        if "*" in cm:
            v = cm["*"]
        else:
            v = UNKNOWN_POLICY.get(str(unknown).lower())
    v = None if v is None else str(v).strip().lower()
    return v if v in BOX_KINDS else None


class GroundProjector:
    """Pixel -> point on the floor (robot frame), from camera height, pitch (+ = down) and intrinsics."""

    def __init__(self, cfg, cam):
        self.cfg, self.cam = cfg, cam

    @property
    def geom(self):
        c = self.cfg["camera"]
        return c["x_m"], c["y_m"], c["z_m"], math.radians(c["pitch_deg"])

    def ground_point(self, u, v, drop=0.0):
        """drop (m): the floor is that much BELOW the one the camera height is measured from (a spectator on the hall floor below a raised arena)."""
        cam = self.cam
        cx_, cy_, cz_, th = self.geom
        xc, yc = cam.normalize(u, v)
        fwd = math.cos(th) - yc * math.sin(th)
        down = math.sin(th) + yc * math.cos(th)
        if down < 1e-3:
            return None
        t = (cz_ + drop) / down
        f, l = fwd * t, -xc * t                                       # floor point in the CAMERA's heading ...
        yo = math.radians(self.cfg["camera"].get("yaw_deg", 0.0))     # ... turned by the camera yaw on the robot (as vision.to_obs does for the tags)
        return math.cos(yo) * f - math.sin(yo) * l + cx_, math.sin(yo) * f + math.cos(yo) * l + cy_

    def calibrate_pitch(self, v_px, true_forward_m):
        """Pitch (deg, + = down) that makes pixel row v_px land true_forward_m ahead of the robot origin."""
        cam = self.cam
        cx_, cy_, cz_, _ = self.geom
        ang = math.atan2(cz_, max(true_forward_m - cx_, 0.05))        # depression angle of the ray
        return math.degrees(ang - math.atan(cam.normalize(cam.cx, v_px)[1]))

    def _project_cut(self, det, r0):
        """The box touches the bottom of the image: where the object meets the floor is NOT visible, it is somewhere
        closer than the nearest floor the camera sees. Projecting the cut edge would put it too far (a person at 1 m read
        2.9 m with the camera tilted up 10 deg: tools/vision_accuracy.py). Range = the box width against the nominal size
        (2 r0), never farther than the bottom edge of the view; the result is marked det.cut.
        Range and bearing are the CAMERA's: its place on the rover is added (without it a rock straight ahead of a camera 16 cm left of
        the middle was put 16 cm to the right, 2026-12-23)."""
        cx_, cy_ = self.geom[:2]
        x1, y1, x2, y2 = det.box
        u = (x1 + x2) / 2
        edge = self.ground_point(u, self.cam.height - 1)
        xc, _ = self.cam.normalize(u, self.cam.cy)
        bearing = math.atan2(-xc, 1.0) + math.radians(self.cfg["camera"].get("yaw_deg", 0.0))
        w_rng = self.cam.fx * 2.0 * r0 / max(x2 - x1, 1.0)                  # range at which 2 r0 looks this wide
        rng = w_rng if edge is None else min(w_rng, math.hypot(edge[0] - cx_, edge[1] - cy_))
        rng = max(rng, r0)
        return cx_ + rng * math.cos(bearing), cy_ + rng * math.sin(bearing), float(r0)

    def project_disc(self, det, nominal, drop=0.0):
        """Detection box -> (x, y, r) in the robot frame (None if above the horizon).
        Things that stand on the floor (rock, obstacle / unknown object, person) are placed where the box bottom touches it."""
        x1, y1, x2, y2 = det.box
        r0 = nominal.get(det.kind, nominal.get("obstacle", 0.2) if det.kind == "unknown" else 0.15)
        det.cut = y2 >= self.cam.height * (1.0 - float(self.cfg.get("yolo", {}).get("cut_frac", 0.02)))
        if det.cut:
            return self._project_cut(det, r0)
        if det.kind in ("rock", "obstacle", "unknown"):
            g = self.ground_point((x1 + x2) / 2, y2, drop)         # where the object meets the floor (near edge)
            if g is None:
                return None
            d = math.hypot(*g) or 1e-3
            x, y = g[0] + g[0] / d * r0, g[1] + g[1] / d * r0     # centre is one radius farther
        else:
            g = self.ground_point((x1 + x2) / 2, y1 + 0.65 * (y2 - y1), drop)
            if g is None:
                return None
            x, y = g
        rng = math.hypot(x, y)
        r_px = max(r0, 0.5 * (x2 - x1) * rng / self.cam.fx)         # apparent width at that range
        return x, y, float(np.clip(r_px, 0.5 * r0, 2.0 * r0))


# ---------------------------------------------------------------------------------------------- real backend (optional dependencies)
def _load_yolo_class():
    """The ultralytics YOLO class (raises ImportError when the package is not installed). A function so tests can replace it."""
    from ultralytics import YOLO
    return YOLO


def _have_ultralytics():
    """Is the package installed? (find_spec: does not import torch, which takes seconds.) A function so tests can replace it."""
    import importlib.util
    try:
        return importlib.util.find_spec("ultralytics") is not None
    except Exception:
        return False


def torch_info():
    """What torch can do on this computer: dict(ok, version, cuda, gpu, error). Never raises. A function so tests can replace it."""
    try:
        import torch
        cuda = bool(torch.cuda.is_available())
        return dict(ok=True, version=str(torch.__version__), cuda=cuda, gpu=torch.cuda.get_device_name(0) if cuda else "", error="")
    except Exception as e:
        return dict(ok=False, version="", cuda=False, gpu="", error=f"{type(e).__name__}: {e}")


def pick_device(want, info=None):
    """'' / 'auto' -> CUDA when torch sees a GPU else CPU; 'cpu'; 'cuda' / '0' / 'cuda:0' / '0,1' need a GPU (fall back to CPU, with a note)."""
    info = info or torch_info()
    w = str(want if want is not None else "").strip().lower()
    if w in ("cpu",):
        return "cpu", ""
    if w in ("", "auto"):
        return ("cuda:0", "") if info["cuda"] else ("cpu", "" if info["ok"] else "torch not usable: " + info["error"])
    if info["cuda"]:
        return (w if w.startswith("cuda") else "cuda:" + w if w.replace(",", "").isdigit() else "cuda:0"), ""
    return "cpu", f"device '{want}' asked for, but torch has no CUDA ({info['version'] or info['error']}): using the CPU"


def fp16_kwargs():
    """FP16 argument for predict / export: newer ultralytics (8.4.2xx) replaced `half=True` by `quantize=16` and warns on EVERY call
    with the old name (console spam on the rover)."""
    try:
        from ultralytics.cfg import DEFAULT_CFG_DICT
        if "quantize" in DEFAULT_CFG_DICT:
            return dict(quantize=16)
    except Exception:
        pass
    return dict(half=True)


def tensorrt_engine(model, weights, imgsz, half, YOLO):
    """(engine model, path) or (None, reason). Exports `weights` once to '<weights stem>.<imgsz>[.fp16].engine' next to it and reuses it.
    TensorRT engines are tied to the GPU / TensorRT version that built them: built on the Jetson, for the Jetson."""
    import importlib.util
    if importlib.util.find_spec("tensorrt") is None:
        return None, "engine: tensorrt asked for, but the tensorrt package is missing (JetPack has it; pip install tensorrt elsewhere): using the .pt"
    stem = os.path.splitext(weights)[0]
    path = f"{stem}.{imgsz}{'.fp16' if half else ''}.engine"
    try:
        if not os.path.exists(path):
            out = model.export(format="engine", imgsz=imgsz, device=0, verbose=False, **(fp16_kwargs() if half else {}))
            if str(out) != path and os.path.exists(str(out)):
                os.replace(str(out), path)
        return YOLO(path, task="detect"), path
    except Exception as e:
        return None, f"TensorRT export failed ({type(e).__name__}: {str(e)[:120]}): using the .pt"


class UltralyticsBackend:
    """One loaded ultralytics model. detect(bgr, conf) -> [(class name, conf, (x1, y1, x2, y2))] (no class mapping here)."""

    def __init__(self, spec, YOLO=None, info=None):
        YOLO = YOLO or _load_yolo_class()
        path = spec.get("model")
        if not path:
            raise FileNotFoundError("no weights file configured")
        full = path if os.path.isabs(path) else os.path.join(ROOT, path)
        if not os.path.exists(full):
            raise FileNotFoundError(f"weights not found: {path}")
        info = info or torch_info()
        self.device, self.note = pick_device(spec.get("device"), info)
        self.cuda = self.device.startswith("cuda") or self.device.replace(",", "").isdigit()
        sz = int(spec.get("imgsz", 640) if self.cuda else (spec.get("imgsz_cpu") or spec.get("imgsz", 640)))
        self.imgsz = max(32, int(round(sz / 32.0)) * 32)
        if not self.cuda and info["ok"]:
            try:
                import torch
                torch.set_num_threads(max(1, int(spec.get("torch_threads", 4))))     # leave cores for the tag detector and the control loop
            except Exception:
                pass
        self.m = YOLO(full)
        self.names = dict(getattr(self.m, "names", {}) or {})
        self.half = bool(self.cuda and spec.get("half", True))
        self.kw = fp16_kwargs() if self.half else {}                   # FP16 on the GPU only (the CPU would just warn)
        self.engine = ""
        if self.cuda and str(spec.get("engine", "off")).lower() in ("tensorrt", "trt", "engine"):
            eng, why = tensorrt_engine(self.m, full, self.imgsz, self.half, YOLO)
            if eng is not None:
                self.m, self.engine = eng, why                         # TensorRT engine (names stay those of the .pt)
            else:
                self.note = (self.note + "; " if self.note else "") + why
        self.m.predict(np.zeros((self.imgsz, self.imgsz, 3), np.uint8), imgsz=self.imgsz, device=self.device, verbose=False, **self.kw)   # warm-up

    def detect(self, bgr, conf):
        res = self.m.predict(bgr, conf=float(conf), imgsz=self.imgsz, device=self.device, verbose=False, **self.kw)[0]
        out = []
        for b in res.boxes:
            out.append((self.names.get(int(b.cls), str(int(b.cls))), float(b.conf), tuple(float(v) for v in b.xyxy[0].tolist())))
        return out


# ---------------------------------------------------------------------------------------------- obstacle map
class ObstacleMap:
    """World-frame rocks and craters seen by YOLO / depth (and the layout prior), merged by proximity.
    Moving things (people) are 'dyn' items: they expire `yolo.dynamic_ttl_s` after the last sighting and are never saved."""

    def __init__(self, cfg):
        self.c = cfg["yolo"]
        self.items = []              # dict(kind,x,y,r,hits,miss,last_t,src[,label,dyn])

    def observe(self, kind, x, y, r, conf, t, src="yolo", label="", dyn=False):
        """Returns True if this created a new landmark."""
        gate = max(r, 0.15) + self.c["merge_gate_m"]
        best, bd = None, 1e9
        for it in self.items:
            if it["kind"] != kind:
                continue
            d = math.hypot(it["x"] - x, it["y"] - y)
            if d < gate and d < bd:
                best, bd = it, d
        if best is None:
            it = dict(kind=kind, x=float(x), y=float(y), r=float(r), hits=1, miss=0, last_t=t, src=src)
            if label:
                it["label"] = label
            if dyn:
                it["dyn"] = True
            self.items.append(it)
            return True
        if best["src"] != "layout":                               # layout prior positions are moved only in Setup
            n = min(best["hits"], 20)
            w = 1.0 / (n + 1)
            if dyn:
                w = max(w, 0.5)                                   # a person moves: follow the newest sighting
            best["x"] += w * (x - best["x"])
            best["y"] += w * (y - best["y"])
            best["r"] += w * (r - best["r"])
            if label:
                best["label"] = label
        best["hits"] += 1
        best["miss"] = max(0, best["miss"] - 1)
        best["last_t"] = t
        return False

    def mark_missed(self, pose, fov, max_range, seen_ids, only_src=None):
        """Landmarks that SHOULD be in view but were not detected collect misses (moved rocks / false positives).
        only_src: judge only the landmarks that this detector (src) created: the pothole model not seeing a rock says nothing."""
        for it in list(self.items):
            if id(it) in seen_ids or it["src"] == "layout" or it.get("dyn"):
                continue
            if only_src is not None and it["src"] != only_src:
                continue
            dx, dy = it["x"] - pose[0], it["y"] - pose[1]
            rng = math.hypot(dx, dy)
            ang = (math.atan2(dy, dx) - pose[2] + math.pi) % (2 * math.pi) - math.pi
            if 0.6 < rng < max_range and abs(ang) < fov * 0.35:
                it["miss"] += 1
                if it["miss"] > 4 + 2 * it["hits"]:
                    self.items.remove(it)

    def prune_dynamic(self, t, ttl):
        """Drop moving things (people) that have not been seen for `ttl` seconds."""
        n = len(self.items)
        self.items = [it for it in self.items if not (it.get("dyn") and t - it["last_t"] > ttl)]
        return n - len(self.items)

    def confirmed(self):
        return [it for it in self.items if it["hits"] >= self.c["min_hits"] or it["src"] == "layout"]

    def load_prior(self, rocks, craters):
        self.items = [it for it in self.items if it["src"] != "layout"]
        for o in list(rocks) + list(craters):
            self.items.append(dict(kind=o["kind"], x=o["x"], y=o["y"], r=o["r"], hits=99, miss=0, last_t=0.0, src="layout"))

    def save(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            json.dump([it for it in self.items if it["src"] != "layout" and not it.get("dyn")], f, indent=1)

    def load(self, path):
        if os.path.exists(path):
            with open(path) as f:
                self.items = [it for it in self.items if it["src"] == "layout"] + json.load(f)
            return True
        return False


# ---------------------------------------------------------------------------------------------- model specs and runners
class Spec:
    """Live view of one model's settings. The primary model ('rocks') lives at the top of `yolo.*`, the others in `yolo.models.<name>`;
    a model without its own device / imgsz / imgsz_cpu / every_s / torch_threads uses the shared value. Read on every use: sliders act at once."""
    SHARED = ("device", "imgsz", "imgsz_cpu", "every_s", "torch_threads", "half", "engine")

    def __init__(self, name, ycfg, own=None):
        self.name, self.y, self.own = name, ycfg, own
        self.primary = own is None

    def get(self, key, default=None):
        if self.primary:
            return self.y.get("rocks_enabled", True) if key == "enabled" else self.y.get(key, default)
        v = self.own.get(key)
        if v is None and key in self.SHARED:
            v = self.y.get(key)
        return default if v is None else v

    @property
    def role(self):
        return "hazard" if self.primary else str(self.own.get("role", "objects"))

    @property
    def src(self):
        return "yolo" if self.primary else "yolo:" + self.name

    @property
    def dynamic(self):
        return bool(self.get("dynamic", False))


class ModelRunner:
    """One model on its own thread: loads lazily (when first enabled), takes the newest job, runs the network, hands the result back.
    `inline=True` (tests) loads and runs inside submit(): deterministic."""

    def __init__(self, mgr, spec, inline=False):
        self.mgr, self.spec, self.name = mgr, spec, spec.name
        self.backend = None
        self.state = "off"             # off | loading | ok | error
        self.error = ""
        self.note = ""
        self.device, self.imgsz = "", 0
        self.ms, self.hz, self.n, self.n_dets = 0.0, 0.0, 0, 0
        self.last_submit = -1e9
        self.last_done = None
        self.inline = inline
        self._job = None
        self._cv = threading.Condition()
        self._run = True
        self._th = None
        self._busy = False

    # -------------------------------------------------------------- loading
    def _load(self):
        self.state = "loading"
        try:
            self.backend = self.mgr.backend_factory(self.spec)
            self.device = getattr(self.backend, "device", "") or ""
            self.imgsz = getattr(self.backend, "imgsz", 0)
            self.note = getattr(self.backend, "note", "") or ""
            self.state, self.error = "ok", ""
            names = getattr(self.backend, "names", None)
            self.mgr.log(f"YOLO model '{self.name}' loaded: {self.spec.get('model')} on {self.device or '?'}"
                         + (f" at {self.imgsz} px" if self.imgsz else "") + (f" (classes {list(names.values())[:12]})" if names else "")
                         + (f". {self.note}" if self.note else ""), "INFO", "yolo")
        except ImportError as e:
            self.state, self.error = "error", f"ultralytics / torch not installed ({e}). Install: pip install ultralytics"
            self.mgr.log(f"YOLO model '{self.name}' unavailable: {self.error}", "WARN", "yolo")
        except FileNotFoundError as e:
            self.state, self.error = "error", str(e)
            self.mgr.log(f"YOLO model '{self.name}' unavailable: {self.error}", "INFO" if self.spec.primary else "WARN", "yolo")
        except Exception as e:
            self.state, self.error = "error", f"{type(e).__name__}: {e}"
            self.mgr.log(f"YOLO model '{self.name}' failed to load: {self.error}", "ERROR", "yolo")

    def _ensure_started(self):
        if self.state != "off":
            return
        if self.inline:
            self._load()
        else:
            self.state = "loading"
            self._th = threading.Thread(target=self._loop, daemon=True, name="yolo-" + self.name)
            self._th.start()

    # -------------------------------------------------------------- job hand-over
    @property
    def usable(self):
        return self.state != "error"

    def wants(self, t):
        """Rate limit + switch: does this model want the frame captured at `t`?"""
        if not self.spec.get("enabled", True) or self._busy:
            return False
        if self.state == "error":
            return False
        return t - self.last_submit >= max(float(self.spec.get("every_s", 0.35)) - 1e-6, 0.0) or t < self.last_submit

    def submit(self, img, t, pose):
        self.last_submit = t
        self._ensure_started()
        if self.state == "error":
            return
        if self.inline:
            self._do((img, t, pose))
            return
        with self._cv:
            self._job = (img, t, pose)
            self._cv.notify()

    def _loop(self):
        self._load()
        while self._run:
            with self._cv:
                while self._run and self._job is None:
                    self._cv.wait(0.5)
                job, self._job = self._job, None
            if job is not None and self._run and self.state == "ok":
                self._do(job)

    def _do(self, job):
        img, t, pose = job
        self._busy = True
        t0 = time.perf_counter()
        try:
            raw = self.backend.detect(img, float(self.spec.get("conf", 0.4)))
            dets = self.mgr.classify(self.spec, raw)
        except Exception as e:                                    # a bad frame / inference error must not kill the thread
            self.error = f"{type(e).__name__}: {e}"
            self.mgr.log(f"YOLO '{self.name}' inference failed: {self.error}", "ERROR", "yolo")
            dets = []
        ms = (time.perf_counter() - t0) * 1000.0
        self.ms = ms if self.n == 0 else self.ms + 0.2 * (ms - self.ms)
        now = time.monotonic()
        if self.last_done is not None and now - self.last_done > 1e-3:
            self.hz += 0.3 * (1.0 / (now - self.last_done) - self.hz)
        self.last_done = now
        self.n += 1
        self.n_dets = len(dets)
        self.mgr._finish(self, t, pose, dets, ms)
        self._busy = False

    def close(self):
        self._run = False
        with self._cv:
            self._cv.notify_all()

    def status(self):
        s = self.spec
        state = self.state if s.get("enabled", True) else "off"
        return dict(name=self.name, role=s.role, enabled=bool(s.get("enabled", True)), model=s.get("model"), state=state, device=self.device,
                    imgsz=self.imgsz, ms=round(self.ms, 1), hz=round(self.hz, 1), n=self.n_dets, frames=self.n, conf=float(s.get("conf", 0.4)),
                    every_s=float(s.get("every_s", 0.35)), error=self.error, note=self.note,
                    problem=bool(self.state == "error" and s.get("enabled", True) and not (s.primary and "not found" in self.error)))


class SimRunner:
    """The simulated detector (ground truth projected into the image). Synchronous, no thread, no weights. Rate-limited like a model."""
    name = PRIMARY
    state = "ok"
    error = ""
    device = "sim"
    imgsz = 0
    ms, hz, n_dets, n = 0.0, 0.0, 0, 0
    usable = True
    inline = True

    def __init__(self, mgr, spec):
        self.mgr, self.spec = mgr, spec
        self.last_submit = -1e9

    def wants(self, t):
        return self.spec.get("enabled", True) and (t - self.last_submit >= float(self.spec.get("every_s", 0.35)) - 1e-6 or t < self.last_submit)

    def submit(self, img, t, pose, truth_detect=None):
        self.last_submit = t
        dets = truth_detect() if truth_detect else []
        self.n_dets = len(dets)
        self.n += 1
        self.mgr._finish(self, t, pose, dets, 0.0)

    def close(self):
        pass

    def status(self):
        return dict(name=self.name, role="hazard", enabled=True, model="(simulated: ground truth)", state="ok", device="sim", imgsz=0, ms=0.0,
                    hz=self.hz, n=self.n_dets, frames=self.n, conf=float(self.spec.get("conf", 0.45)), every_s=float(self.spec.get("every_s", 0.35)),
                    error="", note="", problem=False)


class YoloManager:
    """All detectors of one core. API used by the core / dashboard / self-test: submit() poll() integrate() footprint_points() models_status()
    recent_dets() close(); attributes map proj kind error fps last last_by.

    backend_factory(spec) -> object with detect(bgr, conf) -> [(class name, conf, box)] and optional device / imgsz / names / note
    (default: UltralyticsBackend); inline=True runs every model inside submit() (deterministic tests)."""

    def __init__(self, cfg, camera, log=None, backend_factory=None, inline=False):
        self.cfg, self.c = cfg, cfg["yolo"]
        self.log = log or (lambda *a, **k: None)
        self.proj = GroundProjector(cfg, camera)
        self.map = ObstacleMap(cfg)
        self.backend_factory = backend_factory or UltralyticsBackend
        self._real = backend_factory is None
        self.backend_kind = self.c["backend"]
        self.fps = 0.0
        self.last = dict(t=0.0, dets=[], disc=[], ms=0.0, pose=(0, 0, 0), model="")
        self.last_by = {}                    # model name -> its last result
        self._shown = {}                     # model name -> (t, dets): what the camera view labels
        self._lock = threading.Lock()
        self._results = []
        self._n = 0
        self._t0 = time.time()
        self.runners = {}
        if self.backend_kind == "sim":
            self.runners[PRIMARY] = SimRunner(self, Spec(PRIMARY, self.c))
        elif self.backend_kind == "ultralytics":
            self.runners[PRIMARY] = ModelRunner(self, Spec(PRIMARY, self.c), inline)
            for name, own in (self.c.get("models") or {}).items():
                if isinstance(own, dict):
                    self.runners[str(name)] = ModelRunner(self, Spec(str(name), self.c, own), inline)
        self._note_missing_package()

    # -------------------------------------------------------------- state
    def _note_missing_package(self):
        if self.backend_kind != "ultralytics" or not self._real:
            return
        if not _have_ultralytics():
            for r in self.runners.values():
                r.state, r.error = "error", "ultralytics is not installed. Install: pip install ultralytics"
            self.log("YOLO: ultralytics is not installed: detection is off (pip install ultralytics; CUDA torch: see USAGE.md)", "WARN", "yolo")

    @property
    def kind(self):
        if self.backend_kind == "sim":
            return "sim"
        if self.backend_kind == "none" or not any(r.usable for r in self.runners.values()):
            return "none"
        return "ultralytics"

    @property
    def error(self):
        if self.backend_kind == "none":
            return f"no model weights found (looked for {self.c['model']} and the entries of yolo.models)"
        if self.kind == "none":
            return "; ".join(f"{r.name}: {r.error}" for r in self.runners.values() if r.error) or "no model loaded"
        return "; ".join(f"{r.name}: {r.error}" for r in self.runners.values() if r.error and r.status()["problem"])

    def models_status(self):
        """One dict per model for the dashboard health panel: state (ok / loading / off / error), device, input size, ms per inference."""
        return [r.status() for r in self.runners.values()]

    def problems(self):
        """Plain-language problems of ENABLED models (missing package / weights / failed load) for the health panel."""
        return [f"YOLO '{s['name']}': {s['error']}" for s in self.models_status() if s["problem"]]

    def classify(self, spec, raw):
        """[(class name, conf, box)] -> [Detection] with the model's class map (per-model `class_map`, `unknown` policy, '*' wildcard)."""
        cm = spec.get("class_map") or {}
        unknown = spec.get("unknown", "ignore")
        out = []
        for name, conf, box in raw:
            k = map_class(name, cm, unknown)
            if k is None and spec.get("label_all", False):
                k = "label"
            if k:
                out.append(Detection(k, conf, box, str(name), spec.name))
        return out

    # -------------------------------------------------------------- submit / finish / poll
    def submit(self, image, t, pose, truth_detect=None):
        """Offer the frame captured at `t` to every model that wants it (switch on, rate limit passed, not busy). Never blocks."""
        if self.kind == "none":
            return
        shared = None
        for r in self.runners.values():
            if not r.wants(t):
                continue
            if isinstance(r, SimRunner):
                r.submit(None, t, tuple(pose), truth_detect)
                continue
            if shared is None and image is not None:
                shared = self._prep(image)                       # one copy, read-only for all models
            if shared is not None:
                r.submit(shared, t, tuple(pose))

    @staticmethod
    def _prep(img):
        if img.ndim == 2:
            import cv2
            return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        if img.shape[2] == 4:
            import cv2
            return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
        return img.copy()

    def _in_path(self, x, y, r):
        """An unknown object counts as an obstacle only when it is in the way: ahead, inside the rover's swept corridor plus a margin."""
        hw = self.cfg["robot"]["width_m"] / 2.0 + float(self.c.get("path_margin_m", 0.25)) + r
        return 0.0 < x < float(self.c.get("path_max_m", 2.5)) and abs(y) < hw

    def _hall_point(self, pd, d, arena_p):
        """(x, y) robot frame where a PERSON would stand if its feet were on the HALL floor, `arena_edge.platform_h_m` (null: `sim.platform_h_m`)
        below the arena floor; None for anything else or when the switch / height is off. A spectator behind a raised platform has its feet
        below the rim: projected onto the arena floor it lands about half as far away, INSIDE the walls. The core drops it when this point is
        outside the walls (core._yolo_poll)."""
        ae = self.cfg.get("arena_edge") or {}
        if not ae.get("hall_floor_people", True) or str(d.name or "").lower() not in {str(x).lower() for x in ae.get("people_labels", ["person"])}:
            return None
        h = ae.get("platform_h_m")
        h = float((self.cfg.get("sim") or {}).get("platform_h_m", 0.0) or 0.0) if h is None else float(h)
        if h <= 0.0 or getattr(pd, "cut", False):
            return None
        q = self.proj.project_disc(pd, self.c["nominal_r"], drop=h)
        return None if q is None else (q[0], q[1])

    def _finish(self, runner, t, pose, dets, ms):
        spec = runner.spec
        disc, talk = [], []
        for d in dets:
            pd = d if d.kind != "label" else Detection("unknown", d.conf, d.box, d.name, d.model)      # a label-only thing is placed like an object
            p = self.proj.project_disc(pd, self.c["nominal_r"])
            if p is None:
                continue
            rg = math.hypot(p[0], p[1])
            if rg > self.c["max_range_m"] or rg < self.c["min_range_m"]:
                continue
            dep = math.degrees(math.atan2(self.cfg["camera"]["z_m"], max(rg - self.cfg["camera"]["x_m"], 0.05)))
            if dep < self.c.get("min_depression_deg", 4.0):
                continue                                          # 1 px of box error = metres of range error out there
            hall = self._hall_point(pd, d, p)
            talk.append(dict(label=d.name or d.kind, kind=d.kind, x=p[0], y=p[1], conf=d.conf, cut=bool(getattr(pd, "cut", False))))     # everything seen: for the narrative
            kind = d.kind
            if kind == "label":
                continue
            if kind == "unknown":
                if not self._in_path(p[0], p[1], p[2]):
                    continue
                kind = "obstacle"
            disc.append(dict(kind=kind, x=p[0], y=p[1], r=p[2], conf=d.conf, box=d.box, label=d.name or kind, model=runner.name, cut=bool(getattr(pd, "cut", False)),
                             hall=hall, src=spec.src, conf_min=float(spec.get("conf", self.c["conf"])), dyn=bool(spec.dynamic and kind == "obstacle")))
        self._n += 1
        if time.time() - self._t0 > 3:
            self.fps, self._n, self._t0 = self._n / (time.time() - self._t0), 0, time.time()
        with self._lock:
            self._results.append(dict(t=t, pose=pose, dets=dets, disc=disc, seen=talk, ms=ms, model=runner.name))
            del self._results[:-12]

    def poll(self):
        """The oldest finished result (dict(t, pose, dets, disc, ms, model)) or None. Call until it returns None."""
        with self._lock:
            p = self._results.pop(0) if self._results else None
        if p:
            self.last = p
            self.last_by[p["model"]] = p
            self._shown[p["model"]] = (p["t"], p["dets"])
        return p

    def recent_dets_timed(self, t, max_age=1.5):
        """(capture time of the frame, detection) for every recent detection: the ground station draws a box on the frame it was found in."""
        out = []
        for tt, dets in list(self._shown.values()):
            if t - tt < max_age:
                out += [(tt, d) for d in dets]
        return out

    def recent_dets(self, t, max_age=1.5):
        """Detections of every model that are newer than max_age (camera time base): for the labels on the camera view."""
        out = []
        for tt, dets in list(self._shown.values()):
            if t - tt < max_age:
                out += dets
        return out

    def integrate(self, p, fov, pose=None, delta=None):
        """Put a finished result into the world ObstacleMap. `pose` = world pose NOW and `delta` = robot motion since the capture time
        (core.hist.delta): the discs (robot frame at capture) are moved to now first, like tag sightings. Without them the pose at capture
        stored in the result is used (simulator / tests). Returns the new landmarks as (kind, x, y, label)."""
        if pose is None:
            pose = p["pose"]
        x0, y0, th = pose
        c, s = math.cos(th), math.sin(th)
        seen, new = set(), []
        src = p["disc"][0]["src"] if p["disc"] else None
        for d in p["disc"]:
            if d["conf"] < d.get("conf_min", self.c["conf"]):
                continue
            rx, ry = d["x"], d["y"]
            if delta is not None:
                dx, dy, dth = delta
                cd, sd = math.cos(dth), math.sin(dth)
                ux, uy = rx - dx, ry - dy
                rx, ry = cd * ux + sd * uy, -sd * ux + cd * uy
            wx, wy = x0 + c * rx - s * ry, y0 + s * rx + c * ry
            if self.map.observe(d["kind"], wx, wy, d["r"], d["conf"], p["t"], d.get("src", "yolo"), d.get("label", ""), d.get("dyn", False)):
                new.append((d["kind"], wx, wy, d.get("label", d["kind"])))
            same = [i for i in self.map.items if i["kind"] == d["kind"]]
            if same:
                seen.add(id(min(same, key=lambda i: math.hypot(i["x"] - wx, i["y"] - wy))))
        runner = self.runners.get(p.get("model", PRIMARY))
        only = runner.spec.src if runner is not None else None
        self.map.mark_missed(pose, fov, self.c["max_range_m"], seen, only_src=only)
        return new

    @staticmethod
    def footprint_points(discs, n=10):
        """Ring points around each detected disc (robot frame) for the safety corridor."""
        pts = []
        for d in discs:
            a = np.linspace(0, 2 * math.pi, n, endpoint=False)
            pts.append(np.stack([d["x"] + (d["r"] + 0.03) * np.cos(a), d["y"] + (d["r"] + 0.03) * np.sin(a)], 1))
        return np.vstack(pts) if pts else np.zeros((0, 2))

    def close(self):
        for r in self.runners.values():
            r.close()
