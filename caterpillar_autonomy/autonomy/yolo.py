"""YOLO obstacle / crater detection -> ground-plane landmarks.

Pipeline:  image --(YOLO backend)--> boxes --(GroundProjector)--> robot-frame discs --(pose)--> world ObstacleMap
Backends:  'ultralytics' (real, needs `pip install ultralytics` and your trained .pt/.onnx weights)
           'sim'         (ground-truth obstacles projected into the image: tests the whole pipeline with no weights)
           'none'
The detector runs in a background thread (YOLO is slow on a laptop CPU); results carry the pose they were taken at.
Calibration: GroundProjector.calibrate_pitch(v_px, true_forward_m) from one object at a tape-measured distance.
"""
import json
import math
import os
import threading
import time

import numpy as np

KINDS = ("rock", "crater")


class Detection:
    __slots__ = ("kind", "conf", "box", "name")

    def __init__(self, kind, conf, box, name=""):
        self.kind, self.conf, self.box, self.name = kind, float(conf), tuple(float(b) for b in box), name


class GroundProjector:
    """Pixel -> point on the floor (robot frame), from camera height, pitch (+ = down) and intrinsics."""

    def __init__(self, cfg, cam):
        self.cfg, self.cam = cfg, cam

    @property
    def geom(self):
        c = self.cfg["camera"]
        return c["x_m"], c["y_m"], c["z_m"], math.radians(c["pitch_deg"])

    def ground_point(self, u, v):
        cam = self.cam
        cx_, cy_, cz_, th = self.geom
        xc, yc = (u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy
        fwd = math.cos(th) - yc * math.sin(th)
        down = math.sin(th) + yc * math.cos(th)
        if down < 1e-3:
            return None
        t = cz_ / down
        return fwd * t + cx_, -xc * t + cy_

    def calibrate_pitch(self, v_px, true_forward_m):
        """Pitch (deg, + = down) that makes pixel row v_px land true_forward_m ahead of the robot origin."""
        cam = self.cam
        cx_, cy_, cz_, _ = self.geom
        ang = math.atan2(cz_, max(true_forward_m - cx_, 0.05))        # depression angle of the ray
        return math.degrees(ang - math.atan2(v_px - cam.cy, cam.fy))

    def project_disc(self, det, nominal):
        """Detection box -> (x, y, r) in the robot frame (None if above the horizon)."""
        x1, y1, x2, y2 = det.box
        r0 = nominal.get(det.kind, 0.15)
        if det.kind == "rock":
            g = self.ground_point((x1 + x2) / 2, y2)              # where the rock meets the floor (near edge)
            if g is None:
                return None
            d = math.hypot(*g) or 1e-3
            x, y = g[0] + g[0] / d * r0, g[1] + g[1] / d * r0     # centre is one radius farther
        else:
            g = self.ground_point((x1 + x2) / 2, y1 + 0.65 * (y2 - y1))
            if g is None:
                return None
            x, y = g
        rng = math.hypot(x, y)
        r_px = max(r0, 0.5 * (x2 - x1) * rng / self.cam.fx)         # apparent width at that range
        return x, y, float(np.clip(r_px, 0.5 * r0, 2.0 * r0))


class UltralyticsBackend:
    def __init__(self, c):
        from ultralytics import YOLO                                # optional dependency
        self.m = YOLO(c["model"])
        self.c = c
        self.names = self.m.names

    def detect(self, bgr):
        res = self.m.predict(bgr, conf=self.c["conf"], imgsz=self.c["imgsz"], device=self.c.get("device") or None, verbose=False)[0]
        out = []
        for b in res.boxes:
            name = self.names[int(b.cls)]
            kind = self.c["class_map"].get(name)
            if kind:
                out.append(Detection(kind, float(b.conf), b.xyxy[0].tolist(), name))
        return out


class ObstacleMap:
    """World-frame rocks and craters seen by YOLO / depth (and the layout prior), merged by proximity."""

    def __init__(self, cfg):
        self.c = cfg["yolo"]
        self.items = []              # dict(kind,x,y,r,hits,miss,last_t,src)

    def observe(self, kind, x, y, r, conf, t, src="yolo"):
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
            self.items.append(dict(kind=kind, x=float(x), y=float(y), r=float(r), hits=1, miss=0, last_t=t, src=src))
            return True
        if best["src"] != "layout":                               # layout prior positions are moved only in Setup
            n = min(best["hits"], 20)
            w = 1.0 / (n + 1)
            best["x"] += w * (x - best["x"])
            best["y"] += w * (y - best["y"])
            best["r"] += w * (r - best["r"])
        best["hits"] += 1
        best["miss"] = max(0, best["miss"] - 1)
        best["last_t"] = t
        return False

    def mark_missed(self, pose, fov, max_range, seen_ids):
        """Landmarks that SHOULD be in view but were not detected collect misses (moved rocks / false positives)."""
        for it in list(self.items):
            if id(it) in seen_ids or it["src"] == "layout":
                continue
            dx, dy = it["x"] - pose[0], it["y"] - pose[1]
            rng = math.hypot(dx, dy)
            ang = (math.atan2(dy, dx) - pose[2] + math.pi) % (2 * math.pi) - math.pi
            if 0.6 < rng < max_range and abs(ang) < fov * 0.35:
                it["miss"] += 1
                if it["miss"] > 4 + 2 * it["hits"]:
                    self.items.remove(it)

    def confirmed(self):
        return [it for it in self.items if it["hits"] >= self.c["min_hits"] or it["src"] == "layout"]

    def load_prior(self, rocks, craters):
        self.items = [it for it in self.items if it["src"] != "layout"]
        for o in list(rocks) + list(craters):
            self.items.append(dict(kind=o["kind"], x=o["x"], y=o["y"], r=o["r"], hits=99, miss=0, last_t=0.0, src="layout"))

    def save(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            json.dump([it for it in self.items if it["src"] != "layout"], f, indent=1)

    def load(self, path):
        if os.path.exists(path):
            with open(path) as f:
                self.items = [it for it in self.items if it["src"] == "layout"] + json.load(f)
            return True
        return False


class YoloManager:
    def __init__(self, cfg, camera, log=None):
        self.cfg, self.c = cfg, cfg["yolo"]
        self.log = log or (lambda *a, **k: None)
        self.proj = GroundProjector(cfg, camera)
        self.map = ObstacleMap(cfg)
        self.backend = None
        self.kind = self.c["backend"]
        self.error = ""
        self.last = dict(t=0.0, dets=[], disc=[], ms=0.0, pose=(0, 0, 0))
        self.fps = 0.0
        self._busy = False
        self._lock = threading.Lock()
        self._pending = None
        self._n = 0
        self._t0 = time.time()
        if self.kind == "ultralytics":
            try:
                self.backend = UltralyticsBackend(self.c)
                self.log(f"YOLO model loaded: {self.c['model']} classes={list(self.backend.names.values())}", "INFO", "yolo")
            except Exception as e:
                self.error = f"{type(e).__name__}: {e}"
                self.kind = "none"
                self.log(f"YOLO unavailable ({self.error}); detection disabled", "ERROR", "yolo")
        elif self.kind == "none":
            self.error = f"no model at {self.c['model']} (train one, or set yolo.backend)"

    def submit(self, image, t, pose, truth_detect=None):
        """Queue an image. The sim backend calls `truth_detect()` synchronously instead of running a network."""
        if self.kind == "none" or self._busy:
            return
        if self.kind == "sim":
            self._finish(t, pose, truth_detect() if truth_detect else [], 0.0)
            return
        self._busy = True
        threading.Thread(target=self._run, args=(image.copy(), t, tuple(pose)), daemon=True, name="yolo").start()

    def _run(self, img, t, pose):
        t0 = time.time()
        try:
            if img.ndim == 2:
                import cv2
                img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            elif img.shape[2] == 4:
                import cv2
                img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
            dets = self.backend.detect(img)
        except Exception as e:
            self.error = f"{type(e).__name__}: {e}"
            self.log(f"YOLO inference failed: {self.error}", "ERROR", "yolo")
            dets = []
        self._finish(t, pose, dets, (time.time() - t0) * 1000.0)
        self._busy = False

    def _finish(self, t, pose, dets, ms):
        disc = []
        for d in dets:
            p = self.proj.project_disc(d, self.c["nominal_r"])
            if p is None:
                continue
            rg = math.hypot(p[0], p[1])
            if rg > self.c["max_range_m"] or rg < self.c["min_range_m"]:
                continue
            dep = math.degrees(math.atan2(self.cfg["camera"]["z_m"], max(rg - self.cfg["camera"]["x_m"], 0.05)))
            if dep < self.c.get("min_depression_deg", 4.0):
                continue                                          # 1 px of box error = metres of range error out there
            disc.append(dict(kind=d.kind, x=p[0], y=p[1], r=p[2], conf=d.conf, box=d.box))
        self._n += 1
        if time.time() - self._t0 > 3:
            self.fps, self._n, self._t0 = self._n / (time.time() - self._t0), 0, time.time()
        with self._lock:
            self._pending = dict(t=t, pose=pose, dets=dets, disc=disc, ms=ms)

    def poll(self):
        with self._lock:
            p, self._pending = self._pending, None
        if p:
            self.last = p
        return p

    def integrate(self, p, fov):
        """Put a finished detection result into the world ObstacleMap using the pose at capture time."""
        x0, y0, th = p["pose"]
        c, s = math.cos(th), math.sin(th)
        seen, new = set(), []
        for d in p["disc"]:
            if d["conf"] < self.c["conf"]:
                continue
            wx, wy = x0 + c * d["x"] - s * d["y"], y0 + s * d["x"] + c * d["y"]
            if self.map.observe(d["kind"], wx, wy, d["r"], d["conf"], p["t"]):
                new.append((d["kind"], wx, wy))
            same = [i for i in self.map.items if i["kind"] == d["kind"]]
            if same:
                seen.add(id(min(same, key=lambda i: math.hypot(i["x"] - wx, i["y"] - wy))))
        self.map.mark_missed(p["pose"], fov, self.c["max_range_m"], seen)
        return new

    @staticmethod
    def footprint_points(discs, n=10):
        """Ring points around each detected disc (robot frame) for the safety corridor."""
        pts = []
        for d in discs:
            a = np.linspace(0, 2 * math.pi, n, endpoint=False)
            pts.append(np.stack([d["x"] + (d["r"] + 0.03) * np.cos(a), d["y"] + (d["r"] + 0.03) * np.sin(a)], 1))
        return np.vstack(pts) if pts else np.zeros((0, 2))
