"""Monocular depth (Depth Anything V2 Small) -> metric depth from the floor -> obstacle points: camera-only "pseudo-LiDAR".

Depth Anything gives RELATIVE inverse depth (disparity up to scale and shift). The floor fixes both: the camera height and pitch
are known, so every floor pixel's true depth is known from its image row. A robust fit  disp = a / Z + b  on the lower image rows
(where the floor is, minus outliers = things standing on it) gives a and b; then every pixel gets a metric depth, is lifted to 3D, and
points higher than `min_height_m` above the floor are obstacles. Per image column the nearest obstacle gives a scan (bearing, range),
like one LiDAR ring over the camera's field of view.

    md = MonoDepth(cfg_ai_monodepth, cam_height_m, pitch_deg)
    res = md.process(img_bgr, cam)        # dict(disp, depth, fit, scan=[(bearing, range)], points=(N, 2) robot-frame x, y, ms)

Optional and lazy like everything in autonomy/ai: no torch / transformers -> `error` says why, nothing raises.
"""
import math
import time

import numpy as np


class MonoDepth:
    def __init__(self, cfg=None, cam_height_m=0.2, pitch_deg=0.0, cam_x_m=0.0):
        c = cfg or {}
        self.name = c.get("model", "depth-anything/Depth-Anything-V2-Small-hf")
        self.h = float(cam_height_m)
        self.pitch = math.radians(float(pitch_deg))            # positive down (project convention)
        self.cam_x = float(cam_x_m)
        self.floor_frac = float(c.get("floor_rows_frac", 0.30))   # the lowest rows used for the floor fit
        self.min_h = float(c.get("min_height_m", 0.06))
        self.max_r = float(c.get("max_range_m", 5.0))
        self.fit_hold_s = float(c.get("fit_hold_s", 2.0))
        self.m = self.proc = None
        self.error = ""
        self.ms = 0.0

    # ------------------------------------------------------------------ model
    def _load(self):
        if self.m is not None or self.error:
            return
        try:
            import torch
            from transformers import AutoImageProcessor, AutoModelForDepthEstimation
            self.dev = "cuda" if torch.cuda.is_available() else "cpu"
            self.dtype = torch.float16 if self.dev == "cuda" else torch.float32
            self.proc = AutoImageProcessor.from_pretrained(self.name)
            self.m = AutoModelForDepthEstimation.from_pretrained(self.name, dtype=self.dtype).to(self.dev).eval()
        except Exception as e:
            self.error = f"{type(e).__name__}: {str(e)[:200]}"

    def disparity(self, img_bgr):
        """Relative inverse depth, same size as the image (bigger = nearer), or None."""
        self._load()
        if self.m is None:
            return None
        import cv2
        import torch
        rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)
        inp = self.proc(images=rgb, return_tensors="pt").to(self.dev, self.dtype)
        with torch.inference_mode():
            out = self.m(**inp).predicted_depth
        return torch.nn.functional.interpolate(out[:, None].float(), size=rgb.shape[:2], mode="bilinear")[0, 0].cpu().numpy()

    # ------------------------------------------------------------------ geometry
    def _rays(self, cam, H, W):
        """Unit-depth rays for every pixel in a level camera frame: forward f, left l, up u (pitch applied). Cached per size / camera rev."""
        key = (H, W, id(cam), getattr(cam, "rev", 0), self.pitch)
        if getattr(self, "_rkey", None) == key:
            return self._rcache
        self._rkey, self._rcache = key, self._rays_calc(cam, H, W)
        return self._rcache

    def _rays_calc(self, cam, H, W):
        us, vs = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
        if hasattr(cam, "normalize"):
            xn, yn = cam.normalize(us.ravel(), vs.ravel())
            xn, yn = np.asarray(xn).reshape(H, W), np.asarray(yn).reshape(H, W)
        else:
            fx, cx, cy = cam
            xn, yn = (us - cx) / fx, (vs - cy) / fx
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        f = cp - yn * sp                    # optical axis tilted down by pitch; image y points down
        u = -sp - yn * cp
        l = -xn
        return f, l, u

    def floor_depth(self, f, u):
        """Optical-axis depth Z of the floor for every pixel (inf above the horizon)."""
        with np.errstate(divide="ignore", invalid="ignore"):
            t = np.where(u < -1e-4, self.h / -u, np.inf)        # ray parameter to the floor (camera ray scaled to Z=1)
        return t

    def process(self, img_bgr, cam, disp=None):
        t0 = time.perf_counter()
        if disp is None:
            disp = self.disparity(img_bgr)
        if disp is None:
            return dict(error=self.error)
        H, W = disp.shape
        f, l, u = self._rays(cam, H, W)
        zf = self.floor_depth(f, u)
        rows = slice(int(H * (1.0 - self.floor_frac)), H)
        m = np.isfinite(zf[rows]) & (zf[rows] < 8.0)
        x = 1.0 / zf[rows][m]
        y = disp[rows][m]
        keep = np.ones_like(x, bool)
        a = b = None
        for _ in range(4):                                       # robust LSQ: disp = a * (1/Z) + b on the floor rows
            if keep.sum() < 50:
                break
            A = np.stack([x[keep], np.ones(keep.sum())], 1)
            a, b = np.linalg.lstsq(A, y[keep], rcond=None)[0]
            r = y - (a * x + b)
            s = 1.4826 * np.median(np.abs(r[keep])) + 1e-6
            keep = np.abs(r) < 2.5 * s
        if a is None or a <= 0:
            # close to a wall / board the lower rows are not floor: reuse the last good fit for a short while (the relative depth
            # of one model on one scene keeps roughly the same scale), else report no fit
            last = getattr(self, "_last_fit", None)
            if last is None or time.perf_counter() - last[2] > float(self.fit_hold_s):
                return dict(error="floor fit failed (no floor in the lower image rows?)", disp=disp)
            a, b = last[0], last[1]
            keep = np.zeros(1, bool)
        else:
            self._last_fit = (float(a), float(b), time.perf_counter())
        with np.errstate(divide="ignore", invalid="ignore"):
            Z = np.where(disp - b > 1e-6, a / (disp - b), np.inf)
        Z = np.minimum(Z, 50.0)
        X, Y, U = f * Z, l * Z, u * Z                             # forward, left, up from the camera
        hgt = self.h + U
        obst = (hgt > self.min_h) & (X > 0.1) & (np.hypot(X, Y) < self.max_r) & (hgt < 1.5)
        bear = np.arctan2(Y, X)
        rng = np.hypot(X + self.cam_x, Y)
        scan = []
        for c in range(0, W, 4):                                  # one ray per 4 columns, nearest obstacle in the column
            col = obst[:, c]
            if col.any():
                k = np.argmin(np.where(col, rng[:, c], np.inf))
                scan.append((float(bear[k, c]), float(rng[k, c])))
            else:
                scan.append((float(np.arctan2(l[H // 2, c], f[H // 2, c])), None))
        pts = np.stack([X[obst] + self.cam_x, Y[obst]], 1) if obst.any() else np.zeros((0, 2))
        self.ms = (time.perf_counter() - t0) * 1000.0
        return dict(disp=disp, depth=Z, fit=(float(a), float(b), int(keep.sum())), scan=scan, points=pts, ms=self.ms, error="")


class MonoDepthRunner:
    """Runs MonoDepth off the control loop: a thread on hardware (latest frame wins, never waits), inline in the simulators with the
    result released after its measured latency x latency_scale of sim time (like the VLM advisor). poll() -> [(t_capture, pts)] with pts
    = (N, 2) robot-frame obstacle points AT THE CAPTURE TIME, one per image column (nearest obstacle), for the safety corridor and the map."""

    def __init__(self, cfg, cam, cam_cfg, log=None, lockstep=False):
        import threading
        from collections import deque
        self.c = cfg
        self.cam = cam
        self.md = MonoDepth(cfg, cam_height_m=float(cam_cfg.get("z_m", 0.2)), pitch_deg=float(cam_cfg.get("pitch_deg", 0.0)),
                            cam_x_m=float(cam_cfg.get("x_m", 0.0)))
        self.log = log or (lambda *a, **k: None)
        self.lockstep = bool(lockstep)
        self.every = float(cfg.get("every_s", 0.3))
        self.last_t = -1e9
        self.ready = deque()
        self.lock = threading.Lock()
        self.ev = threading.Event()
        self.job = None
        self.busy = self.stop = False
        self.n = 0
        self.ms = deque(maxlen=30)
        self.last = None
        # the model load takes seconds (minutes on a first download): never inside the control loop. Frames are skipped until it is ready.
        self.loaded = False
        threading.Thread(target=self._load, daemon=True, name="monodepth-load").start()
        if not self.lockstep:
            self.th = threading.Thread(target=self._loop, daemon=True, name="monodepth")
            self.th.start()

    def _load(self):
        t0 = time.perf_counter()
        self.md._load()
        self.loaded = self.md.m is not None
        if self.loaded:
            self.log(f"mono depth model loaded in {time.perf_counter() - t0:.1f} s ({self.md.name}, {self.md.dev})", "INFO", "ai")
        else:
            self.log(f"mono depth unavailable: {self.md.error}", "WARN", "ai")

    def submit(self, img, t, t_now):
        if img is None or not self.loaded or self.busy or t_now - self.last_t < self.every or self.md.error:
            return False
        self.last_t = t_now
        if self.lockstep:
            self._run(img, t, t_now)
            return True
        with self.lock:
            self.job = (img.copy(), t, t_now)
        self.busy = True
        self.ev.set()
        return True

    def _loop(self):
        while not self.stop:
            self.ev.wait(0.5)
            self.ev.clear()
            with self.lock:
                job, self.job = self.job, None
            if job is None:
                continue
            try:
                self._run(*job)
            except Exception as e:                     # never kill the thread: report and go on
                self.md.error = self.md.error or f"{type(e).__name__}: {e}"
            finally:
                self.busy = False

    def _run(self, img, t, t_now):
        w0 = time.perf_counter()
        res = self.md.process(img, self.cam)
        ms = (time.perf_counter() - w0) * 1000.0
        if res.get("error"):
            self.log(f"mono depth: {res['error']}", "WARN", "ai")
            return
        pts = np.array([(r * math.cos(b), r * math.sin(b)) for b, r in res["scan"] if r is not None]).reshape(-1, 2)
        self.n += 1
        self.ms.append(ms)
        t_ready = (t_now + ms / 1000.0 * float(self.c.get("latency_scale", 1.0))) if self.lockstep else t_now
        self.last = dict(t=t, n=len(pts), near=round(float(np.hypot(pts[:, 0], pts[:, 1]).min()), 2) if len(pts) else None, ms=round(ms))
        with self.lock:
            self.ready.append((t_ready, t, pts))

    def poll(self, t_now):
        out = []
        with self.lock:
            while self.ready and (not self.lockstep or self.ready[0][0] <= t_now):
                _, t, pts = self.ready.popleft()
                out.append((t, pts))
        return out

    def status(self):
        ms = sorted(self.ms)
        return dict(model=self.md.name, loaded=self.loaded, error=self.md.error, runs=self.n, ms_p50=round(ms[len(ms) // 2]) if ms else None,
                    last=self.last, lockstep=self.lockstep)

    def close(self):
        self.stop = True
        self.ev.set()
