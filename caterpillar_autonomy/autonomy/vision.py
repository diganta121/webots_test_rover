"""AprilTag detection. Two modes (vision.pass_mode):
  fallback  one tuned pass first, extra preprocessing passes only on a miss (review item 9)
  all       EVERY pass (vision.passes: gray, clahe, sharpen, morph, gamma, ...) on every search, concurrently in a thread pool (the C detector
            and OpenCV release the GIL, each pass has its own detector object); detections are merged by tag id (best margin / lowest pose
            error wins, the number of passes that agree is the confidence). ROI tracking works as before: the passes run on the crops.

Pose convention for both backends: tag frame x right, y down, z INTO the tag (apriltag3 convention),
camera frame x right, y down, z forward.  The outward tag normal in camera coordinates is -R[:, 2].
"""
import math
import os
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import yaml

from .mathutil import wrap
from .types import TagObs

_ARUCO_DICTS = {"tag36h11": "DICT_APRILTAG_36h11", "tag25h9": "DICT_APRILTAG_25h9",
                "tag16h5": "DICT_APRILTAG_16h5", "tagStandard41h12": "DICT_APRILTAG_36h11"}


class CameraModel:
    """THE camera model (pinhole + optional distortion). One object per core: the tag detector, ground VO, camera gyro, YOLO ground
    projection, coverage map, navigator FOV and the dashboard overlay all read it, so a change (hfov slider, calibration step,
    image size) is made IN PLACE (copy_from / resize_to) and bumps `rev`; derived scaled copies re-sync on `rev`."""

    def __init__(self, width, height, fx, fy, cx, cy, dist=None):
        self.width, self.height = int(width), int(height)
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.dist = np.zeros(5) if dist is None else np.asarray(dist, float)
        self.note = ""
        self.rev = 0

    def copy_from(self, o):
        self.width, self.height, self.fx, self.fy, self.cx, self.cy = o.width, o.height, o.fx, o.fy, o.cx, o.cy
        self.dist, self.note = o.dist.copy(), o.note
        self.rev += 1

    def resize_to(self, w, h, hfov=None):
        """The camera delivers a w x h image: same aspect = scale the intrinsics, else keep the horizontal field of view."""
        hfov = hfov or self.hfov
        if abs(w / h - self.width / self.height) < 0.01 and self.width:
            k = w / self.width
            self.fx, self.fy, self.cx, self.cy = self.fx * k, self.fy * k, self.cx * k, self.cy * k
        else:
            self.fx = self.fy = (w / 2.0) / math.tan(hfov / 2.0)
            self.cx, self.cy = w / 2.0, h / 2.0
        self.width, self.height = int(w), int(h)
        self.rev += 1

    @property
    def distorted(self):
        return bool(np.any(self.dist))

    def normalize(self, u, v):
        """Pixel(s) -> (x, y) of the normalised camera ray (x right, y down, z = 1), lens distortion removed when the model has any.
        Scalars give floats, arrays give arrays. Every pixel -> ray conversion (ground VO, camera gyro, YOLO ground point) goes through here."""
        if not self.distorted:
            return (u - self.cx) / self.fx, (v - self.cy) / self.fy
        ua, va = np.asarray(u, float), np.asarray(v, float)
        pts = np.stack([ua.ravel(), va.ravel()], 1).reshape(-1, 1, 2)
        und = cv2.undistortPoints(pts, self.K, self.dist).reshape(-1, 2)
        x, y = und[:, 0].reshape(ua.shape), und[:, 1].reshape(ua.shape)
        return (float(x), float(y)) if ua.ndim == 0 else (x, y)

    def undistort_maps(self):
        """cv2.remap maps that turn a distorted image into the ideal pinhole image of this model (None if there is no distortion)."""
        if not self.distorted:
            return None
        return cv2.initUndistortRectifyMap(self.K, self.dist, None, self.K, (self.width, self.height), cv2.CV_16SC2)

    @property
    def K(self):
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])

    @property
    def hfov(self):
        return 2.0 * math.atan2(self.width / 2.0, self.fx)

    @property
    def vfov(self):
        return 2.0 * math.atan2(self.height / 2.0, self.fy)

    @classmethod
    def from_fov(cls, width, height, hfov):
        f = (width / 2.0) / math.tan(hfov / 2.0)
        return cls(width, height, f, f, width / 2.0, height / 2.0)

    @classmethod
    def from_config(cls, cfg, root=None):
        cam = cfg["camera"]
        f = cam.get("calibration_file")
        if f:
            p = f if os.path.isabs(f) else os.path.join(root or ".", f)
            try:
                with open(p) as fh:
                    d = yaml.safe_load(fh)
                m = cls(d["width"], d["height"], d["fx"], d["fy"], d["cx"], d["cy"], d.get("dist"))
                W, H = int(cam["width"]), int(cam["height"])
                if (W, H) != (m.width, m.height):
                    if abs(W / H - m.width / m.height) > 0.01:
                        # a different aspect ratio usually means a different sensor crop: the file does not apply
                        c = cls.from_fov(W, H, cam["hfov_rad"])
                        c.note = f"calibration {m.width}x{m.height} does not match {W}x{H} (aspect): using hfov"
                        return c
                    k = W / m.width                         # same aspect: intrinsics scale with the resolution
                    m = cls(W, H, m.fx * k, m.fy * k, m.cx * k, m.cy * k, m.dist)
                m.note = f"calibrated ({os.path.basename(p)})"
                return m
            except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as e:
                c = cls.from_fov(cam["width"], cam["height"], cam["hfov_rad"])
                c.note = f"calibration file unusable ({e!r}): using hfov"
                return c
        c = cls.from_fov(cam["width"], cam["height"], cam["hfov_rad"])
        c.note = "not calibrated: intrinsics guessed from camera.hfov_rad"
        return c

    def scaled(self, k):
        """The same camera at a different image scale (k = 0.5 for a half-size image)."""
        return CameraModel(round(self.width * k), round(self.height * k), self.fx * k, self.fy * k, self.cx * k, self.cy * k, self.dist)


def ground_to_pixel(cam, cc, f, l):
    """Floor point (f forward, l left, metres, robot frame) -> image pixel with THE camera model (hfov / calibration) and the camera
    mount (camera.x_m, y_m, z_m, pitch_deg + = down, yaw_deg). None when it is behind the camera. Used by the dashboard overlay."""
    th = math.radians(cc.get("pitch_deg", 0.0))
    yo = math.radians(cc.get("yaw_deg", 0.0))
    dx, dy = f - cc["x_m"], l - cc["y_m"]
    f2, l2 = math.cos(-yo) * dx - math.sin(-yo) * dy, math.sin(-yo) * dx + math.cos(-yo) * dy
    z = cc["z_m"]
    zc = f2 * math.cos(th) + z * math.sin(th)
    if zc < 0.05:
        return None
    xc, yc = -l2 / zc, (-f2 * math.sin(th) + z * math.cos(th)) / zc
    return cam.cx + cam.fx * xc, cam.cy + cam.fy * yc


def to_gray(img):
    if img.ndim == 2:
        return img
    if img.shape[2] == 4:
        return cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY)
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def _gamma_lut(g):
    return np.array([((i / 255.0) ** g) * 255.0 for i in range(256)], np.uint8)


_LUTS = {"gamma": _gamma_lut(0.6), "dark": _gamma_lut(1.7)}       # gamma < 1 lifts shadows, > 1 tames an over-exposed (washed-out) tag
PASS_NAMES = ("gray", "clahe", "sharpen", "morph", "gamma", "bright", "dark", "adaptive")


def _pass_image(gray, name):
    if name == "gray":
        return gray
    if name == "morph":                       # edge cleaning: median + open / close removes salt-and-pepper and ragged module corners
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        return cv2.morphologyEx(cv2.morphologyEx(cv2.medianBlur(gray, 3), cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)
    if name in _LUTS:
        return cv2.LUT(gray, _LUTS[name])
    if name == "clahe":
        return cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8)).apply(gray)
    if name == "sharpen":
        blur = cv2.GaussianBlur(gray, (0, 0), 1.5)
        return cv2.addWeighted(gray, 1.8, blur, -0.8, 0)
    if name == "bright":
        return cv2.convertScaleAbs(gray, alpha=1.4, beta=25)
    if name == "adaptive":
        return cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 31, 7)
    raise ValueError(name)


class _Raw:
    __slots__ = ("id", "R", "t", "center", "quality", "err", "size_px", "corners", "passes")

    def __init__(self, id, R, t, center, quality, err, size_px=0.0, corners=()):
        self.id, self.R, self.t, self.center, self.quality, self.err = id, R, np.asarray(t, float).reshape(3), center, quality, err
        self.size_px = size_px
        self.corners = corners
        self.passes = ()                  # names of the passes that found this tag (the winner first); filled by merge_detections


def merge_detections(results):
    """results: [(pass name, [_Raw])] -> {tag id: _Raw}. Per id the BEST detection wins: the highest decision margin, but within 10 % of it the
    lowest pose error (a slightly lower margin with a clearly smaller reprojection error is the better measurement). The winner carries
    `passes` = the names of every pass that found the same tag at (about) the same place, winner first: len(passes) is the confidence."""
    by_id = {}
    for name, dets in results:
        for r in dets:
            by_id.setdefault(r.id, []).append((name, r))
    out = {}
    for tid, lst in by_id.items():
        qmax = max(r.quality for _, r in lst)
        near = [(n, r) for n, r in lst if r.quality >= 0.9 * qmax]
        wn, win = min(near, key=lambda a: (a[1].err, -a[1].quality))
        tol = max(8.0, 0.4 * win.size_px)
        agree = [wn] + [n for n, r in lst if n != wn and math.hypot(r.center[0] - win.center[0], r.center[1] - win.center[1]) <= tol]
        win.passes = tuple(agree)
        out[tid] = win
    return out


class TagDetector:
    def __init__(self, cfg, camera):
        self.cfg, self.cam = cfg, camera
        v = cfg["vision"]
        self.fallback = list(v.get("fallback_passes", []))
        self.backend = None
        want = v.get("backend", "auto")
        self.nthreads = int(v.get("nthreads", 2))
        self.decimate = float(v.get("quad_decimate", 1.0))
        self._pupils = {}                 # quad_decimate -> pupil_apriltags.Detector (a tracked tag is searched with its own decimation)
        if want in ("auto", "pupil_apriltags"):
            try:
                from .pupil_safe import Detector          # the package's own class can end the program with a segmentation fault
                self._Detector = Detector
                self._pupil = self._get_pupil(self.decimate)
                self.backend = "pupil_apriltags"
            except Exception:
                if want == "pupil_apriltags":
                    raise
        if self.backend is None:
            d = getattr(cv2.aruco, _ARUCO_DICTS.get(v["family"], "DICT_APRILTAG_36h11"))
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._aruco = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(d), params)
            self.backend = "aruco"
        self.last_pass = "gray"
        self._last_fallback = -99
        self._fb_i = 0
        self._und = (None, None)          # (camera rev, maps): lens-distortion removal on the gray image when the model has distortion
        self.track = {}                   # tag id -> (centre_px, size_px, frame_no): where to look first (ROI tracking)
        self.frame_no = 0
        self.roi_hits = 0
        self.prof = {}                    # ms of the parts of the last observe(): gray, full, roi, fallback
        self._pass_dets = {}              # (pass name, decimation) -> its own detector object (a detector is not safe to share between threads)
        self._pool = None                 # thread pool of the multi-pass mode
        self._pool_n = 0
        self.pass_stats = {}              # pass name -> dict(frames, hits, wins, ms): the dashboard shows the hit counts
        self.agree_last = {}              # tag id -> how many passes found it in the last search

    @property
    def size(self):
        """The printed tag (black square) edge in metres: read live, so the slider / self-test act at once."""
        return float(self.cfg["vision"]["tag_size_m"])

    def _get_pupil(self, dec):
        dec = float(dec)
        d = self._pupils.get(dec)
        if d is None:
            d = self._pupils[dec] = self._Detector(families=self.cfg["vision"]["family"], nthreads=self.nthreads, quad_decimate=dec,
                                                   quad_sigma=0.0, refine_edges=1, decode_sharpening=0.25)
        return d

    # ---------------------------------------------------------- multi-pass
    def pass_list(self):
        """The preprocessing passes of the multi-pass mode (vision.passes, unknown names dropped; 'gray' is always first)."""
        names = [n for n in self.cfg["vision"].get("passes", ["gray", "clahe", "sharpen", "morph", "gamma"]) if n in PASS_NAMES]
        if "gray" in names:
            names.remove("gray")
        return ["gray"] + names

    @property
    def multi(self):
        return str(self.cfg["vision"].get("pass_mode", "fallback")).lower() == "all"

    def _detector_for(self, name, dec):
        """The detector object of one pass (created on first use): pupil detectors take the per-pass thread count vision.pass_nthreads."""
        key = (name, float(dec))
        d = self._pass_dets.get(key)
        if d is None:
            if self.backend == "pupil_apriltags":
                v = self.cfg["vision"]
                d = self._Detector(families=v["family"], nthreads=max(int(v.get("pass_nthreads", 1)), 1), quad_decimate=float(dec),
                                   quad_sigma=0.0, refine_edges=1, decode_sharpening=0.25)
            else:
                p = cv2.aruco.DetectorParameters()
                p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
                dd = getattr(cv2.aruco, _ARUCO_DICTS.get(self.cfg["vision"]["family"], "DICT_APRILTAG_36h11"))
                d = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(dd), p)
            self._pass_dets[key] = d
        return d

    def _detect_multi(self, src, off=(0, 0), fine=False, dec=None):
        """Every pass of pass_list() on `src` at once; returns the merged {id: _Raw}. The first pass runs on the calling thread, the rest in the pool."""
        names = self.pass_list()
        if dec is None:
            dec = 1.0 if fine else self.decimate
        pc = time.perf_counter

        def job(name):
            t0 = pc()
            img = _pass_image(src, name)
            r = self._detect(img, off, fine, dec, det=self._detector_for(name, dec))
            return name, r, (pc() - t0) * 1000.0
        if len(names) > 1:
            if self._pool is None or self._pool_n != len(names):
                if self._pool is not None:
                    self._pool.shutdown(wait=False)
                self._pool = ThreadPoolExecutor(max_workers=len(names) - 1, thread_name_prefix="tagpass")
                self._pool_n = len(names)
            futs = [self._pool.submit(job, n) for n in names[1:]]
            res = [job(names[0])] + [f.result() for f in futs]
        else:
            res = [job(names[0])]
        merged = merge_detections([(n, r) for n, r, _ in res])
        for n, r, ms in res:
            st = self.pass_stats.setdefault(n, dict(frames=0, hits=0, wins=0, ms=0.0))
            st["frames"] += 1
            st["hits"] += len(r)
            st["ms"] += 0.1 * (ms - st["ms"]) if st["frames"] > 1 else (ms - st["ms"])
        for tid, r in merged.items():
            self.pass_stats[r.passes[0]]["wins"] += 1
            self.agree_last[tid] = len(r.passes)
        self.prof["multi"] = self.prof.get("multi", 0.0) + max(ms for _, _, ms in res)
        return merged

    def pass_report(self):
        """For the dashboard: mode, the passes and their hit counts (detections found / searches / times it gave the best result)."""
        names = self.pass_list() if self.multi else list(self.pass_stats.keys())
        return dict(mode="all" if self.multi else "fallback",
                    passes=[dict(name=n, **{k: (round(v, 1) if k == "ms" else v) for k, v in self.pass_stats.get(n, {}).items()}) for n in names],
                    agree={int(k): v for k, v in self.agree_last.items()})

    def close(self):
        if self._pool is not None:
            self._pool.shutdown(wait=False)
            self._pool = None

    def reconfigure(self):
        """vision.quad_decimate / nthreads changed live: new detector objects (the old ones go when the worker is done with them)."""
        v = self.cfg["vision"]
        self.nthreads = int(v.get("nthreads", 2))
        self.decimate = float(v.get("quad_decimate", 1.0))
        self._pass_dets = {}
        if self.backend == "pupil_apriltags":
            self._pupils = {}
            self._pupil = self._get_pupil(self.decimate)

    # ---------------------------------------------------------- raw detection
    def _detect_pupil(self, gray, off=(0, 0), fine=False, dec=None, det=None):
        out = []
        K = self.cam.K
        if dec is None:
            dec = 1.0 if fine else self.decimate
        if det is None:
            det = self._get_pupil(dec) if dec != self.decimate else self._pupil
        ox, oy = off
        for d in det.detect(gray, estimate_tag_pose=True,
                            camera_params=(K[0, 0], K[1, 1], K[0, 2] - ox, K[1, 2] - oy), tag_size=self.size):
            if d.pose_R is None:
                continue
            if d.decision_margin < self.cfg["vision"]["min_decision_margin"] and not self._weak_ok(d):
                continue
            if d.pose_err > self.cfg["vision"]["max_pose_err"]:
                continue
            cn = np.asarray(d.corners, float)
            size = float(np.mean(np.hypot(*(cn - np.roll(cn, 1, axis=0)).T))) if cn.shape == (4, 2) else 0.0
            cor = tuple((float(p[0]) + ox, float(p[1]) + oy) for p in cn) if cn.shape == (4, 2) else ()
            out.append(_Raw(d.tag_id, np.asarray(d.pose_R), np.asarray(d.pose_t).reshape(3),
                            (float(d.center[0]) + ox, float(d.center[1]) + oy), float(d.decision_margin), float(d.pose_err), size, cor))
        return out

    def _weak_ok(self, d):
        """A dim or far tag: the margin is a brightness difference, not a doubt about the number. Believed when all its bits are right and the map knows it."""
        w = self.cfg["vision"].get("weak_margin")
        return w is not None and d.decision_margin >= float(w) and d.hamming == 0 and d.tag_id in (self.cfg.get("markers") or {})

    def _detect_aruco(self, gray, off=(0, 0), fine=False, dec=None, det=None):
        corners, ids, _ = (det or self._aruco).detectMarkers(gray)
        if ids is not None and off != (0, 0):               # PnP uses the full-frame K: shift the crop corners back
            corners = [c + np.array(off, np.float32) for c in corners]
        return self._aruco_pose(corners, ids)

    def _aruco_pose(self, corners, ids):
        out = []
        if ids is None:
            return out
        flip = np.diag([1.0, -1.0, -1.0])   # ArUco frame (y up, z out) -> apriltag frame (y down, z in)
        hs = self.size / 2.0
        # corners from an undistorted (remapped) image must not be undistorted again by solvePnP / projectPoints
        dist = np.zeros(5) if getattr(self, "_remapped", False) else self.cam.dist
        # OpenCV ArUco corner order TL, TR, BR, BL with x right, y up, z toward the viewer.
        self._objp = np.array([[-hs, hs, 0], [hs, hs, 0], [hs, -hs, 0], [-hs, -hs, 0]], np.float32)
        for c, i in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2).astype(np.float32)
            ok, rvec, tvec = cv2.solvePnP(self._objp, pts, self.cam.K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            proj, _ = cv2.projectPoints(self._objp, rvec, tvec, self.cam.K, dist)
            err = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - pts) ** 2, axis=1))))
            if err > self.cfg["vision"]["max_reproj_px"]:
                continue
            R, _ = cv2.Rodrigues(rvec)
            size = float(np.mean(np.hypot(*(pts - np.roll(pts, 1, axis=0)).T)))
            out.append(_Raw(int(i), R @ flip, tvec.reshape(3), tuple(pts.mean(axis=0)), 100.0 - err, err, size, tuple((float(p[0]), float(p[1])) for p in pts)))
        return out

    def _detect(self, gray, off=(0, 0), fine=False, dec=None, det=None):
        return (self._detect_pupil(gray, off, fine, dec, det) if self.backend == "pupil_apriltags" else self._detect_aruco(gray, off, fine, dec, det))

    def _search(self, img, off=(0, 0), fine=False, dec=None):
        """[_Raw] of one search: the single tuned pass, or every pass at once and merged (vision.pass_mode: all)."""
        if self.multi:
            return list(self._detect_multi(img, off, fine, dec).values())
        return self._detect(img, off, fine, dec)

    @staticmethod
    def _dec_for(size_px):
        """Quad decimation for a crop around a tag of this many pixels: big tags are found at a lower resolution (about 40 px side)."""
        return float(min(3, max(1, int(size_px / 40.0))))

    def _crop(self, gray, tr):
        """Tight crop around where a tracked tag was in the previous frame (it moves a few pixels per frame at 30 fps)."""
        (cx, cy), size, _ = tr
        h, w = gray.shape[:2]
        half = 0.5 * size + max(0.9 * size, 64.0)
        x0, x1 = int(max(cx - half * 1.3, 0)), int(min(cx + half * 1.3, w))         # wider sideways: the rover turns
        y0, y1 = int(max(cy - half, 0)), int(min(cy + half, h))
        if x1 - x0 < 24 or y1 - y0 < 24:
            return None
        return np.ascontiguousarray(gray[y0:y1, x0:x1]), (x0, y0)

    def _roi(self, gray, tid):
        """Crop around where tag `tid` was seen recently (ROI tracking). Returns (crop, (x0, y0)) or None."""
        tr = self.track.get(tid)
        v = self.cfg["vision"]
        if tr is None or self.frame_no - tr[2] > int(v.get("roi_max_frames", 8)):
            return None
        (cx, cy), size, _ = tr
        h, w = gray.shape[:2]
        half = max(size * float(v.get("roi_scale", 2.5)), 48.0)
        x0, x1 = int(max(cx - half * 1.6, 0)), int(min(cx + half * 1.6, w))     # wider sideways: the rover turns
        y0, y1 = int(max(cy - half, 0)), int(min(cy + half, h))
        if x1 - x0 < 24 or y1 - y0 < 24:
            return None
        return np.ascontiguousarray(gray[y0:y1, x0:x1]), (x0, y0)

    # ---------------------------------------------------------- public
    def observe(self, image, t, want_id=None, allow_fallback=True):
        """Return a list of TagObs (best per id).
        1. tracking: every tag seen in the previous frame is searched only in a crop around where it was (full resolution of the
           crop, cheap); the whole frame is searched every vision.full_every_n-th frame, when a tracked tag is missing from its
           crop, or when the wanted tag is not being tracked
        2. otherwise one pass over the whole frame (decimated on the rover: vision.quad_decimate)
        3. the wanted tag still missing: a full-resolution pass in a crop around where it was last seen (ROI tracking)
        4. still missing and the rover is not turning (allow_fallback): the extra preprocessing passes, at most every
           vision.fallback_every_n frames (they cost 10-20 ms each and rarely help on a blurred frame)"""
        pc = time.perf_counter
        v = self.cfg["vision"]
        t0 = pc()
        gray = to_gray(image)
        self._remapped = False                 # True: gray is already the ideal pinhole image (no second distortion correction)
        if self.cam.distorted and v.get("undistort", True):
            if self._und[0] != self.cam.rev:
                self._und = (self.cam.rev, self.cam.undistort_maps())
            m = self._und[1]
            if m is not None and gray.shape[:2] == (self.cam.height, self.cam.width):
                gray = cv2.remap(gray, m[0], m[1], cv2.INTER_LINEAR)
                self._remapped = True
        self.frame_no += 1
        t1 = pc()
        self.prof = dict(gray=(t1 - t0) * 1000.0)
        use_roi = bool(v.get("roi_tracking", True))
        n_full = max(int(v.get("full_every_n", 5)), 1)
        prev = {i: tr for i, tr in self.track.items() if tr[2] == self.frame_no - 1}
        found = {}
        full_done = True
        self.last_pass = "gray"
        if use_roi and n_full > 1 and prev and self.frame_no % n_full != 0 and (want_id is None or want_id in prev):
            for tid, tr in prev.items():
                cr = self._crop(gray, tr)
                if cr is None:
                    continue
                for r in self._search(cr[0], cr[1], dec=self._dec_for(tr[1])):
                    if r.id not in found:
                        found[r.id] = r
            if all(i in found for i in prev):
                full_done = False
                self.last_pass = "track"
                self.prof["track"] = (pc() - t1) * 1000.0
        if full_done:
            t2 = pc()
            for r in self._search(gray):
                if r.id not in found:                       # a crop result (higher resolution) wins over the decimated full pass
                    found[r.id] = r
            self.prof["full"] = (pc() - t2) * 1000.0
        t2 = pc()
        if want_id is not None and want_id not in found:
            roi = self._roi(gray, want_id) if use_roi else None
            if roi is not None:
                dec = self._dec_for(self.track[want_id][1]) if self.multi else None       # every pass at full resolution is slow: big tags are found decimated
                for r in self._search(roi[0], roi[1], fine=True, dec=dec):
                    if r.id not in found:
                        found[r.id] = r
                        self.last_pass = "roi"
                        self.roi_hits += 1
                t3 = pc()
                self.prof["roi"] = (t3 - t2) * 1000.0
                t2 = t3
            if want_id not in found and allow_fallback and not self.multi and self.frame_no - self._last_fallback >= max(int(v.get("fallback_every_n", 1)), 1):
                self._last_fallback = self.frame_no
                src, off = (roi[0], roi[1]) if roi is not None else (gray, (0, 0))
                names = self.fallback
                if roi is None and len(names) > 1:                  # whole-frame passes cost 10-20 ms each: ONE per frame, taking turns
                    names = [names[self._fb_i % len(names)]]
                    self._fb_i += 1
                for name in names:
                    for r in self._detect(_pass_image(src, name), off, fine=roi is not None):
                        if r.id not in found or r.quality > found[r.id].quality:
                            found[r.id] = r
                            self.last_pass = name
                    if want_id in found:
                        break
                self.prof["fallback"] = (pc() - t2) * 1000.0
        if self.multi:
            self.last_pass = "all"
            if want_id in found and found[want_id].passes:
                self.last_pass = "+".join(found[want_id].passes)
        for r in found.values():
            self.track[r.id] = (r.center, r.size_px, self.frame_no)
        rng = v["max_range_m"]
        obs = [self.to_obs(r, t) for r in found.values()]
        return [o for o in obs if o.range_m <= rng]

    def to_obs(self, r, t):
        cam = self.cfg["camera"]
        th = math.radians(cam.get("pitch_deg", 0.0))   # positive = tilted down
        ct, st = math.cos(th), math.sin(th)

        def level(v):                                   # camera (x right, y down, z fwd) -> (fwd, left)
            fwd = v[2] * ct - v[1] * st
            return fwd, -v[0]
        yo = math.radians(cam.get("yaw_deg", 0.0))      # camera yaw on the robot (CCW +), from the camera-yaw self-test
        cy_, sy_ = math.cos(yo), math.sin(yo)

        def level_yaw(v):
            f, l_ = level(v)
            return cy_ * f - sy_ * l_, sy_ * f + cy_ * l_
        fwd, left = level_yaw(r.t)
        fwd += cam["x_m"]
        left += cam["y_m"]
        n = -r.R[:, 2]
        nf, nl = level_yaw(n)
        rng = math.hypot(fwd, left)
        los = math.atan2(left, fwd)
        nh = math.atan2(nl, nf)
        view = abs(wrap(nh + math.pi - los))           # 0 when the tag faces the camera squarely
        return TagObs(id=r.id, t=t, p_robot=(fwd, left), normal_heading=nh, range_m=rng, bearing=los,
                      quality=r.quality, err=r.err, center_px=r.center, view_angle=view, size_px=r.size_px, corners_px=r.corners,
                      agree=max(len(r.passes), 1), cam_xyz=tuple(float(v) for v in np.asarray(r.t, float).ravel()[:3]))


def render_tag_image(tag_id, size_px=200, family="tag36h11", border_modules=1):
    """Tag bitmap with white quiet zone, for the simulator and tests (needs the ArUco module)."""
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, _ARUCO_DICTS[family]))
    inner = cv2.aruco.generateImageMarker(d, int(tag_id), size_px)
    b = int(size_px / 8 * border_modules)
    return cv2.copyMakeBorder(inner, b, b, b, b, cv2.BORDER_CONSTANT, value=255), b
