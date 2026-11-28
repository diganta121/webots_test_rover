"""AprilTag detection: one tuned pass first, extra preprocessing passes only on a miss (review item 9).

Pose convention for both backends: tag frame x right, y down, z INTO the tag (apriltag3 convention),
camera frame x right, y down, z forward.  The outward tag normal in camera coordinates is -R[:, 2].
"""
import math
import os

import cv2
import numpy as np
import yaml

from .mathutil import wrap
from .types import TagObs

_ARUCO_DICTS = {"tag36h11": "DICT_APRILTAG_36h11", "tag25h9": "DICT_APRILTAG_25h9",
                "tag16h5": "DICT_APRILTAG_16h5", "tagStandard41h12": "DICT_APRILTAG_36h11"}


class CameraModel:
    def __init__(self, width, height, fx, fy, cx, cy, dist=None):
        self.width, self.height = int(width), int(height)
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.dist = np.zeros(5) if dist is None else np.asarray(dist, float)
        self.note = ""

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


def to_gray(img):
    if img.ndim == 2:
        return img
    if img.shape[2] == 4:
        return cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY)
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def _pass_image(gray, name):
    if name == "gray":
        return gray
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
    __slots__ = ("id", "R", "t", "center", "quality", "err", "size_px")

    def __init__(self, id, R, t, center, quality, err, size_px=0.0):
        self.id, self.R, self.t, self.center, self.quality, self.err = id, R, np.asarray(t, float).reshape(3), center, quality, err
        self.size_px = size_px


class TagDetector:
    def __init__(self, cfg, camera):
        self.cfg, self.cam = cfg, camera
        v = cfg["vision"]
        self.size = float(v["tag_size_m"])
        self.fallback = list(v.get("fallback_passes", []))
        self.backend = None
        want = v.get("backend", "auto")
        self.nthreads = int(v.get("nthreads", 2))
        self.decimate = float(v.get("quad_decimate", 1.0))
        self._pupil_fine = None
        if want in ("auto", "pupil_apriltags"):
            try:
                from pupil_apriltags import Detector
                self._Detector = Detector
                self._pupil = Detector(families=v["family"], nthreads=self.nthreads, quad_decimate=self.decimate, quad_sigma=0.0,
                                       refine_edges=1, decode_sharpening=0.25)
                self.backend = "pupil_apriltags"
            except Exception:
                if want == "pupil_apriltags":
                    raise
        if self.backend is None:
            d = getattr(cv2.aruco, _ARUCO_DICTS.get(v["family"], "DICT_APRILTAG_36h11"))
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._aruco = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(d), params)
            s = self.size / 2.0
            # OpenCV ArUco corner order TL, TR, BR, BL with x right, y up, z toward the viewer.
            self._objp = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
            self.backend = "aruco"
        self.last_pass = "gray"
        self.track = {}                   # tag id -> (centre_px, size_px, frame_no): where to look first (ROI tracking)
        self.frame_no = 0
        self.roi_hits = 0

    # ---------------------------------------------------------- raw detection
    def _detect_pupil(self, gray, off=(0, 0), fine=False):
        out = []
        K = self.cam.K
        det = self._pupil
        if fine and self.decimate > 1.0:
            if self._pupil_fine is None:
                self._pupil_fine = self._Detector(families=self.cfg["vision"]["family"], nthreads=self.nthreads, quad_decimate=1.0,
                                                  quad_sigma=0.0, refine_edges=1, decode_sharpening=0.25)
            det = self._pupil_fine
        ox, oy = off
        for d in det.detect(gray, estimate_tag_pose=True,
                            camera_params=(K[0, 0], K[1, 1], K[0, 2] - ox, K[1, 2] - oy), tag_size=self.size):
            if d.pose_R is None:
                continue
            if d.decision_margin < self.cfg["vision"]["min_decision_margin"]:
                continue
            if d.pose_err > self.cfg["vision"]["max_pose_err"]:
                continue
            cn = np.asarray(d.corners, float)
            size = float(np.mean(np.hypot(*(cn - np.roll(cn, 1, axis=0)).T))) if cn.shape == (4, 2) else 0.0
            out.append(_Raw(d.tag_id, np.asarray(d.pose_R), np.asarray(d.pose_t).reshape(3),
                            (float(d.center[0]) + ox, float(d.center[1]) + oy), float(d.decision_margin), float(d.pose_err), size))
        return out

    def _detect_aruco(self, gray, off=(0, 0), fine=False):
        corners, ids, _ = self._aruco.detectMarkers(gray)
        if ids is not None and off != (0, 0):               # PnP uses the full-frame K: shift the crop corners back
            corners = [c + np.array(off, np.float32) for c in corners]
        return self._aruco_pose(corners, ids)

    def _aruco_pose(self, corners, ids):
        out = []
        if ids is None:
            return out
        flip = np.diag([1.0, -1.0, -1.0])   # ArUco frame (y up, z out) -> apriltag frame (y down, z in)
        for c, i in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2).astype(np.float32)
            ok, rvec, tvec = cv2.solvePnP(self._objp, pts, self.cam.K, self.cam.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            proj, _ = cv2.projectPoints(self._objp, rvec, tvec, self.cam.K, self.cam.dist)
            err = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - pts) ** 2, axis=1))))
            if err > self.cfg["vision"]["max_reproj_px"]:
                continue
            R, _ = cv2.Rodrigues(rvec)
            size = float(np.mean(np.hypot(*(pts - np.roll(pts, 1, axis=0)).T)))
            out.append(_Raw(int(i), R @ flip, tvec.reshape(3), tuple(pts.mean(axis=0)), 100.0 - err, err, size))
        return out

    def _detect(self, gray, off=(0, 0), fine=False):
        return self._detect_pupil(gray, off, fine) if self.backend == "pupil_apriltags" else self._detect_aruco(gray, off, fine)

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
    def observe(self, image, t, want_id=None):
        """Return a list of TagObs (best per id).
        1. one pass over the whole frame (decimated on the rover: vision.quad_decimate)
        2. only if the wanted tag is missing: a full-resolution pass in a crop around where it was last seen (ROI tracking)
        3. still missing: the extra preprocessing passes (on the crop if there is one, which is much cheaper)"""
        gray = to_gray(image)
        self.frame_no += 1
        found = {r.id: r for r in self._detect(gray)}
        self.last_pass = "gray"
        if want_id is not None and want_id not in found:
            roi = self._roi(gray, want_id) if self.cfg["vision"].get("roi_tracking", True) else None
            if roi is not None:
                for r in self._detect(roi[0], roi[1], fine=True):
                    if r.id not in found:
                        found[r.id] = r
                        self.last_pass = "roi"
                        self.roi_hits += 1
            if want_id not in found:
                src, off = (roi[0], roi[1]) if roi is not None else (gray, (0, 0))
                for name in self.fallback:
                    for r in self._detect(_pass_image(src, name), off, fine=roi is not None):
                        if r.id not in found or r.quality > found[r.id].quality:
                            found[r.id] = r
                            self.last_pass = name
                    if want_id in found:
                        break
        for r in found.values():
            self.track[r.id] = (r.center, r.size_px, self.frame_no)
        rng = self.cfg["vision"]["max_range_m"]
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
                      quality=r.quality, err=r.err, center_px=r.center, view_angle=view)


def render_tag_image(tag_id, size_px=200, family="tag36h11", border_modules=1):
    """Tag bitmap with white quiet zone, for the simulator and tests (needs the ArUco module)."""
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, _ARUCO_DICTS[family]))
    inner = cv2.aruco.generateImageMarker(d, int(tag_id), size_px)
    b = int(size_px / 8 * border_modules)
    return cv2.copyMakeBorder(inner, b, b, b, b, cv2.BORDER_CONSTANT, value=255), b
