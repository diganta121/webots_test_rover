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
            with open(p) as fh:
                d = yaml.safe_load(fh)
            return cls(d["width"], d["height"], d["fx"], d["fy"], d["cx"], d["cy"], d.get("dist"))
        return cls.from_fov(cam["width"], cam["height"], cam["hfov_rad"])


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
    __slots__ = ("id", "R", "t", "center", "quality", "err")

    def __init__(self, id, R, t, center, quality, err):
        self.id, self.R, self.t, self.center, self.quality, self.err = id, R, np.asarray(t, float).reshape(3), center, quality, err


class TagDetector:
    def __init__(self, cfg, camera):
        self.cfg, self.cam = cfg, camera
        v = cfg["vision"]
        self.size = float(v["tag_size_m"])
        self.fallback = list(v.get("fallback_passes", []))
        self.backend = None
        want = v.get("backend", "auto")
        if want in ("auto", "pupil_apriltags"):
            try:
                from pupil_apriltags import Detector
                self._pupil = Detector(families=v["family"], nthreads=2, quad_decimate=1.0, quad_sigma=0.0,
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

    # ---------------------------------------------------------- raw detection
    def _detect_pupil(self, gray):
        out = []
        K = self.cam.K
        for d in self._pupil.detect(gray, estimate_tag_pose=True,
                                    camera_params=(K[0, 0], K[1, 1], K[0, 2], K[1, 2]), tag_size=self.size):
            if d.pose_R is None:
                continue
            if d.decision_margin < self.cfg["vision"]["min_decision_margin"]:
                continue
            if d.pose_err > self.cfg["vision"]["max_pose_err"]:
                continue
            out.append(_Raw(d.tag_id, np.asarray(d.pose_R), np.asarray(d.pose_t).reshape(3),
                            tuple(d.center), float(d.decision_margin), float(d.pose_err)))
        return out

    def _detect_aruco(self, gray):
        corners, ids, _ = self._aruco.detectMarkers(gray)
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
            out.append(_Raw(int(i), R @ flip, tvec.reshape(3), tuple(pts.mean(axis=0)), 100.0 - err, err))
        return out

    def _detect(self, gray):
        return self._detect_pupil(gray) if self.backend == "pupil_apriltags" else self._detect_aruco(gray)

    # ---------------------------------------------------------- public
    def observe(self, image, t, want_id=None):
        """Return a list of TagObs (best per id). Extra passes run only if want_id was not found."""
        gray = to_gray(image)
        found = {r.id: r for r in self._detect(gray)}
        self.last_pass = "gray"
        if want_id is not None and want_id not in found:
            for name in self.fallback:
                for r in self._detect(_pass_image(gray, name)):
                    if r.id not in found or r.quality > found[r.id].quality:
                        found[r.id] = r
                        self.last_pass = name
                if want_id in found:
                    break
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
        fwd, left = level(r.t)
        fwd += cam["x_m"]
        left += cam["y_m"]
        n = -r.R[:, 2]
        nf, nl = level(n)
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
