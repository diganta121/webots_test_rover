"""The small webcam on the camera post that looks backwards (camera_rear in robot.yaml).

Colour only, no depth. All tags stand in the start zone, so this camera sees them while the rover drives away from them, and it sees the floor run away
behind the rover: a second visual odometry. Plain numbers leave this module: SensorFrame.aux["rear_tags"] = {"t": capture time, "obs": [...]},
aux["rear_vo"] = GroundVO's result in the ROBOT frame, and now and then a small picture for the dashboard, aux["rear_jpg"] (base64): that travels
natively, through the ROS link and from Webots alike.
The core uses them like the front camera's (autonomy/rear_tags.py). A missing or broken rear camera never stops anything."""
import base64
import copy
import glob
import os
import threading
import time

from autonomy.rear_tags import mount_of

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VO_FIELDS = ("ok", "dx", "dy", "dth", "inliers", "ratio", "speed", "t", "t_prev", "cx", "cy", "reason")
FIELDS = ("id", "p_robot", "normal_heading", "range_m", "bearing", "quality", "err", "view_angle", "size_px")


def rear_cfg(cfg):
    """The config as the camera and tag code expect it, with the rear camera in the place of the front one."""
    c = copy.deepcopy({k: v for k, v in cfg.items() if k in ("camera", "vision", "hardware", "markers", "vo")})
    r = cfg["camera_rear"]
    c["camera"].update({k: v for k, v in r.items() if k in ("width", "height", "fps", "fourcc", "hfov_rad", "calibration_file", "x_m", "y_m", "z_m", "pitch_deg",
                                                            "yaw_deg", "rotate_180")}, source="webcam", flip_h=False, flip_v=False, exposure=None, latency_s=0.0)
    c["vision"].update(pass_mode="fallback", fallback_passes=[], nthreads=1)
    if "vo" in c:
        c["vo"]["downscale"] = max(1, int(round(int(r.get("width") or 640) / 640.0)))      # the floor is tracked in a picture about 640 px wide
    return c


def jpg_text(img, width=320, quality=60):
    """A small JPEG as text (base64): fits into the state message of the ROS link (about 10 kB)."""
    import cv2
    im = cv2.resize(img[:, :, :3], (width, max(1, int(width * img.shape[0] / img.shape[1]))), interpolation=cv2.INTER_AREA)
    return base64.b64encode(cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])[1].tobytes()).decode("ascii")


def find_device(want="auto", sys_dir="/sys/class/video4linux"):
    """auto: the first capture device that is not part of the RealSense. None = nothing found."""
    if want not in (None, "", "auto"):
        return want
    for d in sorted(glob.glob(os.path.join(sys_dir, "video*")), key=lambda p: int("".join(ch for ch in os.path.basename(p) if ch.isdigit()) or 0)):
        try:
            with open(os.path.join(d, "name"), encoding="utf-8") as a, open(os.path.join(d, "index"), encoding="utf-8") as b:
                name, index = a.read(), b.read().strip()
        except OSError:
            continue
        if "realsense" not in name.lower() and index == "0":                 # index 1, 2 ... = metadata nodes of the same camera
            return int(os.path.basename(d)[5:])
    return None


class RearTags:
    """Tag search in the rear picture: find(image, t) -> the aux entry."""

    def __init__(self, cfg):
        from autonomy.vision import CameraModel, TagDetector
        self.cfg = rear_cfg(cfg)
        cam = CameraModel.from_config(self.cfg, ROOT)
        self.det = TagDetector(self.cfg, cam)
        self.vo = None
        if cfg["camera_rear"].get("vo", True) and "vo" in self.cfg:
            from autonomy.vo import GroundVO
            self.vo = GroundVO(self.cfg, cam)

    def motion(self, img, t):
        """Floor motion since the last picture in the robot frame -> aux["rear_vo"], None when switched off. Never raises."""
        if self.vo is None:
            return None
        try:
            from autonomy.vision import to_gray
            v = self.vo.update(to_gray(self._upright(img)), float(t))
            return dict({k: (bool(v[k]) if k == "ok" else v[k] if k == "reason" or v[k] is None else int(v[k]) if k == "inliers" else float(v[k])) for k in VO_FIELDS},
                        mount=mount_of(self.cfg["camera"]))
        except Exception as e:                                          # noqa: BLE001  a second opinion only
            return dict(ok=False, dx=0.0, dy=0.0, dth=0.0, inliers=0, ratio=0.0, speed=0.0, t=float(t), t_prev=None, cx=None, cy=None, reason=repr(e))

    def _upright(self, img):
        return img[::-1, ::-1].copy() if self.cfg["camera"].get("rotate_180") else img

    def find(self, img, t):
        from autonomy.vision import to_gray
        img = self._upright(img)
        obs = self.det.observe(to_gray(img), t)
        # corners and picture size: for the self-test 'Rear camera'. mount: what p_robot was computed with (the core compares it with its own settings)
        return dict(t=float(t), size=[int(img.shape[1]), int(img.shape[0])], mount=mount_of(self.cfg["camera"]), obs=[
            dict({k: ([float(v) for v in getattr(o, k)] if k == "p_robot" else int(o.id) if k == "id" else float(getattr(o, k))) for k in FIELDS},
                 corners=[[round(float(v), 3) for v in p] for p in o.corners_px]) for o in obs])


class RearCamera:
    """Hardware: the webcam's own thread plus one for the tag search; latest() is what read_frame puts into aux."""

    def __init__(self, cfg, log=print, cam=None):
        self.r, self.tags, self.last, self.log, self.ok = cfg["camera_rear"], RearTags(cfg), None, log, False
        self.image, self.vo, self.jpg, self._jpg_t = None, None, None, -1e9
        if cam is None:
            from .hardware import Webcam
            dev = find_device(self.r.get("device", "auto"))
            if dev is None:
                raise RuntimeError("no webcam found besides the RealSense (camera_rear.device)")
            c = self.tags.cfg
            c["hardware"]["camera_index"] = dev
            cam = Webcam(c)
            if not cam.cap.isOpened():
                cam.close()
                raise RuntimeError(f"rear webcam {dev!r} did not open")
        self.cam, self._run = cam, True
        self._th = threading.Thread(target=self._loop, daemon=True, name="rear tags")
        self._th.start()

    def _loop(self):
        seen, gap = None, 1.0 / max(float(self.r.get("hz", 8)), 0.5)
        while self._run:
            t0 = time.monotonic()
            try:
                if self.cam.ok and self.cam.id != seen:
                    seen, img, t = self.cam.id, self.cam.frame, self.cam.frame_t
                    self.vo = self.tags.motion(img, t)
                    self.last, self.image, self.ok = self.tags.find(img, t), img, True
                    if t0 - self._jpg_t >= 1.0 / max(float(self.r.get("jpg_hz", 2.0)), 0.1):
                        self._jpg_t, self.jpg = t0, jpg_text(img)
            except Exception as e:
                if self.ok or self.last is None:
                    self.log(f"rear camera: {e!r}")
                self.ok = False
            time.sleep(max(gap - (time.monotonic() - t0), 0.005))

    def latest(self):
        return self.last

    def fill(self, aux):
        """Everything new for SensorFrame.aux; the picture goes out once."""
        if self.last is not None:
            aux["rear_tags"] = self.last
        if self.vo is not None:
            aux["rear_vo"] = self.vo
        j, self.jpg = self.jpg, None
        if j is not None:
            aux["rear_jpg"] = j

    def close(self):
        self._run = False
        self._th.join(timeout=1.0)
        self.cam.close()
