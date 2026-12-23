"""The small webcam on the camera post that looks backwards (camera_rear in robot.yaml).

All tags stand in the start zone, so this camera sees them while the rover drives away from them. Only tag sightings leave this module, as plain
numbers in SensorFrame.aux["rear_tags"] = {"t": capture time, "obs": [...]}: that travels natively, through the ROS link and from Webots alike.
The core uses them like the front camera's (autonomy/rear_tags.py). A missing or broken rear camera never stops anything."""
import copy
import glob
import os
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIELDS = ("id", "p_robot", "normal_heading", "range_m", "bearing", "quality", "err", "view_angle", "size_px")


def rear_cfg(cfg):
    """The config as the camera and tag code expect it, with the rear camera in the place of the front one."""
    c = copy.deepcopy({k: v for k, v in cfg.items() if k in ("camera", "vision", "hardware", "markers")})
    r = cfg["camera_rear"]
    c["camera"].update({k: v for k, v in r.items() if k in ("width", "height", "fps", "fourcc", "hfov_rad", "calibration_file", "x_m", "y_m", "z_m", "pitch_deg",
                                                            "yaw_deg", "rotate_180")}, source="webcam", flip_h=False, flip_v=False, exposure=None, latency_s=0.0)
    c["vision"].update(pass_mode="fallback", fallback_passes=[], nthreads=1)
    return c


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
        self.det = TagDetector(self.cfg, CameraModel.from_config(self.cfg, ROOT))

    def find(self, img, t):
        from autonomy.vision import to_gray
        if self.cfg["camera"].get("rotate_180"):
            img = img[::-1, ::-1].copy()
        obs = self.det.observe(to_gray(img), t)
        return dict(t=float(t), obs=[{k: ([float(v) for v in getattr(o, k)] if k == "p_robot" else int(o.id) if k == "id" else float(getattr(o, k))) for k in FIELDS}
                                     for o in obs])


class RearCamera:
    """Hardware: the webcam's own thread plus one for the tag search; latest() is what read_frame puts into aux."""

    def __init__(self, cfg, log=print, cam=None):
        self.r, self.tags, self.last, self.log, self.ok = cfg["camera_rear"], RearTags(cfg), None, log, False
        self.image = None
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
                    self.last, self.image, self.ok = self.tags.find(img, t), img, True
            except Exception as e:
                if self.ok or self.last is None:
                    self.log(f"rear camera: {e!r}")
                self.ok = False
            time.sleep(max(gap - (time.monotonic() - t0), 0.005))

    def latest(self):
        return self.last

    def close(self):
        self._run = False
        self._th.join(timeout=1.0)
        self.cam.close()
