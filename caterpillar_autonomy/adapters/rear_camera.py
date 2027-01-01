"""The small webcam on the camera post that looks backwards (camera_rear in robot.yaml).

Colour only, no depth. All tags stand in the start zone, so this camera sees them while the rover drives away from them, and it sees the floor run away
behind the rover: a second visual odometry. Plain numbers leave this module: SensorFrame.aux["rear_tags"] = {"t": capture time, "obs": [...]},
aux["rear_vo"] = GroundVO's result in the ROBOT frame, and now and then a small picture for the dashboard, aux["rear_jpg"] (base64): that travels
natively, through the ROS link and from Webots alike.
The core uses them like the front camera's (autonomy/rear_tags.py). A missing or broken rear camera never stops anything."""
import base64
import copy
import glob
import multiprocessing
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


def _child(cfg, pipe, factory):
    """The rear camera's own process: its own interpreter, so the tag search never holds up the motor loop."""
    rear, lock = None, threading.Lock()

    def send(msg):                                                     # the "rear tags" thread logs too: a Connection is not thread-safe
        with lock:
            pipe.send(msg)

    try:
        rear = factory(cfg, log=lambda s: send(("log", s)))
        parent = multiprocessing.parent_process()
        while (parent is None or parent.is_alive()) and not (pipe.poll(0.02) and pipe.recv() == "stop"):
            aux = {}
            rear.fill(aux)
            if aux:
                send(("aux", aux))
    except (BrokenPipeError, EOFError, KeyboardInterrupt):
        pass
    except Exception as e:                                              # noqa: BLE001
        try:
            send(("log", f"rear camera off: {e}"))
        except OSError:
            pass
    finally:
        if rear is not None:
            rear.close()


class RearCameraProcess:
    """RearCamera in a process of its own, with the same fill() / close(). A dead process is started again with a growing wait, until GIVE_UP
    ends in a row without any data; old sightings are dropped with it. `problem` is what is wrong ("" = nothing), for the health panel."""
    GIVE_UP, MAX_WAIT_S = 6, 30.0

    def __init__(self, cfg, log=print, factory=RearCamera, retry_s=2.0):
        self.cfg, self.log, self.factory, self.retry_s = cfg, log, factory, float(retry_s)
        self.aux, self.proc, self.pipe, self._next = {}, None, None, 0.0
        self.problem, self._fails = "", 0
        self._jpg, self._jpg_t = None, 0.0                          # the last small picture, for the dashboard
        self._start()

    def _start(self):
        ctx = multiprocessing.get_context("spawn")                      # fork would copy the parent's threads' locks
        self.pipe, child = ctx.Pipe()
        plain = {k: self.cfg[k] for k in ("camera", "camera_rear", "vision", "hardware", "markers", "vo") if k in self.cfg}
        self.proc = ctx.Process(target=_child, args=(plain, child, self.factory), daemon=True, name="rear-camera")
        self.proc.start()
        child.close()

    def fill(self, aux):
        """Called every control cycle; never blocks, never raises (an extra must not stop the run)."""
        try:
            self._receive()
            aux.update(self.aux)
            self.aux.pop("rear_jpg", None)                              # the picture goes out once
        except Exception as e:                                          # noqa: BLE001
            self._drop(f"error: {e!r}")

    def _receive(self):
        if self.proc is None:
            if self._fails < self.GIVE_UP and time.monotonic() >= self._next:
                self._start()
            return
        try:
            while self.pipe.poll():
                kind, val = self.pipe.recv()
                if kind == "log":
                    self.log(val)
                else:
                    self.aux.update(val)
                    if val.get("rear_jpg"):
                        self._jpg, self._jpg_t = val["rear_jpg"], time.monotonic()
                    self.problem, self._fails = "", 0
        except (EOFError, OSError):
            return self._drop("process ended")
        if not self.proc.is_alive():
            self._drop("process ended")

    def _drop(self, why):
        """Kill what is left of the process and plan the next start."""
        proc, pipe, self.proc, self.pipe, self.aux = self.proc, self.pipe, None, None, {}
        for end in (lambda: proc.is_alive() and proc.terminate(), lambda: pipe.close()):
            try:
                end()
            except Exception:                                           # noqa: BLE001  never started, or gone already
                pass
        self._fails += 1
        self._jpg = None                                                # never show an old picture as a live one
        wait = min(self.retry_s * 2 ** (self._fails - 1), self.MAX_WAIT_S)
        self._next = time.monotonic() + wait
        then = f"starting it again in {wait:.0f} s" if self._fails < self.GIVE_UP else f"given up after {self._fails} tries"
        self.problem = f"{why}: {then}"
        self.log(f"rear camera {self.problem}")

    @property
    def image(self):
        """The newest small picture (BGR), None without one from the last few seconds. Decoded only when somebody looks."""
        if self._jpg is None or time.monotonic() - self._jpg_t > 5.0:
            return None
        import cv2
        import numpy as np
        return cv2.imdecode(np.frombuffer(base64.b64decode(self._jpg), np.uint8), cv2.IMREAD_COLOR)

    def close(self):
        if self.proc is None:
            return
        try:
            self.pipe.send("stop")
        except OSError:
            pass
        self.proc.join(timeout=2.0)
        if self.proc.is_alive():
            self.proc.terminate()
        self.pipe.close()
