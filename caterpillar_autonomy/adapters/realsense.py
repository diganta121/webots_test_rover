"""Intel RealSense (D4xx / D435i): colour, depth, the VIO gray image and the D435i IMU.   pip install pyrealsense2

Same interface as the webcam wrapper (.frame .id .ok .fps .last_t) plus
  .depth / .depth_t / .depth_id / .depth_intr (fx, fy, cx, cy)   float32 metres, nan = no return
  .gray  = (t, uint8 HxW, (w, h, fx, fy, cx, cy), "ir1" | "color")   PIXEL-REGISTERED to .depth (same grid or an integer multiple)
  .take_imu() -> [ImuSample, ...]   D435i IMU after bias removal + Mahony fusion (no magnetometer), sensor frame = depth optical frame
  .cam_gravity = (t, gx, gy, gz)    unit gravity (DOWN) in the camera optical frame (x right, y down, z forward)

Found on the rover / measured on the laptop (REALSENSE.md):
* colour runs at camera.width / height / fps (what the vision stack is tuned for, 1280x720 on the hardware profile); if the device
  refuses that mode, depth.realsense.width / height (then 640x480) is used instead and the adapter lists the size mismatch ONCE.
* the depth stream is ALWAYS started when the device has one, and `depth_on` (set by the adapter every frame from depth.enabled)
  decides whether frames are processed and handed over. The dashboard depth switch rebuilds the core but keeps the camera, so a
  stream that was only started when depth was on at connect time never came.
* `intr` = the colour stream's factory intrinsics (w, h, fx, fy, cx, cy): the core uses them instead of camera.hfov_rad.
* depth for mapping is the NATIVE depth stream (848x480 = full field of view, 87 x 58 deg) through the post-processing chain
  (depth.realsense.filters) with ITS OWN intrinsics. Colour alignment (old path, `align_to_color: true`) only when colour per depth pixel
  is wanted (it narrows the depth to the colour field of view and costs CPU).
* ONE pipeline with depth + colour + IMU syncs the IMU into framesets and drops everything to ~19 Hz; polling a separate IMU pipeline at
  the depth rate delivered only ~32 Hz accel. The IMU therefore runs on its OWN pipeline with a frame CALLBACK.
* times: librealsense global time (host clock, ms) -> time.monotonic() through an offset estimated at start (and at every restart).
"""
from __future__ import annotations

import collections
import copy
import math
import os
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.types import ImuSample  # noqa: E402

G = 9.80665

PRESETS = {"custom": 0, "default": 1, "hand": 2, "high_accuracy": 3, "high_density": 4, "medium_density": 5}

# Defaults (the lead mirrors them in config/robot.yaml depth.realsense; the yaml wins key by key). Chosen by the numbers in REALSENSE.md.
DEFAULTS = {
    "width": 848, "height": 480, "fps": 30,           # depth stream: 848x480 = the D435 optimum (full FOV, best depth per pixel)
    "serial": "", "color_too": True,
    "stride": 2,                                      # only for align_to_color: aligned depth (colour size) -> every 2nd pixel
    "align_to_color": False,                          # true = old path (depth resampled into the colour image; dashboard colour view)
    "visual_preset": "default",                       # default | high_accuracy | high_density | medium_density | hand | custom | int
    "emitter": 1,                                     # 0 off, 1 on (laser dot projector)
    "laser_power": None,                              # mW, 0..360 step 30; None = leave the device value (150)
    "filters": {
        "decimation": 2,                              # 0 / 1 = off; 2 -> 424x240
        "threshold": [0.2, 6.0],                      # metres; null = off
        "disparity": True,                            # spatial / temporal work in the disparity domain (recommended by Intel)
        "spatial": {"alpha": 0.5, "delta": 20, "magnitude": 2, "holes": 0},   # null / false = off
        "temporal": None,                             # e.g. {"alpha": 0.4, "delta": 20, "persistence": 0}; off: lag / ghosts while moving
        "hole_filling": None,                         # 0 fill_from_left | 1 farest | 2 nearest; OFF: it invents geometry
    },
    "vio_image": "ir1",                               # ir1 | color | none   (frame.aux["rs_gray"], registered to frame.depth)
    "imu": True,
    "accel_hz": 100,                                  # D435i fw 5.17: accel 100 | 200, gyro 200 | 400 (63 Hz is not offered)
    "gyro_hz": 200,
    "fusion": {
        "kp": 0.2,                                    # Mahony gravity gain while moving (1/s): slow, driving accelerations tilt 'up'
        "acc_angle_gate_deg": 3.0,                    # while moving: no correction when 'up' from the accel is this far from the estimate
        "kp_still": 2.0,                              # ... while still (fast, clean convergence)
        "kp_init": 10.0,                              # ... for the first init_s seconds
        "init_s": 1.0,
        "acc_gate": 0.08,                             # no gravity correction while | |a| - g | > acc_gate * g (driving, bumps)
        "still_s": 0.5,                               # window for the still test
        "still_every": 4,                             # evaluate the still test every N gyro samples (CPU)
        "still_gyro_std_dps": 0.6,                    # still = gyro std per axis below this ...
        "still_rate_dps": 1.5,                        # ... |mean gyro - bias| below this ...
        "still_acc_std": 0.08,                        # ... and accel std per axis below this (m/s^2) ...
        "still_acc_norm": 0.35,                       # ... and | |mean accel| - g_ref | below this (m/s^2; g_ref starts at 9.81 and
                                                      #     learns the sensor's own |g| while still: this D435i reads 9.60)
        "bias_alpha": 0.05,                           # bias <- bias + alpha * (window mean - bias) at every still test (ZUPT)
        "bias_init_timeout_s": 5.0,                   # never still in this time: run with the factory bias
    },
}


def merged(base, over):
    """Deep merge (dicts only); `over` wins; None in `over` replaces (so a yaml `temporal: null` turns a filter off)."""
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = merged(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def rs_cfg(cfg):
    return merged(DEFAULTS, (cfg.get("depth") or {}).get("realsense") or {})


# ----------------------------------------------------------------------------- geometry
def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


OPTICAL_TO_ROBOT = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])   # level camera looking forward


def camera_to_robot(pitch_deg=0.0, roll_deg=0.0, yaw_deg=0.0):
    """R_rc: camera optical (x right, y down, z forward) -> robot (x forward, y left, z up) for a camera mounted with
    pitch_deg (+ = looking down, like depth.pitch_deg), roll_deg (+ = left side up, about the robot x axis) and yaw_deg (+ = CCW).
    Same geometry as DepthProcessor.points_robot for roll = yaw = 0."""
    return _rz(math.radians(yaw_deg)) @ _ry(math.radians(pitch_deg)) @ _rx(math.radians(roll_deg)) @ OPTICAL_TO_ROBOT


def rs_imu_mount(cfg, R_cam_imu=None):
    """Sensor -> robot rotation for the D435i IMU (what ImuMount.R_rs must be while the RealSense IMU is the source).
    imu.rs_mount_matrix wins; else derived from the depth mount (depth.pitch_deg, depth.roll_deg, depth.yaw_deg): the IMU axes are the
    depth optical axes (librealsense convention, measured: gravity vs the depth plane normal within 2 deg). R_cam_imu = the device's
    IMU -> depth rotation (identity on the D435i) when known."""
    m = (cfg.get("imu") or {}).get("rs_mount_matrix")
    if m:
        return np.array(m, float).reshape(3, 3)
    d = cfg.get("depth") or {}
    R = camera_to_robot(float(d.get("pitch_deg", 0.0) or 0.0), float(d.get("roll_deg", 0.0) or 0.0), float(d.get("yaw_deg", 0.0) or 0.0))
    if R_cam_imu is not None:
        R = R @ np.asarray(R_cam_imu, float).reshape(3, 3)
    return R


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def quat_from_up(a):
    """Quaternion (sensor -> world) that rotates the measured 'up' direction a (sensor frame) onto world +z (minimal rotation)."""
    a = np.asarray(a, float)
    n = np.linalg.norm(a)
    if n < 1e-9:
        return (1.0, 0.0, 0.0, 0.0)
    a = a / n
    z = np.array([0.0, 0.0, 1.0])
    c = float(np.clip(a @ z, -1.0, 1.0))
    ax = np.cross(a, z)
    s = np.linalg.norm(ax)
    if s < 1e-9:
        return (1.0, 0.0, 0.0, 0.0) if c > 0 else (0.0, 1.0, 0.0, 0.0)
    ax /= s
    th = math.atan2(s, c)
    return (math.cos(th / 2), *(float(x) for x in ax * math.sin(th / 2)))


def up_in_sensor(q):
    """World +z expressed in the sensor frame = third row of R(q) (q: sensor -> world)."""
    w, x, y, z = q
    return np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])


# ----------------------------------------------------------------------------- IMU fusion
class ImuFusion:
    """D435i accel + gyro -> attitude quaternion (sensor -> world, arbitrary yaw), Mahony complementary filter WITHOUT a magnetometer
    (rulebook). Gyro bias: mean of the first still period, then nudged at every still test (zero-rate update, 'ZUPT').
    Feed samples in arrival order; every gyro sample (after the first accel) produces one ImuSample in .out
    (gyro bias-corrected rad/s, acc m/s^2 +g up, lin = acc - gravity, cal (3,3,3,0) once the bias is known, else (0,1,3,0))."""

    def __init__(self, fc=None, maxlen=4000):
        self.c = merged(DEFAULTS["fusion"], fc or {})
        self.q = None
        self.bias = np.zeros(3)
        self.bias_src = "none"                # none | still | timeout
        self.g_ref, self._an = G, G           # |accel| at rest as this sensor reads it
        self.acc = None
        self.t_prev = self.t0 = self.t_acc = None
        self.win = collections.deque()        # (t, gyro, acc) for the still test
        self.still = False
        self.n_acc = self.n_gyro = 0
        self._k = 0
        self.out = collections.deque(maxlen=maxlen)
        self.last = None

    def reset(self):
        self.__init__(self.c, self.out.maxlen)

    def add_accel(self, t, a):
        self.acc = np.asarray(a, float)
        self.t_acc = t
        self.n_acc += 1
        if self.q is None:
            self.q = quat_from_up(self.acc)
            self.t0 = t

    def _still_test(self, t, g):
        c = self.c
        self.win.append((t, g, self.acc))
        while self.win and t - self.win[0][0] > c["still_s"]:
            self.win.popleft()
        self._k += 1
        if self._k % max(1, int(c["still_every"])):
            return self.still, None
        if len(self.win) < 8 or t - self.win[0][0] < 0.8 * c["still_s"]:
            return False, None
        G_ = np.array([w[1] for w in self.win])
        A = np.array([w[2] for w in self.win])
        gm = G_.mean(0)
        self._an = float(np.linalg.norm(A.mean(0)))
        ok = (math.degrees(float(G_.std(0).max())) < c["still_gyro_std_dps"] and float(A.std(0).max()) < c["still_acc_std"]
              and abs(float(np.linalg.norm(A.mean(0))) - self.g_ref) < c["still_acc_norm"]
              and math.degrees(float(np.linalg.norm(gm - self.bias))) < c["still_rate_dps"])
        return bool(ok), gm

    def add_gyro(self, t, g):
        self.n_gyro += 1
        if self.q is None or self.acc is None:
            return None
        c = self.c
        g = np.asarray(g, float)
        still, gm = self._still_test(t, g)
        self.still = still
        if still and gm is not None:
            if self.bias_src != "still":
                self.bias, self.bias_src = gm.copy(), "still"             # first still period: take the mean
                self.g_ref = self._an
            else:
                self.bias += c["bias_alpha"] * (gm - self.bias)
                self.g_ref += c["bias_alpha"] * (self._an - self.g_ref)
        elif self.bias_src == "none" and t - self.t0 > c["bias_init_timeout_s"]:
            self.bias_src = "timeout"                                     # never still: factory bias
        dt = 0.0 if self.t_prev is None else min(max(t - self.t_prev, 0.0), 0.05)
        self.t_prev = t
        w = g - self.bias
        a = self.acc
        na = float(np.linalg.norm(a))
        kp = c["kp_init"] if t - self.t0 < c["init_s"] else (c["kp_still"] if still else c["kp"])
        w_c = w
        if na > 1e-6 and abs(na - self.g_ref) < c["acc_gate"] * G:
            e = np.cross(a / na, up_in_sensor(self.q))
            init = t - self.t0 < c["init_s"]
            # a horizontal acceleration hardly changes |a| (3 m/s^2 forward: +0.45 m/s^2) but tilts it by 17 deg: while moving, a
            # direction that disagrees by more than the gate is a vehicle acceleration, not an attitude error
            if init or still or math.degrees(math.asin(min(1.0, float(np.linalg.norm(e))))) < c["acc_angle_gate_deg"]:
                w_c = w + kp * e
        if dt > 0:
            qd = quat_mul(self.q, (0.0, *(0.5 * dt * w_c)))
            q = tuple(qa + qb for qa, qb in zip(self.q, qd))
            n = math.sqrt(sum(x * x for x in q)) or 1.0
            self.q = tuple(float(x) / n for x in q)
        lin = a - self.g_ref * up_in_sensor(self.q)                     # the sensor's own |g| (scale error) is not an acceleration
        ready = self.bias_src != "none"
        s = ImuSample(t=t, q=self.q, gyro=tuple(float(x) for x in w), acc=tuple(float(x) for x in a), lin=tuple(float(x) for x in lin),
                      cal=(3, 3, 3, 0) if ready else (0, 1, 3, 0))
        self.out.append(s)
        self.last = s
        return s

    def gravity_down(self):
        """Unit gravity (DOWN) in the sensor frame from the fused attitude (None before the first accel sample)."""
        return None if self.q is None else -up_in_sensor(self.q)

    def status(self):
        return dict(bias_dps=[round(math.degrees(float(x)), 3) for x in self.bias], bias_src=self.bias_src, still=self.still,
                    g_ref=round(self.g_ref, 4),
                    n_accel=self.n_acc, n_gyro=self.n_gyro)


# ----------------------------------------------------------------------------- post-processing
def build_filters(rs, fc):
    """[(name, filter), ...] from depth.realsense.filters, in Intel's recommended order:
    decimation -> threshold -> depth2disparity -> spatial -> temporal -> disparity2depth -> hole_filling."""
    out = []
    opt = rs.option

    def setopts(f, **kv):
        for k, v in kv.items():
            if v is None:
                continue
            try:
                f.set_option(getattr(opt, k), float(v))
            except Exception:                                       # option missing in this librealsense: keep its default
                pass
        return f

    dec = fc.get("decimation")
    if dec and int(dec) > 1:
        out.append(("decimation", setopts(rs.decimation_filter(), filter_magnitude=int(dec))))
    thr = fc.get("threshold")
    if thr:
        out.append(("threshold", setopts(rs.threshold_filter(), min_distance=float(thr[0]), max_distance=float(thr[1]))))
    sp, tp = fc.get("spatial"), fc.get("temporal")
    disp = bool(fc.get("disparity")) and bool(sp or tp)
    if disp:
        out.append(("to_disparity", rs.disparity_transform(True)))
    if sp:
        sp = sp if isinstance(sp, dict) else {}
        out.append(("spatial", setopts(rs.spatial_filter(), filter_smooth_alpha=sp.get("alpha"), filter_smooth_delta=sp.get("delta"),
                                       filter_magnitude=sp.get("magnitude"), holes_fill=sp.get("holes"))))
    if tp:
        tp = tp if isinstance(tp, dict) else {}
        out.append(("temporal", setopts(rs.temporal_filter(), filter_smooth_alpha=tp.get("alpha"), filter_smooth_delta=tp.get("delta"),
                                        holes_fill=tp.get("persistence"))))
    if disp:
        out.append(("to_depth", rs.disparity_transform(False)))
    hf = fc.get("hole_filling")
    if hf is not None and hf is not False:
        out.append(("hole_filling", setopts(rs.hole_filling_filter(), holes_fill=int(hf))))
    return out


def run_filters(chain, frame, ms=None):
    """Apply the chain; ms (dict) gets an EMA of each step's cost in milliseconds."""
    for name, f in chain:
        t0 = time.perf_counter()
        frame = f.process(frame)
        if ms is not None:
            dt = (time.perf_counter() - t0) * 1000.0
            ms[name] = dt if name not in ms else 0.9 * ms[name] + 0.1 * dt
    return frame


def frame_intrinsics(frame):
    """(w, h, fx, fy, cx, cy) of a video frame (after decimation the profile carries the scaled intrinsics)."""
    i = frame.get_profile().as_video_stream_profile().get_intrinsics()
    return (int(i.width), int(i.height), float(i.fx), float(i.fy), float(i.ppx), float(i.ppy))


def set_sensor_options(rs, sensor, c):
    """visual_preset / emitter / laser_power on the depth sensor; returns a list of what could not be set (for the problems list)."""
    bad = []
    vp = c.get("visual_preset")
    if vp is not None:
        v = PRESETS.get(str(vp).lower(), vp)
        try:
            sensor.set_option(rs.option.visual_preset, float(v))
        except Exception as e:
            bad.append(f"visual_preset {vp}: {e}")
    for key, o in (("emitter", "emitter_enabled"), ("laser_power", "laser_power")):
        v = c.get(key)
        if v is None:
            continue
        try:
            sensor.set_option(getattr(rs.option, o), float(v))
        except Exception as e:
            bad.append(f"{key} {v}: {e}")
    return bad


# ----------------------------------------------------------------------------- the camera
class RealSenseCamera:
    def __init__(self, cfg):
        import pyrealsense2 as rs                                  # optional dependency
        self.rs = rs
        self.c = rs_cfg(cfg)
        self.cc = cfg["camera"]
        self.depth_on = bool(cfg["depth"]["enabled"])
        self.stride = int(self.c.get("stride", 2))
        self.note = ""                                             # why there is no depth (shown in the problems list)
        self.frame, self.id, self.ok = None, 0, False
        self.frame_t = self.last_t = None                          # last_t: heartbeat for the worker watchdog (adapter.heartbeats)
        self.fps, self.restarts = 0.0, 0
        self.backend, self.decode_ms = "librealsense", 0.0
        self.depth, self.depth_id, self.depth_intr, self.depth_t = None, 0, None, None
        self.depth_fps, self._depth_last = 0.0, None
        self.gray = None                                           # (t, gray, intr6, kind)
        self.pack = None                                           # (depth_id, depth, (fx, fy, cx, cy), t, gray): read atomically
        self.filter_ms, self.depth_ms, self.latency_ms = {}, 0.0, None
        self.error = ""
        self.option_errors = []
        self.cap = self                                            # so code that checks cam.cap.isOpened() works
        self.fusion = ImuFusion(self.c.get("fusion"))
        self.imu_lock = threading.Lock()
        self.imu_pipe, self.imu_note, self.imu_last_t, self.imu_restarts, self.imu_rates = None, "", None, 0, None
        self.R_cam_imu = None
        self._imu_try_t = 0.0
        self.cam_gravity = None
        self._clk = time.time() - time.monotonic()
        self._start()                                              # raises when no mode works (adapter: "camera failed: ...")
        self._start_imu()
        self._run = True
        threading.Thread(target=self._loop, daemon=True, name="realsense").start()

    # ------------------------------------------------------------ start
    def _start(self):
        """Start the video pipeline: colour at camera.width/height/fps with depth (+ IR1 for the VIO image), then without IR, then
        without depth, then the same at depth.realsense size and 640x480."""
        rs, c, cc = self.rs, self.c, self.cc
        want_ir = str(c.get("vio_image", "ir1")).lower() == "ir1" and not c.get("align_to_color")
        sizes = []
        for s in ((cc["width"], cc["height"], cc.get("fps", c["fps"])), (c["width"], c["height"], c["fps"]), (640, 480, c["fps"])):
            if s not in sizes:
                sizes.append(s)
        tries = []
        for (w, h, fps) in sizes:
            for depth, ir in ((True, want_ir), (True, False), (False, False)):
                if (w, h, fps, depth, ir) not in tries:
                    tries.append((w, h, fps, depth, ir))
        last = None
        for (w, h, fps, depth, ir) in tries:
            pipe = rs.pipeline()
            conf = rs.config()
            if c.get("serial"):
                conf.enable_device(c["serial"])
            conf.enable_stream(rs.stream.color, int(w), int(h), rs.format.bgr8, int(fps))
            if depth:
                conf.enable_stream(rs.stream.depth, int(c["width"]), int(c["height"]), rs.format.z16, int(c["fps"]))
            if ir:
                conf.enable_stream(rs.stream.infrared, 1, int(c["width"]), int(c["height"]), rs.format.y8, int(c["fps"]))
            try:
                prof = pipe.start(conf)
            except RuntimeError as e:                              # "Couldn't resolve requests": mode not supported / no device
                last = e
                continue
            break
        else:
            raise last
        self.pipe, self.has_depth, self.has_ir = pipe, depth, ir
        self._clk = time.time() - time.monotonic()
        self.note = "" if depth else f"RealSense: no depth stream could be started ({last!r}): depth is off"
        self.align = rs.align(rs.stream.color) if depth else None
        self.align_d = rs.align(rs.stream.depth) if depth else None
        self.depth_scale = 0.001
        self.option_errors = []
        self.chain, self.depth_raw_intr = [], None
        if depth:
            ds = prof.get_device().first_depth_sensor()
            self.depth_scale = ds.get_depth_scale()
            self.option_errors = set_sensor_options(rs, ds, c)
            self.chain = build_filters(rs, c.get("filters") or {})
            try:
                self.depth_raw_intr = frame_intrinsics_of_profile(prof.get_stream(rs.stream.depth))
            except Exception:
                self.depth_raw_intr = None
        ci = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.intr = (int(ci.width), int(ci.height), float(ci.fx), float(ci.fy), float(ci.ppx), float(ci.ppy))
        self.color_intr = (ci.fx, ci.fy, ci.ppx, ci.ppy, ci.width, ci.height)
        self.actual = dict(width=int(ci.width), height=int(ci.height), fps=int(fps), fourcc="BGR8", depth=bool(depth),
                           depth_size=[int(c["width"]), int(c["height"])] if depth else None, ir=bool(ir))

    def _start_imu(self):
        """D435i accel + gyro on their OWN pipeline with a callback (see the module note). A D435 without IMU: noted, no error."""
        rs, c = self.rs, self.c
        self.imu_pipe = None
        if not c.get("imu", True) or not hasattr(rs.stream, "accel"):
            self.imu_note = "RealSense IMU off (depth.realsense.imu)" if not c.get("imu", True) else "pyrealsense2 has no motion streams"
            return False
        tries = [(int(c["accel_hz"]), int(c["gyro_hz"]))]
        for alt in ((100, 200), (200, 400), (250, 200), (63, 200)):
            if alt not in tries:
                tries.append(alt)
        last = None
        for (ah, gh) in tries:
            pipe = rs.pipeline()
            conf = rs.config()
            if c.get("serial"):
                conf.enable_device(c["serial"])
            try:
                conf.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, ah)
                conf.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, gh)
                with self.imu_lock:
                    self.fusion.reset()
                prof = pipe.start(conf, self._on_imu)
            except RuntimeError as e:
                last = e
                continue
            self.imu_pipe, self.imu_rates = pipe, (ah, gh)
            self.imu_note = ""
            self.R_cam_imu = self._imu_extrinsics(prof)
            return True
        self.imu_note = f"RealSense IMU not started ({last!r}): a D435 without 'i', or the motion module is busy"
        return False

    def _imu_extrinsics(self, imu_prof):
        """IMU -> depth rotation from the device (identity expected on the D435i); None when unknown."""
        try:
            rs = self.rs
            src = imu_prof.get_stream(rs.stream.accel)
            dst = self.pipe.get_active_profile().get_stream(rs.stream.depth)
            e = src.get_extrinsics_to(dst)
            return np.array(e.rotation, float).reshape(3, 3).T              # librealsense stores the rotation column-major
        except Exception:
            return None

    @property
    def index(self):
        return None

    def isOpened(self):
        return True

    # ------------------------------------------------------------ time
    def _cap_time(self, fr, t_arr):
        """Capture time (host monotonic) of a librealsense frame: global / system time domain -> monotonic via the start offset.
        Anything implausible (other domain, clock jump) -> the arrival time."""
        try:
            dom = str(fr.get_frame_timestamp_domain()).lower()
            if "global" in dom or "system" in dom:
                t = fr.get_timestamp() / 1000.0 - self._clk
                if -0.05 <= t_arr - t < 1.0:
                    return t
        except Exception:
            pass
        return t_arr

    # ------------------------------------------------------------ IMU
    def _on_imu(self, fr):
        """librealsense callback thread: never raise, never block for long."""
        try:
            t_arr = time.monotonic()
            frames = list(fr.as_frameset()) if fr.is_frameset() else [fr]
            for f in frames:
                if not f.is_motion_frame():
                    continue
                d = f.as_motion_frame().get_motion_data()
                v = (float(d.x), float(d.y), float(d.z))
                if not all(math.isfinite(x) for x in v):
                    continue
                t = self._cap_time(f, t_arr)
                st = f.get_profile().stream_type()
                with self.imu_lock:
                    if st == self.rs.stream.accel:
                        self.fusion.add_accel(t, v)
                    elif st == self.rs.stream.gyro:
                        if self.fusion.add_gyro(t, v) is not None:
                            gd = self.fusion.gravity_down()
                            if self.R_cam_imu is not None:
                                gd = self.R_cam_imu @ gd
                            self.cam_gravity = (t, float(gd[0]), float(gd[1]), float(gd[2]))
                    self.imu_last_t = t_arr
        except Exception as e:                                         # a bad frame must never kill librealsense's thread
            self.imu_note = f"IMU callback: {e!r}"

    def take_imu(self):
        """Every fused sample since the last call, oldest first."""
        with self.imu_lock:
            out = list(self.fusion.out)
            self.fusion.out.clear()
        return out

    def imu_alive(self, now=None, max_age=0.5):
        now = time.monotonic() if now is None else now
        return self.imu_pipe is not None and self.imu_last_t is not None and now - self.imu_last_t < max_age

    def imu_status(self):
        with self.imu_lock:
            st = self.fusion.status()
        st.update(running=self.imu_pipe is not None, rates_hz=list(self.imu_rates) if self.imu_rates else None, note=self.imu_note,
                  restarts=self.imu_restarts, age_s=None if self.imu_last_t is None else round(time.monotonic() - self.imu_last_t, 3))
        return st

    def _restart_imu(self):
        try:
            if self.imu_pipe is not None:
                self.imu_pipe.stop()
        except Exception:
            pass
        self.imu_pipe = None
        if self._start_imu():
            self.imu_restarts += 1

    # ------------------------------------------------------------ video
    def _restart(self):
        """librealsense never recovers a pipeline whose device dropped off USB (loose cable, brown-out): stop it and start a new one.
        Retried every second while it fails; the error stays in the problems list meanwhile. The IMU pipeline is restarted with it."""
        try:
            self.pipe.stop()
        except Exception:
            pass
        try:
            self._start()
            self.restarts += 1
        except Exception as e:
            self.error = f"{self.error} (restart failed: {e!r})" if self.error else f"restart failed: {e!r}"
            return False
        if self.c.get("imu", True):
            self._restart_imu()
        return True

    def _depth_frames(self, fr, t_cap):
        """(depth metres, (fx, fy, cx, cy), gray tuple or None) from one frameset."""
        c = self.c
        kind = str(c.get("vio_image", "ir1")).lower()
        if c.get("align_to_color"):                                       # old path: depth in the colour image grid
            al = self.align.process(fr)
            d = np.asanyarray(al.get_depth_frame().get_data()).astype(np.float32) * self.depth_scale
            d[~(d > 0)] = np.nan
            s = max(1, self.stride)
            small = d[::s, ::s]                                           # nearest: never mixes a near and a far pixel
            w, h, fx, fy, cx, cy = self.intr
            gray = None
            if kind != "none":
                import cv2
                gray = (t_cap, cv2.cvtColor(np.asanyarray(al.get_color_frame().get_data()), cv2.COLOR_BGR2GRAY), self.intr, "color")
            return small, (fx / s, fy / s, cx / s, cy / s), gray
        t0 = time.perf_counter()
        df = fr.get_depth_frame()
        raw_intr = self.depth_raw_intr
        out = run_filters(self.chain, df, self.filter_ms)
        d = np.asanyarray(out.get_data()).astype(np.float32) * self.depth_scale
        d[~(d > 0)] = np.nan
        try:
            w, h, fx, fy, cx, cy = frame_intrinsics(out)
            if (w, h) != (d.shape[1], d.shape[0]):
                raise ValueError("intrinsics size")
        except Exception:                                                 # scale the raw intrinsics by the size
            W, H, fx, fy, cx, cy = raw_intr
            k = d.shape[1] / float(W)
            fx, fy, cx, cy = fx * k, fy * k, cx * k, cy * k
        gray = None
        if kind == "ir1" and self.has_ir:
            ir = fr.get_infrared_frame(1)
            gray = (t_cap, np.array(np.asanyarray(ir.get_data()), np.uint8, copy=True), raw_intr, "ir1")
        elif kind == "color":
            import cv2
            al = self.align_d.process(fr)                                 # colour resampled into the raw depth grid
            gray = (t_cap, cv2.cvtColor(np.asanyarray(al.get_color_frame().get_data()), cv2.COLOR_BGR2GRAY), raw_intr, "color")
        ms = (time.perf_counter() - t0) * 1000.0
        self.depth_ms = ms if not self.depth_ms else 0.9 * self.depth_ms + 0.1 * ms
        return d, (fx, fy, cx, cy), gray

    def _loop(self):
        bad_since = None
        while self._run:
            try:
                fr = self.pipe.wait_for_frames(2000)
                t = time.monotonic()
                cf = fr.get_color_frame()
                t_cap = self._cap_time(cf, t)
                self.latency_ms = round((t - t_cap) * 1000.0, 1)
                col = np.asanyarray(cf.get_data())
                if self.last_t is not None and t > self.last_t:
                    self.fps = 0.9 * self.fps + 0.1 / (t - self.last_t) if self.fps else 1.0 / (t - self.last_t)
                self.frame, self.frame_t, self.last_t, self.id, self.ok = col, t_cap, t, self.id + 1, True
                if self.has_depth and self.depth_on:
                    td = t_cap
                    try:
                        td = self._cap_time(fr.get_depth_frame(), t)
                    except Exception:
                        pass
                    d, intr, gray = self._depth_frames(fr, td)
                    if self._depth_last is not None and t > self._depth_last:
                        self.depth_fps = 0.9 * self.depth_fps + 0.1 / (t - self._depth_last) if self.depth_fps else 1.0 / (t - self._depth_last)
                    self._depth_last = t
                    self.gray, self.depth_intr, self.depth_t = gray, intr, td
                    self.depth, self.depth_id = d, self.depth_id + 1
                    self.pack = (self.depth_id, d, intr, td, gray)              # one atomic hand-over for the adapter
                self.error, bad_since = "", None
                if self.c.get("imu", True) and self.imu_pipe is not None and self.imu_last_t is not None and t - self.imu_last_t > 2.0 \
                        and t - self._imu_try_t > 2.0:                       # the IMU went silent while the video runs: new IMU pipeline
                    self._imu_try_t = t
                    self._restart_imu()
            except Exception as e:
                self.ok = False
                self.fps = 0.0
                self.error = repr(e)
                now = time.monotonic()
                bad_since = bad_since or now
                if now - bad_since > 0.5 and self._run:
                    if self._restart():
                        bad_since = None
                        continue
                    time.sleep(1.0)
                else:
                    time.sleep(0.1)

    def diagnosis(self):
        """A sentence for the problems list (None when fine)."""
        if self.error:
            return f"RealSense: {self.error}"
        if self.depth_on and not self.has_depth:
            return self.note
        if self.option_errors:
            return "RealSense options not set: " + "; ".join(self.option_errors)
        return None

    def status(self):
        """Health panel: rates, filter costs, IMU."""
        return dict(depth_fps=round(self.depth_fps, 1), depth_ms=round(self.depth_ms, 2), latency_ms=self.latency_ms,
                    filter_ms={k: round(v, 2) for k, v in self.filter_ms.items()}, filters=[n for n, _ in self.chain],
                    depth_shape=list(self.depth.shape) if self.depth is not None else None,
                    vio_image=self.gray[3] if self.gray is not None else None, imu=self.imu_status(), restarts=self.restarts)

    def close(self):
        self._run = False
        for p in (self.pipe, self.imu_pipe):
            try:
                if p is not None:
                    p.stop()
            except Exception:
                pass


def frame_intrinsics_of_profile(stream_profile):
    i = stream_profile.as_video_stream_profile().get_intrinsics()
    return (int(i.width), int(i.height), float(i.fx), float(i.fy), float(i.ppx), float(i.ppy))
