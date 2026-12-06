"""Self-test and calibration wizard (dashboard: Self-test button).

Every step can be Run, Skipped, or Disabled (disabling turns that sensor off for the run). Steps that need you
(moving an object, lifting the wheels) show a prompt in the dashboard.  Fixes are applied live and only written to
config/user_overrides.yaml when you press "Save fixes".
"""
import math
import os
import threading
import time

import numpy as np

from .depth import DepthProcessor
from .imu import MountCalibrator
from .mathutil import wrap
from .slam import detect_circles
from .turnguard import guarded_turn, stop_lead
from .types import DriveCommand

PENDING, RUNNING, WAITING, PASS, WARN, FAIL, SKIPPED, DISABLED = (
    "pending", "running", "waiting", "pass", "warn", "fail", "skipped", "disabled")


class Cancelled(Exception):
    pass


def circ_mean_deg(a):
    a = np.radians(np.asarray(a, float))
    return math.degrees(math.atan2(np.sin(a).mean(), np.cos(a).mean()))


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def nearest_object_deg(angles, dist_mm, lo=150.0, hi=1800.0):
    """Angle (deg, sensor frame) and range of the closest object between lo and hi mm."""
    m = (dist_mm > lo) & (dist_mm < hi)
    if m.sum() < 3:
        return None
    a, d = np.asarray(angles)[m], np.asarray(dist_mm)[m]
    dmin = np.percentile(d, 10)
    sel = d < dmin * 1.15 + 30
    if sel.sum() < 2:
        return None
    return circ_mean_deg(a[sel]), float(np.median(d[sel]))


class SelfTest:
    STEPS = [
        ("links", "Connections", "Motor ESP32, LiDAR stream, camera, IMU lines, mechanism board.", None),
        ("rc", "Receiver / CH5", "Reads iBUS CH5. Flip the switch to manual and back.", None),
        ("bandwidth", "LiDAR link bandwidth", "Measured bytes/s against the serial link capacity.", "lidar"),
        ("lidar_rate", "LiDAR rate and coverage", "Scans per second, points per scan, angular coverage.", "lidar"),
        ("lidar_axes", "LiDAR axes (front / left, mirror)", "Place an object in front, then to the left. Fixes lidar.yaw_deg and lidar.mirror.", "lidar"),
        ("imu", "IMU stream", "Rate, calibration flags, stillness noise.", "imu"),
        ("imu_board", "BNO055 on the sensor board", "Is the BNO055 present, in IMUPLUS mode (magnetometer OFF), with a stored calibration?", "imu"),
        ("imu_cal", "BNO055 calibration", "Keep still (gyro), then tilt gently (accelerometer); stores the offsets on the board (IMU_SAVE).", "imu"),
        ("imu_mount", "IMU mounting orientation", "Rest, then a short push / drive forward: finds how the IMU is mounted on the rover. Sets imu.mount_matrix.", "imu"),
        ("imu_axes", "IMU turn direction", "Turn the rover counter-clockwise by hand; yaw must increase. Fixes imu.yaw_sign.", "imu"),
        ("gyro_scale", "Gyro units", "Compares the gyro rate with the attitude change during a turn. Fixes imu.gyro_scale (rad/s vs deg/s).", "imu"),
        ("imu_drift", "IMU heading drift (no magnetometer)", "Stands still for 20 s and measures the yaw drift. Sets imu.yaw_drift_deg_per_min.", "imu"),
        ("imu_compare", "IMU comparison (D435i vs BNO055)", "Still for 20 s, then turn the rover by hand about 90 deg: measures each gyro's noise, bias, bias drift and the scale of one against the other, and recommends imu.source (bno055 | realsense | fused). Needs both IMUs streaming; run it with imu.source bno055 or realsense.", "imu"),
        ("camera", "Camera and tag scale", "Frame rate, sharpness, and tag range vs. a tape measure (fixes vision.tag_size_m).", "camera"),
        ("cam_focal", "Camera focal length (tag at known distances)", "No chessboard: a tag at 3 tape-measured distances gives the focal length, i.e. camera.hfov_rad. Tag distances and visual odometry depend on it.", "camera"),
        ("cam_intrinsics", "Camera intrinsics (chessboard)", "Hold a printed chessboard in front of the camera at many positions; computes the lens model. Sets camera.calibration_file.", "camera"),
        ("cam_mount", "Camera mount from a tag pattern (pitch, height, yaw)", "Several printed tags at MEASURED positions in front of the rover "
         "(calib_pattern in robot.yaml): one PnP over all their corners gives camera.pitch_deg, z_m and yaw_deg. Object distances depend on the pitch.", "camera"),
        ("cam_yaw", "Camera yaw offset", "A tag straight ahead on the rover's centre line: its bearing must be 0. Fixes camera.yaw_deg (a skewed camera makes the rover drive off to one side).", "camera"),
        ("filter_cal", "Pose filter calibration (tag scatter)", "Rover standing 1.5-3 m from a tag for 10 s: the scatter of its fixes is the tag measurement noise (ekf.tag_sigma_pos0 / yaw0); also shows each pose filter error against the tag.", "ekf"),
        ("cam_lidar", "Camera / LiDAR alignment", "With a tag in view, compares its camera bearing and range with its pole in the LiDAR scan. Fixes lidar.yaw_deg.", "lidar"),
        ("depth_floor", "Depth camera floor calibration", "Clear floor in front: fits the floor plane. Sets depth.z_m and depth.pitch_deg (needed for crater detection).", "depth"),
        ("yolo_cal", "YOLO ground projection", "One rock at a measured distance: sets camera.pitch_deg so detections land at the right place on the map.", "yolo"),
        ("vo_check", "Visual odometry scale", "Drives 0.6 m forward and compares visual odometry with the reference distance.", "vo"),
        ("vo_scale", "Visual odometry vs tag range", "Drives ~1.5 m toward a tag: VO and the tag range must agree; says whether camera height, pitch or tag size is off.", "vo"),
        ("motors", "Motor mapping (left/right, direction)", "Detects swapped or reversed sides. Fixes swap_sides / invert_left / invert_right.", None),
        ("encoders", "Wheel encoders (sign, ratio, counts per turn)", "Wheels raised: each side turns forward slowly; every wheel's encoder must count UP, both wheels of a side alike. "
         "Fixes encoders.invert; optionally measures encoders.counts_per_rev from a hand-turned wheel. (motor_esp32_v2 ENC lines)", "encoders"),
        ("turn_check", "Turn direction and size", "Turns LEFT 90 deg, then RIGHT 90 deg, slowly, and measures it with the IMU, the gyro and a tag: wrong direction (invert_turn / yaw_sign), wrong size (yaw_scale / gyro_scale), stop lag.", None),
        ("turn_cal", "Search-turn PWM calibration", "Ramps the pivot PWM until the rover turns. Sets search.turn_pwm and the turn rate.", None),
        ("watchdog", "Command watchdog", "Motors must stop when commands stop arriving.", None),
        ("mechanism", "Mechanism board", "Handshake with the arm/dump ESP32 (stage 6).", "mechanism"),
    ]

    def __init__(self, app):
        self.app = app
        self.steps = [dict(id=i, title=t, desc=d, feature=f, status=PENDING, msg="", data={}) for i, t, d, f in self.STEPS]
        self.prompt = None
        self._answer = None
        self._ev = threading.Event()
        self.fixes = {}
        self.rebuild_needed = False
        self.worker = None
        self._cancel = False
        self.current = None
        self.auto_answer = None          # tests: callable(text, options) -> answer, answers every prompt automatically

    # ------------------------------------------------------------------ API used by the dashboard
    def snapshot(self):
        return dict(steps=self.steps, prompt=self.prompt, fixes=self.fixes, busy=bool(self.worker and self.worker.is_alive()),
                    current=self.current, rebuild_needed=self.rebuild_needed)

    def step(self, sid):
        return next(s for s in self.steps if s["id"] == sid)

    def run(self, sid="all"):
        if self.worker and self.worker.is_alive():
            return False
        self._cancel = False
        self.app.core.stop()
        self.worker = threading.Thread(target=self._run, args=(sid,), daemon=True, name="selftest")
        self.worker.start()
        return True

    def skip(self, sid):
        s = self.step(sid)
        if self.current == sid:
            self.cancel()
        s["status"], s["msg"] = SKIPPED, "skipped by operator"

    def disable(self, sid):
        s = self.step(sid)
        if self.current == sid:
            self.cancel()
        if s["feature"]:
            self.app.command("feature", {"name": s["feature"], "on": False})
        s["status"], s["msg"] = DISABLED, f"{s['feature'] or 'step'} disabled for this run"

    def answer(self, value):
        self._answer = value
        self._ev.set()

    def cancel(self):
        self._cancel = True
        self.app.raw_pwm = None
        self.app.core.override = None
        self._ev.set()

    def save(self):
        for path, v in self.fixes.items():
            self.app.set_param(path, v, persist=True)
        if self.rebuild_needed:
            self.app.rebuild()
            self.rebuild_needed = False
        n = len(self.fixes)
        self.fixes = {}
        return n

    # ------------------------------------------------------------------ helpers for steps
    def _run(self, sid):
        try:
            for s in self.steps:
                if sid != "all" and s["id"] != sid:
                    continue
                if s["status"] in (SKIPPED, DISABLED) and sid == "all":
                    continue
                self.current = s["id"]
                s["status"], s["msg"], s["data"] = RUNNING, "", {}
                try:
                    res = getattr(self, "t_" + s["id"])(s)
                    s["status"], s["msg"] = res[0], res[1]
                    if len(res) > 2:
                        s["data"] = res[2]
                except Cancelled:
                    if s["status"] not in (SKIPPED, DISABLED):
                        s["status"], s["msg"] = SKIPPED, "cancelled"
                except Exception as e:
                    s["status"], s["msg"] = FAIL, f"test error: {e!r}"
                finally:
                    self.app.raw_pwm = None
                    self.app.core.override = None
        finally:
            self.current = None
            self.prompt = None

    def now(self):
        """Control-loop time (simulation time in the simulator, monotonic time on the rover)."""
        t = self.app.core.t_prev
        return t if t is not None else time.time()

    def sleep(self, sec):
        end, w_end = self.now() + sec, time.time() + sec * 50 + 5      # wall guard if the loop is paused
        while self.now() < end and time.time() < w_end:
            if self._cancel:
                raise Cancelled()
            time.sleep(0.005)

    def ask(self, text, options=("Done",), number=False, timeout=240):
        if self.auto_answer is not None:
            return self.auto_answer(text, list(options))
        self._answer = None
        self._ev.clear()
        self.prompt = dict(text=text, options=list(options), number=number)
        self.step(self.current)["status"] = WAITING
        t0 = time.time()
        while not self._ev.wait(0.1):
            if self._cancel or time.time() - t0 > timeout:
                self.prompt = None
                raise Cancelled()
        self.prompt = None
        self.step(self.current)["status"] = RUNNING
        if self._cancel:
            raise Cancelled()
        return self._answer

    def say(self, text):
        self.app.notes.append(text)

    def fix(self, path, value, rebuild=False):
        self.app.set_param(path, value, persist=False)
        self.fixes[path] = value
        self.rebuild_needed |= rebuild

    @property
    def health(self):
        return self.app.io.health()

    def wait_frames(self, n_scans=1, timeout=4.0):
        c0 = id(self.app.core.last_scan)
        t0 = time.time()
        while id(self.app.core.last_scan) == c0 and time.time() - t0 < timeout:
            self.sleep(0.05)

    def pulse_slots(self, l, r, sec):
        """Raw PWM on the physical command slots (bypasses the left/right fixes): used to discover them."""
        self.app.raw_pwm = (l, r, time.time() + sec + 0.3)
        self.sleep(sec)
        self.app.raw_pwm = (0, 0, time.time() + 0.5)
        self.sleep(0.4)
        self.app.raw_pwm = None

    def yaw_now(self):
        """IMU yaw (rad, mount- and sign-corrected, arbitrary zero) or None."""
        c = self.app.core
        if c.imu.raw is not None and c.imu.fresh(c.t_prev or 0.0):
            return c.imu.raw
        fr = self.app.last_frame
        return None if fr is None or fr.imu_yaw is None else fr.imu_yaw

    def imu_samples(self, sec):
        """Collect the distinct IMU samples seen over `sec` seconds: list of (t, ImuSample)."""
        out, last = [], None
        end = self.now() + sec
        while self.now() < end:
            if self._cancel:
                raise Cancelled()
            fr = self.app.last_frame
            s = fr.imu if fr is not None else None
            if s is not None and s is not last:
                out.append((fr.t, s))
                last = s
            time.sleep(0.005)
        return out

    def drive_for(self, v, w, sec):
        """Drive through the core (safety filter and ramps apply)."""
        c = self.app.core
        c.override = (v, w, 1e18)
        try:
            self.sleep(sec)
        finally:
            c.override = (0.0, 0.0, 1e18)
            self.sleep(0.5)
            c.override = None

    @property
    def is_hw(self):
        return hasattr(self.app.io, "connect_motor")

    def sensor_reply(self, prefix, timeout=3.0):
        io = self.app.io
        t0 = self.now()
        while self.now() - t0 < timeout:
            for r in reversed(io.stream.replies):
                if r.startswith(prefix):
                    return r
            self.sleep(0.1)
        return None

    # ------------------------------------------------------------------ steps
    def t_links(self, s):
        h = self.health
        rows, bad, warn = {}, [], []
        rows["motor"] = h["motor"]["connected"] and h["motor"]["link_ok"]
        age = h["lidar"].get("age_s")
        rows["lidar"] = h["lidar"]["connected"] and (99 if age is None else age) < 2.0
        rows["camera"] = h["camera"]["connected"] and h["camera"]["ok"]
        f = self.app.cfg["features"]
        if not rows["motor"]:
            bad.append("motor ESP32 not talking")
        if f["lidar"] and not rows["lidar"]:
            bad.append("LiDAR stream missing")
        elif not f["lidar"] and not rows["lidar"]:
            warn.append("LiDAR not connected")
        if f["camera"] and not rows["camera"]:
            bad.append("camera not delivering frames")
        if f["mechanism"] and not h["mechanism"]["connected"]:
            bad.append("mechanism ESP32 missing")
        for p in h.get("problems", []):
            warn.append(p)
        if bad:
            return FAIL, "; ".join(bad), h
        return (WARN, "; ".join(warn), h) if warn else (PASS, "all required links up", h)

    def t_rc(self, s):
        m = self.health["motor"]
        if not m["connected"]:
            return SKIPPED, "no motor board (simulation?)"
        if not m["rc_valid"]:
            return WARN, "no valid iBUS frames (transmitter off?). Firmware then allows host autonomy.", m
        a = self.ask("Set the CH5 switch to MANUAL (high), then press Done.")
        m1 = self.health["motor"]["manual"]
        self.ask("Now set CH5 to AUTONOMY (low), then press Done.")
        m2 = self.health["motor"]["manual"]
        if m1 and not m2:
            return PASS, "CH5 high = manual, low = autonomy (matches motor_esp32.ino)", m
        return FAIL, f"CH5 did not toggle manual as expected (high->{m1}, low->{m2}). Check channel mapping.", m

    def t_bandwidth(self, s):
        self.sleep(3.0)
        l = self.health["lidar"]
        load = l.get("link_load")
        if load is None:
            return SKIPPED, "not a serial link (TCP or simulation): no baud limit", l
        if load > 1.0:
            return FAIL, f"LiDAR needs {l['bytes_per_s']} B/s but the link carries {l['link_capacity_bps']}. Use TCP (tcp://192.168.4.1:8888) or thin the output.", l
        if load > 0.75:
            return WARN, f"link {int(load * 100)}% full: adding IMU lines may drop data. Prefer TCP.", l
        return PASS, f"link {int(load * 100)}% used ({l['bytes_per_s']} B/s)", l

    def t_lidar_rate(self, s):
        self.sleep(3.0)
        l = self.health["lidar"]
        sc = self.app.core.last_scan
        if sc is None or len(sc.xy) == 0:
            return FAIL, "no scan available", l
        ang = np.degrees(np.arctan2(sc.xy[:, 1], sc.xy[:, 0]))
        cover = len(set((np.floor((ang + 180) / 10)).astype(int))) / 36.0
        info = dict(scan_hz=l["scan_hz"], points=len(sc.xy), coverage=round(cover, 2))
        if l["scan_hz"] < 3:
            return FAIL, f"only {l['scan_hz']} scans/s (check LiDAR motor supply and baud)", info
        if len(sc.xy) < 150:
            return WARN, f"only {len(sc.xy)} points/scan", info
        return PASS, f"{l['scan_hz']} scans/s, {len(sc.xy)} points, {int(cover * 100)}% of 10-degree sectors have returns", info

    def _raw_object(self, tries=6):
        got = []
        for _ in range(tries):
            self.wait_frames()
            raw = self.app.io.raw_scan()
            if raw is None:
                return None
            r = nearest_object_deg(raw[0], raw[1])
            if r:
                got.append(r)
            self.sleep(0.25)
        if len(got) < 3:
            return False
        return circ_mean_deg([g[0] for g in got]), float(np.median([g[1] for g in got]))

    def t_lidar_axes(self, s):
        if self.app.io.raw_scan() is None and self.app.cfg["profile"] != "hardware":
            return SKIPPED, "simulation: LiDAR frame is defined by the world file"
        self.ask("Place a box or your leg about 0.5 m directly IN FRONT of the rover (the direction it drives forward), keep everything else clear. Press Ready.", ("Ready",))
        f = self._raw_object()
        if not f:
            return FAIL, "no clear object seen in front (0.15-1.8 m). Remove clutter and retry.", {}
        self.ask("Now move the object about 0.5 m to the rover's LEFT side (left when looking forward). Press Ready.", ("Ready",))
        l = self._raw_object()
        if not l:
            return FAIL, "no clear object seen on the left", {}
        d = wrap180(l[0] - f[0])
        if abs(d - 90) < 30:
            mirror = False
        elif abs(d + 90) < 30:
            mirror = True
        else:
            return FAIL, f"object moved {d:.0f} deg in sensor angle, expected about +-90. Was it moved a quarter turn?", dict(front=f, left=l)
        yaw = wrap180(-f[0] if not mirror else f[0])
        yaw = round(yaw, 1)
        self.fix("lidar.mirror", mirror)
        self.fix("lidar.yaw_deg", yaw)
        self.sleep(0.3)
        self.wait_frames()
        self.wait_frames()
        sc = self.app.core.last_scan
        check = ""
        if sc is not None and len(sc.xy):
            d_ = np.hypot(sc.xy[:, 0], sc.xy[:, 1])
            m = (d_ > 0.15) & (d_ < 1.8)
            if m.sum() > 3:
                b = math.degrees(math.atan2(np.median(sc.xy[m][np.argsort(d_[m])[:8], 1]), np.median(sc.xy[m][np.argsort(d_[m])[:8], 0])))
                check = f" Verified: object now at {b:.0f} deg (expected about +90)."
        return PASS, f"sensor angles run {'clockwise' if mirror else 'counter-clockwise'}; zero offset {yaw} deg. Applied.{check}", dict(front=f, left=l)

    def t_imu(self, s):
        h = self.health["lidar"]
        fr = self.app.last_frame
        if fr is None or (fr.imu_yaw is None and fr.imu is None):
            return WARN, ("no IMU data. Flash firmware/lidar_imu_esp32 (LiDAR + BNO055) or check the BNO055 wiring. "
                          "Without it the rover runs LiDAR-only / dead reckoning. Use Disable to hide this."), {}
        ys = []
        for _ in range(30):
            y = self.yaw_now()
            if y is not None:
                ys.append(y)
            self.sleep(0.1)
        sd = math.degrees(float(np.std(np.unwrap(ys)))) if len(ys) > 5 else 99
        imu = self.app.io.raw_imu() or {}
        info = dict(rate_hz=h.get("imu_hz"), noise_deg=round(sd, 2), cal=[imu.get(k) for k in ("sys", "gyro", "accel", "mag")])
        if sd > 1.0:
            return WARN, f"yaw wanders {sd:.1f} deg while still (let it sit, or calibrate the BNO055)", info
        if h.get("imu_hz", 50) and h.get("imu_hz", 50) < 15:
            return WARN, f"IMU rate low ({h.get('imu_hz')} Hz)", info
        return PASS, f"IMU alive, noise {sd:.2f} deg", info

    def t_imu_axes(self, s):
        if self.yaw_now() is None:
            return SKIPPED, "no IMU data"
        if not self.is_hw and self.auto_answer is None and self.is_webots:
            return SKIPPED, "Webots: the rover cannot be turned by hand"
        y0 = self.yaw_now()
        self.ask("Rotate the rover COUNTER-CLOCKWISE (turn left, seen from above) by about 45-90 degrees by hand, keep it level, then press Done.")
        d = math.degrees(wrap(self.yaw_now() - y0))
        if abs(d) < 10:
            return FAIL, f"yaw changed only {d:.1f} deg: is the IMU mounted level with z up?", {}
        if d > 0:
            return PASS, f"yaw increased {d:.0f} deg for a counter-clockwise turn: correct", {}
        self.fix("imu.yaw_sign", -float(self.app.cfg["imu"]["yaw_sign"]))
        return PASS, f"yaw went {d:.0f} deg (wrong sign). imu.yaw_sign flipped and applied.", {}

    # ------------------------------------------------------------------ IMU (BNO055) steps
    def t_imu_board(self, s):
        if not self.is_hw:
            return SKIPPED, "simulator / Webots: no sensor board"
        io = self.app.io
        if io.sensor_link is None:
            return FAIL, "no sensor board connected (Connections tab)"
        io.sensor_cmd("HELLO,1")
        io.sensor_cmd("IMU_CAL?")
        self.sleep(1.2)
        st = io.stream
        info = dict(hello=st.hello, caps=st.caps, imustat=st.imustat, imu_hz=st.health()["imu_hz"])
        if not st.hello:
            return WARN, "no HELLO_ACK: this is the original LiDAR-only sketch. Flash firmware/lidar_imu_esp32 for the IMU.", info
        if st.caps.get("imu") != "1" and not st.imu_present:
            return WARN, "board reports NO BNO055 (imu=0): check SDA=21 / SCL=22, 3.3 V, address 0x28. Running LiDAR-only.", info
        mode = st.imustat.get("mode", "?")
        if mode != "IMUPLUS":
            return FAIL, f"BNO055 mode {mode}: must be IMUPLUS (magnetometer off, rulebook)", info
        if st.imustat.get("mag", 0) > 0:
            return WARN, "magnetometer reports calibration > 0: check it is really off", info
        saved = st.imustat.get("saved")
        return PASS, f"BNO055 present, IMUPLUS (magnetometer off), {info['imu_hz']} Hz, stored calibration: {'yes' if saved else 'no - run the next step'}", info

    def t_imu_cal(self, s):
        if not self.is_hw:
            return SKIPPED, "simulator / Webots: the simulated IMU is always calibrated"
        io = self.app.io
        if io.sensor_link is None or not io.stream.imu_present:
            return FAIL, "no IMU data from the sensor board"

        def cal():
            smp = io.stream.imu
            return smp.cal if smp is not None else (0, 0, 0, 0)
        self.ask("Leave the rover COMPLETELY STILL on the floor for a few seconds (gyro calibration). Press Ready.", ("Ready",))
        t0 = self.now()
        while cal()[1] < 3 and self.now() - t0 < 20:
            self.sleep(0.2)
        if cal()[1] < 3:
            return FAIL, f"gyro calibration stuck at {cal()[1]}/3 (vibration? motors running?)", dict(cal=cal())
        self.ask("Now tilt the rover gently about 30 degrees in several directions (nose up, nose down, left side up, right side up), "
                 "holding each for 2-3 s. Press Ready to start; the step waits until the accelerometer reaches 2/3 or more.", ("Ready",))
        t0 = self.now()
        while cal()[2] < 2 and self.now() - t0 < 90:
            self.sleep(0.2)
        c = cal()
        if c[2] < 2:
            return WARN, f"accelerometer calibration only {c[2]}/3 after 90 s; gyro {c[1]}/3. Not saved.", dict(cal=c)
        io.sensor_cmd("IMU_SAVE")
        r = self.sensor_reply("ACK,IMU_SAVE", 3.0) or self.sensor_reply("NACK,IMU_SAVE", 0.5)
        if not r or r.startswith("NACK"):
            return WARN, f"calibrated (sys/gyro/accel {c[0]}/{c[1]}/{c[2]}) but saving failed: {r}", dict(cal=c)
        return PASS, f"calibrated (sys/gyro/accel {c[0]}/{c[1]}/{c[2]}) and stored on the board; restored at every boot", dict(cal=c)

    @property
    def is_webots(self):
        return self.app.io.__class__.__name__ == "WebotsIO"

    def t_imu_mount(self, s):
        if self.is_webots:
            return SKIPPED, "Webots: the simulated IMU already reports in the robot frame (an InertialUnit), there is no mounting rotation to find"
        fr = self.app.last_frame
        if fr is None or fr.imu is None or fr.imu.acc is None and fr.imu.lin is None:
            return SKIPPED, "needs full IMU samples (accelerometer): the 19-field IMU line of firmware/lidar_imu_esp32"
        mc = MountCalibrator()
        self.ask("Put the rover on LEVEL ground and keep it still. Press Ready (2.5 s of rest data).", ("Ready",))
        for _, smp in self.imu_samples(2.5):
            mc.add_rest(smp)
        how = self.ask("Next: a short FORWARD acceleration. Should the rover drive forward 0.3 m by itself, or will you push it?",
                       ("Drive it", "I will push it"))
        if how == "Drive it":
            c = self.app.core
            c.override = (0.25, 0.0, 1e18)
            t_end = self.now() + 1.4
            last = None
            while self.now() < t_end:
                fr = self.app.last_frame
                if fr is not None and fr.imu is not None and fr.imu is not last:
                    mc.add_push(fr.t, fr.imu)
                    last = fr.imu
                self.sleep(0.005)
            c.override = (0.0, 0.0, 1e18)
            self.sleep(0.8)
            c.override = (0.0, 0.4, 1e18)                    # a short turn left (about 25 deg) to check the up axis sign
            for _, smp in self.imu_samples(1.1):
                mc.add_turn(smp)
            c.override = (0.0, 0.0, 1e18)
            self.sleep(0.6)
            c.override = None
        else:
            self.ask("Press Ready, then within 2 s push the rover firmly FORWARD about 20 cm.", ("Ready",))
            for t, smp in self.imu_samples(4.0):
                mc.add_push(t, smp)
            self.ask("Now turn the rover LEFT (counter-clockwise) by hand about 45 degrees within 3 s after pressing Ready.", ("Ready",))
            for _, smp in self.imu_samples(3.0):
                mc.add_turn(smp)
        try:
            res = mc.solve()
        except ValueError as e:
            return FAIL, str(e), {}
        R = np.round(res["R"], 4)
        if res.get("turn_ccw_ok") is False:
            return FAIL, "the gyro says the left turn was clockwise around the detected up axis: check the IMU data", dict(R=R.tolist())
        self.fix("imu.mount_matrix", R.tolist())
        self.app.core.set_imu_mount(R)
        ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))
        return PASS, f"mount found (rotation {ang:.0f} deg from 'x forward, z up'); peak push {res['peak_acc']:.2f} m/s^2. Applied.", dict(R=R.tolist())

    def t_gyro_scale(self, s):
        c = self.app.core
        fr = self.app.last_frame
        if fr is None or fr.imu is None or fr.imu.gyro is None:
            return SKIPPED, "no gyro data in the IMU stream"
        how = "Turn it" if (self.is_hw and getattr(self.app.io, "motor", None)) or not self.is_hw else "By hand"
        if self.is_hw:
            how = self.ask("Next: the rover turns LEFT about 60 degrees on the spot, slowly, and stops by itself (or turn it by hand about 90 degrees). Space: a free circle of 1 m. Which?", ("Turn it", "By hand"))
        mount = c.imu.mount
        integ, yaw0, last, tl = 0.0, None, None, None
        if how == "Turn it":
            c.override = (0.0, 0.5, 1e18)
        else:
            self.ask("Press Ready, then within 4 s turn the rover by hand about 90 degrees.", ("Ready",))
        t_end = self.now() + (6.0 if how == "Turn it" else 4.0)
        while self.now() < t_end:
            if how == "Turn it" and yaw0 is not None and abs(yacc) >= math.radians(60):
                break                                              # measured stop: 60 deg is plenty to compare the two
            if how == "Turn it" and yaw0 is not None and yacc < -math.radians(15):
                c.override = None
                return FAIL, "the rover turned the wrong way (right for a left command): run 'Turn direction and size' first", {}
            fr = self.app.last_frame
            smp = fr.imu if fr is not None else None
            if smp is not None and smp is not last and smp.gyro is not None:
                y = mount.attitude(smp.q)[2]
                if yaw0 is None:
                    yaw0, yprev = y, y
                    yacc = 0.0
                else:
                    yacc += wrap(y - yprev)
                    yprev = y
                if tl is not None:
                    integ += float(mount.vec(smp.gyro)[2]) * (fr.t - tl)
                tl = fr.t
                last = smp
            self.sleep(0.005)
        c.override = None
        if yaw0 is None or abs(yacc) < math.radians(20):
            return FAIL, "the rover did not turn enough to compare (less than 20 degrees)", {}
        ratio = yacc / integ if abs(integ) > 1e-6 else 0.0
        info = dict(attitude_turn_deg=round(math.degrees(yacc), 1), gyro_integral=round(integ, 3), ratio=round(ratio, 4))
        if abs(ratio - 1.0) < 0.1:
            self.fix("imu.gyro_scale", 1.0)
            return PASS, f"gyro is in rad/s (ratio {ratio:.3f})", info
        if abs(ratio - math.radians(1.0)) < 0.004:
            self.fix("imu.gyro_scale", round(math.radians(1.0), 6))
            return PASS, "gyro is in deg/s: imu.gyro_scale set to 0.017453", info
        if 0.5 < ratio < 2.0:
            self.fix("imu.gyro_scale", round(ratio, 4))
            return WARN, f"gyro scale off by {ratio:.3f}: applied (check the firmware units)", info
        return FAIL, f"gyro and attitude disagree (ratio {ratio:.3f}): wrong axis or bad data", info

    def t_imu_drift(self, s):
        if self.yaw_now() is None:
            return SKIPPED, "no IMU yaw"
        self.ask("Keep the rover completely still for 20 s (heading drift measurement). Press Ready.", ("Ready",))
        y0, t0 = self.yaw_now(), self.now()
        acc, yp = 0.0, y0
        while self.now() - t0 < 20.0:
            self.sleep(0.2)
            y = self.yaw_now()
            if y is not None:
                acc += wrap(y - yp)
                yp = y
        rate = abs(math.degrees(acc)) / ((self.now() - t0) / 60.0)
        val = round(max(0.3, rate * 1.5), 2)
        self.fix("imu.yaw_drift_deg_per_min", val)
        lvl = PASS if rate < 3.0 else WARN
        return lvl, f"drift {rate:.2f} deg/min while still; the filter now assumes {val} deg/min (with margin)", dict(drift_deg_min=round(rate, 3))

    def _both_imu_rates(self):
        """(t, w_bno055, w_realsense): robot yaw rate (rad/s, raw gyro) of both IMUs from the latest frame, or None. The sample in use is
        frame.imu, the other one frame.aux['imu_other'] (the adapter supplies both; the simulator with sim.dual_imu too)."""
        fr = self.app.last_frame
        if fr is None or fr.imu is None or not fr.aux or fr.aux.get("imu_other") is None or fr.imu.gyro is None or fr.aux["imu_other"].gyro is None:
            return None
        src = fr.aux.get("imu_src")
        if src not in ("bno055", "realsense"):
            return None
        from .imu import ImuMount
        cfg = self.app.cfg
        R_main = self.app.core.imu.mount.R_rs
        try:
            from adapters.realsense import rs_imu_mount
            R_rs, R_bno = (R_main, ImuMount(cfg).R_rs) if src == "realsense" else (rs_imu_mount(cfg), R_main)
        except ImportError:
            R_rs, R_bno = (R_main, np.eye(3)) if src == "realsense" else (np.eye(3), R_main)
        s_main, s_oth = fr.imu, fr.aux["imu_other"]
        main_is_rs = src == "realsense"
        w_main = float((R_main @ np.asarray(s_main.gyro, float))[2])
        w_oth = float(((R_bno if main_is_rs else R_rs) @ np.asarray(s_oth.gyro, float))[2])
        return s_main.t, (w_oth if main_is_rs else w_main), (w_main if main_is_rs else w_oth)

    def t_imu_compare(self, s):
        from .imu_fusion import ImuComparison
        if self._both_imu_rates() is None:
            return SKIPPED, "needs both IMUs streaming (D435i + BNO055 / BNO085) and imu.source bno055 or realsense (not fused)"
        cmp_ = ImuComparison("bno055", "realsense")
        self.ask("Keep the rover completely still for 20 s (noise and bias of both gyros). Press Ready.", ("Ready",))
        t0, last = self.now(), None
        while self.now() - t0 < 20.0:
            self.sleep(0.02)
            r = self._both_imu_rates()
            if r is not None and r[0] != last:
                last = r[0]
                cmp_.add_still(*r)
        self.ask("Now turn the rover by hand about 90 degrees (either way, smoothly, take ~5 s) right after pressing Ready; press Done when finished.", ("Ready",))
        t1, last = self.now(), None
        while self.now() - t1 < 8.0:
            self.sleep(0.02)
            r = self._both_imu_rates()
            if r is not None and r[0] != last:
                last = r[0]
                cmp_.add_turn(*r)
        res = cmp_.result()
        if not res.get("ok"):
            return FAIL, res.get("reason", "no result"), {}
        a, b = res["imus"]["bno055"], res["imus"]["realsense"]
        msg = (f"noise (rad/s per sample): BNO {a['noise_rad_s']:.4f}, D435i {b['noise_rad_s']:.4f}; bias: BNO {a['bias_rad_s']:+.4f}, D435i "
               f"{b['bias_rad_s']:+.4f} rad/s; bias drift {a['drift_deg_per_h_per_s']:.1f} / {b['drift_deg_per_h_per_s']:.1f} (deg/h per s). ")
        if "scale_b_over_a" in res:
            msg += f"turn: D435i reads {res['scale_b_over_a']:.3f} x the BNO (turned {res['turn_deg']['bno055']:.0f} deg by the BNO). "
        else:
            msg += "no usable turn (under 20 deg): scale not measured. "
        msg += f"Better single IMU: {res['better_single']}; recommended imu.source: {res['recommend']}. imu.fusion.noise_prior can be set from the noise values."
        self.fix("imu.fusion.noise_prior.bno055", round(a["noise_rad_s"], 5))
        self.fix("imu.fusion.noise_prior.realsense", round(b["noise_rad_s"], 5))
        return PASS, msg, res

    # ------------------------------------------------------------------ perception alignment
    def t_cam_lidar(self, s):
        c = self.app.core
        if not (c.f["lidar"] and c.f["camera"]):
            return SKIPPED, "needs camera and LiDAR (stage 5)"
        if self.is_webots:
            return SKIPPED, "Webots: the tag boards have no pole at the LiDAR height, so the camera and LiDAR cannot see the same object (the kinematic simulator checks this step)"
        self.ask("Point the rover at a tag 1-3 m away, with its pole (or a post under it) visible to the LiDAR and nothing else near it. Press Ready.", ("Ready",))
        diffs, ranges = [], []
        t0 = self.now()
        while self.now() - t0 < 6.0 and len(diffs) < 12:
            self.wait_frames()
            if not c.obs_all or c.last_scan is None:
                continue
            o = min(c.obs_all, key=lambda o: o.range_m)
            circles = detect_circles(c.last_scan.xy, r_max=0.3)
            near = [k for k in circles if math.hypot(k[0] - o.p_robot[0], k[1] - o.p_robot[1]) < 0.45]
            if not near:
                continue
            k = min(near, key=lambda k: math.hypot(k[0] - o.p_robot[0], k[1] - o.p_robot[1]))
            b_cam = math.atan2(o.p_robot[1], o.p_robot[0])
            b_lid = math.atan2(k[1], k[0])
            diffs.append(math.degrees(wrap(b_cam - b_lid)))
            ranges.append((math.hypot(*o.p_robot), math.hypot(k[0], k[1]) - k[2]))
        if len(diffs) < 4:
            return FAIL, "could not see the tag and its pole together (is the pole at the LiDAR height?)", dict(n=len(diffs))
        d = float(np.median(diffs))
        rc = float(np.median([a for a, b in ranges]))
        rl = float(np.median([b for a, b in ranges]))
        info = dict(bearing_diff_deg=round(d, 2), cam_range=round(rc, 3), lidar_range=round(rl, 3), n=len(diffs))
        msg = f"camera vs LiDAR bearing differ by {d:+.1f} deg; ranges camera {rc:.2f} m / LiDAR {rl:.2f} m"
        if abs(d) > 1.0:
            self.fix("lidar.yaw_deg", round(float(self.app.cfg["lidar"]["yaw_deg"]) + d, 1))
            msg += f". lidar.yaw_deg adjusted by {d:+.1f}."
        if abs(rc - rl) > 0.15 * rl:
            return WARN, msg + " Range mismatch > 15 %: check vision.tag_size_m or the camera calibration.", info
        return PASS, msg, info

    def t_depth_floor(self, s):
        c = self.app.core
        if c.depth is None:
            return SKIPPED, "depth camera off (turn it on in Sensors on / off)"
        self.ask("Clear the floor 0.5-3 m in front of the depth camera (flat, nothing standing on it). Press Ready.", ("Ready",))
        fits = []
        for _ in range(6):
            self.sleep(0.3)
            d = c.last_depth
            if d is not None:
                r = DepthProcessor(self.app.cfg).fit_floor(d)
                if r:
                    fits.append(r)
        if len(fits) < 3:
            return FAIL, "could not fit a floor plane (too few valid depth pixels near the floor)", {}
        z = round(float(np.median([f["z_m"] for f in fits])), 3)
        p = round(float(np.median([f["pitch_deg"] for f in fits])), 2)
        rms = float(np.median([f["rms"] for f in fits]))
        self.fix("depth.z_m", z)
        self.fix("depth.pitch_deg", p)
        lvl = PASS if rms < 0.015 else WARN
        return lvl, f"floor plane: camera height {z} m, pitch {p} deg down, flatness {rms * 1000:.0f} mm RMS. Applied.", dict(fits=fits)

    def t_filter_cal(self, s):
        """Stationary rover, tag in view: scatter of the tag fixes = measurement noise. Compares it with the configured tag sigma and fixes
        ekf.tag_sigma_pos0 / ekf.tag_sigma_yaw0; the per-filter error against the tags comes from the passive statistics (Vision tab)."""
        core = self.app.core
        if not core.f["ekf"] or not core.ekf.initialised:
            return SKIPPED, "needs the pose filter (stage 4+) with a pose"
        self.ask("Put the rover STILL, 1.5-3 m in front of a tag with the tag in view, and do not touch it. It measures for 10 s. Press Ready.", ("Ready",))
        t0, d0 = self.now(), core.dist_total
        self.sleep(10.0)
        if core.dist_total - d0 > 0.05:
            return FAIL, f"the rover moved {core.dist_total - d0:.2f} m during the measurement", {}
        fx = [f for f in list(core.tag_fixes) if f[0] >= t0]
        ids = {}
        for f in fx:
            ids.setdefault(f[5], []).append(f)
        if not ids:
            return FAIL, "no tag fix was produced (tag out of view, too far, or at a steep angle)", {}
        tid, smp = max(ids.items(), key=lambda kv: len(kv[1]))
        if len(smp) < 20:
            return FAIL, f"only {len(smp)} fixes of tag {tid} (need 20): move closer / improve the light", dict(n=len(smp))
        a = np.array([[f[1], f[2], f[3]] for f in smp])
        sx, sy = float(np.std(a[:, 0])), float(np.std(a[:, 1]))
        syaw = float(np.std(np.unwrap(a[:, 2])))
        rng = float(np.mean([f[4] for f in smp]))
        sp = math.hypot(sx, sy) / math.sqrt(2.0)
        c = self.app.cfg["ekf"]
        model_pos = c["tag_sigma_pos0"] + c["tag_sigma_pos_k"] * rng
        model_yaw = c["tag_sigma_yaw0"] + c["tag_sigma_yaw_k"] * rng
        new_p = round(max(sp - c["tag_sigma_pos_k"] * rng, 0.01), 4)
        new_y = round(max(syaw - c["tag_sigma_yaw_k"] * rng, 0.01), 4)
        info = dict(tag=tid, n=len(smp), range_m=round(rng, 2), scatter_pos_m=round(sp, 4), scatter_yaw_deg=round(math.degrees(syaw), 2),
                    model_pos_m=round(model_pos, 4), model_yaw_deg=round(math.degrees(model_yaw), 2), filters=core.filters_status().get("members"))
        if 0.5 * model_pos <= sp <= 2.0 * model_pos and 0.5 * model_yaw <= syaw <= 2.0 * model_yaw:
            return PASS, (f"tag {tid} at {rng:.1f} m: fix scatter {sp * 100:.1f} cm / {math.degrees(syaw):.1f} deg vs the filter tag model "
                          f"{model_pos * 100:.1f} cm / {math.degrees(model_yaw):.1f} deg: consistent"), info
        self.fix("ekf.tag_sigma_pos0", new_p)
        self.fix("ekf.tag_sigma_yaw0", new_y)
        return WARN, (f"tag {tid} at {rng:.1f} m: fix scatter {sp * 100:.1f} cm / {math.degrees(syaw):.1f} deg, the filter assumed {model_pos * 100:.1f} cm / "
                      f"{math.degrees(model_yaw):.1f} deg. Applied ekf.tag_sigma_pos0 = {new_p}, tag_sigma_yaw0 = {new_y} (the scatter does not include a bias: "
                      f"check the tag size / FOV calibration and the tag positions in Setup)"), info

    def t_yolo_cal(self, s):
        c = self.app.core
        if c.yolo is None:
            return SKIPPED, "YOLO off (turn it on in Sensors on / off)"
        if c.yolo.kind == "none":
            return FAIL, f"no YOLO model loaded: {c.yolo.error}"
        d = self.ask("Place ONE rock straight ahead of the rover, 1-2.5 m away. Measure the distance from the rover's centre (between the wheels) "
                     "to the NEAR edge of the rock along the floor, type it in metres and press Submit.", ("Submit",), number=True)
        try:
            dist = float(d)
        except (TypeError, ValueError):
            return FAIL, "no distance entered"
        vs = []
        t0 = self.now()
        while self.now() - t0 < 6.0 and len(vs) < 8:
            self.sleep(0.4)
            dets = [x for r in list(c.yolo.last_by.values()) for x in r.get("dets", []) if x.kind == "rock"]       # any model that finds rocks
            if dets:
                cam = c.cam
                best = min(dets, key=lambda x: abs((x.box[0] + x.box[2]) / 2 - cam.cx))
                vs.append(best.box[3])
        if len(vs) < 3:
            return FAIL, "the rock was not detected reliably (check the model / lighting)", {}
        v = float(np.median(vs))
        pitch = round(c.yolo.proj.calibrate_pitch(v, dist), 2)
        old = self.app.cfg["camera"]["pitch_deg"]
        self.fix("camera.pitch_deg", pitch)
        return PASS, f"camera pitch {old} -> {pitch} deg (rock bottom at image row {v:.0f}). Applied.", dict(v=v, dist=dist)

    def t_vo_check(self, s):
        c = self.app.core
        if c.vo is None:
            return SKIPPED, "visual odometry off (turn it on in Sensors on / off)"
        self.ask("Clear 1 m of floor in front of the rover. It will drive forward about 0.6 m. Press Ready.", ("Ready",))
        vo0 = c.vo.total
        tr0 = np.array(c.tracks["truth"]) if c.track_seen.get("truth") else None
        d0 = c.track_dist.get("enc", 0.0), c.track_dist.get("imu", 0.0)
        self.drive_for(0.12, 0.0, 5.0)
        dvo = c.vo.total - vo0
        if tr0 is not None:
            ref, src = float(math.hypot(*(np.array(c.tracks["truth"])[:2] - tr0[:2]))), "truth"
        elif c.track_seen.get("enc"):
            ref, src = c.track_dist["enc"] - d0[0], "encoders"
        else:
            ans = self.ask("Measure how far it actually moved (metres) and press Submit.", ("Submit",), number=True)
            try:
                ref, src = float(ans), "tape"
            except (TypeError, ValueError):
                return FAIL, "no distance entered"
        if dvo < 0.05:
            return FAIL, f"visual odometry measured only {dvo:.2f} m: it cannot see / track the floor ({c.vo.last['reason']})", {}
        scale = ref / dvo
        info = dict(vo_m=round(dvo, 3), ref_m=round(ref, 3), ref=src, scale=round(scale, 3))
        if abs(scale - 1) < 0.08:
            return PASS, f"VO {dvo:.2f} m vs {src} {ref:.2f} m ({(1 / scale - 1) * 100:+.0f} %)", info
        z_new = round(self.app.cfg["camera"]["z_m"] * scale, 3)
        a = self.ask(f"VO measured {dvo:.2f} m but {src} says {ref:.2f} m. VO scale comes from the camera height: "
                     f"apply camera.z_m = {z_new} (was {self.app.cfg['camera']['z_m']})?", ("Apply", "Keep"))
        if a == "Apply":
            self.fix("camera.z_m", z_new)
        return WARN, f"VO scale off by {scale:.2f}x" + (f"; camera.z_m set to {z_new}" if a == "Apply" else ""), info

    def t_camera(self, s):
        core = self.app.core
        if not core.f["camera"]:
            return SKIPPED, "camera feature off"
        n, last = 0, None
        t0 = time.time()
        while time.time() - t0 < 2.5:
            im = core.last_image
            if im is not None and im is not last:
                n += 1
                last = im
            self.sleep(0.02)
        fps = n / 2.5
        if last is None:
            return FAIL, "no camera frames", {}
        import cv2
        g = last if last.ndim == 2 else cv2.cvtColor(last, cv2.COLOR_BGRA2GRAY if last.shape[2] == 4 else cv2.COLOR_BGR2GRAY)
        info = dict(fps=round(fps, 1), brightness=int(g.mean()), sharpness=int(cv2.Laplacian(g, cv2.CV_64F).var()))
        a = self.ask("Optional range check: put a tag in front of the camera and measure the distance from the lens to the tag (metres, horizontal). Enter it, or Skip. "
                     "(A wrong range is usually a wrong FIELD OF VIEW: the 'Camera focal length' step measures that properly.)", ("Submit", "Skip"), number=True)
        if a in (None, "Skip", "Submit"):
            return (PASS if fps >= 5 else WARN), f"{fps:.1f} fps, brightness {info['brightness']}, sharpness {info['sharpness']}", info
        try:
            true_r = float(a)
        except ValueError:
            return WARN, "distance not understood", info
        rs = []
        for _ in range(25):
            t = core.status.get("tags") or []
            if t:
                rs.append(min(x["range"] for x in t))
            self.sleep(0.1)
        if not rs:
            return FAIL, "no tag detected during the check", info
        meas = float(np.median(rs))
        scale = true_r / meas
        info.update(measured=round(meas, 3), tape=true_r, scale=round(scale, 3))
        if abs(scale - 1) > 0.03:
            cfg = self.app.cfg
            err = f"range read {meas:.2f} m vs tape {true_r:.2f} m ({(meas / true_r - 1) * 100:+.0f} %)"
            if cfg["camera"].get("calibration_file"):
                return WARN, err + ". A calibration file is in use: check the tag size (vision.tag_size_m) or redo the calibration.", info
            fx_new = core.cam.fx * scale
            hfov_new = round(2.0 * math.atan2(core.cam.width / 2.0, fx_new), 4)
            tag_new = round(cfg["vision"]["tag_size_m"] * scale, 4)
            ch = self.ask(f"{err}. Range is proportional to the focal length and to the printed tag size. If you MEASURED the printed tag, the field of view is wrong: "
                          f"set camera.hfov_rad = {hfov_new} (was {cfg['camera']['hfov_rad']}). If the tag size was only a guess, set vision.tag_size_m = {tag_new}. Which?",
                          ("Fix the focal length", "Fix the tag size", "Neither"))
            info.update(hfov_new=hfov_new, tag_size_new=tag_new, choice=ch)
            if ch == "Fix the focal length":
                self.fix("camera.hfov_rad", hfov_new)
                return PASS, err + f": camera.hfov_rad set to {hfov_new} (applied live). Run 'Camera focal length' for a proper fit.", info
            if ch == "Fix the tag size":
                self.fix("vision.tag_size_m", tag_new)
                return PASS, err + f": vision.tag_size_m set to {tag_new}. (This hides a wrong field of view at this one distance; visual odometry stays wrong if the FOV is.)", info
            return WARN, err + ": nothing changed", info
        return PASS, f"range accurate ({meas:.2f} m vs {true_r:.2f} m), {fps:.1f} fps", info


    # ------------------------------------------------------------------ camera model: focal length without a chessboard (A6)
    def _collect_tag(self, tid=None, n=30, timeout=10.0):
        """Median measurements of one tag over n FRESH frames: dict(size_px, bearing, range, x, y, n) or None."""
        core = self.app.core
        rows, last, t0 = [], None, self.now()
        while len(rows) < n and self.now() - t0 < timeout:
            if self._cancel:
                raise Cancelled()
            img = core.last_image
            if img is not last:
                last = img
                cand = [o for o in core.obs_all if (tid is None or o.id == tid) and o.size_px > 0]
                if cand:
                    o = min(cand, key=lambda o: o.range_m)
                    rows.append((o.size_px, math.atan2(o.p_robot[1], o.p_robot[0]), o.range_m, o.id))
            self.sleep(0.02)
        if len(rows) < max(5, n // 3):
            return None
        a = np.array([r[:3] for r in rows])
        return dict(size_px=float(np.median(a[:, 0])), bearing=float(np.median(a[:, 1])), range=float(np.median(a[:, 2])), n=len(rows),
                    id=int(rows[-1][3]), spread_pct=round(100.0 * float(np.std(a[:, 0]) / max(np.median(a[:, 0]), 1e-6)), 2))

    def _number(self, text, default=None):
        a = self.ask(text, ("Submit", "Skip"), number=True)
        if a in (None, "Skip", "Submit"):
            return default
        try:
            return float(a)
        except (TypeError, ValueError):
            return default

    def t_cam_focal(self, s):
        """Fit the focal length from the tag's pixel size at tape-measured distances: side_px = fx * size / (d + c). The field of view is what
        is wrong when tag distances are wrong (NOT the tag size): this step fixes camera.hfov_rad. No chessboard needed."""
        core = self.app.core
        if not core.f["camera"]:
            return SKIPPED, "camera feature off"
        cfg = self.app.cfg
        W = core.cam.width
        size_cfg = float(cfg["vision"]["tag_size_m"])
        size = self._number(f"Measure the PRINTED tag with a ruler: the edge of its BLACK square, in metres. The config says {size_cfg:.4f} m. "
                            f"Type the measured size and press Submit, or Skip to keep {size_cfg:.4f}.", size_cfg)
        if not (0.03 < size < 1.5):
            return FAIL, f"tag size {size} m is not plausible", {}
        pts = []
        for k, hint in enumerate((1.0, 2.0, 3.0)):
            d = self._number(f"Distance {k + 1} of 3: put the tag STRAIGHT AHEAD of the camera, facing it squarely, about {hint:.0f} m away. Measure with a tape from the "
                             f"camera lens to the tag, horizontally, and type it in metres; press Submit. Keep the tag at least ~80 pixels wide (a 0.4 m tag: nearer than about 4 m; "
                             f"a small tag: nearer). (Skip ends the step.)", None)
            if d is None:
                break
            m = self._collect_tag()
            if m is None:
                return FAIL, f"no tag detected at distance {k + 1} (is it in view and sharp?)", dict(points=pts)
            pts.append(dict(d=d, **m))
            self.step("cam_focal")["msg"] = f"{len(pts)} point(s) measured"
        if len(pts) < 2 or len({round(p["d"], 2) for p in pts}) < 2:
            return FAIL, "need the tag at 2-3 different measured distances", dict(points=pts)
        d = np.array([p["d"] for p in pts])
        side = np.array([p["size_px"] for p in pts])
        a_, b_ = np.polyfit(d, 1.0 / side, 1)                      # 1/side = (d + c) / (fx * size)
        fx0 = float(np.median(side * d / size))                      # no offset: side = fx * size / d
        offset = None
        if len(pts) >= 3 and a_ > 0:
            fx_free, offset = 1.0 / (a_ * size), float(b_ / a_)
        else:
            fx_free = fx0
        warn = []
        if offset is not None and abs(offset) > 0.60:
            fx, mode = fx0, "without the offset"
            warn.append(f"the fit wants an absurd range offset of {offset * 100:+.0f} cm: the tape distances or the tag size are wrong; using the fit without an offset")
        else:
            fx, mode = fx_free, "with the offset" if offset is not None else "no offset"
            if offset is not None and abs(offset) > 0.10:
                warn.append(f"the fit wants a range offset of {offset * 100:+.0f} cm: the distances were not measured from where the camera really is (camera.x_m wrong?), "
                            f"or the printed tag size is wrong; the focal length is fitted WITH that offset")
        pred = fx * size / (d + (offset if (offset is not None and mode == "with the offset") else 0.0))
        res = [abs(float(p) - float(m)) / float(m) * 100.0 for p, m in zip(pred, side)]
        hfov = 2.0 * math.atan2(W / 2.0, fx)
        info = dict(points=pts, fx_px=round(fx, 1), hfov_deg=round(math.degrees(hfov), 2), offset_cm=None if offset is None else round(offset * 100, 1),
                    residual_pct=[round(r, 2) for r in res], tag_size_m=size, image_width=W)
        fx_now = core.cam.fx
        if size and abs(size / size_cfg - 1.0) > 0.02:
            self.fix("vision.tag_size_m", round(size, 4))
            warn.append(f"the measured tag size {size:.4f} m differs from the config {size_cfg:.4f}: vision.tag_size_m set to the measured size")
        if cfg["camera"].get("calibration_file"):
            msg = (f"focal length fit {fx:.0f} px (hfov {math.degrees(hfov):.1f} deg); the calibration file says {fx_now:.0f} px "
                   f"({(fx_now / fx - 1) * 100:+.1f} %). The file is used, nothing written.")
            lvl = PASS if abs(fx_now / fx - 1) < 0.03 else WARN
        else:
            self.fix("camera.hfov_rad", round(hfov, 4))
            msg = (f"focal length {fx:.0f} px -> camera.hfov_rad {hfov:.4f} ({math.degrees(hfov):.1f} deg; was {math.degrees(core.cam.hfov):.1f} deg). Applied live; "
                   f"residuals {', '.join(f'{r:.1f}%' for r in res)} ({mode})")
            lvl = PASS if max(res) < 3.0 else WARN
        if max(res) >= 3.0:
            warn.append("residuals above 3 %: repeat with a flatter, sharper tag and exact tape distances")
        # optional 4th point: the tag off to the side checks the bearing (fx, cx and the camera yaw together)
        lat = self._number("Optional 4th point: put the tag to the SIDE at a measured sideways offset from the camera centre line (metres, + = to the rover's LEFT), "
                           "keeping it facing the camera, and type that offset; or Skip.", None)
        if lat is not None:
            dd = self._number("Now type its distance straight ahead (tape, metres).", None)
            m = self._collect_tag() if dd else None
            if m is not None and dd:
                want = math.atan2(lat, dd)
                err = math.degrees(m["bearing"] - want)
                info["bearing_check_deg"] = round(err, 2)
                warn.append(f"bearing check: measured {math.degrees(m['bearing']):+.1f} deg, expected {math.degrees(want):+.1f} deg ({err:+.1f} deg off)"
                            + ("" if abs(err) < 1.5 else "; check camera.yaw_deg / the image centre"))
        return lvl, msg + (". " + "; ".join(warn) if warn else ""), info

    def t_vo_scale(self, s):
        """Drive ~1.5 m toward a tag: visual odometry and the tag range must agree. Both scale with the focal length, so a disagreement points at
        the camera height / pitch (VO) or the tag size (range), not the field of view."""
        core = self.app.core
        if core.vo is None:
            return SKIPPED, "visual odometry off (turn it on in Sensors on / off)"
        cc = self.app.cfg["camera"]
        self.ask("Next: the rover drives straight FORWARD about 1.5 m toward a tag, slowly (0.12 m/s, about 12 s), and stops by itself. Put a tag STRAIGHT AHEAD "
                 "3.5-5 m away with clear floor (2 m) in front of the rover. Press Ready.", ("Ready",))
        t0m = self._collect_tag(n=12)
        if t0m is None:
            return FAIL, "no tag in view (it must be visible before and after the drive)", {}
        vo0 = core.vo.total
        core.override = (0.12, 0.0, 1e18)
        t_end = self.now() + 22.0
        try:
            while self.now() < t_end:
                if self._cancel:
                    raise Cancelled()
                tg = [o for o in core.obs_all if o.id == t0m["id"]]
                if tg and t0m["range"] - tg[0].range_m >= 1.5:
                    break
                if core.vo.total - vo0 > 2.2:
                    break
                self.sleep(0.05)
        finally:
            core.override = (0.0, 0.0, 1e18)
            self.sleep(1.0)
            core.override = None
        t1m = self._collect_tag(t0m["id"], n=12)
        dvo = core.vo.total - vo0
        if t1m is None:
            return FAIL, "the tag was lost during the drive", dict(vo_m=round(dvo, 3))
        dtag = t0m["range"] - t1m["range"]
        if dtag < 0.5 or dvo < 0.2:
            return FAIL, f"too little motion to compare (tag range changed {dtag:.2f} m, VO measured {dvo:.2f} m: {core.vo.last['reason']})", dict(vo_m=round(dvo, 3), tag_m=round(dtag, 3))
        ratio = dvo / dtag
        info = dict(vo_m=round(dvo, 3), tag_range_change_m=round(dtag, 3), ratio=round(ratio, 3), z_m=cc["z_m"], pitch_deg=cc["pitch_deg"],
                    hfov_deg=round(math.degrees(core.cam.hfov), 2), tag_size_m=self.app.cfg["vision"]["tag_size_m"])
        if abs(ratio - 1.0) <= 0.05:
            return PASS, f"VO {dvo:.2f} m vs tag range change {dtag:.2f} m ({(ratio - 1) * 100:+.1f} %): the camera model agrees with itself", info
        tape = self._number(f"VO measured {dvo:.2f} m, the tag range changed {dtag:.2f} m (ratio {ratio:.2f}). To see which one is wrong, measure with the tape how far the "
                            f"rover really moved (metres), or Skip.", None)
        z_new = round(cc["z_m"] / ratio, 3)
        sus = []
        if tape:
            e_vo, e_tag = dvo / tape - 1.0, dtag / tape - 1.0
            info.update(tape_m=tape, vo_err_pct=round(100 * e_vo, 1), tag_err_pct=round(100 * e_tag, 1))
            if abs(e_tag) < 0.06 and abs(e_vo) >= 0.06:
                z_new = round(cc["z_m"] * tape / dvo, 3)
                sus.append(f"the tag range agrees with the tape; VO is {e_vo * 100:+.0f} % off: suspect camera.z_m (measure the lens height) or camera.pitch_deg")
            elif abs(e_vo) < 0.06 and abs(e_tag) >= 0.06:
                return WARN, (f"VO agrees with the tape ({e_vo * 100:+.0f} %) but the tag range is {e_tag * 100:+.0f} % off: the problem is the tag size or the focal length, "
                              f"not VO. Run 'Camera focal length' and measure the printed tag."), info
            else:
                sus.append("both are off: check camera.hfov_rad ('Camera focal length' step) first, then camera.z_m / pitch_deg")
        else:
            sus.append(f"VO reads {'more' if ratio > 1 else 'less'} than the tag range: VO scales with camera.z_m (now {cc['z_m']}), the range with the printed tag size")
        a = self.ask(f"{'; '.join(sus)}. Apply camera.z_m = {z_new} (was {cc['z_m']}), set vo.scale = {round(1.0 / ratio, 3)} instead (last resort), or keep?",
                     ("Set camera.z_m", "Set vo.scale", "Keep"))
        if a == "Set camera.z_m":
            self.fix("camera.z_m", z_new)
        elif a == "Set vo.scale":
            self.fix("vo.scale", round(float(self.app.cfg["vo"].get("scale", 1.0)) / ratio, 4))
        return WARN, f"VO {dvo:.2f} m vs tag {dtag:.2f} m (ratio {ratio:.2f}). " + "; ".join(sus) + (f". {a}." if a else ""), info

    def t_cam_intrinsics(self, s):
        """Chessboard calibration from the live camera (same maths as tools/calibrate_camera.py)."""
        import cv2
        import yaml
        from .config import ROOT
        core = self.app.core
        if not core.f["camera"] or core.last_image is None:
            return SKIPPED, "no camera image"
        go = self.ask("Camera intrinsics: print a chessboard (e.g. 10 x 7 squares = 9 x 6 INNER corners), glue it flat on card. "
                      "Next you enter the inner-corner counts and the measured square size. Then hold the board in front of the camera "
                      "and move it slowly: centre, all four corners, near and far, tilted. About 20 views are taken automatically.",
                      ("Start", "Skip"))
        if go in (None, "Skip"):
            return SKIPPED, "skipped"
        try:
            cols = int(float(self.ask("Inner corners ACROSS (e.g. 9)", ("Submit",), number=True) or 9))
            rows = int(float(self.ask("Inner corners DOWN (e.g. 6)", ("Submit",), number=True) or 6))
            sq = float(self.ask("Square edge in millimetres (measure the print)", ("Submit",), number=True) or 25.0) / 1000.0
        except (TypeError, ValueError):
            return WARN, "numbers not understood", {}
        objp = np.zeros((cols * rows, 3), np.float32)
        objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * sq
        obj, pts, cents, last, size = [], [], [], None, None
        t0 = time.time()
        while len(obj) < 20 and time.time() - t0 < 150:
            if self._cancel:
                raise Cancelled()
            img = core.last_image
            if img is None or img is last:
                self.sleep(0.05)
                continue
            last = img
            g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            size = g.shape[::-1]
            k = min(1.0, 640.0 / g.shape[1])                    # find the board on a small copy (fast), refine at full size
            small = cv2.resize(g, None, fx=k, fy=k) if k < 1.0 else g
            ok, c = cv2.findChessboardCorners(small, (cols, rows), cv2.CALIB_CB_FAST_CHECK + cv2.CALIB_CB_ADAPTIVE_THRESH)
            if not ok:
                self.step(s["id"])["msg"] = f"{len(obj)}/20 views - board not found in this frame"
                self.sleep(0.15)
                continue
            c = (c / k).astype(np.float32)
            c = cv2.cornerSubPix(g, c, (11, 11), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
            cen = c.reshape(-1, 2).mean(axis=0) / np.array(size, float)
            span = float(np.ptp(c.reshape(-1, 2)[:, 0])) / size[0]
            if any(np.hypot(*(cen - q[:2])) < 0.08 and abs(span - q[2]) < 0.06 for q in cents):
                self.step(s["id"])["msg"] = f"{len(obj)}/20 views - move the board somewhere new (corner, nearer, farther, tilted)"
                self.sleep(0.1)
                continue
            cents.append(np.array([cen[0], cen[1], span]))
            obj.append(objp)
            pts.append(c)
            self.step(s["id"])["msg"] = f"{len(obj)}/20 views captured"
            self.sleep(0.4)
        if len(obj) < 10:
            return FAIL, f"only {len(obj)} varied views (need 10+): more light, a flat board, move it slowly", {}
        rms, K, dist, _, _ = cv2.calibrateCamera(obj, pts, size, None, None)
        res = dict(width=int(size[0]), height=int(size[1]), fx=float(K[0, 0]), fy=float(K[1, 1]), cx=float(K[0, 2]), cy=float(K[1, 2]),
                   dist=[float(x) for x in dist.ravel()[:5]], rms_px=round(float(rms), 3), views=len(obj), square_m=sq)
        from .config import user_config_dir
        name = f"camera_calibration_{size[0]}x{size[1]}.yaml"
        ud = user_config_dir()                             # NOT always ROOT/config: tests / tools use a temp config dir (the step wrote into
        os.makedirs(ud, exist_ok=True)                     # the repo's config/ from every test and lab run before)
        full = os.path.join(ud, name)
        same = os.path.normcase(os.path.abspath(ud)) == os.path.normcase(os.path.abspath(os.path.join(ROOT, "config")))
        rel = f"config/{name}" if same else full
        with open(full, "w") as fh:
            yaml.safe_dump(res, fh)
        hfov = math.degrees(2 * math.atan2(size[0] / 2, res["fx"]))
        self.fix("camera.calibration_file", rel, rebuild=True)
        self.fix("camera.hfov_rad", round(math.radians(hfov), 4))
        msg = f"rms {rms:.2f} px over {len(obj)} views, fx {res['fx']:.0f}, hfov {hfov:.1f} deg; saved {rel} (applied on Save)"
        # principal point far from the image centre = too few views near the top / bottom / sides (calib_lab: 16 px off in cy gave a
        # 1.2-1.7 deg pitch error downstream). Real lenses are rarely > 4 % off centre.
        off = max(abs(res["cx"] - size[0] / 2) / size[0], abs(res["cy"] - size[1] / 2) / size[1])
        if off > 0.03:
            return WARN, msg + (f": the principal point is {off * 100:.0f} % from the image centre (cx {res['cx']:.0f}, cy {res['cy']:.0f}); usually "
                                "too few views near the image edges: redo with the board also at the TOP, BOTTOM and each SIDE, tilted both ways"), res
        return (PASS if rms < 0.8 else WARN), msg + ("" if rms < 0.8 else ": rms is high, redo with a flatter board / more light"), res

    def t_cam_mount(self, s):
        """Camera extrinsics from calib_pattern (autonomy/extrinsics.py). Verified in Webots: tools/calib_lab.py (CALIB_LAB.md)."""
        import cv2
        from .extrinsics import pattern_tags, solve_mount
        core = self.app.core
        if not core.f["camera"] or core.last_image is None:
            return SKIPPED, "no camera image"
        try:
            pat = pattern_tags(self.app.cfg.get("calib_pattern") or {})
        except (KeyError, TypeError, ValueError) as e:
            return FAIL, f"calib_pattern in robot.yaml is not usable: {e!r}", {}
        if len(pat) < 2:
            return SKIPPED, "calib_pattern has fewer than 2 tags (robot.yaml: calib_pattern; CALIB_LAB.md shows a layout)"
        go = self.ask(f"Camera mount: place the {len(pat)} tags of calib_pattern exactly where robot.yaml says (measured from the rover "
                      "origin: x forward, y left, z up; tape the rover's position on the floor), keep the rover still, then Start.",
                      ("Start", "Skip"))
        if go in (None, "Skip"):
            return SKIPPED, "skipped"
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        prm = cv2.aruco.DetectorParameters()
        prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        det = cv2.aruco.ArucoDetector(d, prm)
        sols, last, t0 = [], None, self.now()
        while len(sols) < 12 and self.now() - t0 < 15.0:
            if self._cancel:
                raise Cancelled()
            img = core.last_image
            if img is None or img is last:
                self.sleep(0.05)
                continue
            last = img
            g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = det.detectMarkers(g)
            found = {} if ids is None else {int(i): c.reshape(4, 2) for c, i in zip(corners, ids.ravel())}
            r = solve_mount(found, pat, core.cam, min_tags=3)
            if r is not None:
                sols.append(r)
            self.step(s["id"])["msg"] = f"{len(sols)}/12 frames solved ({len(found)} tags in the last frame)"
            self.sleep(0.15)
        if len(sols) < 4:
            return FAIL, f"only {len(sols)} frames solved: need 3+ pattern tags in view (check ids, lighting, calib_pattern)", {}
        med = {k: float(np.median([r[k] for r in sols])) for k in ("x_m", "y_m", "z_m", "pitch_deg", "yaw_deg", "roll_deg", "rms_px")}
        spread = float(np.ptp([r["pitch_deg"] for r in sols]))
        cc = self.app.cfg["camera"]
        txt = (f"camera at x {med['x_m']:.3f} y {med['y_m']:.3f} z {med['z_m']:.3f} m, pitch {med['pitch_deg']:+.2f} deg (down +), yaw "
               f"{med['yaw_deg']:+.2f} deg, roll {med['roll_deg']:+.2f} deg; reprojection {med['rms_px']:.2f} px over {len(sols)} frames. "
               f"Was: z {cc['z_m']:.3f}, pitch {cc.get('pitch_deg', 0.0):+.1f}, yaw {cc.get('yaw_deg', 0.0):+.1f}.")
        if med["rms_px"] > 3.0 or spread > 1.0:
            return WARN, txt + f" Not applied: the fit is poor (rms > 3 px or pitch spread {spread:.1f} deg): a tag is not where calib_pattern says, or the lens needs the chessboard step first.", med
        self.fix("camera.pitch_deg", round(med["pitch_deg"], 2))
        self.fix("camera.yaw_deg", round(med["yaw_deg"], 2))
        self.fix("camera.z_m", round(med["z_m"], 3))
        if abs(med["roll_deg"]) > 2.0:
            txt += " The camera is ROLLED by more than 2 deg: level it on its mount (roll is not modelled)."
        return PASS, txt + " Applied (pitch, yaw, height); x / y are only reported.", med

    def t_cam_yaw(self, s):
        core = self.app.core
        if not core.f["camera"]:
            return SKIPPED, "camera feature off"
        a = self.ask("Camera yaw: place a tag STRAIGHT AHEAD on the rover's centre line, 1.5-3 m away, facing the rover "
                     "(use a string line from the middle of the rear to the middle of the front). Enter its tag id, or Skip.",
                     ("Submit", "Skip"), number=True)
        if a in (None, "Skip", "Submit"):
            return SKIPPED, "skipped"
        try:
            tid = int(float(a))
        except ValueError:
            return WARN, "tag id not understood", {}
        ys, ns, last = [], [], None
        t0 = time.time()
        while len(ys) < 30 and time.time() - t0 < 8:
            img = core.last_image
            if img is not last:
                last = img
                o = next((o for o in core.obs_all if o.id == tid), None)
                if o is not None:
                    ys.append(math.atan2(o.p_robot[1], o.p_robot[0]))
                    ns.append(wrap(o.normal_heading - math.pi))
            self.sleep(0.02)
        if len(ys) < 8:
            return FAIL, f"tag {tid} not seen", {}
        b = math.degrees(float(np.median(ys)))
        nrm = math.degrees(float(np.median(ns)))
        old = float(self.app.cfg["camera"].get("yaw_deg", 0.0))
        new = round(old - b, 2)
        info = dict(bearing_deg=round(b, 2), tag_facing_err_deg=round(nrm, 1), old=old, new=new, spread_deg=round(math.degrees(float(np.std(ys))), 2))
        if abs(b) < 0.3:
            return PASS, f"camera points straight (tag bearing {b:+.2f} deg)", info
        self.fix("camera.yaw_deg", new)
        return PASS, (f"tag bearing was {b:+.2f} deg: camera.yaw_deg {old} -> {new} (live now; run again to check). "
                      f"Tag normal is {nrm:+.0f} deg off square"), info

    def t_motors(self, s):
        io = self.app.io
        if getattr(io, "motor", None) is None:
            return SKIPPED, "no motor ESP32 attached (simulation/Webots)"
        mode = self.ask("Motor mapping test. SAFETY: lift the rover so the wheels are FREE in the air (or place it on blocks) and keep the power switch in reach. Which way do you want to test?",
                        ("Wheels raised (recommended)", "Skip"))
        if mode in (None, "Skip"):
            return SKIPPED, "skipped"
        pwm = max(int(self.app.cfg["hardware"]["pwm_min"]) + 40, 110)
        opts = ("Left side forward", "Left side backward", "Right side forward", "Right side backward", "Nothing moved", "Not sure")
        self.ask("Press Go. The LEFT command slot will run forward for about 1.5 s. Watch which wheels move.", ("Go",))
        self.pulse_slots(pwm, 0, 1.5)
        a1 = self.ask("What moved?", opts)
        self.ask("Press Go. The RIGHT command slot will run forward for about 1.5 s.", ("Go",))
        self.pulse_slots(0, pwm, 1.5)
        a2 = self.ask("What moved?", opts)
        if a1 in ("Nothing moved", "Not sure", None) or a2 in ("Nothing moved", "Not sure", None):
            return FAIL, "could not decide: check motor power, driver wiring and the PWM/DIR pins", dict(a1=a1, a2=a2)
        side1, dir1 = a1.split()[0], a1.split()[-1]
        side2, dir2 = a2.split()[0], a2.split()[-1]
        if side1 == side2:
            return FAIL, "both slots moved the same side: check the PWM/DIR pin mapping (FL/RL are 'left' in the firmware)", dict(a1=a1, a2=a2)
        swap = side1 == "Right"
        inv_l, inv_r = dir1 == "backward", dir2 == "backward"
        h = self.app.cfg["hardware"]
        cur = (h["swap_sides"], h["invert_left"], h["invert_right"])
        # the pulses bypassed the current fixes, so the observation tells us the absolute wiring truth
        self.fix("hardware.swap_sides", swap)
        self.fix("hardware.invert_left", inv_l)
        self.fix("hardware.invert_right", inv_r)
        self.fix("hardware.invert_turn", False)
        msg = f"swap_sides={swap}, invert_left={inv_l}, invert_right={inv_r} (was {cur})"
        if self.yaw_now() is not None:
            msg += ". Put the rover on the floor and run Turn calibration to verify the turn direction automatically."
        return PASS, msg, dict(a1=a1, a2=a2)


    # ------------------------------------------------------------------ wheel encoders (motor ESP32 v2: ENC lines)
    WHEELS = ("front-left", "front-right", "rear-left", "rear-right")

    def t_encoders(self, s):
        """Needs the wheels in the air. Drives each side forward slowly (through the motor-mapping fixes, so 'forward' is the rover's
        forward) and reads the raw ENC counts: every wheel of the driven side must count UP and about alike, the other side must stay put.
        Then, optionally, one wheel turned by hand N times gives the counts per revolution."""
        m = getattr(self.app.io, "motor", None)
        if m is None:
            return SKIPPED, "no motor ESP32 attached (simulation/Webots)"
        ec = self.app.cfg["encoders"]
        if m.enc is None:
            if str(ec.get("source", "auto")).lower() == "motor":
                return FAIL, "encoders.source is motor but no ENC line arrived: is motor_esp32_v2 flashed (v1 sends none), the encoders feature on (stage 3+) and the board connected?", {}
            return SKIPPED, "the motor board sends no ENC lines (v1 firmware, or the encoders feature / stage 3 is off)"
        if self.ask("Encoder test. SAFETY: lift the rover so the wheels are FREE in the air and keep the power switch in reach. "
                    "Each side will turn forward slowly for 2 s.", ("Wheels raised (recommended)", "Skip")) in (None, "Skip"):
            return SKIPPED, "skipped"
        pwm = int(self.app.cfg["hardware"]["pwm_min"]) + 10
        sides = {"left": (0, 2), "right": (1, 3)}
        d = [0] * 4                                       # raw counts of each wheel while ITS side was driven
        cross = [0] * 4                                   # raw counts of each wheel while the OTHER side was driven
        for side, idx in sides.items():
            self.ask(f"Press Go. The {side} side turns FORWARD for 2 s.", ("Go",))
            c0 = tuple(m.enc)
            slots = self.app.io.pwm_to_slots(pwm, 0) if side == "left" else self.app.io.pwm_to_slots(0, pwm)
            self.pulse_slots(slots[0], slots[1], 2.0)
            self.sleep(0.3)
            c1 = tuple(m.enc)
            if m.enc_age() > 0.5:
                return FAIL, "the ENC lines stopped during the test", {}
            for i in range(4):
                (d if i in idx else cross)[i] = c1[i] - c0[i]
        return self._encoder_verdict(m, ec, d, cross)

    def _encoder_verdict(self, m, ec, d, cross):
        cpr = ec.get("counts_per_rev")
        thr = max(20.0, 0.02 * float(cpr)) if cpr else 20.0
        issues, warns = [], []
        for i, n in enumerate(self.WHEELS):
            if abs(d[i]) < thr:
                issues.append(f"{n}: {d[i]} counts (no signal: encoder power / A,B wiring, or the wheel did not turn)")
            elif abs(cross[i]) > 0.25 * abs(d[i]):
                issues.append(f"{n}: counted {cross[i]} while the OTHER side turned (encoder wired to the wrong wheel)")
        for a, b in ((0, 2), (1, 3)):
            hi, lo = max(abs(d[a]), abs(d[b])), min(abs(d[a]), abs(d[b]))
            if hi >= thr and lo / hi < 0.6:
                warns.append(f"{self.WHEELS[a]} / {self.WHEELS[b]} count {abs(d[a])} / {abs(d[b])}: the two wheels of a side should match")
        sl, sr = (abs(d[0]) + abs(d[2])) / 2.0, (abs(d[1]) + abs(d[3])) / 2.0
        if min(sl, sr) >= thr and not 0.6 <= sl / sr <= 1.6:
            warns.append(f"left {sl:.0f} vs right {sr:.0f} counts at the same PWM: unequal sides (load, trim_right, or a wheel counting wrongly)")
        old = [bool(x) for x in (list(ec.get("invert") or []) + [False] * 4)[:4]]
        # d holds RAW counts (the host invert is not applied to m.enc): a wheel that counted down needs invert = True
        inv = [(d[i] < 0) if abs(d[i]) >= thr else old[i] for i in range(4)]
        changed = [self.WHEELS[i] for i in range(4) if inv[i] != old[i]]
        data = dict(counts=list(d), crosstalk=list(cross), invert=inv)
        if not issues and inv != old:
            self.fix("encoders.invert", inv)
        cprmsg = self._measure_cpr(m, ec, data)
        if issues:
            return FAIL, "; ".join(issues) + cprmsg, data
        msg = f"counts while each side drove: {d}. encoders.invert = {inv}" + (f" (was {old}; changed: {', '.join(changed)})" if changed else " (unchanged)")
        if warns:
            return WARN, msg + ". " + "; ".join(warns) + cprmsg, data
        return PASS, msg + cprmsg, data

    def _measure_cpr(self, m, ec, data):
        """Optional: the operator turns one wheel by hand N full turns; counts / N = encoders.counts_per_rev."""
        a = self.ask("Optional: counts per wheel turn. Mark the FRONT-LEFT wheel, press Start, turn it by hand exactly 5 full turns in the forward direction, then press Done.",
                     ("Start", "Skip"))
        if a in (None, "Skip"):
            return ""
        c0 = m.enc[0]
        if self.ask("Turn the front-left wheel exactly 5 full turns forward now. Press Done when finished.", ("Done", "Skip")) in (None, "Skip"):
            return ""
        n = abs(m.enc[0] - c0)
        cpr = n / 5.0
        data["counts_per_rev_measured"] = round(cpr, 1)
        if cpr < 50:
            return f". counts per turn: only {n} counts for 5 turns: not used"
        old = ec.get("counts_per_rev")
        self.fix("encoders.counts_per_rev", round(cpr, 1))
        return f". encoders.counts_per_rev = {cpr:.1f}" + (f" (was {old})" if old else "")

    # ------------------------------------------------------------------ turn direction and size (A9)
    def _yaw_tracker(self):
        """Unwrapped measured heading (rad): IMU heading, else the camera gyro integral, else None. Returns (getter, name)."""
        c = self.app.core
        st = dict(last=None, acc=0.0, vg=None, vacc=0.0)

        def imu():
            y = c.imu.raw if (c.imu.raw is not None and c.imu.fresh(c.t_prev or 0.0)) else None
            if y is None:
                return None
            if st["last"] is None:
                st["last"] = y
            st["acc"] += wrap(y - st["last"])
            st["last"] = y
            return st["acc"]

        def cam():
            vg = c.vg_last
            if vg is not None and vg is not st["vg"]:
                st["vg"] = vg
                if vg.get("ok"):
                    st["vacc"] += vg["dth"]
            return st["vacc"] if c.vgyro is not None else None
        if c.f["imu"] and c.imu.raw is not None and c.imu.fresh(c.t_prev or 0.0):
            imu()
            return imu, "IMU"
        if c.vgyro is not None and c.f["camera"]:
            return cam, "camera gyro"
        return None, None

    def _turn_pwm(self):
        """The raw pivot PWM the search uses on the rover (so the check turns the way the search will), else None."""
        if not self.is_hw:
            return None
        return self.app.cfg["search"].get("turn_pwm")

    def _gyro_integrator(self):
        """Integral of the mount-corrected gyro z (scaled by imu.gyro_scale only: not yaw_scale) since creation."""
        c = self.app.core
        st = dict(last=None, t=None, acc=0.0)

        def read():
            fr = self.app.last_frame
            smp = fr.imu if fr is not None else None
            if smp is not None and smp is not st["last"] and smp.gyro is not None:
                z = float(c.imu.mount.vec(smp.gyro)[2]) * float(c.cfg["imu"].get("gyro_scale", 1.0))
                if st["t"] is not None:
                    st["acc"] += z * (fr.t - st["t"])
                st["last"], st["t"] = smp, fr.t
            return st["acc"]
        return read

    def _ref_tag(self):
        """(tag id, bearing rad) of the nearest tag in view, or None."""
        c = self.app.core
        if not c.obs_all:
            return None
        o = min(c.obs_all, key=lambda x: x.range_m)
        return o.id, math.atan2(o.p_robot[1], o.p_robot[0])

    def t_turn_check(self, s):
        c = self.app.core
        if not c.f["motion"]:
            return SKIPPED, "motion is off (stage 0)"
        getter, src = self._yaw_tracker()
        if getter is None:
            return SKIPPED, "needs a heading that measures rotation: the IMU (stage 2+), or the camera gyro (stage 1 with a textured view)"
        cfg = self.app.cfg
        rate = 0.3
        goal = math.radians(90.0)
        pwm = self._turn_pwm()
        have_tag = self._ref_tag() is not None
        self.ask("Next: the rover turns LEFT 90 deg slowly (about 17 deg/s), stops, then turns RIGHT 90 deg back to where it started. "
                 "Total rotation 180 deg at most (it stops itself if it turns the wrong way for 15 deg or more than 1.5 x the request). "
                 "Space needed: a free circle of about 1 m around the rover, on the floor." + (" A tag in view is used as an independent angle reference." if have_tag else
                 " Put a tag in view first for an independent angle reference (or you can type the real angle afterwards)."), ("Ready",))
        gyro = self._gyro_integrator()
        gyro()
        res = {}
        c0 = None
        for name, sg in (("left", 1.0), ("right", -1.0)):
            tag0 = self._ref_tag()
            fr0 = self.app.last_frame
            truth0 = fr0.truth[2] if (fr0 is not None and fr0.truth is not None) else None
            g0, h0 = gyro(), c.tracks["cmd"][2]
            y_start = getter()
            tr = guarded_turn(lambda w: self._set_turn(w, pwm), getter, self.now, self.sleep, lambda: self._cancel, sg * goal, rate,
                              lead_rad=math.radians(float(cfg["search"].get("turn_lead_deg", 0.0))) + stop_lead(rate, float(cfg["search"].get("turn_stop_lag_s", 0.15))),
                              settle_s=1.4, max_extra_deg=45.0, wrong_deg=15.0, abort_factor=1.5)
            self.app.core.override = None
            g1 = gyro()
            tag1 = self._ref_tag()
            tag_turn = None
            if tag0 is not None and tag1 is not None and tag0[0] == tag1[0]:
                tag_turn = -wrap(tag1[1] - tag0[1])            # the tag moves the other way in the image
            fr1 = self.app.last_frame
            truth_turn = wrap(fr1.truth[2] - truth0) if (truth0 is not None and fr1 is not None and fr1.truth is not None) else None
            res[name] = dict(tr=tr, gyro=g1 - g0, cmd=wrap(c.tracks["cmd"][2] - h0), tag=tag_turn, truth=truth_turn, sg=sg)
            if tr["status"] in ("sign", "overshoot", "no_heading", "cancelled"):
                break
            ref_now = tag_turn if tag_turn is not None else truth_turn
            if ref_now is not None and abs(ref_now) > 1.6 * goal:            # the heading reads far too little: do not turn that far again
                break
            self.sleep(0.6)
        ans = None
        if "right" in res and res["right"]["tag"] is None and res["left"]["tag"] is None and res["left"]["truth"] is None and not self.auto_answer:
            ans = self.ask("Optional: how many degrees did the rover REALLY turn left (protractor / tape mark)? Enter a number, or Skip.", ("Submit", "Skip"), number=True)
            try:
                ans = float(ans) if ans not in (None, "Skip", "Submit") else None
            except (TypeError, ValueError):
                ans = None
        info = {k: dict(status=v["tr"]["status"], measured_deg=round(math.degrees(v["tr"]["turned"]), 1), gyro_deg=round(math.degrees(v["gyro"]), 1),
                        command_model_deg=round(math.degrees(v["cmd"]), 1), tag_deg=None if v["tag"] is None else round(math.degrees(v["tag"]), 1),
                        truth_deg=None if v["truth"] is None else round(math.degrees(v["truth"]), 1),
                        overshoot_deg=round(math.degrees(v["tr"]["overshoot"]), 1), stop_lag_s=round(v["tr"]["lag_s"], 2),
                        rate_deg_s=round(math.degrees(v["tr"]["rate"]), 1)) for k, v in res.items()}
        info["source"] = src
        L = res["left"]
        yaw_l, gyro_l = L["tr"]["turned"], L["gyro"]
        msgs, level = [], PASS
        # ---- sign: a LEFT (counter-clockwise) command must give a positive rotation
        sign_ok = yaw_l > math.radians(5)
        if not sign_ok:
            level = FAIL
            tag_says = L["tag"]
            if src == "IMU" and abs(gyro_l) > math.radians(5) and (gyro_l > 0) != (yaw_l > 0):
                self.fix("imu.yaw_sign", -float(cfg["imu"]["yaw_sign"]))
                msgs.append(f"the IMU heading ({math.degrees(yaw_l):+.0f} deg) and the gyro ({math.degrees(gyro_l):+.0f} deg) disagree: imu.yaw_sign flipped")
            elif yaw_l > -math.radians(5) or L["tr"]["status"] in ("cancelled", "no_heading"):
                # it did not turn (stuck, motors off, cancelled): that says nothing about the wiring. Change nothing.
                msgs.append(f"a LEFT command gave no clear rotation ({math.degrees(yaw_l):+.0f} deg measured, turn {L['tr']['status']}): "
                            "nothing changed. Check that the motors run, the rover is not stuck, and the IMU / camera heading is live")
            else:
                new = not bool(cfg.get("hardware", {}).get("invert_turn", False))
                self.fix("hardware.invert_turn", new)
                msgs.append(f"a LEFT command turned the rover {'RIGHT' if yaw_l < 0 else 'nowhere'} ({math.degrees(yaw_l):+.0f} deg measured"
                            + (f", tag says {math.degrees(tag_says):+.0f}" if tag_says is not None else "")
                            + (f", ground truth {math.degrees(L['truth']):+.0f}" if L["truth"] is not None else "") + f"): hardware.invert_turn set to {new}"
                            + ("" if self.is_hw else " (simulation: the sides are wired the other way round)"))
        else:
            ref = None
            if L["tag"] is not None:
                ref, how = L["tag"], "tag bearing"
            elif L["truth"] is not None:
                ref, how = L["truth"], "simulator / Webots ground truth"
            elif ans:
                ref, how = math.radians(ans), "typed angle"
            if ref is not None and abs(yaw_l) > math.radians(10):
                k = ref / yaw_l
                info["scale_vs_reference"] = round(k, 3)
                if abs(k - 1.0) > 0.1:
                    new = round(float(cfg["imu"].get("yaw_scale", 1.0)) * k, 4)
                    self.fix("imu.yaw_scale", new)
                    level = WARN
                    msgs.append(f"the heading reads {math.degrees(yaw_l):.0f} deg but the {how} says {math.degrees(ref):.0f} deg: imu.yaw_scale = {new}")
            elif ref is None:
                msgs.append("no independent angle reference (no tag in view, no typed angle): the SIZE of the turn was not verified")
            if abs(gyro_l) > math.radians(10) and abs(yaw_l / gyro_l - 1.0) > 0.1 and src == "IMU":
                new = round(float(cfg["imu"].get("gyro_scale", 1.0)) * yaw_l / gyro_l, 6)
                self.fix("imu.gyro_scale", new)
                level = WARN if level == PASS else level
                msgs.append(f"the gyro integral ({math.degrees(gyro_l):.0f} deg) differs from the heading ({math.degrees(yaw_l):.0f} deg): imu.gyro_scale = {new}")
            wl = L["tr"]["rate"]
            if wl > 0.02 and pwm is None:
                gain = round(float(np.clip(wl / rate, 0.2, 1.5)), 3)
                if abs(gain - float(cfg["cmd_model"]["w_gain"])) > 0.05:
                    self.fix("cmd_model.w_gain", gain)
                    msgs.append(f"turn rate {math.degrees(wl):.0f} deg/s for a {math.degrees(rate):.0f} deg/s command: cmd_model.w_gain = {gain}")
            lag = float(np.mean([v["tr"]["lag_s"] for v in res.values() if v["tr"]["lag_s"] > 0] or [0.0]))
            if lag > 0:
                lag = round(float(np.clip(lag, 0.0, 1.0)), 2)
                self.fix("search.turn_stop_lag_s", lag)
                msgs.append(f"the rover keeps turning {math.degrees(L['tr']['overshoot']):.0f} deg after the stop command (stop lag {lag} s): search.turn_stop_lag_s = {lag}")
        st = L["tr"]["status"]
        if st == "overshoot":
            level = FAIL
            msgs.append(f"it turned {math.degrees(L['tr']['turned']):.0f} deg for a 90 deg request (more than 1.5 x): the heading source reads too little; see imu.yaw_scale / gyro_scale")
        if "right" in res:
            R = res["right"]
            if R["tr"]["turned"] > -math.radians(5) and sign_ok:
                level = FAIL
                msgs.append("the RIGHT turn did not give a negative rotation: the two directions are not symmetric (check the motor mapping)")
        head = f"left {math.degrees(yaw_l):+.0f} deg" + (f", right {math.degrees(res['right']['tr']['turned']):+.0f} deg" if "right" in res else "") + f" measured by {src} (asked +-90)"
        return level, head + (". " + "; ".join(msgs) if msgs else ". Direction and size are right."), info

    def _set_turn(self, w, pwm=None):
        """Command a pure turn through the core (safety and ramps apply); on the rover with the same raw pivot PWM the search uses."""
        self.app.core.override = (0.0, w, 1e18, pwm if (pwm and abs(w) > 1e-3) else None)

    def _yaw_rate(self, sec):
        y0, t0 = self.yaw_now(), time.time()
        if y0 is None:
            return None
        self.sleep(sec)
        y1 = self.yaw_now()
        return wrap(y1 - y0) / max(time.time() - t0, 1e-3)

    def t_turn_cal(self, s):
        io = self.app.io
        if getattr(io, "motor", None) is None:
            return SKIPPED, "no motor ESP32 attached (simulation/Webots)"
        has_imu = self.yaw_now() is not None
        go = self.ask("Next: the rover pivots in place with rising PWM (from 40, in short pulses) and stops at the first PWM that turns it; it never turns more than "
                      "about 150 degrees in all. Place it on the FLOOR with a free circle of 1 m around it. "
                      + ("The IMU measures the turn." if has_imu else "No IMU: press 'It is turning' as soon as it rotates."), ("Start", "Skip"))
        if go in (None, "Skip"):
            return SKIPPED, "skipped"
        found = None
        self._answer = None
        self._ev.clear()
        if not has_imu:
            self.prompt = dict(text="Pivot PWM is rising. Press the button the moment the rover starts turning.", options=["It is turning"], number=False)
        direction_ok = None
        yaw_start = self.yaw_now()
        for pwm in range(40, 221, 10):
            y_now = self.yaw_now()
            if yaw_start is not None and y_now is not None and abs(wrap(y_now - yaw_start)) > math.radians(150):
                break                                              # budget: this step never turns the rover more than about 150 deg in total
            cmd = DriveCommand(v=0.0, w=0.4, pwm_override=pwm)
            l, r = io.mix(cmd)
            self.app.raw_pwm = (l, r, time.time() + 1.2)
            self.step(s["id"])["msg"] = f"testing pivot PWM {pwm}"
            if has_imu:
                self.sleep(0.4)
                rate = self._yaw_rate(0.6)
                if rate is not None and abs(rate) > 0.08:
                    found, direction_ok = pwm, rate > 0
                    break
            else:
                self.sleep(1.0)
                if self._ev.is_set():
                    found = pwm
                    break
            self.app.raw_pwm = (0, 0, time.time() + 0.4)
            self.sleep(0.5)
        self.app.raw_pwm = (0, 0, time.time() + 0.5)
        self.sleep(0.5)
        self.prompt = None
        if found is None:
            return FAIL, "never turned up to PWM 220: check motor power, DIR pins and wheel friction", {}
        use = min(255, found + 20)
        self.fix("search.turn_pwm", use)
        msg = f"it started turning at PWM {found}; search.turn_pwm set to {use}"
        rate_meas = None
        if has_imu:
            cmd = DriveCommand(v=0.0, w=0.4, pwm_override=use)
            l, r = io.mix(cmd)
            self.app.raw_pwm = (l, r, time.time() + 2.0)
            self.sleep(0.5)
            rate_meas = self._yaw_rate(1.0)
            self.app.raw_pwm = (0, 0, time.time() + 0.5)
            self.sleep(0.5)
            if rate_meas is not None and abs(rate_meas) > 0.05:
                self.fix("search.turn_rate_rad_s", round(abs(rate_meas), 3))
                msg += f", measured turn rate {abs(rate_meas):.2f} rad/s"
            if direction_ok is False or (rate_meas is not None and rate_meas < 0):
                h = self.app.cfg["hardware"]
                self.fix("hardware.invert_turn", not h.get("invert_turn", False))
                msg += (". Commanded counter-clockwise turned CLOCKWISE: hardware.invert_turn toggled and applied (the motor mapping step decides swap_sides; "
                        "this one only reverses the turn direction). Run 'Turn direction and size' to verify.")
        return PASS, msg, dict(start_pwm=found, rate=rate_meas)

    def t_watchdog(self, s):
        m = getattr(self.app.io, "motor", None)
        if m is None:
            return SKIPPED, "no motor ESP32 attached (simulation/Webots)"
        self.ask("SAFETY: wheels raised or clear floor. The test commands a short drive then stops sending; the host must zero the motors.", ("Go", "Skip"))
        pwm = int(self.app.cfg["hardware"]["pwm_min"]) + 20
        m.set_pwm(pwm, pwm)
        self.sleep(0.6)
        moving = tuple(m.sent) != (0, 0)
        stopped_at = None
        t0 = time.time()
        while time.time() - t0 < 1.5:
            self.sleep(0.02)
            if tuple(m.sent) == (0, 0):
                stopped_at = time.time() - t0
                break
        if not moving:
            return FAIL, "motors did not start; cannot test", {}
        if stopped_at is None or stopped_at > 0.6:
            return FAIL, "host deadman did not zero the motors in time", dict(stopped_after=stopped_at)
        return PASS, f"host zeroed the command {stopped_at:.2f} s after commands stopped (firmware adds its own 300 ms timeout)", dict(stopped_after=round(stopped_at, 2))

    def t_mechanism(self, s):
        if not self.app.cfg["features"]["mechanism"]:
            return SKIPPED, "mechanism stage is off (stage < 6)"
        h = self.health["mechanism"]
        if not h["connected"]:
            return FAIL, "mechanism ESP32 did not answer HELLO,1 with ESP32_MECHANISM", h
        return PASS, "mechanism board answered", h
