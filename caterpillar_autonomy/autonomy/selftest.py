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
        ("camera", "Camera and tag scale", "Frame rate, sharpness, and tag range vs. a tape measure (fixes vision.tag_size_m).", "camera"),
        ("cam_intrinsics", "Camera intrinsics (chessboard)", "Hold a printed chessboard in front of the camera at many positions; computes the lens model. Sets camera.calibration_file.", "camera"),
        ("cam_yaw", "Camera yaw offset", "A tag straight ahead on the rover's centre line: its bearing must be 0. Fixes camera.yaw_deg (a skewed camera makes the rover drive off to one side).", "camera"),
        ("cam_lidar", "Camera / LiDAR alignment", "With a tag in view, compares its camera bearing and range with its pole in the LiDAR scan. Fixes lidar.yaw_deg.", "lidar"),
        ("depth_floor", "Depth camera floor calibration", "Clear floor in front: fits the floor plane. Sets depth.z_m and depth.pitch_deg (needed for crater detection).", "depth"),
        ("yolo_cal", "YOLO ground projection", "One rock at a measured distance: sets camera.pitch_deg so detections land at the right place on the map.", "yolo"),
        ("vo_check", "Visual odometry scale", "Drives 0.6 m forward and compares visual odometry with the reference distance.", "vo"),
        ("motors", "Motor mapping (left/right, direction)", "Detects swapped or reversed sides. Fixes swap_sides / invert_left / invert_right.", None),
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
        rows["lidar"] = h["lidar"]["connected"] and (h["lidar"].get("age_s") or 99) < 2.0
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

    def t_imu_mount(self, s):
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
            c.override = (0.0, 0.6, 1e18)                    # turn left to check the up axis sign
            for _, smp in self.imu_samples(1.5):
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
            how = self.ask("The rover will turn on the spot for 3 s (or turn it by hand about 90 degrees). Which?", ("Turn it", "By hand"))
        mount = c.imu.mount
        integ, yaw0, last, tl = 0.0, None, None, None
        if how == "Turn it":
            c.override = (0.0, 0.5, 1e18)
        else:
            self.ask("Press Ready, then within 4 s turn the rover by hand about 90 degrees.", ("Ready",))
        t_end = self.now() + (3.0 if how == "Turn it" else 4.0)
        while self.now() < t_end:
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

    # ------------------------------------------------------------------ perception alignment
    def t_cam_lidar(self, s):
        c = self.app.core
        if not (c.f["lidar"] and c.f["camera"]):
            return SKIPPED, "needs camera and LiDAR (stage 5)"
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
            dets = [x for x in c.yolo.last.get("dets", []) if x.kind == "rock"]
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
        a = self.ask("Optional tag scale check: put a tag square in front of the camera and measure the distance from the lens to the tag centre (metres, horizontal). Enter it, or Skip.", ("Submit", "Skip"), number=True)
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
            new = round(self.app.cfg["vision"]["tag_size_m"] * scale, 4)
            self.fix("vision.tag_size_m", new, rebuild=True)
            return PASS, f"range read {meas:.2f} m vs tape {true_r:.2f} m: tag_size_m corrected to {new} (applied on Save)", info
        return PASS, f"range accurate ({meas:.2f} m vs {true_r:.2f} m), {fps:.1f} fps", info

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
        rel = f"config/camera_calibration_{size[0]}x{size[1]}.yaml"
        with open(os.path.join(ROOT, rel), "w") as fh:
            yaml.safe_dump(res, fh)
        hfov = math.degrees(2 * math.atan2(size[0] / 2, res["fx"]))
        self.fix("camera.calibration_file", rel, rebuild=True)
        self.fix("camera.hfov_rad", round(math.radians(hfov), 4))
        msg = f"rms {rms:.2f} px over {len(obj)} views, fx {res['fx']:.0f}, hfov {hfov:.1f} deg; saved {rel} (applied on Save)"
        return (PASS if rms < 0.8 else WARN), msg + ("" if rms < 0.8 else ": rms is high, redo with a flatter board / more light"), res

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
        go = self.ask("Place the rover on the FLOOR with about 1 m of free space around it. It will pivot slowly in place with rising PWM until it turns. "
                      + ("The IMU measures the turn." if has_imu else "No IMU: press 'It is turning' as soon as it rotates."), ("Start", "Skip"))
        if go in (None, "Skip"):
            return SKIPPED, "skipped"
        found = None
        self._answer = None
        self._ev.clear()
        if not has_imu:
            self.prompt = dict(text="Pivot PWM is rising. Press the button the moment the rover starts turning.", options=["It is turning"], number=False)
        direction_ok = None
        for pwm in range(40, 221, 10):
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
                self.fix("hardware.swap_sides", not h["swap_sides"])
                msg += ". Commanded counter-clockwise turned CLOCKWISE: left/right are swapped, swap_sides toggled and applied."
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
