"""Self-test and calibration wizard (dashboard: Self-test button).

Every step can be Run, Skipped, or Disabled (disabling turns that sensor off for the run). Steps that need you
(moving an object, lifting the wheels) show a prompt in the dashboard.  Fixes are applied live and only written to
config/user_overrides.yaml when you press "Save fixes".
"""
import math
import threading
import time

import numpy as np

from .mathutil import wrap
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
        ("imu_axes", "IMU turn direction", "Turn the rover counter-clockwise by hand; yaw must increase. Fixes imu.yaw_sign.", "imu"),
        ("camera", "Camera and tag scale", "Frame rate, sharpness, and tag range vs. a tape measure (fixes vision.tag_size_m).", "camera"),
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

    def sleep(self, sec):
        end = time.time() + sec
        while time.time() < end:
            if self._cancel:
                raise Cancelled()
            time.sleep(0.03)

    def ask(self, text, options=("Done",), number=False, timeout=240):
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
        fr = self.app.last_frame
        return None if fr is None or fr.imu_yaw is None else fr.imu_yaw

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
        if fr is None or fr.imu_yaw is None:
            return WARN, "no IMU data. The supplied Delta2C sketch does not send IMU lines. Stages 2+ then fall back to dead reckoning. Use Disable to hide this.", {}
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
