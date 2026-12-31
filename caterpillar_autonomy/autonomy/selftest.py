"""Self-test and calibration wizard (dashboard: Self-test button).

Every step can be Run, Skipped, or Disabled (disabling turns that sensor off for the run). Steps that need you
(moving an object, lifting the wheels) show a prompt in the dashboard.  Fixes are applied live and only written to
config/user_overrides.yaml when you press "Save fixes".
"""
import collections
import math
import os
import threading
import time

import numpy as np

from .depth import DepthProcessor
from .imu import MountCalibrator
from .mathutil import wrap
from .selfmask import SelfMask
from .selftest_detail import detail_for
from .slam import detect_circles
from .turnguard import guarded_turn, stop_lead
from .types import DriveCommand

PENDING, RUNNING, WAITING, PASS, WARN, FAIL, SKIPPED, DISABLED, BLOCKED = (
    "pending", "running", "waiting", "pass", "warn", "fail", "skipped", "disabled", "blocked")

# Per step: deps = steps that must not FAIL before this one is worth running (guided order), mode = check (reads only) | adjust (proposes
# settings) | move (the rover moves), quick = part of the < 2 min "quick check" (no prompts, nothing changed), passive = can share one
# capture window with the other passive steps (the rover stands still, nothing is asked), est_s = typical rover time in seconds,
# todo = what to do when the step warns or fails (shown next to the result).
META = {
    "links": dict(deps=[], mode="check", quick=True, passive=False, est_s=1, todo="Connections tab: connect the board named in the message (motor, LiDAR / sensor board, camera, mechanism), wait for its green chip, run this step again."),
    "rc": dict(deps=["links"], mode="check", quick=False, passive=False, est_s=20, todo="Check the iBUS cable to the motor ESP32 and the CH5 switch assignment on the transmitter (high = manual)."),
    "bandwidth": dict(deps=["links"], mode="check", quick=True, passive=True, est_s=3, todo="Use the TCP LiDAR link (lidar_port tcp://192.168.4.1:8888) or reduce the scan output; a full serial link drops IMU lines."),
    "lidar_rate": dict(deps=["links"], mode="check", quick=True, passive=True, est_s=4, todo="Check the LiDAR motor supply and the baud rate / link; fewer than the minimum scans per second makes SLAM and the safety corridor unreliable."),
    "lidar_axes": dict(deps=["lidar_rate"], mode="adjust", quick=False, passive=False, est_s=40, todo="Scan with no object, then put ONE clear object 0.5 m in front, then to the left; do not move the rover."),
    "selfmask": dict(deps=["lidar_rate"], mode="adjust", quick=True, passive=True, est_s=6, todo="Clear everything but the rover from the 1.2 m around the LiDAR (people, boxes, walls) and repeat; with 'pivot' the step also proves that the masked returns move with the rover."),
    "imu": dict(deps=["links"], mode="check", quick=True, passive=True, est_s=4, todo="Let the rover sit still while it measures. The active BNO055 or RealSense IMU is checked; use the drift step for a stillness measurement."),
    "imu_board": dict(deps=["imu"], mode="check", quick=False, passive=False, est_s=3, todo="BNO055 only: connect the sensor board and check its IMUPLUS mode and wiring. This step is skipped for a RealSense-only setup."),
    "imu_cal": dict(deps=["imu_board"], mode="adjust", quick=False, passive=False, est_s=40, todo="BNO055 only: keep still for the gyro, then tilt slowly through all orientations until the calibration flags improve."),
    "imu_mount": dict(deps=["imu"], mode="adjust", quick=False, passive=False, est_s=15, todo="Rest the rover level, then push / drive it straight forward when asked; a rotated or tilted IMU needs this before any heading is trusted."),
    "imu_axes": dict(deps=["imu_mount"], mode="adjust", quick=False, passive=False, est_s=20, todo="Turn the rover counter-clockwise by hand about 45 degrees; keep it level."),
    "gyro_scale": dict(deps=["imu_axes"], mode="adjust", quick=False, passive=False, est_s=15, todo="Re-run on a flat floor; the ratio must be 1.00 (rad/s) or 57.3 (deg/s)."),
    "imu_drift": dict(deps=["imu"], mode="adjust", quick=False, passive=True, est_s=20, todo="Keep the rover completely still (no vibration, motors idle). Repeat after the selected IMU has warmed up if the measured drift is unsteady."),
    "camera": dict(deps=["links"], mode="adjust", quick=False, passive=False, est_s=10, todo="Clean the lens, check the light and the USB port (a 480p fallback or < 15 fps is a USB2 port / hub)."),
    "cam_focal": dict(deps=["camera"], mode="adjust", quick=False, passive=False, est_s=90, todo="Measure the PRINTED tag and the three distances with a tape, tag facing the camera squarely."),
    "cam_intrinsics": dict(deps=["camera"], mode="adjust", quick=False, passive=False, est_s=120, todo="Hold a flat printed chessboard at many positions and angles, sharp, filling the frame."),
    "cam_mount": dict(deps=["camera"], mode="adjust", quick=False, passive=False, est_s=60, todo="Lay out the tag pattern at the measured positions of calib_pattern in robot.yaml."),
    "cam_yaw": dict(deps=["camera"], mode="adjust", quick=False, passive=False, est_s=30, todo="Put a tag straight ahead on the rover's centre line, 2 m away, squarely facing it."),
    "filter_cal": dict(deps=["camera", "imu"], mode="adjust", quick=False, passive=True, est_s=10, todo="Stand 1.5-3 m from a tag, in good light, and do not touch the rover for 10 s."),
    "cam_lidar": dict(deps=["camera", "lidar_axes"], mode="adjust", quick=False, passive=False, est_s=8, todo="A tag whose pole is at LiDAR height, in view of both sensors."),
    "depth_floor": dict(deps=["links"], mode="adjust", quick=True, passive=True, est_s=3, todo="Clear flat floor 0.5-3 m in front of the depth camera, nothing standing on it."),
    "depth_tag": dict(deps=["camera", "depth_floor"], mode="adjust", quick=True, passive=True, est_s=5, todo="Hold a flat tag 1-3 m ahead, facing the camera, rover still; tag size and focal length disagree with the depth camera otherwise."),
    "yolo_cal": dict(deps=["cam_mount"], mode="adjust", quick=False, passive=False, est_s=30, todo="One rock at a measured distance straight ahead."),
    "vo_check": dict(deps=["camera"], mode="move", quick=False, passive=False, est_s=15, todo="Textured floor, good light; wheels on the ground."),
    "vo_scale": dict(deps=["cam_focal", "depth_floor"], mode="move", quick=False, passive=False, est_s=25, todo="Textured floor, nothing in the way, a tag 3-3.5 m ahead that stays in view while the rover drives 1.5 m; it blames the camera height / pitch or the tag size."),
    "motors": dict(deps=["links", "rc"], mode="move", quick=False, passive=False, est_s=20, todo="Wheels lifted, power cut-off in reach: a swapped or reversed side is fixed in hardware.swap_sides / invert_*."),
    "turn_check": dict(deps=["motors", "imu_axes"], mode="move", quick=False, passive=False, est_s=40, todo="Open floor 1 m around the rover; a wrong direction / size is fixed by invert_turn / yaw_scale."),
    "turn_cal": dict(deps=["turn_check"], mode="move", quick=False, passive=False, est_s=40, todo="Open floor, rover on its normal surface."),
    "rear_cal": dict(deps=["camera", "imu", "turn_check"], mode="move", quick=False, passive=False, est_s=170, todo="Rover 2.5-4 m in front of an upright tag of the size in vision.tag_size_m, free floor to the tag and 1 m all round. The front camera must be measured first ('Depth camera floor calibration')."),
    "watchdog": dict(deps=["motors"], mode="move", quick=False, passive=False, est_s=5, todo="The motor firmware must stop within its timeout when commands stop: check the ESP32 watchdog."),
    "mechanism": dict(deps=["links"], mode="check", quick=False, passive=False, est_s=3, todo="Connect the mechanism ESP32 (stage 6) and set its servo limits."),
    # the two steps below had no META entry (default mode / no 'what to do' text): added with the detail panel (v10 GUI)
    "encoders": dict(deps=["links"], mode="move", quick=False, passive=False, est_s=40, todo="Wheels raised and power cut-off in reach. A wrong sign is fixed by encoders.invert; no ENC lines means motor_esp32_v2 is not flashed or the encoders feature is off."),
    "auto_check": dict(deps=[], mode="move", quick=False, passive=False, est_s=25, todo="Read the lines marked WRONG and CHECK. Wheels on the floor, 1 m free all round, a tag upright 1.5-3 m straight ahead, nobody in view, then run it again."),
    "imu_compare": dict(deps=["imu"], mode="adjust", quick=False, passive=False, est_s=35, todo="Both IMUs must stream (imu.source bno055 or realsense). Keep still 20 s, then turn the rover smoothly about 90 degrees by hand."),
}


class Cancelled(Exception):
    pass


class NotMeasured(Exception):
    """A step ends without a result; the text says why, in plain words."""


# Full self-test without hands (v10 GUI): a step is UNATTENDED when it can run with nobody at the rover: no placing of objects or tags, no
# lifting of wheels, no hand turns. Quick-check steps are always included (as in the quick check). Every other step is listed as
# "skipped: needs you" with its 'what to do' text. Answers that make the rover turn on its own (about 20-35 degrees) are only given when
# the operator ticks "allow small motions"; otherwise the first answer that does not move the rover is taken.
MOTION_ANSWERS = ("Capture and pivot", "Pivot")
UNATTENDED = ("links", "bandwidth", "lidar_rate", "selfmask", "imu", "imu_board", "imu_drift", "camera", "depth_floor", "depth_tag", "mechanism")
# Everything that only needs a rover standing still, a tag in view and free floor: measured together in the 20 s the IMU drift takes anyway ("still" run).
STILL = ("bandwidth", "lidar_rate", "imu", "imu_drift", "camera", "depth_floor", "selfmask", "filter_cal", "depth_tag")
NEEDS_TAG = ("filter_cal", "depth_tag")


def circ_mean_deg(a):
    a = np.radians(np.asarray(a, float))
    return math.degrees(math.atan2(np.sin(a).mean(), np.cos(a).mean()))


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def scan_profile(scans, bin_deg=2.0):
    """Range (mm) per sensor-angle bin, median over several scans of the nearest return in the bin; inf = nothing there."""
    n = int(round(360.0 / bin_deg))
    P = np.full((len(scans), n), np.inf)
    for row, (angles, dist_mm) in zip(P, scans):
        d = np.asarray(dist_mm, float)
        ok = d > 0
        np.minimum.at(row, (np.floor(np.asarray(angles, float)[ok] / bin_deg).astype(int)) % n, d[ok])
    return np.median(P, axis=0)


def new_object_deg(background, now, bin_deg=2.0, lo=150.0, hi=1800.0, closer_mm=150.0, min_bins=2):
    """Angle (deg, sensor frame) and range (mm) of the nearest thing that is in `now` and was not in `background` (scan_profile), or None.
    The room, the rover's own parts and cables are in both, so only the object put down counts, however small its share of the scan."""
    idx = np.flatnonzero((now > lo) & (now < hi) & (now < background - closer_mm))
    if not len(idx):
        return None
    groups = [[int(idx[0])]]
    for i in idx[1:]:
        if i - groups[-1][-1] <= 2:
            groups[-1].append(int(i))
        else:
            groups.append([int(i)])
    if len(groups) > 1 and groups[0][0] + len(now) - groups[-1][-1] <= 2:     # one object across 0 deg
        groups[0] = groups.pop() + groups[0]
    groups = [g for g in groups if len(g) >= min_bins]
    if not groups:
        return None
    g = min(groups, key=lambda g: float(np.median(now[g])))
    return circ_mean_deg((np.asarray(g) + 0.5) * bin_deg), float(np.median(now[g]))


NO_BNO_TEXT = "No BNO055 board is connected; the BNO055 board and calibration checks do not apply. The selected IMU stream is checked separately."


def tag_view(cam, pitch_deg, z_m, top_m):
    """(from m, to m): distances at which a tag whose upper edge is top_m above the floor is whole in the picture, camera z_m high and pitch_deg down,
    rover level. to = inf: no limit by the picture edge. None: at no distance."""
    up, d = math.tan(math.atan2(cam.cy, cam.fy) - math.radians(pitch_deg)), top_m - z_m      # slope of the highest ray, tag edge above the lens
    if up >= 0.0:
        return (d / up if up > 1e-6 else math.inf) if d > 0.0 else 0.0, math.inf
    return None if d >= 0.0 else (0.0, d / up)


class SelfTest:
    STEPS = [
        ("links", "Connections", "Motor ESP32, LiDAR stream, camera, IMU lines, mechanism board.", None),
        ("rc", "Receiver / CH5", "Reads iBUS CH5. Flip the switch to manual and back.", None),
        ("bandwidth", "LiDAR link bandwidth", "Measured bytes/s against the serial link capacity.", "lidar"),
        ("lidar_rate", "LiDAR rate and coverage", "Scans per second, points per scan, angular coverage.", "lidar"),
        ("lidar_axes", "LiDAR axes (front / left, mirror)", "Scan without, then with an object in front, then to the left. Fixes lidar.yaw_deg and lidar.mirror.", "lidar"),
        ("selfmask", "Self-detection mask (LiDAR + depth)", "Rover standing still, nothing else within 1.2 m: returns of the rover's own arm / mast / cables are stored as a mask and never become obstacles. Optional pivot proves it.", "lidar"),
        ("imu", "IMU stream", "Rate, active source, calibration flags and stillness noise for the selected IMU.", "imu"),
        ("imu_board", "BNO055 board (if connected)", "Is the BNO055 present, in IMUPLUS mode (magnetometer OFF), with a stored calibration?", "imu"),
        ("imu_cal", "BNO055 calibration (BNO055 only)", "Keep still (gyro), then tilt gently (accelerometer); stores the offsets on the board (IMU_SAVE).", "imu"),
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
        ("depth_floor", "Depth camera floor calibration", "Clear floor in front: fits the floor plane. Sets depth.z_m and depth.pitch_deg (needed for crater detection), for a RealSense camera.* too: one device, one mount.", "depth"),
        ("depth_tag", "Depth marker and field of view", "Tag range from the picture vs the depth camera at several distances: finds a wrong vision.tag_size_m, focal length (camera.hfov_rad) or depth scale. Optional pivot checks the field of view with the gyro.", "depth"),
        ("yolo_cal", "YOLO ground projection", "One rock at a measured distance: sets camera.pitch_deg so detections land at the right place on the map.", "yolo"),
        ("vo_check", "Visual odometry scale", "Drives 0.6 m forward and compares visual odometry with the reference distance.", "vo"),
        ("vo_scale", "Visual odometry vs tag range", "Drives ~1.5 m toward a tag: VO and the tag range must agree; says whether camera height, pitch or tag size is off.", "vo"),
        ("motors", "Motor mapping (left/right, direction)", "Detects swapped or reversed sides. Fixes swap_sides / invert_left / invert_right.", None),
        ("encoders", "Wheel encoders (sign, ratio, counts per turn)", "Wheels raised: each side turns forward slowly; every wheel's encoder must count UP, both wheels of a side alike. "
         "Fixes encoders.invert; optionally measures encoders.counts_per_rev from a hand-turned wheel. (motor_esp32_v2 ENC lines)", "encoders"),
        ("turn_check", "Turn direction and size", "Turns LEFT 90 deg, then RIGHT 90 deg, slowly, and measures it with the IMU, the gyro and a tag: wrong direction (invert_turn / yaw_sign), wrong size (yaw_scale / gyro_scale), stop lag.", None),
        ("turn_cal", "Search-turn PWM calibration", "Ramps the pivot PWM until the rover turns. Sets search.turn_pwm and the turn rate.", None),
        ("rear_cal", "Rear camera (position, tilt, field of view)", "Turns slowly on the spot, one lap at each of 2-3 distances: the front camera measures a tag, the rear camera the same tag after half a lap. "
         "Sets camera_rear.x_m, y_m, z_m, pitch_deg, yaw_deg, hfov_rad and verified. Starts by itself 3 s after saying so; asks before it drives nearer.", "camera"),
        ("watchdog", "Command watchdog", "Motors must stop when commands stop arriving.", None),
        ("mechanism", "Mechanism board", "Handshake with the arm/dump ESP32 (stage 6).", "mechanism"),
        ("auto_check", "Automatic check (motors, encoders, IMU, cameras)", "Small moves by itself (about 20 s): finds mixed-up or reversed motors, dead or wrong encoders, a silent or "
         "mirrored IMU, a wrong camera angle, VO and LiDAR faults. Asks before it changes anything, then checks again.", None),
    ]

    def __init__(self, app):
        self.app = app
        self.steps = []
        for i, t, d, f in self.STEPS:
            m = META.get(i, {})
            self.steps.append(dict(id=i, title=t, desc=d, feature=f, status=PENDING, msg="", data={}, deps=list(m.get("deps", [])),
                                   mode=m.get("mode", "check"), quick=bool(m.get("quick")), passive=bool(m.get("passive")),
                                   est_s=m.get("est_s", 10), todo="", ran_at=None, dur_s=None, changes=[], needs_you=False))
        self.prompt = None
        self._answer = None
        self._ev = threading.Event()
        self.fixes = {}
        self.rebuild_needed = False
        self.worker = None
        self._cancel_all = False         # stop the whole run
        self._skips = set()              # step ids the operator skipped while they ran: only that step stops, the run goes on
        self._cur = None
        self._tl = threading.local()     # per step thread: the step id, batch (no prompts) flag
        self.cv = threading.Condition()  # notified by every control tick: waits are event driven instead of polling
        self.readonly = False            # quick check: fix() only RECORDS what it would change
        self.series = {}                 # step id -> {name: deque[(t, value)]}: the live plot of the running step
        self.quick_result = None
        self.mode = None                 # "all" | "quick" | "step" while running
        self.auto_answer = None          # tests: callable(text, options) -> answer, answers every prompt automatically
        self.on_tick = None              # called in every control tick while the automatic check runs (autocheck_run.py: its motion guard)
        self._spot_deg = self._looked_deg = 0.0      # degrees turned at this spot / while looking for a tag (rear camera step)
        self.may_turn = True             # standing-still stop: may the rover turn on the spot to find a tag
        self.allow_small = False         # full self-test: may the unattended steps pivot the rover by 20-35 degrees (see MOTION_ANSWERS)
        self.last_refusal = ""           # why the last run / full request was not started ("" = it was)
        self.full_result = None          # last full self-test report (full_report())

    @property
    def _cancel(self):
        """True when the whole run is cancelled OR the step running in THIS thread was skipped (every step's own checks use this)."""
        return self._cancel_all or (getattr(self._tl, "cur", None) in self._skips)

    @_cancel.setter
    def _cancel(self, v):
        self._cancel_all = bool(v)

    @property
    def current(self):
        return getattr(self._tl, "cur", None) or self._cur

    @current.setter
    def current(self, v):
        self._cur = v
        self._tl.cur = v

    def notify(self):
        cb = self.on_tick
        if cb is not None:
            cb()
        with self.cv:
            self.cv.notify_all()

    def plot(self, name, value, sid=None):
        """One point of the live plot of the running step (dashboard: Self-test, detail pane)."""
        sid = sid or self.current
        if sid is None or value is None:
            return
        d = self.series.setdefault(sid, {}).setdefault(name, collections.deque(maxlen=300))
        d.append((round(self.now(), 2), round(float(value), 4)))

    # ------------------------------------------------------------------ API used by the dashboard
    def snapshot(self):
        run = [x["id"] for x in self.steps if x["status"] in (RUNNING, WAITING)]
        cur = self._cur if self._cur in run else (run[0] if run else self._cur)
        # every step carries its detail (what it does / needs / measures, the live limits, what to do): the panel under the clicked row
        steps = [dict(x, detail=detail_for(x, self.app.cfg, META.get(x["id"], {}).get("todo", ""))) for x in self.steps]
        return dict(steps=steps, prompt=self.prompt, fixes=self.fixes, busy=bool(self.worker and self.worker.is_alive()),
                    current=cur, running=run, rebuild_needed=self.rebuild_needed, mode=self.mode, quick_result=self.quick_result,
                    full=self.full_result, allow_small=self.allow_small,
                    series={k: {n: list(v)[-120:] for n, v in d.items()} for k, d in self.series.items() if k in run or k == cur or k == self._last_done()},
                    est_total_s=sum(x["est_s"] for x in self.steps if x["status"] in (PENDING, RUNNING, WAITING)))

    def _last_done(self):
        done = [x for x in self.steps if x.get("ran_at")]
        return max(done, key=lambda x: x["ran_at"])["id"] if done else None

    def step(self, sid):
        return next(s for s in self.steps if s["id"] == sid)

    def run(self, sid="all", quick=False, resume=False, turn=True):
        """resume=True (guided run of everything): steps that already PASSED in this session are not repeated (saves the time of a
        re-run after a skip, a failed step or a cancel); a failed / skipped / pending step runs again. turn=False: no step turns the rover without asking."""
        if self.worker and self.worker.is_alive():
            self.last_refusal = "a self-test is already running: cancel it first"
            return False
        self.last_refusal = ""
        self.may_turn = bool(turn)
        self._cancel = False
        self.mode = "quick" if quick else (sid if sid in ("all", "still") else "step")
        self.app.core.stop()
        self.worker = threading.Thread(target=self._run, args=(sid, quick, False, bool(resume)), daemon=True, name="selftest")
        self.worker.start()
        return True

    def run_quick(self):
        """Quick check (< 2 min): re-verify what can be measured without touching the rover or the settings; nothing is asked, nothing changes."""
        return self.run("all", quick=True)

    def run_full(self, allow_small=False):
        """Full self-test without hands: the quick check plus every UNATTENDED step, in dependency order. Nothing is applied: the proposals
        are listed in full_report() and applied only by apply_proposals() (one confirmed button). Zero motion unless allow_small."""
        if self.worker and self.worker.is_alive():
            self.last_refusal = "a self-test is already running: cancel it first"
            return False
        self.last_refusal = ""
        self._cancel = False
        self.mode = "full"
        self.allow_small = bool(allow_small)
        self.may_turn = True
        self.full_result = None
        self.app.core.stop()                             # as run(): no mission drives the rover while the self-test runs
        self.worker = threading.Thread(target=self._run_full, daemon=True, name="selftest")
        self.worker.start()
        return True

    def run_still(self, turn=True):
        """All standing-still measurements at once, in front of a tag the rover looks for itself (STILL). Starts at once, asks nothing. turn=False: it never turns."""
        return self.run("still", turn=turn)

    def _run_full(self):
        try:
            self._run("all", quick=True, full=True)
        finally:
            self.allow_small = False
            self.full_result = self.full_report()

    def skip(self, sid):
        """Skip ONE step. A running step stops (its own checks see the skip flag); the rest of the run continues."""
        s = self.step(sid)
        if s["status"] in (RUNNING, WAITING):
            self._skips.add(sid)
            self.app.raw_pwm = None
            self.app.core.override = None
            self._ev.set()
        s["status"], s["msg"] = SKIPPED, "skipped by operator"

    def disable(self, sid):
        s = self.step(sid)
        if self.current == sid:
            self.cancel()
        if s["feature"]:
            self.app.command("feature", {"name": s["feature"], "on": False})
        s["status"], s["msg"] = DISABLED, f"{s['feature'] or 'step'} disabled for this run"

    def answer(self, value):
        p = self.prompt
        if not p or (not p["number"] and value not in p["options"]):     # a second click on the button of the previous question answers nothing
            return
        self._answer = value
        self._ev.set()

    def cancel(self):
        self._cancel = True
        self.app.raw_pwm = None
        self.app.core.override = None
        self._ev.set()

    def save(self):
        from . import calreport
        for path, v in self.fixes.items():
            if path != "selfmask.mask":
                self.app.set_param(path, v, persist=True)
        if getattr(self, "_mask_pending", False) and self.app.core.selfmask is not None:
            self.app.core.selfmask.save()
            self._mask_pending = False
        calreport.record(self.app.cfg, {k: ("stored" if k == "selfmask.mask" else v) for k, v in self.fixes.items()}, step="self-test")
        if self.rebuild_needed:
            self.app.rebuild()
            self.rebuild_needed = False
        n = len(self.fixes)
        for s in self.steps:
            for ch in s["changes"]:
                if ch["state"] == "applied":
                    ch["state"] = "saved"
        self.fixes = {}
        return n

    def discard(self, path):
        """Take one proposed value back: the setting returns to what it was before the step (it was applied live, never saved)."""
        for s in self.steps:
            for ch in reversed(s["changes"]):
                if ch["path"] == path and ch["state"] == "applied":
                    try:
                        if path == "selfmask.mask":
                            sm = self.app.core.selfmask
                            sm.lidar_r, sm.depth, sm.depth_shape = self._mask_old
                            sm._dcache = None
                            self._mask_pending = False
                        elif ch["before"] is not None:
                            self.app.set_param(path, ch["before"], persist=False)
                    except Exception as e:                      # noqa: BLE001  reported, the setting keeps its value
                        return f"could not restore {path}: {e!r}"
                    ch["state"] = "discarded"
                    self.fixes.pop(path, None)
                    return True
        return False

    def report(self):
        from . import calreport
        return calreport.build(self)

    VERDICT = {PASS: "PASS", WARN: "WARN", FAIL: "FAIL", BLOCKED: "BLOCKED", SKIPPED: "SKIPPED", DISABLED: "DISABLED"}

    def full_report(self):
        """Results page of the full self-test: PASS / WARN / FAIL per step (the steps that need the operator are listed with the reason from
        their 'what to do' text), every proposed setting, and the overall verdict. Nothing here changes a setting."""
        rows = []
        for s in self.steps:
            if s["needs_you"]:
                verdict, why = "SKIPPED: needs you", META.get(s["id"], {}).get("todo", "")
            else:
                verdict = self.VERDICT.get(s["status"], str(s["status"]).upper())
                why = s["todo"] if s["status"] in (WARN, FAIL) else ""
            rows.append(dict(id=s["id"], title=s["title"], verdict=verdict, msg=s["msg"], why=why))
        proposals = [dict(step=s["id"], title=s["title"], path=ch["path"], before=ch["before"], after=ch["after"], rebuild=bool(ch.get("rebuild")))
                     for s in self.steps for ch in s["changes"] if ch["state"] == "proposed"]
        ran = [s["status"] for s in self.steps if not s["needs_you"]]
        if FAIL in ran or BLOCKED in ran:
            overall = FAIL
        elif WARN in ran:
            overall = WARN
        else:
            overall = PASS
        counts = collections.Counter(r["verdict"] for r in rows)
        return dict(when=time.strftime("%H:%M:%S"), allow_small=self.allow_small, overall=overall, rows=rows, proposals=proposals,
                    counts=dict(counts), msg=(f"{counts.get('PASS', 0)} pass, {counts.get('WARN', 0)} warn, {counts.get('FAIL', 0)} fail, "
                                              f"{counts.get('SKIPPED: needs you', 0)} skipped (needs you); {len(proposals)} proposed change(s), "
                                              "nothing applied yet"))

    def apply_proposals(self):
        """The one button of the full self-test. Every proposal goes through the same path as 'Save fixes' (app.set_param with persist,
        recorded in the calibration ledger; a change that needs it triggers one rebuild). selfmask.mask is NOT applied here: it stores the
        mask of what the rover sees at that moment, so it needs the self-detection step run on its own; nor is the tag size. Refused while a self-test runs."""
        if self.worker and self.worker.is_alive():
            return dict(ok=False, msg="refused: a self-test is running")
        from . import calreport
        applied, skipped, rebuild = {}, [], False
        for s in self.steps:
            for ch in s["changes"]:
                if ch["state"] != "proposed":
                    continue
                if ch["path"] in ("selfmask.mask", "vision.tag_size_m"):          # the tag size: only after a person confirmed it in its step
                    skipped.append(ch["path"])
                    continue
                self.app.set_param(ch["path"], ch["after"], persist=True)
                ch["state"] = "saved"
                applied[ch["path"]] = ch["after"]
                rebuild = rebuild or bool(ch.get("rebuild"))
        if applied:
            calreport.record(self.app.cfg, applied, step="full self-test")
        if rebuild:
            self.app.rebuild()
        if self.full_result is not None:
            self.full_result = self.full_report()
        msg = f"applied {len(applied)} setting(s)" + (f"; not applied: {', '.join(skipped)} (run its step on its own)" if skipped else "")
        self.app.core._event(f"full self-test: {msg}", "INFO", "config")
        return dict(ok=True, applied=applied, skipped=skipped, rebuilt=rebuild, msg=msg)

    # ------------------------------------------------------------------ helpers for steps
    def _failed_deps(self, s):
        return [d for d in s["deps"] if self.step(d)["status"] == FAIL]

    def _blocked_by(self, s):
        """Only a step that moves the rover waits for its dependencies: every measuring step runs anyway and says what failed before it
        (one missing sensor used to take the whole chain behind it out of the run)."""
        return self._failed_deps(s) if s["mode"] == "move" else []

    def _exec(self, s, batch=False):
        """One step, in the calling thread (a worker thread for passive batches)."""
        self._tl.cur = s["id"]
        self._tl.batch = batch
        self._cur = s["id"]
        t0, w0 = self.now(), time.time()
        s["status"], s["msg"], s["data"], s["changes"], s["todo"] = RUNNING, "", {}, [], ""
        self.series.pop(s["id"], None)
        try:
            res = getattr(self, "t_" + s["id"])(s)
            s["status"], s["msg"] = res[0], res[1]
            if len(res) > 2:
                s["data"] = res[2]
        except Cancelled:
            if s["status"] not in (SKIPPED, DISABLED):
                s["status"], s["msg"] = SKIPPED, "cancelled"
        except Exception as e:                                   # noqa: BLE001  a broken step is a result, not a crash
            s["status"], s["msg"] = FAIL, f"test error: {e!r}"
        finally:
            if not batch:
                self.app.raw_pwm = None
                self.app.core.override = None
        if s["id"] in self._skips:                               # skipped while running: keep that result, forget the flag
            self._skips.discard(s["id"])
            s["status"], s["msg"] = SKIPPED, "skipped by operator"
        self._tl.cur = None                                      # the run loop thread must not look like the finished step
        self._finish(s, t0, w0)

    def _finish(self, s, t0, w0):
        """Result bookkeeping: duration, time, readonly drift, the 'what to do' text."""
        s["dur_s"] = round(self.now() - t0, 1)
        s["ran_at"] = time.strftime("%H:%M:%S")
        if self.readonly:
            drift = [c for c in s["changes"] if c["state"] == "proposed" and self._differs(c["before"], c["after"])]
            if drift and s["status"] == PASS:
                s["status"] = WARN
            if drift:
                s["msg"] += " | would change: " + "; ".join(f"{c['path']} {c['before']} -> {c['after']}" for c in drift)
        if s["status"] in (WARN, FAIL):
            bad = self._failed_deps(s)
            if bad:
                s["msg"] += " | first check: " + ", ".join(self.step(b)["title"] for b in bad) + " (failed)"
            s["todo"] = META.get(s["id"], {}).get("todo", "")

    def _differs(self, a, b):
        tol = float(((self.app.cfg.get("calibration") or {}).get("quick_tol_rel", 0.03)))
        try:
            return abs(float(a) - float(b)) > tol * max(abs(float(a)), abs(float(b)), 1e-6)
        except (TypeError, ValueError):
            return a != b

    def _best_tag(self):
        """(range m, bearing rad, id) of the tag to measure with: the one nearest to 2 m, None = none in view."""
        obs = list(self.app.core.obs_all or ())
        if not obs:
            return None
        o = min(obs, key=lambda o: abs(o.range_m - 2.0))
        return float(o.range_m), math.atan2(o.p_robot[1], o.p_robot[0]), o.id

    def _see_tag(self, sec):
        """As _best_tag, but seen in two NEW pictures within `sec`: an old sighting says nothing about now."""
        end, last, n = self.now() + sec, self.app.core.obs_all, 0
        while self.now() < end:
            self.sleep(0.05)
            obs = self.app.core.obs_all
            if obs is not last:
                last, n = obs, n + 1 if obs else 0
                if n >= 2:
                    return self._best_tag()
        return None

    def _look_for_tag(self):
        """Turn on the spot in slow steps, one lap at most, until a tag at a usable distance is in view, then face it. -> (tag or None, what happened).
        Stops at once when the rover drives instead of turning or does not turn: the motor directions may not have been checked yet."""
        c, far = self.app.core, float((self.app.cfg.get("tagdepth") or {}).get("max_range_m", 4.0))
        good = lambda b: b is not None and 0.7 <= b[0] <= far               # noqa: E731
        tag = self._see_tag(1.5)
        if good(tag) and abs(tag[1]) < math.radians(20.0):
            return tag, "already in view"
        if not c.f["motion"] or self._yaw_unwrapped()() is None:
            return tag, "it cannot turn by itself (motion off, or no IMU heading)"
        self.say("self-test: no tag in view, the rover TURNS on the spot in 3 s to look for one. Cancel stops it")
        for x in self.steps:
            if x["msg"] == "looking for a tag":
                x["msg"] = "no tag in view: TURNING on the spot in 3 s to look for one (Cancel stops it)"
        self.sleep(3.0)
        lap, turned, best = min(360.0, float(self.app.cfg["search"].get("spin_cap_deg", 720.0))), 0.0, None      # best: tag too near / far, heading there
        while turned < lap and not good(tag):
            why = {}
            get, t0, d0 = self._yaw_unwrapped(), self.now(), c.dist_total
            get()

            def stop():
                if good(self._best_tag()):
                    why["w"] = "tag"
                elif c.dist_total - d0 > 0.15:
                    why["w"] = "it drove instead of turning: run 'Motor mapping' first"
                elif self.now() - t0 > 2.5 and abs(get() or 0.0) < math.radians(4.0):
                    why["w"] = "it did not turn (blocked, stuck, E-STOP or manual mode?)"
                return self._cancel or bool(why)
            tr = self._pivot(40.0, settle_s=0.4, stop=stop)
            if self._cancel:
                raise Cancelled()
            turned += abs(math.degrees(tr["turned"]))
            self._looked_deg = turned
            tag = self._see_tag(0.6)
            if best is None or tag is not None and abs(tag[0] - 2.0) < abs(best[0] - 2.0):
                best = tag or best
            if why.get("w") not in (None, "tag") or (tr["status"] != "ok" and not why):
                return tag, why.get("w") or f"the turn was stopped ({tr['status']}): run 'Turn direction and size'"
        if not good(tag):
            return None, f"no tag between 0.7 and {far:g} m in one turn" + (f" (tag {best[2]} is {best[0]:.1f} m away)" if best else "")
        if abs(tag[1]) > math.radians(12.0):
            self._looked_deg = turned + abs(math.degrees(self._pivot(math.degrees(tag[1]), rate=0.3, settle_s=0.6)["turned"]))
            tag = self._see_tag(1.5)
        return tag, f"found after turning {turned:.0f} deg" if tag else "lost again while turning towards it"

    def _station(self, live):
        """One stop for all passive steps, without a question: find a tag, stand still, measure everything at the same time."""
        want = [x for x in live if x["id"] in NEEDS_TAG]
        t0 = self.now()
        if want:
            live[0]["status"], live[0]["msg"] = RUNNING, "looking for a tag"
            try:
                tag, how = self._look_for_tag() if self.may_turn else (self._see_tag(2.0), "it was told not to turn")
            except Cancelled:
                raise
            except Exception as e:                                # noqa: BLE001  the other measurements still run
                tag, how = None, f"the search failed: {e!r}"
            self.app.core.override = None
            if tag is None:
                for x in want:                                    # WARN, not skipped: a later guided run tries it again
                    x["status"], x["msg"], x["todo"] = WARN, f"not measured, no tag in view: {how}", META[x["id"]]["todo"]
                live = [x for x in live if x not in want]
            else:
                self.say(f"self-test: tag {tag[2]} at {tag[0]:.1f} m, {how}")
            self.sleep(0.5)
        self._run_batch(live, ordered=True)
        took, alone = self.now() - t0, sum(x.get("dur_s") or 0.0 for x in live)
        self.say(f"self-test: {len(live)} measurements in one stop of {took:.0f} s (one after the other: {alone:.0f} s)")

    def _run_batch(self, batch, ordered=False):
        """Passive steps (rover still, nothing asked) share ONE capture window: they run in parallel threads, the wall / rover time is the
        longest of them, not the sum. ordered: a step waits for those of the batch it depends on and is blocked when one fails."""
        if not batch:
            return
        done = {b["id"]: threading.Event() for b in batch}

        def one(b):
            try:
                for d in b["deps"] if ordered else ():
                    while d in done and not done[d].wait(0.05):
                        if self._cancel_all:
                            break
                if self._cancel_all:
                    b["status"], b["msg"] = SKIPPED, "cancelled"
                elif ordered and any(d in done for d in self._blocked_by(b)):
                    self._block(b)
                else:
                    self._exec(b, True)
            finally:
                done[b["id"]].set()
        if len(batch) == 1:
            self._exec(batch[0], batch=False)
            return
        ths = [threading.Thread(target=one, args=(b,), daemon=True, name="st_" + b["id"]) for b in batch]
        for t in ths:
            t.start()
        for t in ths:
            t.join()

    def _run(self, sid, quick=False, full=False, resume=False):
        self.readonly = bool(quick or full)             # quick check and full self-test: proposals are recorded, nothing is applied
        try:
            for s in self.steps:                        # full self-test: the steps that need the operator are listed as skipped, not run
                s["needs_you"] = bool(full) and not (s["quick"] or s["id"] in UNATTENDED)
                if s["needs_you"]:
                    s["status"], s["msg"], s["data"], s["changes"], s["todo"] = SKIPPED, "skipped: needs you. " + META[s["id"]]["todo"], {}, [], ""
                    s["ran_at"] = None
            if sid == "still":
                live = [s for s in self.steps if s["id"] in STILL and s["status"] != DISABLED]
                if live:
                    self._station(live)
                return
            order = [s for s in self.steps if (sid == "all" or s["id"] == sid) and (not (quick or full) or s["quick"] or s["id"] in UNATTENDED)
                     and not s["needs_you"] and not (s["status"] in (SKIPPED, DISABLED) and sid == "all")
                     and not (resume and sid == "all" and s["status"] == PASS)]
            groups = {}                                           # passive steps share one capture window per group (guided run only)
            if sid == "all":
                for s in order:
                    if s["passive"]:
                        # one stop for all; only the LiDAR mask waits for its own place, after the LiDAR axes it is computed with
                        late = s["id"] == "selfmask" and self.app.core.f["lidar"] and not (quick or full)
                        groups.setdefault("late" if late else "one", []).append(s)
            # the stop is where its first member is (it only needs the links; steps that need each other wait for each other)
            trigger = {id(g[-1] if k == "late" else g[0]): g for k, g in groups.items()}
            member = {id(x) for g in groups.values() for x in g}
            for s in order:
                if self._cancel_all:
                    break
                if id(s) in trigger:
                    live = [x for x in trigger[id(s)] if not self._blocked_by(x) or (quick or full)]
                    for x in trigger[id(s)]:
                        if x not in live:
                            self._block(x)
                    if quick or full or len(live) < 2:
                        # full self-test with small motions allowed: the two steps that pivot come after the others, a turn would spoil the IMU drift
                        turn = [x for x in live if self.allow_small and x["id"] in ("selfmask", "depth_tag")]
                        self._run_batch([x for x in live if x not in turn])
                        for x in turn:
                            if not self._cancel_all:
                                self._exec(x)
                    else:
                        self._station(live)
                    continue
                if id(s) in member:
                    continue
                bad = self._blocked_by(s) if (sid == "all" and not (quick or full)) else []
                if bad:
                    self._block(s)
                    continue
                self._exec(s)
            if quick and not full:
                steps = [x for x in self.steps if x["quick"]]
                worst = FAIL if any(x["status"] == FAIL for x in steps) else (WARN if any(x["status"] == WARN for x in steps) else PASS)
                self.quick_result = dict(status=worst, steps=[dict(id=x["id"], status=x["status"], msg=x["msg"]) for x in steps],
                                         when=time.strftime("%H:%M:%S"),
                                         msg=f"{sum(1 for x in steps if x['status'] == PASS)} of {len(steps)} checks pass; nothing was changed")
        except Cancelled:                                         # cancelled while it asked or looked for a tag
            self.app.core.override = None
            for s in self.steps:
                if s["status"] in (WAITING, RUNNING):
                    s["status"], s["msg"] = SKIPPED, "cancelled"
        finally:
            self.readonly = False
            self._cur = None
            self.mode = None
            self.prompt = None

    def _block(self, s):
        bad = self._blocked_by(s)
        s["status"], s["msg"] = BLOCKED, "blocked: " + ", ".join(self.step(b)["title"] for b in bad) + " failed"
        s["todo"] = "Fix the failed step first, then run this one."

    def now(self):
        """Control-loop time (simulation time in the simulator, monotonic time on the rover)."""
        t = self.app.core.t_prev
        return t if t is not None else time.time()

    def sleep(self, sec):
        """Wait `sec` of control-loop time. Event driven: the app notifies after every tick, so a wait ends within one tick of its time."""
        end, w_end = self.now() + sec, time.time() + sec * 50 + 5      # wall guard if the loop is paused
        with self.cv:
            while self.now() < end and time.time() < w_end:
                if self._cancel:
                    raise Cancelled()
                self.cv.wait(0.05)

    def ask(self, text, options=("Done",), number=False, timeout=240, sid_status=None):
        if getattr(self._tl, "batch", False):                           # others measure at the same time: nothing is asked and the rover never moves
            return self._default_answer(options, number, still=True)
        if self.auto_answer is not None:
            return self.auto_answer(text, list(options))
        if self.readonly:                                               # quick check / full self-test: nothing is asked
            return self._default_answer(options, number)
        self._answer = None
        self._ev.clear()
        self.prompt = dict(text=text, options=list(options), number=number, step=(sid_status or self.step(self.current))["id"])
        (sid_status or self.step(self.current))["status"] = WAITING
        t0 = time.time()
        while not self._ev.wait(0.1):
            if self._cancel or time.time() - t0 > timeout:
                self.prompt = None
                raise Cancelled()
        self.prompt = None
        (sid_status or self.step(self.current))["status"] = RUNNING if sid_status is None else PENDING
        if self._cancel:
            raise Cancelled()
        return self._answer

    def _default_answer(self, options, number, still=False):
        """The answer taken when nobody is asked. The first answer that does not move the rover; a pivot answer only with allow_small."""
        if number:
            return None
        opts = list(options)
        motion = [o for o in opts if o in MOTION_ANSWERS]
        if motion and self.allow_small and not still:
            return motion[0]
        return next((o for o in opts if o not in MOTION_ANSWERS), opts[0])

    def say(self, text):
        self.app.notes.append(text)

    def fix(self, path, value, rebuild=False):
        """A step PROPOSES a setting. Normally it is applied live (the next steps need it) and kept pending until 'Save fixes'; the dashboard
        can take it back (`discard`). In the quick check it is only recorded."""
        from .app import get_path
        sid = self.current
        st = self.step(sid) if sid else None
        try:
            before = get_path(self.app.cfg, path)
        except Exception:                                        # noqa: BLE001
            before = None
        if st is not None:
            st["changes"] = [c for c in st["changes"] if c["path"] != path] + [dict(
                path=path, before=before, after=value, state="proposed" if self.readonly else "applied", rebuild=bool(rebuild))]
        if self.readonly:
            return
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
        if not self.is_hw and not hasattr(self.app.io, "health_links"):
            h = self.health
            if not h["motor"]["connected"]:
                return PASS, "simulation: no serial links to check (run this step on the rover)", h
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
            if self.is_webots:
                return SKIPPED, "Webots: the simulated rover has no radio receiver", m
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
        cal = self.app.cfg.get("calibration") or {}
        info = dict(scan_hz=l["scan_hz"], points=len(sc.xy), coverage=round(cover, 2))
        self.plot("scans/s", l["scan_hz"])
        if l["scan_hz"] < float(cal.get("lidar_min_hz", 3.0)):
            return FAIL, f"only {l['scan_hz']} scans/s (check LiDAR motor supply and baud)", info
        if l["scan_hz"] < float(cal.get("lidar_warn_hz", 5.0)):
            return WARN, f"{l['scan_hz']} scans/s is low: SLAM and the safety corridor work on old data (LiDAR motor supply / link)", info
        if len(sc.xy) < float(cal.get("lidar_min_points", 150)):
            return WARN, f"only {len(sc.xy)} points/scan", info
        if cover < 0.9:
            return WARN, f"only {int(cover * 100)}% of the 10-degree sectors have returns: the LiDAR is partly blocked (cable, mast) - the 'Self-detection mask' step shows what", info
        return PASS, f"{l['scan_hz']} scans/s, {len(sc.xy)} points, {int(cover * 100)}% of 10-degree sectors have returns", info

    def _raw_profile(self, n=6, timeout=8.0):
        """scan_profile of n NEW LiDAR scans, or None when the stream does not deliver them (the last scan stays readable for ever)."""
        got, last, t0 = [], self.app.io.raw_scan(), self.now()
        while len(got) < n and self.now() - t0 < timeout:
            raw = self.app.io.raw_scan()
            if raw is not None and raw is not last:
                last = raw
                got.append((raw[0], raw[1]))
            self.sleep(0.05)
        return scan_profile(got) if len(got) == n else None

    def t_lidar_axes(self, s):
        if self.app.io.raw_scan() is None and self.app.cfg["profile"] != "hardware":
            return SKIPPED, "simulation: LiDAR frame is defined by the world file"
        silent = "the LiDAR sends no new scans (check its USB cable and motor power), then run this step again"
        def shot(text, button):
            """Waits for the button that names THIS scan, then scans."""
            self.ask(text, (button,))
            got = self._raw_profile()
            self.say(f"LiDAR axes: {'scan taken' if got is not None else 'no new scans'} ({button})")
            return got

        bg = shot("Scan 1 of 3, WITHOUT the object: take the box away and stand at least 1 m from the rover. Do not move the rover from now on. "
                  "Nothing is scanned until you press the button.", "No object: scan now")
        if bg is None:
            return FAIL, silent, {}
        found = []
        for where, text, button in (
                ("in front", "Scan 2 of 3: put the box about 0.5 m directly IN FRONT of the rover (the direction it drives forward).", "Box is in front: scan now"),
                ("on the left", "Scan 3 of 3: MOVE the box about 0.5 m to the rover's LEFT side (left when looking forward).", "Box is on the left: scan now")):
            note = f"Front seen at {found[0][1] / 1000:.2f} m. " if found else "Empty scan taken. "
            for attempt in range(3):                        # a box not there yet is asked for again, the earlier scans are kept
                now = shot(note + text + " Press the button when it is there.", button)
                if now is None:
                    return FAIL, silent, {}
                o = new_object_deg(bg, now)
                if o is None:
                    why = (f"nothing new seen {where} (0.15-1.8 m). The object must reach the LiDAR's height, stand nearer than what is behind it, "
                           "and was not there for the first scan")
                elif found and abs(abs(wrap180(o[0] - found[0][0])) - 90) >= 30:
                    moved = wrap180(o[0] - found[0][0])
                    why = f"object moved {moved:.0f} deg in sensor angle, expected about +-90. Was it moved a quarter turn?"
                else:
                    break
                note = f"NOT ACCEPTED: {why}. "
            else:
                return FAIL, why, {}
            found.append(o)
        f, l = found
        mirror = wrap180(l[0] - f[0]) < 0                  # about +90 or -90, checked above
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

    # ------------------------------------------------------------------ v8: self-detection mask, depth marker check
    def _raw_scans(self, n, timeout=20.0):
        """n distinct LiDAR scans in the robot frame, range gated and footprint-filtered but NOT masked (the mask is what is being made)."""
        from .lidar_proc import filter_scan
        out, last, t0 = [], None, self.now()
        while len(out) < n and self.now() - t0 < timeout:
            fr = self.app.last_frame
            if fr is not None and fr.lidar is not None and fr.lidar is not last and fr.lidar_new:
                last = fr.lidar
                out.append(filter_scan(fr.lidar, self.app.cfg).xy)
                self.plot("scans", len(out))
            self.sleep(0.05)
        return out

    def _raw_depths(self, n, timeout=20.0):
        out, last, t0 = [], None, self.now()
        while len(out) < n and self.now() - t0 < timeout:
            fr = self.app.last_frame
            if fr is not None and fr.depth is not None and fr.depth is not last and fr.depth_new:
                last = fr.depth
                out.append(fr.depth)
            self.sleep(0.05)
        return out

    def _yaw_unwrapped(self):
        st = dict(last=None, acc=0.0)

        def get():
            y = self.yaw_now()
            if y is None:
                return None
            if st["last"] is not None:
                st["acc"] += wrap(y - st["last"])
            st["last"] = y
            return st["acc"]
        return get

    def _pivot(self, deg, rate=0.5, settle_s=1.0, stop=None):
        """Turn in place by deg with the turn guards; returns the guarded_turn result."""
        cfg = self.app.cfg
        get = self._yaw_unwrapped()
        get()
        tr = guarded_turn(lambda w: self._set_turn(w, self._turn_pwm()), get, self.now, self.sleep, stop or (lambda: self._cancel), math.radians(deg), rate,
                          lead_rad=stop_lead(rate, float(cfg["search"].get("turn_stop_lag_s", 0.15))), settle_s=settle_s, max_extra_deg=30.0, wrong_deg=15.0)
        self.app.core.override = None
        return tr

    def t_selfmask(self, s):
        core, cfg = self.app.core, self.app.cfg
        sm = core.selfmask
        cal = cfg.get("calibration") or {}
        if sm is None:
            return SKIPPED, "self-detection mask is off (selfmask.enabled) or neither LiDAR nor depth is on"
        c, lc = sm.c, cfg["lidar"]
        have_l, have_d = bool(core.f["lidar"]), core.depth is not None
        if self.readonly:                                              # quick check: compare with the stored mask, change nothing
            sc = self._raw_scans(5, 8.0)
            if not sc:
                return (FAIL if have_l else SKIPPED), "no LiDAR scans", {}
            near = max(sm.check_scan(x, lc)["near_unmasked"] for x in sc)
            nb = int(np.isfinite(sm.lidar_r).sum()) if sm.lidar_r is not None else 0
            if near > int(cal.get("mask_near_warn", 5)):
                return WARN, (f"{near} returns closer than {c['lidar_max_m']:g} m are not in the mask ({nb} bins masked): a new part on the rover, or an obstacle right next to it"), dict(near=near, bins=nb)
            return PASS, f"{nb} LiDAR bins masked, no unmasked return within {c['lidar_max_m']:g} m", dict(near=near, bins=nb)
        opt = self.ask(f"Self-detection mask: put the rover STILL in open space. NOTHING except the rover's own parts may be within {c['lidar_max_m']:g} m of the LiDAR "
                       f"or {c['depth_max_m']:g} m of the depth camera (no people, boxes, walls, cables you can remove). Arm / bucket in the position it has while driving. "
                       "'Capture and pivot' also turns the rover about 35 degrees and keeps only what moved WITH the rover (needs wheels on the ground, free space).",
                       ("Capture", "Capture and pivot", "Skip"))
        if opt == "Skip":
            return SKIPPED, "skipped by operator"
        new = SelfMask(cfg, core._event)
        new.c = dict(sm.c)
        info, pivot_ok = {}, False
        sc_a = self._raw_scans(int(c["min_scans"]) + 4, 25.0) if have_l else []
        dp_a = self._raw_depths(int(c["min_frames"]) + 3, 25.0) if have_d else []
        if have_l and len(sc_a) < int(c["min_scans"]):
            return FAIL, f"only {len(sc_a)} LiDAR scans in the capture time (need {c['min_scans']}): LiDAR rate too low, see 'LiDAR rate and coverage'", {}
        if have_d and len(dp_a) < int(c["min_frames"]):
            return FAIL, f"only {len(dp_a)} depth frames (need {c['min_frames']}): depth stream too slow", {}

        def cal_depth(frames):
            d0 = frames[0]
            m = SelfMask(cfg)
            m.c = dict(sm.c)
            m.calibrate_depth([f.depth for f in frames], intr=(d0.fx, d0.fy, d0.cx, d0.cy), mount=cfg["depth"])
            return m
        if have_l:
            new.calibrate_lidar(sc_a, lc)
        if have_d:
            md = cal_depth(dp_a)
            new.depth, new.depth_shape = md.depth, md.depth_shape
        if opt == "Capture and pivot":
            tr = self._pivot(35.0)
            if tr["status"] not in ("ok",):
                self._pivot(-tr.get("turned", 0.0) * 180 / math.pi) if abs(tr.get("turned", 0.0)) > 0.05 else None
                return FAIL, f"the pivot failed ({tr['status']}): nothing stored. Check the turn direction step, or capture without the pivot", dict(turn=tr)
            self.sleep(0.5)
            sc_b = self._raw_scans(int(c["min_scans"]) + 4, 25.0) if have_l else []
            dp_b = self._raw_depths(int(c["min_frames"]) + 3, 25.0) if have_d else []
            if have_l and sc_b:
                other = SelfMask(cfg)
                other.c = dict(sm.c)
                other.calibrate_lidar(sc_b, lc)
                new.lidar_r = SelfMask.combine_lidar(new.lidar_r, other.lidar_r, float(c["lidar_tol_m"]))
            if have_d and dp_b:
                new.combine_depth(cal_depth(dp_b).depth)
            self._pivot(-math.degrees(tr["turned"]))
            pivot_ok = True
        nb = int(np.isfinite(new.lidar_r).sum()) if new.lidar_r is not None else 0
        nc = int(new.depth.sum()) if new.depth is not None else 0
        deg = nb * float(c["lidar_bin_deg"])
        frac = (nc / float(new.depth.size)) if new.depth is not None else 0.0
        info = dict(lidar_bins=nb, lidar_deg=round(deg, 1), depth_cells=nc, depth_frac=round(frac, 3), pivot=pivot_ok, scans=len(sc_a), frames=len(dp_a))
        # residual check: with the new mask applied, nothing near and unmasked may remain (a person walking by, a swinging cable)
        if have_l:
            hold = sm.lidar_r
            sm.lidar_r = new.lidar_r
            chk = self._raw_scans(6, 8.0)
            sm.lidar_r = hold
            left = max([new.check_scan(x, lc)["near_unmasked"] for x in chk] or [0])
            info["unmasked_near_after"] = left
            if left > int(cal.get("mask_near_warn", 5)):
                return FAIL, (f"{left} returns within {c['lidar_max_m']:g} m are still not in the mask after the capture: something was moving next to the rover. "
                              "Clear the area and repeat (the old mask is kept)"), info
        if deg > float(cal.get("mask_max_deg", 90)) or frac > float(cal.get("mask_max_depth_frac", 0.2)):
            return FAIL, (f"the mask would hide {deg:.0f} degrees of LiDAR and {frac * 100:.0f} % of the depth image: that is the WORLD, not the rover. "
                          f"Move the rover away from walls / people (nothing within {c['lidar_max_m']:g} m) or use 'Capture and pivot'. Nothing stored"), info
        self._stage_mask(sm, new)
        parts = []
        if have_l:
            parts.append(f"LiDAR {nb} bins ({deg:.0f} deg)")
        if have_d:
            parts.append(f"depth {nc} cells ({frac * 100:.1f} % of the image)")
        msg = "mask built: " + ", ".join(parts) + (". Pivot confirmed that these returns move with the rover" if pivot_ok else
                                                   ". NOT verified by a pivot: if anything else stood within the range it is masked too")
        if nb == 0 and nc == 0:
            return PASS, "no part of the rover is seen by the LiDAR / depth camera: the mask is empty (nothing hidden)", info
        return (PASS if pivot_ok else WARN), msg + ". Applied live, stored on 'Save fixes'", info

    def _stage_mask(self, sm, new):
        """Apply the new mask live; the file is written by save(); discard('selfmask.mask') restores the old one."""
        self._mask_old = (sm.lidar_r, sm.depth, sm.depth_shape)
        sm.lidar_r, sm.depth, sm.depth_shape = new.lidar_r, new.depth, new.depth_shape
        sm._dcache = None
        sm.meta.update(new.meta)
        self._mask_pending = True
        st = self.step(self.current)
        st["changes"] = [c for c in st["changes"] if c["path"] != "selfmask.mask"] + [dict(
            path="selfmask.mask", before="previous mask", after="new mask", state="applied")]
        self.fixes["selfmask.mask"] = "new mask"

    def t_depth_tag(self, s):
        from . import tagdepth
        core, cfg = self.app.core, self.app.cfg
        c = cfg["tagdepth"]
        cal = cfg.get("calibration") or {}
        if core.depth is None or not core.f["camera"]:
            return SKIPPED, "needs the camera and the depth camera"
        if not c.get("aligned", True):
            return SKIPPED, "tagdepth.aligned is false: the depth image is not registered to the colour image"
        cam = core.cam
        samples, pos_notes = [], []

        def grab(n, tmax=14.0):
            got, t0, last = [], self.now(), None
            while len(got) < n and self.now() - t0 < tmax:
                img, dep = core.last_image, core.last_depth
                if img is not last and dep is not None and core.obs_all:
                    last = img
                    o = min(core.obs_all, key=lambda o: o.range_m)
                    smp, why = tagdepth.sample_from_obs(o, dep, cam, c)
                    if smp is not None and abs(core.v_prev) < float(c["max_speed_mps"]):
                        got.append(smp)
                        self.plot("tag range / depth", smp["ratio"])
                self.sleep(0.05)
            return got
        self.say("Depth marker check: hold a FLAT tag 1-3 m straight ahead of the camera, facing it, in good light, rover still.")
        first = grab(14)
        samples += first
        if not first:
            return FAIL, "no tag with a usable depth: tag not in view / not flat / outside 0.7-4 m / the depth camera does not see it (check 'Depth camera floor calibration' and the depth stream)", {}
        pos_notes.append(f"{np.median([x['z_depth'] for x in first]):.2f} m")
        for k in (2, 3):
            a = self.ask(f"Position {k} of 3 (optional but separates a scale error from an offset): move the rover about 0.7 m further from the tag (or let it back up), "
                         "still facing the tag, then press Done.", ("Done", "Back up 0.7 m", "Skip"))
            if a == "Skip":
                break
            if a == "Back up 0.7 m":
                self.drive_for(-0.15, 0.0, 4.7)
            more = grab(14)
            if not more:
                break
            samples += more
            pos_notes.append(f"{np.median([x['z_depth'] for x in more]):.2f} m")
        tape = None
        if not self.readonly:
            tape = self._number("Optional: tape-measure the distance from the camera lens to the tag NOW (metres) to check the depth camera's own scale, or Skip.", None)
        fx_rot = None
        piv = self.ask("Optional field-of-view check with the gyro: the rover pivots +-20 degrees and the tag's movement in the image is compared with the turn "
                       "(needs the tag to stay in view). Press Pivot or Skip.", ("Pivot", "Skip"))
        if piv == "Pivot":
            u0 = [o.center_px[0] for o in core.obs_all][:1]
            # towards the tag's side, so that it crosses the picture: with the camera 16 cm left of the middle the tag stands right of the picture's
            # centre, always turning left pushed it out of view and the check was left out without a word
            tr1 = self._pivot(-20.0 if u0 and u0[0] > cam.cx else 20.0)
            self.sleep(0.6)
            o1 = [o.center_px[0] for o in core.obs_all][:1]
            self._pivot(-math.degrees(tr1["turned"]))
            if u0 and o1 and tr1["status"] == "ok":
                fx_rot = tagdepth.fov_from_rotation(u0[0], o1[0], tr1["turned"], cam)
        trust = "focal" if (cam.note or "").startswith(("factory", "calibration")) or cfg["camera"].get("calibration_file") else "auto"
        r = tagdepth.solve(samples, cam, float(cfg["vision"]["tag_size_m"]), trust=trust, fx_rot=fx_rot, tape=tape, c=c)
        info = {k: v for k, v in r.items() if k != "fix"}
        info.update(positions=pos_notes, fx_rot=None if fx_rot is None else round(fx_rot, 1), fx_cfg=round(cam.fx, 1), trust=trust)
        if fx_rot:
            dev = abs(fx_rot / cam.fx - 1.0)
            info["fov_check_pct"] = round(dev * 100, 1)
            r["text"] += f". Pivot check: focal length {fx_rot:.0f} px vs {cam.fx:.0f} px in use ({dev * 100:+.1f} %)" + ("" if dev < 0.04 else " - the field of view IS off")
        elif piv == "Pivot":
            r["text"] += ". The field-of-view turn gave no result: the tag left the picture, the turn failed or it was too small"
        for path, val in r["fix"].items():
            if path == "vision.tag_size_m" and not self.readonly:       # a printed tag has the size it has: never changed without a person saying so
                a = ("Keep" if getattr(self._tl, "batch", False) else
                     self.ask(f"The tag and the depth camera disagree. Only if you MEASURED the black square and it is {val:.4f} m: set vision.tag_size_m "
                              f"(now {float(cfg['vision']['tag_size_m']):.4f})? Otherwise keep it.", ("Set the tag size", "Keep")))
                if a != "Set the tag size":
                    r["text"] += ". The tag size was NOT changed"
                    continue
            self.fix(path, val)
        if r.get("depth_scale") and abs(r["depth_scale"] - 1.0) > 0.03 and not r["fix"]:
            self.fix("tagdepth.depth_scale", round(float(c.get("depth_scale", 1.0)) * r["depth_scale"], 4))
            r["text"] += f". Depth scale {r['depth_scale']:.3f} from the tape: tagdepth.depth_scale set"
        lvl = {"pass": PASS, "warn": WARN, "fail": FAIL}[r["status"]]
        return lvl, r["text"], info

    def t_imu(self, s):
        health = self.health
        h = health.get("lidar") or {}
        ih = health.get("imu") or {}
        fr = self.app.last_frame
        if fr is None or (fr.imu_yaw is None and fr.imu is None):
            return WARN, ("no live IMU samples. Check the RealSense IMU stream or the BNO055 sensor-board connection; "
                          "without an IMU the rover uses LiDAR / dead reckoning. Use Disable to hide this."), {}
        ys = []
        for _ in range(30):
            y = self.yaw_now()
            if y is not None:
                ys.append(y)
            self.sleep(0.1)
        sd = math.degrees(float(np.std(np.unwrap(ys)))) if len(ys) > 5 else 99
        imu = self.app.io.raw_imu() or {}
        src = ((fr.aux or {}).get("imu_src") or imu.get("src") or ih.get("source") or "")
        driver = ih.get("driver") or ((fr.aux or {}).get("imu_fusion") or {}).get("base")
        rate_hz = h.get("imu_hz")
        if src == "realsense" or (src == "fused" and driver == "realsense"):
            rates = (ih.get("realsense") or {}).get("rates_hz")
            if isinstance(rates, (list, tuple)) and len(rates) > 1:
                rate_hz = rates[1]              # gyro rate; accel can run at a different rate
        source_label = {"realsense": "RealSense", "bno055": "BNO055", "bno085": "BNO085"}.get(src, src or "IMU")
        if src == "fused":
            source_label = f"fused IMU ({'RealSense' if driver == 'realsense' else driver or 'primary'})"
        info = dict(source=src or None, rate_hz=rate_hz, noise_deg=round(sd, 2),
                    cal=[imu.get(k) for k in ("sys", "gyro", "accel", "mag")])
        if sd > float((self.app.cfg.get("calibration") or {}).get("imu_noise_warn_deg", 1.0)):
            return WARN, f"{source_label} yaw wanders {sd:.1f} deg while still; repeat after warm-up or run the IMU drift step", info
        if rate_hz is not None and rate_hz < 15:
            return WARN, f"{source_label} IMU rate low ({rate_hz} Hz)", info
        return PASS, f"{source_label} IMU alive, noise {sd:.2f} deg", info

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

    # ------------------------------------------------------------------ BNO055 board-specific steps
    def _no_bno_by_design(self):
        """No connected source can provide a BNO055, so BNO-specific checks do not apply."""
        has = getattr(self.app.io, "has_bno_board", None)
        return has is not None and not has()

    def t_imu_board(self, s):
        if not self.is_hw:
            return SKIPPED, "simulator / Webots: no sensor board"
        io = self.app.io
        if self._no_bno_by_design():
            return SKIPPED, NO_BNO_TEXT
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
        if self._no_bno_by_design():
            return SKIPPED, NO_BNO_TEXT
        if io.sensor_link is None or not io.stream.imu_present:
            return FAIL, "no IMU data from the sensor board"

        def cal():
            smp = io.stream.imu
            return smp.cal if smp is not None else (0, 0, 0, 0)
        self.say("Leave the rover COMPLETELY STILL on the floor for a few seconds (gyro calibration).")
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
        # through ROS the brain talks to the Webots controller over the network (RosIO): the profile tells what is behind it
        return self.app.io.__class__.__name__ == "WebotsIO" or (self.app.io.__class__.__name__ == "RosIO" and self.app.cfg.get("profile") == "webots")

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
        msg = (f"mount found (rotation {ang:.0f} deg from 'x forward, z up'); peak push {res['peak_acc']:.2f} m/s^2, "
               f"push straightness {res['straightness']:.2f} ({res['push_samples']} samples). Applied.")
        data = dict(R=R.tolist(), straightness=res["straightness"])
        straight_min = float((self.app.cfg.get("calibration") or {}).get("mount_straight_warn", 0.8))
        if res["straightness"] < straight_min:                      # applied, but a sideways wobble in the push may tilt the forward axis
            return WARN, msg + " Push was not straight: repeat with a straighter push for a better result.", data
        return PASS, msg, data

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
        self.say("Keep the rover completely still for 20 s (heading drift measurement).")
        cal = self.app.cfg.get("calibration") or {}
        t_wait = self.now()
        while self.now() - t_wait < 10.0:                  # a rover still coasting from the previous step is not drift: wait until it is still
            ya = self.yaw_now()
            self.sleep(0.5)
            yb = self.yaw_now()
            if ya is not None and yb is not None and abs(math.degrees(wrap(yb - ya))) / 0.5 < 1.0:
                break
        y0, t0 = self.yaw_now(), self.now()
        acc, yp, half = 0.0, y0, None
        while self.now() - t0 < 20.0:
            self.sleep(0.2)
            y = self.yaw_now()
            if y is not None:
                acc += wrap(y - yp)
                yp = y
            if half is None and self.now() - t0 >= 10.0:
                half = acc
            self.plot("yaw drift deg", math.degrees(acc))
        T = self.now() - t0
        rate = abs(math.degrees(acc)) / (T / 60.0)
        r1 = abs(math.degrees(half or 0.0)) / (min(T, 10.0) / 60.0)
        r2 = abs(math.degrees(acc - (half or 0.0))) / (max(T - 10.0, 1e-3) / 60.0)
        unsteady = abs(r1 - r2) > float(cal.get("drift_halves_ratio", 0.5)) * max(r1, r2, 1.0) and abs(r1 - r2) > 1.5
        val = round(max(0.3, rate * 1.5), 2)
        info = dict(drift_deg_min=round(rate, 3), first_half=round(r1, 2), second_half=round(r2, 2))
        if rate > float(cal.get("drift_fail_deg_min", 10.0)):
            return FAIL, (f"drift {rate:.1f} deg/min while still is far too large for a BNO055 gyro: the rover moved / vibrated, or the gyro is not calibrated "
                          "(run 'BNO055 calibration', let it warm up). Not applied"), info
        if unsteady:
            self.fix("imu.yaw_drift_deg_per_min", val)
            return WARN, (f"drift {r1:.1f} deg/min in the first half and {r2:.1f} in the second: not steady (warming up, or something moved). "
                          f"Assuming {val} deg/min; repeat after 5 minutes of warm-up"), info
        self.fix("imu.yaw_drift_deg_per_min", val)
        lvl = PASS if rate < float(cal.get("drift_warn_deg_min", 3.0)) else WARN
        return lvl, f"drift {rate:.2f} deg/min while still (halves {r1:.1f} / {r2:.1f}); the filter now assumes {val} deg/min (with margin)", info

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
        self.say("Keep the rover completely still for 20 s (noise and bias of both gyros).")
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
        self.say("Point the rover at a tag 1-3 m away, with its pole (or a post under it) visible to the LiDAR and nothing else near it.")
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
        self.say("Clear the floor 0.5-3 m in front of the depth camera (flat, nothing standing on it).")
        fits = []
        dc, cal = self.app.cfg["depth"], self.app.cfg.get("calibration") or {}
        # Only planes that would be accepted below are looked for: seen from 0.6 m up, a wall 2 m ahead fills more of the picture than the floor before
        # it, and the step failed on the wall although the floor was in plain view (2026-12-23).
        near = dict(prior_pitch_deg=float(dc.get("pitch_deg", 0.0)), max_angle_deg=float(cal.get("floor_max_pitch_change_deg", 25.0)),
                    prior_z_m=float(dc["z_m"]) if dc.get("z_m") is not None else None, max_z_dev_m=float(cal.get("floor_max_z_change_m", 0.3)))
        last, t0 = None, self.now()
        while len(fits) < 6 and self.now() - t0 < 10.0:           # somebody walking through the picture does not end it: it goes on looking
            self.sleep(0.3)
            d = c.last_depth
            if d is not None and d is not last:
                last = d
                r = DepthProcessor(self.app.cfg).fit_floor(d, **near)
                if r:
                    fits.append(r)
        if len(fits) < 3:
            return FAIL, "could not fit a floor plane (too few valid depth pixels near the floor). A rock, wall or person close in front of the camera hides the floor", {}
        z = round(float(np.median([f["z_m"] for f in fits])), 3)
        p = round(float(np.median([f["pitch_deg"] for f in fits])), 2)
        rms = float(np.median([f["rms"] for f in fits]))
        spread = float(np.ptp([f["z_m"] for f in fits]))
        roll = round(float(np.median([f.get("roll_deg", 0.0) for f in fits])), 1)
        info = dict(fits=fits, rms_m=round(rms, 4), z_spread_m=round(spread, 4), roll_deg=roll)
        self.plot("floor rms mm", rms * 1000.0)
        if rms > float(cal.get("floor_rms_fail_m", 0.03)):
            return FAIL, (f"the floor is not flat enough to fit a plane (RMS {rms * 1000:.0f} mm): clear objects, cables and sand ridges from the "
                          "0.5-3 m in front of the camera and repeat. Not applied"), info
        if abs(p - float(dc.get("pitch_deg", 0.0))) > float(cal.get("floor_max_pitch_change_deg", 25.0)) or abs(z - float(dc.get("z_m", z))) > float(cal.get("floor_max_z_change_m", 0.3)):
            return FAIL, (f"the plane found (height {z} m, pitch {p} deg) is far from the mounted depth camera (depth.z_m {dc.get('z_m')}, depth.pitch_deg {dc.get('pitch_deg')}): "
                          "it is probably a wall or a large object, not the floor. Aim the rover at open floor (no wall in the lower half of the image) or correct "
                          "depth.z_m / pitch_deg by hand if the mount really changed. Not applied"), info
        self._mount_fix("depth", z_m=z, pitch_deg=p)
        more = []
        if abs(roll) > 2.0:
            more.append(f"the camera leans {abs(roll):.1f} deg to one side (or the rover does): straighten it, the software takes it as level")
        if self._one_device() and c.cam is not None:              # does the measured tilt still let it see the tags?
            tops = [float(m.get("center_z", 0.45)) + 0.5 * float(m.get("size_m") or self.app.cfg["vision"]["tag_size_m"]) for m in (self.app.cfg.get("markers") or {}).values()]
            seen = [tag_view(c.cam, p, z, x) for x in tops]
            if seen:
                far = 0.0 if None in seen else min(x[1] for x in seen)
                info["tags_whole_to_m"] = None if math.isinf(far) else round(far, 1)
                if far < 5.0:
                    more.append(f"at this tilt the picture ends below the tags beyond {far:.1f} m: tilt the camera up (by calculation, field of view "
                                f"{math.degrees(2 * math.atan2(c.cam.width / 2.0, c.cam.fx)):.0f} deg)")
        if more:
            return WARN, f"floor plane: camera height {z} m, pitch {p} deg down. Applied. But " + "; ".join(more), info
        if spread > float(cal.get("floor_z_spread_m", 0.02)) or rms > float(cal.get("floor_rms_warn_m", 0.015)):
            return WARN, (f"floor plane: camera height {z} m, pitch {p} deg down, but the fits scatter ({spread * 1000:.0f} mm in height, {rms * 1000:.0f} mm RMS): "
                          "a moving rover / uneven floor / bumpy depth. Applied; repeat on a flat floor to confirm"), info
        return PASS, f"floor plane: camera height {z} m, pitch {p} deg down, flatness {rms * 1000:.0f} mm RMS, repeatable to {spread * 1000:.0f} mm. Applied.", info

    def t_filter_cal(self, s):
        """Stationary rover, tag in view: scatter of the tag fixes = measurement noise. Compares it with the configured tag sigma and fixes
        ekf.tag_sigma_pos0 / ekf.tag_sigma_yaw0; the per-filter error against the tags comes from the passive statistics (Vision tab)."""
        core = self.app.core
        if not core.f["ekf"] or not core.ekf.initialised:
            return SKIPPED, "needs the pose filter (stage 4+) with a pose"
        self.say("Put the rover STILL, 1.5-3 m in front of a tag with the tag in view, and do not touch it. It measures for 10 s.")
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
        # A rover standing still sees the SAME error in every frame, so little scatter does not mean an accurate tag: before 2026-12-23 this set
        # 1 cm and the filter then trusted every tag blindly. The scatter may only raise the assumed error.
        new_p, new_y = max(new_p, float(c["tag_sigma_pos0"])), max(new_y, float(c["tag_sigma_yaw0"]))
        if new_p == float(c["tag_sigma_pos0"]) and new_y == float(c["tag_sigma_yaw0"]):
            return PASS, (f"tag {tid} at {rng:.1f} m: fix scatter {sp * 100:.1f} cm / {math.degrees(syaw):.1f} deg, less than the filter assumes "
                          f"({model_pos * 100:.1f} cm / {math.degrees(model_yaw):.1f} deg). Kept: errors that stay the same in every frame do not show here"), info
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
        self._mount_fix("camera", pitch_deg=pitch)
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
            self._mount_fix("camera", z_m=z_new)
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
        cc = self.app.cfg["camera"]
        for _ in range(25):
            t = list(core.obs_all or ())
            if t:                                          # the tape starts at the LENS, range_m at the rover's centre: 0.2 m further back on the CAD rover (read +8 % at 3 m)
                rs.append(min(math.hypot(o.p_robot[0] - cc["x_m"], o.p_robot[1] - cc["y_m"]) for o in t))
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
                return WARN, err + f": camera.hfov_rad set to {hfov_new} (applied live) from ONE distance, which cannot tell a wrong tape distance from a wrong lens. Run 'Camera focal length' to confirm it.", info
            if ch == "Fix the tag size":
                self.fix("vision.tag_size_m", tag_new)
                return WARN, err + f": vision.tag_size_m set to {tag_new}, from ONE distance. (This hides a wrong field of view at this one distance; visual odometry stays wrong if the FOV is.)", info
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
                    rows.append((o.size_px, math.atan2(o.p_robot[1], o.p_robot[0]), o.range_m, math.hypot(o.center_px[0] - core.cam.cx, o.center_px[1] - core.cam.cy), o.id))
            self.sleep(0.02)
        if len(rows) < max(5, n // 3):
            return None
        a = np.array([r[:4] for r in rows])
        return dict(size_px=float(np.median(a[:, 0])), bearing=float(np.median(a[:, 1])), range=float(np.median(a[:, 2])), off_px=float(np.median(a[:, 3])), n=len(rows),
                    id=int(rows[-1][4]), spread_pct=round(100.0 * float(np.std(a[:, 0]) / max(np.median(a[:, 0]), 1e-6)), 2))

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
        typed = self._number(f"Measure the PRINTED tag with a ruler: the edge of its BLACK square, in metres. The config says {size_cfg:.4f} m. "
                             f"Type the measured size and press Submit, or Skip to keep {size_cfg:.4f}.", None)
        size, size_measured = (size_cfg if typed is None else typed), typed is not None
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
        spread, need = max([p["d"] for p in pts], default=0.0) - min([p["d"] for p in pts], default=0.0), float((cfg.get("calibration") or {}).get("focal_min_spread_m", 0.5))
        if len(pts) < 2 or spread < need:
            # nearly the same distance three times fits ANY focal length / offset pair (Webots through ROS: the rover was blocked, 3.06 / 3.05 / 3.05 m, "pass" with +363 cm)
            return FAIL, (f"need the tag at 2-3 clearly different measured distances: they span {spread:.2f} m, at least {need:.1f} m is needed "
                          "(did the rover or the tag really move?). Nothing changed"), dict(points=pts)
        d = np.array([p["d"] for p in pts])
        side, away = np.array([p["size_px"] for p in pts]), np.array([p["off_px"] for p in pts])
        # A tag beside the image centre looks bigger than in it (flat picture plane: 1/cos across, 1/cos^2 along the way out). A camera tilted down 12 deg
        # sees every tag there: the focal length came out 3 % too long (2026-12-23). So the size is first turned into the size at the centre.
        for _ in range(4):
            a_, b_ = np.polyfit(d, 1.0 / side, 1)                  # 1/side = (d + c) / (fx * size)
            if a_ <= 0:
                break
            sec = np.hypot(1.0, away * a_ * size)                  # 1/cos of the angle off the centre, with the focal length found so far
            side = np.array([p["size_px"] for p in pts]) * 2.0 / (sec + sec ** 2)
        a_, b_ = np.polyfit(d, 1.0 / side, 1)
        fx0 = float(np.median(side * d / size))                      # no offset: side = fx * size / d
        off = float(b_ / a_) if a_ > 0 else None
        if off is None or abs(off) > 0.60:
            return FAIL, ("the tag does not get smaller with the typed distance" if off is None else f"the fit wants an absurd range offset of {off * 100:+.0f} cm") + (
                ": the tape distances or the tag size are wrong, so no focal length can be trusted. Nothing changed; measure again"), dict(
                points=pts, offset_cm=None if off is None else round(off * 100, 1), tag_size_m=size, tag_size_measured=size_measured)
        offset = None
        if len(pts) >= 3:
            fx_free, offset = 1.0 / (a_ * size), off
        else:
            fx_free = fx0
        warn = []
        fx, mode = fx_free, "with the offset" if offset is not None else "no offset"
        if offset is not None and abs(offset) > 0.10:
            warn.append(f"the fit wants a range offset of {offset * 100:+.0f} cm: the distances were not measured from where the camera really is (camera.x_m wrong?), "
                        f"or the printed tag size is wrong; the focal length is fitted WITH that offset")
        pred = fx * size / (d + (offset or 0.0))
        res = [abs(float(p) - float(m)) / float(m) * 100.0 for p, m in zip(pred, side)]
        hfov = 2.0 * math.atan2(W / 2.0, fx)
        info = dict(points=pts, fx_px=round(fx, 1), hfov_deg=round(math.degrees(hfov), 2), offset_cm=None if offset is None else round(offset * 100, 1),
                    residual_pct=[round(r, 2) for r in res], tag_size_m=size, image_width=W, tag_size_measured=size_measured)
        if not size_measured:
            # the fit is side_px = fx * size / d: a tag size that is x % off gives a focal length x % off. Tag RANGES then still come out right, but the
            # field of view (bearings, floor distances, visual odometry) does not (tools/calib_sweep.py: tag size +-5 % -> floor distance errors 5-16 %)
            warn.append(f"the printed tag size was NOT measured: the focal length is only as good as vision.tag_size_m ({size_cfg:.4f} m); a tag size that is "
                        "x % off gives a focal length x % off (tag ranges stay right, bearings, floor distances and visual odometry do not)")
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
                 "about 3-3.5 m away (it must stay in view until the end, 1.5 m nearer) with clear floor (2 m) in front of the rover. Press Ready.", ("Ready",))
        t0m = self._collect_tag(n=12)
        if t0m is None:
            return FAIL, "no tag in view (it must be visible before and after the drive)", {}
        vo0 = core.vo.total
        core.override = (0.12, 0.0, 1e18)
        t_end = self.now() + 22.0
        held = ""                                                     # why the safety stop held the rover, if it did
        try:
            while self.now() < t_end:
                if self._cancel:
                    raise Cancelled()
                tg = [o for o in core.obs_all if o.id == t0m["id"]]
                if tg and t0m["range"] - tg[0].range_m >= 1.5:
                    break
                if core.vo.total - vo0 > 2.2:
                    break
                if core.safety.info.get("blocked") or core.safety.info.get("held"):
                    held = core.safety.info.get("limit") or held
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
            return FAIL, (f"too little motion to compare (tag range changed {dtag:.2f} m, VO measured {dvo:.2f} m: {core.vo.last['reason']})"
                          + (f". The safety stop held the rover: {held}" if held else "")), dict(vo_m=round(dvo, 3), tag_m=round(dtag, 3))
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
        cal = self.app.cfg.get("calibration") or {}
        z_ok = abs(z_new / cc["z_m"] - 1.0) <= float(cal.get("vo_max_z_change", 0.30))      # 3 deg of pitch error alone asked for z = 1.19 m (CALIB_CROSSCHECK.md F5)
        if not z_ok:
            sus.append(f"a camera height of {z_new} m is far from the setting: measure the height with a tape and check camera.pitch_deg (now {cc['pitch_deg']}) with 'Depth camera floor calibration'")
        a = self.ask(f"{'; '.join(sus)}. " + (f"Apply camera.z_m = {z_new} (was {cc['z_m']}), set" if z_ok else "Set") + f" vo.scale = {round(1.0 / ratio, 3)} instead (last resort), or keep?",
                     ("Set camera.z_m", "Set vo.scale", "Keep") if z_ok else ("Keep", "Set vo.scale"))
        if a == "Set camera.z_m":
            self._mount_fix("camera", z_m=z_new)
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
        if off > float((self.app.cfg.get("calibration") or {}).get("principal_max_frac", 0.03)):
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
        # The pattern cannot separate pitch / height / forward position (CALIB_CROSSCHECK F3); the floor plane can: its values are kept.
        floor, cal = self._floor_mount(), self.app.cfg.get("calibration") or {}
        off = [f"{name} {med[k]:.{n}f} vs {floor[k]:.{n}f} {unit}" for k, name, unit, n, tol in (
            ("pitch_deg", "pitch", "deg", 2, float(cal.get("mount_floor_max_pitch_diff_deg", 0.7))),
            ("z_m", "height", "m", 3, float(cal.get("mount_floor_max_z_diff_m", 0.015)))) if k in floor and abs(med[k] - floor[k]) > tol]
        self._mount_fix("camera", yaw_deg=round(med["yaw_deg"], 2), **{k: round(med[k], n) for k, n in (("pitch_deg", 2), ("z_m", 3)) if k not in floor})
        # x / y: proposed (Discard takes them back) only when the floor confirms this fit and the frames agree. A RealSense's forward position
        # also moves the depth obstacles: without a tape check it stays the cautious 0 (invariant 25).
        place = []
        if len(floor) == 2 and not off and all(np.ptp([r[k] for r in sols]) <= 0.02 for k in ("x_m", "y_m")):
            tape = not self._one_device() or (self.app.cfg.get("realsense_mount") or {}).get("x_verified")
            place = ["x_m", "y_m"] if tape else ["y_m"]
            self._mount_fix("camera", **{k: round(med[k], 3) for k in place})
        if self._one_device():
            self._mount_fix("depth", roll_deg=round(med["roll_deg"], 2))
        if abs(med["roll_deg"]) > 2.0:
            txt += " The camera is ROLLED by more than 2 deg: level it on its mount (the floor map corrects the roll, tags and visual odometry do not)."
        done = ["yaw"] + [name for k, name in (("pitch_deg", "pitch"), ("z_m", "height")) if k not in floor] + [k[0] for k in place]
        txt += f" Applied: {', '.join(done)}."
        if floor:
            txt += f" Kept from the depth floor / stored measurement: {', '.join(k for k in ('pitch_deg', 'z_m') if k in floor)}."
        if "x_m" not in place:
            txt += " x is only reported (needs a matching depth floor result, steady frames, and on a RealSense a tape-checked x_verified)."
        if "y_m" not in place:
            txt += " y is only reported."
        if off:
            return WARN, txt + (f" DISAGREES with the floor: {'; '.join(off)}. Run 'Depth camera floor calibration' again on flat floor and check "
                                "calib_pattern by tape."), med
        return PASS, txt, med

    def _floor_mount(self):
        """{pitch_deg, z_m} of a one-device camera that are already measured: this session's depth floor result, else what the calibration
        ledger stored and the settings still hold. {} = nothing measured (or a separate depth camera)."""
        from . import calreport
        if not self._one_device():
            return {}
        out = {c["path"].split(".")[1]: float(c["after"]) for c in self.step("depth_floor")["changes"]
               if c["path"] in ("depth.pitch_deg", "depth.z_m") and c["state"] != "discarded"}
        if out:
            return out
        led, dc = calreport.load_ledger(self.app.cfg), self.app.cfg["depth"]
        for k in ("pitch_deg", "z_m"):
            v = (led.get(f"depth.{k}") or {}).get("value")
            if isinstance(v, (int, float)) and abs(v - float(dc[k])) < 1e-6:
                out[k] = float(v)
        return out

    def _one_device(self):
        """Colour and depth come from the same RealSense: they have one mount (config.one_mount)."""
        return str(self.app.cfg["camera"].get("source")) == "realsense"

    def _mount_fix(self, where, **vals):
        """fix() of mount values (z_m, pitch_deg ...) of `where` (camera | depth); both for a RealSense, or the next start finds a contradiction."""
        for k, v in vals.items():
            for sec in (("depth", "camera") if self._one_device() else (where,)):
                self.fix(f"{sec}.{k}", v)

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
        self._mount_fix("camera", yaw_deg=new)
        return PASS, (f"tag bearing was {b:+.2f} deg: camera.yaw_deg {old} -> {new} (live now; run again to check). "
                      f"Tag normal is {nrm:+.0f} deg off square"), info

    # ------------------------------------------------------------------ rear camera: mount and field of view from a tag the front camera sees first
    def _front_known(self):
        """Why the front camera cannot serve as the measure for the rear one; "" = it can. Its mount must have been measured on this rover."""
        if not (self.is_hw or hasattr(self.app.io, "health_links")) or self.is_webots:
            return ""                                                   # a simulator draws the front picture with the mount in the settings
        from . import calreport
        led, cfg = calreport.load_ledger(self.app.cfg), self.app.cfg
        ok = any(k in led for k in ("camera.pitch_deg", "depth.pitch_deg")) or any(self.step(i)["status"] == PASS for i in ("depth_floor", "cam_mount"))
        if not ok:
            return ("the front camera's tilt and height were never measured on this rover, and the rear camera is measured against it. Run "
                    "'Depth camera floor calibration' first and press Save fixes")
        if self._one_device() and not (cfg.get("realsense_mount") or {}).get("x_verified"):
            return ("the front camera's place on the rover is not measured, and the rear camera is measured against it. Measure with a tape how far its lens is ahead of the "
                    "middle of the wheelbase and how far left of the centre line, set realsense_mount.x_m, y_m and x_verified: true, and start the rover programs again")
        return ""

    @staticmethod
    def _whole(corners, w, h):
        """The tag AND a bit of the white around it are in the picture: cut off there, the detector puts the corners several pixels off."""
        c = np.asarray(corners, float).reshape(4, 2)
        side = float(np.mean(np.hypot(*(c - np.roll(c, 1, axis=0)).T)))
        across, up = min(c[:, 0].min(), (w - c[:, 0]).min()), min(c[:, 1].min(), (h - c[:, 1]).min())
        return across >= max(0.12 * side, 0.0125 * w) and up >= max(0.05 * side, 0.0125 * w)        # across: the white is 1/8 of the side wide

    def _nearest_whole(self, v, rng, near):
        """Smallest distance (not under `near`) at which the front camera still shows the whole tag of the view v, taken at `rng`: up and down, rover level."""
        cam, cc, size = self.app.core.cam, self.app.cfg["camera"], float(self.app.cfg["vision"]["tag_size_m"])
        x, pitch = float(cc["x_m"]), math.radians(float(cc.get("pitch_deg") or 0.0))
        ups = [(rng - x) * math.tan(-math.atan(float(b)) - pitch) for b in (v["uv"][:2, 1].min(), v["uv"][2:, 1].max())]       # upper, lower edge above the lens (m)
        while near < rng:
            top, low = (cam.cy - cam.fy * math.tan(math.atan2(u, near - x) + pitch) for u in ups)
            if min(top, cam.height - low) >= max(0.07 * cam.fx * size / (near - x), 0.015 * cam.width):
                break
            near += 0.05
        return near

    def _rear_views(self, cam, tid, n=8, timeout=5.0):
        """The four corners of tag `tid` on the picture plane (median of n NEW pictures of the standing rover), or None: dict(uv, f, n)."""
        from .rear_cal import upright
        from .vision import CameraModel
        core, rows, last, model = self.app.core, [], None, None
        self.sleep(0.4)                                                 # a picture on its way was taken while it still turned
        t0 = self.now()
        while len(rows) < n and self.now() - t0 < timeout:
            self.sleep(0.03)
            if cam == "front":
                obs = core.obs_all
                if obs is last:
                    continue
                last, model = obs, core.cam
                c = next((o.corners_px for o in obs or () if o.id == tid and o.t >= t0 and len(o.corners_px) == 4), None)
            else:
                d = (getattr(self.app.last_frame, "aux", None) or {}).get("rear_tags")
                if not d or d["t"] == last or d["t"] < t0:
                    continue
                last = d["t"]
                if model is None:
                    from adapters.rear_camera import ROOT, rear_cfg
                    model = CameraModel.from_config(rear_cfg(self.app.cfg), ROOT)
                    if d.get("size") and tuple(d["size"]) != (model.width, model.height):
                        model.resize_to(*d["size"])
                c = next((o.get("corners") for o in d["obs"] if o["id"] == tid and len(o.get("corners") or ()) == 4), None)
            if c is not None and self._whole(c, model.width, model.height):
                rows.append(upright(c))
        if len(rows) < max(3, n // 2):
            return None
        px = np.median(np.array(rows), axis=0)
        if model.distorted and not self.app.cfg["vision"].get("undistort", True):
            uv = np.array([model.normalize(u, v)[:2] for u, v in px], float).reshape(4, 2)
        else:                                                           # corners come from the straightened picture
            uv = (px - [model.cx, model.cy]) / [model.fx, model.fy]
        return dict(uv=uv, f=float(model.fx), n=len(rows), half=math.atan2(model.width / 2.0, model.fx))

    def _guarded_pivot(self, deg):
        """_pivot inside the turning allowed at one spot; raises NotMeasured when the rover does not do it. Returns the measured degrees."""
        c, cap = self.app.core, float(self.app.cfg["search"].get("spin_cap_deg", 720.0))
        if self._spot_deg + abs(deg) > min(cap, 720.0):
            raise NotMeasured(f"the {min(cap, 720.0):.0f} deg of turning allowed at one spot are used up (it searched for the tag first). Start it with a tag straight ahead")
        why, get, t0, d0 = {}, self._yaw_unwrapped(), self.now(), c.dist_total
        get()

        def stop():
            if c.dist_total - d0 > 0.25:
                why["w"] = "it drove instead of turning: run 'Motor mapping' first"
            elif self.now() - t0 > 3.0 and abs(get() or 0.0) < math.radians(min(4.0, abs(deg) / 2.0)):
                why["w"] = "it did not turn (blocked, stuck, E-STOP or manual mode?)"
            return self._cancel or bool(why)
        tr = self._pivot(deg, stop=stop)
        if self._cancel:
            raise Cancelled()
        self._spot_deg += abs(math.degrees(tr["turned"]))
        if why or tr["status"] != "ok":
            raise NotMeasured("the turn was not finished: " + (why.get("w") or f"{tr['status']}. Something may be in the way; else run 'Turn direction and size'"))
        return math.degrees(tr["turned"])

    def _rear_lap(self, s, k, tid, rng, views):
        """One lap on the spot in front of the tag: front views, rear views at half the lap, front views again."""
        core, size = self.app.core, float(self.app.cfg["vision"]["tag_size_m"])
        cc, r = self.app.cfg["camera"], self.app.cfg["camera_rear"]
        def turn(c, off, th):
            """Degrees to turn left until the tag is `off` degrees left of this camera's axis (a lens beside the centre line sees it elsewhere)."""
            for _ in range(6):
                a = math.radians(th)
                b = math.degrees(math.atan2(-rng * math.sin(a) - float(c["y_m"]), rng * math.cos(a) - float(c["x_m"]))) - float(c.get("yaw_deg") or 0.0)
                th += wrap180(b - off)
            return th
        half = math.degrees(math.atan2(size / 2.0, max(rng - float(cc["x_m"]), 0.3)))
        front = max(5.0, min(20.0, math.degrees(math.atan2(core.cam.width / 2.0, core.cam.fx)) - half - 9.0))
        rear = max(5.0, min(18.0, math.degrees(float(r["hfov_rad"])) / 2.0 - half - 6.0))                 # 6: its direction is not known yet
        plan = [("front", 0.0), ("front", turn(cc, -front, 10.0))] + [("rear", turn(r, off, 180.0)) for off in (rear, 0.0, -rear)]
        plan += [("front", 360.0 + turn(cc, front, -10.0)), ("front", 360.0)]
        at, got = 0.0, dict(front=0, rear=0)
        for i, (cam, goal) in enumerate(plan):
            if goal - at > 4.0:                                         # less is within the tolerance of a turn
                at += self._guarded_pivot(goal - at)
            v = self._rear_views(cam, tid)
            while v is None and i in (2, 5) and at + 14.0 < plan[i + 1][1]:      # the tag should be at the left edge now and is still outside: a little further brings it in
                at += self._guarded_pivot(7.0)
                v = self._rear_views(cam, tid)
            s["msg"] = f"distance {k + 1}: {at:.0f} of 360 deg, tag {tid} " + ("not seen" if v is None else "measured") + f" by the {cam} camera"
            if v is None and cam == "front" and goal == 0.0:
                raise NotMeasured(f"the front camera lost tag {tid} at {rng:.1f} m")
            if v is not None:
                got[cam] += 1
                views.append(dict(v, station=k, cam=cam, pose=tuple(float(a) for a in core.hist.pose_at(math.inf)), turned=math.radians(at)))
        if got["rear"] < 2:
            raise NotMeasured(f"the rear camera saw tag {tid} in {got['rear']} of 3 directions at {rng:.1f} m. Look at its picture (Sensors tab): dark, blurred, upside down "
                              "(camera_rear.rotate_180), covered, or tilted so far that the tag is outside?")
        if got["front"] < 2:
            raise NotMeasured(f"the front camera saw tag {tid} in only {got['front']} of 4 directions at {rng:.1f} m")

    def _drive_nearer(self, tid, rng, goal):
        """Straight towards the tag until it is `goal` away, through the core's safety stop. Returns why it ended early, "" = arrived."""
        core, d0, seen, last, why = self.app.core, self.app.core.dist_total, self.now(), None, ""
        end = self.now() + (rng - goal) / 0.12 * 1.6 + 4.0
        core.override = (0.12, 0.0, 1e18)
        try:
            while True:
                self.sleep(0.05)
                obs = core.obs_all
                if obs is not last:
                    last = obs
                    o = next((o for o in obs or () if o.id == tid), None)
                    if o is not None:
                        seen = self.now()
                        if o.range_m <= goal:
                            break
                if core.dist_total - d0 > rng - goal + 0.25:
                    why = "it drove further than planned"
                elif self.now() - seen > 1.5:
                    why = "the tag went out of view"
                elif self.now() > end:
                    why = "it did not get there" + (f": the safety stop held it ({core.safety.info.get('limit')})" if core.safety.info.get("blocked") or core.safety.info.get("held") else
                                                    " (blocked, stuck, E-STOP or manual mode?)")
                if why:
                    break
        finally:
            core.override = (0.0, 0.0, 1e18)
            if not self._cancel:
                self.sleep(0.8)
            core.override = None
        if core.dist_total - d0 > 0.1:
            self._spot_deg = 0.0                                        # another spot
        return why

    def t_rear_cal(self, s):
        """Mount, lens and distance scale of the rear camera: autonomy/rear_cal.py solves, this turns the rover and collects. Applies nothing before the end."""
        from . import rear_cal
        core, cfg = self.app.core, self.app.cfg
        rc, cal = cfg.get("camera_rear") or {}, (cfg.get("calibration") or {}).get("rear") or {}
        if not core.f["camera"]:
            return SKIPPED, "camera feature off"
        if not rc.get("enabled"):
            return SKIPPED, ("the rear camera is off. To measure it: put camera_rear: {enabled: true} into config/user_overrides.yaml, leave verified: false, start the rover programs "
                             "again and run this step")
        why = self._front_known()
        if why:
            return FAIL, "not started: " + why
        d = (getattr(self.app.last_frame, "aux", None) or {}).get("rear_tags")
        if d is None and hasattr(self.app.io, "sim"):
            return SKIPPED, "this simulator draws no rear picture (sim.rear_camera)"
        if d is None or self.now() - d["t"] > 3.0:
            return FAIL, "not started: no pictures from the rear camera. Check its cable and the problems list"
        if not self.may_turn:
            return SKIPPED, "it was told not to turn (tick 'may turn'): this step turns the rover on the spot"
        if not core.f["motion"] or self._yaw_unwrapped()() is None:
            return FAIL, "not started: it cannot turn by itself (motion off, or no IMU heading)"
        near, spread = float(cal.get("near_m", 1.2)), float(cfg["calibration"].get("focal_min_spread_m", 0.5))
        views, dist, short = [], [], ""
        s["msg"] = "looking for a tag"
        try:
            self._spot_deg = self._looked_deg = 0.0
            tag, how = self._look_for_tag()
            self._spot_deg = self._looked_deg
            if tag is None:
                raise NotMeasured(f"no tag in view: {how}")
            tid, rng = tag[2], tag[0]
            v = self._rear_views("front", tid)
            if v is None:
                raise NotMeasured(f"the front camera does not see tag {tid} whole and steadily at {rng:.1f} m")
            near = self._nearest_whole(v, rng, near)
            if rng - near < spread:
                raise NotMeasured(f"tag {tid} is {rng:.1f} m away, the nearest distance at which the front camera shows it whole is {near:.1f} m, and one distance is not enough. Put the rover 2.5 - 4 m in front of a tag, with free floor between")
            self.say(f"self-test: tag {tid} at {rng:.1f} m. The rover TURNS one full lap on the spot in 3 s, slowly, with stops. Cancel stops it")
            s["msg"] = f"tag {tid} at {rng:.1f} m. TURNING one lap on the spot in 3 s (Cancel stops it)"
            self.sleep(3.0)
            step = (rng - near) / 2.0 if rng - near >= 0.9 else rng - near
            step = min(step, float(cal.get("step_m", 0.9)))
            for k in range(3):
                self._rear_lap(s, k, tid, rng, views)
                dist.append(rng)
                if k == 2 or rng - step < near - 0.05:
                    break
                if k == 0:
                    total = min(2, int((rng - near + 0.05) / step)) * step
                    a = self.ask(f"First distance measured ({rng:.1f} m). Next the rover drives slowly TOWARDS the tag, {total:.1f} m in all, and turns another lap at each stop. "
                                 "Is the floor to the tag free, and 1 m all round?", ("Drive", "Stop here"))
                    if a != "Drive":
                        short = "you stopped it"
                        break
                s["msg"] = f"driving {step:.1f} m towards the tag"
                b = self._see_tag(1.5)
                if b is not None and b[2] == tid and abs(b[1]) > math.radians(3.0):
                    self._guarded_pivot(math.degrees(b[1]))
                short = self._drive_nearer(tid, rng, rng - step)
                m = self._collect_tag(tid, n=6, timeout=4.0)
                if m is None or rng - m["range"] < 0.25:
                    short = short or "it hardly moved"
                    break
                if abs(m["bearing"]) > math.radians(3.0):
                    self._guarded_pivot(math.degrees(m["bearing"]))
                rng, short = m["range"], ""
        except NotMeasured as e:
            short = str(e)
        finally:
            core.override = None
        full = {k for k in range(len(dist))}                            # a distance that broke off in the middle does not count
        views, info = [v for v in views if v["station"] in full], dict(distances_m=[round(a, 2) for a in dist], views=len(views))
        if len(dist) < 2 or max(dist) - min(dist) < spread:
            what = "nothing was measured" if not dist else f"measured at {len(dist)} distance(s) only ({', '.join(f'{a:.1f} m' for a in dist)}), at least two that are {spread:g} m apart are needed"
            return FAIL, f"{short or 'the distances are too close together'}. {what[0].upper() + what[1:]}. Nothing changed, nothing to save", info
        cc, size, hfov = cfg["camera"], float(cfg["vision"]["tag_size_m"]), float(rc["hfov_rad"])
        front = {k: float(cc.get(k) or 0.0) for k in rear_cal.LENGTHS + ("pitch_deg", "yaw_deg")}
        old = {k: float(rc.get(k) or 0.0) for k in rear_cal.KEYS}
        fit_fov = not rc.get("calibration_file")
        say = dict(x_m="how far the rear lens is AHEAD of the middle of the wheelbase (behind it = minus)", y_m="how far the rear lens is LEFT of the rover's centre line (right = minus)",
                   z_m="the height of the rear lens above the floor")

        def tape(key):
            v = self._number(f"The pictures cannot tell the {rear_cal.NAMES[key]} of the rear camera from its other values. Measure with a tape {say[key]}, in metres, "
                             f"and type it (Skip = not known; the setting {old[key]:g} may be a guess).", None)
            return None if v is None or abs(v) > 3.0 else (v, float(cal.get("tape_sigma_m", 0.01)))
        s["msg"] = "computing"
        res = rear_cal.solve(views, front, old, size, hfov, tape, fit_fov)
        val, unc = res["value"], res["unc"]
        ways = rear_cal.disagreement(views, front, old, size, hfov, hfov, res["centre"])
        now = rear_cal.disagreement(views, front, val, size, hfov, val["hfov_rad"], res["centre"])

        def show(key):
            v, u = val[key], unc[key]
            if key == "hfov_rad":
                v, u = math.degrees(v), math.degrees(u)
            t = f"{v:.3f} +-{u:.3f} m" if key in rear_cal.LENGTHS else f"{v:.1f} +-{u:.1f} deg"
            return f"{rear_cal.NAMES[key]} {t}" + (" (tape)" if key in res["taped"] else "")
        keys = [k for k in rear_cal.KEYS if fit_fov or k != "hfov_rad"]
        scale = math.tan(hfov / 2.0) / math.tan(val["hfov_rad"] / 2.0)
        info.update({k: round(val[k], 4) for k in keys}, **{k + "_pm": round(unc[k], 4) for k in keys}, distance_scale=round(scale, 4), rms_px=round(res["rms_px"], 2),
                    roll_deg=round(res["roll_deg"], 1), taped=res["taped"], mixed=res["mixed"], direction_off_before_deg=round(ways[0], 2), distance_off_before_pct=round(100 * ways[1], 1),
                    direction_off_deg=round(now[0], 2), distance_off_pct=round(100 * now[1], 1))
        mixed = "; ".join(f"the {rear_cal.NAMES[a]} cannot be told from the {rear_cal.NAMES[b]}" for a, b in res["mixed"].items())
        txt = ", ".join(show(k) for k in keys if k not in res["open"]) + f". From {len(dist)} distances ({', '.join(f'{a:.1f}' for a in dist)} m)" + (f", no further one: {short}" if short else "") + (
            f"; a distance read with the old settings is to be multiplied by {scale:.3f} for the lens" if fit_fov and abs(scale - 1.0) > 0.01 else "")
        if res["chi"] > float(cal.get("max_misfit", 2.0)):
            return FAIL, (f"the pictures do not fit together (error {res['chi']:.1f} times the usual one, {res['rms_px']:.1f} px): the tag moved, the rover slid while turning, or the ground is "
                          "uneven. Nothing changed, nothing to save"), info
        if res["open"]:
            return FAIL, (f"not good enough: {', '.join(show(k) for k in res['open'])}. {mixed}. Repeat with the tape values, or start further from the tag (3 - 4 m). " + (f"It ended early: {short}. " if short else "") +
                          "Nothing changed, nothing to save"), info
        lim_d, lim_r = float(cal.get("agree_deg", 2.0)), float(cal.get("agree_range", 0.06))
        bad = abs(now[0]) > lim_d or abs(now[1]) > lim_r
        both = f"Rear against front camera: before {ways[0]:+.1f} deg, {100 * ways[1]:+.0f} %; with these values {now[0]:+.1f} deg, {100 * now[1]:+.0f} %"
        if bad:
            return WARN, (f"{txt}. WARNING, front and rear camera still do NOT agree. {both}. Not proposed: check the front camera's mount and the tag size first. "
                          "Nothing changed, nothing to save"), info
        moved = rc.get("verified") and (abs(ways[0]) > lim_d or abs(ways[1]) > lim_r)
        for k in keys:
            self.fix("camera_rear." + k, round(val[k], 4 if k == "hfov_rad" else 3 if k in rear_cal.LENGTHS else 2))
        self.fix("camera_rear.verified", True)
        if mixed:
            txt += f". {mixed[0].upper() + mixed[1:]}: the tape value was taken"
        if abs(res["roll_deg"]) > 3.0:
            txt += f". The camera leans {abs(res['roll_deg']):.0f} deg to one side: level it, the software does not correct that"
        return (WARN if moved or abs(res["roll_deg"]) > 3.0 else PASS), (
            f"{txt}. {both}." + (" It was marked as measured and did not agree any more: was the camera moved?" if moved else "")
            + " NOT saved yet: look at the values, press Save fixes, then start the rover programs again (the camera reads its position only then)"), info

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
        cur = (h["swap_sides"], h["invert_left"], h["invert_right"], h.get("invert_forward", False))
        # the pulses bypassed the current fixes, so the observation tells us the absolute wiring truth
        self.fix("hardware.swap_sides", swap)
        self.fix("hardware.invert_left", inv_l)
        self.fix("hardware.invert_right", inv_r)
        self.fix("hardware.invert_turn", False)
        self.fix("hardware.invert_forward", False)          # the three above are the whole wiring: left on, it would drive backwards when told forwards
        msg = f"swap_sides={swap}, invert_left={inv_l}, invert_right={inv_r}, invert_forward=False (was {cur})"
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
        k = next((i for i, x in enumerate(data.get("counts") or [1]) if abs(x) >= 50), 0)      # 2026-12-22: both front encoders gave 0
        name = ("front-left", "front-right", "rear-left", "rear-right")[k]
        a = self.ask("Optional: counts per wheel turn. Mark the " + name.upper() + " wheel (its encoder works), press Start, turn it by hand exactly 5 full turns in the forward direction, then press Done.",
                     ("Start", "Skip"))
        if a in (None, "Skip"):
            return ""
        c0 = m.enc[k]
        if self.ask(f"Turn the {name} wheel exactly 5 full turns forward now. Press Done when finished.", ("Done", "Skip")) in (None, "Skip"):
            return ""
        n = abs(m.enc[k] - c0)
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

    def t_auto_check(self, s):
        from .autocheck_run import AutoCheck
        return AutoCheck(self, s).run()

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
