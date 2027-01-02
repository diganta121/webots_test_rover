"""ROS adapter: the same shape as the hardware / Webots / simulator adapters, fed by the brain node's subscriptions.

No rclpy here (the node calls the on_*() methods and gets drive commands through `publish`), so it is tested on any machine.
A frame is the newest of everything: the base node's state is the clock; images, scans, depth and IMU samples that arrived since the last
frame are attached once. When the state stops coming, link_ok goes False: the core's supervisor then outputs zero. The same when a
sensor stream that was alive goes silent (its ROS node died): the hardware host's own heartbeats cannot see that.
"""
import dataclasses
import math
import threading
import time
import uuid

import numpy as np

from autonomy.roslink import dict_to_cur, dict_to_mech
from autonomy.types import DriveCommand, SensorFrame


def shift_aux(aux, t):
    """aux of a state message stamped t here: the times INSIDE it (gravity of the camera, rear camera) are still on the clock of the hardware host.
    aux["clock"] is the time of that state on the host's clock. Until 2026-12-25 they were not moved: the gravity was thrown away as too old."""
    if aux.get("clock") is None:
        return aux
    off = float(t) - float(aux["clock"])
    out = {k: v for k, v in aux.items() if k != "clock"}
    if out.get("cam_gravity") is not None:
        out["cam_gravity"] = [float(out["cam_gravity"][0]) + off, *out["cam_gravity"][1:]]
    for k in ("rear_tags", "rear_vo"):
        if isinstance(out.get(k), dict):
            out[k] = dict(out[k], **{q: float(out[k][q]) + off for q in ("t", "t_prev") if out[k].get(q) is not None})
    return out


class RemoteArm:
    """io.mech of the brain: the arm board hangs on the hardware host. This passes the operator's word on (/rover/arm) and reads the
    host's answer from the state; without that answer it never says "done"."""
    NO_JOG = "jogging the arm is not available while the rover runs under ROS: use `bash scripts/rover.sh calibrate`"
    HALT_AGAIN_S = 0.3

    def __init__(self, io, send, timeout_s=1.0):
        self.io, self.send, self.timeout_s = io, send, float(timeout_s)
        self.guard = self                                 # App.arm_action (jog) asks guard.block() first
        self.unhalted = False                             # an action went out since the last halt (the host may not have reported it yet)
        self.seq = 0                                      # its number
        self._halt_t = -math.inf

    def block(self):
        return self.NO_JOG

    def send_joints(self, servo_deg, speed_dps, now=None):
        return False

    def note_action(self, seq):
        self.unhalted, self.seq = True, int(seq or 0)

    def halt_motion(self, why):
        """Cheap to call every tick: sent once after an action, and again only while the host still reports a busy mechanism."""
        now = time.monotonic()
        busy = ((self.io.state or {}).get("mech") or {}).get("state") == "busy"
        if not self.unhalted and not (busy and now - self._halt_t >= self.HALT_AGAIN_S):
            return
        self.unhalted, self._halt_t = False, now
        self.send(dict(do="halt", why=str(why), seq=self.seq))

    def operator(self, action):
        """confirm_home | clear_stop -> "" (the host did it) or why not. Waits for the answer: on_state runs on another thread."""
        io, key = self.io, uuid.uuid4().hex
        if io.stale():
            return "no news from the hardware host (io_server): is it running?"
        self.send(dict(do=action, id=key))
        end = time.monotonic() + self.timeout_s
        with io.cond:
            while True:
                for k, why in ((io.state or {}).get("mech") or {}).get("ops") or []:
                    if k == key:
                        return why
                left = end - time.monotonic()
                if left <= 0:
                    return "no answer from the hardware host (io_server): look at the arm state, then try again"
                io.cond.wait(left)


class RosIO:
    def __init__(self, cfg, publish, estop_state=lambda: False, state_timeout_s=0.5, wall=time.monotonic, log=print, stream_timeouts=None,
                 real_rover=False, arm_send=None):
        self.cfg, self.publish, self.estop_state, self.log = cfg, publish, estop_state, log
        if real_rover:
            self.health_links = True       # the self-test must check the real links reported by the host, not answer "simulation"
        # stream -> seconds of SOURCE time without data (after it was alive) that stop the rover
        self.stream_timeouts = dict(dict(imu=0.3, lidar=0.35, camera=0.5), **(stream_timeouts or {}))
        self._seen = {}                    # stream -> source time of its newest data
        self.silent = []
        self.state_timeout_s = float(state_timeout_s)
        self.wall = wall
        self.cond = threading.Condition()
        self.state = None
        self._state_wall = None
        self._seq = self._used_seq = 0
        self._rear_jpg = None
        self._arm_cur = []                 # current samples of the arm not yet in a frame
        self.mech = RemoteArm(self, arm_send) if arm_send is not None else None      # real rover: the way to the arm board
        self._imu = []                     # samples not yet in a frame
        self._imu_last = None              # (sample, wall)
        self._scan = self._image = self._depth = None
        self._used_scan = self._used_image = self._used_depth = -math.inf
        self._health = dict(problems=["waiting for the base node"])
        self._t_out = -math.inf
        self.problems = []
        # The host (io_server) turns sensor angles into robot points with the LiDAR mount it loaded at ITS start. This is that mount:
        # a mount changed here later (self-test 'LiDAR axes', dashboard) is applied to the scans in this process (_remount).
        self._mount0 = self._mount()
        self._raw_scan = None              # (angles_deg, dist_mm) in the sensor's own frame, for the self-test

    def _mount(self):
        lc = self.cfg.get("lidar") or {}
        return bool(lc.get("mirror", False)), float(lc.get("yaw_deg", 0.0)), float(lc.get("x_m", 0.0)), float(lc.get("y_m", 0.0))

    def _remount(self, scan):
        """Recovers the sensor's polar data from the host's points and, if the mount changed since the start, places them anew."""
        mirror, yaw, x, y = self._mount0
        xy = np.asarray(scan.xy, float).reshape(-1, 2) - (x, y)
        a = np.arctan2(xy[:, 1], xy[:, 0]) - math.radians(yaw)
        a = -a if mirror else a
        r = np.hypot(xy[:, 0], xy[:, 1])
        self._raw_scan = (np.degrees(a) % 360.0, r * 1000.0)
        now = self._mount()
        if now == self._mount0:
            return scan
        mirror, yaw, x, y = now
        a = (-a if mirror else a) + math.radians(yaw)
        return dataclasses.replace(scan, xy=np.stack([r * np.cos(a) + x, r * np.sin(a) + y], axis=1))

    # ------------------------------------------------------------------ fed by the node
    @property
    def rear_image(self):
        """The newest small picture of the rear camera (BGR) for the dashboard, None without one. Decoded only when somebody looks."""
        j = self._rear_jpg
        if j is None:
            return None
        try:
            import base64
            import cv2
            return cv2.imdecode(np.frombuffer(base64.b64decode(j), np.uint8), cv2.IMREAD_COLOR)
        except Exception:                                 # noqa: BLE001  a broken picture is no picture
            return None

    def on_state(self, t, state):
        """state: dict with manual, link_ok, estop, imu_ok, imu_yaw, wheels, wheel_pos, mech, aux, truth, imu, health (optional)."""
        with self.cond:
            aux = state.get("aux") or {}
            self._arm_cur += dict_to_cur(state.get("mech"), 0.0 if aux.get("clock") is None else float(t) - float(aux["clock"]))
            del self._arm_cur[:-500]
            aux = shift_aux(aux, t)
            state = dict(state, aux=aux)
            if "rear_jpg" in aux:                         # travels in one state message only, and most states are never read: keep it here
                self._rear_jpg = aux["rear_jpg"]
                state = dict(state, aux={k: v for k, v in aux.items() if k != "rear_jpg"})
            self.state = dict(state, t=float(t))
            self._state_wall = self.wall()
            self._seq += 1
            if state.get("health"):
                self._health = state["health"]
            self.cond.notify_all()

    def on_imu(self, sample):
        with self.cond:
            self._seen["imu"] = max(sample.t, self._seen.get("imu", sample.t))
            self._imu.append(sample)
            del self._imu[:-400]
            self._imu_last = (sample, self.wall())

    def on_scan(self, scan):
        scan = self._remount(scan)
        with self.cond:
            self._seen["lidar"] = scan.t
            self._scan = scan

    def on_image(self, t, img, intr=None, detect=None):
        with self.cond:
            self._seen["camera"] = float(t)
            self._image = (float(t), img, intr, detect)

    def on_depth(self, depth, gray=None):
        with self.cond:
            self._depth = (depth, gray)

    # ------------------------------------------------------------------ adapter contract
    def wait(self, timeout):
        """True as soon as a state newer than the last frame is there."""
        with self.cond:
            if self._seq != self._used_seq:
                return True
            self.cond.wait(timeout)
            return self._seq != self._used_seq

    def stale(self):
        """No state from the hardware host for state_timeout_s."""
        with self.cond:
            return self._state_wall is None or self.wall() - self._state_wall > self.state_timeout_s

    @property
    def ready(self):
        return self.state is not None

    def read_frame(self):
        with self.cond:
            now = self.wall()
            st = self.state or {}
            age = math.inf if self._state_wall is None else now - self._state_wall
            stale = age > self.state_timeout_s
            t = st.get("t", 0.0)
            if stale and st:
                t = t + age                                   # time keeps going: stale data must age
            t = max(t, self._t_out)
            self._t_out = t
            self._used_seq = self._seq
            f = SensorFrame(t=t)
            f.manual = bool(st.get("manual", False))
            f.link_ok = bool(st.get("link_ok", False)) and not stale
            f.estop = bool(st.get("estop", False))
            f.imu_ok = bool(st.get("imu_ok", False)) and not stale
            f.imu_yaw = None if stale else st.get("imu_yaw")
            if not stale:
                f.wheels = None if st.get("wheels") is None else tuple(st["wheels"])
                f.wheel_pos = None if st.get("wheel_pos") is None else tuple(st["wheel_pos"])
            f.mech, self._arm_cur = dict_to_mech(st.get("mech"), self._arm_cur), []
            if stale and f.mech.arm is not None:          # old news never looks like a free arm
                f.mech.arm.lost = True
                f.mech.arm.block = f.mech.arm.block or "no news from the arm board: the link to the hardware host is silent"
            f.truth = None if st.get("truth") is None else tuple(st["truth"])
            f.aux = dict(st.get("aux") or {})
            if f.aux.get("cam_gravity") is not None:
                f.aux["cam_gravity"] = tuple(f.aux["cam_gravity"])
            self._attach_imu(f, now)
            if self._scan is not None and self._scan.t > self._used_scan:
                self._used_scan = self._scan.t
                f.lidar, f.lidar_new = self._scan, True
            if self._image is not None and self._image[0] > self._used_image:
                ti, img, intr, detect = self._image
                self._used_image = ti
                f.image, f.image_new, f.image_t = img, True, ti
                if intr:
                    f.aux["cam_intr"] = tuple(intr)
                if detect is not None:
                    f.aux["detect"] = lambda d=detect: d
            if self._depth is not None and self._depth[0].t > self._used_depth:
                d, gray = self._depth
                self._used_depth = d.t
                f.depth, f.depth_new = d, True
                if gray is not None:
                    f.aux["rs_gray"] = gray
            if stale:
                f.aux["beats"] = dict(f.aux.get("beats") or {}, motor=age)
            silent = [k for k, ts in self._seen.items() if t - ts > self.stream_timeouts.get(k, math.inf)]
            if silent != self.silent:
                self.log("ROS link: silent streams " + (", ".join(f"{k} ({t - self._seen[k]:.2f} s)" for k in silent) or "none: all back"))
                self.silent = silent
            if self.silent:
                f.link_ok = False
        return f

    def _attach_imu(self, f, now):
        if self._imu:
            f.imu_batch, self._imu = self._imu, []
        else:
            f.imu_batch = []
        if self._imu_last is not None and now - self._imu_last[1] < 0.25:       # hold the last sample between IMU messages
            f.imu = self._imu_last[0]

    def apply(self, cmd):
        if self.mech is not None and cmd.mech_action:
            self.mech.note_action(cmd.mech_seq)
        self.publish(cmd, bool(self.estop_state()))

    def emergency_stop(self):
        self.publish(DriveCommand(reason="estop"), True)

    def health(self):
        with self.cond:
            h = dict(self._health)
            age = math.inf if self._state_wall is None else self.wall() - self._state_wall
        probs = list(h.get("problems") or []) + list(self.problems)
        if age > self.state_timeout_s:
            probs.append("ROS link: no state from the base node" + ("" if math.isinf(age) else f" for {age:.1f} s"))
        probs += [f"ROS link: the {k} stream stopped (is {k}_node alive?): the rover holds" for k in self.silent]
        h["problems"] = probs
        return h

    def rebind(self, cfg):
        self.cfg = cfg

    def raw_scan(self):
        return self._raw_scan if getattr(self, "health_links", False) else None       # real rover only; simulators have no sensor frame

    def raw_imu(self):
        return None

    def close(self):
        try:
            self.publish(DriveCommand(reason="shutdown"), bool(self.estop_state()))
        except Exception:
            pass
