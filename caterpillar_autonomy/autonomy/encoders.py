"""Wheel encoder odometry plus a health monitor.  Encoders over sand lie (slip), so they are cross-checked
against the IMU and against the commanded motion, and can be declared suspect at run time (stage 3)."""
import math

import numpy as np
from collections import deque

OK, DEGRADED, FAULT, DISABLED = "OK", "DEGRADED", "FAULT", "DISABLED"


class EncoderOdometry:
    def __init__(self, cfg):
        rb = cfg["robot"]
        self.r, self.T = rb["wheel_radius_m"], rb["track_width_m"]
        self.max_jump = cfg["encoders"]["max_jump_rad"]
        self.max_wheel_rad_s = rb.get("max_wheel_rad_s", 30.0)
        self.prev = None
        self.ds = self.dth = 0.0
        self.vl = self.vr = 0.0
        self.jumps = 0

    def update(self, wheel_pos, dt):
        """Returns True if this update is valid."""
        self.ds = self.dth = 0.0
        if wheel_pos is None:
            return False
        if self.prev is None:
            self.prev = wheel_pos
            return False
        dl, dr = wheel_pos[0] - self.prev[0], wheel_pos[1] - self.prev[1]
        self.prev = wheel_pos
        if abs(dl) > self.max_jump or abs(dr) > self.max_jump or (dt > 0 and max(abs(dl), abs(dr)) / dt > 1.5 * self.max_wheel_rad_s):
            self.jumps += 1
            return False
        sl, sr = dl * self.r, dr * self.r
        self.ds, self.dth = (sl + sr) / 2.0, (sr - sl) / self.T
        self.vl, self.vr = (sl / dt, sr / dt) if dt > 0 else (0.0, 0.0)
        return True


class EncoderHealth:
    def __init__(self, cfg):
        self.c = cfg["encoders"]
        self.T = cfg["robot"]["track_width_m"]
        self.state = OK
        self.reason = ""
        self.trust = 1.0                 # weight for encoder distance (1 = fully trusted)
        self._stall_l = self._stall_r = 0.0
        self._win = deque()              # (t, d_enc_yaw, d_imu_yaw)
        self.stalled = ""                # "", "left", "right"
        self.opposite_s = 0.0            # how long the IMU and the encoders have measured turns in OPPOSITE directions
        self._rates = deque()            # (t, encoder yaw rate, IMU yaw rate) for the direction check
        self.opposite = False            # latched: a sign is wrong somewhere (imu.yaw_sign / encoder or motor direction)
        # ---- per-wheel checks (four-wheel feed from the motor ESP32: FL, FR, RL, RR)
        self.wheel_fault = ["", "", "", ""]   # "" | "dead" (counts stay put while the same-side wheel turns) | "sign" (counts the wrong way)
        self._w_prev = None
        self._d4 = None
        self._pos = [0.0, 0.0]           # cumulative left / right position built from the wheel deltas (a faulty wheel is replaced by its partner)
        self._wwin = deque()             # (t, d4, cmd_left_rad_proxy, cmd_right_rad_proxy)

    WHEEL_NAMES = ("front-left", "front-right", "rear-left", "rear-right")
    PAIRS = ((0, 2), (1, 3))             # (front, rear) of the left and of the right side

    def ingest(self, w4):
        """Four cumulative wheel angles (rad) -> cumulative (left, right) angles for EncoderOdometry. Each side is the mean of its two
        wheels; a wheel flagged dead / wrong-sign is left out (the partner alone is used). Built from DELTAS so that switching between
        'mean' and 'partner' never makes a jump."""
        w4 = [float(x) for x in w4]
        if self._w_prev is None:
            self._w_prev = w4
            self._d4 = [0.0] * 4
            return tuple(self._pos)
        self._d4 = [w4[i] - self._w_prev[i] for i in range(4)]
        self._w_prev = w4
        for k, (a, b) in enumerate(self.PAIRS):
            ok = [i for i in (a, b) if not self.wheel_fault[i]] or [a, b]
            self._pos[k] += sum(self._d4[i] for i in ok) / len(ok)
        return tuple(self._pos)

    def _check_wheels(self, t, cmd_vl, cmd_vr, dt):
        c = self.c
        if self._d4 is None:
            return
        self._wwin.append((t, list(self._d4), cmd_vl * dt, cmd_vr * dt))
        while self._wwin and t - self._wwin[0][0] > float(c.get("wheel_window_s", 2.0)):
            self._wwin.popleft()
        s = [sum(w[1][i] for w in self._wwin) for i in range(4)]
        cs = (sum(w[2] for w in self._wwin), sum(w[3] for w in self._wwin))
        min_rad = float(c.get("wheel_min_rad", 0.6))
        dead_ratio = float(c.get("wheel_dead_ratio", 0.15))
        for k, (a, b) in enumerate(self.PAIRS):
            big = max(abs(s[a]), abs(s[b]))
            if big < min_rad:
                continue                                  # not enough motion to judge: keep what we know
            ma, mb = abs(s[a]), abs(s[b])
            if min(ma, mb) < dead_ratio * big:
                bad = a if ma < mb else b
                self.wheel_fault[bad] = "dead"
                self.wheel_fault[a + b - bad] = "" if self.wheel_fault[a + b - bad] == "dead" else self.wheel_fault[a + b - bad]
            elif s[a] * s[b] < 0:
                if abs(cs[k]) > 1e-6:
                    bad = a if s[a] * cs[k] < 0 else b
                else:
                    bad = a if ma < mb else b
                self.wheel_fault[bad] = "sign"
                self.wheel_fault[a + b - bad] = ""
            elif min(ma, mb) > 0.5 * big:
                self.wheel_fault[a] = self.wheel_fault[b] = ""     # both turn the same way with similar size: healthy again

    def wheel_fault_text(self):
        out = []
        for i, f in enumerate(self.wheel_fault):
            if f == "dead":
                out.append(f"{self.WHEEL_NAMES[i]} encoder dead (no counts while its side turns)")
            elif f == "sign":
                out.append(f"{self.WHEEL_NAMES[i]} encoder counts the wrong way (set encoders.invert for it)")
        return "; ".join(out)

    def update(self, t, dt, cmd_vl, cmd_vr, odo, dyaw_imu):
        c = self.c
        self._check_wheels(t, cmd_vl, cmd_vr, dt)
        # ---- stall: a wheel is commanded but not turning
        for side, cmd, meas in (("left", cmd_vl, odo.vl), ("right", cmd_vr, odo.vr)):
            attr = "_stall_l" if side == "left" else "_stall_r"
            if abs(cmd) > c["stall_cmd_mps"] and abs(meas) < 0.25 * abs(cmd) and abs(cmd) > 2 * abs(meas):
                setattr(self, attr, getattr(self, attr) + dt)
            else:
                setattr(self, attr, 0.0)
        self.stalled = "left" if self._stall_l > c["stall_time_s"] else "right" if self._stall_r > c["stall_time_s"] else ""
        # ---- slip: encoder yaw disagrees with the IMU over a sliding window
        if dyaw_imu is not None:
            self._win.append((t, odo.dth, dyaw_imu))
        while self._win and t - self._win[0][0] > c["slip_window_s"]:
            self._win.popleft()
        resid = 0.0
        if self._win:
            resid = abs(sum(w[1] for w in self._win) - sum(w[2] for w in self._win))
        if dyaw_imu is not None and dt > 0:
            self._rates.append((t, odo.dth / dt, dyaw_imu / dt))
        while self._rates and t - self._rates[0][0] > float(c.get("opposite_window_s", 4.0)):
            self._rates.popleft()
        if self._opposite_now():
            self.opposite_s += dt
        else:
            self.opposite_s = max(0.0, self.opposite_s - dt)
        if self.opposite_s > float(c.get("opposite_turn_s", 1.5)):
            self.opposite = True
        self.state, self.reason, self.trust = OK, "", 1.0
        if self.stalled:
            self.state, self.reason, self.trust = FAULT, f"{self.stalled} wheel stalled", 0.0
        elif resid > c["slip_yaw_tol_rad"]:
            self.state, self.reason = DEGRADED, f"encoder yaw differs from IMU by {resid:.2f} rad"
            self.trust = max(0.2, 1.0 - resid / (4 * c["slip_yaw_tol_rad"]))
        elif any(self.wheel_fault):
            self.state, self.reason = DEGRADED, self.wheel_fault_text()      # the partner wheel carries that side: still usable
        return self.state

    def _opposite_now(self):
        """Turn DIRECTION check (tools/fuzz_core.py: with imu.yaw_sign wrong the rover oscillated in ALIGN for 90 s; each swing < 10 deg,
        so the turn guard never tripped). A wrong sign makes the IMU rate a MIRROR of the encoder rate:
          * varying turns: strongly anti-correlated (corr < -0.7, slope < -0.4), or
          * one steady turn: both clearly turning (> 0.3 rad/s) the opposite way, with similar size (ratio 0.4 - 2.5).
        A steady OFFSET is not a wrong sign: one side slipping more on sand turns the rover while the wheels say straight
        (first version faulted on that: encoders +0.1 rad/s, IMU -0.1 rad/s, simulated sides with 8 % / -10 % grip)."""
        r = self._rates
        if len(r) < 20:
            return False
        e = np.array([x[1] for x in r])
        g = np.array([x[2] for x in r])
        me, mg = float(e.mean()), float(g.mean())
        if abs(me) > 0.3 and abs(mg) > 0.3 and me * mg < 0 and 0.4 < abs(mg / me) < 2.5:
            return True
        se, sg = float(e.std()), float(g.std())
        if se < 0.1 or sg < 0.05:
            return False
        corr = float(np.mean((e - me) * (g - mg)) / (se * sg))
        return corr < -0.7 and corr * sg / se < -0.4
