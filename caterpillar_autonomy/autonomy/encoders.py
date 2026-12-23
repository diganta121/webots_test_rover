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

    def fill_side(self, side, dyaw, dt):
        """One side does not count (sensor_guard.py): its way follows from the other side and the turn the IMU saw."""
        if side == "left":
            self.vl = self.vr - dyaw * self.T / dt if dt > 0 else 0.0
        else:
            self.vr = self.vl + dyaw * self.T / dt if dt > 0 else 0.0
        self.ds, self.dth = (self.vl + self.vr) / 2.0 * dt, dyaw


class RawCounts:
    """Checks that need no encoders.counts_per_rev (the raw FL FR RL RR counts of the motor board). 2026-12-22: both front wheels stayed at 0 for the
    whole day and the state said OK, because every check waited for the calibration."""
    NAMES = ("front-left", "front-right", "rear-left", "rear-right")

    def __init__(self, cfg):
        self.c = cfg["encoders"]
        self.win = deque()                                    # (t, counts, commanded distance of the left / right side since the row before)
        self.dead, self.wrong = [False] * 4, [False] * 4
        self.silent = False                                   # driven for seconds and no wheel counted
        self.still = False                                    # the wheels certainly do not turn now
        self._drive_s = 0.0

    def update(self, t, dt, raw, cmd_vl, cmd_vr):
        inv = list(self.c.get("invert") or [False] * 4)
        now = [(-int(x) if i < len(inv) and inv[i] else int(x)) for i, x in enumerate(raw)]
        self.win.append((t, now, cmd_vl * dt, cmd_vr * dt))
        while t - self.win[0][0] > float(self.c.get("wheel_window_s", 2.0)):
            self.win.popleft()
        d = [now[i] - self.win[0][1][i] for i in range(4)]
        need = int(self.c.get("raw_min_counts", 150))
        moving = max(abs(x) for x in d) >= need
        for k, pair in enumerate(((0, 2), (1, 3))):
            cs = sum(w[2 + k] for w in self.win)
            big = max(abs(d[i]) for i in pair)
            for i in pair:
                if big >= need:
                    self.dead[i] = abs(d[i]) < 0.15 * big
                    if abs(cs) > 0.1 and not self.dead[i]:
                        self.wrong[i] = d[i] * cs < 0
        self._drive_s = 0.0 if moving or abs(cmd_vl) + abs(cmd_vr) < 0.05 else self._drive_s + dt
        self.silent = self._drive_s > 2.0
        near = [w[1] for w in self.win if t - w[0] <= 0.3]
        lives = any(now[i] for i in (0, 2)) and any(now[i] for i in (1, 3))        # each side has counted since the board started
        self.still = bool(lives and t - self.win[0][0] >= 0.25 and all(max(r[i] for r in near) - min(r[i] for r in near) <= 2 for i in range(4)))
        return self.text()

    def text(self):
        out = [f"{self.NAMES[i]} encoder dead (0 counts while the other wheel of that side turns: check its plug, power and A/B wires)" for i in range(4) if self.dead[i]]
        out += [f"{self.NAMES[i]} counts down when driving forward (set encoders.invert for it)" for i in range(4) if self.wrong[i]]
        if self.silent:
            out.append("no wheel counts although the rover is told to drive (stuck, motor power off, or encoders unplugged)")
        return "; ".join(out)


class EncoderHealth:
    def __init__(self, cfg):
        self.c = cfg["encoders"]
        self.T = cfg["robot"]["track_width_m"]
        self.odo_r = float(cfg["robot"]["wheel_radius_m"])
        self.state = OK
        self.reason = ""
        self.trust = 1.0                 # weight for encoder distance (1 = fully trusted)
        self._stall_l = self._stall_r = 0.0
        self._win = deque()              # (t, d_enc_yaw, d_imu_yaw)
        self.skid, self._turn_s = 1.0, 0.0   # turn the wheels say / real turn (IMU), learned while turning: fixed wheels skid sideways (Webots: 1.91)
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
        self.flip = [1.0] * 4            # -1: this wheel is alone on its side (partner dead) and counted against the command: used the other way round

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
        self._d4 = [(w4[i] - self._w_prev[i]) * self.flip[i] for i in range(4)]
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
                left = a + b - bad
                self.wheel_fault[left] = "" if self.wheel_fault[left] == "dead" else self.wheel_fault[left]
                # the survivor has no partner to be compared with: only the command says which way it should count (2026-12-22: both front
                # wheels dead, rear-right counts down when driving forward -> "turning on the spot" instead of driving)
                r = self.odo_r * abs(s[left])
                n = [sum(1 for w in self._wwin if w[1][left] * cs[k] * g > 0) for g in (-1, 1)]      # steps against / with the command
                if s[left] * cs[k] < 0 and n[0] > 10 and n[0] > 5 * n[1] and abs(cs[k]) > 0.12 and 0.3 < r / abs(cs[k]) < 4.0:
                    self.flip[left] = -self.flip[left]
                    self._wwin.clear()
                    return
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
            if self.flip[i] < 0:
                out.append(f"{self.WHEEL_NAMES[i]} counts down when driving forward: used the other way round (set encoders.invert for it)")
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
            enc, imu = sum(w[1] for w in self._win), sum(w[2] for w in self._win)
            if abs(imu) > 0.15 and enc * imu > 0 and dyaw_imu is not None:                # a steady ratio is normal skidding; only a change of it is slip
                self._turn_s = min(self._turn_s + dt, 8.0)
                self.skid += dt / max(self._turn_s, dt) * (min(max(enc / imu, 0.8), 2.5) - self.skid)
            resid = abs(enc / self.skid - imu)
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
