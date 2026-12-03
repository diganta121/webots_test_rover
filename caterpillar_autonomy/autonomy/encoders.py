"""Wheel encoder odometry plus a health monitor.  Encoders over sand lie (slip), so they are cross-checked
against the IMU and against the commanded motion, and can be declared suspect at run time (stage 3)."""
import math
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

    def update(self, t, dt, cmd_vl, cmd_vr, odo, dyaw_imu):
        c = self.c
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
        self.state, self.reason, self.trust = OK, "", 1.0
        if self.stalled:
            self.state, self.reason, self.trust = FAULT, f"{self.stalled} wheel stalled", 0.0
        elif resid > c["slip_yaw_tol_rad"]:
            self.state, self.reason = DEGRADED, f"encoder yaw differs from IMU by {resid:.2f} rad"
            self.trust = max(0.2, 1.0 - resid / (4 * c["slip_yaw_tol_rad"]))
        return self.state
