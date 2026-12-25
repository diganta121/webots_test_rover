"""IMU (BNO055 in IMUPLUS mode: gyro + accelerometer fusion, magnetometer OFF as the rulebook requires).

 * parse_imu_full(line)   'IMU,ts_us,qw,qx,qy,qz,gx,gy,gz,lx,ly,lz,ax,ay,az,sys,gyro,accel,mag' (19 fields) or the legacy
                          10-field form -> ImuSample
 * ImuMount              sensor->robot rotation (calibrated by MountCalibrator) -> robot roll/pitch/yaw, vectors
 * MountCalibrator       find that rotation from: still (gravity) + a forward push (forward axis)
 * ImuHeading            yaw with an arbitrary zero, re-zeroed on tag sightings; without a magnetometer the yaw DRIFTS,
                         so the filter is told how stale the last tag fix is (drift_sigma)
"""
import math

import numpy as np

from .mathutil import wrap
from .types import ImuSample

G = 9.80665
STEP_DEG, STEP_RATE = 20.0, 4.0        # a heading change of more than this in one reading AND faster than this (rad/s) is not a turn


def quat_to_matrix(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def parse_imu_full(line):
    p = line.strip().split(",")
    if not p or p[0] != "IMU":
        return None
    try:
        if len(p) == 19:
            v = [float(x) for x in p[2:15]]
            cal = tuple(int(x) for x in p[15:19])
            q, gyro, lin, acc = tuple(v[0:4]), tuple(v[4:7]), tuple(v[7:10]), tuple(v[10:13])
        elif len(p) == 10:
            q, gyro, lin, acc = tuple(float(x) for x in p[2:6]), None, None, None
            cal = tuple(int(x) for x in p[6:10])
        else:
            return None
        ts = int(p[1])
    except ValueError:
        return None
    allv = list(q) + [x for t in (gyro, lin, acc) if t for x in t]
    if not all(math.isfinite(x) for x in allv):
        return None
    n = math.sqrt(sum(x * x for x in q))
    if n < 0.5 or abs(n - 1.0) > 0.2:
        return None
    q = tuple(x / n for x in q)
    return ImuSample(t=ts / 1e6, q=q, gyro=gyro, acc=acc, lin=lin, cal=cal, ts_us=ts)


def parse_imu_line(line, yaw_sign=1.0, mount_yaw_deg=0.0):
    """Legacy helper (dict with yaw). Kept for tools and older tests."""
    s = parse_imu_full(line)
    if s is None:
        return None
    qw, qx, qy, qz = s.q
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return {"ts_us": s.ts_us, "yaw": wrap(yaw_sign * yaw + math.radians(mount_yaw_deg)), "sys": s.cal[0], "gyro": s.cal[1],
            "accel": s.cal[2], "mag": s.cal[3], "sample": s}


class ImuMount:
    """R_rs maps a sensor-frame vector to the robot frame (x forward, y left, z up)."""

    def __init__(self, cfg=None):
        m = cfg["imu"].get("mount_matrix") if cfg else None
        self.R_rs = np.array(m, float).reshape(3, 3) if m else np.eye(3)

    def set(self, R):
        self.R_rs = np.asarray(R, float).reshape(3, 3)

    def vec(self, v):
        return self.R_rs @ np.asarray(v, float)

    def attitude(self, q):
        """(roll, pitch, yaw) of the ROBOT in the world frame. pitch > 0 = nose up, roll > 0 = left side up."""
        R_wr = quat_to_matrix(*q) @ self.R_rs.T
        fwd, left = R_wr[:, 0], R_wr[:, 1]
        yaw = math.atan2(fwd[1], fwd[0])
        pitch = math.asin(max(-1.0, min(1.0, fwd[2])))
        roll = math.asin(max(-1.0, min(1.0, left[2])))
        return roll, pitch, yaw

    def gravity_in_robot(self, q):
        R_wr = quat_to_matrix(*q) @ self.R_rs.T
        return R_wr.T @ np.array([0.0, 0.0, G])


class MountCalibrator:
    """Find the IMU orientation relative to the robot from simple moves:
       1. REST        : still for 2 s            -> robot up = direction of the specific force (gravity)
       2. PUSH FORWARD: push/drive forward       -> robot forward = initial acceleration direction (horizontal part)
       3. (check) TURN LEFT/CCW                  -> gyro about robot up must be positive
    """

    def __init__(self):
        self.rest, self.push, self.turn = [], [], []
        self.rest_lin = []            # linear acceleration while still = its bias (removed from the push, 2026-12-16)

    def add_rest(self, s):
        if s.acc is not None:
            self.rest.append(np.asarray(s.acc, float))
        if s.lin is not None:
            self.rest_lin.append(np.asarray(s.lin, float))

    def add_push(self, t, s):
        lin = s.lin
        if lin is not None:
            lin = np.asarray(lin, float)
            if self.rest_lin:
                lin = lin - np.mean(self.rest_lin, axis=0)
        elif s.acc is not None and self.rest:
            lin = np.asarray(s.acc, float) - np.mean(self.rest, axis=0)
        if lin is not None:
            self.push.append((t, lin))

    def add_turn(self, s):
        if s.gyro is not None:
            self.turn.append(np.asarray(s.gyro, float))

    def solve(self):
        if len(self.rest) < 10:
            raise ValueError("rest phase too short (need ~2 s of still samples with accelerometer data)")
        up = np.mean(self.rest, axis=0)
        if np.linalg.norm(up) < 5.0:
            raise ValueError("no gravity seen in the accelerometer (is it connected / sending the 19-field IMU line?)")
        up = up / np.linalg.norm(up)
        if len(self.push) < 5:
            raise ValueError("push phase too short")
        ts = np.array([p[0] for p in self.push])
        A = np.array([p[1] for p in self.push])
        H = A - np.outer(A @ up, up)
        mag = np.linalg.norm(H, axis=1)
        peak = float(mag.max())
        if peak < 0.25:
            raise ValueError(f"push too gentle (peak horizontal acceleration {peak:.2f} m/s^2): push or drive a bit harder")
        i0 = int(np.argmax(mag > 0.4 * peak))
        sel = (ts >= ts[i0]) & (ts <= ts[i0] + 0.35)                # the speeding-up part of the push: gives the SIGN only
        early = H[sel].sum(axis=0)
        if np.linalg.norm(early) < 1e-6:
            raise ValueError("could not find the forward direction")
        # The AXIS comes from the whole speeding-up phase: from the first strong sample until the acceleration along the push stays low
        # (cruise / braking / a slight curve add sideways acceleration). Dominant eigenvector of sum(h h^T) over it (2026-12-16).
        along = H @ (early / np.linalg.norm(early))
        end = len(H)
        for k in range(i0 + 2, len(H) - 1):
            if along[k] < 0.25 * peak and along[k + 1] < 0.25 * peak:
                end = k
                break
        strong = H[i0:end]
        w, V = np.linalg.eigh(strong.T @ strong)
        fwd = V[:, int(np.argmax(w))]
        if fwd @ early < 0:
            fwd = -fwd
        w = np.sort(w)[::-1]
        straightness = float(1.0 - w[1] / w[0]) if w[0] > 0 else 0.0    # 1 = purely along one axis, 0 = no clear direction
        if straightness < 0.5:                                      # no clear axis: fall back to the speeding-up sum
            fwd = early
        fwd = fwd - (fwd @ up) * up
        fwd = fwd / np.linalg.norm(fwd)
        left = np.cross(up, fwd)
        R = np.vstack([fwd, left / np.linalg.norm(left), up])        # rows: robot axes in the sensor frame = R_rs
        out = dict(R=R, peak_acc=peak, rest_samples=len(self.rest), straightness=straightness, push_samples=len(self.push))
        if self.turn:
            gz = float(np.mean(np.array(self.turn) @ up))
            out["gyro_up_mean"] = gz
            out["turn_ccw_ok"] = gz > 0.05
        return out


class ImuHeading:
    def __init__(self, cfg):
        self.cfg = cfg["imu"]
        self.mount = ImuMount(cfg)
        self.raw = None
        self.offset = None            # world_yaw = raw + offset
        self.t_last = -1e9
        self._prev = None
        self.delta = 0.0              # yaw change over the last update (rad), valid if ok
        self.valid = False
        self.glitches = 0
        self.roll = self.pitch = 0.0
        self.t_zero = None            # time of the last tag-based re-zero (drift bookkeeping)
        self.sample = None
        self._ys_prev = None
        self._ys = 0.0
        self.drift_rate, self.trim, self._t_trim = 0.0, 0.0, None      # rad/s learned while standing (tag_heading.DriftLearner), and what it has taken out so far
        self.steps, self.step_deg = 0, 0.0      # heading steps no rover can turn (board knocked round, sensor fusion restarted): taken out of the heading

    def update(self, raw_yaw, ok, t):
        self.delta = 0.0
        if raw_yaw is None or not ok:
            self.valid = (t - self.t_last) < self.cfg["max_age_s"] and self.valid
            return
        if self._t_trim is not None:
            self.trim += self.drift_rate * min(max(t - self._t_trim, 0.0), 1.0)
        self._t_trim = t
        raw_yaw = wrap(raw_yaw - self.trim)
        if self._prev is not None:
            d = wrap(raw_yaw - self._prev)
            if abs(d) > 1.2:                       # >70 degrees in one step: reject as a glitch
                self.glitches += 1
                self._prev = raw_yaw
                return
            self.delta = d
        self._prev = raw_yaw
        self.raw, self.t_last, self.valid = raw_yaw, t, True

    def update_frame(self, frame):
        """Prefer the full sample (mount-corrected); fall back to the adapter's simple yaw."""
        s = frame.imu
        self.sample = s
        if s is not None:
            roll, pitch, yaw = self.mount.attitude(s.q)
            self.roll, self.pitch = roll, pitch
            yaw = wrap(self.cfg["yaw_sign"] * yaw + math.radians(self.cfg["mount_yaw_deg"]))
            k = float(self.cfg.get("yaw_scale", 1.0))
            # heading that reads too little / too much: scale the CHANGES (an angle itself cannot be scaled across the wrap).
            # Always accumulate (also at k == 1), so changing yaw_scale live never makes the heading jump.
            d = 0.0 if self._ys_prev is None else wrap(yaw - self._ys_prev)
            if abs(d) > max(math.radians(STEP_DEG), STEP_RATE * (frame.t - self.t_last)):
                self.steps, self.step_deg, d = self.steps + 1, math.degrees(d), 0.0
            self._ys = yaw if self._ys_prev is None else wrap(self._ys + k * d)
            self._ys_prev = yaw
            yaw = self._ys
            ok = s.cal[1] >= self.cfg["min_gyro_cal"] and s.cal[0] >= self.cfg["min_sys_cal"] and s.cal[2] >= self.cfg.get("min_accel_cal", 0)
            self.update(yaw, ok, frame.t)
        else:
            self.update(frame.imu_yaw, frame.imu_ok, frame.t)

    def fresh(self, t):
        return self.valid and (t - self.t_last) < self.cfg["max_age_s"]

    @property
    def world_yaw(self):
        if self.raw is None or self.offset is None:
            return None
        return wrap(self.raw + self.offset)

    def zero_world(self, world_yaw, weight=None, t=None):
        """Re-zero on a tag sighting. weight=1 replaces the offset, smaller blends."""
        if self.raw is None:
            return
        target = wrap(world_yaw - self.raw)
        if self.offset is None:
            self.offset = target
        else:
            a = self.cfg["offset_alpha"] if weight is None else weight
            self.offset = wrap(self.offset + a * wrap(target - self.offset))
        if t is not None:
            self.t_zero = t

    def drift_sigma(self, t):
        """Yaw uncertainty (rad) of world_yaw: grows with the time since the last tag zeroing (no magnetometer)."""
        c = self.cfg
        since = max(0.0, t - self.t_zero) if self.t_zero is not None else 60.0
        return c["yaw_sigma_base"] + math.radians(c["yaw_drift_deg_per_min"]) * since / 60.0
