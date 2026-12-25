"""IMU (BNO055 in IMUPLUS mode: gyro + accelerometer fusion, magnetometer OFF as the rulebook requires).

 * parse_imu_full(line)   'IMU,ts_us,qw,qx,qy,qz,gx,gy,gz,lx,ly,lz,ax,ay,az,sys,gyro,accel,mag' (19 fields) or the legacy
                          10-field form -> ImuSample
 * ImuMount              sensor->robot rotation (calibrated by MountCalibrator) -> robot roll/pitch/yaw, vectors
 * MountCalibrator       find that rotation from: still (gravity) + a forward push (forward axis)
 * ImuHeading            yaw with an arbitrary zero, re-zeroed on tag sightings; without a magnetometer the yaw DRIFTS,
                         so the filter is told how stale the last tag fix is (drift_sigma)
"""
import math
from collections import deque

import numpy as np

from .imu_late import LateReadings
from .mathutil import wrap
from .types import ImuSample

G = 9.80665
STEP_DEG, STEP_RATE = 20.0, 4.0        # a heading change of more than this in one reading AND faster than this (rad/s) is not a turn
HOLD_S = 1.2                            # so long a jump waits: readings that come late jump back and forth (measured in the simulator's error model: up to 1 s late)
AGREE_DEG = 10.0                        # heading and summed gyro agree to this: the jump was a turn, not a board that slipped (that is 20 deg or more)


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
        self.held, self._t_held, self._base = 0.0, None, None      # rad left out for now, since when, heading minus summed gyro before it
        self.lost, self.lost_deg, self.lost_std = 0, 0.0, 0.0       # jumps left out for good
        self._aged = False                                          # an age of the reading explains the jump that is held
        self._out, self._gsum, self._wsum, self._wz = 0.0, 0.0, 0.0, None         # summed heading, gyro and wheels, last gyro value
        self.late = LateReadings() if self.cfg.get("late_fix", True) else None
        self._hist = deque()                    # (t, heading, gyro, wheels) of the last seconds, sums; nan = not there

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

    def update_frame(self, frame, wheels=None):
        """Prefer the full sample (mount-corrected); fall back to the adapter's simple yaw. wheels: what sound wheels turned since the last frame (rad)."""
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
            d = self._jumps(k * d, frame.t, frame.t - self.t_last, wheels) / k
            self._ys = yaw if self._ys_prev is None else wrap(self._ys + k * d)
            self._out += k * d
            self._judge(s, k, frame.t, wheels)
            self._ys_prev = yaw
            yaw = self._ys
            ok = s.cal[1] >= self.cfg["min_gyro_cal"] and s.cal[0] >= self.cfg["min_sys_cal"] and s.cal[2] >= self.cfg.get("min_accel_cal", 0)
            self.update(yaw, ok, frame.t)
        else:
            self.update(frame.imu_yaw, frame.imu_ok, frame.t)

    def _jumps(self, d, t, dt, wheels):
        """d: change of the reading (rad) -> change of the heading. Late readings (imu_late.py): plus the turn that is missing in them. A jump that no rover can
        turn is held as well when an age explains it: a board knocked back in a turn looks the same until the rover stops turning."""
        lim, was, add, fits = max(math.radians(STEP_DEG), STEP_RATE * dt), 0.0, 0.0, d
        if self.late is not None and self._ys_prev is not None:
            was, fits = self.late.turn, d - self.late.missing
            add = self.late.step(d, t, dt, wheels)
            fits += self.late.missing                             # what is left of the jump when the reading has another age now
        jump, out = abs(d) > lim, d + add - was
        if jump:
            self.steps, self.step_deg = self.steps + 1, math.degrees(d)
        if self.holding and jump and abs(fits) < lim and abs(self.late.missing) < math.radians(AGREE_DEG):      # caught up: it was late, not loose
            out += self.held + was
            self.held, self._t_held = 0.0, None
            return out
        if self.holding and wheels is not None and abs(d - 0.8 * wheels) < abs(out - 0.8 * wheels):     # late or knocked round? the wheels know what is true NOW
            out = d
        stop = jump and abs(fits) > 0.6 * lim                      # (less than lim: a part of the jump may pass as an age)
        if stop or jump and abs(add) > abs(was):
            if not self.holding:
                self.held, self._t_held, self._base, self._aged = -was, t, None, not stop
                v = [o - g for a, o, g, _ in self._hist if a > t - 3.0 and not math.isnan(g)]
                if len(v) > 12:
                    self._base = float(np.median(v))
            out = 0.0 if stop else out
        if self.holding:
            self.held += d - out
        return out

    @property
    def holding(self):
        return self._t_held is not None

    def _judge(self, s, k, t, wheels):
        """A jump is held for HOLD_S: readings that arrive late step back in a turn and forth again when they catch up, and dropping one half of that left the
        heading 20-30 deg wrong until a tag came. Put back as soon as something says it was no jump of the board: see _was_a_turn. Else left out for good (`lost`)."""
        wz = None
        if s.gyro is not None:
            wz = self.cfg["yaw_sign"] * k * self.cfg.get("gyro_scale", 1.0) * float(self.mount.vec(s.gyro)[2])
        dt = t - self.t_last
        if dt > 0.3:                                              # a gap: the sums have missed a turn
            self._hist.clear()
            self._base = None
        self._gsum += math.nan if wz is None else 0.5 * (wz + (wz if self._wz is None else self._wz)) * min(max(dt, 0.0), 0.3)
        self._wsum += math.nan if wheels is None else wheels
        self._wz = wz
        if wz is None and math.isnan(self._gsum) or wheels is None and math.isnan(self._wsum):       # start the sum again, the old entries do not fit it
            self._hist = deque((a, o, math.nan if wz is None else g, math.nan if wheels is None else w) for a, o, g, w in self._hist)
            self._gsum = 0.0 if wz is None else self._gsum
            self._wsum = 0.0 if wheels is None else self._wsum
        self._hist.append((t, self._out, self._gsum if wz is not None else math.nan, self._wsum if wheels is not None else math.nan))
        while self._hist[0][0] < t - 4.5:
            self._hist.popleft()
        if self._t_held is None:
            return
        back = self._was_a_turn(t)
        left = self.held + (0.0 if self._aged or self.late is None else self.late.turn)      # the jump itself, without what is only late
        if t - self._t_held > HOLD_S and abs(left) < 0.8 * math.radians(STEP_DEG):           # too small for a loose board: the correction was off, the IMU counts
            back = True
        if back:
            d = self.held + (self.late.turn if self.late is not None else 0.0)
            self._ys = wrap(self._ys + d)
            self._out += d
        elif t - self._t_held > HOLD_S:
            self.lost, self.lost_deg = self.lost + 1, math.degrees(left)
            if self._aged:                                        # the age that explained the jump was wrong
                self.late.reset()
            self.lost_std = abs(self.held) if self._base is None else math.radians(AGREE_DEG)          # without a gyro it may have been a turn
        if back or t - self._t_held > HOLD_S:
            self.held, self._t_held = 0.0, None

    def _was_a_turn(self, t):
        """The jumps held cancel each other, or gyro or wheels say that the heading WITH them is the right one. The gyro comes as late as the heading: it is made
        up for only when the turn goes on, so it may say nothing. The wheels are not late, but they slip, and slipping wheels turn too far, never too little:
        - they turned LESS than the heading without the jump: the late readings counted a part of the turn twice. Slip cannot look like that;
        - they turned more: only when the gyro was silent while they turned and follows them again after the jump. With slip it follows neither before nor after."""
        lim = math.radians(AGREE_DEG)
        if abs(self.held) < lim or (self._base is not None and abs(self._out + self.held - self._gsum - self._base) < lim):
            return True
        first = next((h for h in self._hist if h[0] >= self._t_held - 1.3), None)
        if first is None or first[0] > self._t_held - 0.5:
            return False
        without, wheels = self._out - first[1], self._wsum - first[3]
        gone = without + self.held
        if math.isnan(wheels) or not abs(wheels - gone) < 0.5 * abs(wheels - without):
            return False
        if abs(gone) < abs(without) or gone * without < 0.0 and abs(wheels) < lim:
            return True
        pre = [h for h in self._hist if self._t_held - 0.4 <= h[0] < self._t_held]
        now = [h for h in self._hist if h[0] >= self._t_held]
        if len(pre) < 3 or len(now) < 4:
            return False
        g0, w0, g1, w1 = pre[-1][2] - pre[0][2], pre[-1][3] - pre[0][3], now[-1][2] - now[0][2], now[-1][3] - now[0][3]
        return abs(w0) > 0.05 and abs(w1) > 0.1 and g0 / w0 < 0.4 and g1 / w1 > 0.7

    def fresh(self, t):
        return self.valid and (t - self.t_last) < self.cfg["max_age_s"]

    @property
    def world_yaw(self):
        if self.raw is None or self.offset is None:
            return None
        return wrap(self.raw + self.offset)

    def zero_world(self, world_yaw, weight=None, t=None):
        """Re-zero on a tag sighting. weight=1 replaces the offset, smaller blends."""
        if self.raw is None or (self.holding and self.offset is not None):       # not on a heading that may still jump back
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
        return c["yaw_sigma_base"] + math.radians(c["yaw_drift_deg_per_min"]) * since / 60.0 + abs(self.held) + (0.3 * abs(self.late.turn) if self.late is not None else 0.0)
