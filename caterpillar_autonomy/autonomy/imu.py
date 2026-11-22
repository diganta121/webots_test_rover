"""IMU yaw handling.  The IMU gives an attitude quaternion, not a position, and its zero is arbitrary at
power-up, so world yaw = raw yaw + offset, where the offset is set when a tag with a known pose is seen."""
import math

from .mathutil import wrap


def parse_imu_line(line, yaw_sign=1.0, mount_yaw_deg=0.0):
    """Parse 'IMU,timestamp_us,qw,qx,qy,qz,sys,gyro,accel,mag'. Returns dict or None."""
    p = line.strip().split(",")
    if len(p) != 10 or p[0] != "IMU":
        return None
    try:
        ts = int(p[1])
        qw, qx, qy, qz = (float(v) for v in p[2:6])
        cal = tuple(int(v) for v in p[6:10])
    except ValueError:
        return None
    if not all(math.isfinite(v) for v in (qw, qx, qy, qz)):
        return None
    n = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if n < 0.5 or abs(n - 1.0) > 0.2:
        return None
    qw, qx, qy, qz = qw / n, qx / n, qy / n, qz / n
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    yaw = wrap(yaw_sign * yaw + math.radians(mount_yaw_deg))
    return {"ts_us": ts, "yaw": yaw, "sys": cal[0], "gyro": cal[1], "accel": cal[2], "mag": cal[3]}


class ImuHeading:
    def __init__(self, cfg):
        self.cfg = cfg["imu"]
        self.raw = None
        self.offset = None            # world_yaw = raw + offset
        self.t_last = -1e9
        self._prev = None
        self.delta = 0.0              # yaw change over the last update (rad), valid if ok
        self.valid = False
        self.glitches = 0

    def update(self, raw_yaw, ok, t):
        self.delta = 0.0
        if raw_yaw is None or not ok:
            self.valid = (t - self.t_last) < self.cfg["max_age_s"] and self.valid
            return
        raw_yaw = wrap(raw_yaw)
        if self._prev is not None:
            d = wrap(raw_yaw - self._prev)
            if abs(d) > 1.2:                       # >70 degrees in one step: reject as a glitch
                self.glitches += 1
                self._prev = raw_yaw
                return
            self.delta = d
        self._prev = raw_yaw
        self.raw, self.t_last, self.valid = raw_yaw, t, True

    def fresh(self, t):
        return self.valid and (t - self.t_last) < self.cfg["max_age_s"]

    @property
    def world_yaw(self):
        if self.raw is None or self.offset is None:
            return None
        return wrap(self.raw + self.offset)

    def zero_world(self, world_yaw, weight=None):
        """Re-zero on a tag sighting. weight=1 replaces the offset, smaller blends."""
        if self.raw is None:
            return
        target = wrap(world_yaw - self.raw)
        if self.offset is None:
            self.offset = target
            return
        a = self.cfg["offset_alpha"] if weight is None else weight
        self.offset = wrap(self.offset + a * wrap(target - self.offset))
