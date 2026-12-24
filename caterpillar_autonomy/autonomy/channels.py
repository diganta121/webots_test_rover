"""Timestamped data channels between the parts of the stack that run at different rates.

Every value carries the time it was MEASURED (not when it was read), and a kind:
  measured   a real sensor value
  held       the last measured value repeated (gap shorter than hold_s)
  predicted  extrapolated from the recent trend (gap shorter than predict_s); lower priority than a measurement
  stale      too old to use: the reader must treat the source as missing

Readers ask for a value AT a time (`at(t)`): the channel interpolates between the two samples around t, holds or
predicts across short gaps, and says which it did, so consumers can down-weight predicted data (and a fresh
measurement always wins).  Gap filling is used only where a consumer needs a value every cycle (IMU heading and
rate between serial lines); hold_s / predict_s are tuned from measured gaps by the auto-tuner's 'latency' run.

Thread-safe: producers (serial readers, camera thread, vision worker) push from their threads, the control loop reads.
"""
import collections
import math
import threading

MEASURED, HELD, PREDICTED, STALE = "measured", "held", "predicted", "stale"


class Sample:
    __slots__ = ("t", "v", "kind")

    def __init__(self, t, v, kind=MEASURED):
        self.t, self.v, self.kind = t, v, kind

    def __repr__(self):
        return f"Sample(t={self.t:.3f}, kind={self.kind})"


class Channel:
    """Ring buffer of (t, value). Values may be floats, tuples/arrays of floats (interpolated) or any object (held only)."""

    def __init__(self, name, maxlen=256, hold_s=0.2, predict_s=0.0, angle=False):
        self.name = name
        self.buf = collections.deque(maxlen=maxlen)
        self.lock = threading.Lock()
        self.hold_s, self.predict_s = hold_s, predict_s
        self.angle = angle                 # scalar angle: interpolate / extrapolate on the circle
        self.n = 0
        self.gaps = collections.deque(maxlen=200)      # inter-arrival times (rate / jitter statistics, tuning)
        self.fills = {HELD: 0, PREDICTED: 0, STALE: 0}

    # ------------------------------------------------------------ producer side
    def push(self, t, v):
        with self.lock:
            if self.buf and t < self.buf[-1].t:        # out of order (two producers / clock step): keep the buffer sorted
                items = list(self.buf) + [Sample(t, v)]
                items.sort(key=lambda s: s.t)
                self.buf.clear()
                self.buf.extend(items)
            else:
                if self.buf:
                    self.gaps.append(t - self.buf[-1].t)
                self.buf.append(Sample(t, v))
            self.n += 1

    # ------------------------------------------------------------ consumer side
    def latest(self):
        with self.lock:
            return self.buf[-1] if self.buf else None

    def since(self, t):
        """All samples newer than t (oldest first): batch consumers (IMU motion at the full sensor rate)."""
        with self.lock:
            return [s for s in self.buf if s.t > t]

    def at(self, t):
        """Value at time t -> Sample (kind tells measured / held / predicted / stale) or None if the channel is empty."""
        with self.lock:
            if not self.buf:
                return None
            last = self.buf[-1]
            if t >= last.t:
                gap = t - last.t
                if gap <= 1e-9:
                    return Sample(last.t, last.v, MEASURED)
                if self.predict_s > 0 and gap <= self.predict_s and len(self.buf) >= 2:
                    prev = self.buf[-2]
                    v = self._extrapolate(prev, last, t)
                    if v is not None:
                        self.fills[PREDICTED] += 1
                        return Sample(t, v, PREDICTED)
                if gap <= self.hold_s:
                    self.fills[HELD] += 1
                    return Sample(last.t, last.v, HELD)
                self.fills[STALE] += 1
                return Sample(last.t, last.v, STALE)
            # inside the buffer: interpolate between the neighbours
            items = self.buf
            lo, hi = 0, len(items) - 1
            if t <= items[0].t:
                return Sample(items[0].t, items[0].v, MEASURED if t >= items[0].t - 1e-9 else STALE)
            while hi - lo > 1:
                mid = (lo + hi) // 2
                if items[mid].t <= t:
                    lo = mid
                else:
                    hi = mid
            a, b = items[lo], items[hi]
            v = self._interp(a, b, t)
            return Sample(t, a.v if v is None else v, MEASURED)

    def _interp(self, a, b, t):
        if b.t - a.t <= 1e-9:
            return b.v
        f = (t - a.t) / (b.t - a.t)
        return self._mix(a.v, b.v, f)

    def _extrapolate(self, a, b, t):
        if b.t - a.t <= 1e-4:
            return None
        f = (t - a.t) / (b.t - a.t)
        return self._mix(a.v, b.v, f)

    def _mix(self, va, vb, f):
        try:
            if self.angle:
                d = math.atan2(math.sin(vb - va), math.cos(vb - va))
                x = va + f * d
                return math.atan2(math.sin(x), math.cos(x))
            if isinstance(va, (int, float)):
                return va + f * (vb - va)
            if isinstance(va, tuple) and all(isinstance(x, (int, float)) for x in va):
                return tuple(x + f * (y - x) for x, y in zip(va, vb))
        except TypeError:
            return None
        return None                                        # objects: no interpolation (held)

    def age(self, now):
        s = self.latest()
        return None if s is None else now - s.t

    def stats(self):
        g = sorted(self.gaps)
        if not g:
            return dict(name=self.name, n=self.n, hz=0.0)
        med = g[len(g) // 2]
        p95 = g[min(len(g) - 1, int(0.95 * len(g)))]
        return dict(name=self.name, n=self.n, hz=round(1.0 / med, 1) if med > 0 else 0.0, gap_p95_ms=round(p95 * 1000, 1),
                    gap_max_ms=round(g[-1] * 1000, 1), hold_s=self.hold_s, predict_s=self.predict_s, fills=dict(self.fills))


class PoseHistory:
    """Odometry-frame pose history (x, y, yaw over time). It never jumps (filter corrections are not applied to it), so
    the motion between two times is exact as far as the odometry goes. Used to move a delayed measurement (camera frame
    captured 80 ms ago, LiDAR scan finished 30 ms ago) into the robot frame of NOW."""

    def __init__(self, maxlen=600):
        self.t = collections.deque(maxlen=maxlen)
        self.p = collections.deque(maxlen=maxlen)
        self.x = [0.0, 0.0, 0.0]

    def step(self, t, ds, dth, dl=0.0):
        """dl: sideways motion (+ = left), measured by the cameras / LiDAR (odomfuse.py)."""
        x = self.x
        th = x[2] + dth / 2.0
        x[0] += ds * math.cos(th) - dl * math.sin(th)
        x[1] += ds * math.sin(th) + dl * math.cos(th)
        x[2] = math.atan2(math.sin(x[2] + dth), math.cos(x[2] + dth))
        self.t.append(t)
        self.p.append(tuple(x))

    def pose_at(self, t):
        if not self.t:
            return tuple(self.x)
        if t >= self.t[-1]:
            return self.p[-1]
        if t <= self.t[0]:
            return self.p[0]
        ts = self.t
        lo, hi = 0, len(ts) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if ts[mid] <= t:
                lo = mid
            else:
                hi = mid
        a, b = self.p[lo], self.p[hi]
        f = (t - ts[lo]) / max(ts[hi] - ts[lo], 1e-9)
        d = math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
        return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), a[2] + f * d)

    def delta(self, t_then, t_now=None):
        """Motion of the robot from t_then to t_now, expressed in the robot frame at t_then: (dx, dy, dyaw)."""
        a = self.pose_at(t_then)
        b = self.pose_at(t_now) if t_now is not None else (self.p[-1] if self.p else tuple(self.x))
        c, s = math.cos(a[2]), math.sin(a[2])
        dx, dy = b[0] - a[0], b[1] - a[1]
        return (c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2])))


def to_now(p, delta):
    """A point in the robot frame at t_then -> the robot frame now, given delta = motion then->now (dx, dy, dyaw)."""
    dx, dy, dth = delta
    c, s = math.cos(dth), math.sin(dth)
    x, y = p[0] - dx, p[1] - dy
    return (c * x + s * y, -s * x + c * y)


def pts_to_now(xy, delta):
    """Vectorised to_now for an (N, 2) array."""
    import numpy as np
    dx, dy, dth = delta
    c, s = math.cos(dth), math.sin(dth)
    x, y = xy[:, 0] - dx, xy[:, 1] - dy
    return np.stack([c * x + s * y, -s * x + c * y], 1)


def compose_pose(z, delta):
    """World pose z (x, y, yaw) at t_then, moved by delta (robot frame at t_then) -> world pose now."""
    c, s = math.cos(z[2]), math.sin(z[2])
    yaw = z[2] + delta[2]
    return (z[0] + c * delta[0] - s * delta[1], z[1] + s * delta[0] + c * delta[1], math.atan2(math.sin(yaw), math.cos(yaw)))


class Mailbox:
    """Single-slot 'latest value wins' hand-over between a fast producer and a slower consumer (camera -> detector)."""

    def __init__(self):
        self._v = None
        self._cv = threading.Condition()
        self.dropped = 0

    def put(self, v):
        with self._cv:
            if self._v is not None:
                self.dropped += 1
            self._v = v
            self._cv.notify()

    def get(self, timeout=0.2):
        with self._cv:
            if self._v is None:
                self._cv.wait(timeout)
            v, self._v = self._v, None
            return v
