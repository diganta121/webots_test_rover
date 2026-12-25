"""Which roll / pitch belongs to a depth picture, and may it be believed? (docs/REAL_DATA_FLOOR_MAP.md: what went wrong on the real rover)

AttitudeTracker keeps the last seconds of every attitude source and answers for the MOMENT A PICTURE WAS TAKEN (the pictures are 0.15 s old when they
arrive; the newest attitude was up to 1 deg off). Sources in order: the camera's own gravity ("realsense"), the IMU stream ("bno055": the name of the
stream, on a rover without that board it carries the RealSense IMU), the floor plane of the picture itself ("plane").
  accelerometer  its |a| stays away from 9.8: gravity cannot be measured, the attitude runs on the gyro alone and drifts (24 - 41 deg off on 2026-12-12)
  jump           the attitude changed faster than the gyro turned
A source in either state is not used until it has been fine for recover_s. When there was an IMU and nothing is left, there is NO attitude: the floor map
writes nothing and says why. (No IMU at all: "static", level, as before.)

FloorOffset: gravity and the floor of the picture disagree by a constant (accelerometer bias, bent mount: 1.8 deg measured), which maps a level floor as a
slope. It is learned once per run while the rover STANDS and only where the ground is known to be level: in the start zone with the position known from the
tags, or when two headings at least heading_deg apart give the same answer (a real slope turns with the heading, an error of the sensor does not).
"""
import collections
import math

import numpy as np

from .cloud import Attitude, attitude_from_cam_gravity, attitude_from_up, fit_floor_plane, mount_rotation

G = 9.81
DEFAULTS = {
    "tracker": True,              # false = the way before 2026-12-25: the newest attitude, unchecked (tests/test_terrain_speed.py compares with that code)
    "max_age_s": 0.5, "disagree_deg": 3.0, "plane": True, "plane_max_deg": 20.0, "plane_rng": [0.4, 2.0],      # as terrain/__init__.py
    "acc_off_mps2": 0.6,          # |a| (length of the mean over acc_window_s) this far from 9.81 = the accelerometer is wrong (this D435i reads 9.60 - 9.70)
    "acc_window_s": 2.0,
    "jump_deg": 2.0,              # attitude change beyond what the gyro turned, between two samples
    "recover_s": 2.0,
    "hold_after_s": 3.0,          # the floor map steers (terrain.use.safety) and has had no attitude for this long: the rover holds
    "floor_offset": {"enabled": False, "max_deg": 3.0, "min_s": 3.0, "min_pictures": 10, "max_spread_deg": 0.25, "still_rad_s": 0.05,
                     "heading_deg": 60.0, "agree_deg": 0.5, "max_drive_m": 3.0, "start_zone_p": 0.9},
}


# ----------------------------------------------------------------------------- floor plane of one picture
_XY = {}


def rays(d):
    """Normalised pixel coordinates (x right, y down) of a DepthFrame."""
    key = (d.depth.shape, round(d.fx, 3), round(d.fy, 3), round(d.cx, 3), round(d.cy, 3))
    if key not in _XY:
        h, w = d.depth.shape
        if len(_XY) > 8:
            _XY.clear()
        _XY[key] = np.meshgrid((np.arange(w) - d.cx) / d.fx, (np.arange(h) - d.cy) / d.fy)
    return _XY[key]


def up_in_camera(pitch_deg, roll_deg):
    """World 'up' in the camera frame for a camera pitched down by pitch and rolled by roll (the mount convention of cloud.py)."""
    p, r = math.radians(pitch_deg), math.radians(roll_deg)
    return np.array([-math.sin(r) * math.cos(p), -math.cos(r) * math.cos(p), -math.sin(p)])


def angles_of_up(u):
    return math.degrees(math.asin(max(-1.0, min(1.0, -u[2])))), math.degrees(math.atan2(-u[0], -u[1]))


def fit_floor(d, max_range=3.5, seed=0):
    """Plane of the floor in one depth picture: dict(z, pitch, roll, rms, n, share) or None. Fitted to 1 / depth, where the noise of a stereo camera is
    the same at every range and a plane is still a plane. No mount and no attitude goes in."""
    xn, yn = rays(d)
    z = d.depth
    k = max(1, int(round(math.sqrt(z.size / 20000.0))))          # about 160x120 pixels are plenty
    z, xn, yn = z[::k, ::k], xn[::k, ::k], yn[::k, ::k]
    m = (z > 0.3) & (z < max_range) & (yn > 0.03)
    n = int(m.sum())
    if n < 400:
        return None
    A, q = np.stack([xn[m], yn[m], np.ones(n)], 1), 1.0 / z[m].astype(np.float64)
    rs = np.random.default_rng(seed)
    pick = rs.integers(0, n, 600)
    As, qs, best, bp = A[pick], q[pick], 0, None
    for _ in range(80):
        i = rs.integers(0, 600, 3)
        try:
            p = np.linalg.solve(As[i], qs[i])
        except np.linalg.LinAlgError:
            continue
        if p[1] < 0.85 * np.linalg.norm(p):                      # the floor's normal points down in the picture (within 32 deg)
            continue
        s = int((np.abs(qs - As @ p) < 0.03).sum())
        if s > best:
            best, bp = s, p
    if bp is None or best < 120:
        return None
    p = bp
    for th in (0.03, 0.02, 0.02):
        w = np.abs(q - A @ p) < th
        if w.sum() < 200:
            return None
        p = np.linalg.lstsq(A[w], q[w], rcond=None)[0]
    L = float(np.linalg.norm(p))
    pitch, roll = angles_of_up(-p / L)
    return dict(z=1.0 / L, pitch=pitch, roll=roll, rms=float((q[w] - A[w] @ p).std()), n=int(w.sum()), share=float(w.mean()))


def good_floor(f):
    """Most of the lower half of the picture is that floor (nothing big stands in it)."""
    return f is not None and f["share"] > 0.6


# ----------------------------------------------------------------------------- one source
class AccelGate:
    """Is |a| what gravity gives? The length of the MEAN acceleration over a window: shaking averages out, while the mean (or median) of the lengths went
    up to 11.3 m/s2 on the driving rover (2026-12-16) with a perfectly good sensor."""

    def __init__(self, off=0.6, window_s=2.0, recover_s=2.0):
        self.off, self.window_s, self.recover_s = float(off), float(window_s), float(recover_s)
        self.q = collections.deque()
        self.mean, self.bad, self._ok_since, self._t_med = None, False, None, -math.inf

    def feed(self, t, acc):
        """acc: (ax, ay, az), or a number when only the length is known (then it should be averaged already)."""
        if self.q and (t < self.q[-1][0] - 5.0 or t - self.q[-1][0] > 5.0):       # another clock / a long gap
            self.q.clear()
            self._t_med = -math.inf
        if self.q and t - self.q[-1][0] < 0.018:
            return self.bad
        self.q.append((t, np.atleast_1d(np.asarray(acc, float))))
        while t - self.q[0][0] > self.window_s:
            self.q.popleft()
        if len(self.q) >= 5 and t - self.q[0][0] >= 0.3 and t - self._t_med >= 0.1:
            self._t_med = t
            a = np.array([v for _, v in self.q])
            self.mean = float(np.linalg.norm(a.mean(0)))
            slack = 3.0 * float(np.linalg.norm(a.std(0))) / math.sqrt(len(a))      # how far shaking alone can move the mean
            if not abs(self.mean - G) <= self.off + slack:       # nan counts as wrong
                self.bad, self._ok_since = True, None
            elif self.bad:
                self._ok_since = t if self._ok_since is None else self._ok_since
                if t - self._ok_since >= self.recover_s:
                    self.bad, self._ok_since = False, None
        return self.bad


class _Source:
    def __init__(self, c):
        self.c, self.h = c, collections.deque(maxlen=400)          # (t, unit up vector)
        self.gate = AccelGate(c["acc_off_mps2"], c["acc_window_s"], c["recover_s"])
        self.jump_t, self.jump = None, 0.0

    def add(self, t, up, turned):
        """turned: the most the gyro can have turned since the last sample (rad), None = unknown."""
        n = float(np.linalg.norm(up))
        if not math.isfinite(n) or n < 0.5:
            return
        up = np.asarray(up, float) / n
        if self.h:
            t0, u0 = self.h[-1]
            if t <= t0 and t0 - t < 5.0:
                return
            if t < t0 or t - t0 > 5.0:
                self.h.clear()
            elif turned is not None:
                a = math.degrees(math.acos(max(-1.0, min(1.0, float(up @ u0))))) - math.degrees(turned)
                if a > float(self.c["jump_deg"]):
                    self.jump_t, self.jump = t, a
                    self.h.clear()
        self.h.append((t, up))

    def at(self, t):
        """Up vector at time t, or None when there is no sample near enough in time."""
        h, age = self.h, float(self.c["max_age_s"])
        if not h or t > h[-1][0] + age or t < h[0][0] - age:
            return None
        if t >= h[-1][0]:
            return h[-1][1]
        if t <= h[0][0]:
            return h[0][1]
        i = len(h) - 1
        while h[i - 1][0] > t:
            i -= 1
        (ta, a), (tb, b) = h[i - 1], h[i]
        u = a + (b - a) * ((t - ta) / max(tb - ta, 1e-9))
        return u / np.linalg.norm(u)

    def why_not(self, now):
        """'' or why this source is not to be believed now."""
        g = self.gate
        now_a = g.mean if g.mean is not None or not g.q else float(np.linalg.norm(g.q[-1][1]))        # no mean yet (the first 0.3 s): the reading itself decides
        if g.bad or (g.mean is None and now_a is not None and not abs(now_a - G) <= g.off):
            return f"its accelerometer reads {now_a:.1f} m/s2 instead of 9.8"
        if self.jump_t is not None and now - self.jump_t < float(self.c["recover_s"]):
            return f"it jumped {self.jump:.0f} deg without the gyro turning"
        return ""


# ----------------------------------------------------------------------------- the constant between a source and the floor
class FloorOffset:
    """Learns, per source, floor attitude minus source attitude (roll, pitch in rad) while standing on level ground; see the module doc."""

    def __init__(self, c):
        self.c = {**DEFAULTS["floor_offset"], **(c or {})}
        self.value = {}                      # source -> (roll, pitch) rad
        self.how, self.refused = "", ""
        self._cur, self._segs = [], []       # [(t, yaw, {source: (droll, dpitch)})]; finished standing periods [(yaw, {source: mean})]

    @property
    def open(self):
        return bool(self.c["enabled"]) and not self.value

    def moved(self):
        self._close()

    def _mean(self):
        """{source: mean} of the present standing period, None while it is too short or too restless."""
        q, c = self._cur, self.c
        if len(q) < int(c["min_pictures"]) or q[-1][0] - q[0][0] < float(c["min_s"]):
            return None
        out = {}
        for k in q[-1][2]:
            a = np.array([d[k] for _, _, d in q if k in d])
            if len(a) >= int(c["min_pictures"]) and np.degrees(a.std(0)).max() <= float(c["max_spread_deg"]):
                out[k] = tuple(float(v) for v in np.median(a, axis=0))
        return out or None

    def _close(self):
        m = self._mean() if self._cur else None
        if m is not None:
            self._segs = (self._segs + [(self._cur[-1][1], m)])[-20:]
        self._cur = []

    def add(self, t, yaw, diffs, level_known):
        """One picture of a standing rover. diffs = {source: (droll, dpitch)}. Returns True when the offset has just been learned."""
        if self._cur and (t - self._cur[-1][0] > 1.0 or t < self._cur[-1][0]):
            self._close()
        self._cur.append((t, yaw, diffs))
        self._cur = self._cur[-200:]
        m = self._mean()
        if m is None:
            return False
        c, how = self.c, ""
        if level_known:
            how = "standing in the start zone"
        else:
            for y2, m2 in self._segs:
                far = abs(math.degrees(math.atan2(math.sin(yaw - y2), math.cos(yaw - y2))))
                both = [k for k in m if k in m2]
                if far >= float(c["heading_deg"]) and both and all(
                        math.degrees(max(abs(m[k][0] - m2[k][0]), abs(m[k][1] - m2[k][1]))) <= float(c["agree_deg"]) for k in both):
                    m, how = {k: tuple(0.5 * (a + b) for a, b in zip(m[k], m2[k])) for k in both}, f"the same at two headings {far:.0f} deg apart"
                    break
        if not how:
            return False
        lim = math.radians(float(c["max_deg"]))
        big = {k: v for k, v in m.items() if max(abs(v[0]), abs(v[1])) > lim}
        self.refused = "" if not big else "; ".join(
            f"{k} and the floor disagree by roll {math.degrees(v[0]):+.1f} / pitch {math.degrees(v[1]):+.1f} deg" for k, v in big.items())
        self.value = {k: v for k, v in m.items() if k not in big}
        self.how = how
        self._cur, self._segs = [], []
        return bool(self.value)


# ----------------------------------------------------------------------------- all of them
class AttitudeTracker:
    def __init__(self, tc_att=None, log=None):
        self.c = {**DEFAULTS, **(tc_att or {})}
        self.offset = FloorOffset(self.c.get("floor_offset"))
        self.log = log or (lambda *a, **k: None)
        self.src = {}                        # name -> _Source
        self._gyro = collections.deque(maxlen=600)          # (t, |w|)
        self.problem = ""                    # health panel: which source is not used and why
        self.none_since = None
        self._path = 0.0                     # driven (odometry, m)
        self._odo = None

    # ------------------------------------------------------------------ fed every control tick
    def _source(self, name):
        if name not in self.src:
            self.src[name] = _Source(self.c)
        return self.src[name]

    def _turned(self, t0, t1):
        """Upper bound of what the gyro turned in (t0, t1] (rad), None without gyro samples around it."""
        w = []
        for t, g in reversed(self._gyro):
            if t < t0 - 0.05:
                break
            if t <= t1 + 0.05:
                w.append(g)
        return max(w) * (t1 - t0) if w else None

    def observe(self, frame, core=None):
        """Every control tick (cheap): the attitude samples that came with this frame."""
        aux = getattr(frame, "aux", None) or {}
        imu = getattr(core, "imu", None) if core is not None else None
        smp = getattr(imu, "sample", None) if imu is not None else None
        batch = [s for s in (getattr(frame, "imu_batch", None) or []) if hasattr(s, "q")]
        if not batch and hasattr(smp, "q"):
            batch = [smp]
        accs = []
        for s in batch:
            if s.gyro is not None:
                if self._gyro and self._gyro[-1][0] - s.t > 5.0:      # another clock
                    self._gyro.clear()
                if not self._gyro or s.t > self._gyro[-1][0]:
                    self._gyro.append((s.t, math.sqrt(sum(float(v) ** 2 for v in s.gyro))))
            if s.acc is not None:
                accs.append((s.t, s.acc))
        if smp is not None:
            t = float(getattr(frame, "t", 0.0) or 0.0)
            fresh = getattr(imu, "fresh", None)
            ok = bool(fresh(t)) if callable(fresh) else True
            src = self._source("bno055")
            for ta, v in accs:
                src.gate.feed(ta, v)
            mount = getattr(imu, "mount", None)
            if ok and batch and mount is not None:
                last = src.h[-1][0] if src.h else -math.inf
                for s in batch:
                    if s.t - last >= 0.018 or s is batch[-1] or s.t < last - 5.0:
                        roll, pitch, _ = mount.attitude(s.q)
                        src.add(s.t, _up(roll, pitch), self._turned(last, s.t) if math.isfinite(last) and s.t > last else None)
                        last = s.t
            elif ok:
                src.add(float(getattr(smp, "t", t)), _up(float(imu.roll), float(imu.pitch)), None)
        g = aux.get("cam_gravity")
        if g is not None:
            try:
                tg, v = float(g[0]), np.array([float(x) for x in g[1:4]])
            except (TypeError, ValueError, IndexError):
                return
            src = self._source("realsense")
            if aux.get("cam_acc") is not None:                       # |a| of the camera's own accelerometer
                src.gate.feed(tg, float(aux["cam_acc"]))
            else:                                                    # a recording from before 2026-12-25: its IMU stream was that sensor
                for ta, w in accs:
                    src.gate.feed(ta, w)
            src.add(tg, -v, self._turned(src.h[-1][0], tg) if src.h and tg > src.h[-1][0] else None)      # up, in the CAMERA frame (the mount may be edited live)

    def drive(self, odo):
        """Odometry pose at each picture: how far the rover has driven in this run."""
        if odo is not None:
            if self._odo is not None:
                self._path += min(math.hypot(odo[0] - self._odo[0], odo[1] - self._odo[1]), 0.5)
            self._odo = (odo[0], odo[1])

    # ------------------------------------------------------------------ asked for every depth picture
    def _raw(self, name, t, mount):
        u = self.src[name].at(t)
        if u is None:
            return None
        return attitude_from_cam_gravity(-u, mount) if name == "realsense" else attitude_from_up(u)

    def at(self, t, mount, cloud=None, now=None):
        """Attitude for a picture taken at t (cloud: the same picture, not aligned), or None = nothing to be believed (self.problem says why)."""
        now = t if now is None else now
        have, bad = {}, {}
        for name in ("realsense", "bno055"):
            if name not in self.src:
                continue
            a, why = self._raw(name, t, mount), self.src[name].why_not(now)
            if why:
                bad[name] = why
            elif a is not None:
                o = self.offset.value.get(name, (0.0, 0.0))
                have[name] = (a[0] + o[0], a[1] + o[1])
        if not have and self.c["plane"] and cloud is not None and not cloud.aligned:
            f = fit_floor_plane(cloud, tuple(self.c["plane_rng"]), float(self.c["plane_max_deg"]))
            if f is not None:
                have["plane"] = (f[0], f[1])
        if not have and not bad:                                     # no IMU at all, or none near this picture
            if not self.src:
                have["static"] = (0.0, 0.0)
            else:
                bad["IMU"] = "no reading from the moment of the picture"
        used = next(iter(have), None)
        label = {"realsense": "the RealSense attitude", "bno055": "the IMU attitude"}
        text = "; ".join(f"{label.get(k, 'the IMU')} is not used, {w}" for k, w in bad.items())
        if text:
            text = "floor map: " + text + (f" (using: {used})" if used else ". No attitude left: nothing is written into the floor map")
        elif self.offset.refused:
            text = "floor map: " + self.offset.refused + f", more than {self.offset.c['max_deg']:g} deg: not corrected. Check the camera mount and the IMU"
        self.problem = text
        if used is None:
            self.none_since = now if self.none_since is None or now < self.none_since else self.none_since
            return None
        self.none_since = None
        roll, pitch = have[used]
        dmax, other = 0.0, ""
        for k, (r2, p2) in have.items():
            d = math.degrees(max(abs(r2 - roll), abs(p2 - pitch)))
            if d > dmax:
                dmax, other = d, k
        return Attitude(float(roll), float(pitch), used, round(dmax, 2), other if dmax > float(self.c["disagree_deg"]) else "", have)

    def learn(self, d, mount, yaw, level_known, now=None):
        """Feed the picture d (DepthFrame) to the floor offset when the rover stands. True when it has just been learned: what was mapped before is tilted."""
        o = self.offset
        if not o.open or not self.src or self._path > float(o.c["max_drive_m"]):
            return False
        w = [g for t, g in self._gyro if d.t - 0.5 <= t <= d.t + 0.1]
        if not w or max(w) > float(o.c["still_rad_s"]):
            o.moved()
            return False
        raw = {k: self._raw(k, d.t, mount) for k in self.src if not self.src[k].why_not(d.t if now is None else now)}
        raw = {k: v for k, v in raw.items() if v is not None}
        f = fit_floor(d) if raw else None
        if not good_floor(f):
            return False
        r, p = attitude_from_up(mount_rotation(mount) @ up_in_camera(f["pitch"], f["roll"]))
        if not o.add(d.t, yaw, {k: (r - v[0], p - v[1]) for k, v in raw.items()}, level_known):
            return False
        self.log("terrain: the floor against gravity, measured " + o.how + ": " + ", ".join(
            f"{k} roll {math.degrees(v[0]):+.2f} pitch {math.degrees(v[1]):+.2f} deg" for k, v in o.value.items()) + " (corrected in this run)",
            "INFO", "terrain")
        return True

    def hold(self, now):
        """'' or why a rover steered by the floor map must stand."""
        if self.none_since is None or now - self.none_since < float(self.c["hold_after_s"]):
            return ""
        return self.problem or "floor map: no attitude"

    def status(self):
        return dict(problem=self.problem, accel={k: None if s.gate.mean is None else round(s.gate.mean, 2) for k, s in self.src.items()},
                    offset_deg={k: [round(math.degrees(x), 2) for x in v] for k, v in self.offset.value.items()}, offset_how=self.offset.how)


def _up(roll, pitch):
    sr, sp = math.sin(roll), math.sin(pitch)
    return np.array([sp, sr, math.sqrt(max(1.0 - sp * sp - sr * sr, 1e-9))])
