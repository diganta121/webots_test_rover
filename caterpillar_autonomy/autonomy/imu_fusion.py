"""Two-IMU yaw-rate fusion (V8 FUSE): the RealSense D435i (BMI055) and a BNO055 / BNO085 in one heading.

NO magnetometer anywhere (rulebook). Both IMUs are used as gyro + accel only. What this does, per IMU and in the ROBOT frame:
  * yaw rate  w_i = (R_rs_i @ gyro_i)[2] - bias_i       (R_rs_i = that IMU's sensor -> robot mount)
  * bias_i    learned while the rover is still (both gyros read ~0), plus a very slow nudge of the NOISIER gyro's bias from the
              disagreement while moving slowly (the quieter gyro is the reference; this cannot tell a real bias from a scale error,
              so it is only applied below `rel_bias_max_w`)
  * noise_i   measured while still (std of the rate in a short window), inverse-variance weights  1/var_i
  * outliers  a gyro that is stale, saturated, not finite, or frozen (identical values while the other one moves) is dropped
              (event) and the other one carries the heading; no gyro at all = no sample (the core falls back as with no IMU)
Output: ImuSample in the PRIMARY IMU's sensor frame (so imu.mount_matrix stays valid), whose yaw is the integral of the fused rate
and whose roll / pitch come from the base IMU's own attitude (for the RealSense that is its Mahony accel + gyro complementary filter,
adapters/realsense.py ImuFusion: tilt from the accelerometer when it is the only IMU). Zero cost when imu.source is not fused.
Also here: ImuComparison, the maths of the 'IMU comparison' self-test."""
import collections
import math

import numpy as np

from .imu import quat_to_matrix
from .mathutil import wrap
from .types import ImuSample

DEFAULTS = dict(
    primary="bno055",           # which IMU's sensor frame (mount) the fused sample is expressed in, and the output clock while it lives
    still_rate_rad_s=0.03,      # both gyros read less than this (window mean) ...
    still_std_rad_s=0.05,       # ... with less scatter than this = the rover is still
    still_window_s=0.6,
    still_settle_s=1.0,         # after the last drive / turn command (or manual RC) this long must pass before a still bias is learned (motor lag, coasting)
    bias_tau_s=15.0,            # time constant of the still-bias estimate
    rel_bias_gain=0.002,        # 1/s: slow pull of the noisier gyro's bias toward the quieter one while moving slowly
    rel_bias_max_w=0.3,         # ... only while the fused |rate| is below this (rad/s)
    noise_prior={"bno055": 0.004, "bno085": 0.003, "realsense": 0.010},   # rad/s per sample before it is measured (CALIBRATE: IMU comparison)
    noise_floor=0.0005,
    noise_tau_s=30.0,
    sat_rad_s=6.0,              # |rate| above this = saturated
    flat_n=15,                  # this many identical raw samples in a row while the other IMU turns = frozen
    flat_other_w=0.1,
    max_age_s=0.3,              # an IMU with no sample for this long is dead (event), the other one carries on
    outlier_floor_rad_s=0.15,   # disagreement above floor + outlier_sigma * sqrt(var_a + var_b) is reported
    outlier_sigma=6.0,
)


def mat_to_quat(R):
    """Rotation matrix -> (w, x, y, z)."""
    R = np.asarray(R, float)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = ((0.25 * s), (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = ((R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s)
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = ((R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s)
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = ((R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s)
    return tuple(float(v) for v in q)


def _trapz(y, x):
    return float(np.sum(0.5 * (y[1:] + y[:-1]) * np.diff(x)))


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class _Chan:
    """One IMU as the fuser sees it."""

    def __init__(self, name, R_rs, noise0, c):
        self.name, self.R, self.c = name, np.asarray(R_rs, float).reshape(3, 3), c
        self.bias = 0.0
        self.var = max(noise0, c["noise_floor"]) ** 2
        self.win = collections.deque()              # (t, w) for the still test
        self.sum, self.n = 0.0, 0                   # rate accumulated since the last output
        self.w_last = None
        self.t_last = None
        self.sample = None                          # latest ImuSample
        self.raw_prev, self.flat = None, 0
        self.dead = True                            # no (valid) sample yet / stale / dropped
        self.why = "no samples yet"
        self.still_mean = None
        self.still_t = 0.0                          # seconds of still data seen so far (the first bias is a running mean, then the EW)

    def rate_of(self, s):
        return float((self.R @ np.asarray(s.gyro, float))[2])


class YawFuser:
    """feed(batches, now) -> [ImuSample]. batches = {name: [ImuSample, ...]} (samples of every IMU since the last call, any order).
    mounts = {name: 3x3 sensor->robot}. The first name of `names` that is `primary` defines the output frame."""

    def __init__(self, mounts, cfg=None):
        c = dict(DEFAULTS)
        c.update(cfg or {})
        self.c = c
        prior = c["noise_prior"]
        self.ch = {n: _Chan(n, R, prior.get(n, 0.006), c) for n, R in mounts.items()}
        self.primary = c["primary"] if c["primary"] in self.ch else next(iter(self.ch))
        self.yaw = None
        self.t_out = None
        self.events = []
        self.base_name = None
        self.drops = collections.Counter()
        self.cmd_known, self.t_moved = False, None    # note_command(): without it only the gyro still test is used (a real slow curve looks still)

    # ------------------------------------------------------------------ helpers
    def _event(self, msg):
        self.events.append(msg)
        del self.events[:-50]

    def note_command(self, t, moving):
        """Tell the fuser whether the rover is being driven (a drive / turn command is active, or the RC is in manual). Biases are learned only
        while it is NOT: a slow real turn (wheel gain mismatch on a straight drive: ~0.015 rad/s measured in the simulator) looks exactly like
        a gyro bias to both gyros."""
        self.cmd_known = True
        if moving:
            self.t_moved = t

    def take_events(self):
        e, self.events = self.events, []
        return e

    def _drop(self, ch, why):
        if not ch.dead or ch.why != why:
            self._event(f"IMU fusion: {ch.name} gyro dropped ({why}); " +
                        ("the other IMU carries the heading" if any(not o.dead for o in self.ch.values() if o is not ch) else "no IMU left"))
            self.drops[why] += 1
        ch.dead, ch.why = True, why

    def _revive(self, ch):
        if ch.dead:
            if ch.why != "no samples yet":
                self._event(f"IMU fusion: {ch.name} gyro is back")
            ch.dead, ch.why = False, ""

    def status(self):
        """Per IMU: bias, sigma, alive, why (when dead), t_last (time of its last sample, the clock of the samples: None = never).
        Plus `base` (the IMU that drives the output right now) and `yaw`."""
        return {n: dict(bias=round(ch.bias, 5), sigma=round(math.sqrt(ch.var), 5), alive=not ch.dead, why=ch.why, t_last=ch.t_last)
                for n, ch in self.ch.items()} | dict(base=self.base_name, yaw=self.yaw)

    def rates(self):
        """Latest bias-corrected robot yaw rate of every IMU that is alive (rad/s): the self-test compares them."""
        return {n: ch.w_last - ch.bias for n, ch in self.ch.items() if not ch.dead and ch.w_last is not None}

    # ------------------------------------------------------------------ per sample
    def _ingest(self, ch, s):
        c = self.c
        if s is None or s.gyro is None or not all(math.isfinite(v) for v in s.gyro) or not all(math.isfinite(v) for v in s.q):
            self._drop(ch, "not finite")
            return
        w = ch.rate_of(s)
        if abs(w) > c["sat_rad_s"]:
            self._drop(ch, "saturated")
            return
        raw = tuple(s.gyro)
        ch.flat = ch.flat + 1 if raw == ch.raw_prev else 0
        ch.raw_prev = raw
        if ch.flat >= c["flat_n"]:
            others = [o.w_last - o.bias for o in self.ch.values() if o is not ch and not o.dead and o.w_last is not None]
            if others and abs(others[0]) > c["flat_other_w"]:
                self._drop(ch, "frozen")
                return
        if ch.dead and ch.why == "frozen" and ch.flat > 0:
            return                                   # stays dropped until its value changes again
        if ch.dead:
            self._revive(ch)
        ch.sample, ch.w_last, ch.t_last = s, w, s.t
        ch.sum += w - ch.bias
        ch.n += 1
        ch.win.append((s.t, w))
        while ch.win and s.t - ch.win[0][0] > c["still_window_s"]:
            ch.win.popleft()

    def _learn(self, dt):
        """Bias and noise updates, once per output step."""
        c = self.c
        live = [ch for ch in self.ch.values() if not ch.dead]
        still = bool(live)
        if self.cmd_known and self.t_moved is not None and (self.t_out - self.t_moved) < c["still_settle_s"]:
            still = False
        for ch in live:
            if len(ch.win) < 4:
                still = False
                continue
            ws = np.array([w for _, w in ch.win])
            ch.still_mean = float(ws.mean())
            if abs(ch.still_mean - ch.bias) > c["still_rate_rad_s"] or ws.std() > c["still_std_rad_s"]:
                still = False
        if still:
            for ch in live:
                a = max(dt / (ch.still_t + dt), 1.0 - math.exp(-dt / c["bias_tau_s"]))    # running mean first, then the time constant
                ch.still_t += dt
                ch.bias += a * (ch.still_mean - ch.bias)
                ws = np.array([w for _, w in ch.win])
                v = max(float(ws.var()), c["noise_floor"] ** 2)
                b = 1.0 - math.exp(-dt / c["noise_tau_s"])
                ch.var += b * (v - ch.var)
        elif len(live) == 2:
            a, b = live
            wf = 0.5 * ((a.w_last - a.bias) + (b.w_last - b.bias))
            if abs(wf) < c["rel_bias_max_w"]:
                noisy, quiet = (a, b) if a.var >= b.var else (b, a)
                d = (noisy.w_last - noisy.bias) - (quiet.w_last - quiet.bias)
                noisy.bias += c["rel_bias_gain"] * dt * d

    def _fuse(self):
        live = [ch for ch in self.ch.values() if not ch.dead]
        ws = []
        for ch in live:
            w = (ch.sum / ch.n) if ch.n else (ch.w_last - ch.bias)
            ws.append((w, 1.0 / ch.var))
        if len(ws) == 2:
            (wa, ia), (wb, ib) = ws
            if abs(wa - wb) > self.c["outlier_floor_rad_s"] + self.c["outlier_sigma"] * math.sqrt(1 / ia + 1 / ib):
                self.drops["disagree"] += 1
                if self.drops["disagree"] % 100 == 1:
                    self._event(f"IMU fusion: the gyros disagree ({wa:+.3f} vs {wb:+.3f} rad/s); weighting by noise (the quieter one wins)")
        tot = sum(i for _, i in ws)
        return sum(w * i for w, i in ws) / tot

    def _out(self, t, w_f):
        p = self.ch[self.primary]
        base = p if not p.dead else next((ch for ch in self.ch.values() if not ch.dead), None)
        if base is None or base.sample is None:
            return None
        s = base.sample
        R_wr = quat_to_matrix(*s.q) @ base.R.T
        psi = math.atan2(R_wr[1, 0], R_wr[0, 0])
        R_tilt = _rz(-psi) @ R_wr
        if self.yaw is None or base.name != self.base_name:
            if self.yaw is None:
                self.yaw = psi
            self.base_name = base.name
        R_ws = _rz(self.yaw) @ R_tilt @ p.R
        gvec = np.asarray(s.gyro, float)
        g_r = base.R @ gvec
        g_r[2] = w_f
        T = p.R.T @ base.R                                       # base sensor -> primary sensor
        acc = tuple(float(v) for v in T @ np.asarray(s.acc, float)) if s.acc is not None else None
        lin = tuple(float(v) for v in T @ np.asarray(s.lin, float)) if s.lin is not None else None
        return ImuSample(t=t, q=mat_to_quat(R_ws), gyro=tuple(float(v) for v in p.R.T @ g_r), acc=acc, lin=lin,
                         cal=s.cal if s.cal[1] >= 1 else (3, 3, 3, 0), ts_us=int(t * 1e6))

    # ------------------------------------------------------------------ public
    def feed(self, batches, now=None):
        flat = sorted(((s.t, n, s) for n, b in batches.items() if n in self.ch for s in b), key=lambda x: x[0])
        out = []
        for t, n, s in flat:
            ch = self.ch[n]
            self._ingest(ch, s)
            clock = self.primary if not self.ch[self.primary].dead else None
            if clock is None:
                clock = next((k for k, o in self.ch.items() if not o.dead), None)
            if n != clock or ch.dead:
                continue
            if self.t_out is None:
                self.t_out = t
                self._reset_acc()
                continue
            dt = t - self.t_out
            if dt <= 0.0:
                continue
            w_f = self._fuse()
            self._learn(dt)
            if self.yaw is None:
                self._out(t, w_f)                                 # sets the starting yaw
            else:
                self.yaw = wrap(self.yaw + w_f * min(dt, 0.5))
            o = self._out(t, w_f)
            self.t_out = t
            self._reset_acc()
            if o is not None:
                out.append(o)
        if now is not None:                                       # an IMU that stopped talking
            for ch in self.ch.values():
                if not ch.dead and ch.t_last is not None and now - ch.t_last > self.c["max_age_s"]:
                    self._drop(ch, "stale")
        return out

    def _reset_acc(self):
        for ch in self.ch.values():
            ch.sum, ch.n = 0.0, 0


class ImuComparison:
    """Maths of the 'IMU comparison' self-test: feed (t, w_a, w_b) robot yaw rates of two IMUs (raw gyro, bias NOT removed) in a
    still phase (~20 s) then a turn phase (a hand turn). result() gives per IMU: bias, noise (rad/s per sample), bias drift (deg/h
    equivalent from block means over the still phase), the scale of b relative to a over the turn, and a recommendation.
    Nothing here assumes which IMU is better: it reports what was measured."""

    def __init__(self, name_a="bno055", name_b="realsense"):
        self.na, self.nb = name_a, name_b
        self.still, self.turn = [], []

    def add_still(self, t, wa, wb):
        self.still.append((t, wa, wb))

    def add_turn(self, t, wa, wb):
        self.turn.append((t, wa, wb))

    def result(self, min_still_s=10.0):
        if len(self.still) < 20 or self.still[-1][0] - self.still[0][0] < min_still_s:
            return dict(ok=False, reason="need a still phase of at least %.0f s" % min_still_s)
        a = np.array(self.still)
        t = a[:, 0] - a[0, 0]
        res = dict(ok=True, still_s=float(t[-1]))
        stats = {}
        for k, name in ((1, self.na), (2, self.nb)):
            w = a[:, k]
            nb = max(2, int(t[-1] // 4.0))                                       # block means of ~4 s: the slope of those is the bias drift
            idx = np.array_split(np.arange(len(w)), nb)
            bt = np.array([t[i].mean() for i in idx])
            bm = np.array([w[i].mean() for i in idx])
            slope = float(np.polyfit(bt, bm, 1)[0])                              # rad/s per s
            noise = float(np.mean([w[i].std() for i in idx]))
            stats[name] = dict(bias_rad_s=float(w.mean()), noise_rad_s=noise, drift_deg_per_h_per_s=math.degrees(slope) * 3600.0,
                               heading_drift_deg_per_min=abs(math.degrees(float(w.mean()))) * 60.0)
        res["imus"] = stats
        if len(self.turn) >= 10:
            b = np.array(self.turn)
            tt = b[:, 0]
            ia = float(_trapz(b[:, 1] - stats[self.na]["bias_rad_s"], tt))
            ib = float(_trapz(b[:, 2] - stats[self.nb]["bias_rad_s"], tt))
            if abs(ia) > math.radians(20):
                res["turn_deg"] = {self.na: math.degrees(ia), self.nb: math.degrees(ib)}
                res["scale_b_over_a"] = ib / ia
        # recommendation: the lower white noise AND the smaller |bias| (the bias is learned, but a small one means a quiet device)
        na, nb = stats[self.na], stats[self.nb]
        sa = na["noise_rad_s"] * 100 + abs(na["bias_rad_s"])
        sb = nb["noise_rad_s"] * 100 + abs(nb["bias_rad_s"])
        better = self.na if sa <= sb else self.nb
        res["better_single"] = better
        res["recommend"] = "fused" if abs(sa - sb) / max(sa, sb, 1e-9) < 0.8 else better
        return res
