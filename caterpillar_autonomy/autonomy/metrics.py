"""Derived metrics for the Sensors tab: 4-wheel slip, odometry-source disagreement (% error) and a rough sand-collection index."""
import collections
import math

from .mathutil import clamp

WHEELS = ["FL", "FR", "RL", "RR"]


class WheelMetrics:
    """Per-wheel rim speed and slip from four encoders. slip_i = how much faster wheel i spins than the chassis moves there
    (+ = spinning / digging in, - = locked / dragged).  The chassis reference comes from the IMU (or any fused source)."""

    def __init__(self, cfg):
        rb = cfg["robot"]
        self.r, self.T = rb["wheel_radius_m"], rb["track_width_m"]
        self.prev = None
        self.v = [0.0] * 4
        self.slip = [0.0] * 4
        self.skid_l = self.skid_r = 0.0
        self.yaw_rate_enc = 0.0
        self.yaw_err_pct = 0.0
        self.valid = False
        self.worst = ""

    def update(self, wheels, dt, v_ref, w_ref):
        self.valid = False
        if wheels is None or dt <= 0:
            self.prev = wheels
            return self
        if self.prev is None:
            self.prev = wheels
            return self
        raw = [(a - b) * self.r / dt for a, b in zip(wheels, self.prev)]
        self.prev = wheels
        if max(abs(x) for x in raw) > 3.0:                 # impossible jump (counter reset)
            return self
        self.v = [o + 0.3 * (n - o) for o, n in zip(self.v, raw)]
        left, right = v_ref - w_ref * self.T / 2.0, v_ref + w_ref * self.T / 2.0
        exp = [left, right, left, right]
        for i in range(4):
            s = clamp((self.v[i] - exp[i]) / max(abs(self.v[i]), 0.05), -1.5, 1.5) if abs(self.v[i]) > 0.04 else 0.0
            self.slip[i] += 0.2 * (s - self.slip[i])

        def mean(a, b):
            return (abs(a) + abs(b)) / 2.0
        mL, mR = mean(self.v[0], self.v[2]), mean(self.v[1], self.v[3])
        self.skid_l = clamp((self.v[0] - self.v[2]) / max(mL, 0.05), -2, 2) if mL > 0.04 else 0.0
        self.skid_r = clamp((self.v[1] - self.v[3]) / max(mR, 0.05), -2, 2) if mR > 0.04 else 0.0
        self.yaw_rate_enc = ((self.v[1] + self.v[3]) / 2.0 - (self.v[0] + self.v[2]) / 2.0) / self.T
        if abs(w_ref) > 0.1:
            self.yaw_err_pct = 100.0 * (self.yaw_rate_enc - w_ref) / abs(w_ref)
        else:
            self.yaw_err_pct *= 0.95
        i = max(range(4), key=lambda k: abs(self.slip[k]))
        self.worst = WHEELS[i] if abs(self.slip[i]) > 0.25 else ""
        self.valid = True
        return self

    def as_dict(self):
        d = {"valid": self.valid, "skid_left": round(self.skid_l, 3), "skid_right": round(self.skid_r, 3),
             "yaw_rate_enc": round(self.yaw_rate_enc, 3), "yaw_err_pct": round(self.yaw_err_pct, 1), "worst": self.worst}
        for n, v, s in zip(WHEELS, self.v, self.slip):
            d["v_" + n] = round(v, 3)
            d["slip_" + n] = round(s, 3)
        return d


class OdomCompare:
    """Distance travelled over a sliding window according to each source, and its % error against the best reference."""
    ORDER = ["slam", "vo", "ekf", "imu", "enc", "cmd"]

    def __init__(self, window_s=10.0):
        self.window = window_s
        self.q = collections.deque()
        self.pct = {}
        self.dist = {}
        self.ref = None

    def update(self, t, **ds):
        self.q.append((t, {k: abs(v) for k, v in ds.items() if v is not None}))
        while self.q and t - self.q[0][0] > self.window:
            self.q.popleft()
        dist = collections.defaultdict(float)
        for _, d in self.q:
            for k, v in d.items():
                dist[k] += v
        self.dist = dict(dist)
        self.ref = next((k for k in self.ORDER if dist.get(k, 0) > 0.05), None)
        self.pct = {}
        if self.ref:
            for k, v in dist.items():
                self.pct[k] = 100.0 * (v - dist[self.ref]) / dist[self.ref] if k != self.ref else 0.0
        return self


class CollectionMetric:
    """Rough sand-collection index for an excavate pass: speed deficit while advancing under load + pitch change after
    lifting the bucket. kg = k * index; enter a weighed mass to learn k."""

    def __init__(self, k=1.0):
        self.k = k
        self.active = False
        self.history = []
        self._reset()

    def _reset(self):
        self.n = 0
        self.deficit = 0.0
        self.vib = 0.0
        self.pitch0 = 0.0
        self.t = 0.0

    def begin(self, pitch):
        self._reset()
        self.active, self.pitch0 = True, pitch

    def update(self, dt, v_cmd_model, v_meas, vib):
        if not self.active or v_cmd_model <= 0.01:
            return
        self.n += 1
        self.deficit += clamp((v_cmd_model - v_meas) / v_cmd_model, 0.0, 1.0)
        self.vib += vib
        self.t += dt

    def finish(self, pitch_after):
        if not self.active:
            return None
        self.active = False
        n = max(self.n, 1)
        resist = self.deficit / n
        dp = abs(pitch_after - self.pitch0)
        index = resist + 4.0 * dp + 0.2 * (self.vib / n)
        rec = dict(index=round(index, 3), resistance=round(resist, 3), pitch_shift_deg=round(math.degrees(dp), 2),
                   est_kg=round(self.k * index, 2), measured_kg=None)
        self.history.append(rec)
        return rec

    def calibrate(self, measured_kg):
        """Attach the real weighed mass to the latest pass and refit k (mean of measured/index)."""
        if not self.history:
            return None
        self.history[-1]["measured_kg"] = float(measured_kg)
        ks = [h["measured_kg"] / h["index"] for h in self.history if h["measured_kg"] is not None and h["index"] > 1e-3]
        if ks:
            self.k = sum(ks) / len(ks)
            self.history[-1]["est_kg"] = round(self.k * self.history[-1]["index"], 2)
        return self.k
