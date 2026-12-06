"""Simulated pair of IMUs for the FUSE tests (sim.dual_imu.enabled): a BNO055-like unit (low noise, its own fused output lags the
true rate a little) and a D435i / BMI055-like unit (noisier gyro, larger bias, faster bias walk). Each one INTEGRATES ITS OWN
measured rate for its heading (that is what a bias does to a real IMU), keeps the true roll / pitch, and can die mid-run
(`<name>_dies_at_s`: silent | frozen | saturated). Sensor frame = robot frame for both (no mount rotation here); each has its own
arbitrary yaw offset, like real units. bias0 is the RESIDUAL bias after each device's own start-up calibration (0.0005 rad/s = 1.7 deg/min, the stack's imu.yaw_drift_deg_per_min).
Numbers are plausible, not measured: replace them with the IMU comparison self-test results."""
import math

import numpy as np

from ..imu import G
from ..types import ImuSample
from .kinsim import _mat_to_quat, rot_zyx

DEFAULTS = {
    "bno055": dict(noise=0.004, bias0=0.0005, bias_walk=0.00005, lag_s=0.05, yaw0_deg=37.0, scale=1.0),
    "realsense": dict(noise=0.010, bias0=0.0012, bias_walk=0.00015, lag_s=0.0, yaw0_deg=-80.0, scale=1.0),
}


class _SimUnit:
    def __init__(self, name, c, rng):
        self.name, self.c, self.rng = name, c, rng
        self.bias = float(c["bias0"]) * (1.0 if rng.random() < 0.5 else -1.0)
        self.yaw = None
        self.w_lag = 0.0
        self.last = None

    def step(self, sm, dt, die_at, die_mode):
        c, n = self.c, self.rng.normal
        self.bias += n(0.0, c["bias_walk"] * math.sqrt(dt))
        w_true = c["scale"] * sm.w_true
        if c["lag_s"] > 0:
            self.w_lag += (w_true - self.w_lag) * min(1.0, dt / c["lag_s"])
            w_true = self.w_lag
        w = w_true + self.bias + n(0.0, c["noise"])
        if self.yaw is None:
            self.yaw = sm.yaw + math.radians(c["yaw0_deg"])
        self.yaw += w * dt
        dead = die_at is not None and sm.t >= die_at
        if dead and die_mode == "silent":
            return None
        if dead and die_mode == "frozen" and self.last is not None:
            return ImuSample(t=sm.t, q=self.last.q, gyro=self.last.gyro, acc=self.last.acc, lin=self.last.lin, cal=self.last.cal,
                             ts_us=int(sm.t * 1e6))
        if dead and die_mode == "saturated":
            w = 9.0
        R = rot_zyx(self.yaw, -sm.pitch_extra, sm.roll_extra)
        acc = R.T @ np.array([0.0, 0.0, G]) + n(0.0, 0.03, 3)
        s = ImuSample(t=sm.t, q=tuple(float(v) for v in _mat_to_quat(R)), gyro=(float(n(0, 0.003)), float(n(0, 0.003)), float(w)),
                      acc=tuple(float(v) for v in acc), lin=(0.0, 0.0, 0.0), cal=(3, 3, 3, 0), ts_us=int(sm.t * 1e6))
        self.last = s
        return s


class DualImu:
    def __init__(self, cfg, rng):
        d = cfg["sim"].get("dual_imu") or {}
        self.units = {}
        for name in ("bno055", "realsense"):
            c = dict(DEFAULTS[name])
            c.update(d.get(name) or {})
            self.units[name] = _SimUnit(name, c, rng)
        self.die = {n: (d.get(n + "_dies_at_s"), d.get(n + "_dies_mode", "silent")) for n in self.units}
        self.q = {n: [] for n in self.units}

    def step(self, sm, dt):
        for n, u in self.units.items():
            s = u.step(sm, dt, *self.die[n])
            if s is not None:
                self.q[n].append(s)

    def take(self):
        out, self.q = self.q, {n: [] for n in self.units}
        return out

    def truth_yaw_error(self, sm, name):
        """Heading error (rad) of one unit against the truth, ignoring its arbitrary offset."""
        u = self.units[name]
        return None if u.yaw is None else (u.yaw - math.radians(u.c["yaw0_deg"]) - sm.yaw)
