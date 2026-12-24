"""Seeded sensor error models for the kinematic simulator (config `sim_errors:`, default OFF).

    se = SensorErrors(cfg, seed)          # SimIO builds it only when cfg["sim_errors"]["enabled"] is true
    frame = se.apply(frame)               # SimIO.read_frame, last step: the frame the core sees
    se.attach_core(core)                  # optional: the tag model wraps core.detector.observe (tags are found in the IMAGE, not in the frame)

Models: depth (holes, noise, stale frame, scale bias), IMU (gyro bias + drift, noise, frozen reading, dropout), encoders (dead wheel, wrong sign,
count loss, wrong counts_per_rev), camera (frozen frame, blackout, dim, blur), tags (miss, wrong id, pose noise), serial (lost / late samples).
Every model has its OWN random stream (numpy SeedSequence of seed + sim_errors.seed + the model's number), so switching one model on never moves
another's numbers, and the simulator's own streams are never touched: with `enabled: false` nothing here runs at all.
Scheduled silences reuse adapters/fault_wrap.py (imu_silence, camera_blackout) instead of a second implementation.

Everything here is a SIMULATION of a failure: no real rover has shown that these models look like the real faults. Pure Python + numpy + cv2.
"""
import dataclasses
import math

import cv2
import numpy as np

from adapters.fault_wrap import Fault, FaultWrap

MODELS = ("depth", "imu", "encoders", "camera", "tags", "serial")


def _noop_log(*_a, **_k):
    return None


class SensorErrors:
    def __init__(self, cfg, seed=0):
        self.cfg = cfg
        c = cfg["sim_errors"]
        self.c = c
        base = int(seed) + int(c.get("seed", 0))
        self.rng = {m: np.random.default_rng([base & 0xFFFFFFFF, 7919, i]) for i, m in enumerate(MODELS)}
        self.windows = self._draw_windows(c)
        self._fw = FaultWrap(None, self.windows, _noop_log)           # only its _corrupt / _heartbeats are used (no wrapped io)
        self.keep = {}                                                # last good / frozen values per sensor
        self.enc = None                                               # (previous raw wheel angles, delivered wheel angles)
        self.queue = {"imu": [], "wheels": []}
        self.events = []                                              # (t, model, text), for the tests and the fuzz report

    # ------------------------------------------------------------------ schedule
    def _draw_windows(self, c):
        """Random silences, drawn once: Fault objects of fault_wrap (imu_silence / camera_blackout)."""
        lo, hi = float(c["windows_t_min_s"]), float(c["windows_t_max_s"])
        out = []
        for model, kind, n_key, d_key in (("imu", "imu_silence", "dropout_windows", "dropout_dur_s"),
                                          ("camera", "camera_blackout", "blackout_windows", "blackout_dur_s")):
            for _ in range(int(c[model].get(n_key, 0) or 0)):
                out.append(Fault(kind=kind, t=float(self.rng[model].uniform(lo, hi)), dur=float(c[model][d_key]), depth=True))
        return out

    def _on(self, model, t):
        m = self.c[model]
        until = m.get("until_s")
        return t >= float(m.get("from_s", 0.0) or 0.0) and (until is None or t < float(until))

    # ------------------------------------------------------------------ frame
    def apply(self, f):
        t = f.t
        self._depth(f, t)
        self._imu(f, t)
        self._encoders(f, t)
        self._camera(f, t)
        self._serial(f, t)
        self._fw._corrupt(f, t)                                       # scheduled silences (fault_wrap kinds)
        self._fw._heartbeats(f, t)                                    # the worker watchdog sees a silent sensor as on the rover
        return f

    # ------------------------------------------------------------------ depth
    def _depth(self, f, t):
        c, rng = self.c["depth"], self.rng["depth"]
        d = f.depth
        if d is None or not f.depth_new or not self._on("depth", t):
            if d is not None and f.depth_new:
                self.keep["depth"] = d
            return
        if "depth" in self.keep and rng.random() < float(c["stale_prob"]):
            f.depth = dataclasses.replace(self.keep["depth"])        # the previous frame again, with its old stamp
            f.depth_new = True
            self.events.append((t, "depth", "stale frame"))
            return
        a = np.array(d.depth, dtype=np.float32, copy=True)
        sc = float(c["scale"])
        if sc != 1.0:
            a *= sc
        if float(c["noise_rel"]) > 0.0:
            a *= 1.0 + rng.normal(0.0, float(c["noise_rel"]), a.shape).astype(np.float32)
        if float(c["dropout_frac"]) > 0.0:
            a[rng.random(a.shape) < float(c["dropout_frac"])] = 0.0
        f.depth = dataclasses.replace(d, depth=a)
        self.keep["depth"] = f.depth

    # ------------------------------------------------------------------ imu
    @staticmethod
    def _rot_q(q, a):
        """Quaternion q (w, x, y, z) turned by `a` rad about the world z axis."""
        h = 0.5 * a
        c, s = math.cos(h), math.sin(h)
        w, x, y, z = q
        return (c * w - s * z, c * x - s * y, c * y + s * x, c * z + s * w)

    def _imu(self, f, t):
        c, rng = self.c["imu"], self.rng["imu"]
        if not self._on("imu", t):
            if f.imu is not None:
                self.keep["imu"] = (f.imu, f.imu_yaw)
            return
        if f.imu is None and f.imu_yaw is None:
            return
        if float(c["dropout_prob"]) > 0.0 and rng.random() < float(c["dropout_prob"]):
            f.imu, f.imu_yaw, f.imu_ok, f.imu_batch = None, None, False, None
            return
        t0 = float(c.get("from_s", 0.0) or 0.0)
        age = t - t0
        b0, db = float(c["gyro_bias_rad_s"]), float(c["gyro_drift_rad_s2"])
        a = b0 * age + 0.5 * db * age * age                           # yaw error that has built up
        g = b0 + db * age                                             # bias on the gyro z
        if c["freeze"]:
            if "imu_frozen" not in self.keep:
                self.keep["imu_frozen"] = (f.imu, f.imu_yaw)
            s0, y0 = self.keep["imu_frozen"]
            f.imu = None if f.imu is None or s0 is None else dataclasses.replace(s0, t=f.imu.t)
            f.imu_yaw = y0
            return
        if a == 0.0 and g == 0.0 and not float(c["noise_rad"]):
            return                                                    # neutral: the sample is left exactly as it is
        n = float(c["noise_rad"]) * rng.normal() if float(c["noise_rad"]) > 0.0 else 0.0
        if f.imu is not None:
            s = f.imu
            gyro = s.gyro if s.gyro is None else (s.gyro[0], s.gyro[1], s.gyro[2] + g)
            f.imu = dataclasses.replace(s, q=self._rot_q(s.q, a + n), gyro=gyro)
        if f.imu_batch:
            f.imu_batch = [dataclasses.replace(s, q=self._rot_q(s.q, a), gyro=None if s.gyro is None else (s.gyro[0], s.gyro[1], s.gyro[2] + g))
                           for s in f.imu_batch]
        if f.imu_yaw is not None:
            y = f.imu_yaw + a + n
            f.imu_yaw = math.atan2(math.sin(y), math.cos(y))

    # ------------------------------------------------------------------ encoders
    def _encoders(self, f, t):
        c, rng = self.c["encoders"], self.rng["encoders"]
        if f.wheels is None:
            return
        raw = np.array(f.wheels, dtype=float)
        if self.enc is None:
            self.enc = (raw.copy(), np.zeros(4))                       # (previous raw counts, delivered - raw)
        prev, off = self.enc
        if self._on("encoders", t) and self._encoders_active(c):
            d = (raw - prev) * float(c["sign"]) * float(c["cpr_scale"])
            for i in c["dead_wheels"] or []:
                d[int(i)] = 0.0
            if float(c["count_loss_prob"]) > 0.0:
                d[rng.random(4) < float(c["count_loss_prob"])] = 0.0
            off = (prev + off + d) - raw                               # the error stays in the counts after the model ends: no jump back
        self.enc = (raw, off)
        out = raw + off
        f.wheels = tuple(float(x) for x in out)
        f.wheel_pos = (float(out[0] + out[2]) / 2.0, float(out[1] + out[3]) / 2.0)

    @staticmethod
    def _encoders_active(c):
        return bool(c["dead_wheels"]) or float(c["sign"]) != 1.0 or float(c["cpr_scale"]) != 1.0 or float(c["count_loss_prob"]) > 0.0

    # ------------------------------------------------------------------ camera
    def _camera(self, f, t):
        c = self.c["camera"]
        img = f.image
        if img is None or not self._on("camera", t):
            if img is not None:
                self.keep["image"] = img
            return
        if c["freeze"] and "image" in self.keep:
            f.image = self.keep["image"]
            return
        if float(c["dim"]) != 1.0:
            img = np.clip(img.astype(np.float32) * float(c["dim"]), 0, 255).astype(img.dtype)
        k = int(c["blur_px"] or 0)
        if k > 1:
            img = cv2.blur(img, (k, k))
        f.image = img
        self.keep["image"] = img

    # ------------------------------------------------------------------ serial link
    def _serial(self, f, t):
        c, rng = self.c["serial"], self.rng["serial"]
        if not self._on("serial", t):
            return
        if float(c["drop_prob"]) > 0.0 and rng.random() < float(c["drop_prob"]):
            f.imu, f.imu_yaw, f.imu_ok, f.imu_batch = None, None, False, None
            f.wheels = f.wheel_pos = None
            f.lidar, f.lidar_new = None, False
            self.events.append((t, "serial", "dropped"))
            return
        n = int(c["delay_ticks"] or 0)
        if n > 0:
            for key, val in (("imu", (f.imu, f.imu_yaw)), ("wheels", (f.wheels, f.wheel_pos))):
                q = self.queue[key]
                q.append(val)
                late = q.pop(0) if len(q) > n else None
                if key == "imu":
                    f.imu, f.imu_yaw = late if late else (None, None)
                    f.imu_ok = late is not None
                    f.imu_batch = None
                else:
                    f.wheels, f.wheel_pos = late if late else (None, None)

    # ------------------------------------------------------------------ tags
    def attach_core(self, core):
        """Wrap core.detector.observe: tags come out of the camera image, so their errors are applied to the TagObs list it returns."""
        det = getattr(core, "detector", None)
        if det is None or getattr(det, "_sim_errors", None) is not None:
            return
        orig = det.observe
        se = self

        def observe(image, t, want_id=None, allow_fallback=True):
            return se.filter_tags(orig(image, t, want_id=want_id, allow_fallback=allow_fallback), t)
        det.observe = observe
        det._sim_errors = self

    def filter_tags(self, obs, t):
        c, rng = self.c["tags"], self.rng["tags"]
        if not self._on("tags", t) or not obs:
            return obs
        out = []
        pool = [int(i) for i in c["wrong_id_pool"]]
        for o in obs:
            if rng.random() < float(c["miss_prob"]):
                self.events.append((t, "tags", f"missed {o.id}"))
                continue
            kw = {}
            if rng.random() < float(c["wrong_id_prob"]):
                others = [i for i in pool if i != o.id]
                if others:
                    kw["id"] = int(rng.choice(others))
                    self.events.append((t, "tags", f"wrong id {o.id} -> {kw['id']}"))
            ps, hs = float(c["pos_sigma_m"]), float(c["heading_sigma_rad"])
            if ps > 0.0:
                x, y = o.p_robot[0] + rng.normal(0.0, ps), o.p_robot[1] + rng.normal(0.0, ps)
                kw.update(p_robot=(float(x), float(y)), range_m=float(math.hypot(x, y)), bearing=float(math.atan2(y, x)))
            if hs > 0.0:
                kw["normal_heading"] = float(o.normal_heading + rng.normal(0.0, hs))
            out.append(dataclasses.replace(o, **kw) if kw else o)
        return out
