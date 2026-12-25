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
import statistics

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


# ==================================================================================================== the realistic Webots mode
# Config block `sim_real:` (robot.yaml, OFF by default), used by tools/zone_eval.py case options `real` / `real-<switch>`. Where SensorErrors makes a sensor
# FAIL, this makes every sensor as imperfect as a healthy one on a real rover. The models run in the simulator host only (the Webots controller, through
# adapters/fault_wrap.maybe_wrap); the rover's own code never gets this block switched on and must not read it.
REAL_SWITCHES = ("walls", "tags", "slow", "imu", "depth", "mount", "slip", "grip", "time", "start", "arm")        # zone_eval sets up all but imu, depth, slip, time
_REAL_STREAMS = ("mount", "start", "imu", "depth", "patches", "slip", "time")


def real_rng(seed, stream):
    """The random stream of one part of the realistic mode: switching one part on never moves another's numbers."""
    return np.random.default_rng([int(seed) & 0xFFFFFFFF, 4409, _REAL_STREAMS.index(stream)])


def _signed(rng, lo_hi):
    """Size uniform between lo and hi, random sign."""
    return float(rng.uniform(float(lo_hi[0]), float(lo_hi[1])) * (1.0 if rng.random() < 0.5 else -1.0))


def real_mount(c, seed):
    """How far the cameras really sit from where the config says: {front|rear: dict(pitch, roll, yaw in rad, z in m)}, true minus configured."""
    r, m = real_rng(seed, "mount"), c["mount"]
    return {k: dict(pitch=math.radians(_signed(r, m["pitch_deg"])), roll=math.radians(_signed(r, m["roll_deg"])), yaw=math.radians(_signed(r, m["yaw_deg"])),
                    z=_signed(r, m["z_m"])) for k in ("front", "rear")}


def real_start(c, seed):
    """(dx, dy, dyaw): how wrong the start pose is that the team types in."""
    r, s = real_rng(seed, "start"), c["start"]
    d, a = float(r.uniform(*s["dist_m"])), float(r.uniform(-math.pi, math.pi))
    return d * math.cos(a), d * math.sin(a), math.radians(_signed(r, s["yaw_deg"]))


class _OU:
    """Noise with a memory: standard deviation `sigma`, correlation time `tau` (s)."""

    def __init__(self, rng, sigma, tau, n):
        self.rng, self.sigma, self.tau, self.n = rng, float(sigma), max(float(tau), 1e-3), n
        self.x = self.sigma * rng.normal(size=n)

    def step(self, dt):
        a = math.exp(-max(dt, 0.0) / self.tau)
        self.x = a * self.x + self.sigma * math.sqrt(1.0 - a * a) * self.rng.normal(size=self.n)
        return self.x


_NORMAL = statistics.NormalDist()


def _delay(rng, med_p95):
    """A delay (s) with this median and 95 % value (log-normal), at most 1 s."""
    m, p = float(med_p95[0]), float(med_p95[1])
    return min(m * math.exp(math.log(max(p / m, 1.0 + 1e-9)) / 1.645 * rng.normal()), 1.0)


def _qmul(a, b):
    w, x, y, z = a
    p, q, r, s = b
    return (w * p - x * q - y * r - z * s, w * q + x * p + y * s - z * r, w * r - x * s + y * p + z * q, w * s + x * r - y * q + z * p)


class RealWorld:
    """Healthy but imperfect sensors and wheels, seeded. on = the switches of this run; frame(f) alters a frame, command(cmd) the wheel command."""

    def __init__(self, cfg):
        c = self.c = cfg["sim_real"]
        self.on = {s for s in c.get("switches") or [] if s in REAL_SWITCHES}
        self.track = float(cfg["robot"]["track_width_m"])
        cam = cfg["camera"]
        self.cam = (float(cam["x_m"]), float(cam["y_m"]), float(cam["z_m"]), math.radians(float(cam["pitch_deg"])))
        seed = int(c.get("seed", 0))
        self.rng = {k: real_rng(seed, k) for k in ("imu", "depth", "slip", "time")}
        i, r = c["imu"], self.rng["imu"]
        self.tilt_bias = np.radians([_signed(r, i["roll_bias_deg"]), _signed(r, i["pitch_bias_deg"])])         # constant for the run
        self.yaw_rate = math.radians(_signed(r, i["yaw_drift_deg_per_min"])) / 60.0
        self.wander = _OU(r, 1.0, i["move_err_tau_s"], 2)
        self.moving, self.level = False, 0.0          # commanded to move | 0 standing .. 1 driving (smoothed over 1 s)
        d = c["depth"]
        self.scale = 1.0 + float(self.rng["depth"].uniform(-1.0, 1.0)) * float(d["scale_err"])
        self.z_thr = [_NORMAL.inv_cdf(min(max(float(q), 1e-6), 0.5)) for q in d["miss_frac"]]
        self.pattern = None                           # the error that stays in every picture (made with the first one)
        p, n = real_rng(seed, "patches"), int(d["patches"])
        self.patches = np.column_stack([p.uniform(0.0, 1.0, n), p.uniform(0.0, 1.0, n), p.uniform(*d["patch_r_m"], n)]) if n else np.zeros((0, 3))
        a = (cfg.get("sim") or {}).get("arena") or {}
        self.arena = (float(a.get("w", 9.0)), float(a.get("h", 5.0)))
        w = c["slip"]
        self.slip_ou = _OU(self.rng["slip"], w["sigma"], w["tau_s"], 2)
        self.slip = np.zeros(2)                       # share of the wheel turn that does not move the rover, left and right, during the current interval
        self.pitch_up = 0.0                           # true pitch (rad, nose up +), before any sensor error
        self.enc = None                               # (previous raw, delivered)
        k, r = c["time"], self.rng["time"]
        self.stamp = {"image": float(r.uniform(*k["stamp_colour_s"])), "depth": float(r.uniform(*k["stamp_depth_s"]))}
        self.imu_lag = (-1e9, 0.0)                    # (drawn at, seconds)
        self.hist = {"imu": [], "enc": []}
        self.wait = {"image": [], "depth": []}
        self.t = None

    def constants(self):
        """The hidden numbers of this run, for the run record (never for the rover)."""
        return dict(switches=sorted(self.on), tilt_bias_deg=[round(v, 2) for v in np.degrees(self.tilt_bias)], yaw_drift_deg_per_min=round(math.degrees(self.yaw_rate) * 60, 2),
                    depth_scale=round(self.scale, 4), stamp_err_s={k: round(v, 3) for k, v in self.stamp.items()})

    # ------------------------------------------------------------------ one frame
    def frame(self, f):
        dt = 0.0 if self.t is None else max(f.t - self.t, 0.0)
        self.t = f.t
        if f.imu is not None:
            w, x, y, z = f.imu.q
            self.pitch_up = math.asin(max(-1.0, min(1.0, 2.0 * (x * z - w * y))))          # z part of the robot's forward axis
        if "slip" in self.on:
            self._encoders(f)
            self.slip_ou.step(dt)
        if "imu" in self.on:
            self._imu(f, dt)
        if "depth" in self.on and f.depth is not None and f.depth_new:
            f.depth = dataclasses.replace(f.depth, depth=self.depth(f.depth, f.truth))
        if "time" in self.on:
            self._times(f)
        return f

    # ------------------------------------------------------------------ IMU: a BNO055 in IMUPLUS mode
    def _imu(self, f, dt):
        if f.imu is None:
            return
        i, r = self.c["imu"], self.rng["imu"]
        self.level += (float(self.moving) - self.level) * min(dt / 1.0, 1.0)
        wander = self.wander.step(dt) * np.radians(np.array(i["move_err_deg"], float)) * self.level
        still = r.normal(size=3) * math.radians(float(i["still_err_deg"]))
        ex, ey = 0.5 * (self.tilt_bias + wander + still[:2])
        yaw = self.yaw_rate * f.t + still[2]
        q = _qmul(SensorErrors._rot_q(f.imu.q, yaw), (1.0, ex, ey, 0.0))
        n = math.sqrt(sum(v * v for v in q))
        gn, an = r.normal(size=3) * float(i["gyro_noise_rad_s"]), r.normal(size=3) * float(i["acc_noise"])
        f.imu = dataclasses.replace(f.imu, q=tuple(v / n for v in q), gyro=None if f.imu.gyro is None else tuple(float(v) for v in np.add(f.imu.gyro, gn + np.array([0.0, 0.0, self.yaw_rate]))),
                                    acc=None if f.imu.acc is None else tuple(float(v) for v in np.add(f.imu.acc, an)))
        if f.imu_yaw is not None:
            y = f.imu_yaw + yaw
            f.imu_yaw = math.atan2(math.sin(y), math.cos(y))

    # ------------------------------------------------------------------ depth: a D435
    def depth(self, d, truth=None):
        """The picture a D435 would give: noise ~ range squared, an error that stays in every picture, holes that grow with the range, at edges, at grazing angles, at the minimum range,
        at random places and always at the same dark / shiny patches of the ground."""
        c, r = self.c["depth"], self.rng["depth"]
        z = np.array(d.depth, np.float32, copy=True)
        h, w = z.shape
        ok = z > 0.0
        u, v = np.meshgrid((np.arange(w, dtype=np.float32) - d.cx) / d.fx, (np.arange(h, dtype=np.float32) - d.cy) / d.fy)
        hole = ok & (z < float(c["min_range_m"]))
        filled = np.where(ok, z, 30.0).astype(np.float32)
        # an edge: 1 / range is a straight line over any flat surface, however inclined, and bends only where one thing ends and another begins
        inv = 1.0 / np.maximum(filled, 0.05)
        bend = np.maximum(np.abs(cv2.filter2D(inv, -1, np.array([[1.0, -2.0, 1.0]]))), np.abs(cv2.filter2D(inv, -1, np.array([[1.0], [-2.0], [1.0]]))))
        # surface direction from the picture itself: the angle between the ray and the surface normal (0 = straight on)
        gx, gy = cv2.Sobel(filled, cv2.CV_32F, 1, 0, scale=0.125) * d.fx, cv2.Sobel(filled, cv2.CV_32F, 0, 1, scale=0.125) * d.fy
        zz = np.maximum(filled, 0.05)
        nx, ny, nz = -gx / zz, -gy / zz, 1.0 + (gx * u + gy * v) / zz
        cosi = np.abs(nx * u + ny * v + nz) / np.maximum(np.sqrt((nx * nx + ny * ny + nz * nz) * (1.0 + u * u + v * v)), 1e-6)
        graze = cosi < math.cos(math.radians(float(c["graze_deg"])))
        edge = bend * zz > float(c["edge_rel"])
        k = 2 * int(c["edge_px"]) + 1
        edge = cv2.dilate(edge.astype(np.uint8), np.ones((k, k), np.uint8)) > 0
        blob = self._field((h, w), float(c["blob_px"]))
        hole |= (edge | graze) & (blob > 0.0)                         # at edges and grazing angles half of the pixels are missing, in clumps
        hole |= blob < np.interp(z, c["miss_z"], self.z_thr)
        k = int(round(float(c["blind_left"]) * w))
        hole[:, :k] |= r.random((h, k)) < float(c["blind_left_frac"])
        if self.pattern is None or self.pattern.shape != (h, w):
            self.pattern = self._field((h, w), float(c["fixed_corr_px"]))
        if truth is not None and len(self.patches):
            cx, cy, _cz, p = self.cam
            fwd, left = z * (math.cos(p) - v * math.sin(p)) + cx, -u * z + cy
            C, S = math.cos(truth[2]), math.sin(truth[2])
            X, Y = truth[0] + C * fwd - S * left, truth[1] + S * fwd + C * left
            low = z * (math.sin(p) + v * math.cos(p)) > 0.0           # below the lens: ground, not a wall far away
            for px, py, pr in self.patches:
                hole |= low & ((X - px * self.arena[0]) ** 2 + (Y - py * self.arena[1]) ** 2 < pr * pr)
        out = self.scale * z + z * z * (float(c["flicker_z2"]) * r.normal(size=(h, w)).astype(np.float32) + np.interp(z, c["fixed_z"], c["fixed_k"]) * self.pattern)
        out[~ok | hole] = 0.0
        return np.maximum(out, 0.0).astype(np.float32)

    def _field(self, shape, corr_px):
        """Normal noise (standard deviation 1) that is alike over about corr_px pixels."""
        n = self.rng["depth"].normal(size=shape).astype(np.float32)
        if corr_px <= 0.3:
            return n
        n = cv2.GaussianBlur(n, (0, 0), corr_px)
        return n / max(float(n.std()), 1e-9)

    # ------------------------------------------------------------------ wheels
    def command(self, cmd):
        """The wheel turns as commanded, the rover moves less: Webots gets the smaller speed, _encoders() gives back what the wheel turned."""
        moving = self.moving = abs(cmd.v) > 1e-6 or abs(cmd.w) > 1e-6
        if "slip" not in self.on:
            return cmd
        c = self.c["slip"]
        up = max(math.degrees(self.pitch_up) * (1.0 if cmd.v >= 0.0 else -1.0), 0.0)
        s = float(c["base"]) + float(c["turn"]) * min(abs(cmd.w) / float(c["turn_full_rad_s"]), 1.0) + float(c["uphill_per_deg"]) * up
        self.slip = np.clip(s + self.slip_ou.x, 0.0, float(c["max"])) if moving else np.zeros(2)
        k, h = 1.0 - self.slip, 0.5 * self.track
        vl, vr = (cmd.v - cmd.w * h) * k[0], (cmd.v + cmd.w * h) * k[1]
        return dataclasses.replace(cmd, v=float(0.5 * (vl + vr)), w=float((vr - vl) / self.track))

    def _encoders(self, f):
        if f.wheels is None:
            return
        raw = np.array(f.wheels, float)
        if self.enc is None:
            self.enc = (raw, raw.copy())
        prev, out = self.enc
        out = out + (raw - prev) / (1.0 - self.slip[[0, 1, 0, 1]])
        self.enc = (raw, out)
        f.wheels = tuple(float(v) for v in out)
        f.wheel_pos = (float(out[0] + out[2]) / 2.0, float(out[1] + out[3]) / 2.0)

    # ------------------------------------------------------------------ time
    def _late(self, key, t, val, lag, mix):
        """val as it was `lag` seconds ago (mix(a, b, k) interpolates), from the history of this stream."""
        h = self.hist[key]
        h.append((t, val))
        while len(h) > 2 and h[1][0] <= t - 1.0:
            h.pop(0)
        want = t - lag
        if want <= h[0][0]:
            return h[0][1]
        for (ta, a), (tb, b) in zip(h[:-1], h[1:]):
            if ta <= want <= tb:
                return mix(a, b, 0.0 if tb <= ta else (want - ta) / (tb - ta))
        return h[-1][1]

    def _times(self, f):
        """Every stream over its own USB: IMU and encoder values are older than their stamp (stamped on arrival); pictures come late and their stamp, which the
        rover corrects for the latency, is off by a constant and some jitter, not the same for colour and depth."""
        c, r, t = self.c["time"], self.rng["time"], f.t
        if t - self.imu_lag[0] >= float(c["imu_every_s"]):
            self.imu_lag = (t, _delay(r, c["imu_s"]))
        if f.imu is not None:
            def mix(a, b, k):
                q = [(1 - k) * p + k * s for p, s in zip(a.q, b.q if sum(x * y for x, y in zip(a.q, b.q)) >= 0 else [-v for v in b.q])]
                n = math.sqrt(sum(v * v for v in q))
                g = None if a.gyro is None or b.gyro is None else tuple((1 - k) * p + k * s for p, s in zip(a.gyro, b.gyro))
                ac = None if a.acc is None or b.acc is None else tuple((1 - k) * p + k * s for p, s in zip(a.acc, b.acc))
                return dataclasses.replace(b, q=tuple(v / n for v in q), gyro=g, acc=ac)
            y0 = _yaw(f.imu.q)
            f.imu = dataclasses.replace(self._late("imu", t, f.imu, self.imu_lag[1], mix), t=f.imu.t)
            if f.imu_yaw is not None:
                y = f.imu_yaw + _yaw(f.imu.q) - y0
                f.imu_yaw = math.atan2(math.sin(y), math.cos(y))
        if f.wheels is not None:
            f.wheels = self._late("enc", t, tuple(f.wheels), _delay(r, c["encoder_s"]), lambda a, b, k: tuple((1 - k) * p + k * q for p, q in zip(a, b)))
            f.wheel_pos = ((f.wheels[0] + f.wheels[2]) / 2.0, (f.wheels[1] + f.wheels[3]) / 2.0)
        for key, new in (("image", f.image is not None and f.image_new), ("depth", f.depth is not None and f.depth_new)):
            q = self.wait[key]
            if new:
                val = np.array(f.image, copy=True) if key == "image" else f.depth                     # (Webots reuses its picture buffer)
                due_t = t + _delay(r, c["colour_s" if key == "image" else "depth_s"])
                q.append((max(due_t, q[-1][0] if q else 0.0), t + self.stamp[key], val))                # (pictures do not overtake each other)
            due = [e for e in q if e[0] <= t + 1e-9]
            self.wait[key] = [e for e in q if e[0] > t + 1e-9]
            if key == "image":
                f.image, f.image_new, f.image_t = (due[-1][2], True, min(due[-1][1], t)) if due else (None, False, None)
            else:
                f.depth, f.depth_new = (dataclasses.replace(due[-1][2], t=min(due[-1][1], t)), True) if due else (None, False)


def _yaw(q):
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
