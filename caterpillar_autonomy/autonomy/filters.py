"""Pose filter bank: EKF, UKF and a particle filter behind ONE API, run side by side, fused or chained, calibrated with the markers.

PosePF       particle filter for the planar pose [x, y, yaw] with the same public API as PoseEKF / PoseUKF (the rest of the code does not care):
             the SAME motion model (distance / heading noise from ekf.q_*), the SAME measurement sigmas (tag, IMU yaw, scan match, landmark);
             regularised resampling (kernel roughening, Silverman bandwidth) when N_eff < pf_resample_frac * N; a multi-hypothesis tag gate
             (a fix is accepted when ANY particle supports it) plus injection of a particle cluster around a rejected close-range fix, so a wrong
             start pose / kidnapped rover is recovered by two consistent tag fixes instead of the Kalman filters' three.
FilterBank   what the core holds as `core.ekf`. Every update goes to every member; reads (x, P, pos_std, ...) come from the OUTPUT estimate:
               single  only `ekf.kind` runs
               shadow  `ekf.kind` drives, the members of `ekf.bank` run on the same inputs for comparison only
               fuse    covariance-intersection fusion of all members (weights 1 / trace P: safe because the members share their inputs)
               chain   `ekf.chain` is an ordered list: the first healthy member drives; a member is LOST when its tag gate rejected the last
                       `chain_lost_rejects` close-range fixes in a row or its position std exceeds `chain_lost_std_m`; the next healthy one takes
                       over and the lost ones are re-seeded from it (a particle filter at the end is the recovery layer)
             configure() changes all of this live and keeps the current estimate.
FilterCalibrator   every tag fix is compared with each member's pose BEFORE the update: position / yaw error and NIS (3 dof: expected 3). From a
             window of them: RMS error, mean NIS, a verdict (too confident / ok / too cautious) and a suggested `ekf.noise_scale.<name>` (a
             per-filter multiplier of the process noise) that brings the mean NIS to 3. The self-test step `filter_cal` measures the tag fixes'
             own scatter (tag sigma).
"""
import collections
import math

import numpy as np

from .ekf import PoseEKF
from .mathutil import wrap
from .ukf import PoseUKF

N_STATE = 3
KINDS = ("ekf", "ukf", "pf")


def _wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


class PosePF(PoseEKF):
    kind = "pf"

    def __init__(self, cfg, seed=None):
        super().__init__(cfg)
        c = cfg["ekf"]
        self.N = max(int(c.get("pf_particles", 300)), 30)
        self.frac = float(c.get("pf_resample_frac", 0.5))
        self.rough = float(c.get("pf_roughen", 0.43 * (300.0 / self.N) ** (1.0 / 7.0)))     # Silverman: 0.969 * N^(-1/7)
        self.inject = float(c.get("pf_inject_frac", 0.25))
        self.rng = np.random.default_rng(seed)
        self.S = np.zeros((self.N, 3))
        self.w = np.full(self.N, 1.0 / self.N)
        self.inj = np.zeros(self.N, bool)             # particles injected around a rejected fix (a recovery hypothesis)
        self.last_nis = 0.0
        self.n_eff = float(self.N)

    # ------------------------------------------------------------ particles <-> moments
    def _spawn(self, x, P):
        L = self._chol(P)
        self.S = np.asarray(x, float) + self.rng.standard_normal((self.N, 3)) @ L.T
        self.S[:, 2] = _wrap(self.S[:, 2])
        self.w[:] = 1.0 / self.N
        self.inj[:] = False
        self._moments()

    @staticmethod
    def _chol(P):
        P = 0.5 * (np.asarray(P, float) + np.asarray(P, float).T)
        for j in (0.0, 1e-9, 1e-7, 1e-5, 1e-3):
            try:
                return np.linalg.cholesky(P + np.eye(3) * j)
            except np.linalg.LinAlgError:
                continue
        return np.eye(3) * 1e-2

    def _moments(self):
        w = self.w
        m = w @ self.S
        m[2] = math.atan2(float(w @ np.sin(self.S[:, 2])), float(w @ np.cos(self.S[:, 2])))
        D = self.S - m
        D[:, 2] = _wrap(D[:, 2])
        P = (D.T * w) @ D
        self.x, self.P = m, P + np.eye(3) * 1e-8
        self.n_eff = float(1.0 / max(float(w @ w), 1e-300))

    def _resample(self, force=False):
        """Systematic resampling + regularisation (kernel roughening with the weighted covariance) when N_eff is low."""
        if not force and 1.0 / max(float(self.w @ self.w), 1e-300) >= self.frac * self.N:
            return
        u = (self.rng.random() + np.arange(self.N)) / self.N
        idx = np.minimum(np.searchsorted(np.cumsum(self.w), u), self.N - 1)
        self._moments()
        L = self._chol(self.P)
        self.S = self.S[idx] + self.rough * (self.rng.standard_normal((self.N, 3)) @ L.T)
        self.S[:, 2] = _wrap(self.S[:, 2])
        self.inj = self.inj[idx]
        self.w[:] = 1.0 / self.N

    def _reweight(self, loglik):
        loglik = loglik - loglik.max()
        w = self.w * np.exp(loglik)
        s = w.sum()
        self.w = w / s if s > 0 else np.full(self.N, 1.0 / self.N)
        self._resample()
        self._moments()
        if self.inj.any() and self.w[self.inj].sum() > 0.5:           # the recovery cluster took over: that is a re-initialisation
            self.reinits += 1
            self.inj[:] = False

    # ------------------------------------------------------------ API
    def init_pose(self, x, y, yaw, sigma_m, sigma_yaw, t=0.0):
        super().init_pose(x, y, yaw, sigma_m, sigma_yaw, t)
        self._spawn(self.x, self.P)

    def seed(self, x, P):
        """Take over the estimate of another filter."""
        self.x, self.P, self.initialised = np.array(x, float), np.array(P, float), True
        self._spawn(self.x, self.P)

    def predict(self, ds, dth, noise_scale=1.0, dt=None, dl=0.0):
        if not self.initialised:
            return
        c = self.c
        k = math.sqrt(dt / 0.05) if dt else 1.0
        sd = (c["q_ds_rel"] * abs(ds) + c["q_ds_floor"] * k) * noise_scale
        st = (c["q_th_rel"] * abs(dth) + c["q_th_floor"] * k) * noise_scale
        n = self.N
        e = self.rng.standard_normal((n, 3))
        th = self.S[:, 2] + dth / 2.0
        nf, nl = e[:, 0] * sd, e[:, 1] * 0.5 * sd                      # noise in the (forward, lateral) body axes, like the Kalman filters' Q
        cs, sn = np.cos(self.S[:, 2]), np.sin(self.S[:, 2])
        nl = nl + e[:, 1] * 0.3 * dl
        self.S[:, 0] += ds * np.cos(th) - dl * np.sin(th) + nf * cs - nl * sn
        self.S[:, 1] += ds * np.sin(th) + dl * np.cos(th) + nf * sn + nl * cs
        self.S[:, 2] = _wrap(self.S[:, 2] + dth + e[:, 2] * st)
        self._moments()

    def _update(self, z, R, H, angle_rows):
        """Linear measurement z = H x (+ wrapped angle rows): Gaussian likelihood of every particle."""
        H = np.asarray(H, float)
        z = np.asarray(z, float)
        R = np.asarray(R, float)
        Z = self.S @ H.T
        D = z - Z
        for i in angle_rows:
            D[:, i] = _wrap(D[:, i])
        Rinv = np.linalg.inv(R)
        m2 = np.einsum("ni,ij,nj->n", D, Rinv, D)
        yb = z - self.x @ H.T
        for i in angle_rows:
            yb[i] = wrap(yb[i])
        S = H @ self.P @ H.T + R
        try:
            self.last_nis = float(yb @ np.linalg.solve(S, yb))
        except np.linalg.LinAlgError:
            pass
        self._reweight(-0.5 * m2)

    def _tag_gate_update(self, z, R):                     # ekf.tag_guard: accepted when ANY particle supports the fix
        d = self.S - z
        d[:, 2] = _wrap(d[:, 2])
        m2 = np.einsum("ni,ij,nj->n", d, np.linalg.inv(R), d)
        if float(m2.min()) > self.c["gate_chi2"]:
            return False
        self._reweight(-0.5 * m2)
        return True

    def _reset_to(self, x, P):
        self.x, self.P = np.array(x, float), np.array(P, float)
        self._spawn(self.x, self.P)

    def _shift(self, d):
        self.S[:, :2] += d + self.rng.standard_normal((self.N, 2)) * float(np.hypot(*d))
        self._moments()

    def _widen(self, m):
        more = math.sqrt(max(min(0.005, 0.5 * m * m - max(self.P[0, 0], self.P[1, 1])), 0.0))
        self.S[:, :2] += self.rng.standard_normal((self.N, 2)) * more
        self._moments()

    def update_tag(self, fix, rng, t=0.0, extra=0.0, scale=1.0, n_tags=1, yaw_sigma=None):
        if self.guard.on and self.initialised:
            return self._guarded_tag(np.array(fix, float), rng, t, extra, scale, n_tags, yaw_sigma)
        sp, sy = self.tag_sigmas(rng)
        sp = math.hypot(sp, extra)
        sy = math.hypot(sy, extra * 0.3)
        z = np.array(fix, float)
        if not self.initialised:
            self.x, self.P, self.initialised = z.copy(), np.diag([sp * sp, sp * sp, sy * sy]), True
            self._spawn(self.x, self.P)
            self.last_tag_t = t
            self.accepted += 1
            return True
        d = self.S - z
        d[:, 2] = _wrap(d[:, 2])
        m2 = (d[:, 0] ** 2 + d[:, 1] ** 2) / (sp * sp) + d[:, 2] ** 2 / (sy * sy)
        yb = z - self.x
        yb[2] = wrap(yb[2])
        try:
            self.last_nis = float(yb @ np.linalg.solve(self.P + np.diag([sp * sp, sp * sp, sy * sy]), yb))
        except np.linalg.LinAlgError:
            pass
        if float(m2.min()) > self.c["gate_chi2"]:                     # no hypothesis supports this fix
            self.rejected += 1
            if rng <= self.c.get("reinit_max_range_m", 3.0) and self.inject > 0:
                self._inject(z, sp, sy)
            return False
        self._reweight(-0.5 * m2)
        self.accepted += 1
        self.last_tag_t = t
        return True

    def _inject(self, z, sp, sy):
        """Replace the lowest-weight particles by a cluster around the rejected fix: if the next fixes agree with it, it wins."""
        n = max(int(self.inject * self.N), 3)
        idx = np.argsort(self.w)[:n]
        self.S[idx] = z + self.rng.standard_normal((n, 3)) * np.array([sp, sp, sy])
        self.S[idx, 2] = _wrap(self.S[idx, 2])
        self.inj[:] = False
        self.inj[idx] = True
        self.w[idx] = max(float(self.w.max()), 1.0 / self.N)
        self.w /= self.w.sum()

    def update_landmark(self, lm, meas, sigma, gate=9.21):
        c, s = np.cos(self.S[:, 2]), np.sin(self.S[:, 2])
        dx, dy = lm[0] - self.S[:, 0], lm[1] - self.S[:, 1]
        h = np.stack([c * dx + s * dy, -s * dx + c * dy], 1)
        meas = np.asarray(meas, float)
        hm = self.w @ h
        Dh = h - hm
        Sc = (Dh.T * self.w) @ Dh + np.eye(2) * sigma ** 2
        y = meas - hm
        if float(y @ np.linalg.solve(Sc, y)) > gate:
            return False
        m2 = np.sum((meas - h) ** 2, axis=1) / sigma ** 2
        self._reweight(-0.5 * m2)
        return True

    def apply_correction(self, T, extra_sigma=0.03):
        c, s = math.cos(T[2]), math.sin(T[2])
        x = self.S[:, 0].copy()
        self.S[:, 0] = T[0] + c * x - s * self.S[:, 1]
        self.S[:, 1] = T[1] + s * x + c * self.S[:, 1]
        self.S[:, 2] = _wrap(self.S[:, 2] + T[2])
        self.S += self.rng.standard_normal((self.N, 3)) * np.array([extra_sigma, extra_sigma, extra_sigma * 0.5])
        self._moments()

    def inflate(self, pos=0.5, yaw=0.3):
        self.S += self.rng.standard_normal((self.N, 3)) * np.array([pos, pos, yaw])
        self.S[:, 2] = _wrap(self.S[:, 2])
        self._moments()


def make_member(name, cfg):
    name = str(name).lower()
    if name == "pf":
        return PosePF(cfg)
    if name == "ekf":
        return PoseEKF(cfg)
    return PoseUKF(cfg)


class FilterCalibrator:
    """Windowed statistics of every member against the tag fixes (the reference): see the module doc."""

    def __init__(self, window=60):
        self.window = int(window)
        self.d = {}

    def reset(self):
        self.d = {}

    def record(self, name, err_pos, err_yaw, nis, rng, used):
        q = self.d.setdefault(name, collections.deque(maxlen=self.window))
        q.append((float(err_pos), float(err_yaw), float(nis), float(rng), bool(used)))

    def stats(self, current_scale=None):
        out = {}
        for name, q in self.d.items():
            n = len(q)
            if n == 0:
                continue
            ep = np.array([r[0] for r in q])
            ey = np.array([r[1] for r in q])
            nis = np.array([r[2] for r in q])
            used = np.array([r[4] for r in q])
            mn = float(np.mean(nis))
            verdict = "collecting" if n < 8 else ("too confident" if mn > 4.5 else "too cautious" if mn < 1.5 else "consistent")
            cur = (current_scale or {}).get(name, 1.0)
            sug = cur if n < 8 else float(np.clip(cur * np.clip(math.sqrt(max(mn, 0.05) / 3.0), 0.5, 2.0), 0.1, 10.0))
            out[name] = dict(n=n, rms_pos_m=round(float(np.sqrt(np.mean(ep ** 2))), 3), rms_yaw_deg=round(math.degrees(float(np.sqrt(np.mean(ey ** 2)))), 2),
                             nis_mean=round(mn, 2), accepted_frac=round(float(used.mean()), 2), verdict=verdict, scale=round(cur, 3), suggested_scale=round(sug, 3))
        return out


class FilterBank:
    """The core's `ekf`: PoseEKF's API over several filters (see the module doc)."""
    kind = "bank"

    def __init__(self, cfg, log=None):
        self.cfg = cfg
        self.c = cfg["ekf"]
        self.log = log or (lambda *a, **k: None)
        self.members = {}
        self.mode, self.primary, self.chain, self.bank = "single", "ukf", [], []
        self.cal = FilterCalibrator(int(self.c.get("calibration_window", 60)))
        self.fix_log = collections.deque(maxlen=400)         # (t, x, y, yaw, range): every tag fix handed to update_tag (the self-test measures their scatter)
        self.rej_run = {}
        self.head = None
        self.handovers = 0
        self._fused = None
        self.configure()

    # ------------------------------------------------------------ configuration
    def _want(self):
        c = self.c
        mode = str(c.get("mode", "single")).lower()
        mode = mode if mode in ("single", "shadow", "fuse", "chain") else "single"
        from .ukf import filter_kind
        kind = filter_kind(self.cfg)
        kind = kind if kind in KINDS else "ukf"
        bank = [k for k in (c.get("bank") or []) if k in KINDS]
        chain = [k for k in (c.get("chain") or []) if k in KINDS] or ["ukf", "pf"]
        names = {"single": [kind], "shadow": [kind] + [b for b in bank if b != kind], "fuse": list(dict.fromkeys(bank or ["ukf", "ekf", "pf"])),
                 "chain": list(dict.fromkeys(chain))}[mode]
        return mode, kind, names, chain

    def configure(self):
        """(Re)build the members from cfg["ekf"] (mode, kind, bank, chain), live: members that stay keep their state, new ones are seeded from the current estimate."""
        mode, kind, names, chain = self._want()
        est = (self.x.copy(), self.P.copy(), self.last_tag_t) if (self.members and self.initialised) else None
        old = self.members
        self.members = {}
        for n in names:
            f = old.get(n)
            if n == "pf" and f is not None and f.N != max(int(self.c.get("pf_particles", 300)), 30):
                f = None                                     # the particle count changed: a new filter, seeded below
            f = f or make_member(n, self.cfg)
            if f is not old.get(n) and est is not None:
                self._seed(f, est[0], est[1], est[2])
            self.members[n] = f
        self.mode, self.primary, self.chain, self.bank = mode, (kind if kind in self.members else names[0]), chain, names
        self.head = self.primary if mode != "chain" else names[0]
        self.rej_run = {n: 0 for n in self.members}
        self.scale = {n: float((self.c.get("noise_scale") or {}).get(n, 1.0)) for n in self.members}
        self.cal.window = int(self.c.get("calibration_window", 60))
        self._fused = None
        self.log(f"pose filter: mode {mode}, members {', '.join(self.members)}, output {self.head if mode != 'fuse' else 'fusion'}", "INFO", "ekf")

    @staticmethod
    def _seed(f, x, P, t):
        if hasattr(f, "seed"):
            f.seed(x, P)
        else:
            f.x, f.P, f.initialised = np.array(x, float), np.array(P, float), True
        f.last_tag_t = t

    def adopt(self, f):
        """Start every member from the estimate of another filter (the core swapped a plain filter for the bank live)."""
        if f.initialised:
            for m in self.members.values():
                self._seed(m, f.x, f.P, f.last_tag_t)
            self._refresh()

    # ------------------------------------------------------------ the output estimate
    @property
    def out(self):
        return self.members[self.head] if self.head in self.members else next(iter(self.members.values()))

    def _fuse(self):
        """Covariance intersection with weights proportional to 1 / trace(P_pos): no direction gets more certain than the most
        certain direction of any member. The place may lie a little outside the members' box (x and y are correlated)."""
        ms = [m for m in self.members.values() if m.initialised]
        if not ms:
            return None
        w = np.array([1.0 / max(float(np.trace(m.P[:2, :2])), 1e-9) for m in ms])
        w /= w.sum()
        ref = ms[0].x[2]
        Ii, v = np.zeros((3, 3)), np.zeros(3)
        for wi, m in zip(w, ms):
            Pi = np.linalg.inv(m.P)
            xi = np.array([m.x[0], m.x[1], ref + wrap(m.x[2] - ref)])      # yaw relative to the first member: no jump at +-pi
            Ii += wi * Pi
            v += wi * Pi @ xi
        P = np.linalg.inv(Ii)
        x = P @ v
        x[2] = wrap(x[2])
        return x, P

    def _refresh(self):
        self._fused = self._fuse() if self.mode == "fuse" else None

    @property
    def x(self):
        if self.mode == "fuse" and self._fused is not None:
            return self._fused[0]
        return self.out.x

    @property
    def P(self):
        if self.mode == "fuse" and self._fused is not None:
            return self._fused[1]
        return self.out.P

    @property
    def initialised(self):
        return any(m.initialised for m in self.members.values())

    @property
    def pos_std(self):
        P = self.P
        return math.sqrt(max(P[0, 0], 0) + max(P[1, 1], 0)) if self.initialised else float("inf")

    @property
    def trusted(self):
        return self.initialised and self.pos_std < self.c["trusted_pos_std_m"]

    accepted = property(lambda self: self.out.accepted)
    rejected = property(lambda self: self.out.rejected)
    reinits = property(lambda self: self.out.reinits)
    last_tag_t = property(lambda self: self.out.last_tag_t)
    last_nis = property(lambda self: getattr(self.out, "last_nis", 0.0))

    def tag_sigmas(self, rng):
        return self.out.tag_sigmas(rng)

    # ------------------------------------------------------------ fan-out
    def init_pose(self, x, y, yaw, sigma_m, sigma_yaw, t=0.0):
        for f in self.members.values():
            f.init_pose(x, y, yaw, sigma_m, sigma_yaw, t)
        self._refresh()

    def predict(self, ds, dth, noise_scale=1.0, dt=None, dl=0.0):
        for n, f in self.members.items():
            f.predict(ds, dth, noise_scale * self.scale.get(n, 1.0), dt, dl)
        self._refresh()

    def update_yaw(self, yaw, sigma=None):
        for f in self.members.values():
            f.update_yaw(yaw, sigma)
        self._refresh()

    def update_pose(self, z, sig, gate=True):
        res = {n: f.update_pose(z, sig, gate) for n, f in self.members.items()}
        self._refresh()
        return res[self.head if self.head in res else next(iter(res))]

    def update_landmark(self, lm, meas, sigma, gate=9.21):
        res = {n: f.update_landmark(lm, meas, sigma, gate) for n, f in self.members.items()}
        self._refresh()
        return res[self.head if self.head in res else next(iter(res))]

    def apply_correction(self, T, extra_sigma=0.03):
        for f in self.members.values():
            f.apply_correction(T, extra_sigma)
        self._refresh()

    def inflate(self, pos=0.5, yaw=0.3):
        for f in self.members.values():
            f.inflate(pos, yaw)
        self._refresh()

    def update_tag(self, fix, rng, t=0.0, extra=0.0, scale=1.0, n_tags=1, yaw_sigma=None):
        z = np.array(fix, float)
        self.fix_log.append((t, float(z[0]), float(z[1]), float(z[2]), float(rng)))
        res = {}
        for n, f in self.members.items():
            pre = (f.x.copy(), f.P.copy()) if f.initialised else None
            rej0 = f.rejected
            res[n] = f.update_tag(fix, rng, t, extra, scale, n_tags, yaw_sigma)
            if pre is not None:
                sp, sy = f.tag_sigmas(rng)
                sp, sy = math.hypot(sp, extra), math.hypot(sy, extra * 0.3)
                y = z - pre[0]
                y[2] = wrap(y[2])
                try:
                    nis = float(y @ np.linalg.solve(pre[1] + np.diag([sp * sp, sp * sp, sy * sy]), y))
                except np.linalg.LinAlgError:
                    nis = float("nan")
                if nis == nis and rng <= float(self.c.get("calibration_max_range_m", 3.5)):
                    self.cal.record(n, math.hypot(y[0], y[1]), abs(y[2]), nis, rng, res[n])
            held = f.guard.on and n_tags < 2 and rng > f.guard.c["near_m"]           # ekf.tag_guard refuses those on purpose: not a lost filter
            if f.rejected > rej0 and not held and rng <= self.c.get("reinit_max_range_m", 3.0):
                self.rej_run[n] = self.rej_run.get(n, 0) + 1
            elif res[n]:
                self.rej_run[n] = 0
        self._update_chain(t)
        self._refresh()
        return res[self.head if self.head in res else next(iter(res))]

    # ------------------------------------------------------------ chain
    def lost(self, n):
        f = self.members[n]
        return (self.rej_run.get(n, 0) >= int(self.c.get("chain_lost_rejects", 2)) or (f.initialised and f.pos_std > float(self.c.get("chain_lost_std_m", 1.5))))

    def _update_chain(self, t):
        if self.mode != "chain":
            return
        order = [n for n in self.chain if n in self.members]
        healthy = [n for n in order if not self.lost(n)]
        head = healthy[0] if healthy else order[0]
        if head != self.head:
            self.handovers += 1
            self.log(f"pose filter chain: {head} drives now (was {self.head}; hand-over {self.handovers})", "WARN", "ekf")
            self.head = head
        if healthy:                                          # the lost ones follow the one that is not
            h = self.members[self.head]
            for n in order:
                if n != self.head and self.lost(n):
                    self._seed(self.members[n], h.x, h.P + np.diag([0.02, 0.02, 0.01]), t)
                    self.rej_run[n] = 0
                    self.log(f"pose filter chain: {n} re-seeded from {self.head}", "INFO", "ekf")

    # ------------------------------------------------------------ reports
    def status(self):
        st = self.cal.stats(self.scale)
        ms = []
        for n, f in self.members.items():
            role = ("output" if (n == self.head and self.mode != "fuse") else
                    "fused" if self.mode == "fuse" else "shadow" if self.mode == "shadow" else
                    f"chain #{[k for k in self.chain if k in self.members].index(n) + 1}" if self.mode == "chain" else "member")
            d = dict(name=n, role=role, ok=bool(f.initialised), lost=bool(self.mode == "chain" and self.lost(n)))
            if f.initialised:
                d.update(x=round(float(f.x[0]), 3), y=round(float(f.x[1]), 3), yaw_deg=round(math.degrees(float(f.x[2])), 1), std=round(f.pos_std, 3),
                         accepted=f.accepted, rejected=f.rejected, reinits=f.reinits, nis=round(float(getattr(f, "last_nis", 0.0)), 2),
                         dist_to_output_m=round(float(math.hypot(f.x[0] - self.x[0], f.x[1] - self.x[1])), 3))
                if n == "pf":
                    d.update(particles=f.N, n_eff=round(f.n_eff, 1))
            d.update(st.get(n, {}))
            d.setdefault("scale", round(self.scale.get(n, 1.0), 3))
            ms.append(d)
        return dict(mode=self.mode, kind=self.primary, bank=list(self.bank), chain=list(self.chain), head=self.head, handovers=self.handovers, members=ms,
                    calibration_samples=sum(len(q) for q in self.cal.d.values()))

    def apply_calibration(self):
        """Write the suggested per-filter noise scales into cfg (live). Returns {name: new scale}."""
        sug = {n: s["suggested_scale"] for n, s in self.cal.stats(self.scale).items() if s["verdict"] != "collecting"}
        ns = self.c.setdefault("noise_scale", {})
        for n, v in sug.items():
            ns[n] = v
        for n, v in sug.items():
            if n in self.scale:
                self.scale[n] = v
        self.cal.reset()
        return sug

    def reset_calibration(self):
        self.cal.reset()
        self.fix_log.clear()
