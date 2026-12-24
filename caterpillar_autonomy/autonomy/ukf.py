"""Unscented Kalman filter for the planar pose [x, y, yaw] (replaces the EKF as the default pose filter).

Why a UKF here: the motion model (heading-coupled translation) and the landmark measurement (range/bearing of a rock
or pole in the robot frame) are non-linear, and on sand with a drifting heading the yaw uncertainty gets large.
The EKF linearises at the mean, which under-estimates the banana-shaped position uncertainty after a long turn with
a poor heading; the UKF pushes 2n+1 sigma points through the real functions instead, so the covariance it reports
(and the Mahalanobis gates that use it) stay honest.  The cost is tiny for n = 3 (7 sigma points).

Same public API as ekf.PoseEKF (the rest of the code does not care which one runs):
  init_pose, predict, update_yaw, update_tag, update_pose, update_landmark, apply_correction, inflate,
  pos_std, trusted, tag_sigmas, x, P, initialised, accepted, rejected, reinits, last_tag_t
Choose with ekf.kind: auto | ukf | ekf in config/robot.yaml.

Angles: sigma-point means of yaw use the circular mean, residuals are wrapped, so nothing breaks at +-pi.
"""
import math

import numpy as np

from .ekf import PoseEKF
from .mathutil import wrap

N = 3


def _circ_mean(angles, w):
    return math.atan2(float(np.dot(w, np.sin(angles))), float(np.dot(w, np.cos(angles))))


class PoseUKF(PoseEKF):
    kind = "ukf"

    def __init__(self, cfg):
        super().__init__(cfg)
        u = cfg["ekf"]
        a, b, k = u.get("ukf_alpha", 1.0), u.get("ukf_beta", 2.0), u.get("ukf_kappa", 0.0)
        self.lam = a * a * (N + k) - N
        wm = np.full(2 * N + 1, 1.0 / (2.0 * (N + self.lam)))
        wc = wm.copy()
        wm[0] = self.lam / (N + self.lam)
        wc[0] = wm[0] + (1.0 - a * a + b)
        self.wm, self.wc = wm, wc
        self.last_nis = 0.0               # normalised innovation squared of the last update (consistency monitor)

    # ------------------------------------------------------------ sigma points
    def _sqrt(self, P):
        P = 0.5 * (P + P.T)
        for jitter in (0.0, 1e-9, 1e-7, 1e-5, 1e-3):
            try:
                return np.linalg.cholesky((N + self.lam) * (P + np.eye(N) * jitter))
            except np.linalg.LinAlgError:
                continue
        w, V = np.linalg.eigh(P)                                         # last resort: clip negative eigenvalues
        return V @ np.diag(np.sqrt(np.maximum(w, 1e-12) * (N + self.lam)))

    def sigma_points(self, x=None, P=None):
        x = self.x if x is None else x
        S = self._sqrt(self.P if P is None else P)
        X = np.empty((2 * N + 1, N))
        X[0] = x
        X[1:N + 1] = x + S.T
        X[N + 1:] = x - S.T
        X[:, 2] = (X[:, 2] + math.pi) % (2 * math.pi) - math.pi
        return X

    def _mean_state(self, X):
        m = self.wm @ X
        m[2] = _circ_mean(X[:, 2], self.wm)
        return m

    def _dev_state(self, X, m):
        D = X - m
        D[:, 2] = (D[:, 2] + math.pi) % (2 * math.pi) - math.pi
        return D

    # ------------------------------------------------------------ prediction
    def predict(self, ds, dth, noise_scale=1.0, dt=None, dl=0.0):
        """dl (m, + = left): measured sideways motion (odomfuse.py). dt (s) scales the per-step noise FLOOR (q_*_floor are per 0.05 s step) so the filter behaves the same at any control rate."""
        c = self.c
        k = math.sqrt(dt / 0.05) if dt else 1.0
        X = self.sigma_points()
        th = X[:, 2] + dth / 2.0
        X[:, 0] += ds * np.cos(th) - dl * np.sin(th)
        X[:, 1] += ds * np.sin(th) + dl * np.cos(th)
        X[:, 2] = (X[:, 2] + dth + math.pi) % (2 * math.pi) - math.pi
        m = self._mean_state(X)
        D = self._dev_state(X, m)
        P = (D.T * self.wc) @ D
        sd = (c["q_ds_rel"] * abs(ds) + c["q_ds_floor"] * k) * noise_scale
        st = (c["q_th_rel"] * abs(dth) + c["q_th_floor"] * k) * noise_scale
        cs, sn = math.cos(m[2]), math.sin(m[2])
        G = np.array([[cs, -sn, 0], [sn, cs, 0], [0, 0, 1]])
        Qb = np.diag([sd * sd, (0.5 * sd) ** 2 + (0.3 * dl) ** 2, st * st])
        self.x, self.P = m, 0.5 * ((P + G @ Qb @ G.T) + (P + G @ Qb @ G.T).T)

    # ------------------------------------------------------------ generic unscented update
    def _unscented(self, hfun, z, R, angle_rows=(), gate=None):
        """hfun maps sigma points (2n+1, 3) -> predicted measurements (2n+1, m). Returns True if applied."""
        X = self.sigma_points()
        Z = np.atleast_2d(hfun(X))
        zm = self.wm @ Z
        for i in angle_rows:
            zm[i] = _circ_mean(Z[:, i], self.wm)
        DZ = Z - zm
        for i in angle_rows:
            DZ[:, i] = (DZ[:, i] + math.pi) % (2 * math.pi) - math.pi
        DX = self._dev_state(X, self.x)
        S = (DZ.T * self.wc) @ DZ + R
        Pxz = (DX.T * self.wc) @ DZ
        y = np.asarray(z, float) - zm
        for i in angle_rows:
            y[i] = wrap(y[i])
        try:
            Sinv_y = np.linalg.solve(S, y)
        except np.linalg.LinAlgError:
            return False
        nis = float(y @ Sinv_y)
        self.last_nis = nis
        if gate is not None and nis > gate:
            return False
        K = np.linalg.solve(S.T, Pxz.T).T
        self.x = self.x + K @ y
        self.x[2] = wrap(self.x[2])
        P = self.P - K @ S @ K.T
        self.P = 0.5 * (P + P.T)
        return True

    def _update(self, z, R, H, angle_rows):
        """Linear measurement z = H x (+ wrapped angle rows): unscented transform of h(x) = H x."""
        H = np.asarray(H, float)
        rows = [i for i in angle_rows]
        self._unscented(lambda X: X @ H.T, z, R, rows)

    def update_landmark(self, lm, meas, sigma, gate=9.21):
        """Known landmark at world `lm` seen at `meas` (robot frame x forward, y left)."""
        lx, ly = float(lm[0]), float(lm[1])

        def h(X):
            c, s = np.cos(X[:, 2]), np.sin(X[:, 2])
            dx, dy = lx - X[:, 0], ly - X[:, 1]
            return np.stack([c * dx + s * dy, -s * dx + c * dy], 1)
        return self._unscented(h, np.asarray(meas, float), np.eye(2) * sigma ** 2, (), gate)

    def update_range_bearing(self, lm, rng, bearing, s_r, s_b, gate=9.21):
        """Landmark as (range, bearing): the natural form for a camera/LiDAR return with angle-dominated noise."""
        lx, ly = float(lm[0]), float(lm[1])

        def h(X):
            dx, dy = lx - X[:, 0], ly - X[:, 1]
            return np.stack([np.hypot(dx, dy), (np.arctan2(dy, dx) - X[:, 2] + math.pi) % (2 * math.pi) - math.pi], 1)
        return self._unscented(h, np.array([rng, bearing], float), np.diag([s_r ** 2, s_b ** 2]), (1,), gate)


def filter_kind(cfg):
    """The filter ekf.kind asks for; auto = UKF when a LiDAR is there (scan matches and landmarks: strongly bent measurements), else EKF."""
    k = str(cfg["ekf"].get("kind", "auto")).lower()
    return ("ukf" if (cfg.get("features") or {}).get("lidar") else "ekf") if k == "auto" else k


def make_pose_filter(cfg, log=None):
    """ekf.kind: auto (default) | ukf | ekf | pf. ekf.mode single (default) returns the plain filter (no overhead); shadow / fuse / chain, or a particle
    filter, return autonomy.filters.FilterBank (the same API, several filters inside)."""
    c = cfg["ekf"]
    kind = filter_kind(cfg)
    if str(c.get("mode", "single")).lower() != "single" or kind == "pf":
        from .filters import FilterBank
        return FilterBank(cfg, log)
    return PoseEKF(cfg) if kind == "ekf" else PoseUKF(cfg)
