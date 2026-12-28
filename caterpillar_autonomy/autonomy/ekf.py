"""3-state pose filter [x, y, yaw] (review item 1).  Prediction comes from encoders when healthy, otherwise
from the command model (a weak fallback).  Corrections: IMU yaw (offset-zeroed on tag sightings) and
known-pose tag sightings with range-dependent noise and a Mahalanobis gate."""
import math

import numpy as np

from .mathutil import wrap
from .tag_guard import TagGuard


class PoseEKF:
    kind = "ekf"

    def __init__(self, cfg):
        self.c = cfg["ekf"]
        self.x = np.zeros(3)
        self.P = np.diag([1e3, 1e3, 1e3])
        self.initialised = False
        self.rejected = 0
        self.accepted = 0
        self.last_tag_t = -1e9
        self._reject_run = []                 # consecutive rejected fixes (kidnapped / wrong start pose detector)
        self.reinits = 0
        self.guard = TagGuard(self.c)           # tags correct the pose but never throw it away (ekf.tag_guard)

    def init_pose(self, x, y, yaw, sigma_m, sigma_yaw, t=0.0):
        """Start from an approximate known pose (layout start pose) with its uncertainty."""
        self.x = np.array([x, y, wrap(yaw)], float)
        self.P = np.diag([sigma_m ** 2, sigma_m ** 2, sigma_yaw ** 2])
        self.initialised = True
        self.last_tag_t = t
        self.guard.reset()

    # ------------------------------------------------------------ prediction
    def predict(self, ds, dth, noise_scale=1.0, dt=None, dl=0.0):
        """dl (m, + = left): measured sideways motion (odomfuse.py). dt (s) scales the per-step noise FLOOR (q_*_floor are per 0.05 s step) so the filter behaves the same at any control rate."""
        c = self.c
        k = math.sqrt(dt / 0.05) if dt else 1.0
        th = self.x[2] + dth / 2.0
        self.x[0] += ds * math.cos(th) - dl * math.sin(th)
        self.x[1] += ds * math.sin(th) + dl * math.cos(th)
        self.x[2] = wrap(self.x[2] + dth)
        F = np.eye(3)
        F[0, 2] = -ds * math.sin(th) - dl * math.cos(th)
        F[1, 2] = ds * math.cos(th) - dl * math.sin(th)
        sd = (c["q_ds_rel"] * abs(ds) + c["q_ds_floor"] * k) * noise_scale
        st = (c["q_th_rel"] * abs(dth) + c["q_th_floor"] * k) * noise_scale
        # noise in the (forward, lateral) body axes mapped to world
        cs, sn = math.cos(self.x[2]), math.sin(self.x[2])
        G = np.array([[cs, -sn, 0], [sn, cs, 0], [0, 0, 1]])
        Qb = np.diag([sd * sd, (0.5 * sd) ** 2 + (0.3 * dl) ** 2, st * st])
        self.P = F @ self.P @ F.T + G @ Qb @ G.T

    # ------------------------------------------------------------ updates
    def _update(self, z, R, H, angle_rows):
        y = z - H @ self.x
        for i in angle_rows:
            y[i] = wrap(y[i])
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.x[2] = wrap(self.x[2])
        I = np.eye(3)
        self.P = (I - K @ H) @ self.P @ (I - K @ H).T + K @ R @ K.T

    def update_yaw(self, yaw, sigma=None):
        if not self.initialised:
            return
        s = sigma or self.c["imu_yaw_sigma"]
        self._update(np.array([yaw]), np.array([[s * s]]), np.array([[0, 0, 1.0]]), [0])

    def tag_sigmas(self, rng):
        c = self.c
        return c["tag_sigma_pos0"] + c["tag_sigma_pos_k"] * rng, c["tag_sigma_yaw0"] + c["tag_sigma_yaw_k"] * rng

    def update_tag(self, fix, rng, t=0.0, extra=0.0, scale=1.0, n_tags=1, yaw_sigma=None):
        """fix = (x, y, yaw) of the robot implied by one known-pose tag. Returns True if used.
        extra = the tag's own map-position uncertainty (setup variance, layout sigma_m). Used by ekf.tag_guard only (scale 1, the rest ignored without it):
        scale = noise of this sighting (TagObs.noise), n_tags = tags of the same picture that agree on this fix, yaw_sigma = of a heading from two tags."""
        if self.guard.on and self.initialised:
            return self._guarded_tag(np.array(fix, float), rng, t, extra, scale, n_tags, yaw_sigma)
        sp, sy = self.tag_sigmas(rng)
        sp = math.hypot(sp, extra)
        sy = math.hypot(sy, extra * 0.3)
        R = np.diag([sp * sp, sp * sp, sy * sy])
        z = np.array(fix, float)
        if not self.initialised:
            self.x, self.P, self.initialised = z.copy(), R, True
            self.last_tag_t = t
            self.accepted += 1
            return True
        y = z - self.x
        y[2] = wrap(y[2])
        S = self.P + R
        m2 = float(y @ np.linalg.solve(S, y))
        if m2 > self.c["gate_chi2"]:
            self.rejected += 1
            # several mutually consistent CLOSE-RANGE rejected fixes in a row: our prior is wrong (bad start pose / kidnapped)
            # -> re-initialise. Far tags are not trusted for this (their orientation estimate is poor).
            if rng > self.c.get("reinit_max_range_m", 3.0):
                return False
            self._reject_run = (self._reject_run + [(z, t)])[-4:]
            if len(self._reject_run) >= self.c.get("reinit_count", 3):
                zs = np.array([r[0] for r in self._reject_run])
                if np.ptp(zs[:, 0]) < 0.35 and np.ptp(zs[:, 1]) < 0.35 and np.ptp(np.unwrap(zs[:, 2])) < 0.25 \
                        and self._reject_run[-1][1] - self._reject_run[0][1] < 6.0:
                    self.x, self.P = zs.mean(axis=0), R * 2.0
                    self.x[2] = wrap(float(np.mean(np.unwrap(zs[:, 2]))))
                    self._reject_run = []
                    self.reinits += 1
                    self.last_tag_t = t
                    return True
            return False
        self._reject_run = []
        self._update(z, R, np.eye(3), [2])
        self.accepted += 1
        self.last_tag_t = t
        return True

    # ------------------------------------------------------------ tags that never throw (ekf.tag_guard)
    def _guarded_tag(self, z, rng, t, extra, scale, n_tags, yaw_sigma):
        g = self.guard
        c = g.c
        sp, sy = self.tag_sigmas(rng)
        strong = (n_tags >= 2 or rng <= c["near_m"]) and scale <= c["jump_noise_max"]
        sp = math.hypot(sp * scale, extra)
        if yaw_sigma:
            sy = math.hypot(yaw_sigma, extra * 0.3)
        else:
            sy = math.hypot(sy * scale * (1.0 if n_tags >= 2 or rng <= c["near_m"] else c["face_k"]), extra * 0.3)      # one far tag's own angle barely counts
        R = np.diag([sp * sp, sp * sp, sy * sy])
        most = c["jump_m"] if strong else g.reach(self.pos_std, scale)
        far = math.hypot(z[0] - self.x[0], z[1] - self.x[1]) > most
        before = self.x[:2].copy()
        if not far and self._tag_gate_update(z, R):
            if strong:
                g.solid()
            else:
                xy = g.limit(before, self.x[:2], most)
                self._shift(xy - self.x[:2])
            g.run = []
        elif not strong:
            self.rejected += 1
            if far:
                self._widen(g.open_m)              # we may be that far off: say so, but stay
            return False
        elif not g.agrees(z, t, int(self.c.get("reinit_count", 3))):
            self.rejected += 1
            return False
        else:                                      # several pictures, from two tags or from near: believed
            if not self._tag_gate_update(z, R):
                self._reset_to(z, R * 2.0)
                self.reinits += 1
            g.solid()
        self.accepted += 1
        self.last_tag_t = t
        return True

    def _tag_gate_update(self, z, R):
        y = z - self.x
        y[2] = wrap(y[2])
        if float(y @ np.linalg.solve(self.P + R, y)) > self.c["gate_chi2"]:
            return False
        self._update(z, R, np.eye(3), [2])
        return True

    def _reset_to(self, x, P):
        self.x, self.P = np.array(x, float), np.array(P, float)

    def _shift(self, d):
        """Move the position by d (a correction taken back); what was taken back stays in the uncertainty."""
        self.x[:2] += d
        self.P[:2, :2] += np.outer(d, d)

    def _widen(self, m):
        """The position is less sure than believed: open it step by step, never beyond a std of m."""
        for i in (0, 1):
            self.P[i, i] = max(self.P[i, i], min(self.P[i, i] + 0.005, 0.5 * m * m))

    def update_pose(self, z, sig, gate=True):
        """Absolute pose measurement (scan matching) with per-axis sigmas. Returns True if used."""
        z = np.asarray(z, float)
        R = np.diag(np.asarray(sig, float) ** 2)
        y = z - self.x
        y[2] = wrap(y[2])
        if gate:
            m2 = float(y @ np.linalg.solve(self.P + R, y))
            if m2 > self.c["gate_chi2"]:
                return False
        self._update(z, R, np.eye(3), [2])
        return True

    def update_landmark(self, lm, meas, sigma, gate=9.21):
        """Known landmark at world `lm` seen at `meas` (robot frame x forward, y left). Position update of the pose."""
        c, s = math.cos(self.x[2]), math.sin(self.x[2])
        dx, dy = lm[0] - self.x[0], lm[1] - self.x[1]
        h = np.array([c * dx + s * dy, -s * dx + c * dy])
        H = np.array([[-c, -s, -s * dx + c * dy], [s, -c, -c * dx - s * dy]])
        R = np.eye(2) * sigma ** 2
        y = np.asarray(meas, float) - h
        S = H @ self.P @ H.T + R
        if float(y @ np.linalg.solve(S, y)) > gate:
            return False
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.x[2] = wrap(self.x[2])
        I = np.eye(3)
        self.P = (I - K @ H) @ self.P @ (I - K @ H).T + K @ R @ K.T
        return True

    def apply_correction(self, T, extra_sigma=0.03):
        """Loop closure: x <- T o x (world-frame correction)."""
        c, s = math.cos(T[2]), math.sin(T[2])
        self.x = np.array([T[0] + c * self.x[0] - s * self.x[1], T[1] + s * self.x[0] + c * self.x[1], wrap(self.x[2] + T[2])])
        self.P += np.diag([extra_sigma ** 2, extra_sigma ** 2, (extra_sigma * 0.5) ** 2])

    # ------------------------------------------------------------ outputs
    @property
    def pos_std(self):
        return math.sqrt(max(self.P[0, 0], 0) + max(self.P[1, 1], 0)) if self.initialised else float("inf")

    @property
    def trusted(self):
        return self.initialised and self.pos_std < self.c["trusted_pos_std_m"]

    def inflate(self, pos=0.5, yaw=0.3):
        """Call after a manual takeover: the rover was moved by hand."""
        self.P += np.diag([pos * pos, pos * pos, yaw * yaw])


def tag_fix_with_yaw(obs, marker, yaw):
    """Like tag_fix, but the robot heading is given (e.g. from two tags in view) instead of taken from the tag's orientation."""
    c, s = math.cos(yaw), math.sin(yaw)
    px, py = obs.p_robot
    return marker["x"] - (c * px - s * py), marker["y"] - (s * px + c * py), yaw


def pair_yaw(pairs, min_baseline=0.5, tol_m=0.25, tol_frac=0.15, rigid=None):
    """Robot heading from TWO tags seen in one frame: the direction between their map positions minus the direction between their
    measured positions (robot frame). Uses only range + bearing (precise), never a tag's estimated orientation (a single tag seen
    head-on is 5-6 deg off, up to 17 deg, in the simulator). pairs = [(obs, marker)]. Returns (yaw, baseline_m, ids) or None.
    A pair whose measured separation disagrees with the map (> max(tol_m, tol_frac * map distance)) is not used (a wrong id / map).
    rigid = [(id, id, spacing or None)] (ekf.tag_pairs): two tags of one rigid pair go before any other two, however far apart the others are."""
    best, best_in = None, False
    fixed = {frozenset((a, b)): s for a, b, s in rigid or ()}
    for i in range(len(pairs)):
        for j in range(i + 1, len(pairs)):
            (o1, m1), (o2, m2) = pairs[i], pairs[j]
            wx, wy = m2["x"] - m1["x"], m2["y"] - m1["y"]
            px, py = o2.p_robot[0] - o1.p_robot[0], o2.p_robot[1] - o1.p_robot[1]
            key = frozenset((o1.id, o2.id)) if fixed else None
            inside = key in fixed
            wd, pd = (fixed.get(key) if inside else None) or math.hypot(wx, wy), math.hypot(px, py)
            if pd < min_baseline or abs(pd - wd) > max(tol_m, tol_frac * wd):
                continue
            if best is None or (inside, pd) > (best_in, best[1]):
                best_in = inside
                best = (wrap(math.atan2(wy, wx) - math.atan2(py, px)), pd, (o1.id, o2.id))
    return best


def tag_fix(obs, marker):
    """Robot world pose (x, y, yaw) implied by seeing a tag whose world pose is known.
    marker = {x, y, normal_yaw}.  obs.normal_heading is the tag normal's heading in the robot frame."""
    yaw = wrap(marker["normal_yaw"] - obs.normal_heading)
    c, s = math.cos(yaw), math.sin(yaw)
    px, py = obs.p_robot
    x = marker["x"] - (c * px - s * py)
    y = marker["y"] - (s * px + c * py)
    return x, y, yaw
