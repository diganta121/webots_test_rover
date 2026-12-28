"""Position AND heading from the tags in one step (zone missions with an IMU). Replaces "position from the tag, with the rover's own heading".

Found 2026-12-25 (docs/NO_WALLS.md, tests/test_tag_heading.py): one far tag in view, heading 8 deg wrong: the old code took the tag's distance and direction,
kept the rover's own heading because "the tag's angle does not fit", and so slid the position round the tag: 1.3 m off after 200 s, claimed error 0.05 m.
Measured in two realistic Webots runs (18 cm tags, 484 sightings at 3-8 m, against the truth): direction good to 0.5 deg, distance to 2.5 %, the tag's own angle
off by up to 120 deg (it flips over head-on). So:
  * every tag gives direction and distance, both tied to position and heading together (iterated EKF update). Two or more tags fix the heading; one tag leaves
    it open and the filter SAYS so: the error along the circle round the tag stays in the covariance;
  * the heading is carried by the gyroscope between tags; its uncertainty grows with the time since tags last pinned it down;
  * a tag's own angle counts when it is near; from far only while the heading is less certain than that angle is;
  * pictures in a row share their errors (tag measured in badly, camera mount): they count as one per `share_s`, and never below the floors;
  * a picture that does not fit is refused. One is a misread. When it goes on for `open_s`, WE are wrong: the uncertainty is opened until the tags fit again."""
import collections
import math

import numpy as np

from .ekf import pair_yaw, tag_fix, tag_fix_with_yaw
from .mathutil import wrap
from .tag_guard import heading_wrong, pair_sigma

GATE = {2: 13.8, 4: 18.5, 6: 22.5, 8: 26.1}      # chi-square, p = 0.999
DEFAULTS = dict(enabled=True, bearing_deg=0.7, range_m=0.03, range_rel=0.03, lag_s=0.04, max_range_m=8.0, share_s=1.5, alone=4.0, floor_yaw_deg=0.7, near_sizes=8.0, near_yaw_deg=5.0,
                far_yaw_deg=12.0, open_n=5, open_s=0.6, open_m=0.4, open_deg=8.0, turn_rel=0.01,
                still_settle_s=1.5, still_min_s=4.0, still_prior_deg_min=1.5, still_noise_deg=0.25, still_max_deg_min=8.0,
                drift_from_tags=False, still_by_camera=True)


class DriftLearner:
    """The gyroscope's drift (rad/s) from the times the rover stands: whatever the heading does then is drift."""

    def __init__(self, c, sigma0):
        self.c, self.rate, self.var = c, 0.0, sigma0 ** 2
        self.s, self.n = [], 0                       # (t, unwrapped heading) of the present stop

    def step(self, t, yaw, still):
        """yaw: the sensor's own heading, not corrected. -> True when the rate was updated."""
        if still:
            self.s.append((t, yaw if not self.s else self.s[-1][1] + wrap(yaw - self.s[-1][1])))
            if self.s[-1][0] - self.s[0][0] < self.c["still_settle_s"] + 10.0:
                return False
            s, self.s = self.s, []
        else:
            s, self.s = self.s, []
        if not s:
            return False
        a = np.array(s)
        a = a[a[:, 0] >= a[0, 0] + self.c["still_settle_s"]]
        if not still:
            a = a[a[:, 0] <= s[-1][0] - 0.3]                                         # it may have begun to move before we knew
        if len(a) < 10 or a[-1, 0] - a[0, 0] < self.c["still_min_s"]:
            return False
        T = a[-1, 0] - a[0, 0]
        k, b = np.polyfit(a[:, 0] - a[0, 0], a[:, 1], 1)
        if float(np.std(a[:, 1] - b - k * (a[:, 0] - a[0, 0]))) > math.radians(1.0) or abs(k) > math.radians(self.c["still_max_deg_min"]) / 60.0:
            return False                                                             # pushed, or rocked by the arm: no measurement
        r = (math.radians(self.c["still_noise_deg"]) / T) ** 2
        self.var += (math.radians(0.2) / 60.0) ** 2                                  # it changes slowly (temperature)
        g = self.var / (self.var + r)
        self.rate += g * (float(k) - self.rate)
        self.var *= 1.0 - g
        self.n += 1
        return True


class TagHeading:
    def __init__(self, cfg, log=None):
        self.c = {**DEFAULTS, **(cfg["ekf"].get("tag_heading") or {})}
        self.log = log or (lambda *a, **k: None)
        self.drift = DriftLearner(self.c, math.radians(float(self.c["still_prior_deg_min"])) / 60.0)
        self.age = 0.0                               # seconds of drift that are in the heading now
        self.link = 0.0                              # covariance of (heading error, drift rate): what a tag that turns the heading says about the drift
        self.on = False                              # the heading variance in the filter is ours (else: the old yaw update squeezed it)
        self.t_tag, self.t_yaw = -math.inf, {}
        self.refused = collections.deque(maxlen=60)  # times of refused pictures since the last accepted one
        self.opened = 0

    @property
    def drift_sigma(self):
        return math.sqrt(self.drift.var + (math.radians(0.3) / 60.0) ** 2)

    # ---------------------------------------------------------------- every control step
    def carry(self, ekf, yaw, p22, dth, dt):
        """After ekf.predict: the heading is the gyroscope's; its variance is what it was (p22) + turning + drift (which adds up, not averages out)."""
        if not self.on:
            self.on, p22 = True, max(p22, math.radians(3.0) ** 2)
        q = (self.c["turn_rel"] * dth) ** 2 + self.drift_sigma ** 2 * (2.0 * self.age * dt + dt * dt)
        self.age += dt
        self.link += self.drift.var * dt
        ekf.x[2] = yaw
        ekf.P[2, 2] = p22 + q

    # ---------------------------------------------------------------- one picture
    def update(self, ekf, tags, t, wz=0.0, extra=None, floor_m=0.0):
        """tags: [(TagObs in the robot frame of now, marker, size)]. extra: 2x2 position covariance the filter does not know of (distance scale, slip).
        -> dict(used, opened, yaw = change of the heading) ; the filter is changed only when used or opened."""
        P0 = ekf.P.copy()
        if extra is not None:
            P0[:2, :2] += extra
        x0 = ekf.x.copy()
        keep = list(tags)
        g = getattr(ekf, "guard", None)
        g = g if g is not None and g.on else None
        if g is not None:
            res = self._claim(g, ekf, x0, P0, keep, t, wz)
            if res is not None:
                return res
        ok = self._fits(x0, P0, keep, wz)
        if not ok and len(keep) > 2:                                                 # one wrong tag among three must not cost the picture
            for i in range(len(tags)):
                some = tags[:i] + tags[i + 1:]
                if self._fits(x0, P0, some, wz):
                    keep, ok = some, True
                    break
        strong = g is None or self._strong(g, keep)
        if not ok:
            was = ekf.P.diagonal()[:2].copy()
            r = self._refuse(ekf, t)
            if not strong:                                                           # one far tag opens the position a little, not without end
                for i in (0, 1):
                    ekf.P[i, i] = min(ekf.P[i, i], max(was[i], 0.5 * g.open_m ** 2))
            return r
        self.refused.clear()
        f = max(float(self.c["alone"]), self.c["share_s"] / min(max(t - self.t_tag, 0.02), self.c["share_s"]))      # one picture after a gap: a share only
        self.t_tag = t
        x = x0.copy()
        for _ in range(4):
            h, H, z, R = self._model(x, keep, wz)
            y = z - h
            y[0::2] = [wrap(v) for v in y[0::2]]
            d = x0 - x
            d[2] = wrap(d[2])
            K = P0 @ H.T @ np.linalg.inv(H @ P0 @ H.T + R * f)
            x = x0 + K @ (y - H @ d)
        P = (np.eye(3) - K @ H) @ P0 @ (np.eye(3) - K @ H).T + K @ (R * f) @ K.T
        for o, m, size in keep:
            x, P = self._own_angle(x, P, o, m, size, ekf, t, 1.0 if strong else g.c["face_k"])
        if g is not None:
            if strong:
                g.solid()
                g.run = []
            else:                                                                    # one far tag: a capped step (what is held back stays unsure)
                e = x[:2] - g.limit(x0[:2], x[:2], self._reach(g, P0, [(o, m) for o, m, _ in keep]))
                x[:2] -= e
                P[:2, :2] += np.outer(e, e)
        fy = math.radians(self.c["floor_yaw_deg"])
        for i, lim in ((0, floor_m), (1, floor_m), (2, fy)):
            P[i, i] = max(P[i, i], lim * lim)
        self.age *= math.sqrt(min(P[2, 2] / max(ekf.P[2, 2], 1e-12), 1.0))
        turn = wrap(x[2] - ekf.x[2])
        self._learn(turn, float(P0[2, 2]), float(P[2, 2]))
        x[2] = wrap(x[2])
        ekf.x, ekf.P = x, 0.5 * (P + P.T)
        ekf.accepted += 1
        ekf.last_tag_t = t
        return dict(used=True, opened=False, yaw=turn)

    def _learn(self, turn, before, after):
        """A heading that tags keep turning back the same way drifts: the drift rate from that correction (the Kalman update of a fourth state). A rover that
        never stands for `still_min_s` learned nothing before (Webots medium 2, 2026-12-25: 2.07 deg/min for 366 s, heading > 10 deg off for 247 s)."""
        if not self.c["drift_from_tags"] or after >= before:
            return
        g = self.link / before
        lim = math.radians(self.c["still_max_deg_min"]) / 60.0
        d = self.drift
        step = min(max(g * turn, -2.0 * math.sqrt(d.var)), 2.0 * math.sqrt(d.var))
        d.rate = min(max(d.rate - step, -lim), lim)                                  # heading too far left (turn < 0) = the gyroscope drifts to the left
        d.var = max(d.var - g * g * (before - after), (math.radians(0.2) / 60.0) ** 2)
        self.link *= after / before

    def _model(self, x, tags, wz):
        h, H, z, R = [], [], [], []
        sb = math.hypot(math.radians(self.c["bearing_deg"]), self.c["lag_s"] * wz)
        for o, m, _ in tags:
            dx, dy = m["x"] - x[0], m["y"] - x[1]
            r = max(math.hypot(dx, dy), 0.2)
            k = getattr(o, "noise", 1.0)                                                # picture edge, view angle (ekf.tag_guard)
            sm = float(m.get("sigma_m", 0.05))
            h += [wrap(math.atan2(dy, dx) - x[2]), r]
            H += [[dy / r ** 2, -dx / r ** 2, -1.0], [-dx / r, -dy / r, 0.0]]
            z += [math.atan2(o.p_robot[1], o.p_robot[0]), math.hypot(*o.p_robot)]
            R += [(sb * k) ** 2 + (sm / r) ** 2, ((self.c["range_m"] + self.c["range_rel"] * r) * k) ** 2 + sm ** 2]
        return np.array(h), np.array(H), np.array(z), np.diag(R)

    def _fits(self, x, P, tags, wz):
        h, H, z, R = self._model(x, tags, wz)
        y = z - h
        y[0::2] = [wrap(v) for v in y[0::2]]
        return float(y @ np.linalg.solve(H @ P @ H.T + R, y)) <= GATE.get(len(y), 26.1 + 3.5 * (len(y) - 8))

    # ---------------------------------------------------------------- never throw (ekf.tag_guard)
    def _strong(self, g, tags):
        """Two tags that stand as the arena file says, or a near one; none of them so near the edge or so slanted that it cannot be relied on."""
        good = [(o, m) for o, m, _ in tags if getattr(o, "noise", 1.0) <= g.c["jump_noise_max"]]
        return bool(good) and (min(o.range_m for o, _ in good) <= g.c["near_m"] or (len(good) > 1 and pair_yaw(good, g.c["pair_floor_m"]) is not None))

    @staticmethod
    def _reach(g, P0, tags):
        """TagGuard.reach for the honest uncertainty of the position (what the filter does not know of included)."""
        return g.reach(math.sqrt(max(float(P0[0, 0] + P0[1, 1]), 0.0)), min(getattr(o, "noise", 1.0) for o, _ in tags))

    @staticmethod
    def _spread(c, tags, yaw):
        """How far apart (m) the places are that these tags give, with the heading of their best pair."""
        two = [(o, m) for o, m, _ in tags]
        pr = pair_yaw(two, c["pair_floor_m"])
        at = np.array([tag_fix_with_yaw(o, m, yaw if pr is None else pr[0])[:2] for o, m in two])
        return float(np.hypot(*(at - at.mean(0)).T).max()) + (1.0 if pr is None else 0.0)

    def _claim(self, g, ekf, x0, P0, tags, t, wz):
        """Where this picture alone puts the rover. Within jump_m of the filter: None (the usual update). Farther, or two tags against the heading: one
        far tag is not believed; two tags or a near one are, when several pictures agree. -> None or the result of update()."""
        c = g.c
        if len(tags) > 2 and not self._fits(x0, P0, tags, wz):
            some = [tags[:i] + tags[i + 1:] for i in range(len(tags))]
            if any(self._fits(x0, P0, q, wz) for q in some):                          # all but one say the position is right: that one is a misread, no jump
                return None
            tags = min([tags] + some, key=lambda q: self._spread(c, q, float(x0[2])) + (0.0 if len(q) < len(tags) else -0.15))      # else those that agree with each other
        seen = [(o, m) for o, m, _ in tags]
        good = [(o, m) for o, m in seen if getattr(o, "noise", 1.0) <= c["jump_noise_max"]]      # only these can confirm a large correction
        pr = pair_yaw(good, c["pair_floor_m"]) if len(good) > 1 else None
        near = any(o.range_m <= c["near_m"] for o, _ in good)
        seen = good or seen
        yaw, sy, turned = float(x0[2]), None, False
        if pr is not None:
            a, b = (next(o for o, _ in seen if o.id == i) for i in pr[2])
            sy = pair_sigma(a, b, pr[1], float(ekf.c.get("pair_min_baseline_m", 0.5)))
            dy = wrap(pr[0] - yaw)
            turned = heading_wrong(dy, sy, P0[2, 2], c)                                # two tags say the heading itself is wrong
            yaw = pr[0] if turned else wrap(yaw + P0[2, 2] / (P0[2, 2] + sy * sy) * dy)      # else both count by what they are worth
        w = np.array([1.0 / (getattr(o, "noise", 1.0) * (0.03 + 0.02 * o.range_m)) ** 2 for o, _ in seen])

        def place(a):
            q = (w[:, None] * np.array([tag_fix_with_yaw(o, m, a)[:2] for o, m in seen])).sum(0) / w.sum()
            return q, math.hypot(*(q - x0[:2]))
        xy, d = place(yaw)
        if pr is not None and not turned and heading_wrong(wrap(pr[0] - float(x0[2])), sy, P0[2, 2], c, d > c["jump_m"]):
            yaw, turned = pr[0], True
            xy, d = place(yaw)
        if d <= (c["jump_m"] if pr is not None or near else self._reach(g, P0, seen)) and not turned:
            return None
        if pr is None:
            o, m = min(seen, key=lambda q: q[0].range_m)
            if not near:
                ekf.rejected += 1
                ekf._widen(g.open_m)
                return dict(used=False, opened=False, yaw=self._bearing_only(ekf, o, m, t), held=d)
            x, y, yaw = tag_fix(o, m)                                                 # near: its own angle is good, so a wrong heading is found too
            xy = np.array([x, y])
            if math.hypot(*(xy - x0[:2])) <= c["jump_m"]:
                return None
        z = np.array([xy[0], xy[1], yaw])
        if not g.agrees(z, t, int(ekf.c.get("reinit_count", 3))):
            ekf.rejected += 1
            return dict(used=False, opened=False, yaw=0.0, held=d)
        if self._fits(x0, P0, tags, wz):
            return None
        o, m = min(seen, key=lambda q: q[0].range_m)
        sp, so = ekf.tag_sigmas(o.range_m)
        k = getattr(o, "noise", 1.0)
        sp, sy = math.hypot(sp * k, float(m.get("sigma_m", 0.05))), sy or so * k
        ekf._reset_to(z, np.diag([sp * sp, sp * sp, sy * sy]) * 2.0)
        g.solid()
        self.refused.clear()
        self.link, self.t_tag = 0.0, t
        self.opened += 1
        ekf.reinits += 1
        ekf.accepted += 1
        ekf.last_tag_t = t
        return dict(used=True, opened=False, yaw=wrap(yaw - x0[2]))

    def _bearing_only(self, ekf, o, m, t):
        """A far tag whose distance does not fit still tells the heading by its direction, at a low weight; a direction that does not fit is left alone."""
        dx, dy = m["x"] - ekf.x[0], m["y"] - ekf.x[1]
        r = max(math.hypot(dx, dy), 0.2)
        e = wrap(math.atan2(dy, dx) - math.atan2(o.p_robot[1], o.p_robot[0]) - ekf.x[2])
        s2 = (math.radians(self.c["bearing_deg"]) * getattr(o, "noise", 1.0)) ** 2 + (float(m.get("sigma_m", 0.05)) / r) ** 2 + (ekf.pos_std / r) ** 2
        p = float(ekf.P[2, 2])
        if e * e > 9.0 * (p + s2):
            return 0.0
        f = max(float(self.c["alone"]), self.c["share_s"] / min(max(t - self.t_tag, 0.02), self.c["share_s"]))
        self.t_tag = t
        k = p / (p + s2 * f)
        ekf.x[2] = wrap(ekf.x[2] + k * e)
        ekf.P[:2, 2] *= 1.0 - k
        ekf.P[2, :2] *= 1.0 - k
        ekf.P[2, 2] = max(p * (1.0 - k), math.radians(self.c["floor_yaw_deg"]) ** 2)
        return float(k * e)

    def _own_angle(self, x, P, o, m, size, ekf, t, worse=1.0):
        """The angle the tag itself seems to stand at. It flips when seen from nearly head-on, so from far it only helps a heading that is worse."""
        near = o.range_m <= self.c["near_sizes"] * size
        s = math.hypot(ekf.tag_sigmas(o.range_m)[1], math.radians(self.c["near_yaw_deg"])) if near else math.radians(self.c["far_yaw_deg"])
        s *= getattr(o, "noise", 1.0) * (1.0 if near else worse)
        if not near and P[2, 2] < (0.5 * s) ** 2:
            return x, P
        y = wrap(m["normal_yaw"] - o.normal_heading - x[2])
        if y * y > 6.25 * (P[2, 2] + s * s):
            return x, P
        last = self.t_yaw.get(o.id, -math.inf)
        self.t_yaw[o.id] = t
        s2 = s * s * max(1.0, 2.0 * self.c["share_s"] / min(max(t - last, 0.02), 2.0 * self.c["share_s"]))
        k = P[:, 2] / (P[2, 2] + s2)
        return x + k * y, P - np.outer(k, P[2, :])

    def _refuse(self, ekf, t):
        ekf.rejected += 1
        while self.refused and t - self.refused[0] > 4.0:
            self.refused.popleft()
        self.refused.append(t)
        if len(self.refused) < self.c["open_n"] or t - self.refused[0] < self.c["open_s"]:
            return dict(used=False, opened=False, yaw=0.0)
        self.refused.clear()
        self.opened += 1
        self.link = 0.0                              # wrong for a reason we do not know (a jump, a slide): that says nothing about the drift
        ekf.P += np.diag([self.c["open_m"] ** 2] * 2 + [math.radians(self.c["open_deg"]) ** 2])
        return dict(used=False, opened=True, yaw=0.0)
