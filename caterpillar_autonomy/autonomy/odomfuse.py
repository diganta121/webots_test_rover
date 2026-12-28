"""Odometry fusion: wheels (or IMU / commanded speed) corrected by the floor motion both cameras see and by the LiDAR. docs/PLAN_ODOM.md.

A small EKF beside the pose filter. State x = [k, u, vy, g]:
    k   true distance / distance of the base source (wheel slip: < 1; an uncalibrated wheel: anything)
    u   forward speed the base does not see at all (dead encoder, sliding downhill), m/s
    vy  sideways speed (skid steer turning on a side slope), m/s
    g   turn rate the base misses, rad/s (only used when the heading does not come from the IMU)
A measurement is a displacement of the robot over [t_prev, t] in its own frame at t_prev. Two things happen with it:
* the state learns from the base's motion over the SAME interval (ring buffer): that is what carries on between pictures;
* the driven way kept for the last seconds is corrected inside that interval (and shifted after it). The next source compares with the CORRECTED way, so a late
  picture still counts and nothing is counted twice, whatever the number of sources and their rates."""
import collections
import math

import numpy as np

SOURCES = ("front", "rear", "lidar")
NAMES = {"front": "front camera", "rear": "rear camera", "lidar": "LiDAR"}


class Source:
    def __init__(self, name, trusted, n):
        self.name, self.trusted = name, bool(trusted)
        self.t = -math.inf                      # end of the last interval used or looked at
        self.t_ok = self.t_used = -math.inf
        self.ratios = collections.deque(maxlen=n)
        self.dropped, self.good, self.rejected = False, 0, 0
        self.speed, self.reason, self.ok = 0.0, "nothing yet", False
        self.total, self.mode, self.ground = 0.0, "", "level"
        self.inliers, self.sigma, self.quality = 0, None, None
        self.usual, self.n_seen = 0.0, 0        # running mean of the feature count
        self.t_said = -math.inf
        self.weights = collections.deque(maxlen=5)              # quality of the last answers that contradicted the wheels
        self.recent, self.sides = collections.deque(maxlen=10), collections.deque(maxlen=20)      # the last (forward, by the wheels), (sideways, seconds)
        self.proof, self.proven = {}, set()     # depth: kinds of ground on which it agreed with the wheels
        self.level_way = (0.0, 0.0)             # depth answers on level ground beside sound wheels: way by the camera, by the wheels (sensor_guard._see_drive)
        self.view = 1.0                         # quality without the noise of the single answer: what could make ALL answers wrong the same way
        self.stand_n = 0                        # answers in a row that say "standing" against a commanded motion (no sound wheels)
        self.slips, self.late = False, 0.0      # wheels that count a little too much; what they counted too much until that was noticed
        self.way = collections.deque()          # [forward, by the wheels, sigma, corrected the way] of the last slip_way_m of driving
        self.bias = [0.0, 0.0]                  # running mean of the last differences (forward, sideways) in sigmas

    @property
    def ratio(self):
        return float(np.median(self.ratios)) if len(self.ratios) else None


class OdomFuse:
    def __init__(self, cfg, log=None):
        self.c = cfg["odometry"]["fuse"]
        self.log = log or (lambda *a, **k: None)
        ver = bool((cfg.get("camera_rear") or {}).get("verified", False))
        n = int(self.c["ratio_window"])
        self.src = {s: Source(s, ver if s == "rear" else True, n) for s in SOURCES}
        self.buf = collections.deque(maxlen=400)       # [t, base distance, base turn, best distance, best sideways, best turn], cumulative
        self.S = self.TH = 0.0
        self.base = None
        self.x, self.P = np.array([1.0, 0.0, 0.0, 0.0]), None
        self._reset(None)
        self.fresh_t = -math.inf
        self.dl_total = 0.0
        self.stands = False                                     # the picture says so while the wheels count
        self.turns = collections.deque(maxlen=400)              # (time of the IMU sample, turn so far)
        self.held = []                                          # answers that wait until the turn of their moment has come in

    def _reset(self, base):
        p = float((self.c["prior"] or {}).get(base, 0.15))
        self.x = np.array([1.0, 0.0, 0.0, 0.0])
        self.P = np.diag([p * p, 0.05 ** 2, 0.02 ** 2, 0.05 ** 2])
        self.base = base
        self._w = [1.0, 0.0, 0.0, 0.0]

    def _at(self, t):
        b = self.buf
        if len(b) < 2 or t < b[0][0] - 0.05 or t > b[-1][0] + 0.10:
            return None
        if t >= b[-1][0]:
            return b[-1]
        for i in range(len(b) - 1, 0, -1):
            if b[i - 1][0] <= t:
                a, e = b[i - 1], b[i]
                f = (t - a[0]) / max(e[0] - a[0], 1e-9)
                return [p + f * (q - p) for p, q in zip(a, e)]
        return b[0]

    def _turn(self, t):
        """The turn so far at time t, by the time stamps of the IMU."""
        q = self.turns
        if t >= q[-1][0]:
            return q[-1][1]
        for i in range(len(q) - 1, 0, -1):
            if q[i - 1][0] <= t:
                a, b = q[i - 1], q[i]
                return a[1] + (t - a[0]) / max(b[0] - a[0], 1e-9) * (b[1] - a[1])
        return q[0][1]

    def _shift(self, t0, t1, d):
        """The way driven between t0 and t1 was longer by d = (forward, sideways, turn) than believed: a ramp inside, the whole of it after."""
        for i in range(len(self.buf) - 1, -1, -1):
            e = self.buf[i]
            if e[0] <= t0:
                break
            f = min((e[0] - t0) / max(t1 - t0, 1e-9), 1.0)
            for k in range(3):
                e[3 + k] += f * d[k]

    # ---------------------------------------------------------------- one control step
    def step(self, t, dt, ds, dth, base, meas=(), imu_yaw=True, base_ok=True, yaw_t=None):
        """(ds, dth) = this step from the base source. meas: list of (source, dict(t_prev, t, dx, dy, dth, ok, sx, sy, sth, cx, cy, reason)).
        yaw_t: time of the IMU sample behind dth. The rover's IMU data came 0.34 s late (recording of 2026-12-16): booked at the step's own time, the turn of a picture's interval was the
        wrong one, and the lever of the features (1-2 m ahead) made sideways motion of it, 0.26 m per 20 s that nobody drove. A picture waits (hold_yaw_s) for its IMU data.
        Returns dict(ds, dl, dth, visual, noise): the step to drive the pose with."""
        c = self.c
        self.base_ok = bool(base_ok)
        if base != self.base:
            self._reset(base)
        if not self.buf:
            self.buf.append([t - dt, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.S += ds
        self.TH += dth
        ty = t if yaw_t is None or not t - 2.0 < yaw_t <= t else float(yaw_t)
        if not self.turns or ty > self.turns[-1][0]:
            self.turns.append((ty, self.TH))
        else:
            self.turns[-1] = (self.turns[-1][0], self.TH)
        if not meas and not self.held and self._still(ds, dth):                   # standing: nothing to learn, nothing to forget (cheap)
            self.buf.append([t, self.S, self.TH, *self.buf[-1][3:6]])
            return dict(ds=0.0, dl=0.0, dth=dth, visual=t - self.fresh_t <= float(c["hold_s"]), noise=self._noise())
        fresh = t - self.fresh_t <= float(c["hold_s"])
        if self.stands and not fresh:                           # no picture any more: the wheels count again
            self._go_on()
        a = math.exp(-dt / (float(c["tau_s"]) * (10.0 if fresh else 1.0)))       # motion the wheels do not see: kept while it is still being looked at
        x = self.x
        x[1], x[2], x[3] = a * x[1], a * x[2], a * x[3]
        if not fresh:                                           # nothing has looked for a while: the slip factor of then is not the slip of now
            x[0] += (1.0 - x[0]) * min(1.0, abs(ds) / float(c["forget_m"]) + dt / float(c["forget_s"]))
        # process noise, summed up until the next measurement needs the matrix (_grow): P = F P F + Q with diagonal F, Q
        qv, qt, w = float(c["q_speed"]) ** 2 * dt, float(c["q_turn"]) ** 2 * dt, self._w
        w[0] *= a
        w[1] += float(c["q_slip"]) ** 2 * abs(ds)
        w[2], w[3] = a * a * w[2] + qv, a * a * w[3] + qt
        b = self.buf[-1]
        was = b[3:6]
        self.buf.append([t, self.S, self.TH, b[3] + self.x[0] * ds + self.x[1] * dt, b[4] + self.x[2] * dt, b[5] + dth + (0.0 if imu_yaw else self.x[3] * dt)])
        self.held = sorted(self.held + [(n, m, t) for n, m in meas if m is not None], key=lambda q: float(q[1].get("t") or 0.0))
        ready = self.turns[-1][0] + (0.005 if t - ty > 0.02 else 1.0) if imu_yaw else math.inf      # IMU data that are not late: nothing waits
        while self.held and (float(self.held[0][1].get("t") or 0.0) <= ready or t - self.held[0][2] > float(c["hold_yaw_s"])):
            name, m, _ = self.held.pop(0)
            self._measure(name, m, t, imu_yaw)
        now = self.buf[-1]
        out = dict(ds=now[3] - was[0], dl=now[4] - was[1], dth=now[5] - was[2])
        out["visual"] = t - self.fresh_t <= float(c["hold_s"])
        out["noise"] = self._noise()
        self.dl_total += out["dl"]
        return out

    @staticmethod
    def _still(ds, dth):
        return abs(ds) < 1e-6 and abs(dth) < 1e-4

    def _noise(self):
        return 1.5 if any(s.dropped for s in self.src.values()) else 1.0

    def _slips(self, s, D, dS, sigma):
        """True when the depth camera has measured clearly less way than the wheels over the last slip_way_m. Wheels that slip a little count too much, never too little: 8-15 % of the
        way stayed in the position because each answer lay inside agree_tol (Webots, realistic wheels, 2026-12-25)."""
        c = self.c
        if s.mode != "depth" or s.view < float(c["slip_view"]):
            return s.slips
        s.way.append([D, dS, sigma, False])
        S = sum(abs(q[1]) for q in s.way)
        while len(s.way) > 1 and S - abs(s.way[0][1]) >= float(c["slip_way_m"]):
            S -= abs(s.way.popleft()[1])
        if S < 0.9 * float(c["slip_way_m"]):
            return False

        def lost(way):                                          # share of the wheels' way that the rover did not drive, and its scatter
            a, b, e = (sum(q) for q in zip(*((x if y >= 0 else -x, abs(y), z * z) for x, y, z, _ in way)))
            return 1.0 - a / max(b, 1e-6), math.sqrt(e) / max(b, 1e-6)
        way, run, k = list(s.way), 0.0, 0
        while run < 0.5 * S:
            run, k = run + abs(way[k][1]), k + 1
        was, tol, (r, e) = s.slips, float(c["slip_tol"]) * (0.5 if s.slips else 1.0), lost(way)
        # in both halves of the way: a few wrong pictures in front of a wall are over before that
        s.slips = r > tol + e and (was or min(lost(way[:k])[0], lost(way[k:] or way)[0]) > 0.5 * tol)
        if s.slips and not was:                                 # the way on which it was found out was too long as well
            lim = float(c["slip_catch_up_m"])
            s.late = min(max(sum(q[0] - q[1] for q in list(s.way)[:-1] if not q[3]), -lim), lim)
        return s.slips

    def _grow(self):
        """The process noise of all steps since the last measurement into P."""
        a, qk, qv, qt = self._w
        F = np.array([1.0, a, a, a])
        self.P = self.P * F[:, None] * F[None, :] + np.diag([qk, qv, qv, qt])
        self.P[0, 0] = min(self.P[0, 0], 1.0)
        self._w = [1.0, 0.0, 0.0, 0.0]

    def _go_on(self):
        self.stands = False
        self.x[:] = 1.0, 0.0, 0.0, 0.0

    def _standstill(self, m, t_now):
        """The camera compared a whole picture with an earlier one and nothing moved (vo.GroundVO._standing). Taken only when the base claims a way that must have shown."""
        q = m.get("still")
        a, b = (self._at(q["t0"]), self._at(q["t"])) if q else (None, None)
        if a is None or b is None or not (self.stands or abs(b[1] - a[1]) >= float(q["need_m"])):
            if self.stands and not q:
                self._go_on()
            return False
        way = a[3], a[4]
        for e in self.buf:                                      # nothing driven since the earlier picture
            if e[0] > q["t0"]:
                e[3], e[4] = way
        self.stands, self.x[:], self.fresh_t = True, 0.0, t_now
        return True

    def _measure(self, name, m, t_now, imu_yaw):
        s, c = self.src[name], self.c
        n_need, tol0 = int(c["ratio_min_n"]), float(c["ratio_tol"])
        base_ok = self.base == "enc" and self.base_ok
        t0, t1 = float(m.get("t_prev") or 0.0), float(m.get("t") or 0.0)
        if t1 <= s.t:
            return
        s.t, s.ok, s.reason = t1, bool(m.get("ok")), str(m.get("reason") or "")
        if name == "front" and self._standstill(m, t_now):
            s.ok, s.reason = False, "the picture stands still: the wheels turn on the spot"
            return None
        if not s.ok or not all(math.isfinite(float(m[k])) for k in ("dx", "dy", "dth")):
            s.ok = False
            return None
        dT = t1 - t0
        p0, p1 = self._at(t0), self._at(t1)
        if not 1e-3 < dT <= float(c["max_interval_s"]) or p0 is None or p1 is None:
            s.reason = "its time interval does not fit"
            return None
        dS, dTH = p1[1] - p0[1], p1[2] - p0[2]
        dx, dy, th = float(m["dx"]), float(m["dy"]), float(m["dth"])
        if imu_yaw:
            dTH = self._turn(t1) - self._turn(t0)
        if imu_yaw and m.get("cx") is not None:                 # keep the IMU's turn: solve the shift again for it (the features turn about their centre)
            cx, cy = float(m["cx"]), float(m["cy"])
            dx += (math.cos(th) - math.cos(dTH)) * cx - (math.sin(th) - math.sin(dTH)) * cy
            dy += (math.sin(th) - math.sin(dTH)) * cx + (math.cos(th) - math.cos(dTH)) * cy
        h = 0.5 * (dTH if imu_yaw else th)                      # chord -> way along / across the arc
        k = math.sin(h) / h if abs(h) > 1e-6 else 1.0
        D, Lat = (math.cos(h) * dx + math.sin(h) * dy) / k, (-math.sin(h) * dx + math.cos(h) * dy) / k
        s.speed, s.t_ok = D / dT, t1
        s.inliers, s.sigma, s.quality = int(m.get("inliers") or 0), float(m["sx"]), float(m.get("quality", 1.0))
        s.n_seen += 1                                           # few or many features: compared with what this camera usually has on this floor
        s.usual += max(1.0 / s.n_seen, 0.005) * (s.inliers - s.usual)
        few = min(s.inliers / min(max(s.usual, 25.0), float(c["quality_inliers"])), 1.0) if s.name != "lidar" else 1.0
        s.quality *= few
        s.view = float(m.get("view", 1.0)) * (min(s.inliers / float(c["quality_inliers"]), 1.0) if s.name != "lidar" else 1.0)
        if s.quality < float(c["quality_min"]):
            s.ok, s.reason, s.t_ok = False, f"not usable here: {s.inliers} features, badly spread or turning", -math.inf
            return None
        s.total += abs(D)
        if abs(dS) > float(c["ratio_min_m"]) and abs(dTH) / dT < 0.3:
            s.ratios.append(D / dS)
        s.mode, s.ground = str(m.get("mode") or ""), "slope" if m.get("slope") else "level"
        if s.mode == "depth" and base_ok and s.ground == "level" and abs(dS) > float(c["ratio_min_m"]) and abs(dTH) / dT < 0.3:
            s.level_way = (s.level_way[0] + math.copysign(D, D * dS), s.level_way[1] + abs(dS))
        if s.mode == "depth" and base_ok and abs(dS) > float(c["ratio_min_m"]):      # believed on this kind of ground once it has agreed with sound wheels there
            q = s.proof.setdefault(s.ground, collections.deque(maxlen=n_need))
            q.append(D / dS)
            if s.ground not in s.proven and len(q) == n_need and abs(float(np.median(q)) - 1.0) < tol0:
                s.proven.add(s.ground)
                self.log(f"odometry: the {NAMES[s.name]} (depth) agrees with the wheels on {'a slope' if s.ground == 'slope' else 'level ground'}: used there", "INFO", "ekf")
        self._judge(s, base_ok)
        if s.dropped or not s.trusted:
            return None
        if s.mode == "depth" and base_ok and s.ground not in s.proven and abs(dS) > float(c["ratio_min_m"]):
            s.reason = "being checked against the wheels on this ground"
            return None
        self._grow()
        if base_ok:
            # Sound wheels win ties: a source that agrees with them only confirms them (its own few per cent of bias must not move a good odometry).
            # It corrects once the difference has lasted: the wheels slip, or the rover slides.
            s.recent.append((D, dS))
            s.sides.append((Lat, dT))
            sD, sS, sL, sT = (sum(q) for z in (s.recent, s.sides) for q in zip(*z))
            way = float(c["agree_way_m"])
            turning = abs(dTH) / dT > 0.3                        # a turning picture is the worst witness
            if abs(sS) >= way:
                differs = abs(sD / sS - 1.0) >= float(c["agree_tol"]) * (2.0 if turning else 1.0)
            else:                                               # the wheels (nearly) stand: a rover that moves all the same is sliding
                differs = abs(sD - sS) >= 0.5 * way
            slips = self._slips(s, D, dS, float(m["sx"]))        # a slip of a few per cent is seen only over a longer way
            if not differs and not slips:
                D = dS
            else:
                s.weights.append(s.quality)
                alone = not any(q is not s and not q.dropped and t1 - q.t_used < 1.0 and q.ratio is not None and abs(q.ratio - sD / sS if abs(sS) > 1e-9 else 9.0) < tol0
                                for q in self.src.values())
                creeping = not slips and abs(sS) > 0.2 * way and 0.02 < abs(dS) / dT < float(c["creep_mps"]) and sD / sS < 0.6
                if (not slips and float(np.mean(s.weights)) < float(c["quality_overrule"])) or (creeping and alone):
                    # Too weak a witness against sound wheels (few features on a smooth wall while turning; "standing" at a crawl). Really spinning wheels are
                    # found by the slower check of the core (_wheelspin), which goes on because this answer does not count as a look.
                    s.reason = "too weak a witness against the wheels here"
                    return None
                if s.way and s.way[-1][0] == D:
                    s.way[-1][3] = True                         # this answer corrects the way by itself: nothing to catch up later
            if abs(sL) < 0.4 * way or abs(sL) / sT < float(c["agree_side_mps"]):
                Lat = 0.0
        elif s.mode != "depth" and s.name != "lidar" and abs(dS) > float(c["ratio_min_m"]):
            # No sound wheels to compare with: a flat-floor picture that says "standing" while the rover is told to drive must say so ratio_min_n times in a
            # row. Two answers of tracking noise on a plain floor had stopped the position for 1.5 m of driving (tests/test_sim_missions.py).
            s.stand_n = s.stand_n + 1 if D / dS < 0.4 else 0
            if 0 < s.stand_n < n_need:
                s.reason = "says the rover stands: waiting for more of the same"
                return None
        H = np.array([[dS, dT, 0.0, 0.0], [0.0, 0.0, dT, 0.0], [0.0, 0.0, 0.0, dT]])
        z = np.array([D, Lat, th - dTH])
        R = np.diag([float(m["sx"]) ** 2, float(m["sy"]) ** 2, float(m["sth"]) ** 2])
        rows = [0, 1] if imu_yaw else [0, 1, 2]
        H, z, R = H[rows], z[rows], R[np.ix_(rows, rows)]
        y = z - H @ self.x
        Sg = H @ self.P @ H.T + R
        d2 = float(y @ np.linalg.solve(Sg, y))
        if d2 > float(c["gate_chi2"]):
            s.rejected += 1
            if s.rejected < int(c["reject_n"]):
                return None
            self.P += np.diag([0.25, 0.04, 0.04, 0.04])         # the same answer again and again, and it is not the odd one out (_judge): the world changed
            Sg = H @ self.P @ H.T + R
        s.rejected = 0
        V = H @ self.P @ H.T
        share = [float(V[i, i] / (V[i, i] + R[i, i])) for i in (0, 1)]
        e = (D - (p1[3] - p0[3]), Lat - (p1[4] - p0[4]))
        s.bias = [0.7 * b + 0.3 * min(max(q / math.sqrt(R[i, i] + 1e-12), -3.0), 3.0) for i, (b, q) in enumerate(zip(s.bias, e))]
        K = self.P @ H.T @ np.linalg.inv(Sg)
        old = self.x.copy()
        self.x = self.x + K @ y
        self.x[0] = min(max(self.x[0], 0.0), float(c["max_slip_factor"]) if base_ok else 4.0)      # wheels never count much less than the rover drives
        self.x[1:3] = np.clip(self.x[1:3], -0.6, 0.6)
        A = np.eye(4) - K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T
        self.fresh_t = t_now
        d = self.x - old
        after = (self.S - p1[1], t_now - t1)                    # what was driven since the picture: the better state for that part
        self._shift(t1, t_now, (d[0] * after[0] + d[1] * after[1], d[2] * after[1], 0.0 if imu_yaw else d[3] * after[1])) if after[1] > 1e-3 else None
        # the way inside the interval: this source nearly alone, or half and half where another one has already corrected it
        done = max([min(q.t_used, t1) - t0 for q in self.src.values() if q is not s] or [0.0])
        o = min(max(done / dT, 0.0), 1.0)
        # How much of the difference is taken over: the filter's share while the differences scatter around zero (one picture is no better than the wheels),
        # nearly all of it once they keep the same sign (the wheels slip, or the rover slides)
        g = [k + (0.95 - k) * min(max((abs(b) - 0.6) / 0.6, 0.0), 1.0) for k, b in zip(share, s.bias)]
        g = [q * (1.0 - 0.45 * o) for q in g]
        lim = float(c["max_step_m"])
        self._shift(t0, t1, (min(max(g[0] * (D - (p1[3] - p0[3])), -lim), lim), min(max(g[1] * (Lat - (p1[4] - p0[4])), -lim), lim),
                             0.0 if imu_yaw else 0.5 * g[1] * (th - (p1[5] - p0[5]))))
        if base_ok and s.late:
            self._shift(t0, t1, (s.late, 0.0, 0.0))
            s.late = 0.0
        s.t_used = t1

    # ---------------------------------------------------------------- who is the odd one out
    def _judge(self, s, base_ok=False):
        c, need, tol = self.c, int(self.c["ratio_min_n"]), float(self.c["ratio_tol"])
        r = s.ratio
        if not s.trusted:
            if len(s.ratios) >= 2 * need and r is not None and abs(r - 1.0) < tol:
                s.trusted = True
                self.log(f"odometry: the {NAMES[s.name]} agrees with the {self.base} distance (x{r:.2f}): used", "INFO", "ekf")
            elif len(s.ratios) >= 2 * need:
                s.reason = f"measures x{r:.2f} of the {self.base} distance: check its height, tilt and field of view"
        live = [q for q in self.src.values() if len(q.ratios) >= need and s.t - q.t_ok < 2.0]
        if s not in live:
            return
        if s.mode == "depth":                                   # 3D points are not outvoted by a flat-floor picture
            live = [q for q in live if q.mode == "depth" or q.name == "lidar"]
        others = [q.ratio for q in live if q is not s and not q.dropped]
        unsound = s.name == "lidar" and not base_ok             # an IMU / command distance (no sound wheels) is no witness against the LiDAR
        if unsound and len(others) < 2:
            s.dropped = False
            return
        if base_ok and s.mode != "depth" and abs(r - 1.0) > tol:
            twin = [q for q in live if q is not s and abs(r - q.ratio) < tol * max(abs(q.ratio), 0.3) and abs(q.ratio - 1.0) > tol]
            if twin:                                            # two independent sources measure the same slip: that is a slip
                for q in (s, *twin):
                    q.dropped = False
            elif not s.dropped:
                # one floor picture against sound wheels: the wheels win. The floor model is wrong more often than the wheels slip
                s.dropped, s.good = True, 0
                if s.t - s.t_said > 10.0:
                    s.t_said = s.t
                    self.log(f"odometry: the {NAMES[s.name]} is NOT used: it measures x{r:.2f} of the wheel distance and nothing else confirms that", "WARN", "ekf")
            return
        if not others:
            if s.dropped and abs(r - 1.0) < tol:
                s.good += 1
                s.dropped = s.good < need
            return
        med = float(np.median(others + [r] + ([] if unsound else [1.0])))
        far = abs(r - med) > tol * max(abs(med), 0.3) and all(abs(r - o) > tol * max(abs(o), 0.3) for o in others)
        worst = far and all(abs(r - med) >= abs(o - med) for o in others)
        if worst and not s.dropped:
            s.dropped, s.good = True, 0
            self.log(f"odometry: the {NAMES[s.name]} is NOT used: it measures x{r:.2f} of the {self.base} distance, the others x{float(np.median(others)):.2f}", "WARN", "ekf")
        elif s.dropped:
            s.good = 0 if far else s.good + 1
            if s.good >= need:
                s.dropped = False
                self.log(f"odometry: the {NAMES[s.name]} agrees with the others again: used", "INFO", "ekf")

    # ---------------------------------------------------------------- display
    def problems(self):
        return [f"odometry: the {NAMES[s.name]} is not used: x{s.ratio:.2f} of the {self.base} distance" for s in self.src.values() if s.dropped and s.ratio is not None]

    def status(self, t):
        out = {}
        for n, s in self.src.items():
            if s.t < 0 and s.t_ok < 0:
                continue
            live = t - s.t_ok < 1.0
            out[n] = dict(ok=bool(live), speed=round(s.speed, 3) if live else None, used=bool(live and s.trusted and not s.dropped),
                          inl=s.inliers, sigma_mm=None if s.sigma is None else round(1000.0 * s.sigma, 1), quality=None if s.quality is None else round(s.quality, 2),
                          ratio=None if s.ratio is None else round(s.ratio, 2),
                          state=("not used: disagrees with the others" if s.dropped else s.reason if not live else "being checked against the wheels" if not s.trusted else ("used (depth)" if s.mode == "depth" else "used (floor)")))
        return dict(base=self.base, slip=round(float(self.x[0]), 2), extra_mps=round(float(self.x[1]), 3), side_mps=round(float(self.x[2]), 3), side_total_m=round(self.dl_total, 2),
                    visual=bool(t - self.fresh_t <= float(self.c["hold_s"])), sources=out)


class WayDriven:
    """Metres driven, forward and back. A move against the last direction counts (in full) only once it is longer than min_m: the cameras correct the way back and forth by
    millimetres many times a second, and added up as |step| that was 19 % more way than driven while the position itself was right (Webots easy 3, realistic, 2026-12-25)."""

    def __init__(self, min_m):
        self.min_m, self.total, self.x, self.end, self.dir = float(min_m), 0.0, 0.0, 0.0, 0

    def step(self, ds):
        self.x += float(ds)
        d = self.x - self.end                                   # end = the farthest point in the direction of travel
        if d * self.dir > 0.0 or abs(d) > self.min_m:
            self.total, self.end, self.dir = self.total + abs(d), self.x, 1 if d > 0 else -1
        return self.total


def vo_measurement(v, c, tilt_deg=0.0, d_tilt_deg=0.0):
    """GroundVO.last -> measurement: the error falls with the number of features that agree and grows with the distance (mount angles, uneven ground)."""
    if v is None or v.get("t") is None:
        return None
    n = max(int(v.get("inliers") or 0), 1)
    w = abs(float(v["dth"])) / max(float(v["t"]) - float(v.get("t_prev") or v["t"]), 1e-2)
    good = 1.0 / (1.0 + (w / float(c["quality_turn"])) ** 2)
    if v.get("cells") is not None:
        good *= min(v["cells"] / float(c["quality_cells"]), 1.0) * min(v["spread"] / float(c["quality_spread_m"]), 1.0)
    view = good                                                 # noise averages out over many answers, a bad view does not
    if v.get("rms") is not None:
        good /= max(1.0, float(v["rms"]) / 0.02)
    f = 1.0 / max(float(v.get("ratio") or 0.0), 0.3)
    s0 = float(c["sigma_floor_m"]) * f * math.sqrt(40.0 / min(max(n, 10), 160))
    rel = float(c["sigma_rel"])
    if v.get("mode") != "depth":                                # the floor model: every degree of tilt and every change of it makes it worse
        rel += float(c["sigma_rel_per_deg"]) * tilt_deg
        s0 += 0.6 * math.radians(d_tilt_deg)
    else:                                                       # measured on rendered hills: 4-6 mm along, 4-13 mm sideways per picture
        s0 = max(s0, float(c["sigma_depth_m"]))
    s0 /= math.sqrt(max(good, 0.05))
    return dict(v, quality=good, view=view, slope=tilt_deg > float(c["level_deg"]), sx=math.hypot(s0, rel * float(v["dx"])), sy=2.0 * math.hypot(s0, rel * float(v["dx"]) * 0.5),
                sth=0.004 * f + 0.05 * abs(float(v["dth"])))


class LidarOdom:
    """Motion between LiDAR scans: point-to-line ICP against a keyframe scan (a new keyframe every key_m / key_deg, so the error does not add up scan by scan)."""

    def __init__(self, c):
        self.c, self.key, self.nrm, self.pose, self.t = c, None, None, np.zeros(3), None

    @staticmethod
    def _normals(P):
        """Unit normal per point from its two neighbours in the sweep; nan at gaps."""
        a, b = np.roll(P, 1, 0), np.roll(P, -1, 0)
        d = b - a
        L = np.hypot(d[:, 0], d[:, 1])
        ok = (np.hypot(*(P - a).T) < 0.25) & (np.hypot(*(b - P).T) < 0.25) & (L > 1e-3)
        n = np.full(P.shape, np.nan)
        n[ok] = np.column_stack([-d[ok, 1], d[ok, 0]]) / L[ok, None]
        return n

    def _prep(self, xy):
        r = np.hypot(xy[:, 0], xy[:, 1])
        P = xy[(r > 0.35) & (r < 9.0)]
        P = P[np.argsort(np.arctan2(P[:, 1], P[:, 0]))]
        return P[::max(1, len(P) // 240)]

    def update(self, xy, t, guess):
        """xy: scan in the robot frame, guess: (dx, dy, dth) the base moved since the last scan. Returns a measurement or None (first scan)."""
        out = dict(ok=False, dx=0.0, dy=0.0, dth=0.0, sx=1.0, sy=1.0, sth=1.0, t_prev=self.t, t=t, reason="")
        P = self._prep(np.asarray(xy, float))
        first = self.key is None or self.t is None or t - self.t > 0.6 or len(P) < 40
        if first:
            self.key, self.nrm, self.pose, self.t = (P, self._normals(P), np.zeros(3), t) if len(P) >= 40 else (None, None, np.zeros(3), None)
            return None
        c0, s0 = math.cos(self.pose[2]), math.sin(self.pose[2])
        p = np.array([self.pose[0] + c0 * guess[0] - s0 * guess[1], self.pose[1] + s0 * guess[0] + c0 * guess[1], self.pose[2] + guess[2]])
        N = np.eye(3)
        for i in range(12):
            c, s = math.cos(p[2]), math.sin(p[2])
            Q = np.column_stack([p[0] + c * P[:, 0] - s * P[:, 1], p[1] + s * P[:, 0] + c * P[:, 1]])
            D = ((Q[:, None, :] - self.key[None, :, :]) ** 2).sum(2)
            j = D.argmin(1)
            n = self.nrm[j]
            ok = (D[np.arange(len(Q)), j] < (0.30 if i < 4 else 0.12) ** 2) & np.isfinite(n[:, 0])
            if ok.sum() < 30:
                break
            q, n, e = Q[ok], n[ok], ((self.key[j[ok]] - Q[ok]) * n[ok]).sum(1)
            w = np.minimum(1.0, 0.03 / np.maximum(np.abs(e), 1e-6))
            J = np.column_stack([n[:, 0], n[:, 1], n[:, 1] * (q[:, 0] - p[0]) - n[:, 0] * (q[:, 1] - p[1])])
            N = (J * w[:, None]).T @ J
            d = np.linalg.solve(N + 1e-6 * np.eye(3), J.T @ (w * e))
            p = p + d
            if np.abs(d).max() < 1e-4:
                break
        share, rms = float(ok.mean()), float(np.sqrt((w * e ** 2).sum() / w.sum())) if ok.sum() >= 30 else 1.0
        a, self.t = self.pose, t
        if ok.sum() < 30 or share < 0.5 or rms > 0.04:
            out["reason"] = f"the scans do not fit ({100 * share:.0f} % of the points, {100 * rms:.0f} cm)"
            self.key, self.nrm, self.pose = P, self._normals(P), np.zeros(3)
            return out
        ca, sa = math.cos(a[2]), math.sin(a[2])
        gx, gy = p[0] - a[0], p[1] - a[1]
        cov = np.linalg.inv(N + 1e-6 * np.eye(3)) * max(rms, 0.01) ** 2 * 10.0      # / 10: neighbouring points are not independent
        Rb = np.array([[ca, sa], [-sa, ca]])
        cxy = Rb @ cov[:2, :2] @ Rb.T
        out.update(ok=True, dx=float(ca * gx + sa * gy), dy=float(-sa * gx + ca * gy), dth=float(p[2] - a[2]), reason="ok",
                   sx=math.sqrt(cxy[0, 0]) + 0.004, sy=math.sqrt(cxy[1, 1]) + 0.004, sth=math.sqrt(cov[2, 2]) + 0.002)
        self.pose = p
        if math.hypot(p[0], p[1]) > float(self.c["key_m"]) or abs(p[2]) > math.radians(float(self.c["key_deg"])):
            self.key, self.nrm, self.pose = P, self._normals(P), np.zeros(3)
        return out
