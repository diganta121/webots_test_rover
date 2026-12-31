"""How wrong the pose may be, honestly. The filter's own covariance treats every step's error as independent, so it stays at a few
centimetres while a wrong distance scale or heading offset carries the rover metres away between tags. This adds those SYSTEMATIC parts:
they grow with the distance from the last tag fix and are cleared by the next one. Also learns the distance scale from tag fixes."""
import math

import numpy as np

SCALE_STD = {"enc": 0.05, "vio": 0.06, "vo": 0.08, "imu": 0.20, "cmd": 0.25}       # 1-sigma distance scale error of each odometry source
FLOOR_STD = 0.04                                                                    # never better than this: tag placement, camera mount, delays (m)
SLOPE_MIN, SLIDE_M_PER_RAD = math.radians(3.0), 0.9                                   # turning on a slope: 1-sigma slide per radian = 0.9 m x sin(tilt)
YAW_STD = 0.035                                                                     # heading offset left after the tag fixes (rad)
SHORT_M, SHORT_STEP = 2.0, 0.08     # one tag-to-tag stretch under 2 m changes the scale by 0.08 at most: 20 cm of fix error is 20 % of 1 m. CALIBRATE


class PoseError:
    def __init__(self, start_sigma=0.0):
        self.S = np.zeros((2, 2))
        self.floor = FLOOR_STD          # the part no averaging removes; from a far tag more than from a near one
        self.D = np.zeros(2)            # displacement since the last fix, per axis (world)
        self.leg = np.zeros(2)          # displacement since the last TAG fix (world)
        self._wall_ref = None           # (filtered position, sigma) at _ref: where a stretch measured by a wall starts
        self._wall_e = None             # the scale before the first wall of this stretch
        self.scale = {}                 # source -> [scale, variance]
        self._ref = None                # (fix xy, odometry xy, source) the next scale measurement starts from
        self.odo = np.zeros(2)          # unscaled odometry position (world)
        self.src = "cmd"
        self.slide = 0.0                # possible slide downhill while turning, since the last tag fix (m)
        self.spin = 0.0                 # possible slide by turning at all, since the last tag fix (m)
        self.lost = 0.0                 # wheel travel that was slip, since the last tag fix (m)
        self._by = {}                   # source -> distance driven since the last scale measurement started
        self._wall_d = 0.0              # distance over which the last wall measured the scale
        self.measured = {}              # source -> number of scale measurements
        self._hv, self._ht = None, 0.0  # heading offset: variance and time of the last sighting

    def heading_gain(self, t, sigma, drift_rad_s, first=False):
        """Weight (0..1) of one tag heading in the IMU heading offset. Every sighting counts by its noise, so one bad last look before the
        rover drives away from the tags no longer sets the heading of the whole leg. Frames in a row see the same error: sigma x 2.5."""
        r = (2.5 * sigma) ** 2
        if first or self._hv is None:
            self._hv, self._ht = (0.07 ** 2 if not first else sigma ** 2 + 0.05 ** 2), t
            if first:
                return 1.0
        dt = max(t - self._ht, 0.0)
        self._hv, self._ht = min(self._hv + (max(drift_rad_s, 5e-5) * dt) ** 2 + 2e-6 * dt, 0.2 ** 2), t
        k = self._hv / (self._hv + r)
        self._hv *= 1.0 - k
        return k

    def heading_share(self, sigma):
        """Share (0..1) of one tag's own angle in the heading a position fix is computed with; the rest is the averaged heading."""
        hv = (0.2 ** 2 if self._hv is None else self._hv) + 0.01 ** 2
        return hv / (hv + (2.0 * sigma) ** 2)

    def get(self, src):
        return self.scale.setdefault(src, [1.0, SCALE_STD.get(src, 0.25) ** 2])

    def factor(self, src):
        return self.get(src)[0]

    def moved(self, dx, dy, src):
        """One odometry step in the world frame, already multiplied by factor(src)."""
        s, var = self.get(src)
        self.src = src
        self._by[src] = self._by.get(src, 0.0) + abs(float(np.hypot(dx, dy)))
        self.D += (dx, dy)
        self.leg += (dx, dy)
        self.odo += (dx / s, dy / s)
        d = float(np.hypot(*self.D))
        if d > 1e-6:
            u = self.D / d
            grow = max(float(u @ (dx, dy)), 0.0)                # only while getting farther from the last fix; never shrinks on its own
            n = np.array([-u[1], u[0]])
            self.S += 2.0 * d * grow * (max(var, 0.03 ** 2) * np.outer(u, u) + YAW_STD ** 2 * np.outer(n, n))

    def slipped(self, yaw, d):
        """The wheels turned `d` m further than the rover moved (measured by the camera). How much of it was real is only roughly known:
        half of it goes into the error along the heading, until the next fix."""
        a = self.lost
        self.lost += abs(d)
        u = np.array([math.cos(yaw), math.sin(yaw)])
        self.S += 0.25 * (self.lost ** 2 - a ** 2) * np.outer(u, u)

    def pulled(self, d):
        """A match with the map drawn on the way moved the pose by d (m). That map is no better than the pose it was drawn with: the drive or the
        match was wrong by about that much, until a tag or a wall says which (Webots, hilly: 0.35 m to the wrong place while the filter got surer)."""
        self.S += np.outer(d[:2], d[:2])

    def slid(self, turn, tilt):
        """A tracked rover that turns on a slope slides downhill, and no wheel measures it. Webots, 2026-12-23, 10 turns on 3-17 deg: 0.1-0.2 m per
        radian; 75 turns on flat ground: 0. Seen: 0.7 m off within 4 s while the ellipse said 0.05 m, so the walls and tags that would have
        corrected it were refused. Until the next fix; all of it one way (the slope stays)."""
        if tilt < SLOPE_MIN:
            return
        a = self.slide
        self.slide += SLIDE_M_PER_RAD * math.sin(min(tilt, 0.6)) * abs(turn)
        self.S += (self.slide ** 2 - a ** 2) * np.eye(2)

    def turned(self, dth, m_per_rad):
        """A skid-steer turn does not go exactly round the point we think it does: the possible sideways slide adds up with the turning, until the next fix."""
        a = self.spin
        self.spin += m_per_rad * abs(dth)
        self.S += (self.spin ** 2 - a ** 2) * np.eye(2)

    def tag_fix(self, x, y, sigma, rng=0.0, pose=None):
        """An accepted fix: clears the systematic part and, over at least 1 m between two fixes, measures the distance scale.
        pose: the filter's position after this fix."""
        self.S[:], self.D[:], self.leg[:], self.lost, self.slide, self.spin = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        self.floor = max(FLOOR_STD, 0.022 * rng)                # 5 m away: 11 cm, the same in every frame (tag angle, camera mounting)
        p = np.array([x, y], float)
        if self._ref is None:
            self._ref = (p, self.odo.copy())
            self._start_wall(p, sigma, pose)
            return
        d_odo = float(np.hypot(*(self.odo - self._ref[1])))
        if d_odo < 1.0 and sum(self._by.values()) < 3.0:        # still near the last start point (or, after a loop, back at it: start anew)
            return
        if d_odo >= 1.0:
            self._learn(float(np.hypot(*(p - self._ref[0]))) / d_odo, (2.0 * max(sigma, 0.04) ** 2 + (0.03 * sum(self._by.values())) ** 2) / d_odo ** 2 + 0.02 ** 2,     # out and back: little left of a long drive
                        SHORT_STEP if d_odo < SHORT_M else math.inf)
        self._ref, self._by, self._wall_d = (p, self.odo.copy()), {}, 0.0
        self._start_wall(p, sigma, pose)

    def _start_wall(self, p, sigma, pose):
        self._wall_ref, self._wall_e = (p if pose is None else np.array(pose[:2], float), float(sigma)), None

    def _learn(self, z, r, step=math.inf):
        """One measured true / odometry distance ratio with variance r. Only when one source drove (nearly) the whole stretch.
        step: the most the scale may change by it."""
        total = sum(self._by.values())
        src = max(self._by, key=self._by.get) if self._by else None
        if src is None or self._by[src] < 0.9 * total or not 0.4 < z < 2.2:
            return
        e = self.get(src)
        prior = e[1] if src in self.measured else max(e[1], 0.15 ** 2)      # nobody has measured this rover's wheels yet: believe the first real measurement
        k = prior / (prior + r)
        if k * abs(z - e[0]) > step:
            k = step / abs(z - e[0])        # also leaves the variance open, so the next stretches can confirm or take back
        e[0], e[1] = min(max(e[0] + k * (z - e[0]), 0.5), 2.0), (1.0 - k) * prior + 1e-5
        self.measured[src] = self.measured.get(src, 0) + 1

    def wall_fix(self, axis, val, sigma):
        """A coordinate measured from an arena wall: clears the systematic error on that axis and measures the distance scale of the leg."""
        self.S[axis, :] = self.S[:, axis] = 0.0
        self.D[axis] = 0.0
        if self._ref is None:
            return
        d = float(self.odo[axis] - self._ref[1][axis])
        if abs(d) > max(2.0, 1.3 * self._wall_d) and abs(d) > 0.8 * float(np.hypot(*(self.odo - self._ref[1]))):
            # The start is the filtered position, not one raw fix: from 5-7 m, 10 % of those are over 0.6 m off (Webots, 2026-12-23), and one made
            # right wheels "0.83 x". All walls of this stretch share its error, so a longer stretch replaces the shorter one, it does not add to it.
            p0, s0 = self._wall_ref
            src = max(self._by, key=self._by.get) if self._by else None
            if self._wall_e is not None and self._wall_e[0] == src:
                self.get(src)[:] = self._wall_e[1]
                if not self._wall_e[2]:                          # not measured before this stretch: believe the longer one as a first one again
                    self.measured.pop(src, None)
            elif src is not None:
                self._wall_e = (src, list(self.get(src)), self.measured.get(src, 0))
            self._learn((val - float(p0[axis])) / d, (max(sigma, 0.06) ** 2 + max(s0, 0.06) ** 2) / d ** 2 + 0.02 ** 2)
            self._wall_d = abs(d)

    def swing(self, turn):
        """The heading turned out wrong by `turn` (rad): how far that moves the end of the leg driven since the last tag."""
        c, s = math.cos(turn), math.sin(turn)
        new = np.array([c * self.leg[0] - s * self.leg[1], s * self.leg[0] + c * self.leg[1]])
        d, self.leg = new - self.leg, new
        return d

    def along(self):
        """S without the part a wrong heading makes: the pose filter carries that itself when the tags correct position and heading together."""
        d = float(np.hypot(*self.D))
        if d < 1e-6:
            return self.S.copy()
        n = np.array([-self.D[1], self.D[0]]) / d
        return self.S - min(float(n @ self.S @ n), (YAW_STD * d) ** 2) * np.outer(n, n)

    def cov(self, ekf):
        return np.asarray(ekf.P)[:2, :2] + self.S + self.floor ** 2 * np.eye(2)

    def std(self, ekf):
        return math.sqrt(max(float(np.trace(self.cov(ekf))), 0.0)) if ekf.initialised else math.inf

    def ellipse(self, ekf, green_m=0.4, amber_m=0.9):
        """The 95 % error ellipse for the displays: semi-axes a >= b (m), angle th of the a-axis (rad, world frame), level green / amber / red."""
        if not ekf.initialised:
            return None
        val, vec = np.linalg.eigh(self.cov(ekf))
        a, b = 2.448 * math.sqrt(max(val[1], 0.0)), 2.448 * math.sqrt(max(val[0], 0.0))
        if not (math.isfinite(a) and math.isfinite(b)):
            return None
        return dict(a=round(a, 3), b=round(b, 3), th=round(math.atan2(vec[1, 1], vec[0, 1]), 3),
                    level="green" if a <= green_m else "amber" if a <= amber_m else "red")


class DrawnWith:
    """How sure the position was when each part of the map was drawn. A scan that fits a map drawn with a position 20 cm off is no proof that the position is
    good to 2 cm (test bot in the simulator, 2026-12-28: 4885 matches in a row against its own drifted map, "+-1 cm", 18 cm off)."""

    CELL = 0.5                          # m

    def __init__(self):
        self.v, self.grid = {}, None    # (ix, iy) -> least position variance (one axis, m^2) any scan had that hit there

    def _keys(self, pose, xy):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        k = np.floor(np.column_stack([pose[0] + c * xy[:, 0] - s * xy[:, 1], pose[1] + s * xy[:, 0] + c * xy[:, 1]]) / self.CELL).astype(int)
        return np.unique(k, axis=0, return_counts=True)

    def drawn(self, grid, pose, xy, var):
        if grid is not self.grid:                                   # wiped or built anew: nothing is known about it
            self.v, self.grid = {}, grid
        for k in map(tuple, self._keys(pose, xy)[0]):
            self.v[k] = min(self.v.get(k, math.inf), var)

    def var(self, grid, pose, xy, now):
        """The variance of the map this scan was compared with; `now` (that of the position now) where nothing was drawn before."""
        if len(xy) == 0 or grid is not self.grid:
            return now
        k, n = self._keys(pose, xy)
        return float(np.average([self.v.get(tuple(q), now) for q in k], weights=n))
