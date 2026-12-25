"""Lanes: ground this rover has already driven in this run (owner 2026-12-25, `lanes:` in robot.yaml).

Two separate records, because they answer two different questions:

1. WHERE DO I DRIVE FASTER NEXT TIME? (`mask`, arena frame, for the route planner and the speed cap)
   Every step driven level, without wheel slip and without a jam goes into `pending`. It becomes a lane only when a tag has confirmed the position: the
   correction is shared out over the stretch driven since the last tag (the error grew along the way). A correction above `max_fix_m` = nobody knows where that
   stretch was: it is dropped. On a lane the ground counts one grade easier (hard -> medium, medium / unknown -> easy) and costs a little less, so the route
   settles on it. Rocks, craters, too steep ground and blocked cells stay what they are, also on a lane.

2. HOW FAR MAY I REVERSE? (`behind`, odometry frame, for the safety supervisor and the way out of a blocked spot)
   The rover sees little behind it. It may reverse up to `reverse_max_m` (2 m) as long as the whole width of its tail stays on ground its own body covered a short
   time ago. This record never uses the arena position: a wrong position or a tag correction cannot move it. Everything the sensors see behind still stops it.

Pure Python and numpy: no clock, no threads."""
import collections
import math

import numpy as np

from .mathutil import wrap

DEFAULTS = dict(enabled=False, half_m=0.18, max_tilt_deg=8.0, max_std_m=0.15, max_fix_m=0.6, bonus=0.2, speed=True,
                reverse_max_m=2.0, back_m=1.0, back_far_m=2.0, back_mps=0.2, track_m=8.0, track_s=180.0, tol_m=0.05, cover_min=0.97)
STEP_M = 0.05


def settings(cfg):
    return {**DEFAULTS, **(cfg.get("lanes") or {})}


class Lanes:
    def __init__(self, cfg):
        self.c = settings(cfg)
        rb = cfg["robot"]
        self.hl, self.hw = 0.5 * float(rb["length_m"]), 0.5 * float(rb["width_m"])
        self.track = collections.deque()              # (x, y, yaw, way, t) odometry frame: where the body stood
        self.way = 0.0
        self.pending = []                             # [(x, y, way, good)] arena frame, not confirmed by a tag yet
        self.lines = []                               # confirmed stretches [[(x, y), ...], ...], arena frame
        self.rev = 0
        self._mask = (None, None)
        self.dropped = 0
        self._back = None

    def clear(self):
        """New arena / the rover was carried."""
        self.track.clear()
        self.pending, self.lines = [], []
        self.rev += 1

    # ---------------------------------------------------------------- recording
    def add(self, t, odo, pose, good, moved=True):
        """Every control step. odo / pose: (x, y, yaw) in the odometry / arena frame (pose None = position unknown). good: level, no slip.
        moved False = jammed: the wheels say something, the body does not move."""
        if odo is None or not moved:
            return
        if self.track:
            lx, ly, lyaw, _, _ = self.track[-1]
            d = math.hypot(odo[0] - lx, odo[1] - ly)
            if d < STEP_M and abs(wrap(odo[2] - lyaw)) < 0.1:
                return
            self.way += d
        self.track.append((float(odo[0]), float(odo[1]), float(odo[2]), self.way, float(t)))
        while len(self.track) > 2 and (self.way - self.track[0][3] > self.c["track_m"] or t - self.track[0][4] > self.c["track_s"]):
            self.track.popleft()
        if pose is not None:
            self.pending.append((float(pose[0]), float(pose[1]), self.way, bool(good)))

    def tag_fix(self, pre, post, std):
        """A tag corrected the position from `pre` to `post`; std = what is left of the uncertainty (m)."""
        if not self.pending:
            return
        dx, dy = float(post[0]) - float(pre[0]), float(post[1]) - float(pre[1])
        jump = math.hypot(dx, dy)
        if jump > self.c["max_fix_m"]:
            self.dropped += len(self.pending)
            self.pending = []
            return
        w0, w1 = self.pending[0][2], self.pending[-1][2]
        share = lambda w: 1.0 if w1 - w0 < 1e-6 else (w - w0) / (w1 - w0)          # noqa: E731
        self.pending = [(x + dx * share(w), y + dy * share(w), w, g) for x, y, w, g in self.pending]
        if std > self.c["max_std_m"]:
            return                                    # corrected, but not sure enough yet: the next tag decides
        line = []
        for x, y, _, g in self.pending + [(0.0, 0.0, 0.0, False)]:
            if g:
                line.append((x, y))
            elif line:
                self._join(line)
                line = []
        self.pending = self.pending[-1:]              # the last point begins the next stretch
        self.rev += 1

    def _join(self, line):
        """A confirmed stretch; while tags are in view they come in pieces of two points, which belong to the line before."""
        if self.lines and math.dist(self.lines[-1][-1], line[0]) < 0.02:
            self.lines[-1] += line[1:]
        elif len(line) > 1:
            self.lines.append(line)

    # ---------------------------------------------------------------- 1. the lane map
    def mask(self, emap):
        """Cells of the floor map on a confirmed lane (bool). Kept until a lane or the grid changes."""
        key = (self.rev, emap.nx, emap.ny, float(emap.res), float(emap.ox), float(emap.oy))
        if self._mask[0] == key:
            return self._mask[1]
        import cv2
        off = np.ones((emap.ny, emap.nx), np.uint8)
        c = lambda p: (int((p[0] - emap.ox) / emap.res), int((p[1] - emap.oy) / emap.res))      # noqa: E731
        for ln in self.lines:
            for a, b in zip(ln[:-1], ln[1:]):
                if math.dist(a, b) < 0.4:
                    cv2.line(off, c(a), c(b), 0, 1)
        m = np.zeros(off.shape, bool) if off.all() else cv2.distanceTransform(off, cv2.DIST_L2, 5) * float(emap.res) <= self.c["half_m"]
        self._mask = (key, m)
        return m

    def length_m(self):
        return sum(math.dist(a, b) for ln in self.lines for a, b in zip(ln[:-1], ln[1:]))

    # ---------------------------------------------------------------- 2. reversing
    def behind(self, odo):
        """Metres the rover may reverse STRAIGHT back from here with its whole tail on its own track (0 .. reverse_max_m)."""
        far = float(self.c["reverse_max_m"])
        if odo is None or len(self.track) < 2 or far <= 0.0:
            return 0.0
        x0, y0, yaw = (float(v) for v in odo)
        T = np.array([(p[0], p[1], p[2]) for p in self.track])
        T = T[np.hypot(T[:, 0] - x0, T[:, 1] - y0) <= far + 2.0 * self.hl + self.hw]
        if not len(T):
            return 0.0
        d = np.arange(STEP_M, far + 1e-9, STEP_M)
        s = np.linspace(-self.hw, self.hw, 13)
        D, S = np.meshgrid(-(self.hl + d), s, indexing="ij")                              # the line of the tail after d metres
        X, Y = x0 + math.cos(yaw) * D - math.sin(yaw) * S, y0 + math.sin(yaw) * D + math.cos(yaw) * S
        dx, dy = X[..., None] - T[:, 0], Y[..., None] - T[:, 1]
        c, q, tol = np.cos(T[:, 2]), np.sin(T[:, 2]), float(self.c["tol_m"])
        on = ((np.abs(c * dx + q * dy) <= self.hl + tol) & (np.abs(-q * dx + c * dy) <= self.hw + tol)).any(axis=2)
        bad = np.nonzero(on.mean(axis=1) < float(self.c["cover_min"]))[0]
        return float(d[-1] if not len(bad) else (0.0 if bad[0] == 0 else d[bad[0] - 1]))

    def back_m(self, odo):
        """behind(odo), computed again only after a turn or 0.1 m; in between the answer shrinks by the way moved (never longer than the truth)."""
        if odo is None:
            return 0.0
        b = self._back
        if b is not None and b[2] == len(self.track) and abs(wrap(odo[2] - b[1][2])) < 0.02:
            m = math.hypot(odo[0] - b[1][0], odo[1] - b[1][1])
            if m < 0.1:
                return max(0.0, b[0] - m)
        self._back = (self.behind(odo), (float(odo[0]), float(odo[1]), float(odo[2])), len(self.track))
        return self._back[0]

    def status(self):
        return dict(length_m=round(self.length_m(), 1), waiting_m=round(self.pending[-1][2] - self.pending[0][2], 1) if self.pending else 0.0, dropped=self.dropped)


def easier(cls, lane):
    """The ground classes with every drivable lane cell one grade easier. Impassable cells are never touched."""
    from .terrain import classes as K
    out = np.array(cls, np.uint8)
    out[lane & ((cls == K.ROUGH) | (cls == K.UNKNOWN))] = K.SMOOTH
    out[lane & (cls == K.HARSH)] = K.ROUGH
    return out
