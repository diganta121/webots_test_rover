"""Jam detection and the ground the body itself has just driven over (docs/PLAN_ROCKS.md Task 2).

A rover that is stuck against a rock keeps its wheels turning: odometry, the commanded speed and the pose estimate say "moving", the world does
not move. `JamWatch` asks the depth camera instead: two depth pictures taken while the rover was COMMANDED to travel at least jam.min_cmd_m are
compared. The older picture is moved by 0 ... 250 % of the commanded travel (the turn comes from the IMU) and laid over the new one. When the
"stood still" hypotheses (up to jam.still_factor of the command) explain the new picture clearly better than every "moved" hypothesis, that is one
vote; jam.confirm votes in a row are an alarm. A picture that fits all hypotheses equally well (an empty flat floor) is undecided: no vote.
The command that counts is the one that REALLY went to the motors (after the safety supervisor), so a held rover is never a jam. Commanded
translation only: a pure pivot is not a jam here (the IMU measures turns).

`DrivenGround` is the union of the body outlines of the last jam.trail_m of the fused pose: floor the body has already covered. Retreating over it
is not driving blind. `retreat()` gives the turn radius of the reverse arc back along the trail, or None when it is not (nearly) all covered or a
known rock is in the way. Nothing here drives: recovery.py asks, the mission and the safety supervisor move.
"""
import math
from collections import deque

import numpy as np

HYPOTHESES = (0.0, 0.125, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 2.5)    # share of the commanded travel the picture is moved by
CLIP_M = 0.3                      # one pixel counts at most this much (a wall edge or a hole must not decide alone)
FLOOR_TOL_M = 0.05                # points this close to the floor plane (by the camera mount) are floor: they fit every hypothesis alike and are left out
FIT_MAX_M = 0.025                 # the winning hypothesis must itself fit the new picture this well (mean error, m); a long turn between the pictures does not
MIN_GAIN_M = 0.01                 # the fitting hypothesis must be this much better (mean error, m): below this the picture says nothing
SNAP_EVERY_S = 0.4                # pictures closer than this are not stored (and do not vote): confirm counts distinct looks
OUTLINE_STEP_M = 0.05             # spacing of the body-outline points used for the coverage test
TRAIL_STEP_M = 0.04               # a pose is stored when the rover moved this far ...
TRAIL_STEP_RAD = math.radians(3.0)   # ... or turned this much
COVER_TOL_M = 0.02                # slack on the driven outline (the pose estimate is not exact)
ROCK_MARGIN_M = 0.03              # a known rock that comes this close to the body on the way back (and closer than now) blocks the retreat
ROCK_CLOSER_M = 0.003


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class JamWatch:
    """See the module text. `command()` every control cycle with what really went to the motors, `depth()` with every new depth picture."""

    def __init__(self, cfg):
        self.jc = cfg.get("jam") or {}
        dc = cfg.get("depth") or {}
        self.enabled = bool(self.jc.get("enabled", False))            # a config without the jam block: off
        self.mount = (float(dc.get("x_m", 0.0)), float(dc.get("y_m", 0.0)), float(dc.get("z_m", 0.2)), math.radians(float(dc.get("pitch_deg", 0.0))))
        self.jammed = False
        self.text = ""
        self.last = {}                                                # the last verdict (for the log / dashboard): errors, span, votes
        self.reset()

    def reset(self):
        """Forget the pictures and the votes (after a recovery, a rebuild or a pose jump): the next verdict compares only new pictures."""
        self._x = self._y = self._th = 0.0                            # the commanded motion integrated (own frame, only differences are used)
        self._path = 0.0
        self._snaps = deque()
        self._votes = 0
        self._mark = None
        self.jammed = False
        self.text = ""

    # ------------------------------------------------------------------ input
    def command(self, v, w, dt):
        """What went to the motors this cycle: v m/s, w rad/s, dt s. Past the safety supervisor, so a held rover adds nothing."""
        if not self.enabled or dt <= 0.0:
            return
        mid = self._th + 0.5 * w * dt
        self._x += v * dt * math.cos(mid)
        self._y += v * dt * math.sin(mid)
        self._th += w * dt
        self._path += abs(v) * dt

    def depth(self, frame, yaw, t):
        """A new depth picture (DepthFrame: depth metres, fx, fy, cx, cy) taken at time t; yaw = the IMU heading at that time (rad, None = use the
        commanded turn). Returns the alarm text (once per jam) or None."""
        if not self.enabled or frame is None or getattr(frame, "depth", None) is None:
            return None
        if self._snaps and t - self._snaps[-1]["t"] < SNAP_EVERY_S:
            return None
        d = np.nan_to_num(np.asarray(frame.depth, np.float32), nan=0.0, posinf=0.0, neginf=0.0)
        snap = dict(t=t, d=d, k=(float(frame.fx), float(frame.fy), float(frame.cx), float(frame.cy)), path=self._path,
                    pose=(self._x, self._y, self._th), yaw=self._th if yaw is None else float(yaw))
        old = self._pick(snap)
        self._snaps.append(snap)
        while self._snaps and t - self._snaps[0]["t"] > float(self.jc["window_s"]) + 2.0 * SNAP_EVERY_S:
            self._snaps.popleft()
        if old is None:
            return None
        verdict = self._verdict(old, snap)
        if verdict is None:
            return None
        if verdict == "moved":
            self._votes = 0
            if self.jammed:
                self.jammed, self.text = False, ""                    # it is going again
            return None
        if verdict == "still":
            self._votes += 1
            if self._votes >= int(self.jc["confirm"]) and not self.jammed:
                self.jammed = True
                self.text = (f"jam: {self.last['cmd_m']:.2f} m commanded in {self.last['span_s']:.1f} s and the depth pictures say the rover "
                             f"stood still (fit {self.last['err_still']:.3f} against {self.last['err_moved']:.3f} m)")
                return self.text
        return None

    # ------------------------------------------------------------------ the test
    def _pick(self, new):
        """The latest stored picture with at least jam.min_cmd_m of net commanded travel since it, not older than jam.window_s."""
        need, window = float(self.jc["min_cmd_m"]), float(self.jc["window_s"])
        for s in reversed(self._snaps):
            if new["t"] - s["t"] > window:
                break
            if math.hypot(*self._commanded(s, new)) >= need:          # NET commanded travel: forth and back on one spot is not evidence either way
                return s
        return None

    def _commanded(self, old, new):
        """Commanded translation from the old picture to the new one, in the OLD robot frame (forward, left), and the commanded path length."""
        dx, dy = new["pose"][0] - old["pose"][0], new["pose"][1] - old["pose"][1]
        c, s = math.cos(old["pose"][2]), math.sin(old["pose"][2])
        return c * dx + s * dy, -s * dx + c * dy

    def _verdict(self, old, new):
        tx, ty = self._commanded(old, new)
        dpsi = _wrap(new["yaw"] - old["yaw"])
        errs, used = [], []
        for f in HYPOTHESES:
            e, n = self._error(old, new, f * tx, f * ty, dpsi)
            if n >= int(self.jc["min_pixels"]):                       # too little overlap says nothing; a hypothesis that leaves the view is dropped
                errs.append(e)
                used.append(f)
        still_f = [e for f, e in zip(used, errs) if f <= float(self.jc["still_factor"]) + 1e-9]
        moved_f = [e for f, e in zip(used, errs) if f > float(self.jc["still_factor"]) + 1e-9 and f <= 1.0 + 1e-9]
        if not still_f or not moved_f:
            return None                                               # no usable pair of hypotheses (the evidence is not in view)
        still = min(still_f)
        moved = min(e for f, e in zip(used, errs) if f > float(self.jc["still_factor"]) + 1e-9)
        self.last = dict(err_still=still, err_moved=moved, cmd_m=math.hypot(tx, ty), span_s=new["t"] - old["t"], t=new["t"],
                         best=used[int(np.argmin(errs))])
        better = float(self.jc["better_than"])
        fit = float(self.jc.get("fit_max_m", FIT_MAX_M))
        if moved - still >= MIN_GAIN_M and still < better * moved and still <= fit:
            return "still"
        if still - moved >= MIN_GAIN_M and moved < better * still and moved <= fit:
            return "moved"
        return None

    def _error(self, old, new, tx, ty, dpsi):
        """Mean clipped depth difference between the new picture and the old one moved by (tx, ty, dpsi) (old robot frame), and the pixel count."""
        d0, d1 = old["d"], new["d"]
        fx, fy, cx, cy = old["k"]
        ys, xs, fwd, left, up = self._points(old)
        keep = up > FLOOR_TOL_M                                       # a flat floor looks the same whatever the motion: no evidence
        if not keep.any():
            return math.inf, 0
        ys, xs, fwd, left, up = ys[keep], xs[keep], fwd[keep], left[keep], up[keep]
        mx, my, mz, ph = self.mount
        sp, cp = math.sin(ph), math.cos(ph)
        c, s = math.cos(dpsi), math.sin(dpsi)
        f2, l2 = c * (fwd - tx) + s * (left - ty), -s * (fwd - tx) + c * (left - ty)      # the same points seen from the new robot pose
        z2 = (f2 - mx) * cp - (up - mz) * sp                          # robot -> camera
        y2 = -(f2 - mx) * sp - (up - mz) * cp
        x2 = -(l2 - my)
        ok = z2 > 0.05
        fx1, fy1, cx1, cy1 = new["k"]
        u = np.rint(fx1 * x2[ok] / z2[ok] + cx1).astype(int)
        v = np.rint(fy1 * y2[ok] / z2[ok] + cy1).astype(int)
        zz = z2[ok]
        h, w = d1.shape
        inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        pred = np.full(d1.shape, np.inf, np.float64)
        np.minimum.at(pred, (v[inside], u[inside]), zz[inside])
        nf = self._non_floor(new) & (d1 > 0.0)
        pad = np.pad(pred, 1, constant_values=np.inf)
        diff = np.min([np.abs(pad[a:a + h, b:b + w] - d1) for a in range(3) for b in range(3)], axis=0)   # within one pixel: rounding to whole
        both = nf & np.isfinite(diff)                                 # pixels must not favour the hypothesis that needs none (0 m)
        n = int(both.sum())
        if not n:
            return math.inf, 0
        return float(np.minimum(diff[both], CLIP_M).mean()), n

    def _points(self, snap):
        """Robot-frame points of a picture: pixel rows, columns, forward, left, height above the floor (cached in the snapshot)."""
        if "pts" not in snap:
            d0 = snap["d"]
            fx, fy, cx, cy = snap["k"]
            ys, xs = np.nonzero(d0 > 0.0)
            z = d0[ys, xs].astype(np.float64)
            X, Y = (xs - cx) * z / fx, (ys - cy) * z / fy
            mx, my, mz, ph = self.mount
            sp, cp = math.sin(ph), math.cos(ph)
            snap["pts"] = (ys, xs, z * cp - Y * sp + mx, -X + my, -z * sp - Y * cp + mz)      # camera -> robot (forward, left, up)
        return snap["pts"]

    def _non_floor(self, snap):
        """Boolean picture: valid pixels higher than FLOOR_TOL_M above the floor plane (cached)."""
        if "nf" not in snap:
            ys, xs, _, _, up = self._points(snap)
            m = np.zeros(snap["d"].shape, bool)
            m[ys, xs] = up > FLOOR_TOL_M
            snap["nf"] = m
        return snap["nf"]

    # ------------------------------------------------------------------ "did it move" for the recovery rungs
    def mark(self):
        """Remember the newest picture: `displacement()` measures the travel since then."""
        self._mark = self._snaps[-1] if self._snaps else None

    def displacement(self, max_m=0.8, step_m=0.02):
        """Signed distance (m, forward +) the rover travelled along its own axis between the marked picture and the newest one, from the depth
        pictures and the IMU turn; None when there is no pair of pictures or the pictures cannot tell (flat empty floor)."""
        if not self.enabled or self._mark is None or not self._snaps or self._snaps[-1] is self._mark:
            return None
        old, new = self._mark, self._snaps[-1]
        dpsi = _wrap(new["yaw"] - old["yaw"])
        grid = np.arange(-max_m, max_m + 1e-9, step_m)
        errs, ns = [], []
        for x in grid:
            e, n = self._error(old, new, float(x), 0.0, dpsi)
            errs.append(e)
            ns.append(n)
        if min(ns) < int(self.jc["min_pixels"]):
            return None
        errs = np.array(errs)
        best = int(np.argmin(errs))
        if float(np.max(errs)) - float(errs[best]) < MIN_GAIN_M:
            return None
        return float(grid[best])


class DrivenGround:
    """Union of the body outlines of the last jam.trail_m of path of the fused pose (x, y, yaw). Floor the body has covered is known to be free."""

    def __init__(self, cfg):
        self.jc = cfg.get("jam") or {}
        rb = cfg["robot"]
        self.hl, self.hw = float(rb["length_m"]) / 2.0, float(rb["width_m"]) / 2.0
        self.poses = deque()                                          # (x, y, yaw, path length at that pose)
        self._len = 0.0

    def clear(self):
        self.poses.clear()
        self._len = 0.0

    def add(self, pose):
        """The fused pose (x, y, yaw) of this cycle; stored when it moved or turned enough. Call it only while the rover really drives (a jam adds
        nothing: the core does not count travel while jammed)."""
        x, y, yaw = (float(pose[0]), float(pose[1]), float(pose[2]))
        if self.poses:
            lx, ly, lyaw, _ = self.poses[-1]
            step = math.hypot(x - lx, y - ly)
            if step < TRAIL_STEP_M and abs(_wrap(yaw - lyaw)) < TRAIL_STEP_RAD:
                return
            self._len += step
        self.poses.append((x, y, yaw, self._len))
        keep = float(self.jc.get("trail_m", 1.5)) + 0.5
        while len(self.poses) > 2 and self._len - self.poses[0][3] > keep:
            self.poses.popleft()

    def _outline(self):
        """Points along the body outline in the body frame."""
        xs = np.arange(-self.hl, self.hl + 1e-9, OUTLINE_STEP_M)
        ys = np.arange(-self.hw, self.hw + 1e-9, OUTLINE_STEP_M)
        return np.array([(x, -self.hw) for x in xs] + [(x, self.hw) for x in xs] + [(-self.hl, y) for y in ys[1:-1]] + [(self.hl, y) for y in ys[1:-1]])

    def covered(self, pts_xy):
        """Boolean per point (world frame): inside the outline of some stored pose (COVER_TOL_M slack)."""
        out = np.zeros(len(pts_xy), bool)
        for x, y, yaw, _ in self.poses:
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = pts_xy[:, 0] - x, pts_xy[:, 1] - y
            out |= (np.abs(c * dx + s * dy) <= self.hl + COVER_TOL_M) & (np.abs(-s * dx + c * dy) <= self.hw + COVER_TOL_M)
        return out

    def _gap(self, p, x, y, yaw):
        """Distance from the body at (x, y, yaw) to points p (world frame); negative = inside."""
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = p[:, 0] - x, p[:, 1] - y
        ex, ey = np.abs(c * dx + s * dy) - self.hl, np.abs(-s * dx + c * dy) - self.hw
        return np.hypot(np.maximum(ex, 0.0), np.maximum(ey, 0.0)) + np.minimum(np.maximum(ex, ey), 0.0)

    def retreat(self, pose, dist, rocks):
        """Turn radius (m, signed, math.inf = straight) of a REVERSE arc of `dist` m of path that goes back along the driven track from `pose`
        (x, y, yaw), or None when it must not be driven: the track is shorter than dist, less than jam.cover_min of the swept body outline stays
        on driven ground, or a known rock (`rocks`: (N, 2) in the robot frame of `pose`, may be empty) would come closer to the body than it is now.
        The reverse command is v < 0, w = v / radius."""
        if len(self.poses) < 2:
            return None
        x0, y0, yaw0 = (float(pose[0]), float(pose[1]), float(pose[2]))
        path = np.array([(p[0], p[1], p[2], p[3]) for p in self.poses])
        here = self._len
        back = path[(here - path[:, 3]) >= dist - 1e-9]
        if not len(back):
            return None                                               # less track than the distance asked for
        qx, qy, _, _ = back[-1]
        c, s = math.cos(yaw0), math.sin(yaw0)
        fx, fy = c * (qx - x0) + s * (qy - y0), -s * (qx - x0) + c * (qy - y0)          # the track point in the robot frame
        if fx > -0.5 * dist:
            return None                                               # the track does not lead behind the rover
        kappa = 2.0 * fy / (fx * fx + fy * fy)
        radius = math.inf if abs(kappa) < 1e-6 else 1.0 / kappa
        # the swept poses: reverse arc of length dist from the robot frame origin (heading unchanged at start)
        steps = np.arange(OUTLINE_STEP_M, dist + 1e-9, OUTLINE_STEP_M)
        if not len(steps) or steps[-1] < dist - 1e-9:
            steps = np.append(steps, dist)
        th = -steps * kappa                                           # reversing: the heading turns the other way
        px = -steps if abs(kappa) < 1e-6 else -np.sin(steps * kappa) / kappa
        py = np.zeros_like(px) if abs(kappa) < 1e-6 else (1.0 - np.cos(steps * kappa)) / kappa
        outline = self._outline()
        total = covered = 0
        for sx, sy, sth in zip(px, py, th):
            cs, sn = math.cos(sth), math.sin(sth)
            rx, ry = sx + cs * outline[:, 0] - sn * outline[:, 1], sy + sn * outline[:, 0] + cs * outline[:, 1]        # robot frame of `pose`
            wx, wy = x0 + c * rx - s * ry, y0 + s * rx + c * ry
            covered += int(self.covered(np.stack([wx, wy], 1)).sum())
            total += len(wx)
        if covered < float(self.jc["cover_min"]) * total:
            return None
        rocks = np.asarray(rocks, float).reshape(-1, 2) if rocks is not None else np.zeros((0, 2))
        if len(rocks):
            g0 = self._gap(rocks, 0.0, 0.0, 0.0)
            for sx, sy, sth in zip(px, py, th):
                g = self._gap(rocks, sx, sy, sth)
                if np.any((g < ROCK_MARGIN_M) & (g < g0 - ROCK_CLOSER_M)):
                    return None
        return radius
