"""Tags correct the pose but never throw it away (owner 2026-12-28; settings ekf.tag_guard and ekf.tag_pairs). UNVERIFIED on the rover.

Found in the hardware log of 2026-12-28: one tag 3 m away moved the position 2.59 m, undone 2 s later. A wide lens is least true near the picture edge.
So: the noise of a sighting grows with the tag's distance from the picture centre and with the view angle (range is in the sigmas already); one far tag
moves the position by a capped step and by no more than jump_m in all; a larger correction needs two tags, or a tag nearer than near_m, in several
pictures that agree. Tags are never dropped for being at the edge: they count less, and they cannot confirm a jump (jump_noise_max: two edge tags
bent the same way agree with each other)."""
import math

import numpy as np

from .channels import compose_pose
from .mathutil import wrap

DEFAULTS = dict(enabled=False, step_m=0.10, jump_m=0.5, near_m=1.5, agree_m=0.35, agree_rad=0.25, window_s=6.0, min_span_s=0.3, forget_m=1.5, face_k=4.0,
                edge_from=0.35, edge_k=3.0, view_k=0.5, noise_max=6.0, jump_noise_max=1.8, pair_floor_m=0.15, heading_known_deg=20.0,
                unsure_k=1.5, unsure_m=1.0,
                turn_wz=0.2, turn_m=0.2, stuck_m=0.35, stuck_s=5.0, stuck_noise_max=3.0, stuck_fit_m=0.08)


def guard_cfg(cfg):
    return {**DEFAULTS, **((cfg.get("ekf") or {}).get("tag_guard") or {})}


def tag_pairs(cfg):
    """ekf.tag_pairs -> [(id a, id b, spacing m or None = from the marker positions)]. A bad entry is left out (broken settings never stop the start)."""
    out = []
    for p in (cfg.get("ekf") or {}).get("tag_pairs") or []:
        try:
            a, b = (int(v) for v in p["ids"])
            s = p.get("spacing_m")
            if a != b:
                out.append((a, b, float(s) if s else None))
        except (KeyError, TypeError, ValueError):
            continue
    return out


def noise_factor(o, cam, c, undistorted=False):
    """How many times the usual noise this sighting has. cam: the camera that took it (None: unknown, no edge term). undistorted: the detector has
    removed the lens distortion from the picture, so the pixel is a pinhole pixel already (CameraModel.normalize would do it twice)."""
    n = 1.0
    if cam is not None and tuple(o.center_px) != (0.0, 0.0):
        u, v = o.center_px
        x, y = ((u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy) if undistorted else cam.normalize(u, v)
        rho = math.hypot(x, y) / math.hypot(cam.width / (2.0 * cam.fx), cam.height / (2.0 * cam.fy))     # 0 = centre, 1 = corner
        e0 = float(c["edge_from"])
        n *= 1.0 + c["edge_k"] * max(min(rho, 1.5) - e0, 0.0) / max(1.0 - e0, 1e-6)
    n *= 1.0 + c["view_k"] * (1.0 / math.cos(min(abs(o.view_angle), 1.4)) - 1.0)
    return min(n, float(c["noise_max"]))


def heading_wrong(dy, sigma, var, c, jumps=False):
    """A pair's heading against the one we have (dy rad apart): so far off that ours is what is wrong (a bent pair tilts by some 20 deg). jumps: with our
    heading the pair also puts the rover more than jump_m away. Then something of ours is wrong, and a mix of both headings gives a place that is neither."""
    return abs(dy) > max(3.0 * math.sqrt(sigma * sigma + var), 0.0 if jumps else 2.0 * c["agree_rad"])


def flip_agrees(run, offset, t, c, need):
    """A large change of the IMU heading offset. run: [(picture time, offset)] of the last claims, changed in place. True when `need` pictures (and most of
    the recent claims) say the same. The offset does not change when the rover turns, so no odometry is needed."""
    run[:] = [r for r in run if 0.0 <= t - r[0] <= c["window_s"] and r[0] != t][-23:] + [(t, offset)]      # one claim per picture
    same = [tt for tt, o in run if abs(wrap(o - offset)) <= c["agree_rad"]]
    return len(same) >= need and 2 * len(same) > len(run) and max(same) - min(same) >= c["min_span_s"]


def pair_sigma(o1, o2, baseline, min_baseline):
    """Heading error (rad) from two tags' positions: what each position is off across the line between them. Tags nearer together than
    ekf.pair_min_baseline_m are not left out; their heading counts as worse. One tag bent farther than the other tilts the line, so here the noise
    counts squared."""
    s = math.hypot(*((0.015 * o.range_m + 0.01) * getattr(o, "noise", 1.0) ** 2 for o in (o1, o2)))
    s /= max(baseline, 0.05)
    if baseline < min_baseline:
        s *= min_baseline / max(baseline, 0.05)
    return min(max(s, 0.02), 3.0)


class TagGuard:
    """One per pose filter: what single far tags have moved it, and the claims of a larger jump that are waiting to be confirmed."""

    def __init__(self, ekf_cfg):
        self.ec = ekf_cfg
        self.odo = None                       # odometry pose now, set by the core before each picture (None: as if the rover stood still)
        self.solids = 0                       # counts the fixes by two tags or a near one
        self.reset()

    @property
    def c(self):
        return {**DEFAULTS, **(self.ec.get("tag_guard") or {})}

    @property
    def on(self):
        return bool(self.c["enabled"])

    def reset(self):
        self.solid()
        self.run = []                         # (picture time, claimed pose, odometry pose)
        self.doubt = []                       # the same, of two-tag pictures that disagree with the filter (stuck)

    def stuck(self, z, x, t):
        """Two tags put the rover at z, the filter has it at x. True when they have said so, stuck_m or more apart, for stuck_s on end: the usual updates
        did not get there (they can turn the heading instead, or a tag near the picture edge may not confirm a jump), so the tags are to be taken."""
        c = self.c
        if math.hypot(z[0] - x[0], z[1] - x[1]) < c["stuck_m"] or (self.doubt and t - self.doubt[-1][0] > 2.0):
            self.doubt = []
            if math.hypot(z[0] - x[0], z[1] - x[1]) < c["stuck_m"]:
                return False
        self.doubt.append((t, np.array(z, float), self.odo))
        while len(self.doubt) > 1 and t - self.doubt[1][0] >= c["stuck_s"]:
            self.doubt.pop(0)
        if t - self.doubt[0][0] < c["stuck_s"]:
            return False
        now = [q if o is None or self.odo is None else compose_pose(q, between(o, self.odo)) for _, q, o in self.doubt]
        same = sum(math.hypot(q[0] - z[0], q[1] - z[1]) <= c["agree_m"] and abs(wrap(q[2] - z[2])) <= c["agree_rad"] for q in now)
        if same < 0.8 * len(now):
            return False
        self.doubt = []
        return True

    def solid(self):
        """Two tags or a near one have spoken: single far tags may move the pose by jump_m again."""
        self.lone, self.anchor = np.zeros(2), None
        self.solids += 1

    def reach(self, std, noise):
        """How far one far tag may move the position in all: jump_m, and when the position honestly may be farther off than that, unsure_k * its std, up to
        unsure_m; a tag at the picture edge or seen at a slant never more than jump_m."""
        c = self.c
        return max(c["jump_m"], min(c["unsure_k"] * std, c["unsure_m"])) if noise <= c["jump_noise_max"] else c["jump_m"]

    @property
    def open_m(self):
        """The std one far tag that does not fit may open the position to: not so far that its own claims would raise `reach`."""
        return self.c["jump_m"] / max(self.c["unsure_k"], 1.0)

    def limit(self, x0, x1, most=None):
        """One far tag wants the position x1 instead of x0 -> the position it may have: step_m at once, `most` (jump_m) in all until forget_m were driven."""
        c = self.c
        x0, x1 = np.array(x0, float), np.array(x1, float)
        if self.anchor is None or float(np.hypot(*(x0 - self.anchor - self.lone))) > c["forget_m"]:
            self.anchor, self.lone = x0.copy(), np.zeros(2)
        move = x1 - x0
        n = float(np.hypot(*move))
        if n > c["step_m"]:
            move *= c["step_m"] / n
        total = self.lone + move
        n, most = float(np.hypot(*total)), most or c["jump_m"]
        if n > most:
            move = total * (most / n) - self.lone
        self.lone = self.lone + move
        return x0 + move

    def agrees(self, z, t, need):
        """A claim of a large correction, from two tags or a near one. True when `need` pictures (and most of the recent claims) say the same."""
        c = self.c
        z = np.array(z, float)
        self.run = [r for r in self.run if abs(t - r[0]) <= c["window_s"]][-23:] + [(t, z, self.odo)]
        now = [(tt, q if o is None or self.odo is None else compose_pose(q, between(o, self.odo))) for tt, q, o in self.run]      # driven on since then
        same = [tt for tt, q in now if math.hypot(q[0] - z[0], q[1] - z[1]) <= c["agree_m"] and abs(wrap(q[2] - z[2])) <= c["agree_rad"]]
        return len(set(same)) >= need and 2 * len(same) > len(self.run) and max(same) - min(same) >= c["min_span_s"]

def _turned(x, y, a):
    c, s = math.cos(a), math.sin(a)
    return c * x - s * y, s * x + c * y


def between(a, b):
    """Motion from odometry pose a to b in the robot frame of a."""
    dx, dy = _turned(b[0] - a[0], b[1] - a[1], -a[2])
    return dx, dy, wrap(b[2] - a[2])
