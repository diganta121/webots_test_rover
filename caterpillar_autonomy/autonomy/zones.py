"""Where are we in the arena, and is the pose believable?

ZoneMap    pose + position uncertainty + the layout zones (start / obstacle / excavation / construction, flips applied) -> the zone the rover is
           in and how sure we are: the probability mass of the pose estimate (a Gaussian, std = filter position std) inside each zone.
PoseCheck  a cross-check of the pose against what the sensors SEE, so a wrong pose is noticed even when the filter is confident:
             * tags: a tag that is seen must be where the map says it should be (position error against a gate that grows with the filter
               uncertainty and the range); tags that should be in view (in front of the camera, close enough, facing it) must show up
               within a few seconds
             * LiDAR walls: the ranges the arena walls would give from this pose against the measured ones (measured beyond the wall = impossible);
               off with competition.no_walls
           It only warns ("pose doubtful") and says why; it never drives anything.
Frames: everything here is the internal frame (x right, y up, yaw CCW); the layout zones are converted once per call from the display frame.
"""
import math
from collections import deque

import numpy as np

from .arena_edge import arena_rect, walls_allowed
from .mathutil import wrap


def _phi(z):
    return 0.5 * (1.0 + math.erf(z / math.sqrt(2.0)))


def _mass(lo, hi, mu, sd):
    return _phi((hi - mu) / sd) - _phi((lo - mu) / sd)


class ZoneMap:
    def __init__(self, cfg):
        self.cfg = cfg

    def rects(self):
        """{key: (label, x0, x1, y0, y1)} in the internal frame, plus the arena as key '_arena' (not with competition.no_walls). Empty when there
        is no layout."""
        w = self.cfg.get("_world")
        out = {}
        if w is not None:
            try:
                H = w.H
                for k, z in w.zones_display().items():
                    out[k] = (z["label"], z["x"], z["x"] + z["w"], H - (z["y"] + z["h"]), H - z["y"])
                if walls_allowed(self.cfg):
                    out["_arena"] = ("arena", 0.0, w.W, 0.0, H)
                return out
            except Exception:
                out = {}
        r = arena_rect(self.cfg) if walls_allowed(self.cfg) else None
        if r is not None:
            out["_arena"] = ("arena", *r)
        return out

    def probs(self, x, y, sigma):
        """{zone key: probability the true position is in it}, plus 'between' (arena floor outside every zone) and 'outside' (beyond the walls).
        Without the walls (competition.no_walls) 'between' is everything outside the zones."""
        sd = max(float(sigma), 0.03)
        rs = self.rects()
        p = {}
        arena = rs.pop("_arena", None)
        for k, (_, x0, x1, y0, y1) in rs.items():
            p[k] = _mass(x0, x1, x, sd) * _mass(y0, y1, y, sd)
        if arena is not None:
            _, x0, x1, y0, y1 = arena
            inside = _mass(x0, x1, x, sd) * _mass(y0, y1, y, sd)
            p["between"] = max(inside - sum(p.values()), 0.0)
            p["outside"] = max(1.0 - inside, 0.0)
        elif p:
            p["between"] = max(1.0 - sum(p.values()), 0.0)
        return p

    def readout(self, pose, std):
        """dict(key, label, conf, probs (top 3), x, y, std) or None without a layout."""
        pr = self.probs(pose[0], pose[1], std)
        if not pr:
            return None
        rs = self.rects()
        key = max(pr, key=pr.get)
        labels = {k: v[0] for k, v in rs.items()}
        labels.update(between="between the zones", outside="outside the arena")
        top = sorted(pr.items(), key=lambda kv: -kv[1])[:3]
        return dict(key=key, label=labels.get(key, key), conf=round(pr[key], 3), probs={k: round(v, 3) for k, v in top if v > 0.005},
                    x=round(float(pose[0]), 2), y=round(float(pose[1]), 2), std=round(float(std), 3))


def wall_ranges(x, y, ang, rect):
    """Distance from (x, y) along world directions `ang` (array, rad) to the walls of rect = (x0, x1, y0, y1); inf if outside / parallel."""
    x0, x1, y0, y1 = rect
    dx, dy = np.cos(ang), np.sin(ang)
    with np.errstate(divide="ignore", invalid="ignore"):
        tx = np.where(dx > 1e-9, (x1 - x) / dx, np.where(dx < -1e-9, (x0 - x) / dx, np.inf))
        ty = np.where(dy > 1e-9, (y1 - y) / dy, np.where(dy < -1e-9, (y0 - y) / dy, np.inf))
    t = np.minimum(tx, ty)
    return np.where(t > 0, t, np.inf)


class PoseCheck:
    """See the module doc. Feed it: tag_seen() for every tag observation (BEFORE it is fused into the filter), lidar() for every scan, then
    status() when the dashboard / narrative needs it."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.c = cfg.get("plausibility", {})
        self.tag_err = {}            # id -> (t, error m, gate m)
        self.last_seen = {}          # id -> t
        self.lidar_score = None      # EMA of the share of wall-consistent beams
        self.lidar_n = 0
        self._lidar_bad_t = None
        self._miss_t = None
        self._bad_tag_t = -1e9
        self.reasons = []
        self.doubtful = False
        self._pairs = {}             # (id, id) -> measured distances between two tags seen in one image
        self.layout_wrong = ""       # the arena file disagrees with what the camera measures, whatever the pose is

    def tag_pairs(self, obs, markers):
        """Two known tags in ONE image: their distance does not depend on the rover's position. 2026-12-22: 1.10 m in the room, 1.50 m in the
        example arena file, so nearly every sighting was rejected. 20 sightings that all say the same are needed."""
        o = [x for x in obs if x.id in markers and x.range_m < 4.0]
        for i in range(len(o)):
            for j in range(i + 1, len(o)):
                a, b = sorted((o[i], o[j]), key=lambda x: x.id)
                q = self._pairs.setdefault((a.id, b.id), deque(maxlen=60))
                q.append(math.hypot(a.p_robot[0] - b.p_robot[0], a.p_robot[1] - b.p_robot[1]))
        self.layout_wrong = ""
        for (a, b), q in self._pairs.items():
            if a not in markers or b not in markers or len(q) < 20:
                continue
            want = math.hypot(markers[a]["x"] - markers[b]["x"], markers[a]["y"] - markers[b]["y"])
            got, spread = float(np.median(q)), float(np.percentile(q, 90) - np.percentile(q, 10))
            if abs(got - want) > max(0.15, 0.1 * want, spread):
                self.layout_wrong = (f"tags {a} and {b} are {got:.2f} m apart, the arena file says {want:.2f} m: the arena file does not match this place "
                                     "(measure the tags and edit it)")
        return self.layout_wrong

    # ------------------------------------------------------------------ inputs
    def tag_seen(self, t, o, marker, pose, std):
        """o: TagObs in the robot frame; marker: the map's tag (x, y); pose: world pose (x, y, yaw) BEFORE this tag was fused; std: its position std."""
        self.last_seen[o.id] = t
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = marker["x"] - pose[0], marker["y"] - pose[1]
        pf, pl = c * dx + s * dy, -s * dx + c * dy
        err = math.hypot(pf - o.p_robot[0], pl - o.p_robot[1])
        gate = max(float(self.c.get("tag_gate_m", 0.6)), 3.0 * std + 0.12 * o.range_m + float(marker.get("sigma_m", 0.05)) * 3.0)
        self.tag_err[o.id] = (t, err, gate)
        if err > gate:
            self._bad_tag_t = t
        return err, gate

    def lidar(self, t, xy, pose, std):
        """xy: scan points in the robot frame (N, 2) at the pose `pose`. Updates the wall-consistency score."""
        if not self.c.get("lidar_walls", True) or not walls_allowed(self.cfg) or xy is None or len(xy) < 20:
            return
        rect = arena_rect(self.cfg)
        if rect is None:
            return
        step = max(1, len(xy) // 180)
        p = np.asarray(xy)[::step]
        rng = np.hypot(p[:, 0], p[:, 1])
        ok = rng > 0.15
        ang = pose[2] + np.arctan2(p[ok, 1], p[ok, 0])
        rng = rng[ok]
        exp = wall_ranges(pose[0], pose[1], ang, rect)
        tol = float(self.c.get("wall_tol_m", 0.15)) + 2.0 * std
        agree = np.abs(rng - exp) <= tol
        beyond = rng > exp + tol + 0.3              # the beam went through a wall: this pose cannot be right
        n = int(agree.sum() + beyond.sum())
        if n < 12:
            return                                  # nothing in the walls' range (or only rocks): no evidence either way
        sc = float(agree.sum()) / n
        self.lidar_score = sc if self.lidar_score is None else self.lidar_score + 0.3 * (sc - self.lidar_score)
        self.lidar_n += 1
        bad = self.lidar_score < float(self.c.get("lidar_min_score", 0.45))
        self._lidar_bad_t = (self._lidar_bad_t if self._lidar_bad_t is not None else t) if bad else None

    # ------------------------------------------------------------------ expected tags
    def expected_tags(self, pose, cam, markers):
        """Ids of the tags that should be in view from this pose: close enough, near the camera axis, facing the camera."""
        out = []
        axis = pose[2] + math.radians(self.cfg["camera"].get("yaw_deg", 0.0))
        rmax = min(float(self.cfg["vision"]["max_range_m"]), float(self.c.get("expect_range_m", 4.5)))
        for mid, m in markers.items():
            dx, dy = m["x"] - pose[0], m["y"] - pose[1]
            r = math.hypot(dx, dy)
            if not (0.8 <= r <= rmax):
                continue
            if abs(wrap(math.atan2(dy, dx) - axis)) > 0.4 * cam.hfov:
                continue
            if abs(wrap(m["normal_yaw"] - math.atan2(-dy, -dx))) > math.radians(55.0):
                continue
            out.append(int(mid))
        return out

    # ------------------------------------------------------------------ result
    def status(self, t, pose, std, cam, markers, seen_ids):
        """Update the verdict. seen_ids: tags in the current camera frame. Returns a JSON-friendly dict."""
        hold = float(self.c.get("hold_s", 4.0))
        exp = self.expected_tags(pose, cam, markers)
        if seen_ids:
            self._miss_t = None
        for i in seen_ids:
            self.last_seen[i] = t
        recent = [i for i in exp if t - self.last_seen.get(i, -1e9) < hold]
        if exp and not recent and std < float(self.c.get("max_std_m", 0.5)):
            self._miss_t = self._miss_t if self._miss_t is not None else t
        else:
            self._miss_t = None
        reasons = [self.layout_wrong] if self.layout_wrong else []
        if t - self._bad_tag_t < hold:
            bad = [(i, e, g) for i, (tt, e, g) in self.tag_err.items() if tt == self._bad_tag_t and e > g]
            if bad:
                i, e, g = bad[0]
                reasons.append(f"tag {i} is {e:.2f} m from where the pose says it should be (gate {g:.2f} m)")
        if self._lidar_bad_t is not None and t - self._lidar_bad_t >= float(self.c.get("lidar_hold_s", 1.5)) and std < float(self.c.get("max_std_m", 0.5)):
            reasons.append(f"LiDAR sees the arena walls where the pose says there is open floor (match {self.lidar_score * 100:.0f} %)")
        if self._miss_t is not None and t - self._miss_t >= float(self.c.get("missing_s", 8.0)):
            reasons.append("tag " + ", ".join(str(i) for i in exp) + f" should be in view but was not seen for {t - self._miss_t:.0f} s")
        self.reasons = reasons
        self.doubtful = bool(reasons)
        return dict(ok=not self.doubtful, doubtful=self.doubtful, reasons=reasons, expected=exp, seen=sorted(int(i) for i in seen_ids),
                    tag_err={int(i): dict(err=round(e, 2), gate=round(g, 2)) for i, (tt, e, g) in self.tag_err.items() if t - tt < 5.0},
                    lidar=None if self.lidar_score is None else round(self.lidar_score, 2))
