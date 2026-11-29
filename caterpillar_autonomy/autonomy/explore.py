"""Where to go when a look-around did not find the tag.

  CoverageMap    which floor cells the camera has already looked at (field-of-view wedge, up to explore.view_range_m).
                 Works without LiDAR: it only needs a pose estimate. Used to pick explore spots that show NEW ground.
  SearchPlanner  picks the next search spot:
                   open_space(pose)       a nearby point far from walls / rocks (do not spin next to a wall, in a corner,
                                          or in the soft sand the last spin dug up)
                   vantage(marker, pose)  a free point in front of a tag (along its facing direction, about 1.2-2.8 m away)
                                          from which the camera will see it, plus the facing direction; good viewpoints
                                          remembered from earlier sightings count extra
                   explore(pose, spots)   the free point with the most not-yet-seen floor within view range, minus travel
All candidates must be inside the arena with clearance for the rover body, and away from mapped obstacles, layout
rocks / craters and spots already used for a look-around.
"""
import math

import cv2
import numpy as np



class CoverageMap:
    def __init__(self, cfg, res=0.10):
        a = cfg["sim"]["arena"]
        self.res = res
        self.x0, self.y0 = a["cx"] - a["w"] / 2.0, a["cy"] - a["h"] / 2.0
        self.nx, self.ny = max(int(math.ceil(a["w"] / res)), 1), max(int(math.ceil(a["h"] / res)), 1)
        xs = self.x0 + (np.arange(self.nx) + 0.5) * res
        ys = self.y0 + (np.arange(self.ny) + 0.5) * res
        self.X, self.Y = np.meshgrid(xs, ys)
        self.seen = np.zeros((self.ny, self.nx), bool)
        self.t_last = -1e9

    def mark(self, pose, hfov, rmax, t=None, every_s=0.1):
        if t is not None:
            if t - self.t_last < every_s:
                return
            self.t_last = t
        dx, dy = self.X - pose[0], self.Y - pose[1]
        r2 = dx * dx + dy * dy
        ang = np.arctan2(dy, dx) - pose[2]
        ang = (ang + np.pi) % (2 * np.pi) - np.pi
        self.seen |= (r2 < rmax * rmax) & (np.abs(ang) < hfov / 2.0) & (r2 > 0.04)

    def cell(self, x, y):
        return int((x - self.x0) / self.res), int((y - self.y0) / self.res)

    @property
    def fraction(self):
        return float(self.seen.mean())

    def clear(self):
        self.seen[:] = False


class SearchPlanner:
    def __init__(self, cfg, coverage, grid_fn=None, obstacles_fn=None):
        self.cfg = cfg
        self.cov = coverage
        self.grid_fn = grid_fn or (lambda: None)
        self.obstacles_fn = obstacles_fn or (lambda: [])
        self.e = cfg.get("explore", {})
        rb = cfg["robot"]
        self.body_r = 0.5 * math.hypot(rb["length_m"], rb["width_m"])
        self.last = {}

    # ------------------------------------------------------------ free space
    def obstacle_mask(self):
        cov = self.cov
        occ = np.zeros((cov.ny, cov.nx), np.uint8)
        occ[0, :] = occ[-1, :] = 1                                    # arena walls
        occ[:, 0] = occ[:, -1] = 1
        discs = [(o["x"], o["y"], o.get("r", 0.15)) for o in self.cfg["sim"].get("obstacles", [])]
        discs += [(o["x"], o["y"], o.get("r", 0.25)) for o in self.cfg["sim"].get("craters", [])]
        discs += [(m["x"], m["y"], 0.08) for m in self.cfg["markers"].values()]
        discs += [(o["x"], o["y"], o.get("r", 0.15)) for o in self.obstacles_fn()]
        for x, y, r in discs:
            ix, iy = cov.cell(x, y)
            rr = max(int(math.ceil(r / cov.res)), 1)
            cv2.circle(occ, (ix, iy), rr, 1, -1)
        g = self.grid_fn()
        if g is not None:
            try:
                o = g.occupied().astype(np.float32)
                # grid cells -> coverage cells (both world aligned; resample by position)
                gx = ((cov.X - g.ox) / g.res).astype(int)
                gy = ((cov.Y - g.oy) / g.res).astype(int)
                inb = (gx >= 0) & (gx < g.nx) & (gy >= 0) & (gy < g.ny)
                k = max(int(round(cov.res / g.res)), 1)
                if k > 1:
                    o = cv2.dilate(o, np.ones((k, k), np.uint8))
                hit = np.zeros_like(occ)
                hit[inb] = (o[gy[inb], gx[inb]] > 0).astype(np.uint8)
                occ |= hit
            except Exception:
                pass
        return occ

    def clearance(self):
        """Clearance map; the (costly) distance transform is reused for 0.5 s of wall time unless the occupancy grid changed meaningfully
        (planning is event driven, but the search peeks at the next spot when it starts and the planner must stay cheap at 100 Hz)."""
        import time as _t
        g = self.grid_fn()
        key = (id(g), getattr(g, "scans", None) if g is not None else None, len(self.obstacles_fn()))
        c = getattr(self, "_clr", None)
        if c is not None and c[0] == key and _t.monotonic() - c[1] < 0.5:
            return c[2], c[3]
        occ = self.obstacle_mask()
        d = cv2.distanceTransform((1 - occ).astype(np.uint8), cv2.DIST_L2, 3).astype(np.float32) * self.cov.res
        self._clr = (key, _t.monotonic(), d, occ)
        return d, occ

    def _candidates(self, step=0.4):
        cov = self.cov
        k = max(int(round(step / cov.res)), 1)
        iy, ix = np.mgrid[k // 2:cov.ny:k, k // 2:cov.nx:k]
        return ix.ravel(), iy.ravel()

    def _ok(self, d, ix, iy, need):
        return d[iy, ix] >= need

    # ------------------------------------------------------------ choices
    def open_space(self, pose, spots=()):
        """A point spot_separation_m (0.8) - open_max_dist_m (2.5) away with the most room around it."""
        e = self.e
        d, _ = self.clearance()
        ix, iy = self._candidates()
        X, Y = self.cov.X[iy, ix], self.cov.Y[iy, ix]
        dist = np.hypot(X - pose[0], Y - pose[1])
        need = self.body_r + e.get("min_clearance_m", 0.35)
        sep = e.get("spot_separation_m", 0.8)
        ok = self._ok(d, ix, iy, need) & (dist >= sep) & (dist <= e.get("open_max_dist_m", 2.5))
        ok &= self._far_from(X, Y, spots, e.get("spot_separation_m", 0.8))
        if not ok.any():
            return None
        score = np.minimum(d[iy, ix], e.get("open_cap_m", 1.8)) - e.get("travel_cost_per_m", 0.25) * dist
        score[~ok] = -1e9
        i = int(np.argmax(score))
        self.last = dict(kind="open_space", x=float(X[i]), y=float(Y[i]), clearance=float(d[iy[i], ix[i]]))
        return float(X[i]), float(Y[i])

    def vantage(self, marker, pose, views=(), spots=()):
        """(x, y, face_yaw): a free point in front of the tag, preferring short travel and a square-on view."""
        e = self.e
        d, _ = self.clearance()
        need = self.body_r + e.get("min_clearance_m", 0.35) * 0.6
        best, best_s = None, 1e18
        n0 = marker["normal_yaw"]
        cands = []
        for dist in e.get("vantage_dist_m", [1.6, 2.0, 2.4, 1.2, 2.8]):
            for a_deg in (0, 20, -20, 35, -35):
                a = math.radians(a_deg)
                x = marker["x"] + dist * math.cos(n0 + a)
                y = marker["y"] + dist * math.sin(n0 + a)
                cands.append((x, y, 0.5 * abs(a) + 0.3 * abs(dist - 1.8)))
        for v in views:                                           # where we really saw it well before
            cands.append((v["x"], v["y"], -0.3 + 0.2 * v.get("score", 0.0)))
        for x, y, pen in cands:
            ix, iy = self.cov.cell(x, y)
            if not (0 <= ix < self.cov.nx and 0 <= iy < self.cov.ny) or d[iy, ix] < need:
                continue
            if any(math.hypot(x - s[0], y - s[1]) < e.get("spot_separation_m", 0.8) for s in spots):
                continue
            s = math.hypot(x - pose[0], y - pose[1]) * e.get("travel_cost_per_m", 0.25) + pen
            if s < best_s:
                best, best_s = (x, y, math.atan2(marker["y"] - y, marker["x"] - x)), s
        if best is not None:
            self.last = dict(kind="vantage", x=best[0], y=best[1], face_deg=round(math.degrees(best[2]), 1))
        return best

    def explore(self, pose, spots=(), focus=None):
        """The free point that would show the most unseen floor (look-around there), minus travel.
        focus = (x, y) where the tag is expected (remembered / layout): spots that can see it get a bonus, so a tag that
        was only hidden for a while is seen again from close by (short, accurate final approach)."""
        e = self.e
        d, occ = self.clearance()
        R = e.get("view_range_m", 4.0) * 0.8
        k = max(int(round(R / self.cov.res)), 1)
        kern = np.zeros((2 * k + 1, 2 * k + 1), np.float32)
        cv2.circle(kern, (k, k), k, 1.0, -1)
        unseen = ((~self.cov.seen) & (occ == 0)).astype(np.float32)
        gain = cv2.filter2D(unseen, -1, kern, borderType=cv2.BORDER_CONSTANT) * self.cov.res ** 2       # m^2 of new floor
        ix, iy = self._candidates()
        X, Y = self.cov.X[iy, ix], self.cov.Y[iy, ix]
        dist = np.hypot(X - pose[0], Y - pose[1])
        need = self.body_r + e.get("min_clearance_m", 0.35)
        sep = e.get("spot_separation_m", 0.8)
        ok = self._ok(d, ix, iy, need) & (dist >= sep)
        ok &= self._far_from(X, Y, spots, sep)
        if not ok.any():
            return None
        score = gain[iy, ix] - e.get("explore_travel_cost_m2_per_m", 1.5) * dist
        if focus is not None:
            df = np.hypot(X - focus[0], Y - focus[1])
            score = score + e.get("focus_bonus_m2", 4.0) * ((df > 1.0) & (df < 0.7 * e.get("view_range_m", 4.0)))
        score[~ok] = -1e9
        i = int(np.argmax(score))
        if gain[iy[i], ix[i]] < e.get("min_gain_m2", 0.5):
            return None                                               # nothing new left to see
        self.last = dict(kind="explore", x=float(X[i]), y=float(Y[i]), gain_m2=round(float(gain[iy[i], ix[i]]), 1),
                         seen=round(self.cov.fraction, 2))
        return float(X[i]), float(Y[i])

    @staticmethod
    def _far_from(X, Y, spots, sep):
        ok = np.ones(X.shape, bool)
        for s in spots:
            ok &= np.hypot(X - s[0], Y - s[1]) >= sep
        return ok
