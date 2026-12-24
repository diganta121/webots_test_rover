"""Potential-field map: the planning view of the occupancy grid (replaces the binary inflated map).

The occupancy grid (log-odds evidence + arena prior + craters) stays the SENSOR MODEL: scan matching, SLAM and the memory use it unchanged.
What this module replaces is the binary decision made from it. From the obstacle mask it builds, in the same cells:

  rho      distance to the nearest obstacle (metres, exact Euclidean distance transform)
  lethal   rho <= the robot's inflation radius (footprint radius + safety margin + the avoidance-stuck extra; lidar.footprint_mode: real = half width,
           circumscribed = half diagonal, the old inflation; real is smaller by owner decision 2026-12-24, see CLAUDE.md invariant 16); these stay forbidden for the planner
  U_rep    repulsive potential outside the lethal radius:  0.5 * eta * (1/max(c, rho_min) - 1/rho0)^2  for c < rho0, else 0, where
           c = rho - lethal radius is the clearance beyond the lethal edge, rho0 the influence distance
  U_att    attractive potential of a goal, computed on demand:  0.5 * zeta * d^2 up to d*, then conic  zeta * d* * d - 0.5 * zeta * d*^2

The textbook artificial potential field (Khatib), written for this project. Used as:
  * A* step cost  = 1 + cost_gain * U_rep / U_rep(rho_min)  (paths keep clearance in a corridor, still squeeze through a gap, lethal cells blocked)
  * path follower = bounded repulsive steering (the unit vector away from the nearest obstacle, weighted by U_rep) added to the pure-pursuit heading
  * dashboard     = heat map of U_rep (+ U_att of the current goal)
The global route is always A*: gradient descent to the goal is never used (it gets stuck in local minima).
lidar.map_mode: binary switches back to the old dilation.
"""
import math

import cv2
import numpy as np

DEFAULTS = dict(eta=1.0, rho0_m=0.6, rho_min_m=0.05, zeta=0.5, d_star_m=2.0, cost_gain=6.0, apf_gain=0.0, apf_max_deg=35.0)


class PotentialField:
    def __init__(self, grid, cfg):
        self.grid = grid
        self.cfg = cfg
        self._rev = None
        self._rho = None
        self._rep = None
        self._cost = None
        self._lethal = None
        self._rad = 0.0

    @property
    def p(self):
        f = dict(DEFAULTS)
        f.update((self.cfg["lidar"].get("field") or {}))
        return f

    # ------------------------------------------------------------------ build
    def _key(self):
        g = self.grid
        p = self.p
        return (g.rev, round(g.extra, 4), p["eta"], p["rho0_m"], p["rho_min_m"], p["cost_gain"])

    def ensure(self):
        """(Re)build rho / lethal / U_rep when the grid or a parameter changed."""
        key = self._key()
        if key == self._rev and self._rho is not None:
            return
        g, p = self.grid, self.p
        occ = g.occupied()
        if occ.any():
            rho = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE).astype(np.float32) * np.float32(g.res)
        else:
            rho = np.full(occ.shape, 1e3, np.float32)
        rad = g.body_radius_m()
        k = int(math.ceil(rad / g.res))
        self._rad = k * g.res                                    # the old dilation radius in whole cells: identical blocked set within a cell
        self._lethal = rho <= self._rad + 1e-6
        c = np.maximum(rho - self._rad, p["rho_min_m"])
        inv = 1.0 / c - 1.0 / p["rho0_m"]
        rep = 0.5 * p["eta"] * inv * inv
        rep[(rho - self._rad) >= p["rho0_m"]] = 0.0
        rep[self._lethal] = self.rep_max
        self._rep = rep.astype(np.float32)
        self._cost = None
        self._rho = rho
        self._rev = key

    @property
    def rad(self):
        """The lethal (inflation) radius in metres: body radius + margin + the avoidance extra, in whole cells."""
        self.ensure()
        return self._rad

    @property
    def rep_max(self):
        """U_rep at the smallest clearance: the largest finite potential (what a lethal cell is drawn / costed as)."""
        p = self.p
        inv = 1.0 / p["rho_min_m"] - 1.0 / p["rho0_m"]
        return 0.5 * p["eta"] * inv * inv

    # ------------------------------------------------------------------ queries
    def lethal_mask(self):
        self.ensure()
        return self._lethal

    def rho_map(self):
        self.ensure()
        return self._rho

    def rep_map(self):
        self.ensure()
        return self._rep

    def cost_map(self):
        """A* step-cost multiplier per cell (>= 1; lethal cells are blocked by the caller)."""
        self.ensure()
        if self._cost is None:
            self._cost = (1.0 + self.p["cost_gain"] * np.minimum(self._rep / max(self.rep_max, 1e-9), 1.0)).astype(np.float32)
            soft = getattr(self.grid, "soft", None)              # map3d: remembered obstacles make steps dearer, never blocked (finite factor)
            if soft is not None and self.grid.soft_gain > 0.0:
                self._cost = (self._cost * (1.0 + np.float32(self.grid.soft_gain) * soft)).astype(np.float32)
        return self._cost

    def _cell(self, x, y):
        g = self.grid
        ix, iy = g.world_to_cell(x, y)
        if 0 <= ix < g.nx and 0 <= iy < g.ny:
            return ix, iy
        return None

    def rho_at(self, x, y):
        """Distance to the nearest obstacle (m); 0 outside the map (the world beyond the grid is not free)."""
        self.ensure()
        c = self._cell(x, y)
        return 0.0 if c is None else float(self._rho[c[1], c[0]])

    def rep_at(self, x, y):
        self.ensure()
        c = self._cell(x, y)
        return self.rep_max if c is None else float(self._rep[c[1], c[0]])

    def blocked(self, x, y):
        self.ensure()
        c = self._cell(x, y)
        return True if c is None else bool(self._lethal[c[1], c[0]])

    def away(self, x, y):
        """Unit vector pointing away from the nearest obstacle (gradient of the distance map) and the weight in 0..1 (U_rep relative to its value
        at 0.3 m of clearance): the repulsive steering input. (0, 0) when no obstacle is within the influence distance."""
        self.ensure()
        g = self.grid
        c = self._cell(x, y)
        if c is None:
            return (0.0, 0.0), 0.0
        ix, iy = c
        u = float(self._rep[iy, ix])
        if u <= 0.0:
            return (0.0, 0.0), 0.0
        x0, x1 = max(ix - 2, 0), min(ix + 2, g.nx - 1)
        y0, y1 = max(iy - 2, 0), min(iy + 2, g.ny - 1)
        gx = float(self._rho[iy, x1] - self._rho[iy, x0]) / max((x1 - x0) * g.res, 1e-9)
        gy = float(self._rho[y1, ix] - self._rho[y0, ix]) / max((y1 - y0) * g.res, 1e-9)
        n = math.hypot(gx, gy)
        if n < 1e-6:
            return (0.0, 0.0), 0.0
        p = self.p
        ref = 0.5 * p["eta"] * (1.0 / 0.3 - 1.0 / p["rho0_m"]) ** 2
        return (gx / n, gy / n), float(min(u / max(ref, 1e-9), 1.0))

    def attract(self, x, y, goal):
        """U_att at (x, y) for `goal` (quadratic near, conic far)."""
        p = self.p
        d = math.hypot(goal[0] - x, goal[1] - y)
        return 0.5 * p["zeta"] * d * d if d <= p["d_star_m"] else p["zeta"] * p["d_star_m"] * d - 0.5 * p["zeta"] * p["d_star_m"] ** 2

    # ------------------------------------------------------------------ picture
    def image(self, goal=None):
        """BGR heat map (ny, nx, 3), row 0 = the lowest y: low potential dark blue, high red, lethal cells white. With a goal the attractive
        potential is added (the total field the textbook method descends)."""
        self.ensure()
        g = self.grid
        u = np.minimum(self._rep / max(self.rep_max, 1e-9), 1.0)
        if goal is not None:
            ys, xs = np.mgrid[0:g.ny, 0:g.nx]
            wx, wy = g.ox + (xs + 0.5) * g.res, g.oy + (ys + 0.5) * g.res
            d = np.hypot(goal[0] - wx, goal[1] - wy)
            p = self.p
            att = np.where(d <= p["d_star_m"], 0.5 * p["zeta"] * d * d, p["zeta"] * p["d_star_m"] * d - 0.5 * p["zeta"] * p["d_star_m"] ** 2)
            u = np.clip(u + att / max(att.max(), 1e-9) * 0.35, 0.0, 1.0)
        img = cv2.applyColorMap((np.sqrt(u) * 255).astype(np.uint8), cv2.COLORMAP_JET)
        img[self._lethal] = (235, 235, 235)
        return img

    def summary(self):
        self.ensure()
        p = self.p
        return dict(mode="potential", lethal_radius_m=round(self.rad, 3), influence_m=p["rho0_m"], eta=p["eta"], cells_lethal=int(self._lethal.sum()),
                    cells_influenced=int((self._rep > 0).sum()))
