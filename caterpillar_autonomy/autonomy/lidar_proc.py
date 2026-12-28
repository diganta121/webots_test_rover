"""LiDAR processing for stage 5: scan filtering, occupancy grid, footprint clearance, A* and a path follower.
Scope is deliberately small (review item: obstacle stop and avoid only)."""
import functools
import heapq
import math

import cv2
import numpy as np

from .arena_edge import arena_rect, walls_allowed
from .mathutil import clamp, wrap
from .types import LidarScan


def filter_scan(scan, cfg, mask=None):
    """Range gate, remove self-hits on the body box, drop non-finite points. Points are in the robot frame.
    mask: an autonomy.selfmask.SelfMask with a LiDAR mask: returns of parts that stick out of the footprint (arm, mast, cables) go too."""
    lc, rb = cfg["lidar"], cfg["robot"]
    pts = scan.xy
    frac = getattr(scan, "frac", None)
    t0 = getattr(scan, "t0", None)
    if len(pts) == 0:
        return LidarScan(scan.t, pts, scan.n_raw, None, t0)
    fin = np.all(np.isfinite(pts), axis=1)
    pts = pts[fin]
    frac = frac[fin] if (frac is not None and len(frac) == len(fin)) else None
    r = np.hypot(pts[:, 0] - lc["x_m"], pts[:, 1] - lc["y_m"])
    keep = (r >= lc["min_range_m"]) & (r <= lc["max_range_m"])
    hl, hw = rb["length_m"] / 2.0, rb["width_m"] / 2.0
    keep &= ~((np.abs(pts[:, 0]) < hl) & (np.abs(pts[:, 1]) < hw))      # inside our own footprint
    for sec in lc.get("self_sectors") or []:                             # a part of the rover that sticks out of the body box (robot frame, from the LiDAR)
        b = np.arctan2(pts[:, 1] - lc["y_m"], pts[:, 0] - lc["x_m"]) - math.radians(float(sec["bearing_deg"]))
        keep &= ~((np.abs(np.arctan2(np.sin(b), np.cos(b))) <= math.radians(float(sec["half_deg"]))) & (r <= float(sec["max_m"])))
    if mask is not None:
        keep &= mask.lidar_keep(pts, lc)
    return LidarScan(scan.t, pts[keep], scan.n_raw, frac[keep] if frac is not None else None, t0)


def _rear_cells(grid, pose, length_m, width_m, dist_m, lateral_frac, step_m):
    """Yield the log-odds of every sampled grid cell behind the tail (None = outside the grid)."""
    hl, hw = 0.5 * length_m, 0.5 * width_m * lateral_frac
    for d in np.arange(hl, hl + dist_m + 1e-9, step_m):
        for y in (-hw, 0.0, hw):
            wx, wy = pose.to_world((-float(d), float(y)))
            ix, iy = grid.world_to_cell(wx, wy)
            yield float(grid.L[iy, ix]) if (0 <= ix < grid.nx and 0 <= iy < grid.ny) else None


def rear_on_trail(trail, pose, length_m, dist_m, tol_m=0.3, step_m=0.1):
    """True when every sample of the strip behind the rover (from the rear bumper to dist_m beyond it) lies within tol_m of the trail
    the rover itself drove (core.trail): floor it drove over is known free even where no sensor sees it (the LiDAR is blind behind)."""
    if not trail or pose is None:
        return False
    d = 0.5 * float(length_m)
    while d <= 0.5 * float(length_m) + dist_m + 1e-9:
        x, y = pose.x - d * math.cos(pose.yaw), pose.y - d * math.sin(pose.yaw)
        if min(math.hypot(x - tx, y - ty) for tx, ty in trail) > tol_m:
            return False
        d += step_m
    return True


def rear_known_free(grid, pose, length_m, width_m, dist_m, lateral_frac=0.8, step_m=0.05):
    """True only when the floor a reversing rover would sweep (behind its tail, dist_m long, the body width wide) has been OBSERVED free.
    A grid cell with log-odds exactly 0 was never seen by any sensor: reversing there is driving blind (found on the rover: the avoid
    back-off reversed into unexplored floor because nothing there looked like an obstacle). Returns (ok, unknown_fraction)."""
    if grid is None or pose is None:
        return False, 1.0
    n_total = n_unknown = 0
    for L in _rear_cells(grid, pose, length_m, width_m, dist_m, lateral_frac, step_m):
        n_total += 1
        if L is None or not (L < -1e-3) or L > grid.thresh:
            n_unknown += 1                          # outside the grid, never seen (0), or seen occupied: not known free
    return n_unknown == 0, (n_unknown / n_total if n_total else 1.0)


def rear_seen_blocked(grid, pose, length_m, width_m, dist_m, lateral_frac=0.8, step_m=0.05):
    """True when any floor cell behind the tail (same footprint as rear_known_free) was SEEN occupied, or the footprint leaves the grid.
    Unknown floor is NOT blocked here: this is the test for a short blind reverse (a rover without LiDAR never sees the floor behind)."""
    if grid is None or pose is None:
        return True
    return any(L is None or L > grid.thresh for L in _rear_cells(grid, pose, length_m, width_m, dist_m, lateral_frac, step_m))


def corridor_clearance(pts, direction, half_width, max_dist, min_points=1, start=0.0):
    """Distance from the robot origin to the nearest returns inside a straight corridor.
    direction = +1 forward, -1 backward. Requires `min_points` returns so a single noisy beam cannot stop us."""
    if pts is None or len(pts) == 0:
        return max_dist - start
    x = pts[:, 0] * direction
    sel = (x > start) & (np.abs(pts[:, 1]) < half_width) & (x < max_dist)       # only what is beyond the leading edge
    if sel.sum() < min_points:
        return max_dist - start
    xs = np.sort(x[sel])
    return float(xs[min_points - 1]) - start


def circle_clearance(pts, radius):
    """True if any return lies within `radius` of the robot centre (used to veto pivots)."""
    if pts is None or len(pts) == 0:
        return False
    return bool((np.hypot(pts[:, 0], pts[:, 1]) < radius).any())


class OccupancyGrid:
    """Log-odds grid in the world frame. Hits accumulate, free space decays old hits so that moved obstacles clear."""

    def __init__(self, cfg):
        lc = cfg["lidar"]
        self.res = lc["grid_res_m"]
        self.ox, self.oy = lc["grid_origin"]
        w, h = lc["grid_size_m"]
        self.nx, self.ny = int(w / self.res), int(h / self.res)
        self.L = np.zeros((self.ny, self.nx), np.float32)
        self.stamp = np.zeros((self.ny, self.nx), np.int32)      # scan number of the last hit of a cell (move_hits)
        self.hit, self.free = lc["hit_logodds"], lc["free_logodds"]
        self.thresh = lc["occ_thresh"]
        self.max_ray = lc["grid_max_ray_m"]
        self.lx, self.ly = lc["x_m"], lc["y_m"]
        self.rb = cfg["robot"]
        self.margin = cfg["safety"]["margin_m"]
        self.scans = 0
        self.extra = 0.0
        self._inflated = None
        self._inflated_mode = None
        self.rev = 0                                             # bumped on every change of the evidence (cache key of the potential field)
        self.cfg = cfg
        self._field = None
        self.prior = np.zeros((self.ny, self.nx), bool)          # arena walls, layout rocks, tag poles (LiDAR-visible)
        self.blind = np.zeros((self.ny, self.nx), bool)          # craters & other things the 2D LiDAR cannot see
        self.terrain = np.zeros((self.ny, self.nx), bool)        # V7: lethal terrain from the depth elevation map (steps, drops, steep slopes)
        self.stvl = np.zeros((self.ny, self.nx), bool)           # v8: height-band cells of the spatio-temporal voxel layer (autonomy/stvl.py)
        self.fence = np.zeros((self.ny, self.nx), bool)          # outside the course (keepin.py, competition.keep_in)
        self.marks = np.zeros((self.ny, self.nx), bool)          # v11 phase 3: spots where the safety corridor stopped the rover (navigator ESCAPE), kept for a cooldown
        self._marks_key = ()
        self.prior_version = 0
        self.rw = bool(cfg["slam"]["range_weighted_hits"])
        self.soft = None                                         # map3d: remembered-obstacle cost layer (float32 (ny, nx), 0..1); planner cost only
        self.soft_gain = 0.0

    def _dirty(self):
        self.rev += 1
        self._inflated = None

    @property
    def map_mode(self):
        return str(self.cfg["lidar"].get("map_mode", "potential")).lower()

    def field(self):
        """The potential-field view of this grid (autonomy/potential.py), built lazily and cached per grid revision."""
        if self._field is None:
            from .potential import PotentialField
            self._field = PotentialField(self, self.cfg)
        return self._field

    def set_soft(self, layer, gain):
        """Soft cost layer of remembered obstacles (persistent 3D map): float (ny, nx), 0..1 per cell, in this grid's cells (row 0 = lowest y);
        None or gain <= 0 removes it. It only makes A* steps dearer (potential.cost_map x (1 + gain * soft)); it is NOT part of occupied() or
        inflated(), so it never blocks a cell. Ignored in map_mode "binary". The grid revision is bumped only when the layer or gain changed."""
        if layer is None or gain is None or float(gain) <= 0.0:
            new, gain = None, 0.0
        else:
            new = np.asarray(layer, np.float32)
            if new.shape != (self.ny, self.nx):
                raise ValueError(f"soft layer shape {new.shape} != grid {(self.ny, self.nx)}")
            new = np.clip(np.nan_to_num(new, nan=0.0, posinf=1.0, neginf=0.0), 0.0, 1.0)
            if not new.any():
                new, gain = None, 0.0
        gain = float(gain)
        old = self.soft
        same = (old is None and new is None) or (old is not None and new is not None and gain == self.soft_gain and np.array_equal(old, new))
        if same:
            return
        self.soft, self.soft_gain = new, gain
        self._dirty()

    def set_extra(self, extra):
        if abs(extra - self.extra) > 1e-6:
            self.extra = extra
            self._dirty()

    def clear_mask(self, mask, value=0.0, below=None):
        """Reset the occupied evidence (L > 0) inside a bool mask (grid shape) to `value` (the 3D map says the ground there is walkable:
        a 2D range hit is a slope seen edge-on). Prior layers stay. Returns the number of cells cleared."""
        if mask is None or mask.shape != self.L.shape:
            return 0
        hit = mask & (self.L > 0)
        n = int(hit.sum())
        if n:
            self.L[hit] = float(value)
            self._dirty()
        return n

    def clear_near(self, x, y, r, value=0.0):
        """Forget the LiDAR / depth occupancy evidence within r metres of (x, y) (stale walls from pose drift). Prior layers stay.
        value = log-odds the cleared cells get: 0 = unknown, a small negative = weakly known free (so the back-off may reverse; real
        obstacles are re-marked by the next sensor hits)."""
        cx, cy = self.world_to_cell(x, y)
        rr = int(math.ceil(r / self.res))
        iy0, iy1 = max(cy - rr, 0), min(cy + rr + 1, self.ny)
        ix0, ix1 = max(cx - rr, 0), min(cx + rr + 1, self.nx)
        if iy0 >= iy1 or ix0 >= ix1:
            return 0
        yy, xx = np.mgrid[iy0:iy1, ix0:ix1]
        inside = (yy - cy) ** 2 + (xx - cx) ** 2 <= rr * rr
        n = int(((self.L[iy0:iy1, ix0:ix1] > 0) & inside).sum())
        self.L[iy0:iy1, ix0:ix1][inside] = float(value)
        self._dirty()
        return n

    def world_to_cell(self, x, y):
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def cell_to_world(self, ix, iy):
        return self.ox + (ix + 0.5) * self.res, self.oy + (iy + 0.5) * self.res

    # ------------------------------------------------------------------ prior / blind layers
    def _disc(self, mask, x, y, r):
        cx, cy = self.world_to_cell(x, y)
        rr = int(math.ceil(r / self.res))
        for iy in range(max(cy - rr, 0), min(cy + rr + 1, self.ny)):
            for ix in range(max(cx - rr, 0), min(cx + rr + 1, self.nx)):
                wx, wy = self.cell_to_world(ix, iy)
                if (wx - x) ** 2 + (wy - y) ** 2 <= max(r, self.res * 0.75) ** 2:
                    mask[iy, ix] = True

    def set_prior(self, cfg, rocks=True, poles=True):
        """Prior map from the arena layout (internal frame): outer walls (never with competition.no_walls), rocks, tag poles."""
        self.prior[:] = False
        x0, x1, y0, y1 = arena_rect(cfg) if walls_allowed(cfg) else (0.0,) * 4
        for (xa, ya, xb, yb) in ((x0, y0, x1, y0), (x0, y1, x1, y1), (x0, y0, x0, y1), (x1, y0, x1, y1)) if x1 > x0 else ():
            n = int(max(abs(xb - xa), abs(yb - ya)) / (self.res * 0.5)) + 1
            for k in range(n + 1):
                ix, iy = self.world_to_cell(xa + (xb - xa) * k / n, ya + (yb - ya) * k / n)
                if 0 <= ix < self.nx and 0 <= iy < self.ny:
                    self.prior[iy, ix] = True
        if rocks:
            for o in cfg["sim"]["obstacles"]:
                self._disc(self.prior, o["x"], o["y"], o["r"])
        if poles:
            for m in cfg["markers"].values():
                self._disc(self.prior, m["x"], m["y"], 0.06)
        self.prior_version += 1
        self._dirty()

    def set_blind(self, discs):
        """discs = [(x, y, r)] of craters (and similar). Replaces the layer."""
        self.blind[:] = False
        for x, y, r in discs:
            self._disc(self.blind, x, y, r)
        self._dirty()

    def visible_occupied(self):
        """What a 2D LiDAR can see: learned hits + the prior (used for scan matching)."""
        return (self.L > self.thresh) | self.prior

    def save(self, path):
        np.savez_compressed(path, L=self.L, blind=self.blind, res=self.res, ox=self.ox, oy=self.oy, nx=self.nx, ny=self.ny, scans=self.scans)

    def load(self, path):
        try:
            d = np.load(path)
            if int(d["nx"]) != self.nx or int(d["ny"]) != self.ny or abs(float(d["res"]) - self.res) > 1e-9:
                return False
            L, blind = np.asarray(d["L"], np.float32), np.asarray(d["blind"], bool)
            if L.shape != self.L.shape or blind.shape != self.blind.shape or not np.isfinite(L).all():
                return False                                   # corrupt: ignored, the grid stays empty
            self.L[:] = np.clip(L, -4.0, 6.0)
            self.blind[:] = blind
            self._dirty()
            return True
        except Exception:
            return False

    def move_hits(self, moves, since):
        """Pose corrections [(scan number, world transform T)], oldest first: the occupied cells hit after scan number `since` were drawn with the wrong pose.
        Each cell moves by the corrections that came after its last hit; a wall drawn between two corrections already has the first one in it.
        Older ones stay, and the cells left behind become unknown (the next scans say what is there). Returns the number of cells moved."""
        m = (self.stamp > since) & (self.stamp <= moves[-1][0]) & (self.L > 0)
        iy, ix = np.nonzero(m)
        if len(ix) == 0:
            return 0
        x, y = self.ox + (ix + 0.5) * self.res, self.oy + (iy + 0.5) * self.res
        A, T = [], np.zeros(3)
        for _, q in reversed(moves):                                   # T: this correction and all the later ones
            c, s = math.cos(T[2]), math.sin(T[2])
            T = np.array([T[0] + c * q[0] - s * q[1], T[1] + s * q[0] + c * q[1], T[2] + q[2]])
            A.append(T)
        T = np.array(A[::-1])[np.searchsorted([n for n, _ in moves], self.stamp[m], side="left")].T
        c, s = np.cos(T[2]), np.sin(T[2])
        nx = np.floor((T[0] + c * x - s * y - self.ox) / self.res).astype(int)
        ny = np.floor((T[1] + s * x + c * y - self.oy) / self.res).astype(int)
        val = self.L[m]
        self.L[m] = 0.0
        self.stamp[m] = 0
        ok = (nx >= 0) & (nx < self.nx) & (ny >= 0) & (ny < self.ny)
        np.maximum.at(self.L, (ny[ok], nx[ok]), val[ok])
        self.stamp[ny[ok], nx[ok]] = self.scans
        self._dirty()
        return int(ok.sum())

    def integrate(self, pose, pts_robot, free=True, trust=1.0, limit=None):
        """Add one scan. trust (0..1): the weight of this scan's evidence (an uncertain pose counts less). limit: no cell keeps more evidence
        than this either way, so that new readings overwrite old cells quickly (autonomy/map_keep.py: position sure). free=False only adds hits (depth-camera obstacles: their rays do not clear the 2D map).

        A beam whose return is beyond max_ray has no hit inside the grid, but the sensor did see the space up to max_ray: that part is
        free, so it clears (it used to be dropped, and an obstacle removed from a long-range arena stayed in the map for ever: the
        ghost of v10 T3). A hit is written only for beams that end within max_ray."""
        if len(pts_robot) == 0:
            return
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        ox, oy = pose.x + c * self.lx - s * self.ly, pose.y + s * self.lx + c * self.ly
        wx = pose.x + c * pts_robot[:, 0] - s * pts_robot[:, 1]
        wy = pose.y + s * pts_robot[:, 0] + c * pts_robot[:, 1]
        d = np.hypot(wx - ox, wy - oy)
        keep = d > 1e-6
        wx, wy, d = wx[keep], wy[keep], d[keep]
        if len(d) == 0:
            return
        # free space runs to the return, or to max_ray for a beam that returns farther
        dfree = np.minimum(d, self.max_ray)
        ex = ox + (wx - ox) * (dfree / d)
        ey = oy + (wy - oy) * (dfree / d)
        steps = int(self.max_ray / (self.res * 0.7)) + 1
        frac = np.linspace(0.0, 1.0, steps)[None, :]
        # sample each ray up to 92 percent of its free length (the hit cell itself is not free)
        fx = ox + (ex - ox)[:, None] * frac * 0.92
        fy = oy + (ey - oy)[:, None] * frac * 0.92
        valid = frac * dfree[:, None] <= dfree[:, None] * 0.92
        ix = ((fx - self.ox) / self.res).astype(int)
        iy = ((fy - self.oy) / self.res).astype(int)
        inb = valid & (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        if free:
            fr = np.zeros_like(self.L)
            fr[iy[inb], ix[inb]] = 1.0
            self.L += fr * self.free * trust
        reach = d <= self.max_ray                              # hits: only the returns inside the grid's range
        if reach.any():
            wx, wy, d = wx[reach], wy[reach], d[reach]
            hx = ((wx - self.ox) / self.res).astype(int)
            hy = ((wy - self.oy) / self.res).astype(int)
            ok = (hx >= 0) & (hx < self.nx) & (hy >= 0) & (hy < self.ny)
            hits = np.zeros_like(self.L)
            wgt = np.clip(1.15 - d[ok] / self.max_ray, 0.35, 1.0) if self.rw else 1.0      # far hits count less: refined up close
            hits[hy[ok], hx[ok]] = wgt
            self.L += hits * trust * ((self.hit - self.free) if free else self.hit)   # cancel the free update on hit cells, add the hit
            self.stamp[hits > 0] = self.scans + 1
        np.clip(self.L, -min(4.0, limit or 4.0), min(6.0, limit or 6.0), out=self.L)
        self.scans += 1
        self._dirty()

    def mark_occupied(self, pose, pts_robot, logodds):
        """Raise the cells of robot-frame points to at least `logodds` (a ceiling write, not an accumulation: writing the same row twice changes
        nothing). Used for evidence that is a GUESS, not a measured range: the depth camera's blind stop row (depth.blind_grid_logodds).
        Free-space rays still lower it like any stale hit. Returns the number of cells touched."""
        if len(pts_robot) == 0:
            return 0
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        wx = pose.x + c * pts_robot[:, 0] - s * pts_robot[:, 1]
        wy = pose.y + s * pts_robot[:, 0] + c * pts_robot[:, 1]
        ix, iy = ((wx - self.ox) / self.res).astype(int), ((wy - self.oy) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        if not ok.any():
            return 0
        self.L[iy[ok], ix[ok]] = np.maximum(self.L[iy[ok], ix[ok]], float(logodds))
        self.stamp[iy[ok], ix[ok]] = self.scans
        self._dirty()
        return int(ok.sum())

    def near_points(self, pose, radius, min_L=1.5, max_pts=600):
        """Robot-frame (forward, left) points of the MAPPED obstacle cells (learned evidence >= min_L, no prior / blind layers) within
        `radius` of `pose` = (x, y, yaw), thinned evenly to at most max_pts. The learned map as a safety source (world.kind learned): it
        stops the rover for things that nothing sees right now."""
        x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        k = int(math.ceil(radius / self.res))
        cx, cy = self.world_to_cell(x, y)
        ix0, ix1, iy0, iy1 = max(cx - k, 0), min(cx + k + 1, self.nx), max(cy - k, 0), min(cy + k + 1, self.ny)
        if ix0 >= ix1 or iy0 >= iy1:
            return np.zeros((0, 2))
        sub = self.L[iy0:iy1, ix0:ix1] >= float(min_L)
        iy, ix = np.nonzero(sub)
        if len(ix) == 0:
            return np.zeros((0, 2))
        wx = self.ox + (ix + ix0 + 0.5) * self.res - x
        wy = self.oy + (iy + iy0 + 0.5) * self.res - y
        near = np.hypot(wx, wy) <= radius
        wx, wy = wx[near], wy[near]
        if len(wx) > max_pts:
            sel = np.linspace(0, len(wx) - 1, int(max_pts)).astype(int)
            wx, wy = wx[sel], wy[sel]
        c, s = math.cos(yaw), math.sin(yaw)
        return np.stack([c * wx + s * wy, -s * wx + c * wy], 1)

    def set_terrain(self, mask):
        """Lethal terrain cells (bool, grid shape) from the elevation map; None clears. Bumps rev only when it changed."""
        new = np.zeros_like(self.terrain) if mask is None else np.asarray(mask, bool)
        if new.shape == self.terrain.shape and not np.array_equal(new, self.terrain):
            self.terrain = new
            self._dirty()

    def set_stvl(self, mask):
        """Voxel-layer cells (bool, grid shape); None clears. Bumps rev only when it changed."""
        new = np.zeros_like(self.stvl) if mask is None else np.asarray(mask, bool)
        if new.shape == self.stvl.shape and not np.array_equal(new, self.stvl):
            self.stvl = new
            self._dirty()

    def set_fence(self, mask):
        """Cells outside the course (keepin.py): a hard edge for every planner on this grid and on the published map."""
        if mask.shape == self.fence.shape and not np.array_equal(mask, self.fence):
            self.fence = mask
            self._dirty()

    def set_marks(self, discs):
        """discs = [(x, y, r)] of temporary block marks (navigator ESCAPE cooldown). Replaces the layer; bumps rev only when it changed."""
        key = tuple((round(float(x), 3), round(float(y), 3), round(float(r), 3)) for x, y, r in discs)
        if key == self._marks_key:
            return
        self._marks_key = key
        self.marks = np.zeros((self.ny, self.nx), bool)
        for x, y, r in key:
            self._disc(self.marks, x, y, r)
        self._dirty()

    def occupied(self):
        return (self.L > self.thresh) | self.prior | self.blind | self.terrain | self.stvl | self.marks | self.fence

    def body_radius_m(self):
        """The radius obstacles are inflated by (metres, before whole-cell rounding): footprint radius + safety margin + the avoidance extra.
        lidar.footprint_mode "real" (default, owner 2026-12-24): half the rover WIDTH, the swept half-width of a straight drive, so a gap wider than
        width + 2 x margin is passable; pivots are left to the safety supervisor's pivot-clearance veto. "circumscribed": the old half diagonal
        (passable only for gaps > diagonal + 2 x margin: ~1.1 m for the CAD rover)."""
        mode = str(self.cfg["lidar"].get("footprint_mode", "real")).lower()
        if mode == "circumscribed":
            body = 0.5 * math.hypot(self.rb["length_m"], self.rb["width_m"])
        else:
            body = 0.5 * float(self.rb["width_m"])
        return body + self.margin + self.extra

    def inflated(self):
        """The cells the rover body may not enter. potential mode: the lethal set of the potential field (same radius); binary mode: the old dilation."""
        if self._inflated is not None and self._inflated_mode != self.map_mode:
            self._inflated = None
        if self._inflated is None and self.map_mode == "potential":
            self._inflated = self.field().lethal_mask().copy()
            self._inflated_mode = "potential"
        elif self._inflated is None:
            self._inflated_mode = "binary"
            rad = self.body_radius_m()
            k = int(math.ceil(rad / self.res))
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
            self._inflated = cv2.dilate(self.occupied().astype(np.uint8), kernel) > 0
        return self._inflated

    def blocked_world(self, x, y):
        ix, iy = self.world_to_cell(x, y)
        if not (0 <= ix < self.nx and 0 <= iy < self.ny):
            return True
        return bool(self.inflated()[iy, ix])


NBRS = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142))      # A* neighbour order: bit k of a step_ok mask = NBRS[k]


def _free_start_window(grid, occ, sx, sy, keepout):
    """Start inside the INFLATION margin: around the start, out to the inflation radius, only cells closer to an occupied cell than
    min(keepout, the start's own clearance) (less half a cell) stay blocked (occupied cells always do), so A* may leave the margin instead of being boxed
    in (depth_yolo sim: a crater stamped 0.2 m too near left the rover 0.14 m from 'occupied' with a 0.30 m margin and a 0.18 m clearing:
    no path, 12 s, FAULT). It never plans through occupied cells, nor closer to them than where it already stands, nor closer than the
    body keep-out. Edits `occ` in place; does nothing when the start is outside the margin (the old behaviour, bit for bit)."""
    field = grid.field()
    rho = field.rho_map()                            # distance to the nearest occupied cell (m)
    if not (0 <= sy < grid.ny and 0 <= sx < grid.nx):
        return False
    rad = field.rad
    if rho[sy, sx] > rad:
        return False
    need = min(keepout, float(rho[sy, sx])) - 0.5 * grid.res          # half a cell: the distance map is quantised
    k = int(math.ceil(rad / grid.res))
    y0, y1, x0, x1 = max(sy - k, 0), min(sy + k + 1, grid.ny), max(sx - k, 0), min(sx + k + 1, grid.nx)
    yy, xx = np.ogrid[y0:y1, x0:x1]
    near = (yy - sy) ** 2 + (xx - sx) ** 2 <= k * k
    r = rho[y0:y1, x0:x1]
    occ[y0:y1, x0:x1][near & (r >= need) & (r > 0.0)] = False
    return True


GOAL_TOL_M = 0.2                                 # astar: the disc around the goal that is treated as free


def astar(grid, start, goal, goal_tol=GOAL_TOL_M, cost_extra=None, step_ok=None, block=None, seg_ok=None, info=None):
    """8-connected A* on the inflated grid. start/goal are world (x, y). Returns list of world waypoints or None.
    The start cell and a small disc around the goal are treated as free (we may begin inside the inflation).

    V7 terrain hook (autonomy/terrain/planner.py). All optional; with all of them None the paths are the old ones, bit for bit
    (tests/test_terrain_planner.py compares against a copy of the old function on random grids):
      cost_extra  float (ny, nx) step-cost multiplier >= 1 (terrain: 1 + w_terrain * soft cost); multiplies the potential-field one
      step_ok     bool (8, ny, nx): a step FROM cell (iy, ix) in direction NBRS[k] is allowed (terrain: heading vs slope limits).
                  Not applied to steps that start inside the start clearing (the rover may stand on ground it could not have planned
                  onto: it must be able to leave it)
      block       bool (ny, nx): extra blocked cells, ALREADY inflated (ORed into grid.inflated() before the start / goal clearing)
      seg_ok      callable(a, b) -> bool: a line-of-sight shortcut in _prune must pass it too (terrain: heading along the segment)
      info        dict, filled with cost (sum of the step costs in metres, multipliers included; inf when no path) and expanded
    Speed: flat padded lists (no bounds checks, no dicts): ~2x the old loop."""
    occ = grid.inflated().copy()
    if block is not None:
        occ |= np.asarray(block, bool)
    pot = grid.field().cost_map() if grid.map_mode == "potential" else None      # potential field: clearance costs extra, lethal cells stay blocked
    if cost_extra is None:
        mult = pot
    else:
        ce = np.asarray(cost_extra, np.float32)
        mult = ce if pot is None else (pot * ce).astype(np.float32)
    if info is not None:
        info.update(cost=math.inf, expanded=0)
    sx, sy = grid.world_to_cell(*start)
    gx, gy = grid.world_to_cell(*goal)
    if not (0 <= sx < grid.nx and 0 <= sy < grid.ny and 0 <= gx < grid.nx and 0 <= gy < grid.ny):
        return None
    keepout = float(grid.cfg["lidar"]["start_keepout_m"])
    r0 = int(keepout / grid.res)                    # just the body: we may start inside the inflation, but must leave it quickly
    inside_margin = _free_start_window(grid, occ, sx, sy, keepout)
    occ[max(sy - r0, 0):sy + r0 + 1, max(sx - r0, 0):sx + r0 + 1] = False
    if inside_margin:
        # Standing inside the margin may free the INFLATION, never the occupied cells themselves: the clearing square (keep-out, up to the potential
        # field's lethal radius) can cover a thin wall and the cells behind it, and a route through the wall would then be planned (found
        # with the CAD rover, lethal radius 0.5 m: tests/test_start_margin.py). The start cell itself stays free.
        raw = grid.occupied()
        raw[sy, sx] = False
        occ |= raw
    rg = int(goal_tol / grid.res)
    occ[max(gy - rg, 0):gy + rg + 1, max(gx - rg, 0):gx + rg + 1] = False
    # Column-major layout with a blocked 1-cell border: index = (ix + 1) * H + (iy + 1). Index order == (ix, iy) tuple order, so the
    # heap breaks ties exactly as the old (f, g, (ix, iy)) entries did; the border replaces the bounds checks.
    nx, ny = grid.nx, grid.ny
    H = ny + 2
    pad = np.ones((nx + 2, H), bool)
    pad[1:-1, 1:-1] = occ.T
    occl = pad.ravel().tolist()                      # plain lists: indexing a numpy array element by element is the slow part of this loop
    ml = None
    if mult is not None:
        mp = np.ones((nx + 2, H), np.float32)
        mp[1:-1, 1:-1] = np.asarray(mult, np.float32).T
        ml = mp.ravel().tolist()
    okl = None
    if step_ok is not None:
        so = np.asarray(step_ok, bool)
        bits = np.zeros((ny, nx), np.uint8)
        for k in range(len(NBRS)):
            bits |= (so[k].astype(np.uint8) << k)
        bits[max(sy - r0, 0):sy + r0 + 1, max(sx - r0, 0):sx + r0 + 1] = 255
        bp = np.full((nx + 2, H), 255, np.uint8)
        bp[1:-1, 1:-1] = bits.T
        okl = bp.ravel().tolist()
    s, gi = (sx + 1) * H + sy + 1, (gx + 1) * H + gy + 1
    # heuristic per cell: sqrt of an exact integer sum = math.hypot of the old loop, bit for bit (both correctly rounded)
    hx = (np.arange(nx + 2, dtype=np.float64) - (gx + 1))[:, None]
    hy = (np.arange(H, dtype=np.float64) - (gy + 1))[None, :]
    hl = np.sqrt(hx * hx + hy * hy).ravel().tolist()
    N = (nx + 2) * H
    g = [1e18] * N
    came = [-1] * N
    g[s] = 0.0
    found, n_exp = _search(s, gi, g, came, occl, ml, okl, hl, H)
    if info is not None:
        info["expanded"] = n_exp
    if not found:
        return None
    cur = gi
    cells = [cur]
    while came[cur] >= 0:
        cur = came[cur]
        cells.append(cur)
    cells.reverse()
    if info is not None:
        info["cost"] = g[gi] * grid.res
    path = [grid.cell_to_world(c // H - 1, c % H - 1) for c in cells]
    if cost_extra is None and step_ok is None and block is None and seg_ok is None:
        return _prune(path, grid)
    return _prune(path, grid, mult=mult, seg_ok=seg_ok, block=None if block is None else _occ_full(grid, block))


def _search(s, gi, g, came, occl, ml, okl, hl, H):
    """The A* loop of astar on flat padded lists (three copies: plain / multiplier / multiplier + step mask, so the common cases pay
    nothing for the hooks). Heap entries (f, g, index): index order == (ix, iy) order, the old tie-break."""
    push, pop = heapq.heappush, heapq.heappop
    openq = [(0.0, 0.0, s)]
    n_exp = 0
    if ml is None and okl is None:
        nb = [(dx * H + dy, c) for dx, dy, c in NBRS]
        while openq:
            _, gc, cur = pop(openq)
            if cur == gi:
                return True, n_exp
            if gc > g[cur]:
                continue
            n_exp += 1
            for d, cost in nb:
                n = cur + d
                if occl[n]:
                    continue
                ng = gc + cost
                if ng < g[n]:
                    g[n] = ng
                    came[n] = cur
                    push(openq, (ng + hl[n], ng, n))
        return False, n_exp
    if ml is None:
        ml = [1.0] * len(occl)                         # cost * 0.5 * (1 + 1) == cost exactly
    if okl is None:
        nb = [(dx * H + dy, c * 0.5) for dx, dy, c in NBRS]
        while openq:
            _, gc, cur = pop(openq)
            if cur == gi:
                return True, n_exp
            if gc > g[cur]:
                continue
            n_exp += 1
            mc = ml[cur]
            for d, ch in nb:
                n = cur + d
                if occl[n]:
                    continue
                ng = gc + ch * (mc + ml[n])
                if ng < g[n]:
                    g[n] = ng
                    came[n] = cur
                    push(openq, (ng + hl[n], ng, n))
        return False, n_exp
    nb = [(dx * H + dy, c * 0.5, 1 << k) for k, (dx, dy, c) in enumerate(NBRS)]
    while openq:
        _, gc, cur = pop(openq)
        if cur == gi:
            return True, n_exp
        if gc > g[cur]:
            continue
        n_exp += 1
        mc = ml[cur]
        bt = okl[cur]
        for d, ch, bit in nb:
            n = cur + d
            if occl[n] or not bt & bit:
                continue
            ng = gc + ch * (mc + ml[n])
            if ng < g[n]:
                g[n] = ng
                came[n] = cur
                push(openq, (ng + hl[n], ng, n))
    return False, n_exp


def _occ_full(grid, block):
    """grid.inflated() | block (the cells a terrain plan may not cross)."""
    return grid.inflated() | np.asarray(block, bool)


def _line_free(grid, a, b, skip_start=0.0, skip_end=0.0):
    """True if the straight segment a->b stays out of the inflated obstacles (ends can be ignored). Vectorised: one numpy lookup per segment."""
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(2, int(length / (grid.res * 0.5)))
    t = np.linspace(0.0, 1.0, n + 1)
    d = length * t
    keep = (d >= skip_start) & (d <= length - skip_end)
    ix = ((a[0] + (b[0] - a[0]) * t - grid.ox) / grid.res).astype(int)[keep]
    iy = ((a[1] + (b[1] - a[1]) * t - grid.oy) / grid.res).astype(int)[keep]
    if ix.size == 0:
        return True
    if ((ix < 0) | (ix >= grid.nx) | (iy < 0) | (iy >= grid.ny)).any():
        return False
    return not bool(grid.inflated()[iy, ix].any())


line_free = _line_free


def _line_cost(grid, mult, a, b):
    """Integral of the potential-field step-cost multiplier along the straight segment a -> b (vectorised)."""
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(2, int(length / (grid.res * 0.5)))
    t = np.linspace(0.0, 1.0, n + 1)
    ix = ((a[0] + (b[0] - a[0]) * t - grid.ox) / grid.res).astype(int)
    iy = ((a[1] + (b[1] - a[1]) * t - grid.oy) / grid.res).astype(int)
    ok = (ix >= 0) & (ix < grid.nx) & (iy >= 0) & (iy < grid.ny)
    m = np.where(ok, mult[np.clip(iy, 0, grid.ny - 1), np.clip(ix, 0, grid.nx - 1)], mult.max())
    return float(m.mean()) * length


def _step_costs(grid, mult, path):
    """[_line_cost(grid, mult, a, b) for each consecutive pair], vectorised for the A* steps (one cell, straight or diagonal: 3 samples
    each, the same float operations as _line_cost, so the same numbers); any longer segment falls back to _line_cost."""
    P = np.asarray(path, np.float64)
    if len(P) < 2:
        return []
    A, B = P[:-1], P[1:]
    length = np.hypot(B[:, 0] - A[:, 0], B[:, 1] - A[:, 1])
    if (np.floor(length / (grid.res * 0.5)) > 2).any():
        return [_line_cost(grid, mult, a, b) for a, b in zip(path[:-1], path[1:])]
    t = np.linspace(0.0, 1.0, 3)[None, :]
    ix = ((A[:, :1] + (B[:, :1] - A[:, :1]) * t - grid.ox) / grid.res).astype(int)
    iy = ((A[:, 1:] + (B[:, 1:] - A[:, 1:]) * t - grid.oy) / grid.res).astype(int)
    ok = (ix >= 0) & (ix < grid.nx) & (iy >= 0) & (iy < grid.ny)
    m = np.where(ok, mult[np.clip(iy, 0, grid.ny - 1), np.clip(ix, 0, grid.nx - 1)], mult.max())
    mm = m.mean(axis=1)
    return [float(v) * math.hypot(b[0] - a[0], b[1] - a[1]) for v, a, b in zip(mm, path[:-1], path[1:])]


def _mask_line_free(grid, mask, a, b):
    """True if the straight segment a -> b crosses no True cell of `mask` (grid shape) and stays on the grid."""
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(2, int(length / (grid.res * 0.5)))
    t = np.linspace(0.0, 1.0, n + 1)
    ix = ((a[0] + (b[0] - a[0]) * t - grid.ox) / grid.res).astype(int)
    iy = ((a[1] + (b[1] - a[1]) * t - grid.oy) / grid.res).astype(int)
    if ((ix < 0) | (ix >= grid.nx) | (iy < 0) | (iy >= grid.ny)).any():
        return False
    return not bool(mask[iy, ix].any())


_AUTO = object()


def _prune(path, grid, mult=_AUTO, seg_ok=None, block=None):
    """Line-of-sight smoothing: drop intermediate waypoints that are not needed. In potential-field mode a shortcut must also not cost more
    (integral of the clearance cost) than the A* route it replaces, so smoothing never drags the path back against an obstacle.
    V7 (astar's terrain hook): mult = the combined step-cost multiplier A* used (default: the potential field's, as before), block = the
    blocked cells incl. the extra terrain block (a shortcut may not cross them), seg_ok(a, b) = an extra check of each shortcut (heading
    vs the slope limits). With the defaults this is the old function."""
    if len(path) < 3:
        return path
    if mult is _AUTO:
        mult = grid.field().cost_map() if grid.map_mode == "potential" else None
    if mult is not None:
        seg = _step_costs(grid, mult, path)
        cum = np.concatenate([[0.0], np.cumsum(seg)])
    occ = grid.inflated() if block is None else np.asarray(block, bool)
    n = len(path)

    def cost_ok(i, j):
        return mult is None or _line_cost(grid, mult, path[i], path[j]) <= (cum[j] - cum[i]) * 1.02 + 1e-9

    # From each kept waypoint i take the LARGEST j > i that is visible (and cheap enough, and passes seg_ok). Visibility is NOT monotone in j
    # (a later waypoint can be visible again after a blocked one), so a binary search (calib-lab c944a6a, added for the 120 ms replan cost,
    # fuzz_core I7) returns some visible/blocked boundary, not the farthest one: it changed 42 of 63 replans of a sim run and moved the SLAM
    # crossing test's pose error 4x. So: the exact back-scan, but its dominant cost, the per-segment occupancy lookup, is done for a
    # batch of candidate segments at once (one numpy lookup per batch, sampling identical to _line_free / _mask_line_free).
    out, i = [path[0]], 0
    while i < n - 1:
        best, hi = i + 1, n - 1                          # j == i + 1 is an A* step: always ok (also near the start / goal clearing)
        while hi >= i + 2:
            lo = max(i + 2, hi - _PRUNE_BATCH + 1)
            free = _segments_free(grid, occ, path[i], path[lo:hi + 1])
            for k in range(len(free) - 1, -1, -1):       # descending j
                j = lo + k
                if free[k] and cost_ok(i, j) and (seg_ok is None or seg_ok(path[i], path[j])):
                    best = j
                    break
            if best > i + 1:
                break
            hi = lo - 1
        out.append(path[best])
        i = best
    return out


_PRUNE_BATCH = 48                                        # candidate segments looked up per numpy call in _prune (speed only, not the result)


@functools.lru_cache(maxsize=1024)
def _unit_ts(n):
    return np.linspace(0.0, 1.0, n + 1)


def _segments_free(grid, occ, a, ends):
    """[segment a -> b free of the True cells of `occ` and on the grid, for b in ends]: the same sample points as _line_free /
    _mask_line_free (n = max(2, int(length / (res / 2))), linspace, int cell index) for all segments in ONE lookup."""
    ns = [max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (grid.res * 0.5))) for b in ends]
    cnt = np.asarray(ns) + 1
    t = np.concatenate([_unit_ts(n) for n in ns])
    B = np.asarray(ends, np.float64)
    dx = np.repeat(B[:, 0] - a[0], cnt)
    dy = np.repeat(B[:, 1] - a[1], cnt)
    ix = ((a[0] + dx * t - grid.ox) / grid.res).astype(int)
    iy = ((a[1] + dy * t - grid.oy) / grid.res).astype(int)
    bad = (ix < 0) | (ix >= grid.nx) | (iy < 0) | (iy >= grid.ny)
    bad |= occ[np.clip(iy, 0, grid.ny - 1), np.clip(ix, 0, grid.nx - 1)]
    starts = np.concatenate([[0], np.cumsum(cnt)[:-1]])
    return ~np.logical_or.reduceat(bad, starts)


class PathFollower:
    """Pure pursuit. Returns (v, w, done)."""

    def __init__(self, cfg):
        self.look = 0.45
        self.v_max = cfg["approach"]["v_max_mps"]
        self.v_min = cfg["approach"]["v_min_mps"]
        self.k_w = cfg["approach"]["k_w"]
        self.turn_only = math.radians(cfg["approach"]["turn_only_deg"])
        self.path, self.idx = [], 0
        self.target = (0.0, 0.0)      # the point steered at in the last step

    def set_path(self, path):
        self.path, self.idx = path or [], 0

    def _steer_away(self, pose, tx, ty, err, grid):
        """Potential-field steering: blend the pure-pursuit direction with the unit vector away from the nearest obstacle, weighted by the repulsive
        potential there, and limit how far this may turn the heading (lidar.field.apf_max_deg). Zero far from obstacles."""
        f = grid.field()
        (ax, ay), wgt = f.away(pose.x, pose.y)
        if wgt <= 0.0:
            return err
        p = f.p
        d = math.hypot(tx - pose.x, ty - pose.y) or 1.0
        vx, vy = (tx - pose.x) / d + p["apf_gain"] * wgt * ax, (ty - pose.y) / d + p["apf_gain"] * wgt * ay
        lim = math.radians(p["apf_max_deg"])
        return wrap(err + clamp(wrap(math.atan2(vy, vx) - math.atan2(ty - pose.y, tx - pose.x)), -lim, lim))

    def step(self, pose, v_cap, grid=None):
        """grid (optional): do not cut corners through obstacles - if the straight line to the look-ahead point is blocked,
        steer at the next waypoint instead."""
        if not self.path:
            return 0.0, 0.0, True
        while self.idx < len(self.path) - 1 and math.hypot(self.path[self.idx][0] - pose.x, self.path[self.idx][1] - pose.y) < 0.2:
            self.idx += 1
        tx, ty = self.path[min(self.idx, len(self.path) - 1)]
        for k in range(self.idx, len(self.path)):
            tx, ty = self.path[k]
            if math.hypot(tx - pose.x, ty - pose.y) >= self.look:
                break
        if grid is not None and not _line_free(grid, (pose.x, pose.y), (tx, ty), skip_start=0.2):
            tx, ty = self.path[min(self.idx, len(self.path) - 1)]
        self.target = (tx, ty)
        err = wrap(math.atan2(ty - pose.y, tx - pose.x) - pose.yaw)
        err_w = err                                   # the steering error; the speed keeps following the plain pure-pursuit error (no stopping to turn away)
        if grid is not None and grid.map_mode == "potential":
            err_w = self._steer_away(pose, tx, ty, err, grid)
        gx, gy = self.path[-1]
        if self.idx >= len(self.path) - 1 and math.hypot(gx - pose.x, gy - pose.y) < 0.15:
            return 0.0, 0.0, True
        v = 0.0 if abs(err) > self.turn_only else clamp(self.v_max * math.cos(err) ** 2, self.v_min, min(self.v_max, v_cap))
        return v, clamp(self.k_w * err_w, -1.0, 1.0), False
