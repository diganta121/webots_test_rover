"""LiDAR processing for stage 5: scan filtering, occupancy grid, footprint clearance, A* and a path follower.
Scope is deliberately small (review item: obstacle stop and avoid only)."""
import heapq
import math

import cv2
import numpy as np

from .mathutil import clamp, wrap
from .types import LidarScan


def filter_scan(scan, cfg):
    """Range gate, remove self-hits on the body box, drop non-finite points. Points are in the robot frame."""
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
    return LidarScan(scan.t, pts[keep], scan.n_raw, frac[keep] if frac is not None else None, t0)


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
        self.prior_version = 0
        self.rw = bool(cfg["slam"]["range_weighted_hits"])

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

    def set_extra(self, extra):
        if abs(extra - self.extra) > 1e-6:
            self.extra = extra
            self._dirty()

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
        """Prior map from the arena layout (internal frame): outer walls, rocks, tag poles."""
        self.prior[:] = False
        a = cfg["sim"]["arena"]
        x0, x1, y0, y1 = a["cx"] - a["w"] / 2, a["cx"] + a["w"] / 2, a["cy"] - a["h"] / 2, a["cy"] + a["h"] / 2
        for (xa, ya, xb, yb) in ((x0, y0, x1, y0), (x0, y1, x1, y1), (x0, y0, x0, y1), (x1, y0, x1, y1)):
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
            self.L[:] = d["L"]
            self.blind[:] = d["blind"]
            self._dirty()
            return True
        except Exception:
            return False

    def integrate(self, pose, pts_robot, free=True):
        """Add one scan. free=False only adds hits (depth-camera obstacles: their rays do not clear the 2D map)."""
        if len(pts_robot) == 0:
            return
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        ox, oy = pose.x + c * self.lx - s * self.ly, pose.y + s * self.lx + c * self.ly
        wx = pose.x + c * pts_robot[:, 0] - s * pts_robot[:, 1]
        wy = pose.y + s * pts_robot[:, 0] + c * pts_robot[:, 1]
        d = np.hypot(wx - ox, wy - oy)
        reach = d <= self.max_ray
        wx, wy, d = wx[reach], wy[reach], d[reach]
        if len(d) == 0:
            return
        steps = int(self.max_ray / (self.res * 0.7)) + 1
        frac = np.linspace(0.0, 1.0, steps)[None, :]
        # sample each ray up to 85 percent of its length (free space), skipping the hit cell
        fx = ox + (wx - ox)[:, None] * frac * 0.92
        fy = oy + (wy - oy)[:, None] * frac * 0.92
        valid = frac * d[:, None] <= d[:, None] * 0.92
        ix = ((fx - self.ox) / self.res).astype(int)
        iy = ((fy - self.oy) / self.res).astype(int)
        inb = valid & (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        if free:
            fr = np.zeros_like(self.L)
            fr[iy[inb], ix[inb]] = 1.0
            self.L += fr * self.free
        hx = ((wx - self.ox) / self.res).astype(int)
        hy = ((wy - self.oy) / self.res).astype(int)
        ok = (hx >= 0) & (hx < self.nx) & (hy >= 0) & (hy < self.ny)
        hits = np.zeros_like(self.L)
        wgt = np.clip(1.15 - d[ok] / self.max_ray, 0.35, 1.0) if self.rw else 1.0      # far hits count less: refined up close
        hits[hy[ok], hx[ok]] = wgt
        self.L += hits * ((self.hit - self.free) if free else self.hit)   # cancel the free update on hit cells, add the hit
        np.clip(self.L, -4.0, 6.0, out=self.L)
        self.scans += 1
        self._dirty()

    def set_terrain(self, mask):
        """Lethal terrain cells (bool, grid shape) from the elevation map; None clears. Bumps rev only when it changed."""
        new = np.zeros_like(self.terrain) if mask is None else np.asarray(mask, bool)
        if new.shape == self.terrain.shape and not np.array_equal(new, self.terrain):
            self.terrain = new
            self._dirty()

    def occupied(self):
        return (self.L > self.thresh) | self.prior | self.blind | self.terrain

    def inflated(self):
        """The cells the rover body may not enter. potential mode: the lethal set of the potential field (same radius); binary mode: the old dilation."""
        if self._inflated is not None and self._inflated_mode != self.map_mode:
            self._inflated = None
        if self._inflated is None and self.map_mode == "potential":
            self._inflated = self.field().lethal_mask().copy()
            self._inflated_mode = "potential"
        elif self._inflated is None:
            self._inflated_mode = "binary"
            rad = 0.5 * math.hypot(self.rb["length_m"], self.rb["width_m"]) + self.margin + self.extra
            k = int(math.ceil(rad / self.res))
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
            self._inflated = cv2.dilate(self.occupied().astype(np.uint8), kernel) > 0
        return self._inflated

    def blocked_world(self, x, y):
        ix, iy = self.world_to_cell(x, y)
        if not (0 <= ix < self.nx and 0 <= iy < self.ny):
            return True
        return bool(self.inflated()[iy, ix])


def astar(grid, start, goal, goal_tol=0.2):
    """8-connected A* on the inflated grid. start/goal are world (x, y). Returns list of world waypoints or None.
    The start cell and a small disc around the goal are treated as free (we may begin inside the inflation)."""
    occ = grid.inflated().copy()
    mult = grid.field().cost_map().tolist() if grid.map_mode == "potential" else None      # potential field: clearance costs extra, lethal cells stay blocked
    sx, sy = grid.world_to_cell(*start)
    gx, gy = grid.world_to_cell(*goal)
    if not (0 <= sx < grid.nx and 0 <= sy < grid.ny and 0 <= gx < grid.nx and 0 <= gy < grid.ny):
        return None
    r0 = int(0.18 / grid.res)                       # just the body: we may start inside the inflation, but must leave it quickly
    occ[max(sy - r0, 0):sy + r0 + 1, max(sx - r0, 0):sx + r0 + 1] = False
    rg = int(goal_tol / grid.res)
    occ[max(gy - rg, 0):gy + rg + 1, max(gx - rg, 0):gx + rg + 1] = False
    occl = occ.tolist()                              # plain lists: indexing a numpy array element by element is the slow part of this loop
    nbrs = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
    openq = [(0.0, 0.0, (sx, sy))]
    g = {(sx, sy): 0.0}
    came = {}
    while openq:
        _, gc, cur = heapq.heappop(openq)
        if cur == (gx, gy):
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            path.reverse()
            return _prune([grid.cell_to_world(*c) for c in path], grid)
        if gc > g.get(cur, 1e18):
            continue
        for dx, dy, cost in nbrs:
            nx_, ny_ = cur[0] + dx, cur[1] + dy
            if not (0 <= nx_ < grid.nx and 0 <= ny_ < grid.ny) or occl[ny_][nx_]:
                continue
            ng = gc + (cost * 0.5 * (mult[cur[1]][cur[0]] + mult[ny_][nx_]) if mult is not None else cost)
            if ng < g.get((nx_, ny_), 1e18):
                g[(nx_, ny_)] = ng
                came[(nx_, ny_)] = cur
                h = math.hypot(gx - nx_, gy - ny_)
                heapq.heappush(openq, (ng + h, ng, (nx_, ny_)))
    return None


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


def _prune(path, grid):
    """Line-of-sight smoothing: drop intermediate waypoints that are not needed. In potential-field mode a shortcut must also not cost more
    (integral of the clearance cost) than the A* route it replaces, so smoothing never drags the path back against an obstacle."""
    if len(path) < 3:
        return path
    mult = grid.field().cost_map() if grid.map_mode == "potential" else None
    if mult is not None:
        seg = [_line_cost(grid, mult, a, b) for a, b in zip(path[:-1], path[1:])]
        cum = np.concatenate([[0.0], np.cumsum(seg)])
    def ok(i, j):
        return _line_free(grid, path[i], path[j]) and (mult is None or _line_cost(grid, mult, path[i], path[j]) <= (cum[j] - cum[i]) * 1.02 + 1e-9)

    # farthest visible waypoint by an exponential, then binary search: ~2 log n segment checks per kept waypoint instead of up to n
    # (the old back-scan from the path end cost up to 120 ms per replan on a laptop, inside the control tick; fuzz_core I7)
    n = len(path)
    out, i = [path[0]], 0
    while i < n - 1:
        good, step = i + 1, 1
        while True:
            j = min(i + 1 + step, n - 1)
            if not ok(i, j):
                bad = j
                break
            good = j
            if j == n - 1:
                bad = None
                break
            step *= 2
        if bad is not None:
            while bad - good > 1:
                mid = (good + bad) // 2
                if ok(i, mid):
                    good = mid
                else:
                    bad = mid
        out.append(path[good])
        i = good
    return out


class PathFollower:
    """Pure pursuit. Returns (v, w, done)."""

    def __init__(self, cfg):
        self.look = 0.45
        self.v_max = cfg["approach"]["v_max_mps"]
        self.v_min = cfg["approach"]["v_min_mps"]
        self.k_w = cfg["approach"]["k_w"]
        self.turn_only = math.radians(cfg["approach"]["turn_only_deg"])
        self.path, self.idx = [], 0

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
        err = wrap(math.atan2(ty - pose.y, tx - pose.x) - pose.yaw)
        err_w = err                                   # the steering error; the speed keeps following the plain pure-pursuit error (no stopping to turn away)
        if grid is not None and grid.map_mode == "potential":
            err_w = self._steer_away(pose, tx, ty, err, grid)
        gx, gy = self.path[-1]
        if self.idx >= len(self.path) - 1 and math.hypot(gx - pose.x, gy - pose.y) < 0.15:
            return 0.0, 0.0, True
        v = 0.0 if abs(err) > self.turn_only else clamp(self.v_max * math.cos(err) ** 2, self.v_min, min(self.v_max, v_cap))
        return v, clamp(self.k_w * err_w, -1.0, 1.0), False
