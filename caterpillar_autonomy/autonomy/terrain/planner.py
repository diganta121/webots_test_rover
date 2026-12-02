"""Global planner on the traversability cost (PLN-01): A* of lidar_proc on the occupancy grid + the terrain layers.

    path, cost, why = plan(grid, trav, safe, start, goal, cfg)

  grid   lidar_proc.OccupancyGrid (binary or potential map mode; its lethal set / clearance cost are used unchanged)
  trav   traversability.Traversability after update() (cost 0..1, lethal, reason, gx / gy -> slope_along), or None = terrain off:
         then this IS lidar_proc.astar (same path, bit for bit)
  safe   safe_memory.SafeMemory or None: the soft cost becomes safe.apply(trav.cost, trav.lethal) (proven ground cheaper, bad dearer)
  start, goal  world (x, y)
  -> path [(x, y) world] (pruned, like astar) or [] when there is none; cost = A* cost in metres (step length x the multipliers;
     inf when none); why = '' or the reason, naming the REASONS of the blocking cells ("blocked by step / drop cells").

What the search does (lidar_proc.astar's terrain hook):
  * blocked   = grid.inflated() (occupancy + prior + craters + grid.terrain, i.e. what the core already put in) OR the trav lethal cells
                that are not in the grid yet, inflated by the SAME radius (body + margin + avoidance extra, whole cells): the lethal set is
                never smaller than the old inflation (invariant 16) and terrain lethal is inflated exactly like occupancy.
  * step cost = length x potential-field multiplier (map_mode potential, as today) x (1 + w_terrain x soft cost)
  * heading   = a step whose direction gives |pitch| > max_slope or |roll| > max_side_slope on the fitted plane of its source OR
                destination cell (trav.slope_along) is not allowed: a slope between the side limit and the head-on limit is climbed
                head-on (or diagonally, while the roll stays under the side limit: switchbacks), never traversed along its contour.
                Line-of-sight pruning checks the same along each shortcut, at its real heading.
  * the route stays A* (invariant 16: no gradient descent); the safety supervisor stays the last word (nothing here drives).

Why: when no path exists, the same A* runs once more WITHOUT the terrain (occupancy only). No path then -> "blocked by obstacles
(occupancy grid)"; a path -> the terrain cells in its swept corridor (lethal by reason, plus heading violations along it as slope /
side_slope) are what blocks it: "blocked by step / drop cells".
"""
from __future__ import annotations

import copy
import math
import time

import cv2
import numpy as np

from ..lidar_proc import NBRS, astar

REASON_NAMES = {0: "ok", 1: "slope", 2: "side_slope", 3: "step", 4: "rough", 5: "drop", 6: "unknown", 7: "obstacle"}   # = traversability.REASONS

DEFAULTS = {
    "w_terrain": 4.0,          # step cost x (1 + w_terrain * soft cost): soft cost 0.5 (half way to a limit) = 3x the length. The risk slider
                               # (terrain.risk) shapes the soft cost itself; this says how much the planner pays for it against distance.
    "plan": {
        "heading_check": True,  # per-step pitch / roll check against the trav limits (side slope only head-on)
        "goal_tol_m": 0.2,      # as lidar_proc.astar: a disc around the goal is free (the goal may sit in an inflation)
        "why": True,            # on failure, run the relaxed search to name the blocking terrain (costs one more A*)
    },
}


def planner_cfg(cfg):
    """DEFAULTS <- cfg['terrain'] (w_terrain, plan {...})."""
    tc = {}
    try:
        tc = dict((cfg or {}).get("terrain", {}) or {})
    except AttributeError:
        tc = {}
    out = {"w_terrain": float(tc.get("w_terrain", DEFAULTS["w_terrain"])), "plan": dict(DEFAULTS["plan"])}
    out["plan"].update(tc.get("plan") or {})
    return out


def inflation_radius(grid):
    """The radius the grid inflates obstacles by, in whole cells (k) - the same for both map modes (potential.PotentialField.ensure)."""
    rad = 0.5 * math.hypot(grid.rb["length_m"], grid.rb["width_m"]) + grid.margin + grid.extra
    return int(math.ceil(rad / grid.res))


class TerrainPlanner:
    """plan() with the per-map layers cached (trav rev, safe rev, grid rev / extra / mode, parameters)."""

    def __init__(self, cfg=None, log=None):
        self.cfg = cfg
        self.log = log
        self._key = None
        self._lay = None
        self._idx_key = None
        self._idx = None
        self.last = {}

    # ------------------------------------------------------------------ resampling trav grid -> occupancy grid
    def _index(self, grid, trav):
        key = (grid.nx, grid.ny, round(grid.res, 6), round(grid.ox, 6), round(grid.oy, 6),
               trav.shape, round(float(trav.res), 6), round(float(trav.ox), 6), round(float(trav.oy), 6))
        if key == self._idx_key:
            return self._idx
        tny, tnx = trav.shape
        same = (tnx, tny, round(float(trav.res), 6), round(float(trav.ox), 6), round(float(trav.oy), 6)) == \
            (grid.nx, grid.ny, round(grid.res, 6), round(grid.ox, 6), round(grid.oy, 6))
        if same:
            self._idx = None
        else:
            iy, ix = np.mgrid[0:grid.ny, 0:grid.nx]
            wx, wy = grid.ox + (ix + 0.5) * grid.res, grid.oy + (iy + 0.5) * grid.res
            ex = np.floor((wx - trav.ox) / trav.res).astype(np.int64)
            ey = np.floor((wy - trav.oy) / trav.res).astype(np.int64)
            ok = (ex >= 0) & (ex < tnx) & (ey >= 0) & (ey < tny)
            self._idx = (np.clip(ey, 0, tny - 1), np.clip(ex, 0, tnx - 1), ok)
        self._idx_key = key
        return self._idx

    def _rs(self, a, idx, fill):
        if idx is None:
            return a
        ey, ex, ok = idx
        return np.where(ok, a[ey, ex], fill)

    # ------------------------------------------------------------------ layers
    def limits(self, trav):
        L = dict(getattr(trav, "limits", None) or {})
        return math.radians(float(L.get("max_slope_deg", 18.0))), math.radians(float(L.get("max_side_slope_deg", 12.0)))

    def layers(self, grid, trav, safe):
        pc = planner_cfg(self.cfg)
        w = pc["w_terrain"]
        hc = bool(pc["plan"]["heading_check"])
        pl, rl = self.limits(trav)
        key = (id(trav), trav.rev, id(safe), getattr(safe, "rev", None), id(grid), grid.rev, round(grid.extra, 4), grid.map_mode,
               w, hc, pl, rl)
        if key == self._key and self._lay is not None:
            return self._lay
        idx = self._index(grid, trav)
        soft = np.asarray(trav.cost, np.float32)
        lethal_t = np.asarray(trav.lethal, bool)
        safe_used = False
        if safe is not None:
            try:
                soft = safe.apply(soft, lethal_t)
                safe_used = True
            except ValueError as e:                                   # other geometry: plan without the memory, say so once
                if self.log:
                    self.log(f"terrain planner: safe memory not used ({e})", "WARN")
        soft = self._rs(np.clip(soft, 0.0, 1.0), idx, 0.0).astype(np.float32)
        lethal = self._rs(lethal_t, idx, False)
        reason = self._rs(np.asarray(trav.reason, np.uint8), idx, 0)
        cost_extra = (1.0 + w * soft).astype(np.float32)
        new = lethal & ~grid.occupied()
        block = None
        if new.any():
            k = inflation_radius(grid)
            kern = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
            block = cv2.dilate(new.astype(np.uint8), kern) > 0
        step_ok = None
        if hc:
            step_ok = np.ones((len(NBRS), grid.ny, grid.nx), bool)
            for k, (dx, dy, _c) in enumerate(NBRS):
                p, r = trav.slope_along(math.atan2(dy, dx))
                ok = ~((np.abs(p) > pl + 1e-9) | (np.abs(r) > rl + 1e-9))        # nan (no plane) -> ok
                ok = self._rs(ok, idx, True)
                dst = np.ones_like(ok)                                          # the destination cell must allow this heading too
                ys = slice(max(dy, 0), grid.ny + min(dy, 0))
                xs = slice(max(dx, 0), grid.nx + min(dx, 0))
                yd = slice(max(-dy, 0), grid.ny + min(-dy, 0))
                xd = slice(max(-dx, 0), grid.nx + min(-dx, 0))
                dst[yd, xd] = ok[ys, xs]
                step_ok[k] = ok & dst
        self._lay = dict(cost_extra=cost_extra, block=block, step_ok=step_ok, lethal=lethal, reason=reason, soft=soft, pl=pl, rl=rl,
                         safe_used=safe_used, hc=hc)
        self._key = key
        return self._lay

    # ------------------------------------------------------------------ heading along a segment
    def _seg_pr(self, trav, a, b):
        """(pitch, roll) arrays (rad) of the trav cells along the segment a -> b at its heading (nan = no plane)."""
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(2, int(L / (float(trav.res) * 0.5)))
        t = np.linspace(0.0, 1.0, n + 1)
        x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
        ix = np.floor((x - trav.ox) / trav.res).astype(np.int64)
        iy = np.floor((y - trav.oy) / trav.res).astype(np.int64)
        ny, nx = trav.shape
        ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        if not ok.any():
            return np.zeros(0), np.zeros(0)
        return trav.slope_along(math.atan2(b[1] - a[1], b[0] - a[0]), ix[ok], iy[ok])

    def seg_ok_fn(self, trav, lay):
        if not lay["hc"]:
            return None
        pl, rl = lay["pl"], lay["rl"]

        def seg_ok(a, b):
            p, r = self._seg_pr(trav, a, b)
            return not bool(((np.abs(p) > pl + 1e-9) | (np.abs(r) > rl + 1e-9)).any())
        return seg_ok

    # ------------------------------------------------------------------ plan
    def plan(self, grid, trav, safe, start, goal):
        t0 = time.perf_counter()
        pc = planner_cfg(self.cfg)
        tol = float(pc["plan"]["goal_tol_m"])
        info = {}
        if trav is None or getattr(trav, "shape", (0, 0)) == (0, 0) or not np.asarray(trav.cost).size:
            path = astar(grid, start, goal, tol, info=info)        # terrain off / not computed yet: today's planner
            why = "" if path is not None else self._why_plain(grid, start, goal)
            self.last = dict(ms=round((time.perf_counter() - t0) * 1e3, 2), terrain=False, expanded=info.get("expanded", 0), why=why)
            return (path or []), (info.get("cost", math.inf) if path is not None else math.inf), why
        lay = self.layers(grid, trav, safe)
        t1 = time.perf_counter()
        path = astar(grid, start, goal, tol, cost_extra=lay["cost_extra"], step_ok=lay["step_ok"], block=lay["block"],
                     seg_ok=self.seg_ok_fn(trav, lay), info=info)
        t2 = time.perf_counter()
        why, counts = "", {}
        if path is None:
            why, counts = self._why(grid, trav, lay, start, goal, tol) if pc["plan"]["why"] else ("no path (terrain)", {})
        self.last = dict(ms=round((time.perf_counter() - t0) * 1e3, 2), layers_ms=round((t1 - t0) * 1e3, 2),
                         astar_ms=round((t2 - t1) * 1e3, 2), terrain=True, expanded=info.get("expanded", 0), why=why, blocking=counts,
                         safe_used=lay["safe_used"], n=len(path or []))
        return (path or []), (info.get("cost", math.inf) if path is not None else math.inf), why

    # ------------------------------------------------------------------ why
    @staticmethod
    def _outside(grid, p):
        ix, iy = grid.world_to_cell(*p)
        return not (0 <= ix < grid.nx and 0 <= iy < grid.ny)

    def _why_plain(self, grid, start, goal):
        if self._outside(grid, start) or self._outside(grid, goal):
            return "start or goal outside the map"
        return "blocked by obstacles (occupancy grid: rocks, walls, craters)"

    def _why(self, grid, trav, lay, start, goal, tol):
        if self._outside(grid, start) or self._outside(grid, goal):
            return "start or goal outside the map", {}
        g0 = grid
        if grid.terrain.any():                                     # the core put terrain lethal into the grid: plan without it
            g0 = copy.copy(grid)
            g0.terrain = np.zeros_like(grid.terrain)
            g0._inflated = None
            g0._field = None
        relaxed = astar(g0, start, goal, tol)
        if relaxed is None:
            return "blocked by obstacles (occupancy grid: rocks, walls, craters)", {}
        counts = {}
        # terrain-lethal cells in the corridor the relaxed route sweeps (the inflation radius on both sides)
        k = inflation_radius(grid)
        cor = np.zeros((grid.ny, grid.nx), np.uint8)
        pts = np.array([((x - grid.ox) / grid.res - 0.5, (y - grid.oy) / grid.res - 0.5) for x, y in relaxed])
        cv2.polylines(cor, [np.round(pts * 16).astype(np.int32)], False, 1, thickness=2 * k + 1, lineType=cv2.LINE_8, shift=4)
        hit = cor.astype(bool) & lay["lethal"]
        if hit.any():
            codes, n = np.unique(lay["reason"][hit], return_counts=True)
            for c, m in zip(codes.tolist(), n.tolist()):
                nm = REASON_NAMES.get(int(c), str(c))
                if nm != "ok":
                    counts[nm] = counts.get(nm, 0) + int(m)
        # heading violations along the relaxed route (a side slope it would traverse, a hill it would climb too steeply)
        if lay["hc"]:
            for a, b in zip(relaxed[:-1], relaxed[1:]):
                p, r = self._seg_pr(trav, a, b)
                if p.size:
                    nsl = int((np.abs(p) > lay["pl"] + 1e-9).sum())
                    nss = int(((np.abs(r) > lay["rl"] + 1e-9) & ~(np.abs(p) > lay["pl"] + 1e-9)).sum())
                    if nsl:
                        counts["slope"] = counts.get("slope", 0) + nsl
                    if nss:
                        counts["side_slope"] = counts.get("side_slope", 0) + nss
        if not counts:
            return "no path with the terrain limits (blocked near the start or the goal)", counts
        names = [nm for nm, _ in sorted(counts.items(), key=lambda kv: -kv[1])]
        return f"blocked by {' / '.join(names)} cells", counts


_DEFAULT = TerrainPlanner()


def plan(grid, trav, safe, start, goal, cfg):
    """Module-level entry (PROMPT_v7 section 6 contract); keeps the layer cache between calls."""
    _DEFAULT.cfg = cfg
    return _DEFAULT.plan(grid, trav, safe, start, goal)
