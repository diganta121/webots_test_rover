"""PLN-01: global planner on the traversability cost (autonomy/terrain/planner.py) and the terrain hook of lidar_proc.astar.

Synthetic scenes (tests/terrain_scenes.py) on the hardware-profile grid (0.50 x 0.45 m rover, 200 x 120 cells of 5 cm).
    python -m unittest tests.test_terrain_planner -v
PNGs of every scene: python tools/plan_debug_png.py (writes data_v7/plan_debug/*.png)."""
import heapq
import math
import time
import unittest

import numpy as np

import tests  # noqa: F401  (temp config / data dirs)
from autonomy import lidar_proc as lp
from autonomy.lidar_proc import NBRS, _line_cost, _line_free, astar
from autonomy.terrain.planner import TerrainPlanner, plan
from autonomy.terrain.safe_memory import SafeMemory
from tests.terrain_scenes import build, cfg_grid, xy


# ----------------------------------------------------------------------------- the planner before V7, verbatim (reference)
def old_astar(grid, start, goal, goal_tol=0.2):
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
            return old_prune([grid.cell_to_world(*c) for c in path], grid)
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


def old_prune(path, grid):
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


# ----------------------------------------------------------------------------- helpers
def samples(path, step=0.025):
    """Points every `step` m along the polyline, with the heading of their segment."""
    out = []
    for a, b in zip(path[:-1], path[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(L / step))
        th = math.atan2(b[1] - a[1], b[0] - a[0])
        for k in range(n + 1):
            t = k / n
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, th))
    return out


def cells(trav, pts):
    ix = np.array([int((p[0] - trav.ox) // trav.res) for p in pts])
    iy = np.array([int((p[1] - trav.oy) // trav.res) for p in pts])
    return ix, iy


def tilt_along(trav, path, skip=0.0):
    """(max |pitch|, max |roll|) in degrees over the path, each point at its segment heading (points within `skip` m of the ends
    left out: the start / goal clearing)."""
    pts = [p for p in samples(path) if math.hypot(p[0] - path[0][0], p[1] - path[0][1]) >= skip
           and math.hypot(p[0] - path[-1][0], p[1] - path[-1][1]) >= skip]
    ix, iy = cells(trav, pts)
    th = np.array([p[2] for p in pts])
    p, r = trav.slope_along(th, ix, iy)
    return math.degrees(float(np.nanmax(np.abs(p)))), math.degrees(float(np.nanmax(np.abs(r))))


def on_lethal(trav, path):
    ix, iy = cells(trav, samples(path))
    return int(trav.lethal[iy, ix].sum())


def min_lethal_dist(trav, path):
    ys, xs = np.nonzero(trav.lethal)
    if xs.size == 0:
        return math.inf
    lx, ly = trav.ox + (xs + 0.5) * trav.res, trav.oy + (ys + 0.5) * trav.res
    return min(float(np.min(np.hypot(lx - p[0], ly - p[1]))) for p in samples(path, 0.05))


def no_power_throttling():
    """Windows 11 throttles a background console process (EcoQoS) after it idles: measured 20x slower A* after a 3 s sleep on this
    laptop. Opt this process out for timing measurements (fails soft elsewhere). Returns True when applied."""
    try:
        import ctypes
        from ctypes import wintypes

        class PPTS(ctypes.Structure):
            _fields_ = [("Version", wintypes.ULONG), ("ControlMask", wintypes.ULONG), ("StateMask", wintypes.ULONG)]
        k = ctypes.windll.kernel32
        k.GetCurrentProcess.restype = wintypes.HANDLE
        k.SetProcessInformation.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD]
        s = PPTS(1, 0x1, 0)                        # PROCESS_POWER_THROTTLING_EXECUTION_SPEED, state 0 = off
        return bool(k.SetProcessInformation(k.GetCurrentProcess(), 4, ctypes.byref(s), ctypes.sizeof(s)))   # 4 = ProcessPowerThrottling
    except Exception:                              # noqa: BLE001  (not Windows / old Windows)
        return False


def run(scene, w=None, risk=0.3, safe=None, profile="hardware", mode="potential"):
    cfg, grid, trav, emap, s, g = build(scene, risk=risk, profile=profile, mode=mode)
    if w is not None:
        cfg["terrain"] = dict(cfg.get("terrain") or {}, w_terrain=w)
    tp = TerrainPlanner(cfg)
    path, cost, why = tp.plan(grid, trav, safe, s, g)
    return path, cost, why, trav, grid, tp


# ----------------------------------------------------------------------------- the astar hook
class AstarHookTests(unittest.TestCase):
    def test_default_paths_are_the_old_planner_bit_for_bit(self):
        rng = np.random.default_rng(7)
        n = 0
        for profile in ("hardware", "webots"):
            for mode in ("binary", "potential"):
                cfg, g = cfg_grid(profile, mode)
                for _ in range(14):
                    g._disc(g.blind, rng.uniform(1.5, 7.5), rng.uniform(0.3, 4.7), rng.uniform(0.05, 0.3))
                g._dirty()
                for _ in range(25):
                    s = (rng.uniform(-0.4, 9.4), rng.uniform(-0.4, 5.4))
                    e = (rng.uniform(-0.4, 9.4), rng.uniform(-0.4, 5.4))
                    tol = float(rng.choice([0.2, 0.0, 0.5]))
                    self.assertEqual(astar(g, s, e, tol), old_astar(g, s, e, tol), (profile, mode, s, e, tol))
                    n += 1
        self.assertEqual(n, 100)

    def test_step_ok_mask_forbids_directions(self):
        cfg, g = cfg_grid("hardware", "binary")
        so = np.ones((8, g.ny, g.nx), bool)
        for k, (dx, dy, c) in enumerate(NBRS):
            if dx > 0:
                so[k] = False                           # no step with a +x component anywhere
        self.assertIsNotNone(astar(g, (1.0, 2.5), (8.0, 2.5)))
        self.assertIsNone(astar(g, (1.0, 2.5), (8.0, 2.5), step_ok=so))
        self.assertIsNotNone(astar(g, (8.0, 2.5), (1.0, 2.5), step_ok=so))

    def test_cost_extra_bends_the_path_and_reports_the_cost(self):
        cfg, g = cfg_grid("hardware", "binary")
        X, Y = xy(g)
        ce = np.where((np.abs(X - 4.5) < 0.5) & (Y < 4.0), 20.0, 1.0).astype(np.float32)
        info = {}
        p = astar(g, (1.0, 2.0), (8.0, 2.0), cost_extra=ce, info=info)
        self.assertIsNotNone(p)
        self.assertGreater(max(q[1] for q in p), 4.0)                    # went round the expensive band, over its open end
        self.assertTrue(math.isfinite(info["cost"]) and info["cost"] > 7.0)
        p0 = astar(g, (1.0, 2.0), (8.0, 2.0), info=info)
        self.assertLess(max(q[1] for q in p0), 2.1)

    def test_block_mask_is_blocked_and_pruning_respects_it(self):
        cfg, g = cfg_grid("hardware", "potential")
        X, Y = xy(g)
        blk = (np.abs(X - 4.5) < 0.3) & (Y < 3.5)
        p = astar(g, (1.0, 2.0), (8.0, 2.0), block=blk)
        self.assertIsNotNone(p)
        for a, b in zip(p[:-1], p[1:]):
            self.assertTrue(lp._mask_line_free(g, blk, a, b))


# ----------------------------------------------------------------------------- the terrain planner
class TerrainPlannerTests(unittest.TestCase):
    def test_terrain_off_is_todays_planner(self):
        for scene in ("hill_steep", "basin_ramp"):
            cfg, grid, trav, emap, s, g = build(scene, put_in_grid=False)
            path, cost, why = plan(grid, None, None, s, g, cfg)
            self.assertEqual(path, astar(grid, s, g))
            self.assertEqual(why, "")
            self.assertTrue(math.isfinite(cost))

    def test_goes_around_a_hill_steeper_than_the_limit(self):
        for w in (None, 0.0):                                             # with and without the soft cost
            path, cost, why, trav, grid, tp = run("hill_steep", w=w)
            self.assertTrue(path, why)
            self.assertEqual(on_lethal(trav, path), 0)
            self.assertGreater(min(math.hypot(x - 4.5, y - 2.5) for x, y, _ in samples(path)), 1.2)   # outside the 25 deg cone
            self.assertGreater(min_lethal_dist(trav, path), grid.field().rad - 0.06)                 # inflated like an obstacle

    def test_crosses_a_hill_under_the_limit(self):
        path, cost, why, trav, grid, tp = run("hill_gentle", w=0.0)      # 8 deg: nothing in the way but the soft cost
        self.assertTrue(path, why)
        self.assertLess(min(math.hypot(x - 4.5, y - 2.5) for x, y, _ in samples(path)), 0.3)
        p, r = tilt_along(trav, path)
        self.assertLessEqual(p, 18.0 + 0.5)
        path_w, *_ = run("hill_gentle")                                   # with the default soft cost it may go round (cheaper)
        self.assertTrue(path_w)

    def test_climbs_a_15_deg_ridge_head_on(self):
        path, cost, why, trav, grid, tp = run("ridge_15")
        self.assertTrue(path, why)
        self.assertLess(max(abs(y - 2.5) for x, y, _ in samples(path)), 0.3)          # straight over it
        p, r = tilt_along(trav, path, skip=0.2)
        self.assertGreater(p, 12.0)                                                     # it really climbs (more than the side limit)
        self.assertLessEqual(p, 18.0 + 1e-6)
        self.assertLessEqual(r, 12.0 + 1e-6)

    def test_side_slope_only_head_on_or_under_the_side_limit(self):
        # 15 deg: under max_slope 18 (head-on OK), over max_side_slope 12 (never along the contour)
        path, cost, why, trav, grid, tp = run("side_strip_15", w=0.0)
        self.assertTrue(path, why)
        self.assertEqual(int(trav.lethal.sum()), 0)                                    # not lethal: only direction-restricted
        p, r = tilt_along(trav, path, skip=0.2)
        self.assertLessEqual(r, 12.0 + 1e-6)
        self.assertLessEqual(p, 18.0 + 1e-6)
        straight = [(1.0, 2.5), (8.0, 2.5)]
        self.assertGreater(tilt_along(trav, straight, skip=0.2)[1], 14.0)              # the straight line would roll 15 deg
        self.assertGreater(max(abs(y - 2.5) for x, y, _ in samples(path)), 0.5)
        # head-on across the same strip: straight
        path, cost, why, trav, grid, tp = run("side_strip_15_headon", w=0.0)
        self.assertTrue(path, why)
        self.assertLess(max(abs(x - 4.5) for x, y, _ in samples(path)), 0.15)
        # 8 deg (under the side limit): straight along it
        path, cost, why, trav, grid, tp = run("side_strip_8", w=0.0)
        self.assertTrue(path, why)
        self.assertLess(max(abs(y - 2.5) for x, y, _ in samples(path)), 0.1)

    def test_drop_ring_is_entered_by_its_ramp(self):
        path, cost, why, trav, grid, tp = run("basin_ramp")
        self.assertTrue(path, why)
        self.assertEqual(on_lethal(trav, path), 0)
        pts = samples(path)
        first_in = next(p for p in pts if math.hypot(p[0] - 5.0, p[1] - 2.5) < 1.5)
        self.assertLess(first_in[0], 5.0 - 1.0)                                         # crossed the rim on the west side ...
        self.assertLess(abs(first_in[1] - 2.5), 0.8)                                    # ... inside the ramp corridor
        self.assertGreater(path[0][0], 8.0)                                             # and it started from the east

    def test_goal_on_a_plateau_is_unreachable_and_why_names_step(self):
        path, cost, why, trav, grid, tp = run("plateau")
        self.assertEqual(path, [])
        self.assertEqual(cost, math.inf)
        self.assertIn("step", why)
        self.assertTrue(why.startswith("blocked by"))

    def test_goal_walled_in_by_rocks_says_occupancy(self):
        cfg, grid, trav, emap, s, g = build("hill_gentle")
        for a in np.linspace(0, 2 * math.pi, 60):
            grid._disc(grid.blind, 7.0 + 0.8 * math.cos(a), 2.5 + 0.8 * math.sin(a), 0.08)
        grid._dirty()
        path, cost, why = TerrainPlanner(cfg).plan(grid, trav, None, s, (7.0, 2.5))
        self.assertEqual(path, [])
        self.assertIn("occupancy", why)

    def test_risk_slider_changes_the_route_through_a_rough_patch_never_through_lethal(self):
        lo, _c0, _w0, trav0, grid, _tp = run("rough", risk=0.0)
        hi, _c1, _w1, trav1, grid, _tp = run("rough", risk=1.0)
        self.assertTrue(lo and hi)

        def in_patch(path):
            return sum(1 for x, y, _ in samples(path) if abs(x - 4.5) < 0.8 and abs(y - 2.5) < 1.4)     # the patch less a 0.2 m rim
        self.assertEqual(in_patch(lo), 0)                       # cautious: around the patch
        self.assertGreater(in_patch(hi), 10)                    # bold: through it
        for path, trav in ((lo, trav0), (hi, trav1)):
            self.assertGreater(int(trav.lethal.sum()), 0)       # the box in the patch is lethal at every risk
            self.assertEqual(on_lethal(trav, path), 0)
            self.assertGreater(min_lethal_dist(trav, path), grid.field().rad - 0.06)

    def test_safe_memory_bad_ground_is_avoided(self):
        cfg, grid, trav, emap, s, g = build("hill_gentle")
        cfg["terrain"] = dict(cfg.get("terrain") or {}, w_terrain=0.0)
        tp = TerrainPlanner(cfg)
        p0, *_ = tp.plan(grid, trav, None, (1.0, 1.0), (8.0, 1.0))
        self.assertLess(max(abs(y - 1.0) for x, y, _ in samples(p0)), 0.1)
        cfg["terrain"]["w_terrain"] = 4.0
        sm = SafeMemory.like(emap, cfg)
        sm.mark_driven(np.array([(4.0, -0.4), (5.0, -0.4), (5.0, 2.0), (4.0, 2.0)]), 1.0, False, "tilt")
        p1, *_ = tp.plan(grid, trav, sm, (1.0, 1.0), (8.0, 1.0))
        self.assertTrue(tp.last["safe_used"])
        self.assertGreater(max(y for x, y, _ in samples(p1)), 2.0)                       # round the bad band

    def test_layers_are_cached_until_something_changes(self):
        cfg, grid, trav, emap, s, g = build("ridge_15")
        tp = TerrainPlanner(cfg)
        l1 = tp.layers(grid, trav, None)
        self.assertIs(tp.layers(grid, trav, None), l1)
        trav.rev += 1
        self.assertIsNot(tp.layers(grid, trav, None), l1)

    def test_plan_time(self):
        """Gate p95 < 50 ms (PLN-01) on a 200 x 120 map with every scene merged; asserted loosely here (the laptop is shared by
        several agents: wall-clock spikes are not the planner). tools/plan_debug_png.py --bench measures it properly."""
        from tests import terrain_scenes as ts
        fn = ts.add(ts.cone(2.0, 1.2, 0.8, 25.0), ts.side_strip(3.6, 4.6, 15.0), ts.plateau(7.5, 1.5, 0.6, 0.3),
                    ts.rough_patch(5.0, 2.0, 0.8, 0.8), ts.basin_with_ramp(5.0, 2.0, 0.6, 0.2, 1.2, 10.0))
        cfg, grid, trav, emap, s, g = build((fn, (0.5, 0.5), (8.5, 4.5)))
        tp = TerrainPlanner(cfg)
        thr = no_power_throttling()
        rng = np.random.default_rng(3)
        ms, fails = [], 0
        tp.plan(grid, trav, None, (0.5, 0.5), (8.5, 4.5))
        free = np.argwhere(~grid.inflated() & ~tp.layers(grid, trav, None)["lethal"])
        for _ in range(30):
            a, b = free[rng.integers(len(free))], free[rng.integers(len(free))]
            st, gl = grid.cell_to_world(a[1], a[0]), grid.cell_to_world(b[1], b[0])
            best = math.inf
            for _rep in range(3):              # min of 3: the laptop is shared by several agents
                t0 = time.perf_counter()
                path, cost, why = tp.plan(grid, trav, None, st, gl)
                best = min(best, (time.perf_counter() - t0) * 1e3)
            ms.append(best)
            fails += not path
        p50, p95 = np.percentile(ms, [50, 95])
        print(f"\n  plan time over 30 random routes: p50 {p50:.1f} ms, p95 {p95:.1f} ms, max {max(ms):.1f} ms, {fails} unreachable (power throttling off: {thr})")
        self.assertLess(p50, 50.0)
        self.assertLess(p95, 100.0)


if __name__ == "__main__":
    unittest.main()
