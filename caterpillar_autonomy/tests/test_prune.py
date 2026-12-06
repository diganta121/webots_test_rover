"""_prune (autonomy/lidar_proc.py) must return the FARTHEST visible waypoint from each kept waypoint, exactly like the plain back-scan.
Visibility along a path is not monotone, so the binary search of calib-lab c944a6a returned other waypoints (a regression of the SLAM crossing
test).  python -m unittest tests.test_prune -v"""
import math
import time
import unittest

import numpy as np

import tests  # noqa: F401  (temp config / data dirs)
from autonomy import lidar_proc as lp
from autonomy.lidar_proc import _line_cost, _line_free, _mask_line_free, _prune, _step_costs, astar
from tests.terrain_scenes import cfg_grid


def reference_prune(path, grid, mult=lp._AUTO, seg_ok=None, block=None):
    """The back-scan, written the slow obvious way (one _line_free / _mask_line_free call per candidate)."""
    if len(path) < 3:
        return path
    if mult is lp._AUTO:
        mult = grid.field().cost_map() if grid.map_mode == "potential" else None
    if mult is not None:
        cum = np.concatenate([[0.0], np.cumsum(_step_costs(grid, mult, path))])
    occ = None if block is None else np.asarray(block, bool)       # as astar passes it: already inflated | terrain block

    def ok(i, j):
        if j == i + 1:
            return True
        free = _line_free(grid, path[i], path[j]) if occ is None else _mask_line_free(grid, occ, path[i], path[j])
        cheap = mult is None or _line_cost(grid, mult, path[i], path[j]) <= (cum[j] - cum[i]) * 1.02 + 1e-9
        return free and cheap and (seg_ok is None or seg_ok(path[i], path[j]))

    out, i, n = [path[0]], 0, len(path)
    while i < n - 1:
        j = n - 1
        while j > i + 1 and not ok(i, j):
            j -= 1
        out.append(path[j])
        i = j
    return out


def raw_astar(grid, s, e, tol=0.2, **kw):
    """astar without the smoothing (the unpruned grid path)."""
    saved = lp._prune
    lp._prune = lambda path, grid, **k: path
    try:
        return astar(grid, s, e, tol, **kw)
    finally:
        lp._prune = saved


def scene(profile, mode, seed, n_obst=18):
    rng = np.random.default_rng(seed)
    cfg, g = cfg_grid(profile, mode)
    for _ in range(n_obst):
        g._disc(g.blind, rng.uniform(1.0, 8.0), rng.uniform(0.3, 4.7), rng.uniform(0.05, 0.4))
    g._dirty()
    return rng, g


class PruneIsTheBackScanTests(unittest.TestCase):
    def test_matches_the_reference_on_random_astar_paths(self):
        n = longer = 0
        for profile in ("hardware", "webots"):
            for mode in ("binary", "potential"):
                for seed in range(4):
                    rng, g = scene(profile, mode, seed)
                    for _ in range(6):
                        s = (rng.uniform(0.0, 9.0), rng.uniform(0.0, 5.0))
                        e = (rng.uniform(0.0, 9.0), rng.uniform(0.0, 5.0))
                        raw = raw_astar(g, s, e)
                        if not raw or len(raw) < 3:
                            continue
                        got, want = _prune(raw, g), reference_prune(raw, g)
                        self.assertEqual(got, want, (profile, mode, seed, s, e))
                        n += 1
                        longer += len(want) < len(raw)
        self.assertGreater(n, 40)
        self.assertGreater(longer, 20)                    # the smoothing really removed waypoints (the test is not vacuous)

    def test_matches_with_a_block_mask_and_a_segment_check(self):
        rng, g = scene("hardware", "potential", 11)
        block = np.zeros((g.ny, g.nx), bool)
        block[40:80, 90:100] = True                       # a terrain wall the shortcuts may not cross
        block = lp._occ_full(g, block)                    # what astar hands to _prune
        seg_ok = lambda a, b: math.hypot(b[0] - a[0], b[1] - a[1]) < 2.0       # an extra per-shortcut rule
        n = 0
        for _ in range(12):
            s = (rng.uniform(0.0, 9.0), rng.uniform(0.0, 5.0))
            e = (rng.uniform(0.0, 9.0), rng.uniform(0.0, 5.0))
            raw = raw_astar(g, s, e, block=block)
            if not raw or len(raw) < 3:
                continue
            self.assertEqual(_prune(raw, g, block=block), reference_prune(raw, g, block=block))
            self.assertEqual(_prune(raw, g, seg_ok=seg_ok, block=block), reference_prune(raw, g, seg_ok=seg_ok, block=block))
            n += 1
        self.assertGreater(n, 5)

    def test_matches_on_random_walks_including_off_grid_points(self):
        """Not A* paths: arbitrary zig-zags with a few points outside the grid (blocked) and a mult cost rule."""
        for mode in ("binary", "potential"):
            rng, g = scene("hardware", mode, 5, n_obst=30)
            for _ in range(15):
                k = int(rng.integers(3, 40))
                path = [(float(x), float(y)) for x, y in zip(rng.uniform(-0.5, 9.5, k), rng.uniform(-0.5, 5.5, k))]
                self.assertEqual(_prune(path, g), reference_prune(path, g), mode)

    def test_non_monotone_visibility_keeps_the_farthest_visible_waypoint(self):
        cfg, g = cfg_grid("hardware", "binary")
        g._disc(g.blind, 2.5, 2.0, 0.3)
        g._dirty()
        path = [(1.0, 2.0), (1.0, 4.0), (4.0, 2.0), (4.0, 4.0)]
        self.assertTrue(_line_free(g, path[0], path[1]))
        self.assertFalse(_line_free(g, path[0], path[2]))          # blocked by the rock ...
        self.assertTrue(_line_free(g, path[0], path[3]))           # ... but the later waypoint is visible again
        self.assertEqual(_prune(path, g), [path[0], path[3]])

    def test_short_paths_are_returned_as_is(self):
        cfg, g = cfg_grid("hardware", "binary")
        p = [(1.0, 1.0), (1.1, 1.0)]
        self.assertIs(_prune(p, g), p)

    def test_batched_sampling_equals_line_free(self):
        rng, g = scene("hardware", "binary", 2, n_obst=25)
        occ = g.inflated()
        for _ in range(20):
            a = (rng.uniform(-0.3, 9.3), rng.uniform(-0.3, 5.3))
            ends = [(rng.uniform(-0.3, 9.3), rng.uniform(-0.3, 5.3)) for _ in range(30)]
            got = lp._segments_free(g, occ, a, ends)
            self.assertEqual(list(got), [_line_free(g, a, b) for b in ends])


class PruneSpeedTests(unittest.TestCase):
    def test_a_long_path_is_pruned_fast(self):
        """Timing note (printed): the batched exact back-scan vs the plain back-scan on a 200+ waypoint path of the 9 x 5 m grid."""
        rng, g = scene("hardware", "potential", 3, n_obst=25)
        # a long winding raw path: chain several A* legs
        pts = [(0.5, 0.5), (8.5, 0.6), (0.6, 4.4), (8.5, 4.4), (0.5, 2.5), (8.5, 2.5)]
        raw = []
        for a, b in zip(pts[:-1], pts[1:]):
            leg = raw_astar(g, a, b)
            if leg:
                raw += leg
        self.assertGreater(len(raw), 200)
        from tests.test_terrain_planner import old_prune
        reps = 5
        t0 = time.perf_counter()
        for _ in range(reps):
            new = _prune(raw, g)
        t_new = (time.perf_counter() - t0) / reps * 1e3
        t0 = time.perf_counter()
        old_prune(raw, g)
        t_old = (time.perf_counter() - t0) * 1e3                  # the frozen pre-calib-lab back-scan of test_terrain_planner
        t0 = time.perf_counter()
        ref = reference_prune(raw, g)
        t_ref = (time.perf_counter() - t0) * 1e3
        print(f"\n  _prune on {len(raw)} waypoints: new {t_new:.1f} ms, frozen back-scan {t_old:.1f} ms, reference back-scan {t_ref:.1f} ms")
        self.assertEqual(new, ref)
        self.assertLess(t_new, 120.0)                             # the fuzz_core I7 budget for a whole replan was ~120 ms
        self.assertLess(t_new, t_old)


if __name__ == "__main__":
    unittest.main()
