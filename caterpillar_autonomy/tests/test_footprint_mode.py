"""lidar.footprint_mode: the planner's lethal radius (owner decision 2026-12-24, CLAUDE.md invariant 16).

real          = half the rover width + safety.margin_m  (a gap wider than width + 2 x margin is passable)
circumscribed = half the diagonal + safety.margin_m     (the old radius)"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.config import load_config  # noqa: E402
from autonomy.lidar_proc import OccupancyGrid, astar  # noqa: E402
from tests.test_potential import put  # noqa: E402
from tests.test_start_margin import wall  # noqa: E402

THIN_M = 0.02                                    # wall point radius: one grid cell is 0.05 m; the shared helper's 0.04 m adds 3-4 cm to each side

MARGIN = 0.12
GAP_M = 0.9                                      # between the two walls: passable for the 0.51 m wide rover, closed for its 1.1 m circumscribed circle


def make_grid(mode, margin=MARGIN):
    ov = {"sim": {"obstacles": [], "craters": []}, "lidar": dict(map_mode="potential", footprint_mode=mode), "slam": {"use_prior_map": False},
          "safety": {"margin_m": margin}}
    cfg = load_config(profile="webots", stage=5, overrides=ov)
    return OccupancyGrid(cfg), cfg


def gap_world(g, gap=GAP_M, y0=3.0, x=4.0):
    """A barrier across the whole map at x with one opening of width `gap` centred on y0 (no way around it)."""
    top = g.oy + g.ny * g.res
    for ya, yb in ((g.oy, y0 - gap / 2), (y0 + gap / 2, top)):
        for k in range(int((yb - ya) / 0.025) + 1):
            put(g, x, ya + 0.025 * k, THIN_M)


def min_clearance(g, path, step=0.02):
    """Smallest distance to an occupied cell along the path polyline (metres)."""
    rho = g.field().rho_map()
    best = 1e9
    for a, b in zip(path, path[1:]):
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        for k in range(n + 1):
            t = k / n
            ix, iy = g.world_to_cell(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            best = min(best, float(rho[iy, ix]))
    return best


class FootprintModeTests(unittest.TestCase):
    def test_radius_follows_the_mode(self):
        gr, cfg = make_grid("real")
        gc, _ = make_grid("circumscribed")
        w, l = cfg["robot"]["width_m"], cfg["robot"]["length_m"]
        self.assertAlmostEqual(gr.body_radius_m(), 0.5 * w + MARGIN, 6)
        self.assertAlmostEqual(gc.body_radius_m(), 0.5 * math.hypot(l, w) + MARGIN, 6)
        self.assertLess(gr.field().rad, gc.field().rad)
        self.assertGreaterEqual(gr.field().rad, 0.5 * w + MARGIN - 1e-6)     # whole-cell rounding only grows it

    def test_default_is_real(self):
        cfg = load_config(profile="webots", stage=5)
        self.assertEqual(cfg["lidar"]["footprint_mode"], "real")

    def test_gap_passable_in_real_closed_in_circumscribed(self):
        g, _ = make_grid("real")
        gap_world(g)
        p = astar(g, (2.0, 3.0), (6.0, 3.0))
        self.assertIsNotNone(p, "a 0.9 m gap must be passable in real mode")
        self.assertGreater(p[-1][0], 5.5)
        gc, _ = make_grid("circumscribed")
        gap_world(gc)
        self.assertIsNone(astar(gc, (2.0, 3.0), (6.0, 3.0)), "a 0.9 m gap must stay closed in circumscribed mode")

    def test_path_keeps_half_width_plus_margin_from_obstacles(self):
        g, cfg = make_grid("real")
        gap_world(g)
        put(g, 3.0, 2.0, 0.1)                    # and a rock on the way in
        p = astar(g, (2.0, 3.0), (6.0, 3.0))
        self.assertIsNotNone(p)
        need = 0.5 * cfg["robot"]["width_m"] + MARGIN
        # the path is a polyline of cell centres / pruned segments: allow a cell of quantisation
        self.assertGreaterEqual(min_clearance(g, p), need - g.res)

    def test_a_gap_narrower_than_width_plus_margins_is_closed_in_real_mode(self):
        g, cfg = make_grid("real")
        w = cfg["robot"]["width_m"]
        gap_world(g, gap=w + 2 * MARGIN - 0.2)      # clearly too narrow
        self.assertIsNone(astar(g, (2.0, 3.0), (6.0, 3.0)))

    def test_start_inside_the_margin_still_leaves(self):
        g, _ = make_grid("real")
        wall(g, 4.0, 1.0, 4.0, 5.0)
        p = astar(g, (3.8, 3.0), (2.0, 3.0))     # 0.2 m from the wall: inside the lethal radius
        self.assertIsNotNone(p)
        occ = g.occupied()
        for x, y in p:
            ix, iy = g.world_to_cell(x, y)
            self.assertFalse(occ[iy, ix])

    def test_extra_grows_the_radius_in_both_modes(self):
        for mode in ("real", "circumscribed"):
            g, _ = make_grid(mode)
            r0 = g.body_radius_m()
            g.set_extra(0.16)
            self.assertAlmostEqual(g.body_radius_m(), r0 + 0.16, 6)


if __name__ == "__main__":
    unittest.main()
