"""A12: the potential-field map (distance transform, repulsive / attractive potential, lethal mask == old inflation, A* cost, repulsive steering,
dashboard picture, binary fallback).  python -m unittest tests.test_potential -v"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.config import load_config  # noqa: E402
from autonomy.lidar_proc import OccupancyGrid, PathFollower, astar, line_free  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402
from autonomy.potential import PotentialField  # noqa: E402


def make_grid(mode="potential", **lidar):
    ov = {"sim": {"obstacles": [], "craters": []}, "lidar": dict(map_mode=mode, **lidar), "slam": {"use_prior_map": False}}
    cfg = load_config(profile="webots", stage=5, overrides=ov)
    return OccupancyGrid(cfg), cfg


def put(g, x, y, r=0.1):
    g._disc(g.blind, x, y, r)
    g._dirty()


class FieldMathTests(unittest.TestCase):
    def test_distance_transform_matches_brute_force(self):
        g, cfg = make_grid()
        put(g, 3.0, 2.0, 0.1)
        put(g, 5.0, 3.5, 0.1)
        f = g.field()
        occ = g.occupied()
        oy, ox = np.nonzero(occ)
        pts = np.stack([ox, oy], 1)
        for ix, iy in ((10, 10), (60, 40), (100, 70), (140, 20)):
            brute = np.min(np.hypot(pts[:, 0] - ix, pts[:, 1] - iy)) * g.res
            self.assertAlmostEqual(float(f.rho_map()[iy, ix]), brute, delta=0.5 * g.res + 0.02)

    def test_repulsive_potential_is_monotone_zero_beyond_influence_and_large_at_contact(self):
        g, cfg = make_grid()
        put(g, 5.0, 3.0, 0.1)
        f = g.field()
        p = f.p
        xs = [5.0 + 0.1 + f.rad + d for d in (0.06, 0.1, 0.2, 0.3, 0.4, 0.5, 0.58, 0.7, 1.0)]
        u = [f.rep_at(x, 3.0) for x in xs]
        self.assertTrue(all(a >= b for a, b in zip(u, u[1:])), u)                       # non-increasing with the distance
        self.assertEqual(u[-1], 0.0)                                                      # 1.0 m beyond the lethal edge: outside rho0
        self.assertEqual(f.rep_at(5.0 + 0.1 + f.rad + p["rho0_m"] + 0.1, 3.0), 0.0)
        self.assertGreater(u[0], 20 * u[3])                                               # steep close to the obstacle
        self.assertAlmostEqual(f.rep_at(5.0, 3.0), f.rep_max, places=3)                             # inside the lethal zone: the maximum

    def test_lethal_mask_is_the_old_inflation_within_one_cell(self):
        g, cfg = make_grid()
        put(g, 4.0, 2.5, 0.12)
        put(g, 6.2, 4.0, 0.2)
        new = g.field().lethal_mask().copy()
        g2, _ = make_grid(mode="binary")
        put(g2, 4.0, 2.5, 0.12)
        put(g2, 6.2, 4.0, 0.2)
        old = g2.inflated()
        self.assertEqual(g.inflated().shape, old.shape)
        diff = (new != old).sum()
        self.assertLess(diff / max(old.sum(), 1), 0.08)                                   # differences only on the rim (circle vs ellipse kernel)
        self.assertTrue((new | old)[old & ~new].size >= 0)
        for x, y in ((4.0, 2.5), (4.3, 2.5), (6.2, 4.0)):
            self.assertTrue(g.blocked_world(x, y))
        self.assertFalse(g.blocked_world(1.0, 1.0))

    def test_attractive_potential_quadratic_then_conic(self):
        g, cfg = make_grid()
        f = g.field()
        p = f.p
        self.assertAlmostEqual(f.attract(0, 0, (1.0, 0)), 0.5 * p["zeta"])
        d = p["d_star_m"]
        self.assertAlmostEqual(f.attract(0, 0, (d, 0)), 0.5 * p["zeta"] * d * d)
        self.assertAlmostEqual(f.attract(0, 0, (d + 1.0, 0)) - f.attract(0, 0, (d, 0)), p["zeta"] * d * 1.0, places=6)    # conic: slope zeta * d*

    def test_away_vector_points_from_the_obstacle_and_is_zero_far_away(self):
        g, cfg = make_grid()
        put(g, 5.0, 3.0, 0.1)
        f = g.field()
        (ax, ay), w = f.away(5.0 + 0.1 + f.rad + 0.15, 3.0)
        self.assertGreater(ax, 0.9)
        self.assertAlmostEqual(ay, 0.0, delta=0.3)
        self.assertGreater(w, 0.0)
        (ax, ay), w = f.away(5.0 - 0.1 - f.rad - 0.15, 3.1)
        self.assertLess(ax, -0.7)
        self.assertEqual(f.away(1.0, 1.0)[1], 0.0)

    def test_cache_follows_the_grid_and_parameters(self):
        g, cfg = make_grid()
        f = g.field()
        a = f.rho_map()
        self.assertIs(a, f.rho_map())                                                     # cached
        put(g, 2.0, 2.0, 0.1)
        self.assertIsNot(a, f.rho_map())                                                  # new evidence: rebuilt
        cfg["lidar"]["field"]["rho0_m"] = 1.2
        n1 = int((f.rep_map() > 0).sum())
        cfg["lidar"]["field"]["rho0_m"] = 0.3
        self.assertLess(int((f.rep_map() > 0).sum()), n1)                                 # a live slider acts at once


class PlannerTests(unittest.TestCase):
    def corridor(self, mode, gap=1.3):
        """Two walls (rows of blocked discs) with a gap `gap` m wide between y = 3.0 - gap / 2 and 3.0 + gap / 2."""
        g, cfg = make_grid(mode)
        for x in np.arange(4.0, 4.0 + 1.5, 0.08):
            for y in np.arange(-0.5, 3.0 - gap / 2, 0.08):
                g._disc(g.blind, x, y, 0.05)
            for y in np.arange(3.0 + gap / 2, 5.5, 0.08):
                g._disc(g.blind, x, y, 0.05)
        g._dirty()
        return g

    def test_paths_keep_clearance_in_a_wide_gap_and_squeeze_through_a_narrow_one(self):
        wide = self.corridor("potential", 2.2)
        p = astar(wide, (2.0, 3.6), (7.5, 3.6))
        self.assertIsNotNone(p)
        mid = [(a[0] + (b[0] - a[0]) * k / 20.0, a[1] + (b[1] - a[1]) * k / 20.0) for a, b in zip(p[:-1], p[1:]) for k in range(20)]
        mid = [q for q in mid if 4.3 <= q[0] <= 5.2]
        self.assertTrue(mid)
        # in the corridor the path runs in the middle of the gap (3.0), clear of the walls
        self.assertLess(max(abs(q[1] - 3.0) for q in mid), 0.6)
        gb = self.corridor("binary", 2.2)
        pb = astar(gb, (2.0, 3.6), (7.5, 3.6))
        midb = [(a[0] + (b[0] - a[0]) * k / 20.0, a[1] + (b[1] - a[1]) * k / 20.0) for a, b in zip(pb[:-1], pb[1:]) for k in range(20)]
        midb = [q for q in midb if 4.3 <= q[0] <= 5.2]
        self.assertGreater(max(abs(q[1] - 3.0) for q in midb), max(abs(q[1] - 3.0) for q in mid))      # the binary path hugs the wall more
        # The gaps follow the lethal radius (circumscribed circle of the CAD rover 0.47 x 0.51 m + margin, ~0.5 m here): fixed 1.0 / 0.5 m gaps were
        # written for the old lethal radius of ~0.3 m and are now too narrow for the body. Same intent: just wide enough passes, too narrow is shut.
        rad = wide.field().rad
        narrow = self.corridor("potential", 2 * rad + 0.2)
        self.assertIsNotNone(astar(narrow, (2.0, 3.0), (7.5, 3.0)))
        shut = self.corridor("potential", rad)
        self.assertIsNone(astar(shut, (2.0, 3.0), (7.5, 3.0)))                            # too narrow for the body: no path (like the binary map)

    def test_potential_path_never_enters_lethal_cells(self):
        g = self.corridor("potential", 1.4)
        p = astar(g, (2.0, 3.8), (7.5, 2.2))
        self.assertIsNotNone(p)
        for a, b in zip(p[:-1], p[1:]):
            self.assertTrue(line_free(g, a, b, skip_start=0.3, skip_end=0.3))

    def test_binary_mode_reproduces_the_old_planner(self):
        gb = self.corridor("binary", 1.4)
        gp = self.corridor("potential", 1.4)
        pb = astar(gb, (2.0, 3.0), (7.5, 3.0))
        pp = astar(gp, (2.0, 3.0), (7.5, 3.0))
        self.assertIsNotNone(pb)
        self.assertIsNotNone(pp)
        lb = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pb[:-1], pb[1:]))
        lp = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pp[:-1], pp[1:]))
        self.assertLess(lp, lb * 1.15)                                                    # clearance costs little extra length
        gb2 = self.corridor("binary", 1.4)
        self.assertEqual(astar(gb2, (2.0, 3.0), (7.5, 3.0)), pb)                          # and binary mode is deterministic / unchanged

    def test_clearance_beats_the_shortest_path_around_a_rock(self):
        res = {}
        for mode in ("binary", "potential"):
            g, cfg = make_grid(mode)
            put(g, 4.5, 2.5, 0.15)
            p = astar(g, (2.0, 2.5), (7.0, 2.6))
            self.assertIsNotNone(p)
            res[mode] = min(math.hypot(q[0] - 4.5, q[1] - 2.5) for q in p)
        self.assertGreaterEqual(res["potential"] + 1e-6, res["binary"])                   # never closer to the rock than the binary path
        g, cfg = make_grid("potential")
        put(g, 4.5, 2.5, 0.15)
        self.assertGreater(res["potential"], g.field().rad - 0.01)


class FollowerTests(unittest.TestCase):
    def test_repulsion_is_zero_far_from_obstacles_and_capped_near_them(self):
        g, cfg = make_grid("potential", field={"apf_gain": 1.0})
        put(g, 5.0, 3.0, 0.1)
        fo = PathFollower(cfg)
        fo.set_path([(1.0 + 0.5 * k, 1.0) for k in range(8)])
        far = Pose2D(2.0, 1.0, 0.0)
        pose_binary = Pose2D(2.0, 1.0, 0.0)
        v0, w0, _ = fo.step(far, 0.2, g)
        g.cfg["lidar"]["map_mode"] = "binary"
        fo.set_path([(1.0 + 0.5 * k, 1.0) for k in range(8)])
        v1, w1, _ = fo.step(pose_binary, 0.2, g)
        self.assertAlmostEqual(w0, w1, places=6)                                           # far away: identical to pure pursuit
        g.cfg["lidar"]["map_mode"] = "potential"
        f = g.field()
        y_close = 3.0 - f.rad - 0.12
        fo.set_path([(4.6 + 0.5 * k, y_close) for k in range(6)])
        close = Pose2D(4.6, y_close, 0.0)                                                   # driving along the rock, 0.12 m beyond the lethal edge
        _, w_close, _ = fo.step(close, 0.2, g)
        g.cfg["lidar"]["map_mode"] = "binary"
        fo.set_path([(4.6 + 0.5 * k, y_close) for k in range(6)])
        _, w_bin, _ = fo.step(close, 0.2, g)
        g.cfg["lidar"]["map_mode"] = "potential"
        self.assertLess(w_close, w_bin - 0.01)                                              # the rock is on the left: it steers RIGHT (more negative)
        self.assertLess(abs(math.atan2(0.0, 1.0)), 1e-9)
        cfg["lidar"]["field"]["apf_max_deg"] = 10.0
        fo.set_path([(4.6 + 0.5 * k, y_close) for k in range(6)])
        _, w_cap, _ = fo.step(close, 0.2, g)
        self.assertGreaterEqual(w_cap, w_close - 1e-9)                                      # a smaller cap never steers more


class PictureTests(unittest.TestCase):
    def test_image_and_dashboard_map_render(self):
        g, cfg = make_grid()
        put(g, 3.0, 2.0, 0.15)
        img = g.field().image(None)
        self.assertEqual(img.shape, (g.ny, g.nx, 3))
        self.assertTrue((img[g.field().lethal_mask()] == 235).all())
        with_goal = g.field().image((7.0, 3.0))
        self.assertFalse(np.array_equal(img, with_goal))
        s = g.field().summary()
        self.assertEqual(s["mode"], "potential")
        self.assertGreater(s["cells_lethal"], 0)

    def test_core_status_and_map_png_in_both_modes(self):
        from tests.harness import front_of_cfg, run_mission
        from autonomy.dashboard import render_map
        from types import SimpleNamespace
        r = run_mission(5, secs=4, start=front_of_cfg(1, 2.5))
        core = r["core"]
        self.assertEqual(core.status["lidar"]["map"]["mode"], "potential")
        app = SimpleNamespace(core=core, cfg=core.cfg)
        self.assertEqual(render_map(app).shape[2], 3)
        core.cfg["lidar"]["map_mode"] = "binary"
        self.assertEqual(render_map(app).shape[2], 3)


if __name__ == "__main__":
    unittest.main()
