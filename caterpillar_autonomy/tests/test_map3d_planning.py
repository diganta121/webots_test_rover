"""Task 2 of docs/PLAN_MAP3D.md: what the persistent 3D map is allowed to do to planning and safety.

  * OccupancyGrid.set_soft(layer, gain): a soft cost layer. Never part of occupied() / inflated(), never makes a route impossible.
  * PotentialField.cost_map() x (1 + gain * soft): A* goes round a remembered rock when there is room, through it when there is no other way.
  * SafetySupervisor.set_slow(t, pts, v_mps): a speed cap only; never zero, never faster, expires with safety.extra_max_age_s; e-stop, manual,
    link loss and live obstacles act exactly as before.
python -m unittest tests.test_map3d_planning -v"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.lidar_proc import astar  # noqa: E402
from autonomy.safety import SOURCES, SafetySupervisor  # noqa: E402
from autonomy.types import DriveCommand  # noqa: E402
from tests.test_potential import make_grid, put  # noqa: E402

START, GOAL = (2.0, 3.0), (7.0, 3.0)


def disc_layer(g, x, y, r, value=1.0):
    """float32 (ny, nx) layer: `value` inside the disc of radius r at world (x, y)."""
    ys, xs = np.mgrid[0:g.ny, 0:g.nx]
    wx, wy = g.ox + (xs + 0.5) * g.res, g.oy + (ys + 0.5) * g.res
    return np.where(np.hypot(wx - x, wy - y) <= r, value, 0.0).astype(np.float32)


def band_layer(g, x0, x1, value=1.0):
    """A wall of remembered voxels across the whole arena: every cell with x0 <= x <= x1."""
    _, xs = np.mgrid[0:g.ny, 0:g.nx]
    wx = g.ox + (xs + 0.5) * g.res
    return np.where((wx >= x0) & (wx <= x1), value, 0.0).astype(np.float32)


def min_dist_to(path, x, y):
    pts = np.array(path, float)
    best = math.inf
    for a, b in zip(pts, pts[1:]):                                  # the path is pruned to long segments: measure the segments, not the corners
        for t in np.linspace(0.0, 1.0, 50):
            best = min(best, math.hypot(a[0] + (b[0] - a[0]) * t - x, a[1] + (b[1] - a[1]) * t - y))
    return best


class SoftLayerGridTests(unittest.TestCase):
    def test_soft_layer_is_not_part_of_occupied_or_inflated(self):
        g, _ = make_grid()
        put(g, 4.0, 2.0, 0.1)
        occ0, inf0 = g.occupied().copy(), g.inflated().copy()
        lethal0 = g.field().lethal_mask().copy()
        g.set_soft(disc_layer(g, 6.0, 3.0, 0.5), 4.0)
        self.assertTrue(np.array_equal(g.occupied(), occ0))
        self.assertTrue(np.array_equal(g.inflated(), inf0))
        self.assertTrue(np.array_equal(g.field().lethal_mask(), lethal0))

    def test_rev_bumps_only_when_the_layer_changed(self):
        g, _ = make_grid()
        lay = disc_layer(g, 5.0, 3.0, 0.4)
        g.set_soft(lay, 4.0)
        r = g.rev
        g.set_soft(lay.copy(), 4.0)                                  # identical content: no rebuild of the field
        self.assertEqual(g.rev, r)
        g.set_soft(lay, 2.0)                                         # other gain
        self.assertEqual(g.rev, r + 1)
        g.set_soft(None, 0.0)
        self.assertEqual(g.rev, r + 2)
        g.set_soft(None, 0.0)                                        # nothing -> nothing
        self.assertEqual(g.rev, r + 2)
        g.set_soft(np.zeros((g.ny, g.nx), np.float32), 4.0)          # an all-zero layer is no layer
        self.assertEqual(g.rev, r + 2)

    def test_garbage_layer_values_are_clipped_and_wrong_shape_refused(self):
        g, _ = make_grid()
        lay = np.full((g.ny, g.nx), np.nan, np.float32)
        lay[10, 10], lay[10, 11], lay[10, 12] = 5.0, -3.0, np.inf
        g.set_soft(lay, 4.0)
        self.assertTrue(np.isfinite(g.field().cost_map()).all())
        self.assertLessEqual(float(g.field().cost_map().max()), 1.0 + g.field().p["cost_gain"] + 4.0 + 1e-3)
        with self.assertRaises(ValueError):
            g.set_soft(np.zeros((3, 3), np.float32), 4.0)

    def test_cost_map_is_multiplied_by_one_plus_gain_soft(self):
        g, _ = make_grid()
        put(g, 4.0, 2.0, 0.1)
        base = g.field().cost_map().copy()
        lay = disc_layer(g, 6.0, 3.0, 0.5, 0.5)
        g.set_soft(lay, 4.0)
        got = g.field().cost_map()
        np.testing.assert_allclose(got, base * (1.0 + 4.0 * lay), rtol=1e-5)
        g.set_soft(None, 0.0)
        np.testing.assert_array_equal(g.field().cost_map(), base)

    def test_binary_mode_ignores_the_layer(self):
        gb, _ = make_grid("binary")
        g0, _ = make_grid("binary")
        gb.set_soft(disc_layer(gb, 4.5, 3.0, 0.5), 4.0)
        self.assertEqual(astar(gb, START, GOAL), astar(g0, START, GOAL))


class PlanningTests(unittest.TestCase):
    def test_without_a_layer_the_paths_are_identical(self):
        a, _ = make_grid()
        b, _ = make_grid()
        for g in (a, b):
            put(g, 4.5, 3.0, 0.1)
        b.set_soft(None, 4.0)
        self.assertEqual(astar(a, START, GOAL), astar(b, START, GOAL))
        b.set_soft(np.zeros((b.ny, b.nx), np.float32), 4.0)
        self.assertEqual(astar(a, START, GOAL), astar(b, START, GOAL))

    def test_goes_round_a_remembered_rock_when_there_is_room(self):
        g, _ = make_grid()
        straight = astar(g, START, GOAL)
        self.assertIsNotNone(straight)
        self.assertLess(min_dist_to(straight, 4.5, 3.0), 0.05)       # nothing in the way: the straight line
        g.set_soft(disc_layer(g, 4.5, 3.0, 0.35), 4.0)
        path = astar(g, START, GOAL)
        self.assertIsNotNone(path)
        self.assertGreater(min_dist_to(path, 4.5, 3.0), 0.35)
        self.assertLess(math.hypot(path[-1][0] - GOAL[0], path[-1][1] - GOAL[1]), 0.3)

    def test_a_wall_of_remembered_voxels_across_the_arena_still_gives_a_route(self):
        g, _ = make_grid()
        g.set_soft(band_layer(g, 4.4, 4.7), 4.0)
        info = {}
        path = astar(g, START, GOAL, info=info)
        self.assertIsNotNone(path, "a soft layer must never make the route impossible")
        self.assertTrue(math.isfinite(info["cost"]))
        self.assertLess(math.hypot(path[-1][0] - GOAL[0], path[-1][1] - GOAL[1]), 0.3)

    def test_a_full_soft_layer_everywhere_still_gives_a_route(self):
        g, _ = make_grid()
        g.set_soft(np.ones((g.ny, g.nx), np.float32), 50.0)
        self.assertIsNotNone(astar(g, START, GOAL))

    def test_prefers_the_cheaper_gap_but_a_lethal_obstacle_still_blocks(self):
        g, _ = make_grid()
        for y in np.arange(g.oy, g.oy + g.ny * g.res, 0.05):                 # a hard wall at x = 4.5 with a 2 m gap around y = 4.9
            if not 3.9 < y < 5.9:
                put(g, 4.5, y, 0.05)
        g.set_soft(disc_layer(g, 4.5, 4.9, 0.3), 4.0)                # the gap itself is remembered as something: dear, not shut
        lethal = g.field().lethal_mask().copy()
        path = astar(g, (2.0, 3.0), (7.0, 3.0))
        self.assertIsNotNone(path)
        pts = np.array(path)
        crossing = [p for a, b in zip(pts, pts[1:]) for p in [a + (b - a) * t for t in np.linspace(0, 1, 40)] if abs(p[0] - 4.5) < 0.03]
        self.assertTrue(crossing and all(3.9 < p[1] < 5.9 for p in crossing), crossing[:3])
        self.assertTrue(np.array_equal(g.field().lethal_mask(), lethal))


class Frame:
    estop = False
    manual = False
    link_ok = True


class SlowCapTests(IsolatedTest):
    DT = 0.05

    def setUp(self):
        super().setUp()
        self.cfg = load_config()
        self.cfg["features"]["lidar"] = False            # no range sensor: only the new cap (and the reverse limit) can act
        self.cfg["robot"]["v_max_mps"] = 0.6             # above every commanded test speed
        self.sup = SafetySupervisor(self.cfg)
        self.age = self.cfg["safety"].get("extra_max_age_s", 1.0)

    def pre_v(self, v, t=0.0, w=0.0, frame=None):
        out = self.sup.filter(t, self.DT, DriveCommand(v=v, w=w), frame or Frame())
        return self.sup.info["pre_v"], out

    def test_source_text_exists(self):
        self.assertIn("map3d", SOURCES)

    def test_caps_forward_speed_when_a_point_is_in_the_corridor(self):
        self.sup.set_slow(0.0, np.array([[1.0, 0.0]]), 0.10)
        v, _ = self.pre_v(0.4)
        self.assertAlmostEqual(v, 0.10, places=6)
        self.assertEqual(self.sup.info["limit"], "slow: remembered obstacle")
        self.assertEqual(self.sup.info["source"], "map3d")
        self.assertFalse(self.sup.info["blocked"])

    def test_caps_reverse_speed_for_a_point_behind(self):
        self.sup.set_slow(0.0, np.array([[-1.0, 0.0]]), 0.10)
        v, _ = self.pre_v(-0.3)
        self.assertAlmostEqual(v, -0.10, places=6)
        v, _ = self.pre_v(0.3)                                       # a point behind says nothing about driving forward
        self.assertAlmostEqual(v, 0.3, places=6)

    def test_never_raises_a_speed_and_never_makes_it_zero(self):
        self.sup.set_slow(0.0, np.array([[1.0, 0.0]]), 0.10)
        v, _ = self.pre_v(0.05)
        self.assertAlmostEqual(v, 0.05, places=6)                    # already slower than the cap: untouched
        for cmd_v in (0.02, 0.15, 0.4, -0.02):
            self.sup.set_slow(0.0, np.array([[1.0, 0.0], [-1.0, 0.0]]), 0.10)
            v, _ = self.pre_v(cmd_v)
            self.assertNotEqual(v, 0.0)
            self.assertLessEqual(abs(v), abs(cmd_v) + 1e-9)
            self.assertEqual(math.copysign(1, v), math.copysign(1, cmd_v))

    def test_a_cap_of_zero_or_less_or_no_points_is_off(self):
        for pts, cap in ((np.array([[1.0, 0.0]]), 0.0), (np.array([[1.0, 0.0]]), -1.0), (np.zeros((0, 2)), 0.1), (None, 0.1)):
            self.sup.set_slow(0.0, pts, cap)
            v, _ = self.pre_v(0.4)
            self.assertAlmostEqual(v, 0.4, places=6)

    def test_points_outside_the_corridor_do_not_slow(self):
        self.sup.set_slow(0.0, np.array([[1.0, 1.5], [1.0, -1.5]]), 0.10)
        v, _ = self.pre_v(0.4)
        self.assertAlmostEqual(v, 0.4, places=6)

    def test_old_points_expire_with_extra_max_age_s(self):
        self.sup.set_slow(0.0, np.array([[1.0, 0.0]]), 0.10)
        v, _ = self.pre_v(0.4, t=self.age - 0.01)
        self.assertAlmostEqual(v, 0.10, places=6)
        v, _ = self.pre_v(0.4, t=self.age + 0.05)
        self.assertAlmostEqual(v, 0.4, places=6)
        self.assertEqual(self.sup.info["limit"], "")

    def test_pure_turns_are_untouched(self):
        self.sup.set_slow(0.0, np.array([[0.2, 0.0]]), 0.10)
        out = self.sup.filter(0.0, self.DT, DriveCommand(v=0.0, w=0.5), Frame())
        self.assertEqual(self.sup.info["limit"], "")
        self.assertGreater(out.w, 0.0)

    def test_estop_manual_and_link_loss_still_zero(self):
        self.sup.set_slow(0.0, np.array([[1.0, 0.0]]), 0.10)
        for name, why in (("estop", "estop"), ("manual", "manual"), ("link_ok", "link lost")):
            fr = Frame()
            setattr(fr, name, name != "link_ok")
            out = self.sup.filter(0.0, self.DT, DriveCommand(v=0.4), fr)
            self.assertEqual((out.v, out.w, out.reason), (0.0, 0.0, why))

    def test_hold_still_zeroes(self):
        self.sup.set_slow(0.0, np.array([[1.0, 0.0]]), 0.10)
        self.sup.hold = "tilt"
        out = self.sup.filter(0.0, self.DT, DriveCommand(v=0.4), Frame())
        self.assertEqual((out.v, out.reason), (0.0, "tilt"))

    def test_a_live_obstacle_still_stops_and_the_cap_does_not_hide_it(self):
        cfg = load_config()
        cfg["features"]["lidar"] = False
        cfg["robot"]["v_max_mps"] = 0.6
        sup = SafetySupervisor(cfg)
        sup.set_extra("depth", 0.0, np.array([[0.30, 0.0]] * 5))     # right at the bumper
        sup.set_slow(0.0, np.array([[1.0, 0.0]]), 0.10)
        out = sup.filter(0.0, self.DT, DriveCommand(v=0.4), Frame())
        self.assertEqual(sup.info["pre_v"], 0.0)
        self.assertTrue(sup.info["blocked"])
        self.assertEqual(sup.info["limit"], "obstacle ahead")
        ref = SafetySupervisor(cfg)
        ref.set_extra("depth", 0.0, np.array([[0.30, 0.0]] * 5))
        ref_out = ref.filter(0.0, self.DT, DriveCommand(v=0.4), Frame())
        self.assertEqual((out.v, out.w, out.reason), (ref_out.v, ref_out.w, ref_out.reason))
        self.assertEqual(sup.info["pre_v"], ref.info["pre_v"])

    def test_without_set_slow_the_output_is_unchanged(self):
        a = SafetySupervisor(self.cfg)
        b = SafetySupervisor(self.cfg)
        b.set_slow(0.0, np.array([[1.0, 0.0]]), 0.10)
        b.set_slow(0.0, None, 0.0)                                   # switched off again
        for i in range(40):
            ca = a.filter(i * self.DT, self.DT, DriveCommand(v=0.3, w=0.1), Frame())
            cb = b.filter(i * self.DT, self.DT, DriveCommand(v=0.3, w=0.1), Frame())
            self.assertEqual((ca.v, ca.w, ca.reason), (cb.v, cb.w, cb.reason))

    def test_it_is_not_an_extra_source(self):
        self.sup.set_slow(0.0, np.array([[1.0, 0.0]]), 0.10)
        self.assertNotIn("map3d", self.sup.extra)
        self.assertEqual(len(self.sup._points(0.0)), 0)              # it can neither stop nor block anything


if __name__ == "__main__":
    unittest.main()
