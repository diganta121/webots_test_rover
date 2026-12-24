"""safety.sweep (docs/PLAN_ROCKS.md Task 3): the body outline is moved along the commanded curve; it only ever slows or stops."""
import copy
import math
import os
import sys
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.safety import SafetySupervisor  # noqa: E402
from autonomy.types import DriveCommand  # noqa: E402

DT = 0.05


class Frame:
    estop = False
    manual = False
    link_ok = True


class SweepTests(IsolatedTest):
    base = None

    def setUp(self):
        super().setUp()
        if SweepTests.base is None:
            SweepTests.base = load_config()                  # once: 300 loads in the random test took a minute
        cfg = SweepTests.base
        self.hl, self.hw = cfg["robot"]["length_m"] / 2.0, cfg["robot"]["width_m"] / 2.0

    def make(self, sweep=True):
        cfg = copy.deepcopy(self.base)
        cfg["features"]["lidar"] = False                 # depth-style extra points only
        cfg["safety"]["sweep"]["enabled"] = sweep
        cfg["robot"]["v_max_mps"], cfg["robot"]["w_max_rad_s"] = 0.4, 1.5          # the base config caps the turn at 0.5 rad/s: too gentle to test
        self.cfg = cfg
        self.hl, self.hw = cfg["robot"]["length_m"] / 2.0, cfg["robot"]["width_m"] / 2.0
        return SafetySupervisor(cfg)

    def one(self, sup, pts, v, w, frame=None, steady=True):
        """Filter one command (after the ramps settled when steady) and return (command, info)."""
        sup.set_extra("depth", 0.0, np.asarray(pts, float).reshape(-1, 2))
        if steady:
            sup.v_prev, sup.w_prev = v, w
        out = sup.filter(0.0, DT, DriveCommand(v=v, w=w), frame or Frame())
        return out, dict(sup.info)

    def test_config_has_the_block(self):
        self.assertTrue(self.make().sc["sweep"]["enabled"])

    def test_rock_beside_the_front_corner_slows_then_stops(self):
        # a left turn (w > 0) swings the front-left corner towards a rock beside it: slowed at 15 cm, stopped at 10 cm (v 0.25 / w 1.2)
        slow, i1 = self.one(self.make(), [[0.8 * self.hl, self.hw + 0.145]], 0.25, 1.2)
        self.assertLess(i1["pre_v"], 0.25)
        self.assertGreater(i1["pre_v"], 0.0)
        self.assertEqual(i1["limit"], "speed reduced in the curve")
        self.assertAlmostEqual(i1["pre_w"] / i1["pre_v"], 1.2 / 0.25, places=3)      # the curve stays the same
        stopped, i2 = self.one(self.make(), [[0.8 * self.hl, self.hw + 0.095]], 0.25, 1.2)
        self.assertEqual(i2["pre_v"], 0.0)
        self.assertEqual(i2["limit"], "obstacle in the curve")
        self.assertTrue(i2["blocked"])

    def test_the_same_rock_on_the_other_side_of_the_turn_is_free(self):
        out, info = self.one(self.make(), [[0.8 * self.hl, -self.hw - 0.095]], 0.25, 1.2)
        self.assertAlmostEqual(info["pre_v"], 0.25, places=3)
        self.assertEqual(info["limit"], "")
        out, info = self.one(self.make(), [[3.0 * self.hl, self.hw + 0.095]], 0.25, 1.2)      # far ahead of the curve
        self.assertAlmostEqual(info["pre_v"], 0.25, places=3)

    def test_slow_creep_with_a_fast_turn_is_checked(self):
        rock = [[0.8 * self.hl, self.hw + 0.06]]
        out, info = self.one(self.make(), rock, 0.03, 1.5, steady=False)
        ref, _ = self.one(self.make(False), rock, 0.03, 1.5, steady=False)
        self.assertGreater(ref.v, 0.0, "without the sweep nothing looks at the swing")
        self.assertEqual(info["pre_v"], 0.0)
        self.assertEqual(info["limit"], "obstacle in the curve")

    def test_leaving_a_touching_rock_stays_possible(self):
        # the rock touches the left flank (gap 5 mm). A right turn carries the flank away from it, driving straight keeps the gap
        rock = [[0.6 * self.hl, self.hw + 0.005]]
        for v, w in ((0.05, -1.0), (0.2, 0.0), (-0.2, 0.0), (0.0, -1.0)):
            out, info = self.one(self.make(), rock, v, w)
            self.assertNotEqual(info["limit"], "obstacle in the curve", (v, w))
            self.assertNotEqual(info["limit"], "speed reduced in the curve", (v, w))
        # the way INTO it is refused
        out, info = self.one(self.make(), rock, 0.2, 1.0)
        self.assertEqual(info["limit"], "obstacle in the curve")

    def test_never_faster_than_without_the_sweep(self):
        rng = np.random.default_rng(7)
        for _ in range(300):
            on, off = self.make(True), self.make(False)
            pts = rng.uniform([-1.5, -1.5], [2.5, 1.5], (int(rng.integers(1, 40)), 2))
            v, w = float(rng.uniform(-0.4, 0.4)), float(rng.uniform(-1.5, 1.5))
            a, ia = self.one(on, pts, v, w)
            b, ib = self.one(off, pts, v, w)
            self.assertLessEqual(abs(ia["pre_v"]), abs(ib["pre_v"]) + 1e-9, (v, w))
            self.assertLessEqual(abs(ia["pre_w"]), abs(ib["pre_w"]) + 1e-9, (v, w))

    def test_off_when_disabled_or_missing(self):
        rock = [[0.8 * self.hl, self.hw + 0.095]]
        sup = self.make(False)
        out, info = self.one(sup, rock, 0.03, 1.5, steady=False)
        self.assertGreater(out.v, 0.0)
        sup = self.make()
        del sup.sc["sweep"]
        out, info = self.one(sup, rock, 0.03, 1.5, steady=False)
        self.assertGreater(out.v, 0.0)

    def test_estop_manual_and_link_loss_unchanged(self):
        for flag, why in (("estop", "estop"), ("manual", "manual"), ("link_ok", "link lost")):
            f = Frame()
            setattr(f, flag, flag != "link_ok")
            out, info = self.one(self.make(), [[0.3, 0.0]], 0.25, 1.0, frame=f)
            self.assertEqual((out.v, out.w, info["limit"]), (0.0, 0.0, why))

    def test_a_straight_drive_is_left_to_the_corridor(self):
        rock = [[self.hl + 0.60, 0.0]]
        on, off = self.make(True), self.make(False)
        a, _ = self.one(on, rock, 0.3, 0.0)
        b, _ = self.one(off, rock, 0.3, 0.0)
        self.assertEqual(a.v, b.v)

    def test_cost_with_600_points(self):
        rng = np.random.default_rng(3)
        pts = rng.uniform([-3, -3], [3, 3], (600, 2))
        sup = self.make()
        sup.set_extra("depth", 0.0, pts)
        t0 = time.perf_counter()
        for _ in range(200):
            sup._sweep_scale(pts, 0.3, 1.0)
        ms = (time.perf_counter() - t0) / 200 * 1000
        self.assertLess(ms, 0.5)


if __name__ == "__main__":
    unittest.main()
