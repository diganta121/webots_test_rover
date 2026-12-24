"""Spin cap without a measured heading (stage 1): the commanded-motion model reads low, so the spot's turning budget counts that
rotation search.spin_unmeasured_gain times. Found by tools/fuzz_core.py --gen 3 --replay 2 (I5: 765 deg within 0.5 m, MOVE_TURN).
python -m unittest tests.test_spin_unmeasured -v"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy import navigator as nv  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402
from tests.harness import test_overrides  # noqa: E402


class SpinGuardUnmeasuredTests(unittest.TestCase):
    def _turn(self, gain, measured, steps, deg=5.0):
        g = nv.SpinGuard(720, 0.8)
        g.set_limits(720, 0.8, gain)
        for _ in range(steps):
            g.update(0.0, math.radians(deg), False, measured=measured)
        return g

    def test_measured_rotation_counts_once(self):
        self.assertAlmostEqual(math.degrees(self._turn(1.15, True, 100).turned), 500.0, places=3)

    def test_unmeasured_rotation_counts_gain_times(self):
        self.assertAlmostEqual(math.degrees(self._turn(1.15, False, 100).turned), 575.0, places=3)

    def test_unmeasured_budget_is_used_up_early(self):
        g = self._turn(1.15, False, 126)                       # 630 deg commanded = 724 counted
        self.assertTrue(g.exceeded)
        self.assertFalse(self._turn(1.15, True, 126).exceeded)

    def test_gain_below_one_is_ignored(self):
        self.assertAlmostEqual(math.degrees(self._turn(0.5, False, 100).turned), 500.0, places=3)


class NavigatorWiringTests(IsolatedTest):
    def test_navigator_passes_the_configured_gain_for_unmeasured_turns(self):
        cfg = load_config(profile="webots", overrides=test_overrides())
        gain = float(cfg["search"]["spin_unmeasured_gain"])
        self.assertGreater(gain, 1.0)
        n = nv.Navigator(cfg)
        n.begin(2, {"distance_m": 1.0})
        for measured in (False, True):
            n.guard.turned = 0.0
            c = nv.make_ctx(t=0.1, dt=0.05, ds=0.0, dth=math.radians(10), pose=Pose2D(0.0, 0.0, 0.0), measured=measured)
            n._run(c)
            self.assertAlmostEqual(math.degrees(n.guard.turned), 10.0 * (1.0 if measured else gain), places=3)


if __name__ == "__main__":
    unittest.main()
