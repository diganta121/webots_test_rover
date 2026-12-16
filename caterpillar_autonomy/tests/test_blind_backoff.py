"""Blind back-off (no LiDAR): with the LiDAR off the grid behind the rover is never "known free", so `lidar.avoid_backoff_needs_known`
used to hold the rover for lidar.avoid_timeout_s and then give up (NO_PATH, mission FAULT: medium seeds 5 and 6 of the explorer eval).
Wanted: when nothing behind is seen OCCUPIED, a short, bounded reverse (lidar.avoid_backoff_blind_m, a few times in a row) is allowed;
a seen obstacle behind still refuses; once the blind budget is spent the old hold + NO_PATH applies.
python -m unittest tests.test_blind_backoff -v"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy import navigator as nv  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.lidar_proc import OccupancyGrid  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402
from tests.harness import test_overrides  # noqa: E402


class BlindBackoffTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.cfg = load_config(profile="webots", overrides=test_overrides())
        self.lc = self.cfg["lidar"]
        self.lc["avoid_backoff_blind_m"] = 0.15       # opt-in: the default is 0 (owner 2026-12-16: never reverse blind)
        self.nav = nv.Navigator(self.cfg)
        self.nav.begin(2, {"distance_m": 1.0})
        self.grid = OccupancyGrid(self.cfg)          # nothing seen: every cell has log-odds 0 (unknown)
        self.t = 0.0

    def _ctx(self, grid=None, dt=0.05):
        self.t += dt
        return nv.make_ctx(t=self.t, dt=dt, pose=Pose2D(4.0, 2.5, 0.0), grid=self.grid if grid is None else grid, blocked=True)

    def test_unknown_rear_allows_a_short_blind_reverse(self):
        self.assertTrue(self.nav._may_reverse(self._ctx()), "unknown floor behind must not deadlock a rover without LiDAR")
        self.assertAlmostEqual(self.nav.backoff_len(self.lc), float(self.lc["avoid_backoff_blind_m"]))
        self.assertLess(self.nav.backoff_len(self.lc), float(self.lc["avoid_backoff_m"]) + 1e-9)
        self.assertNotEqual(self.nav.mode, nv.NO_PATH)

    def test_known_free_rear_uses_the_normal_distance(self):
        self.grid.L[:] = -2.0                         # the whole grid seen free
        self.assertTrue(self.nav._may_reverse(self._ctx()))
        self.assertAlmostEqual(self.nav.backoff_len(self.lc), float(self.lc["avoid_backoff_m"]))

    def test_a_seen_obstacle_behind_still_refuses(self):
        self.grid.L[:] = -2.0
        behind = 0.5 * float(self.cfg["robot"]["length_m"]) + 0.5 * float(self.lc["avoid_backoff_blind_m"])   # inside the blind footprint
        ix, iy = self.grid.world_to_cell(4.0 - behind, 2.5)
        self.grid.L[iy - 1:iy + 2, ix - 1:ix + 2] = self.grid.thresh + 1.0
        self.assertFalse(self.nav._may_reverse(self._ctx()))

    def test_the_blind_budget_is_bounded_then_no_path(self):
        n_max = int(self.lc["avoid_backoff_blind_max"])
        for i in range(n_max):
            self.assertTrue(self.nav._may_reverse(self._ctx()), f"blind reverse {i + 1} of {n_max}")
        self.assertFalse(self.nav._may_reverse(self._ctx()), "blind reverses must be bounded")
        for _ in range(int(float(self.lc["avoid_timeout_s"]) / 0.05) + 5):
            self.nav._may_reverse(self._ctx())
        self.assertEqual(self.nav.mode, nv.NO_PATH)

    def test_the_budget_is_renewed_after_a_quiet_spell(self):
        n_max = int(self.lc["avoid_backoff_blind_max"])
        for _ in range(n_max):
            self.nav._may_reverse(self._ctx())
        self.t += float(self.lc["avoid_backoff_blind_renew_s"]) + 1.0
        self.assertTrue(self.nav._may_reverse(self._ctx()))

    def test_blind_reverse_is_off_by_default(self):
        self.assertEqual(float(load_config(profile="webots", overrides=test_overrides())["lidar"]["avoid_backoff_blind_m"]), 0.0)

    def test_blind_reverse_can_be_switched_off(self):
        self.lc["avoid_backoff_blind_m"] = 0.0
        self.assertFalse(self.nav._may_reverse(self._ctx()))


if __name__ == "__main__":
    unittest.main()
