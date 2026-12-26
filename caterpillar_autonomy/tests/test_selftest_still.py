"""Self-test: all standing-still measurements in one stop, in front of a tag the rover looks for itself (selftest.run_still, _station).
Simulator only. python -m unittest tests.test_selftest_still -v"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tests.apprun import SimApp
from tests.harness import front_of_cfg
from autonomy.selftest import BLOCKED, FAIL, NEEDS_TAG, PASS, SKIPPED, STILL, WARN

NOISE0 = {"marker_noise_m": 0.0, "marker_noise_deg": 0.0, "depth_tag_boards": True}


class StillTests(IsolatedTest):
    def still(self, turned_deg=0.0, turn=True, prepare=None):
        start = dict(front_of_cfg(1, 2.0))
        k = next(k for k in start if k.startswith("yaw"))
        start[k] += turned_deg if "deg" in k else math.radians(turned_deg)
        self.sa = sa = SimApp(stage=5, speed=20, start=start,
                              overrides={"sim": NOISE0, "depth": {"enabled": True, "min_range_m": 0.2}}).start()
        self.addCleanup(sa.stop)
        sa.wait_sim(1.0)
        st, self.asked = sa.app.selftest, []
        st.auto_answer = lambda t, o: self.asked.append(o) or o[0]
        if prepare:
            prepare(sa)
        self.way, last, t0 = 0.0, sa.sim.yaw, sa.io.t
        self.assertTrue(st.run_still(turn))
        while st.worker.is_alive() and sa.io.t - t0 < 200:
            sa.wait_sim(0.1)
            y1 = sa.sim.yaw
            self.way += abs(math.degrees(math.remainder(y1 - last, 2 * math.pi)))
            last = y1
        self.assertFalse(st.worker.is_alive())
        self.took = sa.io.t - t0
        return {s["id"]: s for s in st.steps}

    def test_with_the_tag_in_view_it_measures_everything_at_once_and_does_not_turn(self):
        s = self.still()
        self.assertEqual(s["bandwidth"]["status"], SKIPPED)                       # no serial link here
        self.assertEqual(s["selfmask"]["status"], FAIL)                           # rightly, also when it runs alone: a wall 0.75 m beside this start
        for i in set(STILL) - {"bandwidth", "selfmask"}:
            self.assertIn(s[i]["status"], (PASS, WARN), (i, s[i]["msg"]))
        self.assertIn("scatter", s["filter_cal"]["msg"])
        self.assertIn("drift", s["imu_drift"]["msg"])
        self.assertLess(self.way, 5.0)
        self.assertLess(self.took, 30.0)
        self.assertLess(self.took, 0.6 * sum(s[i]["dur_s"] for i in STILL))
        self.assertEqual(self.asked, [])                                          # it starts by itself and asks nothing

    def test_it_turns_until_it_sees_the_tag(self):
        s = self.still(turned_deg=150.0)
        for i in NEEDS_TAG:
            self.assertNotIn("not measured", s[i]["msg"])
            self.assertIn(s[i]["status"], (PASS, WARN), s[i]["msg"])
        self.assertGreater(self.way, 60.0)
        self.assertLess(self.way, 400.0)

    def test_no_tag_anywhere_one_lap_and_the_rest_is_still_measured(self):
        s = self.still(prepare=lambda sa: sa.sim.hidden.update(sa.cfg["markers"]))
        for i in NEEDS_TAG:
            self.assertEqual(s[i]["status"], WARN)
            self.assertIn("no tag", s[i]["msg"])
        self.assertIn("drift", s["imu_drift"]["msg"])
        self.assertLess(self.way, 420.0)

    def test_told_not_to_turn_it_does_not(self):
        s = self.still(turned_deg=180.0, turn=False, prepare=lambda sa: sa.sim.hidden.update(sa.cfg["markers"]))
        self.assertLess(self.way, 5.0)
        self.assertIn("not to turn", s["filter_cal"]["msg"])
        self.assertIn("drift", s["imu_drift"]["msg"])

    def test_a_rover_that_drives_instead_of_turning_is_stopped(self):
        def swap(sa):
            sa.sim.hidden.update(sa.cfg["markers"])
            st = sa.app.selftest
            st._set_turn = lambda w, pwm=None: setattr(sa.core, "override", (0.2 if w else 0.0, 0.0, 1e18))
            self.at = (sa.sim.x, sa.sim.y)
        s = self.still(turned_deg=90.0, prepare=swap)
        self.assertIn("drove instead of turning", s["filter_cal"]["msg"])
        self.assertLess(math.hypot(self.sa.sim.x - self.at[0], self.sa.sim.y - self.at[1]), 0.4)

    def test_a_measuring_step_runs_although_the_one_before_it_failed(self):
        def broken(sa):
            sa.app.selftest.t_depth_floor = lambda s: (FAIL, "no floor")
        s = self.still(prepare=broken)
        self.assertNotIn(s["depth_tag"]["status"], (BLOCKED, SKIPPED))     # owner 2026-12-26: carry on with the rest
        self.assertIsNotNone(s["depth_tag"]["ran_at"])
        self.assertNotEqual(s["filter_cal"]["status"], BLOCKED)


if __name__ == "__main__":
    unittest.main()
