"""Straight reverse limit (safety.reverse_max_m / reverse_max_work_m): the rover has no rear camera, so it never backs up far."""
import math
import os
import sys
import unittest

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


class ReverseLimitTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        cfg = load_config()
        cfg["features"]["lidar"] = False                 # no range sensor: only the reverse limit acts
        self.sup = SafetySupervisor(cfg)
        self.sc = cfg["safety"]

    def drive(self, v, w=0.0, secs=1.0, work=False):
        """Command (v, w) for secs; returns the distance moved (signed, forward +)."""
        moved = 0.0
        for i in range(int(secs / DT)):
            out = self.sup.filter(i * DT, DT, DriveCommand(v=v, w=w, reverse_long=work), Frame())
            moved += out.v * DT
        return moved

    def test_plain_reverse_stops_at_half_a_metre(self):
        moved = self.drive(-0.3, secs=20)
        self.assertGreater(moved, -self.sc["reverse_max_m"] - 0.02)
        self.assertLess(moved, -0.4, "should still back up most of the allowance")

    def test_work_reverse_allows_two_metres(self):
        moved = self.drive(-0.3, secs=30, work=True)
        self.assertGreater(moved, -self.sc["reverse_max_work_m"] - 0.02)
        self.assertLess(moved, -1.8)

    def test_pivot_and_pause_do_not_reset_the_run(self):
        a = self.drive(-0.3, secs=20)
        self.drive(0.0, w=1.0, secs=3)
        b = self.drive(-0.3, secs=10)
        self.assertGreater(a + b, -self.sc["reverse_max_m"] - 0.02)

    def test_forward_driving_resets_the_run(self):
        self.drive(-0.3, secs=20)
        fwd = self.drive(0.3, secs=3)
        self.assertGreater(fwd, self.sc["reverse_reset_fwd_m"])
        again = self.drive(-0.3, secs=20)
        self.assertLess(again, -0.4)

    def test_reason_says_why(self):
        self.drive(-0.3, secs=20)
        self.assertEqual(self.sup.info["limit"], "reverse limit")

    def test_flag_is_passed_through(self):
        out = self.sup.filter(0.0, DT, DriveCommand(reverse_long=True), Frame())
        self.assertTrue(out.reverse_long)
        self.assertTrue(math.isfinite(out.v))


if __name__ == "__main__":
    unittest.main()
