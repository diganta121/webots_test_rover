"""LiDAR dropped mid-run, depth camera still there (owner 2027-01-01): drive on, but slower and never backwards blind."""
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


class LidarLostTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        cfg = load_config()
        cfg["features"]["lidar"] = False                 # as recovery._degrade leaves it
        self.sup = SafetySupervisor(cfg)
        self.sup.lidar_lost = True
        self.sc = cfg["safety"]

    def last(self, v, w=0.0, retrace=False):
        for i in range(60):
            out = self.sup.filter(i * DT, DT, DriveCommand(v=v, w=w, retrace=retrace), Frame())
        return out

    def test_speed_and_turn_are_capped_on_the_same_curve(self):
        out = self.last(0.15, 0.2)
        self.assertAlmostEqual(out.v, self.sc["lidar_lost_v_mps"], delta=0.005)
        self.assertAlmostEqual(out.w / out.v, 0.2 / 0.15, delta=0.05)
        self.assertAlmostEqual(self.last(0.0, 0.5).w, self.sc["lidar_lost_w_rad_s"], delta=0.005)

    def test_no_blind_reverse_but_the_own_track_may_be_retraced(self):
        self.assertEqual(self.last(-0.15).v, 0.0)
        self.assertEqual(self.sup.info["limit"], "no rear coverage")
        self.assertLess(self.last(-0.15, retrace=True).v, 0.0)

    def test_nothing_changes_with_a_working_lidar(self):
        self.sup.lidar_lost = False
        self.assertAlmostEqual(self.last(0.15).v, 0.15, delta=0.005)


if __name__ == "__main__":
    unittest.main()
