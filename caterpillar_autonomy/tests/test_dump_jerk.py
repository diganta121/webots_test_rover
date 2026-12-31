"""The back-and-forth while dumping (mission.dump.jerk): off by default, ends where it started, over after `count` times."""
import unittest

from autonomy.mission import dump_jerk


class DumpJerkTests(unittest.TestCase):
    def test_back_then_forward_and_net_zero(self):
        j = {"enabled": True, "start_s": 3.0, "count": 2, "leg_s": 0.4, "speed_mps": 0.1}
        self.assertEqual(dump_jerk(j, 2.9), 0.0)
        self.assertLess(dump_jerk(j, 3.1), 0.0)
        self.assertGreater(dump_jerk(j, 3.5), 0.0)
        self.assertEqual(dump_jerk(j, 4.7), 0.0)
        self.assertAlmostEqual(sum(dump_jerk(j, 0.005 + 0.01 * i) for i in range(800)), 0.0)

    def test_off_by_default(self):
        self.assertEqual(dump_jerk(None, 3.1), 0.0)
        self.assertEqual(dump_jerk({"enabled": False}, 3.1), 0.0)


if __name__ == "__main__":
    unittest.main()
