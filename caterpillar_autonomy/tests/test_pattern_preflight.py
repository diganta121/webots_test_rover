"""The pattern test refuses to start inside a safety veto instead of limping (found on the rover 2026-12-09).  python -m unittest tests.test_pattern_preflight -v"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.config import load_config  # noqa: E402
from autonomy.safety import SafetySupervisor  # noqa: E402
from autonomy.types import LidarScan  # noqa: E402


class ScenePreflightTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="webots", stage=5)          # stage 5: the LiDAR is in the safety corridor
        self.s = SafetySupervisor(self.cfg)

    def scan(self, pts, t=10.0):
        pts = np.asarray(pts, dtype=float).reshape(-1, 2)
        self.s.set_scan(LidarScan(t, pts, len(pts), None, None))

    def test_a_clear_scene_may_start(self):
        self.scan([[3.0, 0.0], [-3.0, 0.5], [0.0, 3.0]])
        self.assertEqual(self.s.scene_problem(10.0, need_front_m=1.3), "")

    def test_something_inside_the_turning_circle_is_refused_with_its_distance(self):
        self.scan([[0.0, 0.15]])                                     # 0.15 m beside the rover centre (the sim rover's turning circle is ~0.2 m)
        why = self.s.scene_problem(10.0)
        self.assertIn("turning circle", why)
        self.assertIn("0.15 m", why)

    def test_too_little_free_floor_ahead_is_refused(self):
        self.scan([[1.0, 0.0], [1.0, 0.05]])                        # two returns: one noisy beam never counts (lidar.stop_min_points)
        why = self.s.scene_problem(10.0, need_front_m=1.3)
        self.assertIn("free ahead", why)

    def test_an_object_far_to_the_side_does_not_block(self):
        self.scan([[0.5, 2.0], [0.5, -2.0]])
        self.assertEqual(self.s.scene_problem(10.0, need_front_m=1.3), "")

    def test_without_a_lidar_in_the_safety_corridor_there_is_nothing_to_check(self):
        cfg = load_config(profile="webots", stage=1)
        s = SafetySupervisor(cfg)
        self.assertEqual(s.scene_problem(10.0, need_front_m=5.0), "")


if __name__ == "__main__":
    unittest.main()
