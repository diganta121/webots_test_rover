"""Depth obstacle memory (autonomy/near_memory.py): a rock that leaves the depth view at close range must still stop the rover
(found 2026-12-06: depth only, the rover drove into a rock it had seen half a second before)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402

import numpy as np  # noqa: E402

from autonomy.config import load_config  # noqa: E402
from autonomy.near_memory import NearMemory  # noqa: E402
from autonomy.types import DepthFrame  # noqa: E402
from tests.harness import run_mission, test_overrides  # noqa: E402


def _cfg():
    ov = test_overrides()
    ov["depth"] = {"enabled": True, "min_range_m": 0.6, "x_m": 0.0, "y_m": 0.0}
    return load_config(profile="webots", stage=6, overrides=ov)


def _frame(valid=True, w=160, h=120):
    d = np.full((h, w), 2.0 if valid else 0.0, np.float32)
    return DepthFrame(t=0.0, depth=d, fx=140.0, fy=140.0, cx=w / 2, cy=h / 2)


class UnitTests(unittest.TestCase):
    def test_points_that_leave_the_view_are_kept_and_follow_the_motion(self):
        m = NearMemory(_cfg())
        m.update(np.array([[0.8, 0.0]]), _frame(), (0.0, 0.0, 0.0), 0.0)
        # drove 0.4 m forward: the rock is now 0.4 m ahead, closer than the 0.6 m minimum range -> out of view, kept
        m.update(np.zeros((0, 2)), _frame(), (0.4, 0.0, 0.0), 0.5)
        p = m.points((0.4, 0.0, 0.0), 0.5)
        self.assertEqual(len(p), 1)
        self.assertAlmostEqual(p[0, 0], 0.4, places=6)
        # turned 90 deg left on the spot: the rock is now on the right
        p = m.points((0.4, 0.0, math.pi / 2), 0.6)
        self.assertAlmostEqual(p[0, 1], -0.4, places=6)

    def test_a_point_seen_again_empty_is_dropped(self):
        m = NearMemory(_cfg())
        m.update(np.array([[1.5, 0.0]]), _frame(), (0.0, 0.0, 0.0), 0.0)
        m.update(np.zeros((0, 2)), _frame(), (0.0, 0.0, 0.0), 0.2)    # same place in view, nothing there now
        self.assertEqual(len(m.points((0.0, 0.0, 0.0), 0.2)), 0)

    def test_points_expire(self):
        c = _cfg()
        c["depth"]["memory_s"] = 5.0
        m = NearMemory(c)
        m.update(np.array([[0.3, 0.0]]), _frame(), (0.0, 0.0, 0.0), 0.0)
        self.assertEqual(len(m.points((0.0, 0.0, 0.0), 4.0)), 1)
        self.assertEqual(len(m.points((0.0, 0.0, 0.0), 6.0)), 0)

    def test_blind_frame_after_normal_frames_adds_a_stop_row(self):
        m = NearMemory(_cfg())
        for i in range(5):
            m.update(None, _frame(True), (0.0, 0.0, 0.0), 0.1 * i)
        self.assertFalse(m.blind)
        m.update(None, _frame(False), (0.0, 0.0, 0.0), 0.6)
        self.assertTrue(m.blind)
        self.assertGreater(len(m.points((0.0, 0.0, 0.0), 0.6)), 0)
        m.update(None, _frame(True), (0.0, 0.0, 0.0), 0.7)
        self.assertFalse(m.blind)

    def test_a_camera_that_never_saw_the_floor_is_not_blind(self):
        m = NearMemory(_cfg())
        m.update(None, _frame(False), (0.0, 0.0, 0.0), 0.0)
        self.assertFalse(m.blind)


class MissionTests(unittest.TestCase):
    def test_depth_only_rock_near_the_standoff_is_not_hit(self):
        ov = {"mission": {"tour": [2], "mode": "tour"}, "sim": {"obstacles": [dict(x=7.8, y=2.5, r=0.25, h=0.3)], "craters": []},
              "features": {"lidar": False}, "depth": {"enabled": True}}
        r = run_mission(6, seed=1, secs=40, start=dict(x=5.0, y=2.5, yaw=0.0), overrides=ov)
        self.assertFalse(r["collided"])
        self.assertIn(r["state"], ("DONE", "FAULT"))

    def test_memory_off_restores_the_old_behaviour(self):
        ov = test_overrides()
        ov["depth"] = {"enabled": True, "memory_s": 0}
        from autonomy.core import AutonomyCore
        c = AutonomyCore(load_config(profile="webots", stage=6, overrides=ov))
        self.addCleanup(c.close)
        self.assertIsNone(c.near_mem)


if __name__ == "__main__":
    unittest.main()
