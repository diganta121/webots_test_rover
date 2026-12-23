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

    def test_a_low_rock_below_the_picture_is_not_forgotten(self):
        cfg = _cfg()
        cfg["depth"].update(z_m=0.366, min_range_m=0.3, pitch_deg=0.0)                  # the real rover's mount
        m = NearMemory(cfg)
        fr = _frame()
        m.update(np.array([[0.9, 0.0]]), fr, (0.0, 0.0, 0.0), 0.0)
        m.update(np.zeros((0, 2)), fr, (0.4, 0.0, 0.0), 0.5)                            # 0.5 m ahead: the picture ends 0.15 m above the floor
        self.assertEqual(len(m.points((0.4, 0.0, 0.0), 0.5)), 1)
        m = NearMemory(cfg)
        m.update(np.array([[1.5, 0.0]]), fr, (0.0, 0.0, 0.0), 0.0)
        m.update(np.zeros((0, 2)), fr, (0.0, 0.0, 0.0), 0.5)                            # far enough to see the floor there: really gone
        self.assertEqual(len(m.points((0.0, 0.0, 0.0), 0.5)), 0)

    def test_points_expire(self):
        c = _cfg()
        c["depth"]["memory_s"] = 5.0
        m = NearMemory(c)
        m.update(np.array([[0.3, 0.0]]), _frame(), (0.0, 0.0, 0.0), 0.0)
        self.assertEqual(len(m.points((0.0, 0.0, 0.0), 4.0)), 1)
        self.assertEqual(len(m.points((0.0, 0.0, 0.0), 6.0)), 0)

    def test_a_near_rock_is_not_forgotten_while_standing_next_to_it(self):
        """Webots, 2026-12-22: 40 s next to a block inside the blind distance, forgotten after 20 s, then driven into."""
        c = _cfg()
        c["depth"].update(memory_s=5.0, memory_still_s=30.0)
        m = NearMemory(c)
        m.update(np.array([[0.3, 0.0]]), _frame(), (0.0, 0.0, 0.0), 0.0)
        n = [len(m.points((0.0, 0.0, 0.01 * i), i * 0.1)) for i in range(321)]              # turning on the spot counts as standing
        self.assertEqual((n[250], n[320]), (1, 0))                                         # kept, but not for ever
        m.update(np.array([[0.3, 0.0]]), _frame(), (0.0, 0.0, 0.0), 40.0)
        n = [len(m.points((-0.02 * i, 0.0, 0.0), 40.0 + i * 0.1)) for i in range(100)]      # driven away from it: expires as before
        self.assertEqual((n[40], n[90]), (1, 0))

    def test_a_confirmed_rock_is_not_gone_after_one_frame_without_it(self):
        """Webots and simulator, 2026-12-22: a low rock was missed in single frames at 0.5-0.7 m, erased, and driven into."""
        ov = test_overrides()
        ov["depth"] = {"enabled": True, "min_range_m": 0.3, "x_m": 0.0, "y_m": 0.0}
        ov["mission"] = {"zones": {"enabled": True, "excavation": {"x_m": 3.0, "y_m": 0.0}, "dump": {"x_m": 0.0, "y_m": 1.0}}}
        m, here, rock = NearMemory(load_config(profile="webots", stage=6, overrides=ov)), (0.0, 0.0, 0.0), np.array([[1.5, 0.0]])
        for i in range(12):
            m.update(rock, _frame(), here, i * 0.1)
        m.update(None, _frame(), here, 1.2)
        self.assertGreater(len(m.points(here, 1.2)), 0)
        for i in range(13, 30):
            m.update(None, _frame(), here, i * 0.1)
        self.assertEqual(len(m.points(here, 3.0)), 0)                                      # seen empty for long enough: really gone (it was moved)

    def test_an_expired_rock_still_stops_a_blind_recovery_move(self):
        """Webots easy3 seed 1, 2026-12-23: seen, forgotten after 20 s of turning beside it, then recovery drove 0.4 m forward into it."""
        ov = test_overrides()
        ov["depth"] = {"enabled": True, "min_range_m": 0.3, "x_m": 0.0, "y_m": 0.0, "memory_s": 5.0}
        ov["mission"] = {"zones": {"enabled": True, "excavation": {"x_m": 3.0, "y_m": 0.0}, "dump": {"x_m": 0.0, "y_m": 1.0}}}
        m, rock = NearMemory(load_config(profile="webots", stage=6, overrides=ov)), np.array([[1.0, 0.0]])
        for i in range(12):
            m.update(rock, _frame(), (0.0, 0.0, 0.0), i * 0.1)
        for i in range(12, 100):
            away = (-0.01 * (i % 10), 0.0, 3.14)                                           # turned away, moving a little
            m.update(None, _frame(), away, i * 0.1)
            p = m.points(away, i * 0.1)
        self.assertEqual(len(p), 0)                                                        # no stop point any more: it does not hold the rover
        self.assertTrue(m.old_ahead((0.8, 0.0, 0.0), 0.1))                                 # but nobody drives into it blind
        self.assertFalse(m.old_ahead((0.4, 0.0, 1.57), 0.1))                               # 0.6 m beside it (the rover is 0.51 m wide)
        m.update(None, _frame(), (0.0, 0.0, 0.0), 10.0)                                    # looked again: nothing there
        self.assertFalse(m.old_ahead((0.8, 0.0, 0.0), 0.1))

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
