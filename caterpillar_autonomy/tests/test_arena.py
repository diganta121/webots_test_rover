"""SLOW integration tests (about a minute each): full missions across the rulebook arena with rocks and craters.
python -m unittest tests.test_arena -v"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from tests.harness import run_mission


def pose_errors():
    errs = []

    def hook(i, t, cfg, io, core, cmd):
        if i % 20 == 0 and core.ekf.initialised:
            errs.append(math.hypot(core.ekf.x[0] - io.sim.x, core.ekf.x[1] - io.sim.y))
    return errs, hook


class ArenaTests(unittest.TestCase):
    def test_slam_crosses_the_arena_and_back_with_known_obstacles(self):
        errs, hook = pose_errors()
        r = run_mission(5, seed=3, secs=300, clutter=True, hook=hook, overrides={"mission": {"tour": [2, 0]}})
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertFalse(r["collided"])
        self.assertEqual(r["craters"], 0)
        self.assertLess(max(errs), 0.2)
        slam = r["core"].slam.stats
        self.assertGreater(slam["loops"], 0)
        self.assertGreater(slam["accepted"], 0.9 * slam["matches"])

    def test_depth_and_yolo_find_unknown_craters(self):
        """No obstacle prior at all: rocks come from the LiDAR, craters only from the depth camera and YOLO."""
        errs, hook = pose_errors()
        r = run_mission(5, seed=3, secs=300, clutter=True, hook=hook,
                        overrides={"mission": {"tour": [2, 0]}, "depth": {"enabled": True}, "yolo": {"enabled": True, "use_layout_prior": False},
                                   "slam": {"use_prior_map": False}})
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertFalse(r["collided"])
        self.assertEqual(r["craters"], 0)
        learned = [o for o in r["core"].obstacles.confirmed() if o["src"] != "layout"]
        self.assertTrue(any(o["kind"] == "crater" for o in learned))

    def test_without_depth_or_yolo_unknown_craters_are_hit(self):
        """Control for the test above: the 2D LiDAR alone cannot see craters."""
        r = run_mission(5, seed=3, secs=300, clutter=True, overrides={"mission": {"tour": [2, 0]}, "yolo": {"use_layout_prior": False},
                                                                     "slam": {"use_prior_map": False}})
        self.assertGreater(r["craters"], 0)

    def test_full_cycle_with_mechanism_in_cluttered_arena(self):
        r = run_mission(6, seed=4, secs=400, clutter=True, overrides={"mission": {"cycles_total": 1}, "autonomy": {"mode": "competition"}})
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertEqual([m for _, m in r["mech"]], ["ARM_DOWN", "ARM_UP", "DUMP"])
        self.assertFalse(r["collided"])


if __name__ == "__main__":
    unittest.main()
