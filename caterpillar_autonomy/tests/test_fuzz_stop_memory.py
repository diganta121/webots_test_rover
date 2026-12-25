"""Stop memory (autonomy/stop_memory.py), found by tools/fuzz_core.py on 2026-12-25 (reports/FUZZ_RESULTS.md):
  * YoloMemory: a rock the camera saw at 0.9 m and no longer sees (floor closer than ~1 m is out of view) must stay a stop point;
  * BlindWatch: a depth camera blind for a long time with no fresh LiDAR gives a reason (the mission FAULTs), it never removes a stop.
The last two tests replay the two fuzz cases through the real core on the simulator (about 1-2 minutes each)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402

from autonomy.config import load_config  # noqa: E402
from autonomy.stop_memory import BlindWatch, YoloMemory  # noqa: E402


def disc(x, y, r=0.11):
    return dict(x=x, y=y, r=r)


class YoloMemoryTests(tests.IsolatedTest):
    def setUp(self):
        super().setUp()
        self.cfg = load_config(profile="webots", stage=3)
        self.m = YoloMemory(self.cfg)

    def test_rock_that_left_the_image_is_still_returned(self):
        out = self.m.update("rocks", [disc(0.9, -0.1)], (0.0, 0.0, 0.0), 1.0)
        self.assertEqual(len(out), 1)
        out = self.m.update("rocks", [], (0.2, 0.0, 0.0), 1.7)             # next frame: nothing seen, the rover moved 0.2 m
        self.assertEqual(len(out), 1)
        self.assertAlmostEqual(out[0]["x"], 0.7, places=3)                    # robot frame of now
        self.assertAlmostEqual(out[0]["y"], -0.1, places=3)

    def test_it_only_adds_never_removes_current_discs(self):
        cur = [disc(1.5, 0.0), disc(2.0, 0.3)]
        out = self.m.update("rocks", cur, (0, 0, 0), 1.0)
        self.assertEqual(out[:2], cur)
        self.m.update("rocks", [disc(0.9, 0.0)], (0, 0, 0), 1.2)
        out = self.m.update("rocks", [disc(3.0, 1.0)], (0, 0, 0), 1.4)
        self.assertEqual(out[0], disc(3.0, 1.0))                              # the current list comes first and complete
        self.assertEqual(len(out), 2)                                         # + the remembered 0.9 m rock

    def test_far_rock_not_seen_again_is_dropped(self):
        self.m.update("rocks", [disc(2.0, 0.0)], (0, 0, 0), 1.0)
        out = self.m.update("rocks", [], (0, 0, 0), 1.3)                      # 2.0 m ahead is in view: not detected there = gone
        self.assertEqual(out, [])

    def test_expires_after_memory_s_of_driving_not_of_standing_still(self):
        self.cfg["yolo"]["memory_s"] = 3.0                                                       # short, so the test does not drive out of the radius
        self.m.update("rocks", [disc(0.9, 0.0)], (0, 0, 0), 1.0)
        ttl, still = float(self.cfg["yolo"]["memory_s"]), float(self.cfg["yolo"]["memory_still_s"])
        self.assertEqual(len(self.m.update("rocks", [], (0, 0, 0), 1.0 + ttl + 10.0)), 1)      # standing still: the clock does not run
        self.assertEqual(self.m.update("rocks", [], (0, 0, 0), 1.0 + still + 1.0), [])         # ... up to the absolute limit
        self.m.update("rocks", [disc(0.9, 0.0)], (0, 0.0, 0), 100.0)
        t, y = 100.0, 0.0
        while t < 100.0 + ttl - 1.0:                                                           # driving sideways along the rock's x
            t, y = t + 0.5, y + 0.02
            self.assertEqual(len(self.m.update("rocks", [], (0, y, 0), t)), 1)
        t, y = t + 2.0, y + 0.02
        self.assertEqual(self.m.update("rocks", [], (0, y, 0), t), [])

    def test_beside_or_behind_stays_until_farther_than_the_radius(self):
        self.m.update("rocks", [disc(0.9, 0.0)], (0, 0, 0), 20.0)
        out = self.m.update("rocks", [], (0.0, 0.0, math.pi), 20.5)                          # turned round: the rock is 0.9 m behind
        self.assertEqual(len(out), 1)
        self.assertLess(out[0]["x"], 0.0)
        self.assertEqual(self.m.update("rocks", [], (2.5, 0.0, 0.0), 21.0), [])              # driven on: 1.6 m behind, farther than memory_radius_m

    def test_a_box_cut_off_by_the_picture_does_not_move_a_known_rock_away(self):
        """It says "at most 1.06 m" in every frame while the rover drives 0.24 m nearer: the rock measured whole before that stays where it is."""
        self.m.update("rocks", [disc(1.1, -0.1)], (0, 0, 0), 1.0)
        for k in range(1, 5):
            out = self.m.update("rocks", [dict(disc(1.06, -0.1), cut=True)], (0.06 * k, 0.0, 0.0), 1.0 + 0.4 * k)
            self.assertAlmostEqual(min(d["x"] for d in out), min(1.1 - 0.06 * k, 1.06), places=3)
        self.m.update("rocks", [disc(1.0, -0.1)], (0.24, 0, 0), 3.0)                         # seen whole again: that reading counts
        self.assertAlmostEqual(self.m.update("rocks", [], (0.24, 0, 0), 3.1)[0]["x"], 1.0, places=3)

    def test_same_rock_seen_again_replaces_the_old_reading(self):
        self.m.update("rocks", [disc(1.0, 0.0)], (0, 0, 0), 1.0)
        out = self.m.update("rocks", [disc(1.05, 0.02)], (0, 0, 0), 1.4)
        self.assertEqual(len(out), 1)

    def test_models_do_not_mix_and_off_switch(self):
        self.m.update("rocks", [disc(0.9, 0.0)], (0, 0, 0), 1.0)
        self.assertEqual(self.m.update("objects", [], (0, 0, 0), 1.1), [])
        self.cfg["yolo"]["memory_s"] = 0.0
        self.assertEqual(self.m.update("rocks", [], (0, 0, 0), 1.2), [])


class BlindWatchTests(tests.IsolatedTest):
    def setUp(self):
        super().setUp()
        self.cfg = load_config(profile="webots", stage=5)
        self.limit = float(self.cfg["depth"]["blind_fault_s"])
        self.w = BlindWatch(self.cfg)

    def test_fires_once_after_the_limit_without_lidar(self):
        self.assertEqual(self.w.update(0.0, True, False), "")
        self.assertEqual(self.w.update(self.limit - 0.5, True, False), "")
        why = self.w.update(self.limit + 0.1, True, False)
        self.assertIn("depth camera blind", why)
        self.assertEqual(self.w.update(self.limit + 1.0, True, False), "")      # once per episode

    def test_fresh_lidar_never_fires_and_restarts_the_clock(self):
        self.w.update(0.0, True, False)
        self.assertEqual(self.w.update(self.limit + 5.0, True, True), "")
        self.assertEqual(self.w.update(self.limit + 6.0, True, False), "")      # the clock restarted when the LiDAR was fresh

    def test_picture_good_again_resets(self):
        self.w.update(0.0, True, False)
        self.w.update(self.limit + 1.0, True, False)
        self.assertEqual(self.w.update(self.limit + 2.0, False, False), "")
        self.w.update(self.limit + 3.0, True, False)
        self.assertNotEqual(self.w.update(2 * self.limit + 4.0, True, False), "")

    def test_zero_switches_off(self):
        self.cfg["depth"]["blind_fault_s"] = 0
        self.assertEqual(self.w.update(0.0, True, False), "")
        self.assertEqual(self.w.update(1000.0, True, False), "")


def _fuzz():
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
    import fuzz_core
    return fuzz_core


class FuzzCaseReplayTests(tests.IsolatedTest):
    def test_case_30_rover_stops_before_the_rock_it_saw(self):
        f = _fuzz()
        r = f.run_case(f.make_case(30, 3))
        codes = [x["code"] for x in r["findings"] if x["code"] not in ("I7", "H1")]
        self.assertNotIn("S1", codes, r["findings"])

    def test_case_30_first_rock_only(self):
        """Case 30 with only the first of its three bursts of manual driving: the stop before the first rock, whatever a person does later."""
        f = _fuzz()
        case = f.make_case(30, 3)
        case["teleop"] = case["teleop"][:1]
        r = f.run_case(case)
        codes = [x["code"] for x in r["findings"] if x["code"] not in ("I7", "H1")]
        self.assertNotIn("S1", codes, r["findings"])

    def test_depth_dropout_90_without_lidar_faults_with_a_reason(self):
        f = _fuzz()
        r = f.run_case(f.make_table_case("depth_dropout_90_no_lidar", 1))
        self.assertEqual(r["state"], "FAULT", (r["state"], r["findings"]))
        self.assertIn("depth camera blind", r["reason"])


if __name__ == "__main__":
    unittest.main()
