"""Camera-only 'not moving' check (core._camera_stall, safety.camera_stall_s).

Found in Webots: at stage 1 (camera only) the rover drove into a rock and pushed it for 2 minutes, nothing noticed. A wall bump
costs 50 points in the competition. The simulator lets the robot pass through rocks, so the test freezes the true pose instead.
"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from tests.harness import front_of_cfg, run_mission  # noqa: E402
from autonomy.core import camera_stall_check  # noqa: E402


class CameraStallTests(IsolatedTest):
    def test_stuck_rover_is_stopped_within_seconds(self):
        start = front_of_cfg(1, 4.5)
        frozen = {}

        def hook(i, t, cfg, io, core, cmd):
            s = io.sim
            if t > 4.0:                                        # from here on the rover is stuck (pushing a rock)
                if not frozen:
                    frozen.update(x=s.x, y=s.y, yaw=s.yaw, t=t)
                s.x, s.y, s.yaw = frozen["x"], frozen["y"], frozen["yaw"]

        r = run_mission(stage=1, start=start, secs=40, hook=hook, overrides={"mission": {"tour": [1]}})
        self.assertEqual(r["state"], "FAULT", r["reason"])
        self.assertIn("not moving", r["reason"])
        self.assertLess(r["t"] - frozen["t"], 8.0, "should stop a few seconds after getting stuck")

    def test_normal_approach_does_not_trigger(self):
        r = run_mission(stage=1, start=front_of_cfg(1, 4.5), secs=80, overrides={"mission": {"tour": [1]}})
        self.assertEqual(r["state"], "DONE", r["reason"])


def window(speed, n=30, dt=0.1, tag_until=None, r0=4.4, gain=1.0, bearing=0.1):
    """Synthetic camera_stall window: n samples dt apart at commanded `speed`; tag 0 is in view up to sample `tag_until`
    (default: always). The range closes by gain * commanded travel (gain 0 = a stuck rover with a constant range)."""
    cs = []
    for i in range(n):
        seen = {0: (r0 - gain * speed * dt * i, bearing)} if (tag_until is None or i < tag_until) else {}
        cs.append((i * dt, speed, seen))
    return cs


class CameraStallDecisionTests(unittest.TestCase):
    def test_tag_that_leaves_the_view_early_is_not_a_stall(self):
        """tag_hidden seed 3: the tag is seen while closing for ~1.9 s of the 3 s, then lost; the rover really moved."""
        cs = window(0.15, tag_until=25, gain=0.3)
        # observed change 0.09 m: below 0.25 * whole-window travel (0.11) but above 0.25 * the travel between the medians (0.08)
        self.assertIsNone(camera_stall_check(cs, 3.0))

    def test_stuck_rover_faults_at_several_speeds(self):
        for speed in (0.12, 0.15, 0.3):
            with self.subTest(speed=speed):
                txt = camera_stall_check(window(speed, gain=0.0), 3.0)
                self.assertIsNotNone(txt)
                self.assertIn("not moving", txt)

    def test_stuck_rover_with_early_lost_tag_still_faults(self):
        self.assertIsNotNone(camera_stall_check(window(0.2, tag_until=25, gain=0.0), 3.0))

    def test_one_tag_with_bad_last_ranges_is_not_a_stall_while_another_comes_closer(self):
        """Measured in tests/test_arena.py (seed 1): tag 1 left the picture and its last two ranges were 0.5 m too long; tag 0 closed 0.8 m."""
        good, stuck = window(0.3, r0=6.95, bearing=-0.2), window(0.3, r0=6.92, gain=0.0, bearing=0.4)
        both = [(t, v, {**a, 1: b[0]}) for (t, v, a), (_, _, b) in zip(good, stuck)]
        self.assertIsNone(camera_stall_check(both, 3.0))
        still = window(0.3, r0=6.95, gain=0.0, bearing=-0.2)
        self.assertIsNotNone(camera_stall_check([(t, v, {**a, 1: b[0]}) for (t, v, a), (_, _, b) in zip(still, stuck)], 3.0))      # both stand still: stuck

    def test_a_tag_that_enters_the_picture_with_two_bad_ranges_is_not_a_stall(self):
        """Measured (test_sim_missions seed 4, 2026-12-26): tag 2 came into the picture at the end of the first quarter with two ranges 0.2 m too short,
        then went 6.50 -> 6.21 m at 0.15 m/s."""
        r = [6.29, 6.29] + list(np.linspace(6.50, 6.21, 45))
        cs = [(44.95 + 0.05 * i, 0.15, {2: (r[i - 13], math.radians(-23.5))} if i >= 13 else {}) for i in range(60)]
        self.assertIsNone(camera_stall_check(cs, 3.0))

    def test_a_stuck_rover_is_still_found_with_noisy_ranges(self):
        """Noise as measured for far tags, some pictures bad: whoever stands still is stopped, also when it moved a little first."""
        for seed in range(20):
            r = np.random.default_rng(seed)
            R = 6.3 + r.normal(0, 0.03, 60)
            R[r.choice(np.arange(15, 45), 8, replace=False)] += 0.3
            R[:10] += np.linspace(0.05, 0.0, 10)
            self.assertIsNotNone(camera_stall_check([(0.05 * i, 0.15, {2: (R[i], -0.4)}) for i in range(60)], 3.0), seed)

    def test_normal_closing_does_not_fault(self):
        self.assertIsNone(camera_stall_check(window(0.2), 3.0))


if __name__ == "__main__":
    unittest.main()
