"""Camera-only 'not moving' check (core._camera_stall, safety.camera_stall_s).

Found in Webots: at stage 1 (camera only) the rover drove into a rock and pushed it for 2 minutes, nothing noticed. A wall bump
costs 50 points in the competition. The simulator lets the robot pass through rocks, so the test freezes the true pose instead.
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from tests.harness import front_of_cfg, run_mission  # noqa: E402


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


if __name__ == "__main__":
    unittest.main()
