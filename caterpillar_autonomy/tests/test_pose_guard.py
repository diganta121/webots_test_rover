"""Odometry watch inside the core: fallback line in the health panel, switch event, pose-jump warning."""
import unittest

from tests import IsolatedTest
from tests.harness import run_mission


class CoreOdometryWatchTests(IsolatedTest):
    def test_fallback_source_is_shown_and_logged(self):
        seen = {}

        def hook(i, t, cfg, io, core, cmd):
            if i == 100:
                core.odo.update = lambda wp, dt: False       # no usable wheel data any more: the IMU drives the pose
            if i == 399:
                seen["problems"] = core.live_problems()
                seen["status"] = core.odow.status()
        run_mission(stage=3, seed=3, secs=22, hook=hook)
        self.assertTrue(any(p.startswith("odometry:") for p in seen["problems"]), seen)
        self.assertEqual(seen["status"]["src"], "imu")

    def test_best_source_of_the_setup_is_no_problem(self):
        seen = {}

        def hook(i, t, cfg, io, core, cmd):
            if i == 399:
                seen["problems"] = core.live_problems()
        run_mission(stage=2, seed=3, secs=22, hook=hook)           # no encoders in stage 2: the IMU is the best there is
        self.assertFalse(any(p.startswith("odometry:") for p in seen["problems"]), seen)

    def test_pose_jump_is_flagged(self):
        seen = {}

        def hook(i, t, cfg, io, core, cmd):
            if i == 100:
                core.pose_found = True
                core.ekf.x[0] += 1.5                      # a bad tag fix / map match moves the pose
            if i == 103:
                seen["problems"] = core.live_problems()
        run_mission(stage=2, seed=1, secs=8, hook=hook)
        self.assertTrue(any("jumped" in p for p in seen["problems"]), seen)


if __name__ == "__main__":
    unittest.main()
