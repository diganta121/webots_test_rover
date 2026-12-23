"""Start search stopped before it found the position: the tags still give it, also when the rover faces the other way (recording of 2026-12-22)."""
import math
import types
import unittest

import tests  # noqa: F401
from autonomy.config import load_config
from autonomy.core import AutonomyCore


class IdleStartFix(unittest.TestCase):
    def core(self):
        c = AutonomyCore(load_config(profile="hardware", stage=6, overrides={"features": {"lidar": False}}))
        c.forget_pose()
        self.assertFalse(c._fix_idle)
        return c

    def see(self, c, tid, pose, n):
        m = c.cfg["markers"][tid]
        dx, dy = m["x"] - pose[0], m["y"] - pose[1]
        cs, s = math.cos(pose[2]), math.sin(pose[2])
        p = (cs * dx + s * dy, -s * dx + cs * dy)
        for _ in range(n):
            c.start_fix.add(tid, p, m["normal_yaw"] - pose[2], math.hypot(*p), (0.0, 0.0, 0.0))

    def test_position_found_without_a_mission_facing_back(self):
        c = self.core()
        c._fix_idle, c.hist = True, types.SimpleNamespace(pose_at=lambda t: (0.0, 0.0, 0.0))
        pose = (4.0, 0.6, 2.0)
        a, b = list(c.cfg["markers"])[:2]
        self.see(c, a, pose, 5)
        c._idle_start_fix(1.0)
        self.assertFalse(c.pose_found)                    # too few sightings: nothing believed yet
        self.see(c, a, pose, 5)
        self.see(c, b, pose, 10)
        c._idle_start_fix(1.1)
        self.assertTrue(c.pose_found)
        self.assertIsNone(c.start_fix)
        for got, want in zip(c.ekf.x[:3], pose):
            self.assertAlmostEqual(float(got), want, delta=0.05)

    def test_a_new_mission_starts_a_new_search(self):
        c = self.core()
        c._fix_idle = True
        c.forget_pose()
        self.assertFalse(c._fix_idle)
        self.assertEqual(c.start_fix.seen, {})


if __name__ == "__main__":
    unittest.main()
