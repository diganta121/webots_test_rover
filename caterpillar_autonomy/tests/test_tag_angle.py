"""One tag's apparent angle is unreliable from far away, its distance and direction are not (Webots, 2026-12-23: a right pose was thrown 0.6 m to the side)."""
import math
import types
import unittest

import tests  # noqa: F401
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.ekf import tag_fix

TAG = {"x": 8.9, "y": 2.5, "normal_yaw": math.pi, "size_m": 0.4, "sigma_m": 0.05}


def sighting(pose, angle_err=0.0):
    """What the camera reports of TAG from this true pose, with the tag's apparent angle wrong by angle_err."""
    dx, dy = TAG["x"] - pose[0], TAG["y"] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    p = (c * dx + s * dy, -s * dx + c * dy)
    return types.SimpleNamespace(id=2, p_robot=p, range_m=math.hypot(*p), bearing=math.atan2(p[1], p[0]), normal_heading=TAG["normal_yaw"] - pose[2] + angle_err)


def ask(true, believed, angle_err, pos_std=0.05):
    core = types.SimpleNamespace(cfg=load_config(profile="webots"), ekf=types.SimpleNamespace(initialised=True, pos_std=pos_std, x=list(believed)))
    o = sighting(true, angle_err)
    return AutonomyCore._tag_angle_misread(core, o, TAG, (0.0, 0.0, 0.0), tag_fix(o, TAG)[:2])


class TagAngle(unittest.TestCase):
    P = (6.0, 2.0, 0.1)

    def test_a_misread_angle_keeps_the_pose(self):
        for deg in (-30, -9, 9, 30):
            q = ask(self.P, self.P, math.radians(deg))
            self.assertIsNotNone(q, deg)
            self.assertLess(math.hypot(q[0] - self.P[0], q[1] - self.P[1]), 0.01)

    def test_a_wrong_position_or_heading_is_still_corrected_by_the_tag(self):
        self.assertIsNone(ask(self.P, (6.0, 2.6, 0.1), 0.0))                         # 0.6 m to the side
        self.assertIsNone(ask(self.P, (5.2, 2.0, 0.1), math.radians(5)))             # 0.8 m back
        self.assertIsNone(ask(self.P, (6.3, 2.0, 0.1 + math.radians(30)), 0.0))      # position and heading wrong

    def test_close_to_the_tag_or_with_an_unsure_pose_the_angle_is_believed(self):
        near = (7.9, 2.4, 0.1)
        self.assertIsNone(ask(near, near, math.radians(20)))
        self.assertIsNone(ask(self.P, self.P, math.radians(9), pos_std=0.5))


if __name__ == "__main__":
    unittest.main()
