"""Three position bugs of the test-bot run of 2026-12-29 (02:01:29 map search outside the arena, 02:02:42 one near tag while turning, 02:03:19 two tags
against the position for 30 s). Rebuilt from the description of the run, not replayed from its log. UNVERIFIED on the rover.
python -m unittest tests.test_position_bugs"""
import dataclasses
import math
import unittest

from unittest import mock

from autonomy.mathutil import wrap

from tests import IsolatedTest
from tests.test_map_keep import Run, config as room_config
from tests.test_tag_pairs import TRUTH, Rig, seen


class MapSearchTests(IsolatedTest):
    def search_says(self, pose):
        r = Run(room_config(), secs=0.05)
        keep = r.core.keep
        r.core.moved_by_hand()
        keep.lost["t0"] = keep.lost["felt_t"] = r.sim.t - 10.0
        match = dict(pose=pose, score=0.9, second=0.3)
        with mock.patch.object(keep, "_fit", return_value=(0.9, 0.9)):
            for _ in range(2):                                       # twice the same: what is needed to be believed
                if keep.lost is not None:
                    keep._judge(r.sim.t, match, None)
        return keep

    def test_a_place_outside_the_arena_is_not_accepted(self):
        keep = self.search_says((3.10, -0.18, 0.0))                  # the room is x 0..4, y 0..3
        self.assertIsNotNone(keep.lost, "a place outside the arena was taken as the position")

    def test_a_place_inside_still_is(self):
        self.assertIsNone(self.search_says((3.10, 0.60, 0.0)).lost)


class TurningTests(IsolatedTest):
    NEAR = (1.2, 0.45, math.pi)                                      # 1.15 m from tag 0

    def swung(self, rig, a):
        """The tag as a picture taken in a turn may place it: swung round the rover by a."""
        o = seen(rig.core, self.NEAR, (0,), rig.t)[0]
        x, y = o.p_robot
        return [dataclasses.replace(o, p_robot=(x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)), bearing=o.bearing + a)]

    def test_one_near_tag_does_not_move_the_position_far_while_turning(self):
        for mission in (False, True):
            rig = Rig(mission, believed=self.NEAR, truth=self.NEAR)
            rig.core.w_prev, rig.core.motion.valid = 0.6, False
            worst = 0.0
            for _ in range(20):
                rig.picture(self.swung(rig, math.radians(30)))      # 0.6 m off
                worst = max(worst, rig.off())
            self.assertLess(worst, 0.2, f"mission {mission}")

    def test_standing_one_near_tag_still_corrects(self):
        rig = Rig(False, believed=(1.8, 0.45, math.pi), sigma=(0.15, 0.05), truth=self.NEAR)
        for _ in range(20):
            rig.picture(seen(rig.core, self.NEAR, (0,), rig.t))
        self.assertLess(rig.off(), 0.15)


class TwoTagTests(IsolatedTest):
    def settle(self, deg, off, n=120):                              # 12 s of pictures
        truth = (TRUTH[0], TRUTH[1], math.pi + math.radians(deg))
        rig = Rig(True, believed=(truth[0] + off[0], truth[1] + off[1], truth[2]), truth=truth)
        for _ in range(n):
            rig.picture(seen(rig.core, truth, (0, 1), rig.t))
        return rig

    def test_a_disagreement_two_tags_see_does_not_stand(self):
        for deg, off in ((0, (0.0, 0.6)), (33, (0.6, 0.0)), (33, (-0.6, 0.0))):      # sideways; one of the two near the picture edge
            rig = self.settle(deg, off)
            self.assertLess(rig.off(), 0.2, (deg, off))
            self.assertLess(rig.yaw_off(), 5.0, (deg, off))


class HeadingFlipTests(IsolatedTest):
    """The path with one update per tag (tagh off: also a filter bank): the IMU heading took what one picture of a pair said."""

    def pictures(self, deg, n):
        rig = Rig(False)
        rig.core.tagh.c["enabled"] = False
        a, bent = math.radians(deg), []
        rig.picture(seen(rig.core, TRUTH, (0, 1), rig.t))
        for o in seen(rig.core, TRUTH, (0, 1), rig.t):           # both tags swung round the rover: the pair says the heading is deg off
            x, y = o.p_robot
            bent.append(dataclasses.replace(o, p_robot=(x * math.cos(a) + y * math.sin(a), y * math.cos(a) - x * math.sin(a)),
                                            bearing=o.bearing - a, normal_heading=o.normal_heading - a))
        start = rig.core.imu.offset
        for _ in range(n):
            rig.picture(bent)
        return math.degrees(wrap(rig.core.imu.offset - start))

    def test_one_picture_of_a_pair_cannot_flip_the_heading(self):
        for deg in (40, 90, 180):
            self.assertLess(abs(self.pictures(deg, 1)), 2.0, deg)

    def test_several_pictures_that_agree_do(self):
        self.assertGreater(abs(self.pictures(90, 8)), 45.0)


if __name__ == "__main__":
    unittest.main()
