"""tools/arm_reach.py and the dig rule of tools/zone_eval.py (owner 2026-12-26): a dig may be 1.0 m off only when the arm's reach there is free."""
import math
import os
import sys
import tempfile
import unittest

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import tests  # noqa: F401,E402
import arm_reach as A  # noqa: E402
import zone_eval as Z  # noqa: E402
from autonomy.sim.terrain import Terrain  # noqa: E402

UP = math.pi / 2
CFG = Z.base_cfg()


def ground(*features):
    return Terrain(list(features), arena=(4.5, 2.5, 9.0, 5.0))


def one(pose, T, state="EXC_ARM_DOWN", **walls):
    return A.check([dict(t=0.0, state="GOTO", truth=(1.0, 1.0, 0.0)), dict(t=1.0, state=state, truth=pose), dict(t=2.0, state="GOTO", truth=(1.0, 1.0, 0.0))],
                   CFG, T, **(walls or dict(W=9.0, H=5.0)))


class SweepTests(unittest.TestCase):
    def test_config_arm_is_a_strip_from_the_body_to_the_dig_and_the_dump_point(self):
        s, a, z = A.sweeps(CFG), CFG["arm"], CFG["zone_eval"]
        for task, reach in (("dig", a["dig"]["reach_x_m"]), ("dump", a["dump"]["x_m"])):
            p = s[task]["config"]
            self.assertAlmostEqual(p[:, 0].min(), CFG["robot"]["length_m"] / 2)
            self.assertAlmostEqual(p[:, 0].max(), reach)
            self.assertAlmostEqual(np.ptp(p[p[:, 0] > reach - 0.05, 1]), z["bucket_width_m"])
            self.assertAlmostEqual(np.ptp(p[p[:, 0] < 0.4, 1]), z["arm_width_m"])

    def test_cad_arm_sits_front_right_and_is_as_long_as_its_shapes(self):
        c = A.cad_arm()
        self.assertGreater(c["x"], 0.1)
        self.assertLess(c["y"], -0.2)
        self.assertAlmostEqual(c["reach"], 0.62, delta=0.02)

    def test_a_point_that_is_not_ahead_of_the_body_is_an_error_not_a_pass(self):
        bad = Z.deep_merge(CFG, {"arm": {"dig": {"reach_x_m": 0.1}}})
        with self.assertRaises(ValueError):
            A.config_sweep(bad, "dig")


class TouchTests(unittest.TestCase):
    def test_free_ground(self):
        e, = one((8.0, 3.0, UP), ground())
        self.assertEqual((e["touch"], A.fails([e])), ([], []))

    def test_wall_ahead_and_wall_beside_the_arm(self):
        e, = one((8.0, 3.0, 0.0), ground())                                      # facing the wall 1.0 m away: the body is free, the arm is not
        self.assertIn("wall (config arm)", e["touch"])
        e, = one((8.70, 3.0, UP), ground())                                      # along the wall: only the arm at the right corner is over it
        self.assertEqual(e["touch"], ["wall (cad arm)"])
        self.assertEqual(one((8.70, 3.0, -UP), ground())[0]["touch"], [])        # the other way round it points into the arena

    def test_no_walls_nothing_to_touch(self):
        self.assertEqual(one((8.0, 3.0, 0.0), ground(), W=None, H=None)[0]["touch"], [])

    def test_a_rock_anywhere_under_the_arm_is_a_touch(self):
        rock = lambda x, y: ground(dict(type="rock", x=x, y=y, r=0.10, h=0.10))  # noqa: E731
        for state in ("EXC_ARM_DOWN", "DUMP"):
            self.assertIn("rock (config arm)", one((4.0, 2.0, 0.0), rock(5.0, 2.0), state)[0]["touch"])      # at the bucket
            self.assertIn("rock (config arm)", one((4.0, 2.0, 0.0), rock(4.5, 2.0), state)[0]["touch"])      # between bucket and body
            self.assertNotIn("rock (config arm)", one((4.0, 2.0, 0.0), rock(4.5, 2.3), state)[0]["touch"])   # beside the arm

    def test_bucket_in_a_crater(self):
        c = dict(type="crater", x=5.0, y=2.0, r=0.25, depth=0.12, rim_h=0.02)
        self.assertIn("crater (config arm)", one((4.0, 2.0, 0.0), ground(c))[0]["touch"])
        self.assertEqual(one((4.0, 3.5, 0.0), ground(c))[0]["touch"], [])

    def test_the_worst_pose_of_the_whole_action_counts(self):
        rows = [dict(t=k, state="EXC_ADVANCE", truth=(7.0 + 0.1 * k, 3.0, 0.0)) for k in range(10)]
        e, = A.check(rows, CFG, ground(), 9.0, 5.0)
        self.assertLess(e["config"]["wall"], 0.2 - 0.05)
        self.assertEqual(e["kind"], "dig")


class DigRuleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case = Z.parse_case("flat:9x5")
        cls.run_ = Z.make_run(cls.case, 1, tempfile.mkdtemp())

    def digs(self, dx=0.0, dy=0.0, yaw=UP):
        d, u = self.run_["dig"], self.run_["dump"]
        rows, t = [], 0.0
        for state, p in (("GOTO", (4.0, 2.5, 0.0)), ("EXC_ARM_DOWN", (d[0] + dx, d[1] + dy, yaw)), ("GOTO", (4.0, 2.5, 0.0)), ("DUMP", (u[0], u[1], -UP)), ("GOTO", (4.0, 2.5, 0.0))):
            t += 1.0
            rows.append(dict(t=t, truth=list(p), pose=list(p), err=None, state=state, step=0, dist=0.0, nav="", cmd=None))
        sc = Z.score(rows, self.run_, self.case, 1)
        pick = lambda fails: [f for f in fails if f.startswith(("dig", A.MARK))]        # noqa: E731
        return pick(sc["fails"]), pick(Z.old_rule(sc["fails"], sc["digs"]))

    def test_between_the_limits_new_passes_old_fails(self):
        new, old = self.digs(dy=-0.8)
        self.assertEqual(new, [])
        self.assertEqual(old, ["dig 1 is 0.8 m off"])

    def test_inside_the_limit_but_the_arm_over_the_wall_fails_only_the_new_rule(self):
        new, old = self.digs(yaw=0.0)
        self.assertEqual(len(new), 1)
        self.assertTrue(new[0].startswith(A.MARK) and new[0].endswith("at dig 1"))
        self.assertEqual(old, [])

    def test_beyond_a_metre_fails_both_once(self):
        new, old = self.digs(dy=-1.1)
        self.assertEqual((new, old), (["dig 1 is 1.1 m off"],) * 2)

    def test_the_rover_is_still_told_half_a_metre(self):
        self.assertEqual(self.run_["rover"]["mission"]["zones"]["excavation"]["tol_m"], 0.5)


if __name__ == "__main__":
    unittest.main()
