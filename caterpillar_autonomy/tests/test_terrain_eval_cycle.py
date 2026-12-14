"""tools/terrain_eval.py cycle mode helpers: world_start (the robot pose in a world file), run_setup (stage 6, cycle mission, lidar off for a
cycle run; waypoints for a goal run), CycleCounter (dump steps passed), _final_err and _wslenv's extra names. No ROS, no Webots."""
import argparse
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import terrain_eval as T  # noqa: E402  (imports tests/ first: temp config and data folders)


def args(**kw):
    base = dict(cycles=4, goal_tol=0.3)
    base.update(kw)
    return argparse.Namespace(**base)


class WorldStartTests(unittest.TestCase):
    def test_reads_the_robot_pose_of_a_terrain_world(self):
        x, y, yaw = T.world_start(T.world_text("easy"))
        self.assertAlmostEqual(x, 0.9606, places=4)
        self.assertAlmostEqual(y, 4.1938, places=4)
        self.assertAlmostEqual(yaw, -0.78540, places=4)

    def test_negative_axis_flips_the_angle_and_the_first_robot_is_used(self):
        text = "Robot {\n  translation 1 2 0.1\n  rotation 0 0 -1 0.5\n  children [\n  ]\n}\n"
        self.assertEqual(T.world_start(text), (1.0, 2.0, -0.5))

    def test_missing_robot_or_non_z_rotation_raises(self):
        with self.assertRaises(ValueError):
            T.world_start("World {\n}\n")
        with self.assertRaises(ValueError):
            T.world_start("Robot {\n  translation 0 0 0\n  rotation 1 0 0 0.3\n}\n")

    def test_cycle_scenario_is_named_and_goalless(self):
        name, scen = T.cycle_scenario("easy", 4)
        self.assertEqual(name, "C4")
        self.assertIsNone(scen[1])
        self.assertEqual(len(scen[0]), 3)


class RunSetupTests(unittest.TestCase):
    CONFIGS = {"RX2": {"stage": 4, "overrides": {"depth": {"enabled": True}, "explorer": {"odom_source": "fused"}}, "ros": "explorer"},
               "D0": {"stage": 4, "overrides": {"depth": {"enabled": True}}}}

    def test_cycle_run_forces_stage6_cycle_mode_lidar_off_and_no_plan(self):
        stage, ov = T.run_setup("easy", "RX2", self.CONFIGS, (1.0, 2.0, 0.0), None, args())
        self.assertEqual(stage, 6)
        self.assertEqual(ov["mission"], {"mode": "cycle", "cycles_total": 4})
        self.assertNotIn("plan", ov["mission"])
        self.assertNotIn("waypoints", ov)
        self.assertFalse(ov["features"]["lidar"])
        self.assertTrue(ov["depth"]["enabled"])
        self.assertEqual(ov["explorer"]["odom_source"], "fused")          # the config's own overrides are kept
        self.assertNotIn("sim", ov)

    def test_goal_run_keeps_stage_and_drives_to_the_goal(self):
        stage, ov = T.run_setup("easy", "D0", self.CONFIGS, (1.0, 2.0, 0.0), (5.0, 2.0), args())
        self.assertEqual(stage, 4)
        self.assertEqual(ov["mission"]["plan"], [dict(kind="goto_waypoint", target="w:goal")])
        self.assertEqual(ov["waypoints"]["goal"]["x"], 5.0)
        self.assertNotIn("features", ov)


class CycleCounterTests(unittest.TestCase):
    PLAN = [dict(kind="goto"), dict(kind="excavate"), dict(kind="goto"), dict(kind="dump")] * 2

    def counter(self, plan=None):
        plan = plan or self.PLAN
        calls = []

        def fetch():
            calls.append(1)
            return {"plan": {"steps": [dict(kind=s["kind"]) for s in plan]}}
        return T.CycleCounter(fetch), calls

    def test_counts_dump_steps_below_the_current_step(self):
        c, calls = self.counter()
        self.assertEqual(c.update(dict(steps=8, step=0)), 0)
        self.assertEqual(c.update(dict(steps=8, step=3)), 0)          # dump 3 in progress: not passed yet
        self.assertEqual(c.update(dict(steps=8, step=4)), 1)
        self.assertEqual(c.update(dict(steps=8, step=8)), 2)          # DONE: every dump passed
        self.assertEqual(len(calls), 1)                               # the plan is fetched once for this length

    def test_plan_is_fetched_again_when_its_length_changes(self):
        c, calls = self.counter()
        c.update(dict(steps=8, step=4))
        c.update(dict(steps=9, step=4))
        self.assertEqual(len(calls), 2)

    def test_no_step_yet_keeps_the_last_value(self):
        c, _ = self.counter()
        self.assertIsNone(c.update({}))
        c.update(dict(steps=8, step=8))
        self.assertEqual(c.update({"steps": None}), 2)

    def test_failed_fetch_keeps_the_last_value(self):
        def boom():
            raise OSError("no dashboard")
        c = T.CycleCounter(boom)
        self.assertIsNone(c.update(dict(steps=8, step=4)))


class FinalErrTests(unittest.TestCase):
    def test_goal_none_gives_none(self):
        self.assertIsNone(T._final_err((0.0, 1.0, 1.0, 0.0), None))
        self.assertIsNone(T._final_err(None, (1.0, 1.0)))
        self.assertEqual(T._final_err((0.0, 4.0, 6.0, 0.0), (1.0, 2.0)), 5.0)


class WslEnvTests(unittest.TestCase):
    def test_extra_names_are_added_once(self):
        out = T._wslenv(None, (T.E.ENV_OVERRIDES, T.RTAB_DB_ENV))
        self.assertEqual(out, f"{T.E.ENV_OVERRIDES}:{T.RTAB_DB_ENV}")
        self.assertEqual(T._wslenv(out, (T.E.ENV_OVERRIDES, T.RTAB_DB_ENV)), out)


if __name__ == "__main__":
    unittest.main()
