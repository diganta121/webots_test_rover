"""Explorer mode (nav:=explorer, autonomy/explorer.py): hand-over between the navigator and the outside planner.
python -m unittest tests.test_explorer -v"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy import navigator as nv
from autonomy.config import load_config
from autonomy.explorer import ExternalDrive
from autonomy.mathutil import Pose2D
from tests.harness import test_overrides

EXPLORER = {"cmd_ttl_s": 0.4, "goal_resend_m": 0.3, "retry_s": 2.0, "max_fails": 3, "silent_s": 6.0, "blocked_s": 8.0}


def _cfg():
    return {"explorer": dict(EXPLORER)}


class ExternalDriveTests(unittest.TestCase):
    S = (4.0, 0.0)                                   # goal in the robot frame

    def _ext(self):
        return ExternalDrive(_cfg())

    def test_new_key_sends_one_goal(self):
        e = self._ext()
        pose = Pose2D(1.0, 2.0, 0.0)
        e.drive(0.0, ("w:g", 1), self.S, None, pose)
        g = e.pending()
        self.assertIsNotNone(g)
        self.assertEqual(g["seq"], 1)
        self.assertIsNone(e.pending())

    def test_resend_only_when_goal_moves_far_enough(self):
        e = self._ext()
        e.drive(0.0, ("w:g", 1), self.S, None, Pose2D(1.0, 2.0, 0.0))
        e.pending()
        e.drive(0.1, ("w:g", 1), self.S, None, Pose2D(1.1, 2.0, 0.0))      # 0.1 m: same goal
        self.assertIsNone(e.pending())
        e.drive(0.2, ("w:g", 1), self.S, None, Pose2D(1.5, 2.0, 0.0))      # 0.5 m in the world: resend
        g = e.pending()
        self.assertIsNotNone(g)
        self.assertEqual(g["seq"], 2)

    def test_command_ttl(self):
        e = self._ext()
        e.drive(0.0, ("w:g", 1), self.S, None, Pose2D(1.0, 2.0, 0.0))
        e.set_cmd(0.2, 0.1, 0.0)
        (v, w), why = e.drive(0.1, ("w:g", 1), self.S, None, Pose2D(1.0, 2.0, 0.0))
        self.assertEqual((v, w), (0.2, 0.1))
        self.assertIsNone(why)
        (v, w), why = e.drive(0.5, ("w:g", 1), self.S, None, Pose2D(1.0, 2.0, 0.0))
        self.assertEqual((v, w), (0.0, 0.0))

    def test_zero_command_clears_the_velocity(self):
        e = self._ext()
        e.drive(0.0, ("w:g", 1), self.S, None, Pose2D(1.0, 2.0, 0.0))
        e.set_cmd(0.2, 0.1, 0.0)
        e.set_cmd(0.0, 0.0, 0.05)
        (v, w), _ = e.drive(0.06, ("w:g", 1), self.S, None, Pose2D(1.0, 2.0, 0.0))
        self.assertEqual((v, w), (0.0, 0.0))

    def test_repeated_failures_give_up(self):
        e = self._ext()
        pose = Pose2D(1.0, 2.0, 0.0)
        t = 0.0
        e.drive(t, ("w:g", 1), self.S, None, pose)
        for _ in range(3):
            e.pending()
            e.on_result(e.goal["seq"], False, t, "aborted")
            t += 2.0                                 # retry_s
            _, why = e.drive(t, ("w:g", 1), self.S, None, pose)
        self.assertIsNotNone(why)
        self.assertIn("failed", why)

    def test_silent_planner_fails_after_silent_s(self):
        e = self._ext()
        pose = Pose2D(1.0, 2.0, 0.0)
        e.drive(0.0, ("w:g", 1), self.S, None, pose)
        e.pending()
        (v, w), why = e.drive(7.0, ("w:g", 1), self.S, None, pose)
        self.assertEqual((v, w), (0.0, 0.0))
        self.assertIsNotNone(why)
        self.assertIn("silent_s", why)

    def test_idle_cancels_and_drive_clears(self):
        e = self._ext()
        pose = Pose2D(1.0, 2.0, 0.0)
        e.drive(0.0, ("w:g", 1), self.S, None, pose)
        e.set_cmd(0.2, 0.0, 0.0)
        e.idle(0.0)                                  # same tick as the delegation: nothing to cancel
        self.assertFalse(e.cancel_wanted)
        e.idle(0.5)                                  # navigator did not delegate at 0.5 s
        self.assertTrue(e.cancel_wanted)
        self.assertIsNone(e._cmd)
        e.drive(0.6, ("w:g", 1), self.S, None, pose)
        self.assertFalse(e.cancel_wanted)

    def _blocked_ticks(self, e, pose, t0, seconds, dt=0.1):
        """Drive `seconds` of ticks with OUR safety holding the rover; returns (last failure text or None, end time)."""
        why_last, t = None, t0
        for _ in range(round(seconds / dt)):
            t += dt
            _, why = e.drive(t, ("w:g", 1), self.S, None, pose, blocked=True, dt=dt)
            why_last = why or why_last
        return why_last, t

    def test_blocked_too_long_is_a_failure_and_a_new_goal(self):
        e = self._ext()
        pose = Pose2D(1.0, 2.0, 0.0)
        e.drive(0.0, ("w:g", 1), self.S, None, pose)
        e.pending()
        sent = []
        t = 0.0
        for _ in range(90):                          # 9 s > explorer.blocked_s (8 s)
            t += 0.1
            e.drive(t, ("w:g", 1), self.S, None, pose, blocked=True, dt=0.1)
            g = e.pending()
            if g is not None:
                sent.append(g)
        self.assertEqual(e.fails, 1)
        self.assertIn("blocked by our safety", e.last_reason)
        self.assertEqual(len(sent), 1)
        self.assertEqual(sent[0]["seq"], 2)          # the goal is sent again at once, so Nav2 replans

    def test_blocked_then_free_is_not_a_failure(self):
        e = self._ext()
        pose = Pose2D(1.0, 2.0, 0.0)
        e.drive(0.0, ("w:g", 1), self.S, None, pose)
        e.pending()
        why, t = self._blocked_ticks(e, pose, 0.0, 3.0)
        self.assertIsNone(why)
        self.assertGreater(e.blocked_t, 2.5)
        e.drive(t + 0.1, ("w:g", 1), self.S, None, pose, blocked=False, dt=0.1)
        self.assertEqual(e.blocked_t, 0.0)
        self.assertEqual(e.fails, 0)

    def test_three_blocked_periods_give_up_with_the_failure_text(self):
        e = self._ext()
        pose = Pose2D(1.0, 2.0, 0.0)
        e.drive(0.0, ("w:g", 1), self.S, None, pose)
        e.pending()
        why, t = None, 0.0
        for _ in range(3):
            why_period, t = self._blocked_ticks(e, pose, t, 9.0)
            why = why_period or why
            e.drive(t + 0.1, ("w:g", 1), self.S, None, pose, blocked=False, dt=0.1)
            t += 0.1
        self.assertEqual(e.fails, 3)
        self.assertIsNotNone(why)
        self.assertIn("tries failed", why)
        self.assertIn("blocked by our safety", why)


class NavigatorIntegrationTests(IsolatedTest):
    def _cfg(self, explorer=True):
        ov = test_overrides()
        if explorer:
            ov["explorer"] = {"enabled": True}
        return load_config(profile="webots", stage=4, overrides=ov)

    def _nav_at_point(self, cfg):
        nav = nv.Navigator(cfg)
        nav.begin("w:g", {"distance_m": 1.0}, point=(5.0, 2.0, None))
        return nav

    def test_external_command_is_used_on_an_approach_leg(self):
        cfg = self._cfg()
        nav = self._nav_at_point(cfg)
        ext = ExternalDrive(cfg)
        pose = Pose2D(1.0, 2.0, 0.0)
        out, t = None, 0.0
        for _ in range(60):
            t += 0.05
            ext.set_cmd(0.2, 0.1, t)
            out = nav.step(nv.make_ctx(t=t, dt=0.05, pose=pose, map_ok=True, ext=ext, fov=1.0))
            if nav.mode == nv.MAP:
                break
        self.assertEqual(nav.mode, nv.MAP)
        self.assertEqual(out, (0.2, 0.1))

    def test_without_explorer_the_navigator_drives_itself(self):
        cfg = self._cfg(explorer=False)
        nav = self._nav_at_point(cfg)
        pose = Pose2D(1.0, 2.0, 0.0)
        for i in range(20):
            v, w = nav.step(nv.make_ctx(t=0.05 * (i + 1), dt=0.05, pose=pose, map_ok=True, ext=None, fov=1.0))
            self.assertIsInstance(v, float)
            self.assertIsInstance(w, float)

    def test_external_is_not_used_inside_the_tolerance(self):
        cfg = self._cfg()
        nav = self._nav_at_point(cfg)
        ext = ExternalDrive(cfg)
        pose = Pose2D(4.95, 2.0, 0.0)                # 5 cm from the point: inside the arrival tolerance
        ext.set_cmd(0.2, 0.1, 0.1)
        nav.step(nv.make_ctx(t=0.1, dt=0.05, pose=pose, map_ok=True, ext=ext, fov=1.0))
        self.assertIn(nav.mode, (nv.ALIGN, nv.ARRIVED, nv.DWELL))
        self.assertNotEqual(nav.mode, nv.MAP)

    def _fail_leg(self, cfg):
        """Drive a MAP leg until Nav2 aborts max_fails times; returns (nav, ext, pose, t)."""
        nav = self._nav_at_point(cfg)
        ext = ExternalDrive(cfg)
        pose = Pose2D(1.0, 2.0, 0.0)
        t = 0.0
        for _ in range(60):
            t += 0.05
            nav.step(nv.make_ctx(t=t, dt=0.05, pose=pose, map_ok=True, ext=ext, fov=1.0))
            if nav.mode == nv.MAP:
                break
        for _ in range(int(cfg["explorer"]["max_fails"])):
            ext.on_result(ext.goal["seq"], False, t, "aborted")
            t += cfg["explorer"]["retry_s"] + 0.05
            nav.step(nv.make_ctx(t=t, dt=0.05, pose=pose, map_ok=True, ext=ext, fov=1.0))
        return nav, ext, pose, t

    def test_native_fallback_takes_over_the_leg_instead_of_no_path(self):
        cfg = self._cfg()
        cfg["explorer"]["native_fallback"] = True
        nav, ext, pose, t = self._fail_leg(cfg)
        self.assertNotEqual(nav.mode, nv.NO_PATH)
        self.assertEqual(nav._native_leg, nav.leg)
        self.assertFalse(nav._delegate(nv.make_ctx(t=t + 0.05, dt=0.05, pose=pose, map_ok=True, ext=ext, fov=1.0), False, 3.0))
        nav.begin("w:g2", {"distance_m": 1.0}, point=(6.0, 2.0, None))   # a new leg: Nav2 again
        self.assertNotEqual(nav._native_leg, nav.leg)

    def test_failing_planner_sends_the_navigator_to_no_path(self):
        cfg = self._cfg()
        cfg["explorer"]["native_fallback"] = False
        nav = self._nav_at_point(cfg)
        ext = ExternalDrive(cfg)
        pose = Pose2D(1.0, 2.0, 0.0)
        t = 0.0
        for _ in range(60):                          # reach the MAP leg
            t += 0.05
            nav.step(nv.make_ctx(t=t, dt=0.05, pose=pose, map_ok=True, ext=ext, fov=1.0))
            if nav.mode == nv.MAP:
                break
        self.assertEqual(nav.mode, nv.MAP)
        for _ in range(3):                           # Nav2 aborts each goal
            seq = ext.goal["seq"]
            ext.on_result(seq, False, t, "aborted")
            t += cfg["explorer"]["retry_s"] + 0.05
            nav.step(nv.make_ctx(t=t, dt=0.05, pose=pose, map_ok=True, ext=ext, fov=1.0))
            if nav.mode == nv.NO_PATH:
                break
        self.assertEqual(nav.mode, nv.NO_PATH)


if __name__ == "__main__":
    unittest.main()
