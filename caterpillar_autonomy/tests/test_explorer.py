"""Explorer mode (nav:=explorer, autonomy/explorer.py): hand-over between the navigator and the outside planner.
python -m unittest tests.test_explorer -v"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy import navigator as nv
from autonomy.config import load_config
from autonomy.explorer import (FOLLOW, NAVIGATE, ActionChooser, ActionSlot, ExternalDrive, LETHAL_COST, path_gap, path_yaws,
                               terrain_cost_grid, terrain_cost_table)
from autonomy.mathutil import Pose2D
from tests.harness import test_overrides

EXPLORER = {"cmd_ttl_s": 0.4, "goal_resend_m": 0.3, "retry_s": 2.0, "max_fails": 3, "silent_s": 6.0, "blocked_s": 8.0}


COSTS = {"easy": 0, "unknown": 15, "medium": 30, "hard": 60, "suspect": 60, "remembered": 60, "impassable": 100, "steep": 90, "hz": 2.0}


def _cfg():
    return {"explorer": dict(EXPLORER)}


def _route_cfg(**explorer):
    """The keys ActionChooser reads (the numbers of config/robot.yaml)."""
    ex = dict(EXPLORER, route_resend_m=0.10, route_goal_tol_m=0.15, terrain_costs=dict(COSTS))
    ex.update(explorer)
    return {"explorer": ex, "terrain": {"route": {"max_age_s": 4.0}}}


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
        e.accepted(e.seq)                            # a velocity counts once Nav2 has accepted the goal
        e.set_cmd(0.2, 0.1, 0.0)
        (v, w), why = e.drive(0.1, ("w:g", 1), self.S, None, Pose2D(1.0, 2.0, 0.0))
        self.assertEqual((v, w), (0.2, 0.1))
        self.assertIsNone(why)
        (v, w), why = e.drive(0.5, ("w:g", 1), self.S, None, Pose2D(1.0, 2.0, 0.0))
        self.assertEqual((v, w), (0.0, 0.0))

    def test_zero_command_clears_the_velocity(self):
        e = self._ext()
        e.drive(0.0, ("w:g", 1), self.S, None, Pose2D(1.0, 2.0, 0.0))
        e.accepted(e.seq)                            # a velocity counts once Nav2 has accepted the goal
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
            ext.accepted(ext.seq)
            ext.set_cmd(0.2, 0.1, t)
            out = nav.step(nv.make_ctx(t=t, dt=0.05, pose=pose, map_ok=True, ext=ext, fov=1.0))
            if nav.mode == nv.MAP and out != (0.0, 0.0):       # the first tick only sends the goal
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


class TerrainCostTests(unittest.TestCase):
    """explorer.terrain_costs: the floor map as Nav2 occupancy values (0..100, never -1, only impassable ground seen in this run is 100)."""

    def _grid(self, cls, seen=None, suspect=None, **costs):
        cfg = _route_cfg()
        cfg["explorer"]["terrain_costs"].update(costs)
        cls = np.array([cls], np.uint8)
        seen = np.ones(cls.shape, bool) if seen is None else np.array([seen], bool)
        return terrain_cost_grid(cls, seen, None if suspect is None else np.array([suspect], bool), terrain_cost_table(cfg))[0]

    def test_value_of_every_class(self):
        # classes: 0 unknown, 1 easy, 2 medium, 3 hard, 4 obstacle, 5 crater, 6 too steep (all seen in this run)
        self.assertEqual(self._grid([0, 1, 2, 3, 4, 5, 6]).tolist(), [15, 0, 30, 60, 100, 100, 90])        # too steep: dear, no solid

    def test_remembered_impassable_ground_is_a_cost_not_a_wall(self):
        self.assertEqual(self._grid([4, 5, 6, 4], seen=[False, False, False, True]).tolist(), [60, 60, 60, 100])

    def test_suspect_unknown_ground_costs_more_than_plain_unknown(self):
        self.assertEqual(self._grid([0, 0, 1], suspect=[True, False, True]).tolist(), [60, 15, 0])

    def test_unknown_is_never_lethal_and_never_minus_one(self):
        out = self._grid(list(range(7)), unknown=500, medium=100, hard=250, suspect=999, remembered=100)
        self.assertEqual(out.dtype, np.int8)
        self.assertGreaterEqual(int(out.min()), 0)
        self.assertEqual(out[0], LETHAL_COST - 1)                # unknown, however it is configured: at most 99
        self.assertEqual(out[2], LETHAL_COST - 1)
        self.assertEqual(out[3], LETHAL_COST - 1)
        self.assertEqual([int(v) for v in out[4:]], [100, 100, 90])
        self.assertEqual(int(self._grid([0], unknown=-5)[0]), 0)                       # a negative value is not a -1 either

    def test_only_impassable_seen_ground_reaches_the_lethal_value(self):
        cls = np.random.RandomState(1).randint(0, 7, (20, 30)).astype(np.uint8)
        seen = np.random.RandomState(2).rand(20, 30) > 0.5
        out = terrain_cost_grid(cls, seen, np.ones(cls.shape, bool), terrain_cost_table(_route_cfg()))
        self.assertEqual(out.shape, cls.shape)
        lethal = out == LETHAL_COST
        self.assertTrue(np.array_equal(lethal, np.isin(cls, (4, 5)) & seen))

    def test_a_missing_seen_map_means_nothing_is_lethal(self):
        out = terrain_cost_grid(np.array([[4, 5, 6]], np.uint8), None, None, terrain_cost_table(_route_cfg()))
        self.assertEqual(out.tolist(), [[60, 60, 60]])


class NavWatchTests(unittest.TestCase):
    """Nav2's lifecycle manager gives up for good when one node is late (Webots 2026-12-25): somebody has to ask again, and the rover stands until then."""

    def watch(self):
        from autonomy.explorer import NavWatch
        return NavWatch({"explorer": {"nav2_start_s": 45.0, "nav2_restart_s": 40.0}})

    def test_a_failed_start_is_tried_again_and_again(self):
        w = self.watch()
        acts = [(t, w.update(float(t), False)) for t in range(0, 140, 2)]
        self.assertEqual([t for t, a in acts if a], [46, 86, 126])
        self.assertFalse(w.active)

    def test_an_active_nav2_is_left_alone_and_one_missing_answer_is_no_failure(self):
        w = self.watch()
        self.assertIsNone(w.update(0.0, None))
        self.assertIsNone(w.update(10.0, True))
        self.assertTrue(w.active)
        for t in range(11, 200):
            self.assertIsNone(w.update(float(t), True if t % 4 == 0 else None))
            self.assertTrue(w.active)

    def test_no_answer_at_all_is_a_dead_nav2(self):
        w = self.watch()
        w.update(0.0, True)
        acts = [(t, w.active, w.update(float(t), None)) for t in range(1, 40)]
        self.assertEqual([t for t, a, _ in acts if not a][0], 7)            # noticed in the tick at 6 s
        self.assertEqual([t for t, _, a in acts if a], [26])               # it had 20 s to come back by itself
        w.update(41.0, True)
        self.assertTrue(w.active)

    def test_going_down_later_is_noticed(self):
        w = self.watch()
        w.update(0.0, True)
        w.update(100.0, False)
        self.assertFalse(w.active)
        self.assertIsNone(w.update(119.0, False))                          # the manager brings it up by itself, usually
        self.assertEqual(w.update(121.0, False), "restart")

    def test_the_rover_stands_and_counts_nothing_until_nav2_is_active(self):
        from autonomy.explorer import ExternalDrive
        from autonomy.config import load_config
        from autonomy.mathutil import Pose2D
        e = ExternalDrive(load_config(profile="webots"))
        e.ready = False
        for i in range(200):
            v, why = e.drive(0.1 * i, ("w:g", 1), (3.0, 0.0), None, Pose2D(0.0, 0.0, 0.0), dt=0.1)
            self.assertEqual((v, why), ((0.0, 0.0), None))
        self.assertIsNone(e.pending())
        self.assertEqual(e.fails, 0)
        e.ready = True
        e.drive(20.0, ("w:g", 1), (3.0, 0.0), None, Pose2D(0.0, 0.0, 0.0), dt=0.1)
        self.assertIsNotNone(e.pending())


class MapWatchTests(unittest.TestCase):
    """RTAB-Map is killed or hangs while Nav2 plans in its frame: TF keeps the old map -> odom, and a restart begins at identity."""

    def go(self, w, t0, secs, stamp=True, gap=0.0, yaw=0.0):
        """Runs secs at 5 Hz; returns [(t, ok)]."""
        out = []
        for i in range(int(secs * 5)):
            t = t0 + 0.2 * i
            out.append((t, w.update(t, t if stamp else "old", (1.0 + gap, 2.0, yaw), (1.0, 2.0, 0.0))))
        return out

    def test_off_after_a_second_and_back_only_when_fresh_and_agreeing_for_three(self):
        from autonomy.explorer import MapWatch
        w = MapWatch({"explorer": {}})
        self.assertTrue(w.update(0.0, None, None, None))                       # not up yet: nothing to judge
        self.assertTrue(all(ok for _, ok in self.go(w, 1.0, 5.0, gap=2.0)))    # drift alone is no failure as long as it lives
        dead = [t for t, ok in self.go(w, 6.0, 4.0, stamp=False) if not ok]
        self.assertLess(dead[0] - 6.0, 1.7)
        self.assertFalse(any(ok for _, ok in self.go(w, 10.0, 10.0, gap=0.5)))              # started again at identity, 0.5 m off
        self.assertFalse(any(ok for _, ok in self.go(w, 20.0, 10.0, yaw=0.3)))
        self.assertFalse(any(ok for _, ok in self.go(w, 30.0, 2.0)))
        self.assertFalse(any(ok for _, ok in self.go(w, 32.0, 0.4, gap=0.5)))               # a break starts the time again
        back = [t for t, ok in self.go(w, 33.0, 5.0) if ok]
        self.assertAlmostEqual(back[0] - 33.0, 3.0, delta=0.3)


class PathGapTests(unittest.TestCase):
    LINE = [(0.12 * i, 0.0) for i in range(51)]               # 6 m along x

    def test_same_path_has_no_gap(self):
        self.assertAlmostEqual(path_gap(self.LINE, list(self.LINE)), 0.0)

    def test_parallel_shift_is_the_gap(self):
        shifted = [(x, y + 0.2) for x, y in self.LINE]
        self.assertAlmostEqual(path_gap(self.LINE, shifted), 0.2, places=6)

    def test_only_the_part_ahead_counts(self):
        bent = [(x, 0.5 if x < 1.0 else 0.0) for x, _ in self.LINE]        # differs only in the first metre
        self.assertGreater(path_gap(self.LINE, bent), 0.4)
        self.assertAlmostEqual(path_gap(self.LINE, bent, ahead_of=(3.0, 0.0)), 0.0, places=6)

    def test_a_shorter_path_counts_by_its_missing_end(self):
        self.assertAlmostEqual(path_gap(self.LINE, self.LINE[:-10]), 1.2, places=6)

    def test_empty_path_is_infinitely_far(self):
        self.assertEqual(path_gap(self.LINE, []), float("inf"))

    def test_yaws_follow_the_path(self):
        yaws = path_yaws([(0, 0), (1, 0), (1, 1), (1, 1)])
        self.assertEqual([round(y, 3) for y in yaws], [0.0, round(np.pi / 2, 3), round(np.pi / 2, 3), round(np.pi / 2, 3)])
        self.assertEqual(path_yaws([(0, 0)]), [0.0])


def _goal(seq=1, world=(5.0, 2.0)):
    return dict(seq=seq, x=4.0, y=0.0, yaw=None, key=("w:g", 1), world=world, t=0.0)


def _route(t=10.0, goal=(5.0, 2.0), dy=0.0, ok=True):
    path = [(1.0 + 0.12 * i, 2.0 + dy) for i in range(34)]
    return dict(t=t, goal=goal, ok=ok, path=path if ok else [], mode="optimal")


class ActionChooserTests(unittest.TestCase):
    POSE = (1.0, 2.0)

    def _ch(self):
        return ActionChooser(_route_cfg(), use_route=True)

    def test_no_route_is_navigate_to_pose(self):
        w = self._ch().decide(10.0, _goal(), None, self.POSE)
        self.assertEqual((w["kind"], w["seq"], w["path"]), (NAVIGATE, 1, None))

    def test_fresh_route_for_this_goal_is_follow_path(self):
        w = self._ch().decide(10.5, _goal(), _route(), self.POSE)
        self.assertEqual(w["kind"], FOLLOW)
        self.assertEqual(len(w["path"]), 34)

    def test_old_not_ok_or_foreign_routes_are_ignored(self):
        ch = self._ch()
        self.assertEqual(self._ch().decide(13.9, _goal(1), _route(t=10.0), self.POSE)["kind"], FOLLOW)            # 3.9 s: still fresh
        self.assertEqual(ch.decide(14.5, _goal(1), _route(t=10.0), self.POSE)["kind"], NAVIGATE)          # 4.5 s > max_age_s 4
        self.assertEqual(self._ch().decide(10.0, _goal(), _route(ok=False), self.POSE)["kind"], NAVIGATE)
        self.assertEqual(self._ch().decide(10.0, _goal(), _route(goal=(5.2, 2.0)), self.POSE)["kind"], NAVIGATE)   # 0.2 m > 0.15
        self.assertEqual(self._ch().decide(10.0, _goal(), _route(goal=(5.1, 2.0)), self.POSE)["kind"], FOLLOW)      # 0.1 m: the same goal
        self.assertEqual(self._ch().decide(10.0, _goal(world=None), _route(), self.POSE)["kind"], NAVIGATE)
        self.assertEqual(self._ch().decide(10.0, _goal(), dict(_route(), path=[(1.0, 2.0)]), self.POSE)["kind"], NAVIGATE)
        self.assertEqual(self._ch().decide(10.0, _goal(), "garbage", self.POSE)["kind"], NAVIGATE)

    def test_without_odom_fused_the_route_is_never_used(self):
        ch = ActionChooser(_route_cfg(), use_route=False)
        self.assertEqual(ch.decide(10.0, _goal(), _route(), self.POSE)["kind"], NAVIGATE)

    def test_same_goal_is_sent_once(self):
        ch = self._ch()
        self.assertIsNotNone(ch.decide(10.0, _goal(), _route(), self.POSE))
        self.assertIsNone(ch.decide(10.1, _goal(), _route(t=10.1), self.POSE))
        self.assertIsNone(ch.decide(10.2, _goal(), _route(t=10.2), self.POSE))

    def test_resend_only_when_the_route_moved_more_than_route_resend_m(self):
        ch = self._ch()
        ch.decide(10.0, _goal(), _route(), self.POSE)
        self.assertIsNone(ch.decide(11.0, _goal(), _route(t=11.0, dy=0.08), self.POSE))                    # 8 cm < 10 cm
        w = ch.decide(12.0, _goal(), _route(t=12.0, dy=0.12), self.POSE)                                   # 12 cm > 10 cm
        self.assertEqual(w["kind"], FOLLOW)
        self.assertEqual(w["seq"], 1)
        self.assertGreater(w["send_id"], 1)

    def test_changes_behind_the_rover_do_not_resend(self):
        ch = self._ch()
        ch.decide(10.0, _goal(), _route(), (1.0 + 0.12 * 20, 2.0))
        later = _route(t=11.0)
        later["path"] = [(x, y + 0.5 if x < 2.0 else y) for x, y in later["path"]]                        # first metre moved
        self.assertIsNone(ch.decide(11.0, _goal(), later, (1.0 + 0.12 * 20, 2.0)))

    def test_new_goal_seq_is_always_sent(self):
        ch = self._ch()
        ch.decide(10.0, _goal(1), _route(), self.POSE)
        w = ch.decide(10.1, _goal(2), _route(t=10.1), self.POSE)
        self.assertEqual((w["kind"], w["seq"]), (FOLLOW, 2))

    def test_route_appearing_switches_from_navigate_to_follow_and_back(self):
        ch = self._ch()
        self.assertEqual(ch.decide(10.0, _goal(), None, self.POSE)["kind"], NAVIGATE)
        self.assertIsNone(ch.decide(10.5, _goal(), None, self.POSE))
        self.assertEqual(ch.decide(11.0, _goal(), _route(t=11.0), self.POSE)["kind"], FOLLOW)
        self.assertEqual(ch.decide(16.0, _goal(), _route(t=11.0), self.POSE)["kind"], NAVIGATE)            # went stale

    def test_an_ended_action_is_not_sent_again_for_the_same_goal(self):
        ch = self._ch()
        w = ch.decide(10.0, _goal(), _route(), self.POSE)
        self.assertEqual(ch.report(w["send_id"]), 1)
        self.assertIsNone(ch.decide(10.5, _goal(), _route(t=10.5, dy=0.5), self.POSE))
        self.assertIsNotNone(ch.decide(11.0, _goal(2), _route(t=11.0), self.POSE))                        # ExternalDrive's retry = a new seq

    def test_old_results_are_ignored(self):
        ch = self._ch()
        first = ch.decide(10.0, _goal(), None, self.POSE)
        second = ch.decide(11.0, _goal(), _route(t=11.0), self.POSE)
        self.assertIsNone(ch.report(first["send_id"]))             # the navigate action was replaced: its answer means nothing now
        self.assertEqual(ch.report(second["send_id"]), 1)
        ch.reset()
        self.assertIsNone(ch.report(second["send_id"]))

    def test_no_goal_is_nothing_to_do(self):
        self.assertIsNone(self._ch().decide(10.0, None, _route(), self.POSE))


class ActionSlotTests(unittest.TestCase):
    def _want(self, send_id, kind=NAVIGATE, seq=1):
        return dict(send_id=send_id, kind=kind, seq=seq)

    def test_nothing_in_flight_sends(self):
        self.assertEqual(ActionSlot(3.0).step(0.0), "send")

    def test_a_new_action_cancels_the_old_one_and_waits_for_its_answer(self):
        slot = ActionSlot(3.0)
        slot.started(self._want(1))
        self.assertEqual(slot.step(1.0), "cancel")                  # once
        self.assertEqual(slot.step(1.1), "wait")
        self.assertEqual(slot.step(2.0), "wait")                    # never "send" while the old one has not answered
        self.assertEqual(slot.finished(1), (True, True))             # the cancelled action ended: ours
        self.assertEqual(slot.step(2.1), "send")
        slot.started(self._want(2, FOLLOW))
        self.assertEqual(slot.cur["kind"], FOLLOW)

    def test_a_dead_server_does_not_block_for_ever(self):
        slot = ActionSlot(3.0)
        slot.started(self._want(1))
        self.assertEqual(slot.step(10.0), "cancel")
        self.assertEqual(slot.step(12.9), "wait")
        self.assertEqual(slot.step(13.1), "send")
        self.assertFalse(slot.busy())

    def test_the_result_of_another_send_is_not_ours(self):
        slot = ActionSlot(3.0)
        slot.started(self._want(5))
        self.assertEqual(slot.finished(4), (False, False))
        self.assertTrue(slot.busy())
        self.assertEqual(slot.finished(5), (True, False))           # it ended by itself
        self.assertFalse(slot.busy())

    def test_navigator_stop_cancels_once(self):
        slot = ActionSlot(3.0)
        self.assertFalse(slot.cancel_now(0.0))
        slot.started(self._want(1))
        self.assertTrue(slot.cancel_now(1.0))
        self.assertFalse(slot.cancel_now(1.1))

    def test_two_actions_never_drive_together_over_a_whole_route_change(self):
        """Chooser + slot as brain_node runs them: navigate in flight, a route shows up, then it moves."""
        ch, slot = ActionChooser(_route_cfg(), True), ActionSlot(3.0)
        in_flight, t, want = [], 10.0, None
        log = []

        def tick(t, route):
            nonlocal want
            w = ch.decide(t, _goal(), route, (1.0, 2.0))
            want = w or want
            if want is None:
                return
            step = slot.step(t)
            log.append(step)
            if step == "send":
                slot.started(want)
                in_flight.append(want["send_id"])
                want = None
            assert len(in_flight) <= 1, "two actions drive together"

        tick(t, None)                                                # navigate sent
        tick(t + 1, _route(t=t + 1))                                 # route appears: cancel the navigate action first
        self.assertEqual(log[-1], "cancel")
        tick(t + 1.2, _route(t=t + 1.2))
        self.assertEqual(log[-1], "wait")
        self.assertEqual(slot.finished(in_flight.pop()), (True, True))       # the cancel answer arrives
        tick(t + 1.4, _route(t=t + 1.4))
        self.assertEqual(log[-1], "send")
        self.assertEqual(slot.cur["kind"], FOLLOW)


class ExplorerConfigTests(unittest.TestCase):
    """The explorer keys of robot.yaml that the route / cost code reads exist (a missing key is a KeyError at start-up, not a default)."""

    def test_robot_yaml_has_the_keys(self):
        cfg = load_config(profile="webots", stage=4, overrides=test_overrides())
        ex = cfg["explorer"]
        self.assertIn(ex["controller"], ("pursuit", "dwb"))
        self.assertEqual(ex["pursuit_inflation_m"], 0.55)
        self.assertEqual(ex["route_resend_m"], 0.10)
        self.assertEqual(terrain_cost_table(cfg), dict(easy=0, unknown=15, medium=30, hard=60, suspect=60, remembered=60, impassable=100, steep=90))
        ActionChooser(cfg, True)                                     # reads terrain.route.max_age_s, explorer.route_goal_tol_m


if __name__ == "__main__":
    unittest.main()
