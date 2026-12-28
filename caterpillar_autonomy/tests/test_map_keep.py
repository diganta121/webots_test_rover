"""Keep the map over pose corrections, and notice that the rover was moved by hand or is lost (autonomy/map_keep.py; owner 2026-12-28: 'map started again'
every few seconds, the map smeared when the bot was moved by hand). Test bot on the kinematic simulator. Nothing here is tried on the real rover.
python -m unittest tests.test_map_keep"""
import math
import os
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from tests import IsolatedTest
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.sim.kinsim import SimIO, box_distance

# an ordinary room: walls and two pieces of furniture, so that every place in it looks different
ROOM = dict(cx=2.0, cy=1.5, w=4.0, h=3.0)
BOXES = [dict(x=3.3, y=2.45, w=0.6, h=0.5, size=0.5), dict(x=1.6, y=2.75, w=0.3, h=0.5, size=0.5)]


def config(extra=None, room=ROOM, boxes=BOXES):
    ov = {"log": {"enabled": False}, "memory": {"autosave": False}, "dashboard": {"enabled": False}, "vision": {"fallback_passes": []},
          "runtime": {"deterministic": True}, "slam": {"loop_closure": False},      # as in the zone mission (core never closes loops there)
          "world": {"flip_v": True}, "sim": {"marker_noise_m": 0.0, "marker_noise_deg": 0.0, "vib_motor": 0.3}}
    for k, v in (extra or {}).items():
        ov[k] = {**ov.get(k, {}), **v}
    with mock.patch.dict(os.environ, {"CATERPILLAR_BOT": "testbot"}):
        c = load_config(profile="hardware", stage=5, overrides=ov)
    c["sim"].update(arena=dict(room), boxes=[dict(b) for b in boxes], obstacles=[], craters=[])
    return c


class Run:
    """A core in the room that knows where it stands; tags hidden (the map alone is under test) unless a test shows them."""

    def __init__(self, cfg, x=1.0, y=1.0, yaw=0.0, secs=6.0):
        self.cfg = cfg
        self.io = SimIO(cfg, start=dict(x=x, y=y, yaw=yaw))
        self.sim = self.io.sim
        self.sim.hidden = set(cfg["markers"])
        self.core = AutonomyCore(cfg)
        self.core.ekf.init_pose(x, y, yaw, 0.05, 0.03, 0.0)
        self.core.pose_found = True
        self.moving = 0
        self.wait(secs)
        self.grid = self.core.grid

    def wait(self, secs, v=0.0, w=0.0, each=None):
        self.core.override = (v, w, self.sim.t + secs + 1.0) if v or w else None
        for _ in range(int(secs / 0.05)):
            if each:
                each()
            self.io.advance(0.05)
            cmd = self.core.step(self.io.read_frame())
            self.io.apply(cmd)
            self.moving += abs(cmd.v) > 1e-6 or abs(cmd.w) > 1e-6

    def carry(self, x, y, yaw, secs=2.0, shake=0.6):
        """Somebody moves it there; nothing is commanded. shake 0 = the IMU feels nothing of it."""
        x0, y0, a0 = self.sim.x, self.sim.y, self.sim.yaw
        n, i = max(int(secs / 0.05), 1), [0]

        def move():
            i[0] += 1
            f = i[0] / n
            self.sim.x, self.sim.y = x0 + f * (x - x0), y0 + f * (y - y0)
            self.sim.yaw = a0 + f * math.remainder(yaw - a0, 2 * math.pi)
        self.sim.shake = shake
        self.wait(secs, each=move)
        self.sim.shake = 0.0

    def error(self):
        return math.hypot(self.core.ekf.x[0] - self.sim.x, self.core.ekf.x[1] - self.sim.y)

    def said(self, text):
        return any(text in str(e) for e in self.core.events)

    def occupied(self):
        g = self.core.grid
        iy, ix = np.nonzero(g.L > g.thresh)
        return np.stack([g.ox + (ix + 0.5) * g.res, g.oy + (iy + 0.5) * g.res], 1)

    def smear(self, tol=0.12):
        """Occupied cells that lie nowhere near a real wall or piece of furniture."""
        a, n = self.cfg["sim"]["arena"], 0
        for x, y in self.occupied():
            wall = min(abs(x - (a["cx"] - a["w"] / 2)), abs(x - (a["cx"] + a["w"] / 2)), abs(y - (a["cy"] - a["h"] / 2)), abs(y - (a["cy"] + a["h"] / 2)))
            box = min([box_distance(b, x, y) for b in self.sim.boxes] or [9.0])
            n += min(wall, box) > tol
        return n

    def near(self, x, y, r=0.25):
        p = self.occupied()
        return int((np.hypot(p[:, 0] - x, p[:, 1] - y) < r).sum()) if len(p) else 0


def tag_fix(run, x, y, yaw):
    """A tag fix moves the pose to (x, y, yaw), through the core's own path (as core._use_tags does after the filter took it)."""
    core, pre = run.core, run.core.ekf.x.copy()
    core.ekf.x[:3] = x, y, yaw
    core.ekf.last_tag_t = run.sim.t
    core._tag_used(SimpleNamespace(id=0, range_m=1.0, noise=1.0), run.sim.t, x, y, yaw, pre, True)


class CorrectionTests(IsolatedTest):
    def test_a_correction_moves_what_was_drawn_and_keeps_the_map(self):
        r = Run(config(), secs=0.05)
        c = r.core
        c.ekf.init_pose(r.sim.x + 0.25, r.sim.y + 0.1, 0.0, 0.05, 0.03, r.sim.t)            # believed 27 cm off: the map is drawn there
        with mock.patch.object(c.slam, "match_scan", return_value=None):
            r.wait(4.0)
        g, before, keyframe = c.grid, len(r.occupied()), c.slam.nodes[0]["pose"].copy()
        self.assertGreater(r.smear(0.08), 30)
        tag_fix(r, r.sim.x, r.sim.y, 0.0)
        self.assertIs(c.grid, g, "the map was wiped")
        self.assertGreater(len(r.occupied()), 0.7 * before)
        self.assertLess(r.smear(0.08), 8, "the walls did not move to their places")
        self.assertAlmostEqual(c.slam.nodes[0]["pose"][0], keyframe[0] - 0.25, delta=0.02)
        self.assertTrue(r.said("map moved with the correction"))

    def test_what_was_drawn_before_the_last_good_fix_stays(self):
        r = Run(config(), secs=4.0)
        c = r.core
        tag_fix(r, r.sim.x, r.sim.y, 0.0)                                                    # all good up to here
        old = r.occupied()
        r.sim.hidden = set(r.cfg["markers"])
        c.ekf.x[0] += 0.3
        g = c.grid
        tag_fix(r, r.sim.x, r.sim.y, 0.0)                                                    # corrected before anything was drawn with the wrong pose
        self.assertIs(c.grid, g)
        self.assertEqual(sorted(map(tuple, r.occupied().round(3))), sorted(map(tuple, old.round(3))))

    def test_a_changed_object_is_overwritten_when_the_position_is_sure(self):
        was, now = dict(x=2.5, y=1.0, w=0.2, h=0.2, size=0.4), dict(x=2.5, y=2.0, w=0.2, h=0.2, size=0.4)
        r = Run(config(boxes=BOXES + [was]))
        self.assertGreater(r.near(2.5, 1.0), 2)
        g = r.core.grid
        r.sim.boxes[-1] = dict(now)
        r.wait(4.0)
        self.assertEqual(r.near(2.5, 1.0, 0.15), 0, "the old object is still in the map")
        self.assertGreater(r.near(2.5, 2.0), 2, "the new one is not")
        self.assertIs(r.core.grid, g)
        self.assertFalse(r.said("position lost"))

    def test_an_uncertain_scan_counts_less(self):
        r = Run(config(), secs=0.05)
        c = r.core
        c.ekf.init_pose(1.0, 1.0, 0.0, 0.01, 0.01, 0.0)
        sure = c.keep.draw_args()
        c.ekf.init_pose(1.0, 1.0, 0.0, 0.18, 0.01, 0.0)                                      # pos std 0.25 m
        unsure = c.keep.draw_args()
        self.assertEqual((sure["trust"], sure["limit"], unsure["limit"]), (1.0, 3.0, None))
        self.assertTrue(0.3 < unsure["trust"] < 0.7, unsure["trust"])


class HealthyTests(IsolatedTest):
    """These must NOT look like a moved bot."""

    def unbothered(self, r):
        self.assertFalse(r.said("position lost"))
        self.assertFalse(r.said("map started again"))
        self.assertIs(r.core.grid, r.grid)

    def test_a_drive_with_turns(self):
        r = Run(config())
        r.wait(8.0, v=0.08)
        r.wait(4.0, w=0.8)
        r.wait(8.0, v=0.08)
        r.wait(4.0, w=-0.6)
        r.wait(6.0, v=0.08)
        r.wait(6.0)
        self.assertGreater(r.moving, 100)
        self.unbothered(r)
        self.assertLess(r.error(), 0.15)

    def test_a_person_walking_close_by(self):
        r = Run(config())
        walker = dict(x=0.4, y=0.55, r=0.2)

        def walk():
            walker["x"] += 0.4 * 0.05 * walker.setdefault("dir", 1)
            if not 0.3 <= walker["x"] <= 2.5:
                walker["dir"] *= -1
        r.sim.obstacles = [walker]
        r.wait(15.0, each=walk)
        r.wait(6.0, v=0.06, each=walk)
        self.unbothered(r)
        self.assertLess(r.error(), 0.15)


class MovedTests(IsolatedTest):
    def recovered(self, r):
        self.assertTrue(r.said("position lost"), "not noticed")
        self.assertTrue(r.said("position found again"), "not found")
        self.assertIsNone(r.core.keep.lost)
        self.assertLess(r.error(), 0.15)
        self.assertLess(abs(math.remainder(r.core.ekf.x[2] - r.sim.yaw, 2 * math.pi)), math.radians(8))
        self.assertIs(r.core.grid, r.grid, "the map was wiped")
        self.assertLess(r.smear(), 10, "the map is smeared")

    def test_carried_with_nothing_commanded(self):
        r = Run(config())
        r.carry(2.3, 1.7, math.radians(70), secs=3.0)
        r.wait(6.0)
        self.assertEqual(r.moving, 0)
        self.recovered(r)

    def test_slid_slowly_without_the_imu_feeling_it(self):
        """The creeping smear: the map must not follow the motion."""
        r = Run(config())
        r.carry(2.3, 1.7, math.radians(70), secs=3.0, shake=0.0)
        r.wait(8.0)
        self.assertEqual(r.moving, 0)
        self.assertIs(r.core.grid, r.grid)
        self.assertLess(r.smear(), 25, "the map followed the motion")
        self.assertLess(r.error(), 0.15)

    def test_set_somewhere_else_without_the_imu_feeling_it(self):
        r = Run(config())
        r.carry(2.4, 1.6, math.radians(20), secs=0.05, shake=0.0)
        r.wait(8.0)
        self.recovered(r)

    def test_nothing_moves_it_while_it_is_lost(self):
        r = Run(config({"map_keep": {"found_score": 2.0}}))                                    # the search never succeeds
        r.core.moved_by_hand()
        r.wait(5.0, v=0.08)
        self.assertEqual(r.moving, 0)
        self.assertIn("position lost", r.core.status.get("reason", "") + str(r.io.last_cmd.reason))

    def test_two_tags_give_the_position_and_the_map_stays(self):
        c = config({"map_keep": {"found_score": 2.0}}, room=dict(cx=2.0, cy=1.5, w=4.4, h=3.6), boxes=[])
        r = Run(c, x=1.0, y=0.9, yaw=math.pi)
        r.core.moved_by_hand()
        r.sim.hidden = set()
        r.wait(8.0)
        self.assertTrue(r.said("position found again from two tags"), [str(e) for e in r.core.events][-6:])
        self.assertIs(r.core.grid, r.grid)
        self.assertLess(r.error(), 0.15)


class AmbiguousTests(IsolatedTest):
    """A long narrow corridor looks the same everywhere along it: no position may be claimed, and after timeout_s the map goes and the tags are looked for."""

    def test_no_false_position_then_the_map_is_wiped_and_the_tags_are_looked_for(self):
        r = Run(config({"map_keep": {"timeout_s": 6.0}}, room=dict(cx=6.0, cy=1.0, w=14.0, h=1.4), boxes=[]), x=4.0, y=1.0)
        r.wait(8.0, v=0.08)
        r.wait(2.0)
        r.grid = r.core.grid
        r.carry(6.0, 1.0, 0.0, secs=1.0)
        r.core.moved_by_hand()
        r.wait(4.0)
        self.assertIs(r.core.grid, r.grid, "wiped too early")
        self.assertIsNotNone(r.core.keep.lost)
        r.wait(6.0)
        self.assertFalse(r.said("position found again"), "a place was claimed in a corridor")
        self.assertTrue(r.said("was not found on it"))
        self.assertIsNot(r.core.grid, r.grid)
        self.assertIsNone(r.core.keep.lost)
        self.assertIsNotNone(r.core.start_fix, "nobody looks for the tags")
        self.assertFalse(r.core.pose_found)

    def test_without_tags_the_new_map_is_drawn_from_where_it_believes_to_be(self):
        r = Run(config({"map_keep": {"timeout_s": 3.0, "found_score": 2.0}, "mission": {"zones": {"enabled": False}}}))
        r.core.moved_by_hand()
        r.wait(6.0)
        self.assertIsNot(r.core.grid, r.grid)
        self.assertGreater(len(r.occupied()), 50, "the new map stays empty")

    def test_a_square_room_without_a_heading(self):
        from autonomy.slam import global_match
        r = Run(config(room=dict(cx=1.5, cy=1.5, w=3.0, h=3.0), boxes=[]), x=1.0, y=1.0)
        pts = r.core.keep._points(r.core.last_scan.xy)
        g = r.core.grid
        m = global_match(g.L, g.res, (g.ox, g.oy), pts)
        self.assertLess(m["score"] - m["second"], 0.06, m)

    def test_no_match_against_walls_under_the_no_walls_rule(self):
        r = Run(config({"competition": {"no_walls": True}, "map_keep": {"timeout_s": 3.0}}))
        with mock.patch("autonomy.map_keep.global_match") as search:
            r.core.moved_by_hand()
            r.wait(5.0)
        search.assert_not_called()
        self.assertTrue(r.said("was not found on it"))


class WipeTests(IsolatedTest):
    def test_a_map_that_contradicts_a_sure_position_is_wiped(self):
        r = Run(config(), secs=6.0)
        c = r.core
        r.sim.boxes = [dict(x=1.7, y=1.0, w=0.3, h=1.6, size=0.5), dict(x=0.4, y=1.2, w=0.3, h=1.4, size=0.5), dict(x=1.0, y=1.8, w=1.0, h=0.2, size=0.5)]

        def seen():
            c.ekf.last_tag_t = r.sim.t                                                        # the tags keep confirming the pose
        r.wait(12.0, each=seen)
        self.assertFalse(r.said("position lost"))
        self.assertTrue(r.said("keeps contradicting"))
        self.assertIsNot(c.grid, r.grid)
        self.assertLess(r.smear(), 10)


if __name__ == "__main__":
    unittest.main()
