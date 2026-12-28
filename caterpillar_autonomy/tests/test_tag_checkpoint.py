"""Looking at the start tags on purpose (autonomy/tag_look.py): the stop before every dump, the soft look by distance and turns, and a position uncertainty
that is honest about turning and about a map drawn with an unsure position. Simulator only, UNVERIFIED on the rover.
python -m unittest tests.test_tag_checkpoint"""
import math
import types
import unittest

import numpy as np

from tests import IsolatedTest
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.pose_error import DrawnWith, PoseError
from autonomy.sim.kinsim import SimIO
from autonomy.tag_look import TagLook
from tests.test_tag_pairs import FOUR, TRUTH, Rig, config, seen
from tests.test_testbot_course import run

DIG, DUMP = (2.75, 0.55, -1.5), (0.6, 2.05)          # test bot course, internal frame with flip_v
QUIET = {"runtime": {"deterministic": True}, "vision": {"nthreads": 1, "budget_ms": 0}, "sim": {"obstacles": [], "craters": [], "vib_motor": 0.3}}


def look_of(markers=None, extra=None):
    c = config({**QUIET, **(extra or {})})
    if markers is not None:
        c["markers"] = markers
    return TagLook(c)


def four(c):
    """The arena's three measured tags and tag 3 at the placeholder's place, as if it had been measured."""
    m = dict(c["markers"])
    m[3] = dict(m[2], x=m[2]["x"] + 0.7)
    return m


class ViewpointTests(IsolatedTest):
    def test_the_stop_shows_three_of_four_tags(self):
        L = look_of()
        L.cfg["markers"] = four(L.cfg)
        x, y, yaw, ids = L.spot(DIG, DUMP)
        self.assertGreaterEqual(len(ids), 3)
        self.assertEqual(sorted(ids), sorted(L.visible((x, y, yaw))))
        self.assertLessEqual(math.dist(DIG[:2], (x, y)) + math.dist((x, y), DUMP) - math.dist(DIG[:2], DUMP), L.c["detour_max_m"] + 1e-6)

    def test_tag_3_missing_and_the_two_tag_arena(self):
        L = look_of()
        self.assertEqual(sorted(L.cfg["markers"]), [0, 1, 2])                       # the placeholder is not used
        self.assertEqual(sorted(L.spot(DIG, DUMP)[3]), [0, 1, 2])
        L.cfg["markers"] = {i: L.cfg["markers"][i] for i in (0, 1)}
        self.assertEqual(sorted(L.spot(DIG, DUMP)[3]), [0, 1])
        L.cfg["markers"] = {0: L.cfg["markers"][0]}
        self.assertEqual((L.need, L.spot(DIG, DUMP)[3]), (1, [0]))

    def test_no_stop_where_nothing_can_be_seen_or_stood_on(self):
        L = look_of()
        self.assertIsNone(L.spot(DIG, DUMP, blocked=lambda x, y: True))
        L.cfg["markers"] = {i: dict(m, normal_yaw=m["normal_yaw"] + math.pi) for i, m in L.cfg["markers"].items()}      # they face away
        self.assertIsNone(L.spot(DIG, DUMP))
        self.assertIsNone(L.aim(1.5, 1.0))

    def test_the_picture_edge_the_range_and_the_height_count(self):
        L = look_of(dict(FOUR))
        y = FOUR[0]["y"]
        self.assertIn(0, L.visible((2.0, y, math.pi)))
        self.assertNotIn(0, L.visible((2.0, y, math.pi - math.radians(46))))          # past the edge of the 92 deg picture
        self.assertNotIn(0, L.visible((2.0, y, 0.0)))
        self.assertNotIn(0, L.visible((0.4, y, math.pi)))                            # too near
        L.cfg["camera"]["pitch_deg"] = 60.0                                          # looks at the floor
        self.assertNotIn(0, L.visible((2.0, y, math.pi)))


class DueTests(IsolatedTest):
    def core(self, L, fixes):
        return types.SimpleNamespace(tag_fixes=fixes, start_fix=None, pose_found=True)

    def test_distance_and_turns_make_a_look_due(self):
        L = look_of()
        for _ in range(100):
            L.count(None, 0.05, 0.0)
        self.assertEqual(L.due(), "")
        for _ in range(21):
            L.count(None, -0.05, 0.0)                                                # reversing counts too
        self.assertIn("driven", L.due())
        L.reset()
        for k in range(28):
            L.count(None, 0.0, math.radians(10.0) * (-1) ** (k // 9))                # left, right, left: it adds up
        self.assertIn("turns", L.due())
        L.wait = 1.0                                                                 # after a look that found nothing: later
        self.assertEqual(L.due(), "")

    def test_only_pictures_with_two_tags_reset_it(self):
        L = look_of()
        L.way = 9.0
        fixes = [(1.0 + 0.1 * k, 0, 0, 0, 2.0, 0) for k in range(10)]                # tag 0 alone
        L.count(self.core(L, fixes), 0.0, 0.0)
        self.assertGreater(L.way, 8.0)
        fixes += [(3.0 + 0.1 * k, 0, 0, 0, 2.0, i) for k in range(4) for i in (0, 1)]
        L.count(self.core(L, fixes), 0.0, 0.0)
        self.assertEqual(L.way, 0.0)

    def test_off_and_on_where_it_should_be(self):
        self.assertTrue(look_of().on)
        self.assertTrue(load_config(profile="hardware")["mission"]["zones"]["tag_look"]["enabled"])
        self.assertFalse(look_of(extra={"mission": {"zones": {"tag_look": {"enabled": False}}}}).on)
        self.assertFalse(look_of({}).on)                                             # no tags at all


class HonestTests(IsolatedTest):
    def test_turning_makes_the_position_less_sure_until_a_tag_fix(self):
        pe = PoseError()
        for _ in range(270):
            pe.turned(math.radians(1.0), 0.02)
        self.assertAlmostEqual(math.sqrt(pe.S[0, 0]), 0.02 * math.radians(270), places=6)
        pe.tag_fix(0.0, 0.0, 0.03, 1.0)
        self.assertEqual((float(pe.S[0, 0]), pe.spin), (0.0, 0.0))

    def test_the_map_remembers_the_best_position_it_was_drawn_with(self):
        d, g, xy = DrawnWith(), object(), np.array([[1.1, 0.1], [1.1, 0.2]])
        d.drawn(g, (0, 0, 0), xy, 0.04)
        d.drawn(g, (0, 0, 0), xy, 0.09)
        self.assertAlmostEqual(d.var(g, (0, 0, 0), xy, 1.0), 0.04)
        self.assertAlmostEqual(d.var(g, (0, 0, math.pi), xy, 1.0), 1.0)                # another part: never drawn
        self.assertAlmostEqual(d.var(object(), (0, 0, 0), xy, 1.0), 1.0)              # another map

    def test_scan_after_scan_does_not_make_it_surer_than_the_map(self):
        c = config(QUIET)
        io = SimIO(c, start=dict(x=1.5, y=1.0, yaw=0.5))
        core = AutonomyCore(c)
        core.ekf.init_pose(1.5, 1.0, 0.5, 0.2, 0.03, 0.0)
        for _ in range(100):
            io.advance(0.05)
            f = io.read_frame()
            f.image = None                                                            # no tags: only the scans
            core.step(f)
        self.assertGreater(core.slam.stats["accepted"], 10)
        self.assertGreater(math.sqrt(core.ekf.P[0, 0]), 0.15)

    def test_one_far_tag_may_correct_an_unsure_position_but_not_a_sure_one(self):
        off = (TRUTH[0] + 0.7, TRUTH[1], TRUTH[2])
        for sigma, noise_deg, moved in ((0.5, 0, True), (0.05, 0, False), (0.5, 38, False)):      # 38 deg aside: near the edge of the picture
            truth = (TRUTH[0], TRUTH[1], TRUTH[2] - math.radians(noise_deg))
            rig = Rig(True, believed=(off[0], off[1], truth[2]), sigma=(sigma, 0.03), truth=truth)
            last = rig.core.ekf.x[:2].copy()
            for _ in range(80):
                rig.picture(seen(rig.core, truth, (0,), rig.t))
                self.assertLessEqual(float(np.hypot(*(rig.core.ekf.x[:2] - last))), 0.101)
                last = rig.core.ekf.x[:2].copy()
            (self.assertLess if moved else self.assertGreater)(rig.off(), 0.3 if moved else 0.55, (sigma, noise_deg))

    def test_the_lidar_does_not_take_the_wall_beside_a_tag_for_the_tag(self):
        self.assertFalse(config()["slam"]["landmarks"])


class MissionTests(IsolatedTest):
    """The course in the kinematic simulator."""

    def go(self, extra=None, blind_after_dig=False, secs=300, edit=None):
        ov = {**QUIET, "mission": {"cycles_total": 1}}
        for k, v in (extra or {}).items():
            ov[k] = {**ov.get(k, {}), **v}
        c = config(ov)
        if edit is not None:
            edit(c)
        io, core = SimIO(c, seed=1), AutonomyCore(c)
        core.start(0.0)
        self.states, self.dump_err, dug, m = [], None, False, core.mission
        for _ in range(int(secs / 0.05)):
            io.advance(0.05)
            f = io.read_frame()
            dug = dug or m.state == "EXC_ARM_DOWN"
            if blind_after_dig and dug:
                f.image = None
            io.apply(core.step(f))
            if not self.states or self.states[-1][1:] != (m.state, m.nav.target):
                self.states.append((io.sim.t, m.state, m.nav.target))
            if m.state == "DUMP" and self.dump_err is None:
                self.dump_err = math.hypot(core.ekf.x[0] - io.sim.x, core.ekf.x[1] - io.sim.y)
            if not m.running and io.sim.t > 5:
                break
        return core, io

    def test_it_stops_at_the_tags_before_the_dump_and_knows_where_it_is(self):
        core, _ = self.go()
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        names = [s[2] for s in self.states]
        self.assertLess(names.index("w:z_dig_0"), names.index("w:z_tags"))
        self.assertLess(names.index("w:z_tags"), names.index("w:z_dump"))
        stop = [q for q in core.mission.zone.look.log if q["why"] == "stop before the dump"]
        self.assertEqual([q["ok"] for q in stop], [True])
        self.assertLess(self.dump_err, 0.10)

    def test_no_tag_seen_there_goes_on_in_time(self):
        core, _ = self.go(blind_after_dig=True)
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        self.assertTrue(core.mission.zone.summary[0]["dumped"])
        q = core.mission.zone.look.log
        self.assertTrue(q and not q[-1]["ok"])
        L = core.mission.zone.look.c
        self.assertLessEqual(max(k["s"] for k in q), L["time_max_s"] + L["look_s"] + 10.0)
        self.assertEqual(sum(1 for k in q if k["why"] == "stop before the dump"), 1)           # once per cycle

    def test_the_soft_look_comes_on_the_way_and_not_at_work(self):
        core, _ = self.go({"mission": {"cycles_total": 1, "zones": {"tag_look": {"before_dump": False, "every_m": 1.0}}}})
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        self.assertTrue(any("driven" in q["why"] for q in core.mission.zone.look.log), core.mission.zone.look.log)
        for a, b in zip(self.states, self.states[1:]):
            if b[1] == "RECOVER":
                self.assertNotIn(a[1], ("EXC_ARM_DOWN", "EXC_ADVANCE", "EXC_ARM_UP", "DUMP"))

    def test_two_tags_only(self):
        core, _ = self.go(edit=lambda c: c["markers"].pop(2))
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        self.assertTrue(any(q["ok"] and q["why"] == "stop before the dump" for q in core.mission.zone.look.log))
        self.assertLess(self.dump_err, 0.10)


if __name__ == "__main__":
    unittest.main()
