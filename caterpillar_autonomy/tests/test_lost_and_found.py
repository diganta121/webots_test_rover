"""The faults a review found in the map keeping, tag guard and lost handling of 2026-12-28 (map_keep.py, tag_guard.py, motor_watch.py): one test per fault.
Kinematic simulator only, nothing here is tried on the real rover.
python -m unittest tests.test_lost_and_found"""
import inspect
import math
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from tests import IsolatedTest
from autonomy.core import AutonomyCore
from autonomy.sim.kinsim import SimIO
from autonomy.slam import compose
from tests.test_map_keep import Run, config, tag_fix
from tests.test_tag_pairs import TRUTH, Rig, seen, sight


def lose(core, t, why, moved):
    """keep.lose, also of the code before the review (it did not ask whether there was a sign of carrying)."""
    k = {"moved": moved} if "moved" in inspect.signature(core.keep.lose).parameters else {}
    return core.keep.lose(t, why, **k)


def zone_on(core):
    m = core.mission
    m.running, m.idx, m.plan = True, 0, [dict(kind="goto_waypoint", target="w:z_dig_0", cycle=0, phase="dig")]


class HeldTests(IsolatedTest):
    """1: nobody drives away in somebody's hands."""

    def circle(self, r, secs, shake):
        x0, y0, t0 = r.sim.x, r.sim.y, r.sim.t

        def move():
            a = 0.6 * (r.sim.t - t0)
            r.sim.x, r.sim.y = x0 + 0.3 * math.sin(a), y0 + 0.3 * (1.0 - math.cos(a))
            self.lost = self.lost and r.core.keep.lost is not None
        self.lost, r.sim.shake = True, shake
        r.wait(secs, each=move)
        r.sim.shake = 0.0

    def test_two_tags_in_view_do_not_release_it_while_it_is_carried(self):
        for shake in (0.6, 0.0):                                                  # 0: carried smoothly, only the LiDAR sees it
            with self.subTest(shake=shake):
                r = Run(config({"map_keep": {"found_score": 2.0}}, room=dict(cx=2.0, cy=1.5, w=4.4, h=3.6), boxes=[]), x=1.7, y=0.7, yaw=math.pi)
                r.core.moved_by_hand()
                r.sim.hidden = set()
                self.circle(r, 10.0, shake)
                self.assertTrue(self.lost, "released while it was being carried")
                r.wait(5.0)
                self.assertTrue(r.said("position found again from two tags"), [str(e) for e in r.core.events][-5:])
                self.assertLess(r.error(), 0.15)
                self.assertEqual(r.moving, 0)

    def test_a_long_carry_does_not_run_into_the_time_limit(self):
        r = Run(config({"map_keep": {"timeout_s": 3.0, "found_score": 2.0}}))
        r.core.moved_by_hand()
        self.circle(r, 20.0, 0.6)
        self.assertTrue(self.lost, "gave up while it was being carried")
        self.assertIs(r.core.grid, r.grid)
        r.wait(5.0)
        self.assertTrue(r.said("was not found on it"))


class ManualTests(IsolatedTest):
    """2: CH5."""

    def frames(self, r, secs, manual, each=None):
        for _ in range(int(secs / 0.05)):
            if each:
                each()
            r.io.advance(0.05)
            f = r.io.read_frame()
            f.manual = manual
            r.cmd = r.core.step(f)
            r.io.apply(r.cmd)

    def test_manual_during_the_hold_is_registered(self):
        for hold in ("lost", "motors"):
            with self.subTest(hold=hold):
                r = Run(config({"map_keep": {"found_score": 2.0, "timeout_s": 60.0}}))
                m = r.core.mission
                zone_on(r.core)
                m.state = "GOTO"
                if hold == "lost":
                    r.core.moved_by_hand()
                else:
                    r.core.motor_watch.hold_until = r.sim.t + 4.0
                self.frames(r, 0.5, False)
                self.assertEqual(m.state, "GOTO")
                self.frames(r, 1.0, True)
                self.assertEqual((m.state, m._was_manual), ("MANUAL", True))
                self.assertEqual((r.cmd.v, r.cmd.w), (0.0, 0.0))
                r.core.keep.lost, r.core.motor_watch.hold_until = None, -1e9
                self.frames(r, 0.5 * r.cfg["autonomy"]["manual_resume_s"], False)
                self.assertEqual((m.state, r.cmd.v, r.cmd.w), ("MANUAL", 0.0, 0.0), "no waiting after manual")

    def test_rc_driving_never_makes_it_lost(self):
        r = Run(config())
        r.core.ekf.P[:2, :2] = np.eye(2) * 0.2 ** 2
        r.sim.boxes = [dict(x=1.9, y=1.0, w=0.3, h=1.6, size=0.5), dict(x=0.4, y=1.2, w=0.3, h=1.4, size=0.5), dict(x=1.0, y=1.8, w=1.0, h=0.2, size=0.5)]
        with mock.patch.object(r.core.slam, "match_scan", return_value=None):
            self.frames(r, 5.0, True)
        self.assertFalse(r.said("position lost"))


class FewPointsTests(IsolatedTest):
    """3: a handful of points is no opinion."""

    def feed(self, r, xy, tilt=0.0):
        r.core.ekf.P[:2, :2] = np.eye(2) * 0.2 ** 2
        r.core.motion.roll, r.core.motion.pitch, r.core.motion.wz = 0.0, math.radians(tilt), 0.0
        for k in range(40):
            r.core.keep.scan(r.sim.t + 0.1 * k, xy)
        return r.core.keep.lost is not None

    def ring(self, n, a0, a1, r):
        a = np.radians(np.linspace(a0, a1, n))
        return np.column_stack([r * np.cos(a), r * np.sin(a)])

    def test_legs_and_an_empty_arena_do_not_make_it_lost(self):
        legs = np.vstack([self.ring(8, 10, 22, 0.6), self.ring(8, 40, 52, 0.7)])
        for name, xy in (("legs", legs), ("one side", self.ring(120, 0, 70, 0.6))):
            r = Run(config())
            self.assertFalse(self.feed(r, xy), name)
        self.assertTrue(self.feed(Run(config()), self.ring(180, 0, 359, 0.6)), "a whole ring of misfits must still count")

    def test_the_floor_seen_from_a_slope_does_not_make_it_lost(self):
        ring = self.ring(180, 0, 359, 0.75)                                       # LiDAR 0.13-0.2 m up, 14 deg: the plane meets the floor at 0.5-0.8 m
        r = Run(config())
        self.assertFalse(self.feed(r, ring, tilt=14.0))
        self.assertTrue(self.feed(Run(config()), ring, tilt=0.0))


class CourseTests(IsolatedTest):
    """4: lost at the far end of the test bot course."""

    def go(self, moved, extra=None, secs=700):
        ov = {"vision": {"nthreads": 1, "budget_ms": 0}, "mission": {"cycles_total": 1}, "map_keep": {"found_score": 2.0}, "slam": {}}
        for k, v in (extra or {}).items():
            ov[k] = {**ov.get(k, {}), **v}
        from tests.test_tag_pairs import config as course
        c = course({"runtime": {"deterministic": True}, **ov, "sim": {"obstacles": [], "craters": [], "vib_motor": 0.3}})
        io, core = SimIO(c, seed=1), AutonomyCore(c)
        core.start(0.0)
        m, hit, self.targets = core.mission, None, []
        for _ in range(int(secs / 0.05)):
            io.advance(0.05)
            io.apply(core.step(io.read_frame()))
            if not self.targets or self.targets[-1] != m.nav.target:
                self.targets.append(m.nav.target)
            if hit is None and m.state == "GOTO" and io.sim.x > 2.3:
                hit = io.sim.t
                lose(core, io.sim.t, "the scan does not fit the map (test)" if not moved else "moved by hand (test)", moved)
                io.sim.hidden = set(range(20))                                    # no tag can be seen from there for a while
            if hit is not None and io.sim.t > hit + 200.0:
                io.sim.hidden = set()
            if not m.running and io.sim.t > 5:
                break
        self.assertIsNotNone(hit)
        return core, io

    def test_no_sign_of_carrying_keeps_the_position_and_goes_back_to_the_tags(self):
        core, io = self.go(False)
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        self.assertIn("w:z_tags", self.targets)
        s = core.mission.zone.summary[0]
        self.assertTrue(s["dug"] and s["dumped"], s)
        self.assertLess(math.hypot(core.ekf.x[0] - io.sim.x, core.ekf.x[1] - io.sim.y), 0.2)

    def test_carried_there_does_not_end_in_a_fault(self):
        core, io = self.go(True)
        self.assertNotEqual(core.mission.state, "FAULT", core.mission.reason)
        self.assertTrue(core.mission.zone.summary[0]["dumped"], core.mission.reason)

    def test_no_walls_turns_to_the_tags_soon(self):
        r = Run(config({"competition": {"no_walls": True}}))
        r.core.moved_by_hand()
        r.wait(6.0)
        self.assertIsNotNone(r.core.start_fix, "still standing")


class StepwiseCorrectionTests(IsolatedTest):
    """5, 6: a correction in steps of one far tag moves the map as well, and only what was drawn with the wrong pose."""

    def wrong(self, off):
        r = Run(config(boxes=[]), x=TRUTH[0], y=TRUTH[1], yaw=math.pi, secs=0.05)
        c = r.core
        zone_on(c)
        c.ekf.init_pose(TRUTH[0] + off, TRUTH[1], math.pi, 0.12, 0.03, r.sim.t)
        self.stop = mock.patch.object(c.mission, "step", return_value=__import__("autonomy.types", fromlist=["DriveCommand"]).DriveCommand())
        self.stop.start()
        self.addCleanup(self.stop.stop)
        p = mock.patch.object(c.slam, "match_scan", return_value=None)
        p.start()
        self.addCleanup(p.stop)
        c.wall_fix = None
        c.ekf.last_tag_t = r.sim.t
        r.wait(4.0)
        return r

    def test_one_far_tag_through_the_filter_moves_the_map(self):
        r = self.wrong(0.4)
        c = r.core
        before = r.smear(0.16)
        self.assertGreater(before, 100)
        truth = (r.sim.x, r.sim.y, r.sim.yaw)
        jumps = []

        def tag():
            x = c.ekf.x.copy()
            o = [sight(r.cfg, truth, 0, r.sim.t)]
            c._use_tags(o, o, (0.0, 0.0, 0.0), r.sim.t)
            jumps.append(float(np.hypot(*(c.ekf.x[:2] - x[:2]))))
        r.wait(4.0, each=tag)
        self.assertLessEqual(max(jumps), 0.101)
        self.assertLess(r.error(), 0.12)
        self.assertIs(c.grid, r.grid)
        self.assertLess(r.smear(0.16), 0.1 * before, "the badly drawn part stayed")

    def test_an_object_seen_while_the_position_was_good_stays(self):
        r = Run(config(), secs=2.0)
        c, t = r.core, r.sim.t
        item = lambda x, last: dict(kind="rock", x=x, y=1.0, r=0.1, hits=9, miss=0, last_t=last, src="depth")      # noqa: E731
        tag_fix(r, r.sim.x, r.sim.y, 0.0)
        c.obstacles.items = [item(2.0, t - 1.0)]
        r.wait(1.0)
        c.obstacles.items += [item(3.0, r.sim.t)]
        c.ekf.x[0] += 0.3
        r.wait(0.05)
        c.keep.bad, c.keep.off_map = None, False                                  # (the jump of this test is not judged by the scan)
        tag_fix(r, float(c.ekf.x[0]) - 0.3, r.sim.y, float(c.ekf.x[2]))
        self.assertEqual([round(i["x"], 2) for i in c.obstacles.items], [2.0, 2.7])


class NothingToFindItByTests(IsolatedTest):
    """7"""

    def test_a_running_mission_faults(self):
        r = Run(config({"map_keep": {"timeout_s": 3.0, "found_score": 2.0}, "mission": {"zones": {"enabled": False}}}))
        r.core.mission.running, r.core.mission.state = True, "GOTO"
        r.core.moved_by_hand()
        r.wait(8.0)
        self.assertEqual((r.core.mission.state, r.moving), ("FAULT", 0))
        self.assertGreater(r.core.ekf.pos_std, 0.5, "a position just declared lost is called good")


class MotorTests(IsolatedTest):
    """8"""

    def test_a_false_alarm_ends_when_it_is_driven_by_rc(self):
        from tests.test_drift_faults import Run as Drive
        r = Drive("testbot")
        r.io.sim.motors_dead = True
        r.drive(r.v, 0.0, 3.0)
        self.assertTrue(r.core.motors_dead)
        r.drive(0.0, 0.0, 4.0)
        self.assertTrue(r.core.motors_dead, "nothing moved")
        r.io.sim.shake = 0.5                                                      # the motors run, commanded by RC
        for _ in range(40):
            r.io.advance(0.05)
            f = r.io.read_frame()
            f.manual = True
            r.core.step(f)
        self.assertFalse(r.core.motors_dead)
        self.assertNotIn("motors", r.core.live_warn)


class HonestReportTests(IsolatedTest):
    """9, 10, 11, 14, 15"""

    def test_a_refused_picture_is_no_good_picture(self):
        from autonomy.tag_look import TagLook
        rig = Rig(False, believed=(0.9, 2.3, math.pi - 0.1), sigma=(0.05, 0.03))
        rig.core.f["imu"] = False
        rig.picture(seen(rig.core, TRUTH, (0, 1), rig.t))
        self.assertGreater(rig.off(), 1.0)
        self.assertEqual(TagLook(rig.core.cfg).good_pictures(rig.core, 0.0), [])
        self.assertEqual(len(rig.core.tag_fixes), 2)                              # the noise self-test still gets them
        for _ in range(20):
            rig.picture(seen(rig.core, TRUTH, (0, 1), rig.t))
        self.assertGreater(len(TagLook(rig.core.cfg).good_pictures(rig.core, 0.0)), 5)

    def test_no_wall_corrects_a_lost_position(self):
        rig = Rig(True)
        c = rig.core
        c.wall_fix = mock.Mock()
        c.wall_fix.update.return_value = None
        c._wall_update(np.zeros((50, 2)), 100.0)
        self.assertEqual(c.wall_fix.update.call_count, 1)
        lose(c, 100.0, "test", True)
        c._wall_update(np.zeros((50, 2)), 100.5)
        self.assertEqual(c.wall_fix.update.call_count, 1)

    def test_the_button_says_when_it_did_nothing(self):
        r = Run(config(), secs=0.5)
        self.assertTrue(r.core.moved_by_hand())
        self.assertFalse(r.core.moved_by_hand())
        self.assertTrue(r.said("already looking for its position"))
        r.core.forget_pose()
        self.assertFalse(r.core.moved_by_hand())
        self.assertTrue(r.said("already looking for the start tags"))

    def test_a_tag_look_reports_what_the_tags_changed_not_the_motion(self):
        rig = Rig(True)
        c, rec = rig.core, rig.core.mission.recovery
        rec.tag_look(rig.t, "test")
        ctx = SimpleNamespace(ds=0.0, dth=0.0, dt=0.05, obs=[], blocked=False, grid=None, pose=None)
        for k in range(4000):
            if k == 10:
                c.ekf.x[0] += 0.5                                                # slid while turning: real motion
            _, res = rec.step(ctx, rig.t + 0.05 * k)
            if res is not None:
                break
        self.assertEqual(res, "resume")
        self.assertLess(c.mission.zone.look.log[-1]["moved_m"], 0.05)

    def test_a_wall_fix_reports_and_counts_what_the_filter_did(self):
        r = Run(config(), secs=3.0)
        c = r.core
        zone_on(c)

        def update(xy, ekf, pe, t):
            ekf.x[0] -= 0.02
            return 0, -0.24, None
        c.wall_fix = mock.Mock()
        c.wall_fix.update.side_effect = update
        said = lambda what: sum(what in str(e) for e in c.events)      # noqa: E731
        for k in range(5):
            c._wall_update(np.zeros((50, 2)), r.sim.t + 0.2 * k)
        self.assertEqual((said("position corrected by"), said("map moved")), (0, 0))
        for k in range(5, 9):
            c._wall_update(np.zeros((50, 2)), r.sim.t + 0.2 * k)
        self.assertEqual((said("position corrected by -0.16 m"), said("map moved with the correction of 0.16 m")), (1, 1), [str(e) for e in c.events][-4:])


class StandstillTests(IsolatedTest):
    """12"""

    def test_the_noise_of_a_long_standstill_does_not_freeze_the_map(self):
        r = Run(config(), secs=3.0)
        k, rng = r.core.keep, np.random.default_rng(3)
        worst = 0.0
        for i in range(6000 * 6):                                                 # an hour of 10 scans a second, 2 mm each
            k.lidar_motion(dict(t=0.1 * i, t_prev=0.1 * i - 0.1, dx=float(rng.normal(0, 0.002)), dy=float(rng.normal(0, 0.002)), dth=0.0))
            worst = max(worst, math.hypot(*k._way))
        self.assertLess(worst, 0.09)
        k._way = [0.0, 0.0]
        for i in range(100):                                                      # pushed at 3 cm/s for 10 s
            k.lidar_motion(dict(t=0.1 * i, t_prev=0.1 * i - 0.1, dx=0.003, dy=0.0, dth=0.0))
        self.assertTrue(k.frozen)


class DrivingClaimsTests(IsolatedTest):
    """13, the part that is done: near tag claims are compared along the odometry."""

    def test_near_tag_claims_agree_while_driving(self):
        """TagGuard.agrees compared arena poses over 6 s: a rover that drives never says the same twice."""
        from autonomy.tag_guard import TagGuard
        g = TagGuard({"tag_guard": {"enabled": True}})
        ok = False
        for k in range(20):
            g.odo = (0.25 * 0.3 * k, 0.0, 0.0)
            ok = g.agrees(compose((2.0, 1.0, 0.5), g.odo), 0.3 * k, 8) or ok
        self.assertTrue(ok)


if __name__ == "__main__":
    unittest.main()
