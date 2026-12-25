"""Lanes (autonomy/lanes.py): ground driven before is preferred and faster; reversing up to 2 m only on the rover's own fresh track."""
import math
import unittest

import numpy as np

import tests
from autonomy.config import load_config
from autonomy.lanes import Lanes, easier
from autonomy.ladder import BlockLadder, Env
from autonomy.terrain import classes as K


class Grid:
    nx, ny, res, ox, oy = 180, 100, 0.05, 0.0, 0.0


def drive(ln, pts, t0=0.0, good=True, off=(0.0, 0.0), v=0.2, moved=True):
    """Drives the polyline in 2 cm steps; odometry frame = arena frame shifted by -off. Returns (t, odo)."""
    t, odo = t0, None
    for a, b in zip(pts[:-1], pts[1:]):
        L, yaw = math.dist(a, b), math.atan2(b[1] - a[1], b[0] - a[0])
        for s in np.arange(0.0, L + 1e-9, 0.02):
            p = (a[0] + s * math.cos(yaw), a[1] + s * math.sin(yaw), yaw)
            odo = (p[0] - off[0], p[1] - off[1], yaw)
            t += 0.02 / v
            ln.add(t, odo, p, good, moved)
    return t, odo


class Base(tests.IsolatedTest):
    def setUp(self):
        super().setUp()
        self.cfg = load_config(profile="webots")
        self.ln = Lanes(self.cfg)


class MapTests(Base):
    def test_a_stretch_counts_only_after_a_tag_confirmed_it(self):
        drive(self.ln, [(1, 1), (4, 1)])
        self.assertFalse(self.ln.mask(Grid).any())
        self.ln.tag_fix((4, 1), (4, 1), 0.05)
        m = self.ln.mask(Grid)
        self.assertTrue(m[20, 50])                                    # on the way
        self.assertFalse(m[28, 50])                                   # 0.4 m beside it
        self.assertAlmostEqual(self.ln.length_m(), 3.0, delta=0.1)

    def test_the_correction_is_shared_out_over_the_stretch(self):
        drive(self.ln, [(1, 1), (5, 1)])
        self.ln.tag_fix((5, 1), (5, 1.4), 0.05)                       # drifted 0.4 m sideways by the end
        m = self.ln.mask(Grid)
        self.assertTrue(m[21, 22] and m[27, 98])                      # near the start as driven, at the end 0.4 m further
        self.assertFalse(m[20, 98])

    def test_a_big_correction_drops_the_stretch(self):
        drive(self.ln, [(1, 1), (4, 1)])
        self.ln.tag_fix((4, 1), (4, 2.5), 0.05)
        self.ln.tag_fix((4, 2.5), (4, 2.5), 0.05)
        self.assertFalse(self.ln.mask(Grid).any())

    def test_an_unsure_position_waits(self):
        drive(self.ln, [(1, 1), (4, 1)])
        self.ln.tag_fix((4, 1), (4, 1), 0.4)
        self.assertFalse(self.ln.mask(Grid).any())
        self.ln.tag_fix((4, 1), (4, 1), 0.1)
        self.assertTrue(self.ln.mask(Grid).any())

    def test_tilted_or_slipping_ground_is_no_lane(self):
        drive(self.ln, [(1, 1), (2, 1)])
        drive(self.ln, [(2, 1), (3, 1)], 5.0, good=False)
        drive(self.ln, [(3, 1), (4, 1)], 10.0)
        self.ln.tag_fix((4, 1), (4, 1), 0.05)
        m = self.ln.mask(Grid)
        self.assertTrue(m[20, 30] and m[20, 70])
        self.assertFalse(m[20, 50])

    def test_tags_in_view_all_the_time_make_one_line(self):
        for i in range(20):
            drive(self.ln, [(1 + 0.1 * i, 1), (1.1 + 0.1 * i, 1)], i * 0.5)
            self.ln.tag_fix((0, 0), (0, 0), 0.05)
        self.assertEqual(len(self.ln.lines), 1)
        self.assertAlmostEqual(self.ln.length_m(), 2.0, delta=0.15)

    def test_impassable_ground_stays_impassable(self):
        cls = np.array([[K.UNKNOWN, K.SMOOTH, K.ROUGH, K.HARSH, K.OBSTACLE, K.CRATER, K.STEEP]], np.uint8)
        out = easier(cls, np.ones(cls.shape, bool))
        self.assertEqual(out.tolist(), [[K.SMOOTH, K.SMOOTH, K.SMOOTH, K.ROUGH, K.OBSTACLE, K.CRATER, K.STEEP]])
        self.assertEqual(easier(cls, np.zeros(cls.shape, bool)).tolist(), cls.tolist())


class RouteTests(Base):
    def solve(self, lane, wall=False):
        from autonomy.terrain.route import _plain, solve
        cls = np.full((100, 180), K.SMOOTH, np.uint8)
        if wall:
            cls[:60, 88:92] = K.OBSTACLE                               # a wall across the lane at y 0..3
        cfg = dict(terrain=_plain(self.cfg["terrain"]), robot=dict(v_max_mps=0.35))
        return solve(cfg, ["optimal"], 0.0, cls, None, 0.05, (0.0, 0.0), None, (1.0, 2.0), (8.0, 2.0), 0.35, lane=lane, lane_bonus=0.2)

    def lane(self):
        drive(self.ln, [(1, 2), (2, 1.4), (7, 1.4), (8, 2)])
        self.ln.tag_fix((8, 2), (8, 2), 0.05)
        return self.ln.mask(Grid)

    def test_the_route_settles_on_the_lane(self):
        lane = self.lane()
        a, b = self.solve(None), self.solve(lane)
        self.assertLess(a["on_lane"] or 0.0, 0.3)
        self.assertGreater(b["on_lane"], 0.6)

    def test_a_wall_on_the_lane_is_driven_round(self):
        r = self.solve(self.lane(), wall=True)
        self.assertTrue(r["ok"])
        P = np.array(r["path"])
        self.assertGreater(P[(P[:, 0] > 4.35) & (P[:, 0] < 4.65), 1].min(), 3.2)


class ReverseTests(Base):
    def test_straight_back_on_the_own_track(self):
        _, odo = drive(self.ln, [(0, 0), (3, 0)])
        self.assertAlmostEqual(self.ln.behind(odo), 2.0, delta=0.06)            # never more than 2 m
        ln = Lanes(self.cfg)
        _, odo = drive(ln, [(0, 0), (1, 0)])
        self.assertAlmostEqual(ln.behind(odo), 1.0, delta=0.11)                 # never beyond where the track began

    def test_not_after_turning_away_from_the_track(self):
        _, (x, y, _) = drive(self.ln, [(0, 0), (3, 0)])
        self.assertLess(self.ln.behind((x, y, math.radians(90))), 0.1)
        self.assertLess(self.ln.behind((x, y, math.radians(25))), 0.7)
        self.assertLess(self.ln.behind((x, y + 0.2, 0.0)), 0.1)                 # 20 cm beside it

    def test_a_curve_ends_it(self):
        _, odo = drive(self.ln, [(0, 0), (2, 0), (2.8, 0.8)])
        self.assertLess(self.ln.behind(odo), 1.3)

    def test_old_track_is_forgotten(self):
        t, odo = drive(self.ln, [(0, 0), (3, 0)])
        self.ln.add(t + 500.0, (odo[0] + 0.06, 0.0, 0.0), None, True)
        self.assertLess(self.ln.behind(odo), 0.2)

    def test_jammed_adds_nothing(self):
        drive(self.ln, [(0, 0), (3, 0)], moved=False)
        self.assertEqual(len(self.ln.track), 0)

    def test_a_tag_correction_does_not_change_it(self):
        _, odo = drive(self.ln, [(0, 0), (3, 0)])
        a = self.ln.behind(odo)
        self.ln.tag_fix((3, 0), (3, 1.5), 0.05)
        self.assertEqual(self.ln.behind(odo), a)

    def test_the_quick_answer_is_never_longer(self):
        _, odo = drive(self.ln, [(0, 0), (1.5, 0)])
        for m in np.arange(0.0, 1.5, 0.03):
            p = (odo[0] - m, 0.0, 0.0)
            self.assertLessEqual(self.ln.back_m(p), self.ln.behind(p) + 0.05)            # behind() counts in 5 cm steps, rounded down


class SafetyTests(Base):
    def run_back(self, lane_back, obstacle=None):
        """Reverses for 30 s with `lane_back(m reversed)` metres of track behind; returns the way (m)."""
        from autonomy.safety import SafetySupervisor
        from autonomy.types import DriveCommand, SensorFrame
        self.cfg["features"]["lidar"] = False
        s, m, t = SafetySupervisor(self.cfg), 0.0, 0.0
        for _ in range(600):
            t += 0.05
            s.lane_back = lane_back(m)
            if obstacle is not None:
                s.set_extra("depth", t, np.array([[-(obstacle - m), y] for y in np.linspace(-0.2, 0.2, 9)]))
            c = s.filter(t, 0.05, DriveCommand(v=-0.2), SensorFrame(t=t, link_ok=True))
            m += -c.v * 0.05
        return m

    def test_without_a_track_the_old_limit(self):
        self.assertAlmostEqual(self.run_back(lambda m: 0.0), 0.5, delta=0.03)

    def test_up_to_two_metres_on_the_track(self):
        self.assertAlmostEqual(self.run_back(lambda m: 5.0), 2.0, delta=0.03)

    def test_it_ends_where_the_track_ends(self):
        self.assertAlmostEqual(self.run_back(lambda m: max(0.0, 1.2 - m)), 1.2, delta=0.05)

    def test_something_behind_still_stops_it(self):
        self.assertLess(self.run_back(lambda m: 5.0, obstacle=1.2), 1.0)

    def test_an_answer_counts_for_one_cycle(self):
        from autonomy.safety import SafetySupervisor
        from autonomy.types import DriveCommand, SensorFrame
        self.cfg["features"]["lidar"] = False
        s = SafetySupervisor(self.cfg)
        s.lane_back = 2.0
        s.filter(0.05, 0.05, DriveCommand(v=-0.2), SensorFrame(t=0.05, link_ok=True))
        s.filter(0.10, 0.05, DriveCommand(v=-0.2), SensorFrame(t=0.10, link_ok=True))
        self.assertAlmostEqual(s.reverse_limit(False), 0.5)


class LadderTests(Base):
    def lad(self, m, free=False, left=2.0):
        l = BlockLadder(self.cfg["explorer"]["ladder"])
        c = self.ln.c
        e = Env(rear_free=lambda d: free, back_left_m=left, lane=dict(m=m, back_m=c["back_m"], back_far_m=c["back_far_m"], mps=c["back_mps"]))
        l.spot = l._spot(0.0, type("P", (), dict(x=0.0, y=0.0, yaw=0.0)))
        return l, e

    def test_farther_back_on_the_own_track(self):
        l, e = self.lad(2.0)
        self.assertEqual((l._len("back", l.spot, e), l._len("back_far", l.spot, e)), (1.0, 2.0))
        self.assertEqual(l._can("back_far", e, l.spot), "")

    def test_no_track_no_blind_reverse(self):
        l, e = self.lad(0.0)
        self.assertLessEqual(l._len("back_far", l.spot, e), 0.6)
        self.assertIn("not known free", l._can("back", e, l.spot))

    def test_never_more_than_safety_allows(self):
        l, e = self.lad(2.0, left=0.7)
        self.assertEqual(l._len("back_far", l.spot, e), 0.7)

    def test_a_late_round_takes_the_track_there_is(self):
        """Easy 3, 2026-12-25: round 5 asked for more than the 0.4 m of track it had and skipped the rung, although 0.4 m were allowed."""
        l, e = self.lad(0.4)
        l.spot.round = 6
        self.assertEqual(l._can("back", e, l.spot), "")
        self.assertEqual(l._len("back", l.spot, e), 0.4)
        l, e = self.lad(0.1)                                                    # too short to change anything
        l.spot.round = 6
        self.assertIn("not known free", l._can("back", e, l.spot))


class RedrawStuckTests(Base):
    """Easy 3, 2026-12-25: the position crept 0.3 m in small steps, a wall lay through the body, the rover stood 247 s. The map is started again after 60 s."""
    def run_(self, creep, secs=70.0, state="GOTO", moving=0.0, stuck_s=60.0):
        from types import SimpleNamespace
        from autonomy.core import AutonomyCore
        self.cfg["ekf"]["redraw_stuck_s"] = stuck_s
        core = AutonomyCore(self.cfg)
        self.addCleanup(core.close)
        core.grid = core._fresh_grid()
        core.ekf.init_pose(4.0, 2.5, 0.5, 0.05, 0.05, 0.0)
        core.mission = SimpleNamespace(zone=SimpleNamespace(active=True), running=True, state=state)
        g, at, t = core.grid, [], 0.0
        while t < secs:
            t += 0.05
            core.hist.step(t, moving * 0.05, 0.0)
            core.ekf.x[0] += moving * 0.05 * np.cos(core.ekf.x[2])
            core.ekf.x[1] += moving * 0.05 * np.sin(core.ekf.x[2]) + creep * 0.05 / 60.0
            core._redraw_stuck(t)
            if core.grid is not g:
                g = core.grid
                at.append(t)
        return at

    def test_small_corrections_add_up(self):
        at = self.run_(0.3)
        self.assertEqual(len(at), 1)
        self.assertAlmostEqual(at[0], 60.0, delta=1.0)

    def test_not_without_a_wrong_position_nor_while_driving_or_digging(self):
        self.assertEqual(self.run_(0.05), [])
        self.assertEqual(self.run_(0.3, moving=0.1), [])
        self.assertEqual(self.run_(0.3, state="EXC_ARM_DOWN"), [])
        self.assertEqual(self.run_(0.3, stuck_s=0.0), [])


class ProfileTests(Base):
    def test_on_on_the_rover(self):
        self.assertTrue(load_config(profile="hardware")["lanes"]["enabled"])       # owner 2026-12-26: what is useful in the simulator is on


if __name__ == "__main__":
    unittest.main()
