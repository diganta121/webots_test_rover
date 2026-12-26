"""Ground that falls away behind an edge (terrain/hidden.py) and what the rover does when it stands on such a side anyway (ladder.py, recovery.py).
Webots medium 2026-12-25: it looked over a 30 deg side for 5 s, called it "unknown", drove onto it and stood there for 340 s."""
import math
import unittest
from types import SimpleNamespace as NS

import numpy as np

from autonomy.config import load_config
from autonomy.ladder import BlockLadder, Env
from autonomy.mathutil import Pose2D
from autonomy.recovery import Recovery
from autonomy.safety import SafetySupervisor
from autonomy.terrain import classes as K, hidden, synth
from autonomy.terrain.route import solve
from autonomy.terrain.runtime import TerrainRuntime, _plain
from tests import IsolatedTest

MOUNT = dict(x_m=0.2, y_m=0.0, z_m=0.6, pitch_deg=12.0)
INTR = (96.75, 96.75, 80.0, 60.0)
C = hidden.DEFAULTS


def side(deg):
    """A plateau that ends at x = 3 in a side of `deg`, 0.35 m down to flat ground."""
    return synth.Scene().ramp(3.0, 3.0 + 0.35 / math.tan(math.radians(deg)), -9.0, 9.0, -deg)


def look(scene, x, y=0.0, yaw=0.0, pitch_err=0.0, k=0, noise=(0.001, 0.005)):
    C_, R = synth.camera_pose((x, y, float(scene.height(x, y))), yaw, MOUNT, math.radians(pitch_err))
    return synth.render_depth(scene, C_, R, 160, 120, noise=noise, seed=k, t=0.25 * k, intr=INTR, dt=0.02)


def edges(scene, x, pitch_err=0.0, limit=18.0):
    e, o = hidden.find(look(scene, x, pitch_err=pitch_err), MOUNT, (0.0, 0.0), C, (limit,))[0]
    return e + [x, 0.0], o + [x, 0.0]


class FindTests(unittest.TestCase):
    def test_a_steep_side_is_found_where_it_begins(self):
        for x in (1.3, 1.6, 2.0):                                      # 1.5, 1.2 and 0.8 m from the camera to the edge
            e, _ = edges(side(30.0), x)
            self.assertGreater(len(e), 20, x)
            self.assertGreater(e[:, 0].min(), 2.85, x)
            self.assertLess(e[:, 0].max(), 3.65, x)                       # (the foot of the side is at 3.61)
        self.assertEqual(len(edges(side(30.0), 0.5)[0]), 0)              # from 2.3 m a side of 15 deg is hidden just as well: nothing is said

    def test_gentle_sides_flat_ground_and_a_climb_are_none(self):
        for scene in (side(10.0), side(15.0), synth.Scene(), synth.Scene().ramp(2.0, 3.0, -9.0, 9.0, 25.0)):
            for x in (0.5, 1.0, 1.5):
                for err in (-2.0, 0.0, 2.0):                            # the attitude is 2 deg wrong
                    self.assertEqual(len(edges(scene, x, err)[0]), 0, (scene.parts, x, err))

    def test_a_ledge_from_above_but_not_a_small_one(self):
        self.assertGreater(len(edges(synth.Scene().box(-9.0, 3.0, -9.0, 9.0, 0.08), 1.8)[0]), 10)
        self.assertEqual(len(edges(synth.Scene().box(-9.0, 3.0, -9.0, 9.0, 0.03), 1.8)[0]), 0)

    def test_the_ground_behind_a_stone_is_not_judged(self):
        for h in (0.12, 0.2):
            self.assertEqual(len(edges(synth.Scene().disc(2.5, 0.0, 0.12, h), 1.3)[0]), 0, h)

    def test_a_stone_so_near_that_only_its_top_is_in_the_picture(self):
        """easy3 seed 3 (2026-12-25): marks behind stones on a course without any steep ground."""
        for h in (0.12, 0.17):
            for r in (0.08, 0.12, 0.2):
                for d in (0.45, 0.6, 0.8):                              # camera to the middle of the stone; the lowest pixel row meets the floor at 0.63 m
                    for y in (0.0, 0.8 * d):                            # in the middle, and cut by the border of the picture
                        self.assertEqual(len(edges(synth.Scene().disc(1.2 + d, y, r, h), 1.0)[0]), 0, (h, r, d, y))

    def test_a_hill_top_that_bends_away_is_still_an_edge(self):
        """Not taken for a stone: a round top of 0.6 m radius with sides of 30 deg, and the corner of a plateau."""
        class Cone(synth.Scene):
            def height(self, x, y):
                return -np.clip((np.hypot(np.asarray(x, float) - 1.0, y) - 0.6) * math.tan(math.radians(30.0)), 0.0, 0.35)

            def bounds_z(self, *a):
                return -0.36, 0.01
        self.assertGreater(len(edges(Cone(), 0.6)[0]), 20)
        self.assertGreater(len(edges(synth.Scene().box(-9.0, 2.0, -0.2, 9.0, 0.10), 1.0)[0]), 20)

    def test_two_limits(self):
        r = hidden.find(look(side(21.5), 1.9), MOUNT, (0.0, 0.0), C, (18.0, 22.0))      # the route keeps off, the safety check does not stop for it
        self.assertGreater(len(r[0][0]), 0)
        self.assertEqual(len(r[1][0]), 0)


class MapTests(IsolatedTest):
    def runtime(self, **hid):
        cfg = load_config(profile="webots", overrides={
            "terrain": {"enabled": True, "route": {"enabled": True}, "use": {"planner": True, "safety": True, "speed": False}, "hidden": hid},
            "depth": dict(MOUNT, enabled=True), "lidar": {"grid_origin": [-1.0, -3.0], "grid_size_m": [8.0, 6.0]}})
        return cfg, TerrainRuntime(cfg)

    def drive(self, rt, scene, poses, k0=0):
        """One picture per pose, 4 a second. -> safety points of the last one."""
        for k, (x, y, yaw) in enumerate(poses, k0):
            p, t = (x, y, yaw), 0.25 * k
            core = NS(imu=NS(sample=1, fresh=lambda t: True, roll=0.0, pitch=0.0), pose_found=True, zonemap=None, live_warn={},
                      hist=NS(pose_at=lambda t, p=p: p, delta=lambda t: (0.0, 0.0, 0.0)), mission=NS(zone=NS(active=False)),
                      ekf=NS(initialised=True, x=np.array(p), pos_std=0.03), _event=lambda *a, **k: None, _event_once=lambda *a, **k: None)
            pts = rt.step(look(scene, x, y, yaw, k=k), NS(t=t, aux={}, imu_batch=None), core, t)
        return pts

    @staticmethod
    def at(rt, x, y=0.0):
        ix, iy = rt.emap.world_to_cell(x + 0.05 * np.arange(4), np.full(4, y))
        return rt.classes[iy, ix], rt.emap.seen[iy, ix]

    def test_looked_over_then_turned_to_from_close_by(self):
        """The accident: the edge is seen from 1.1 m, later the rover stands 0.35 m in front of it, where the camera sees nothing of it."""
        far = [(1.7, 0.0, 0.0)] * 8
        near = [(2.6, 0.5 - 0.05 * k, -math.pi / 2) for k in range(10)] + [(2.6, 0.0, a) for a in np.linspace(-math.pi / 2, 0.0, 8)]      # comes along the edge, turns to it
        for on in (True, False):
            cfg, rt = self.runtime(enabled=on)
            self.drive(rt, side(30.0), far)
            pts = self.drive(rt, side(30.0), near, len(far))
            cls, seen = self.at(rt, 3.02)
            self.assertFalse(seen.any())                                # never measured, with and without
            ahead = pts[(pts[:, 0] > 0.2) & (pts[:, 0] < 0.7) & (np.abs(pts[:, 1]) < 0.3)] if len(pts) else pts
            self.assertEqual((cls == K.OBSTACLE).any(), on)
            self.assertEqual(len(ahead) > 0, on)                         # the safety check stops for it / did not

    def test_the_route_goes_where_the_side_is_gentle(self):
        """Left half steep, right half (y < 0) 10 deg: the way leads over the right half."""
        s = synth.Scene().ramp(3.0, 3.606, 0.0, 9.0, -30.0).ramp(3.0, 4.985, -9.0, 0.0, -10.0)
        cfg, rt = self.runtime(enabled=True)
        self.drive(rt, s, [(1.3, 0.6, a) for a in np.linspace(-0.6, 0.4, 14)] + [(1.6, 0.6, a) for a in np.linspace(0.4, -0.6, 14)])
        c = dict(terrain=_plain(cfg["terrain"]), robot=dict(v_max_mps=0.3))
        r = solve(c, ["optimal"], 0.0, rt.classes, None, rt.emap.res, (rt.emap.ox, rt.emap.oy), None, (1.6, 0.6), (5.5, 0.6), 0.335)
        self.assertTrue(r["ok"])
        P = np.array(r["path"])
        cross = P[np.argmin(np.abs(P[:, 0] - 3.05))]
        self.assertLess(cross[1], -0.2)

    def test_measured_ground_counts_more(self):
        """Seen from below afterwards: the cells are measured, the mark is gone (their own slope decides now)."""
        cfg, rt = self.runtime(enabled=True)
        self.drive(rt, side(30.0), [(1.5, 0.0, 0.0)] * 8)
        self.assertTrue(rt.emap.hidden(2).any())
        self.drive(rt, side(30.0), [(5.2, 0.0, math.pi)] * 6, 8)
        cls, seen = self.at(rt, 3.1)
        self.assertTrue(seen.any())
        iy, ix = np.nonzero(rt.emap.seen)
        self.assertEqual(int(rt.emap.hid[iy, ix].max()), 0)


class CraterMemoryTests(IsolatedTest):
    """Webots medium 2026-12-25, 334 - 348 s: a tag fix moved the position 1.5 m, so the map of the arena dropped the crater it had just measured; the
    safety map forgot it 10 s later while the rover turned on the spot; then the rover drove into it."""
    runtime, drive, at = MapTests.runtime, MapTests.drive, staticmethod(MapTests.at)

    def ahead(self, pts, y0=-0.33, y1=0.33):
        return pts[(pts[:, 0] > 0.2) & (pts[:, 0] < 0.8) & (pts[:, 1] > y0) & (pts[:, 1] < y1)] if len(pts) else pts

    def measured(self, rt):
        """The safety map as if all ground had just been measured at t = 10, with a crater (r 0.35, 0.12 deep) 0.8 m ahead. -> (map, x, y of its cells)."""
        m = rt.local.map
        yy, xx = np.mgrid[0:m.ny, 0:m.nx]
        x, y = m.cell_to_world(xx, yy)
        d = np.hypot(x - 0.8, y)
        m.seen[:], m.var[:], m.last_t[:], m.z0 = True, 1e-4, 10.0, 0.0
        m.h[:] = np.where(d < 0.35, -0.12 * (1.0 - (d / 0.35) ** 2), 0.0)
        rt._classify = K.classify
        return m, x, y

    @staticmethod
    def judge(rt, t):
        rt.trav_local._key = None
        return rt._local_lethal(NS(hist=NS(pose_at=lambda t: (0.0, 0.0, 0.0))), t)

    def test_a_crater_is_remembered_longer_than_plain_ground(self):
        cfg, rt = self.runtime(enabled=True)
        self.measured(rt)
        self.assertGreater(len(self.ahead(self.judge(rt, 10.0))), 5)
        for t, there in ((25.0, True), (60.0, True), (75.0, False)):     # local.keep_s is 10 s, hidden.keep_s 60 s
            rt.local.expire(t)
            self.assertFalse(rt.local.map.seen.any())
            self.assertEqual(len(self.ahead(self.judge(rt, t))) > 5, there, t)


    # ---- a step at the wheels (Webots medium 2026-12-26, series2 layout 1, 81 s: 82 stop points became 5 while the rover turned at an 8 cm step; it drove over it)
    def step_ahead(self, rt, looks):
        """An 8 cm ledge across the way, 0.6 m ahead, shown by `looks` pictures."""
        m, x, _ = self.measured(rt)
        m.h[:], m.looks[:] = np.where(x > 0.6, 0.08, 0.0), looks

    def test_a_step_is_remembered_longer_than_plain_ground(self):
        cfg, rt = self.runtime(enabled=True)
        self.step_ahead(rt, 4)
        self.assertGreater(len(self.ahead(self.judge(rt, 10.0))), 5)
        for t, there in ((25.0, True), (60.0, True), (75.0, False)):
            rt.local.expire(t)
            self.assertEqual(len(self.ahead(self.judge(rt, t))) > 5, there, t)

    def test_a_thing_few_pictures_have_shown_is_not_kept(self):
        """Somebody walked past: `terrain.blind` forgets that, and so must this."""
        cfg, rt = self.runtime(enabled=True)
        self.step_ahead(rt, 3)
        self.assertGreater(len(self.ahead(self.judge(rt, 10.0))), 5)
        rt.local.expire(25.0)
        self.assertEqual(len(self.ahead(self.judge(rt, 25.0))), 0)

    def test_somebody_walking_past_leaves_no_mark_on_the_floor_beside_him(self):
        """The floor beside a thing is an obstacle cell too, and 12 pictures have shown it: 16 stop points came back for 60 s (review 2026-12-26)."""
        for shown, there in ((2, False), (3, False), (4, True)):
            cfg, rt = self.runtime(enabled=True)
            m, x, y = self.measured(rt)
            thing = (np.abs(x - 0.6) < 0.1) & (np.abs(y) < 0.1)
            m.h[:], m.looks[:] = np.where(thing, 0.3, 0.0), np.where(thing, shown, 12)
            self.assertGreater(len(self.ahead(self.judge(rt, 10.0))), 5)                    # it stops while it is there
            b = cfg["terrain"]["blind"]
            n = m.forget_unconfirmed((0.0, 0.0, 0.0), 1.0, b["looks"], b["after_s"], b["min_h_m"], 13.5)
            self.assertEqual(n == 0, there)
            for t in (13.5, 25.0, 60.0):
                rt.local.expire(t)
                self.assertEqual(len(self.ahead(self.judge(rt, t))) > 5, there, (shown, t))

    def test_new_pictures_of_plain_ground_take_a_remembered_step_away(self):
        cfg, rt = self.runtime(enabled=True)
        self.step_ahead(rt, 4)
        self.judge(rt, 10.0)
        rt.local.expire(25.0)
        m = rt.local.map
        m.seen[:], m.h[:], m.last_t[:], m.hid[:] = True, 0.0, 25.0, 0        # what integrate() does to the cells of a picture
        self.assertEqual(len(self.ahead(self.judge(rt, 25.0))), 0)

class BigCorrectionTests(IsolatedTest):
    """Webots medium 2026-12-25, 268 s: a tag moved the position 1.18 m, 6131 cells were dropped and a crater with them; 25 s later the route led into it."""
    PRE, POST = (2.0, 0.0, 0.0), (2.6, 1.0, math.radians(20.0))          # what the filter said, what the tag said: 1.17 m apart

    def mapped(self):
        """A flat floor with a crater (r 0.35, 0.12 deep) 1 m ahead of PRE and a 30 deg side at its left, measured since the last fix."""
        cfg = load_config(profile="webots", overrides={
            "terrain": {"enabled": True, "route": {"enabled": True}, "use": {"planner": True, "safety": True, "speed": False}},
            "depth": dict(MOUNT, enabled=True), "lidar": {"grid_origin": [-1.0, -3.0], "grid_size_m": [8.0, 6.0]}})
        rt = TerrainRuntime(cfg)
        e = rt.emap
        yy, xx = np.mgrid[0:e.ny, 0:e.nx]
        x, y = e.cell_to_world(xx, yy)
        d = np.hypot(x - 3.0, y)
        e.seen[:] = (np.abs(x - 3.0) < 1.5) & (np.abs(y) < 1.8)
        e.h[:] = np.where(d < 0.35, -0.12 * (1.0 - (d / 0.35) ** 2), 0.0) + np.clip((y - 1.0) * math.tan(math.radians(30.0)), 0.0, 0.5)
        e.var[:], e.last_t[:], e.close[:], e.z0 = np.where(e.seen, 1e-4, np.inf), np.where(e.seen, 10.0, -np.inf), True, 0.0
        e.ds[:], e.anchor_dist = np.where(e.seen, 5.0, np.nan), 0.0
        e._dirty()
        rt._dist_total = 5.0
        rt.trav.update(e.despeckled(), None, rt.risk)
        rt._update_classes()
        return cfg, rt

    def fix(self, rt):
        rt.anchor(self.PRE, self.POST, NS(hist=None, _event=lambda *a, **k: None))
        rt.trav.update(rt.emap.despeckled(), None, rt.risk)
        rt._update_classes()

    def at(self, rt, ahead, left=0.0):
        """Class at a place given relative to the rover as corrected."""
        c, s = math.cos(self.POST[2]), math.sin(self.POST[2])
        ix, iy = rt.emap.world_to_cell(self.POST[0] + c * ahead - s * left, self.POST[1] + s * ahead + c * left)
        return int(rt.classes[iy, ix])

    def test_dangerous_ground_moves_with_the_correction_plain_ground_is_dropped(self):
        cfg, rt = self.mapped()
        self.assertEqual(int(rt.classes[tuple(np.array(rt.emap.world_to_cell(3.0, 0.0))[::-1])]), K.CRATER)
        self.fix(rt)
        for ahead in (0.75, 1.0, 1.25):
            self.assertIn(self.at(rt, ahead), K.IMPASSABLE, ahead)
        self.assertIn(self.at(rt, 1.0, 1.2), K.IMPASSABLE)                # the steep side
        self.assertEqual(self.at(rt, 0.3), K.UNKNOWN)
        self.assertFalse(rt.emap.seen.any())
        c = dict(terrain=_plain(cfg["terrain"]), robot=dict(v_max_mps=0.3))
        a = self.POST[2]
        goal = (self.POST[0] + 2.0 * math.cos(a), self.POST[1] + 2.0 * math.sin(a))
        r = solve(c, ["optimal"], 0.0, rt.classes, None, rt.emap.res, (rt.emap.ox, rt.emap.oy), None, self.POST[:2], goal, 0.335)
        P = np.array(r["path"])
        self.assertTrue(r["ok"])                                         # round it, not through it
        self.assertGreater(np.hypot(P[:, 0] - self.POST[0] - math.cos(a), P[:, 1] - self.POST[1] - math.sin(a)).min(), 0.5)

    def test_measured_again_it_is_what_it_is(self):
        """The kept mark was wrong (or the crater is elsewhere): new pictures of plain ground there take it away."""
        cfg, rt = self.mapped()
        self.fix(rt)
        flat = synth.Scene()
        MapTests.drive(self, rt, flat, [(1.6, 0.6, math.radians(20.0))] * 6, 100)
        rt.trav.update(rt.emap.despeckled(), None, rt.risk)
        rt._update_classes()
        self.assertNotIn(self.at(rt, 1.0), K.IMPASSABLE)

    def test_wrong_marks_cannot_shut_the_rover_in_for_good(self):
        """A closed ring of wrong marks, 0.5 - 0.8 m round the rover, where the camera never sees the floor: gone after hidden.keep_s. A mark farther away stays."""
        cfg, rt = self.mapped()
        e = rt.emap
        e.clear()
        yy, xx = np.mgrid[0:e.ny, 0:e.nx]
        x, y = e.cell_to_world(xx, yy)
        d = np.hypot(x - 2.0, y)
        ring, far = (d > 0.5) & (d < 0.8), np.hypot(x - 2.0, y + 2.5) < 0.2
        e.keep_marks(np.stack([x[ring | far], y[ring | far]], 1), 0.1, 0.0)
        for k0, left in ((20, True), (260, False)):                      # 5 s and 65 s later, still standing there
            MapTests.drive(self, rt, synth.Scene(), [(2.0, 0.0, 0.0)] * 3, k0)
            self.assertEqual(bool(e.hidden(2)[ring & (x < 2.0)].any()), left, k0)
            self.assertTrue(e.hidden(2)[far].any())

    def test_the_next_fix_neither_doubles_nor_loses_a_mark(self):
        """As every cell from before the previous fix it stays where that fix put it."""
        cfg, rt = self.mapped()
        self.fix(rt)
        before = rt.classes.copy()
        rt._dist_total = 6.0
        rt.anchor(self.POST, (4.0, 1.0, math.radians(20.0)), NS(hist=None, _event=lambda *a, **k: None))
        rt._cls_key = None
        rt._update_classes()
        np.testing.assert_array_equal(rt.classes, before)


class LadderTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.c = load_config(profile="webots")["explorer"]["ladder"]

    def rungs(self, **env):
        lad, said = BlockLadder(self.c), []
        lad.log = lambda m, *a: said.append(m)
        e = Env(rear_free=lambda d: env.pop("rear", True), route=None, **env)
        out = []
        while lad.block(0.0, Pose2D(0.0, 0.0, 0.0), "test", e) is None:
            out.append((lad.rung, round(lad.back_len, 2)))
        return out

    def test_no_creeping_down_the_slope_that_blocked(self):
        self.assertIn("creep", [r for r, _ in self.rungs(tilt_deg=10.0, nose_down_deg=3.0)])
        self.assertIn("creep", [r for r, _ in self.rungs(tilt_deg=10.0, nose_down_deg=-10.0)])      # nose up: forward is fine
        self.assertNotIn("creep", [r for r, _ in self.rungs(tilt_deg=10.0, nose_down_deg=10.0)])

    def test_backs_out_only_as_far_as_it_may(self):
        self.assertEqual(dict(self.rungs(back_left_m=0.2))["back"], 0.2)
        self.assertNotIn("back", dict(self.rungs(back_left_m=0.05)))


class StuckTests(IsolatedTest):
    def rec(self, back_m, pitch_deg=-27.0):
        cfg = load_config(profile="webots", overrides={"autonomy": {"mode": "competition"}})
        r = Recovery.__new__(Recovery)
        r.cfg, r.t, r.tilt_escape, r.notes = cfg, 0.0, True, []
        sf = SafetySupervisor(cfg)
        sf.back_m = back_m
        r.core = NS(safety=sf, motion=NS(valid=True, roll=0.0, pitch=math.radians(pitch_deg)))
        r._note = lambda m, *a, **k: r.notes.append(m)
        return r

    def test_says_so_only_when_no_allowed_move_is_left(self):
        self.assertEqual(self.rec(0.2).stuck_text(), "")
        t = self.rec(0.5).stuck_text()
        self.assertIn("27 deg", t)
        self.assertIn("No allowed move is left", t)

    def test_waits_without_asking_for_forward(self):
        r = self.rec(0.5)
        g, cmds = r._back(0.3, "tilt"), []
        for _ in range(100):
            r.t += 0.1
            cmds.append(next(g))
        self.assertTrue(all(c[0] == 0.0 and c[1] == 0.0 for c in cmds))
        self.assertEqual(len(r.notes), 1)
        r.tilt_escape = False                                          # it has slid level: go on
        with self.assertRaises(StopIteration):
            next(g)

    def run_stuck(self, lanes):
        """27 deg from 3 s to 33 s, the reverse run used up (the state of the run from 165 s on), then level again. -> core, seen, moved"""
        from adapters.fault_wrap import FaultWrap
        from autonomy.core import AutonomyCore
        from autonomy.sim.kinsim import SimIO
        from tests.harness import front_of_cfg, test_overrides
        start = front_of_cfg(1, 5.0)
        ov = test_overrides(start)
        ov["autonomy"], ov["mission"] = {"mode": "competition"}, {"mode": "tour", "tour": [1]}
        ov["lanes"] = {"enabled": lanes}
        cfg = load_config(profile="webots", stage=5, overrides=ov)
        io = FaultWrap(SimIO(cfg, seed=0, start=start), [dict(kind="tilt", t=3, dur=30, deg=27)])
        core, seen, moved = AutonomyCore(cfg), [], []
        core.start(0.0)
        for _ in range(int(60.0 / 0.05)):
            io.advance(0.05)
            f = io.read_frame()
            if f.t < 32.0:
                core.safety.back_m = 0.5                               # nothing left of safety.reverse_max_m
            cmd = core.step(f)
            io.apply(cmd)
            if 13.0 < f.t < 32.0:                                      # after autonomy.tilt_stuck_s (8 s)
                seen.append((core.live_warn.get("tilt_stuck", ""), core.status.get("narrative", ""), cmd.v, cmd.w))
            elif f.t > 40.0:
                moved.append(abs(cmd.v))
        return core, seen, moved

    def test_whole_core_says_why_and_never_drives_forward(self):
        """Without a record of the driven track (lanes off) no move is left; when it is level again it goes on by itself."""
        core, seen, moved = self.run_stuck(False)
        self.assertTrue(all("No allowed move is left" in s[0] for s in seen), seen[0])
        self.assertTrue(any("stuck on a slope of 27 deg" in s[1] for s in seen), seen[-1][1])
        self.assertTrue(all(abs(s[2]) < 1e-3 and abs(s[3]) < 1e-3 for s in seen))
        self.assertNotIn("tilt_stuck", core.live_warn)
        self.assertGreater(max(moved), 0.05)

    def test_backs_out_on_its_own_track(self):
        """lanes on (owner 2026-12-25): it may reverse on the track it came on; still never forward and no turn while tilted."""
        core, seen, moved = self.run_stuck(True)
        self.assertLess(min(s[2] for s in seen), -0.03)
        self.assertTrue(all(s[2] < 1e-3 and abs(s[3]) < 1e-3 for s in seen))
        self.assertGreater(max(moved), 0.05)

    def test_no_limit_was_raised(self):
        c = load_config(profile="webots")
        self.assertEqual((c["imu"]["tilt_stop_deg"], c["safety"]["reverse_max_m"], c["safety"]["reverse_max_seen_m"], c["safety"]["reverse_max_work_m"]), (25.0, 0.5, 1.5, 2.0))


if __name__ == "__main__":
    unittest.main()
