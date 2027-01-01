"""Our own driver on our route (autonomy/native.py) and the switch between Nav2 and it (docs/agents/PLAN_NATIVE_NAV.md).
python -m unittest tests.test_native"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy import navigator as nv  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.explorer import ExternalDrive  # noqa: E402
from autonomy.ladder import Env  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402
from autonomy.native import Floor, sweep  # noqa: E402
from tests.harness import test_overrides  # noqa: E402

DT = 0.05
GOAL = (5.0, 2.0)
BOW = [(1.0 + 0.1 * i, 2.0 + 0.8 * math.sin(math.pi * i / 40.0)) for i in range(41)]          # a way round, 0.8 m to the left of the straight line
LINE = [(1.0 + 0.1 * i, 2.0) for i in range(41)]


def cells(*discs, steep=()):
    """A Floor of 7 x 5 m with rocks [(x, y, r)] and too steep discs."""
    y, x = np.mgrid[0:100, 0:140] * 0.05 + 0.025
    m = lambda ds: np.any([np.hypot(x - a, y - b) <= r for a, b, r in ds] or [np.zeros(x.shape, bool)], axis=0)      # noqa: E731
    return Floor(m(discs), m(steep), 0.05, (0.0, 0.0))


def answer(t, path=BOW, **k):
    return dict(dict(t=t, goal=GOAL, ok=True, path=path, level="full", better=False, steep=False, mode="optimal", straight_s=10.0, time_s=10.0, length_m=4.0), **k)


class Leg:
    """A point rover on one leg of the real Navigator. route(t) = Route.result; nav2(leg) is called every tick and may play Nav2."""

    def __init__(self, route=lambda t: answer(t), floor=None, nav2=lambda leg: None, blocked=lambda v, w: False, **explorer):
        self.cfg = load_config(profile="webots", stage=4, overrides=dict(test_overrides(), explorer=dict(enabled=True, **explorer)))
        self.log, self.track, self.cmds, self.stop, self.modes, self.t = [], [], [], False, [], 0.0
        self.nav, self.ext = nv.Navigator(self.cfg), ExternalDrive(self.cfg)
        self.nav.ladder_env = lambda c: Env(rear_free=lambda d: True, route=c.route, v=self.cmds[-1][0] if self.cmds else 0.0)
        self.nav.log = lambda m, *a, **k: self.log.append((round(self.t, 2), m))
        self.nav.begin("w:g", {"distance_m": 1.0}, point=(*GOAL, None))
        self.p, self.route, self.floor, self.nav2, self.blocked = Pose2D(1.0, 2.0, 0.0), route, floor or cells(), nav2, blocked

    def tick(self):
        self.t += DT
        self.nav2(self)
        g = nv.make_ctx(t=self.t, dt=DT, pose=self.p, map_ok=True, ext=self.ext, fov=1.0, route=self.route(self.t), floor=lambda: self.floor, blocked=self.stop,
                        measured=True, ds=self.cmds[-1][0] * DT if self.cmds else 0.0, dth=self.cmds[-1][1] * DT if self.cmds else 0.0)
        v, w = self.nav.step(g)
        self.stop = self.blocked(v, w)
        v, w = (0.0, 0.0) if self.stop else (v, w)
        self.p = Pose2D(self.p.x + v * math.cos(self.p.yaw) * DT, self.p.y + v * math.sin(self.p.yaw) * DT, self.p.yaw + w * DT)
        self.track.append((self.p.x, self.p.y))
        self.cmds.append((v, w))
        self.modes.append(self.nav.mode)

    def run(self, secs, until=lambda leg: False):
        for _ in range(int(secs / DT)):
            self.tick()
            if self.nav.mode in nv.END_MODES or until(self):
                break
        return self

    def off(self, path):
        """Largest distance of the driven track from `path`."""
        P = np.array(path)
        return max(float(np.hypot(P[:, 0] - x, P[:, 1] - y).min()) for x, y in self.track)


class SweepTests(unittest.TestCase):
    """The outline of the body, 0.50 x 0.51 m, along a route."""

    def go(self, path, floor, yaw=0.0, **k):
        return sweep(path, Pose2D(1.0, 2.0, yaw), floor, 0.25, 0.255, 1.0, **k)

    def test_free_way(self):
        self.assertEqual(self.go(LINE, cells((2.0, 2.45, 0.1))), "")

    def test_a_rock_on_the_way_or_beside_it(self):
        self.assertIn("rock", self.go(LINE, cells((1.9, 2.0, 0.1))))
        self.assertIn("rock", self.go(LINE, cells((1.9, 2.3, 0.1))))

    def test_the_tail_swings_into_a_rock_in_the_first_turn(self):
        rock = cells((1.0, 1.68, 0.03))                                  # beside the body, free as long as it does not turn
        self.assertEqual(self.go(LINE, rock), "")
        self.assertIn("rock", self.go([(1.0, 2.0 + 0.1 * i) for i in range(20)], rock))

    def test_cells_under_the_body_do_not_lock_it_in(self):
        self.assertEqual(self.go(LINE, cells((1.0, 2.0, 0.1))), "")

    def test_too_steep_ground_counts_for_the_centre_only(self):
        self.assertIn("steep", self.go(LINE, cells(steep=((1.8, 2.0, 0.1),))))
        self.assertEqual(self.go(LINE, cells(steep=((1.8, 2.25, 0.1),))), "")
        self.assertEqual(self.go(LINE, cells(steep=((1.8, 2.0, 0.1),)), steep_ok=True), "")


class CoreTests(tests.IsolatedTest):
    def test_heading_and_marks_reach_the_route_without_ros(self):
        from autonomy.core import AutonomyCore
        core = AutonomyCore(load_config(profile="webots", stage=4, overrides=dict(test_overrides(start=dict(x=1.0, y=2.0, yaw=0.5)), explorer=dict(enabled=True))))
        class Played:
            marks, yaw, _last, result, seen = [], None, (1e9,), {}, None

            def update(self, *a):
                self.seen = (list(self.marks), self.yaw)
        core.start(0.0)
        core.mission.running = True
        core.terrain, core.route, core.f["lidar"] = None, Played(), True
        core.grid, core.cfg["terrain"]["route"]["enabled"] = type("G", (), dict(nx=4, ny=4, extra=0.0, body_radius_m=lambda s: 0.4))(), True
        core.nav.goal_w, core.nav.goal_t, core.ext.marks = GOAL, 1.0, lambda t: [(1.0, 1.0, 0.5, 1.0)]
        core._route_update(1.0, Pose2D(1.0, 2.0, 0.5))
        self.assertIn((1.0, 1.0, 0.5, 1.0), core.route.seen[0])
        self.assertAlmostEqual(core.route.seen[1], float(core.ekf.x[2]))


    def test_the_own_track_is_open_for_the_body_check_as_for_the_route(self):
        """The rover came over a wall of rock / hole / too steep ground: the route goes back over it, so the check must let it."""
        from types import SimpleNamespace as NS
        from autonomy.core import AutonomyCore
        from autonomy.terrain import classes as K
        from autonomy.terrain.route import solve
        cfg, n = load_config(profile="webots", stage=5), 120
        for c in (K.OBSTACLE, K.CRATER, K.STEEP):
            cls = np.full((n, n), K.SMOOTH, np.uint8)
            cls[:, 60:62] = c
            for trail in ([(1.5 + 0.1 * i, 3.0) for i in range(30)], []):
                no = np.zeros((n, n), bool)
                r = solve(dict(terrain=cfg["terrain"], robot=dict(v_max_mps=0.3)), ["optimal"], 0.0, cls, None, 0.05, (0.0, 0.0), no, (3.9, 3.0), (1.5, 3.0), 0.335, trail=trail)
                core = NS(terrain=NS(classes=cls, seen_now=~no, emap=NS(res=0.05, ox=0.0, oy=0.0, nx=n, ny=n)), grid=NS(), f=dict(lidar=False), cfg=cfg,
                          route=NS(trail=trail), _route_occ=lambda e, f: no)
                way = r["path"] if trail else [(3.9 - 0.1 * i, 3.0) for i in range(25)]
                hit = sweep(way, Pose2D(3.9, 3.0, math.pi), AutonomyCore._floor_now(core), 0.25, 0.1, 1.0)      # narrow body: the track is 0.36 m wide
                self.assertEqual(bool(hit), not trail, (K.NAMES[c], hit))


class NativeLegTests(unittest.TestCase):
    def native(self, **k):
        r = Leg(native_fallback=True, **k)
        r.nav._native_leg = r.nav.leg
        return r

    def test_it_follows_the_route_although_straight_ahead_is_as_quick(self):
        r = self.native()
        r.run(40.0)
        self.assertEqual(r.nav.mode, nv.ARRIVED, r.log)
        self.assertLess(r.off(BOW), 0.15)
        self.assertGreater(max(y for _, y in r.track), 2.6)

    def test_what_came_up_after_the_route_was_made_is_not_driven_into(self):
        r = self.native(floor=cells((2.0, 2.0 + 0.8 * math.sin(math.pi / 4), 0.15)))
        r.run(12.0)
        self.assertGreater(len(r.track), 60)
        gap = min(math.hypot(x - 2.0, y - 2.566) for x, y in r.track)
        self.assertGreater(gap, 0.15 + 0.255)

    def test_the_last_bit_is_not_crept(self):
        """Webots kill1: Nav2 stopped 0.14 m before our point and our own driver crept on at 0.05 m/s."""
        r = self.native(route=lambda t: answer(t, LINE))
        r.nav.begin("w:g", {"distance_m": 1.0}, point=(*GOAL, None), point_tol=0.12)          # as the dig and the dump
        r.nav._native_leg = r.nav.leg
        r.p = Pose2D(GOAL[0] - 0.6, GOAL[1], 0.0)
        r.run(10.0)
        self.assertEqual(r.nav.mode, nv.ARRIVED, r.log)
        inside = [v for (v, _), (x, _) in zip(r.cmds, r.track) if 0.13 < GOAL[0] - x < 0.5 and v > 0.0]
        self.assertGreater(min(inside), 0.1)
        self.assertLess(len(inside) * DT, 2.0)
        self.assertLess(abs(r.p.x - GOAL[0]), 0.12)                       # stopped inside, not run through

    def test_no_floor_map_to_check_on_is_a_hit(self):
        r = self.native()
        r.floor = None
        r.run(1.0)
        self.assertIn("no floor map", r.nav.native.check())
        self.assertNotEqual(r.nav.planner_used, "route")

    def test_once_the_older_planners_go_round_or_back_off_they_keep_the_leg(self):
        for mode in (nv.AVOID, nv.ESCAPE):
            r = self.native()
            r.run(3.0, until=lambda r: r.nav.planner_used == "route")
            c = lambda: nv.make_ctx(t=r.t, dt=DT, pose=r.p, map_ok=True, ext=r.ext, fov=1.0, route=answer(r.t), floor=lambda: r.floor, measured=True)      # noqa: E731
            self.assertIsNotNone(r.nav._native_route(c()))
            r.nav.mode, r.nav.backoff = mode, 0.4                           # a rock came up, the older planners act
            for _ in range(3):                                              # and it is gone again: no taking turns, also when they are done
                self.assertIsNone(r.nav._native_route(c()))
                self.assertEqual((r.nav.mode, r.nav.backoff), (mode, 0.4))
            r.nav.mode = nv.MAP
            self.assertIsNone(r.nav._native_route(c()))
            r.nav.begin("w:g", {"distance_m": 1.0}, point=(*GOAL, None))
            self.assertNotEqual(r.nav._route_off, r.nav.leg)                # the next leg starts fresh

    def test_the_old_native_mode_without_explorer_is_untouched(self):
        cfg = load_config(profile="webots", stage=4, overrides=test_overrides())
        nav = nv.Navigator(cfg)
        nav.begin("w:g", {"distance_m": 1.0}, point=(*GOAL, None))
        for i in range(1, 60):
            v, w = nav.step(nv.make_ctx(t=i * DT, dt=DT, pose=Pose2D(1.0, 2.0, 0.0), map_ok=True, fov=1.0, route=answer(i * DT), measured=True))
        self.assertGreater(v, 0.1)
        self.assertAlmostEqual(w, 0.0, places=3)                          # straight at the goal, as before


class Nav2:
    """Plays Nav2 and brain_node: accepts each goal, follows the route by pure pursuit. act(leg) -> None (drive), "silent", or text = abort now."""

    def __init__(self, act=lambda leg: None):
        self.act, self.seq, self.sent = act, None, []

    def __call__(self, leg):
        e = leg.ext
        g = e.pending()
        if e.cancel_wanted:
            self.seq, e.cancel_wanted = None, False
        if g:
            self.seq = g["seq"]
            self.sent.append((round(leg.t, 2), g["key"]))
            e.accepted(self.seq)
        a = self.act(leg)
        if self.seq is None or a == "silent":
            return
        if a:
            e.on_result(self.seq, False, leg.t, a)
            self.seq = None
            return
        P = leg.route(leg.t)["path"]
        k = min(range(len(P)), key=lambda i: math.dist(P[i], (leg.p.x, leg.p.y)))
        x, y = P[min(k + 4, len(P) - 1)]
        b = math.atan2(math.sin(math.atan2(y - leg.p.y, x - leg.p.x) - leg.p.yaw), math.cos(math.atan2(y - leg.p.y, x - leg.p.x) - leg.p.yaw))
        e.set_cmd(0.0 if abs(b) > 0.6 else 0.25, max(-0.6, min(0.6, 1.5 * b)), leg.t)


def once(x, what="aborted"):
    """Nav2 aborts at x metres, once."""
    done = []
    return lambda leg: None if leg.p.x < x or done else done.append(1) or what


class SwitchTests(unittest.TestCase):
    """Nav2 aborts, goes silent or dies: our own driver has the same leg in the same tick (GOAL item 3)."""

    def leg(self, act=lambda leg: None, **k):
        return Leg(nav2=Nav2(act), native_fallback=True, handover=dict(back=dict(enabled=False)), **k)

    def drivers(self, r):
        return r.ext.status(r.t)["driver"]

    def test_nav2_drives_while_it_is_healthy(self):
        r = self.leg().run(40.0)
        self.assertEqual(r.nav.mode, nv.ARRIVED, r.log)
        s = r.ext.status(r.t)
        self.assertEqual((s["seconds"]["native"], s["seconds"]["ladder"], s["switches"]["to_native"]), (0.0, 0.0, 0))

    def test_after_an_abort_it_drives_on_at_once_on_the_same_route(self):
        r = self.leg(once(2.0))
        r.run(20.0, until=lambda r: r.ext.native)
        x, t = r.p.x, r.t
        r.run(0.5)
        self.assertGreater(r.p.x - x, 0.04)                               # no stop, no ladder
        r.run(40.0)
        self.assertEqual(r.nav.mode, nv.ARRIVED, r.log)
        self.assertNotIn(nv.UNBLOCK, r.modes)
        self.assertLess(r.off(BOW), 0.2)
        self.assertEqual(r.ext.status(r.t)["switches"]["to_native"], 1)
        self.assertGreater(r.ext.seconds["native"], 3.0)

    def test_the_next_leg_belongs_to_nav2_again(self):
        r = self.leg(once(2.0))
        r.run(60.0)
        r.p = Pose2D(1.0, 2.0, 0.0)
        r.nav.begin("w:g", {"distance_m": 1.0}, point=(*GOAL, None))
        r.run(2.0)
        self.assertFalse(r.ext.native)
        self.assertEqual(self.drivers(r), "nav2")
        self.assertEqual(r.ext.switches, dict(to_native=1, to_nav2=1))
        self.assertGreater(r.cmds[-1][0], 0.1)

    def test_a_rock_in_front_of_the_body_is_for_the_ladder(self):
        r = self.leg(once(2.0), floor=cells((2.5, 2.0 + 0.8 * math.sin(math.pi * 15 / 40), 0.12)))
        r.run(20.0, until=lambda r: r.ext.lad.active or r.ext.native)
        self.assertTrue(r.ext.lad.active)
        self.assertFalse(r.ext.native)
        self.assertIn("rock", r.ext.last_reason)

    def test_silence_of_two_seconds_even_after_it_has_driven(self):
        for x in (0.0, 2.0):
            r = self.leg(lambda leg, x=x: "silent" if leg.p.x >= x else None)
            r.run(20.0, until=lambda r: r.p.x >= x and r.nav.mode == nv.MAP)
            t0 = r.t
            r.run(10.0, until=lambda r: r.ext.native)
            self.assertTrue(r.ext.native)
            self.assertAlmostEqual(r.t - t0, 2.0, delta=0.25)

    def test_dead_nav2_in_mid_leg_and_before_the_leg(self):
        r = self.leg()
        r.run(20.0, until=lambda r: r.p.x > 2.0)
        r.ext.ready = False
        r.tick()
        self.assertTrue(r.ext.native)
        self.assertGreater(r.cmds[-1][0], 0.05)
        r = self.leg(route=lambda t: answer(t) if t > 1.0 else None)          # the route for this leg comes a second later
        r.ext.ready = False
        r.run(60.0)
        self.assertEqual(r.nav.mode, nv.ARRIVED, r.log)
        self.assertEqual(r.nav2.sent, [])
        self.assertEqual(r.ext.seconds["nav2"], 0.0)

    def test_a_block_in_a_native_leg_starts_the_ladder_and_never_the_old_avoidance(self):
        wall = []
        r = self.leg(once(2.0), blocked=lambda v, w: bool(wall) and v > 0.0)
        r.run(20.0, until=lambda r: r.ext.native)
        r.run(0.5)
        wall.append(1)
        r.run(3.0, until=lambda r: r.ext.lad.active)
        self.assertTrue(r.ext.lad.active)
        wall.clear()
        r.run(60.0)
        self.assertEqual(r.nav.mode, nv.ARRIVED, r.log)
        self.assertFalse({nv.AVOID, nv.ESCAPE} & set(r.modes))
        self.assertEqual(len(r.nav2.sent), 1)                             # after the ladder our own driver goes on

    def test_no_route_for_too_long_is_for_the_ladder(self):
        r = self.leg(once(2.0), route=lambda t: answer(min(t, 8.0)))
        r.run(30.0, until=lambda r: r.ext.lad.active)
        self.assertTrue(r.ext.lad.active)

    def test_switched_off_the_ladder_has_every_abort_as_before(self):
        r = Leg(nav2=Nav2(once(2.0)), native_fallback=False)
        r.run(20.0, until=lambda r: r.ext.lad.active or r.ext.native)
        self.assertTrue(r.ext.lad.active)

    def test_while_the_rover_is_held_nothing_is_concluded(self):
        r = self.leg(once(2.0), floor=None)
        r.run(20.0, until=lambda r: r.ext.native)
        r.floor = cells((r.p.x + 0.5, r.p.y + 0.3, 0.15))
        n = r.nav.native
        for i in range(100):
            r.t += DT
            n.look(r.t, r.p, answer(r.t), GOAL, r.p.to_robot(GOAL) if hasattr(r.p, "to_robot") else (3.0, 0.0), lambda: r.floor)
            r.ext.drive(r.t, r.ext.goal["key"], (3.0, 0.0), None, r.p, dt=DT, env=Env(route=answer(r.t)), held=True, native=n)
        self.assertFalse(r.ext.lad.active)


class TakeBackTests(unittest.TestCase):
    """Nav2 gets the leg back in mid-leg, after a trial in which our own driver goes on."""
    LONG = [(1.0 + 0.1 * i, 2.0) for i in range(41)]

    def leg(self, act, tilt=0.0, **k):
        r = Leg(nav2=Nav2(act), native_fallback=True, route=lambda t: answer(t, self.LONG), **k)
        env = r.nav.ladder_env
        r.tilt = tilt

        def with_tilt(c):
            e = env(c)
            e.tilt_deg = r.tilt
            return e
        r.nav.ladder_env = with_tilt
        return r

    def test_a_healthy_nav2_gets_the_leg_back_without_a_stop(self):
        r = self.leg(once(1.5))
        r.run(20.0, until=lambda r: r.ext.native)
        t0 = r.t
        r.run(20.0, until=lambda r: not r.ext.native)
        self.assertFalse(r.ext.native)
        self.assertAlmostEqual(r.t - t0, 6.0, delta=0.4)                    # 5 s of our own driver, 1 s of good velocities
        r.run(0.5)
        i = len(r.cmds) - 10
        self.assertGreater(min(v for v, _ in r.cmds[i - 40:]), 0.05)
        self.assertEqual(r.ext.status(r.t)["driver"], "nav2")
        r.run(40.0)
        self.assertEqual(r.nav.mode, nv.ARRIVED, r.log)
        self.assertEqual(r.ext.switches, dict(to_native=1, to_nav2=1))

    def test_a_nav2_that_aborts_or_only_stops_in_the_trial_does_not_get_it(self):
        for what in ("aborted", "silent"):
            r = self.leg(lambda leg, what=what: what if leg.p.x > 1.5 else None)
            r.run(60.0)
            self.assertEqual(r.nav.mode, nv.ARRIVED, r.log)
            self.assertEqual(r.ext.switches, dict(to_native=1, to_nav2=0))
            self.assertNotIn(nv.UNBLOCK, r.modes)
            i = r.modes.index(nv.MAP)
            self.assertGreater(min(v for v, _ in r.cmds[i + 120:-40]), 0.0)          # the trials do not slow our own driver down

    def ext(self, **back):
        """ExternalDrive alone, standing still, our own driver at t = 0. good(n) = n ticks with a good Nav2 behind it."""
        cfg = load_config(profile="webots", stage=4, overrides=dict(test_overrides(), explorer=dict(enabled=True, handover=dict(back=back))))
        nav, e, p = nv.Navigator(cfg), ExternalDrive(cfg), Pose2D(1.0, 2.0, 0.0)
        box = dict(t=0.0, tilt=0.0, blocked=False, cmd=(0.2, 0.0), accept=True)

        def tick():
            box["t"] += DT
            t = box["t"]
            nav.native.look(t, p, answer(t, self.LONG), GOAL, (4.0, 0.0), None)
            out = e.drive(t, "k", (4.0, 0.0), None, p, blocked=box["blocked"], dt=DT, env=Env(tilt_deg=box["tilt"]), native=nav.native)[0]
            if e.pending() and box["accept"]:
                e.accepted(e.seq)
            if box["cmd"]:
                e.set_cmd(*box["cmd"], t)
            return out
        tick()
        e.on_result(e.seq, False, box["t"], "aborted")
        tick()
        self.assertTrue(e.native)
        return e, box, tick

    def until(self, e, box, tick, native, limit=100.0):
        t0 = box["t"]
        while e.native != native and box["t"] - t0 < limit:
            tick()
        return round(box["t"] - t0, 1)

    def test_twice_as_long_each_time_and_three_times_at_most(self):
        e, box, tick = self.ext()
        waits = []
        for _ in range(3):
            waits.append(self.until(e, box, tick, False))
            e.on_result(e.seq, False, box["t"], "aborted")
            tick()
        for got, want in zip(waits, (6.0, 11.0, 21.0)):
            self.assertAlmostEqual(got, want, delta=0.3)
        self.assertGreaterEqual(self.until(e, box, tick, False), 99.0)

    def test_no_trial_on_a_slope_or_while_the_way_is_blocked(self):
        e, box, tick = self.ext()
        box["tilt"] = 13.0
        self.assertGreater(self.until(e, box, tick, False, 30.0), 29.0)
        self.assertEqual(e.seq, 1)
        box["tilt"] = 0.0
        tick()
        self.assertEqual(e.seq, 2)
        box["tilt"] = 13.0                                                  # in the middle of a trial
        tick()
        self.assertTrue(e.cancel_wanted and e._shadow is None and e._cmd is None)

    def test_a_velocity_before_the_acceptance_or_with_a_stop_in_between_is_not_steady(self):
        e, box, tick = self.ext()
        box["accept"] = False
        self.assertGreater(self.until(e, box, tick, False, 9.0), 8.9)
        e, box, tick = self.ext()
        for i in range(200):
            box["cmd"] = (0.0, 0.0) if i % 16 == 0 else (0.2, 0.0)
            tick()
        self.assertTrue(e.native)

    def test_switched_off_nav2_waits_for_the_next_leg(self):
        e, box, tick = self.ext(enabled=False)
        self.assertGreater(self.until(e, box, tick, False, 60.0), 59.0)


class ConfigTests(unittest.TestCase):
    def test_on_in_the_simulator_and_on_the_rover(self):
        for p in ("webots", "hardware"):
            e = load_config(profile=p)["explorer"]
            self.assertTrue(e["native_fallback"] and e["ladder"]["enabled"])
            self.assertEqual(e["handover"]["silent_s"], 2.0)
            self.assertTrue(e["handover"]["back"]["enabled"])


class SlotTests(unittest.TestCase):
    """/cmd_vel has no goal number and the smoother goes on for up to 1 s: a late velocity must never drive."""

    def setUp(self):
        r = self.r = Leg(native_fallback=True)
        self.e = r.ext
        r.run(3.0, until=lambda r: r.ext.goal is not None)

    def moving(self):
        self.r.t += DT
        n = self.r.nav.native
        n.look(self.r.t, self.r.p, None, GOAL, (4.0, 0.0), None)
        return self.e.drive(self.r.t, self.e.goal["key"], (4.0, 0.0), None, self.r.p, dt=DT, env=Env(), native=n)[0]

    def test_nothing_counts_before_the_current_goal_is_accepted(self):
        e = self.e
        e.set_cmd(0.2, 0.0, self.r.t)
        self.assertEqual(self.moving(), (0.0, 0.0))
        e.accepted(e.seq - 1)
        e.set_cmd(0.2, 0.0, self.r.t)
        self.assertEqual(self.moving(), (0.0, 0.0))
        e.accepted(e.seq)
        e.set_cmd(0.2, 0.0, self.r.t)
        self.assertEqual(self.moving(), (0.2, 0.0))

    def test_a_cancel_and_a_new_goal_empty_the_slot(self):
        e = self.e
        e.accepted(e.seq)
        e.set_cmd(0.2, 0.0, self.r.t)
        e.idle(self.r.t + DT)
        old = e.seq
        e.set_cmd(0.2, 0.0, self.r.t)                                     # the smoother runs out
        e.accepted(old)                                                   # and the answer to the old goal comes late
        e.set_cmd(0.2, 0.0, self.r.t)
        self.r.t += DT
        self.assertEqual(self.moving(), (0.0, 0.0))
        self.assertEqual(e.seq, old + 1)                                  # asked for again: the old action was cancelled
        e.set_cmd(0.2, 0.0, self.r.t)
        self.assertEqual(self.moving(), (0.0, 0.0))

    def test_our_own_driver_never_hears_nav2(self):
        e = self.e
        e.accepted(e.seq)
        e._to_native(self.r.t, "test")
        e.accepted(e.seq)
        e.set_cmd(0.9, 0.0, self.r.t)
        self.assertIsNone(e._cmd)
        self.assertTrue(e.cancel_wanted)


class SafetyTests(unittest.TestCase):
    def test_the_supervisor_is_the_approved_one(self):
        import hashlib
        p = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "autonomy", "safety.py")
        with open(p, "rb") as f:
            text = f.read().replace(b"\r\n", b"\n")      # a Windows checkout has CRLF: the same file
        # approved by the owner 2027-01-01 (keep-in stop, long reverse when sure, LiDAR lost). A change of safety.py is the owner's decision: then change this too
        self.assertEqual(hashlib.sha256(text).hexdigest(), "1300b65010c323ebeb4290d87d56274880dc68b3d43581a4516d55ab643c955d")


if __name__ == "__main__":
    unittest.main()
