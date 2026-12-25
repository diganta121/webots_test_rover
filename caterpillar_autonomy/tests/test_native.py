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

    def test_the_old_native_mode_without_explorer_is_untouched(self):
        cfg = load_config(profile="webots", stage=4, overrides=test_overrides())
        nav = nv.Navigator(cfg)
        nav.begin("w:g", {"distance_m": 1.0}, point=(*GOAL, None))
        for i in range(1, 60):
            v, w = nav.step(nv.make_ctx(t=i * DT, dt=DT, pose=Pose2D(1.0, 2.0, 0.0), map_ok=True, fov=1.0, route=answer(i * DT), measured=True))
        self.assertGreater(v, 0.1)
        self.assertAlmostEqual(w, 0.0, places=3)                          # straight at the goal, as before


if __name__ == "__main__":
    unittest.main()
