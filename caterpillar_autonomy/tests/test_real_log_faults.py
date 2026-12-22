"""Faults found in the real rover logs of 2026-12-22. python -m unittest tests.test_real_log_faults -v"""
import math
import unittest
from types import SimpleNamespace as NS

import numpy as np

from autonomy.arena_edge import ArenaEdge
from autonomy.config import load_config
from autonomy.recovery import Recovery
from autonomy.safety import SafetySupervisor
from autonomy.types import DriveCommand, SensorFrame


def cfg(**over):
    return load_config(profile="hardware", stage=6, overrides=dict({"features": {"lidar": False}}, **over))


def drive(s, pts, v=0.0, w=0.0, n=30, src="depth"):
    out = None
    for k in range(n):
        t = 10.0 + 0.05 * k
        s.set_extra(src, t, np.asarray(pts, float).reshape(-1, 2))
        out = s.filter(t, 0.05, DriveCommand(v=v, w=w), SensorFrame(t=t, link_ok=True))
    return out


class VirtualWall(unittest.TestCase):
    """pose (0.4, 4.9) in a 9 x 5 m arena file, nothing real within 1.5 m: 311 x 'pivot blocked', 49 x 'obstacle ahead' in 100 s."""

    def fence(self, c, pose, std=0.03, edge=None):
        e = edge or ArenaEdge(c)
        e.give_way(pose, std)
        return e, e.fence_points(pose, std, half_len=c["robot"]["length_m"] / 2, give=e.give)

    def setUp(self):
        self.c = cfg(sim={"arena": {"w": 9.0, "h": 5.0, "cx": 4.5, "cy": 2.5}})

    def test_the_rover_can_turn_and_leave_when_the_position_is_inside_the_wall(self):
        for pose in ((0.4, 4.9, math.radians(-36)), (0.2, 5.0, math.radians(-26)), (2.4, -0.1, math.radians(97))):
            _, pts = self.fence(self.c, pose)
            for w in (0.4, -0.4):
                s = SafetySupervisor(self.c)
                self.assertGreater(abs(drive(s, pts, w=w, src="fence").w), 0.3, f"{pose} {w} {s.info}")
        _, pts = self.fence(self.c, (0.4, 4.9, math.radians(-90)))                        # heading back in
        self.assertGreater(drive(SafetySupervisor(self.c), pts, v=0.1, src="fence").v, 0.05)

    def test_driving_further_out_stays_blocked_and_does_not_push_the_wall(self):
        e, pose = ArenaEdge(self.c), [4.0, 4.9, math.radians(90)]
        s = SafetySupervisor(self.c)
        for _ in range(200):
            _, pts = self.fence(self.c, pose, edge=e)
            pose[1] += 0.05 * drive(s, pts, v=0.15, n=1, src="fence").v
        self.assertLess(pose[1], 4.93)
        self.assertEqual(s.info["source"], "fence")

    def test_the_wall_is_back_after_leaving_and_normal_walls_are_unchanged(self):
        e, _ = self.fence(self.c, (4.0, 4.9, 0.0))
        self.assertGreater(e.give[3], 0.2)
        e, pts = self.fence(self.c, (4.0, 3.5, 0.0), edge=e)
        self.assertEqual(e.give, [0.0] * 4)
        np.testing.assert_allclose(pts, ArenaEdge(self.c).fence_points((4.0, 3.5, 0.0), 0.03, half_len=0.25))
        y = 3.5                                                                         # driving at a wall from inside: stops before it as before
        s = SafetySupervisor(self.c)
        for _ in range(600):
            _, pts = self.fence(self.c, (4.0, y, math.radians(90)), edge=e)
            y += 0.05 * drive(s, pts, v=0.15, n=1, src="fence").v
        self.assertLess(y + 0.25, 5.0 - 0.03 - 0.07)


class TurnCheck(unittest.TestCase):
    def setUp(self):
        self.c = cfg()
        self.s = SafetySupervisor(self.c)

    def w(self, pts, w):
        self.s = SafetySupervisor(self.c)
        return drive(self.s, pts, w=w).w

    def test_a_rock_near_one_corner_blocks_only_the_turn_towards_it(self):
        rock = [[0.25, 0.27], [0.27, 0.28], [0.24, 0.29]]                               # front left, 4 cm outside the body
        self.assertEqual(self.w(rock, 0.4), 0.0)
        self.assertEqual((self.s.info["limit"], self.s.info["source"]), ("pivot blocked", "depth"))
        self.assertLess(self.w(rock, -0.4), -0.3)
        beside = [[0.02, 0.29], [0.0, 0.30], [-0.02, 0.29]]                             # beside the middle: the corners come round either way
        rear = [[-0.24, 0.29], [-0.25, 0.28], [-0.26, 0.28]]
        self.assertEqual(self.w(rear, -0.4), 0.0)
        self.assertGreater(abs(self.w(rear, 0.4)), 0.0)
        self.assertGreater(abs(self.w(beside, 0.4)), 0.0)                               # room for some degrees ...

    def test_a_long_turn_never_touches_anything(self):
        """Turn on the spot next to random rocks, both ways, with the 0.3 s delay of the real rover: the body never comes closer than 1 cm."""
        rng = np.random.default_rng(3)
        turned = 0
        for _ in range(150):
            a, r = rng.uniform(-math.pi, math.pi), rng.uniform(0.25, 0.42)
            p = np.array([[r * math.cos(a), r * math.sin(a)]]) + rng.normal(0, 0.01, (4, 2))
            if self.s._gap(p, 0.0) < 0.04:
                continue
            for sg in (1, -1):
                s, th, q = SafetySupervisor(self.c), 0.0, [0.0] * 6
                for k in range(160):
                    c, n = math.cos(th), math.sin(th)
                    pts = np.stack([c * p[:, 0] + n * p[:, 1], -n * p[:, 0] + c * p[:, 1]], 1)
                    self.assertGreater(s._gap(pts, 0.0), 0.01)
                    s.set_extra("depth", 0.05 * k, pts)
                    q.append(s.filter(0.05 * k, 0.05, DriveCommand(w=0.5 * sg), SensorFrame(t=0.05 * k, link_ok=True)).w)
                    th += 0.05 * q.pop(0)
                turned += abs(th) > 0.1
        self.assertGreater(turned, 60)


class RefusedTurns(unittest.TestCase):
    """The log: 'look around: spinning up to 360 deg' ... 20 s of 'pivot blocked' ... 'no marker seen in a full lap'. The wheels never turned."""

    def recovery(self, allowed):
        c = cfg()
        core = NS(safety=NS(info=dict(limit="", source="fence")), stall_t=0.0)
        nav = NS(_turn_pwm=lambda: None, guard=NS(exceeded=False, turned=0.0, cap=99.0), kind="point", target="w:x")
        m = NS(nav=nav, zone=NS(active=False), cfg=c)
        r = Recovery(c, m)
        r.core, r.log, notes = core, (lambda msg, *a, **k: notes.append(msg)), []
        self.turned = self.moved = self.t = 0.0

        def run(gen, limit=60.0):
            r.c, r.t = NS(dt=0.05, dth=0.0, ds=0.0, measured=False, blocked=False, obs=[], grid=None, pose=None), 0.0
            try:
                cmd = next(gen)
                while self.t < limit:
                    v, w = cmd[0], cmd[1]
                    ok = allowed(v, w, self)
                    self.t += 0.05
                    v, w = (v, w) if ok else (0.0, 0.0)
                    self.turned += w * 0.05
                    self.moved += v * 0.05
                    core.safety.info["limit"] = "" if ok else ("pivot blocked" if abs(cmd[0]) < 1e-3 else "obstacle ahead")
                    r.c = NS(dt=0.05, dth=w * 0.05, ds=v * 0.05, measured=False, blocked=not ok, obs=[], grid=None, pose=None)
                    r.t = self.t
                    cmd = next(gen)
            except StopIteration as e:
                return e.value
            return "still running"
        return r, run, notes

    def test_a_refused_lap_ends_quickly_and_says_so(self):
        r, run, notes = self.recovery(lambda v, w, s: v == 0 and w == 0)
        self.assertFalse(run(r._look_around()))
        self.assertLess(self.t, 8.0)
        self.assertFalse(any("full lap" in n for n in notes), notes)
        self.assertTrue(any("wall in the arena file" in n for n in notes), notes)

    def test_the_other_way_is_used(self):
        r, run, _ = self.recovery(lambda v, w, s: w <= 0)
        run(r._look_around())
        self.assertLess(self.turned, -math.radians(300))

    def test_room_after_a_short_move(self):
        r, run, _ = self.recovery(lambda v, w, s: abs(w) < 1e-6 or s.moved > 0.15)
        run(r._look_around())
        self.assertGreater(abs(self.turned), math.radians(300))


if __name__ == "__main__":
    unittest.main()
