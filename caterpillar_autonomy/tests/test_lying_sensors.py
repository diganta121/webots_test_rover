"""Four sensors that keep talking but lie (autonomy/sensor_guard.py): all distances wrong by a factor, a noisy depth picture and wheels that count double. And the healthy cases beside them: no alarm. python -m unittest tests.test_lying_sensors -v"""
import dataclasses
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.depth import DepthProcessor
from autonomy.sensor_guard import SensorGuard
from autonomy.sim.kinsim import SimIO
from autonomy.sim.terrain import Terrain
from autonomy.types import DepthFrame

MOUNT = {k: {"z_m": 0.6, "pitch_deg": 12.0} for k in ("camera", "depth")}      # the mount the pictures below are drawn with (the simulated rover has 20 deg now)


def floor_picture(seed, z=0.6, pitch=12.0, rock=None, scale=1.0, noise=0.006, slope=0.0, w=160, h=120, f=110.0):
    """What a camera z m above a floor sees, tilted down by pitch; rock: (first row, last row, distance); slope: the ground falls away by so many degrees."""
    v = (np.arange(h) - h / 2.0)[:, None] / f * np.ones((1, w))
    th = math.radians(pitch - slope)
    down = math.sin(th) + v * math.cos(th)
    d = np.where(down > 0.02, z / np.maximum(down, 0.02), 0.0)
    if rock:
        d[rock[0]:rock[1], w // 3:2 * w // 3] = rock[2]
    d = d * (1 + np.random.default_rng(seed).normal(0, noise, d.shape))
    d[d > 6.0] = 0.0
    return DepthFrame(t=0.0, depth=(d * scale).astype(np.float32), fx=f, fy=f, cx=w / 2.0, cy=h / 2.0)


class WrongDistances(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="webots", stage=6, overrides=MOUNT)
        self.proc, self.g, self.t = DepthProcessor(self.cfg), SensorGuard(self.cfg), 0.0

    def look(self, n=1, tag=None, **k):
        out = []
        for _ in range(n):
            self.t += 0.25
            out.append(self.g.picture(self.proc, floor_picture(int(self.t * 4), **k), tag, self.t))
        return out

    def test_double_distances_are_dropped_at_once_and_stop_the_rover(self):
        self.assertEqual(set(self.look(10)), {""})
        r = self.look(5, scale=2.0)
        self.assertTrue(all(r))                                                        # the first wrong picture is not used either
        self.assertEqual(self.g.state[0], "hold")
        self.assertIn("2.0 x", self.g.state[1])
        self.assertEqual(self.look(5)[-1], "")                                         # right again: used again

    def test_double_distances_on_a_slope(self):
        self.look(10)
        self.look(4, pitch=8.0)
        self.assertEqual(set(self.look(6, pitch=5.0)), {""})                           # nose up on a hill: the floor is tilted, not wrong
        self.assertTrue(all(self.look(5, pitch=5.0, scale=2.0)))
        self.assertIn("2.0 x", self.g.wrong)

    def test_other_factors(self):
        for k in (0.5, 1.6, 3.3):
            self.setUp()
            self.look(10)
            self.look(5, scale=k)
            self.assertIn(f"{k:.1f} x", self.g.wrong, k)

    def test_rocks_slopes_and_a_tilted_mount_are_no_alarm(self):
        self.look(10)
        for k in (dict(rock=(40, 90, 0.9)), dict(rock=(0, 120, 0.7)), dict(slope=8.0), dict(slope=-8.0), dict(slope=15.0), dict(pitch=9.0), dict(z=0.66), dict(noise=0.012)):
            self.assertEqual(set(self.look(6, **k)), {""}, k)

    def test_from_the_start_on_a_tag_decides_between_wrong_distances_and_a_wrong_mount_height(self):
        for tag, scale, z, bad, note in (({"n": 20, "ratio": 0.5}, 2.0, 0.6, True, False), ({"n": 20, "ratio": 1.0}, 1.0, 1.0, False, False), ({"n": 0}, 2.0, 0.6, False, True)):
            self.setUp()
            self.look(8, tag=tag, scale=scale, z=z)
            self.assertEqual((bool(self.g.wrong), bool(self.g.z_note)), (bad, note), tag)

    def test_noise(self):
        self.look(10)
        self.assertEqual(set(self.look(8, noise=0.012)), {""})                         # RealSense on the rover: about 0.003
        self.look(5, noise=0.15)
        self.assertIn("noise", self.g.state[1])
        self.assertEqual(self.look(5)[-1], "")


class OnAHill(unittest.TestCase):
    """Webots easy3, 2026-12-25: on a 0.18 m hill the floor ahead was 0.82 m below the camera instead of 0.60 (1.4 x). The rover stood there for good."""

    def setUp(self):
        self.cfg = load_config(profile="webots", stage=6, overrides=MOUNT)
        self.proc, self.g, self.t, self.x = DepthProcessor(self.cfg), SensorGuard(self.cfg), 0.0, 2.0
        self.seen, self.seen_x = (0.0, 0.0), self.x
        self.hill = Terrain([{"type": "hill", "x": 4.6, "y": 2.5, "yaw_deg": 90, "height": 0.2, "angle_deg": 9, "top_m": 0.5, "width_m": 1.0, "side_deg": 9}], jitter=False)
        self.flat, self.rng = Terrain([], jitter=False), np.random.default_rng(0)

    def shot(self, ground, scale):
        w, h, f = 160, 96, 110.0
        front, back = float(ground.height(self.x + 0.3, 2.5)), float(ground.height(self.x - 0.3, 2.5))
        nose = math.atan2(front - back, 0.6)
        a = math.radians(12.0) - nose                                                   # camera 0.6 m over the wheels, 12 deg down
        u, v = np.meshgrid((np.arange(w) - w / 2) / f, (np.arange(h) - h / 2) / f)
        rays = np.stack([math.cos(a) - v * math.sin(a), -u, -math.sin(a) - v * math.cos(a)], -1).reshape(-1, 3)
        o = np.array([self.x - 0.6 * math.sin(nose), 2.5, (front + back) / 2 + 0.6 * math.cos(nose)])
        d = ground.raycast(o, rays).reshape(h, w).astype(float)
        d[~np.isfinite(d) | (d > 6.0)] = 0.0
        d = d * (1 + self.rng.normal(0, 0.006, d.shape))
        return DepthFrame(t=0.0, depth=(d * scale).astype(np.float32), fx=f, fy=f, cx=w / 2, cy=h / 2)

    def look(self, ground, scale=1.0, tag=None, sees=None):
        """sees: way the camera sees / way the wheels count, on level ground (None = no answer)"""
        self.t += 0.21
        if sees is not None:
            self.seen = (self.seen[0] + sees * (self.x - self.seen_x), self.seen[1] + self.x - self.seen_x)
        self.seen_x = self.x
        return self.g.picture(self.proc, self.shot(ground, scale), tag, self.t, (self.x, 2.5, 0.0), self.seen)

    def drive(self, to, ground, **k):
        """-> looks with a doubt, looks that hold the rover"""
        doubt = held = 0
        while self.x < to and not self.g.wrong:
            self.x += 0.021 if self.g.doubt else 0.05                                   # 0.1 m/s while in doubt, else 0.24
            self.look(ground, **k)
            doubt, held = doubt + bool(self.g.doubt), held + (self.g.state[0] == "hold")
        return doubt, held

    def test_over_a_hill_slowly_and_without_a_stop(self):
        doubt, held = self.drive(7.0, self.hill)
        self.assertEqual((held, self.g.wrong, self.g.doubt), (0, "", ""))
        self.assertGreater(doubt, 0)

    def test_standing_beside_a_hill_does_not_become_an_alarm(self):
        while not self.g.doubt:
            self.drive(self.x + 0.05, self.hill)
        self.assertEqual({self.look(self.hill) for _ in range(150)}, {""})              # half a minute at the same spot
        self.assertTrue(self.g.doubt)
        self.drive(7.0, self.hill)
        self.assertEqual((self.g.wrong, self.g.doubt), ("", ""))

    def test_a_tag_settles_it(self):
        for now, wrong in ((1.0, False), (0.5, True)):
            self.setUp()
            self.drive(3.0, self.flat)
            self.x += 0.8                                                               # pictures missing meanwhile: nobody saw the distances jump
            self.t += 3.0
            for _ in range(4):
                self.look(self.flat, scale=2.0, tag={"n": 20, "ratio": 1.0, "now_n": 5, "now": now})
            self.assertEqual((bool(self.g.wrong), self.g.doubt), (wrong, ""), now)

    def test_a_scale_error_nobody_saw_coming_is_found_within_two_metres(self):
        for scale in (0.5, 1.6, 2.0):
            self.setUp()
            self.drive(3.0, self.flat)
            self.x += 0.8
            self.t += 3.0
            x0 = self.x
            self.drive(8.0, self.flat, scale=scale)
            self.assertTrue(self.g.wrong, scale)
            self.assertLess(self.x - x0, 2.3)

    def test_the_motion_the_camera_sees_finds_it_within_half_a_metre(self):
        for scale, slip in ((1.5, 0.84), (1.6, 1.0)):                                   # (the wheels count up to 1 / 0.84 too much: normal slip)
            self.setUp()
            self.drive(3.0, self.flat, sees=slip)
            self.x += 0.8
            self.t += 3.0
            x0 = self.x
            self.drive(8.0, self.flat, scale=scale, sees=slip * scale)
            self.assertTrue(self.g.wrong, scale)
            self.assertLess(self.x - x0, 0.6)

    def test_on_a_hill_the_motion_the_camera_sees_is_no_alarm(self):
        for sees in (0.8, 1.0, 1.15):
            self.setUp()
            _, held = self.drive(7.0, self.hill, sees=sees)
            self.assertEqual((held, self.g.wrong, self.g.doubt), (0, "", ""), sees)

    def test_a_scale_error_that_is_seen_coming_stops_at_once(self):
        self.drive(3.0, self.flat)
        x0 = self.x
        self.drive(8.0, self.flat, scale=1.6)
        self.assertEqual(self.g.state[0], "hold")
        self.assertLess(self.x - x0, 0.2)


class DoubleCounts(unittest.TestCase):
    def setUp(self):
        self.g = SensorGuard(load_config(profile="webots", stage=6))

    def drive(self, secs, v=0.3, w=0.0, k=1.0, real=1.0, skid=1.2):
        """k: the counts are wrong by this factor; real: the rover really drives this much faster than told. -> distance counted too much and not taken back."""
        rest = 0.0
        for _ in range(int(secs / 0.05)):
            ds, dyaw = v * real * 0.05, w * real * 0.05
            back = self.g.encoder_scale(ds * k, dyaw * skid * k, v, w, dyaw, 0.05)
            rest += ds * k / self.g.enc_k - ds - back
        return rest

    def test_double_counts_are_found_within_a_metre_and_taken_back(self):
        for real in (1.0, 2.3):                                                         # 2.3 x the commanded speed: the real rover, 2026-12-22
            self.setUp()
            self.drive(3, v=0, w=0.8, real=real)
            self.drive(6, real=real)
            err = self.drive(2, k=2.0, real=real)
            self.assertAlmostEqual(self.g.enc_k, 2.0, delta=0.05)
            self.assertLess(abs(err), 0.1 * real)
            self.assertFalse(self.g.enc_sure)
            self.drive(2, v=0, w=0.8, k=2.0, real=real)
            self.assertTrue(self.g.enc_sure)
            self.drive(3, real=real)
            self.assertEqual(self.g.enc_k, 1.0)

    def test_a_rover_that_really_drives_faster_is_given_back_its_speed_at_the_next_turn(self):
        self.drive(3, v=0, w=0.8)
        self.drive(6)
        self.drive(2, real=2.0)
        self.assertGreater(self.g.enc_k, 1.5)
        self.drive(2, v=0, w=0.8)
        self.assertEqual(self.g.enc_k, 1.0)

    def test_slow_up_a_slope_then_flat_ground_is_no_jump(self):
        self.drive(3, v=0, w=0.8)
        self.drive(2)
        self.drive(8, real=0.5)
        self.drive(5)
        self.assertEqual(self.g.enc_k, 1.0)

    def test_healthy_wheels(self):
        rng = np.random.default_rng(4)
        for i in range(60):                                                             # another speed for every command (dead band), slower uphill, stuck, faster downhill
            v = float(rng.choice([0.1, 0.15, 0.3]))
            self.drive(2.5, v=v, real={0.1: 0.5, 0.15: 1.2, 0.3: 2.3}[v] * float(rng.choice([0.1, 0.7, 1.0, 1.0, 1.0, 1.25])))
            self.drive(1.5, v=0, w=float(rng.choice([-0.8, 0.8])), skid=1.2 * float(rng.uniform(0.9, 1.1)))
            self.assertEqual(self.g.enc_k, 1.0, i)

    def test_slip_alone_is_no_double_count(self):
        """Webots easy3 with rover errors, 2026-12-25: told -1.2 rad/s, the wheels did it, the rover turned with -0.54 on a hill: "1.8 x", later 2.7 x and 2.1 x."""
        self.drive(3, v=0, w=-1.2)
        self.drive(6)
        for real, skid in ((0.45, 2.3), (0.3, 3.4), (0.4, 2.6)):
            self.drive(6, v=0, w=-1.2, real=real, skid=skid)
            self.assertEqual(self.g.enc_k, 1.0, real)
            self.drive(3)
            self.assertEqual(self.g.enc_k, 1.0, real)

    def test_standing_wheels_are_no_reference(self):
        """Same run, t = 486 s: reversing after a stalled wheel, "2680206.9 x"."""
        self.drive(3, v=0, w=0.8)
        self.drive(12, v=-0.16, real=1e-6)
        for real in (0.5, 1.0):
            self.drive(4, v=-0.16, real=real)
            self.assertEqual(self.g.enc_k, 1.0, real)
        self.drive(12, v=-0.16)
        self.drive(3, v=-0.16, k=2.0)                                                   # a real one is still found afterwards
        self.assertAlmostEqual(self.g.enc_k, 2.0, delta=0.1)

    def test_an_impossible_factor_is_not_used(self):
        self.drive(3, v=0, w=0.8)
        self.drive(6)
        self.drive(3, k=50.0)
        self.assertEqual(self.g.enc_k, 1.0)


class InTheCore(IsolatedTest):
    """A tour in the simulator: the wrong pictures reach nobody, the rover stands, and it drives on when they are right again."""

    def test_double_distances_stop_the_rover_and_are_not_used(self):
        cfg = load_config(profile="webots", stage=6, overrides={"features": {"lidar": False, "depth": True}, "depth": {"enabled": True}, "yolo": {"enabled": False}})
        io, core, said, moved = SimIO(cfg, seed=1), AutonomyCore(cfg), [], [0.0, 0.0, 0.0]
        ev0 = core._event
        core._event = lambda msg, level="INFO", cat="", *a, **k: (said.append((io.sim.t, level, str(msg))), ev0(msg, level, cat, *a, **k))[1]
        core.start(0.0)
        for _ in range(int(40 / 0.05)):
            x, y = io.sim.x, io.sim.y
            io.advance(0.05)
            f, t = io.read_frame(), io.sim.t
            if f.depth is not None and 15.0 <= t < 25.0:
                f.depth = dataclasses.replace(f.depth, depth=f.depth.depth * 2.0)
            io.apply(core.step(f))
            if 17.0 < t < 25.0:
                moved[1] += math.hypot(io.sim.x - x, io.sim.y - y)
                self.assertEqual(core.guard.state[0], "hold")
            elif t > 27.0:
                moved[2] += math.hypot(io.sim.x - x, io.sim.y - y)
        self.assertEqual([s for s in said if "distances" in s[2] and not 15.0 <= s[0] < 17.0 and s[0] < 15.0], [])
        self.assertTrue([s for s in said if "2.0 x the real ones" in s[2] and s[1] == "ERROR"])
        self.assertLess(moved[1], 0.03)
        self.assertEqual(core.guard.state[0], "")


if __name__ == "__main__":
    unittest.main()
