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
from autonomy.types import DepthFrame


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
        self.cfg = load_config(profile="webots", stage=6)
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
