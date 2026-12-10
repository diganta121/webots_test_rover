"""Sensor noise of the SIMULATED devices (sim.noise.*) and of the fake motor board. Real sensors are never touched by this."""
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np  # noqa: E402

import tests  # noqa: F401,E402
from autonomy.config import load_config  # noqa: E402
from autonomy.encoders import EncoderHealth, EncoderOdometry  # noqa: E402
from autonomy.sim.kinsim import SimIO  # noqa: E402
from autonomy.types import DriveCommand  # noqa: E402
from tests.fakes import FakeMotorV2Link  # noqa: E402


def sim(**noise):
    cfg = load_config(profile="webots", stage=6)
    cfg["sim"]["noise"].update(noise)
    return SimIO(cfg, seed=3), cfg


class SimNoiseTests(unittest.TestCase):
    def test_every_noise_key_has_a_default(self):
        n = load_config(profile="webots", stage=6)["sim"]["noise"]
        for k in ("enc_sigma_rad", "enc_cpr", "lidar_range_sigma_m", "lidar_dropout", "imu_gyro_sigma", "imu_acc_sigma", "camera_px_sigma", "depth_sigma_m"):
            self.assertIn(k, n)
        self.assertGreater(n["enc_sigma_rad"], 0.0)

    def test_encoder_reads_jitter_but_the_true_wheels_stay_exact(self):
        io, _ = sim(enc_sigma_rad=0.01, enc_cpr=0)
        w = np.array([io._noisy_wheels()[1] for _ in range(400)])
        self.assertTrue(np.allclose(w.mean(0), io.sim.wheel, atol=0.003))
        self.assertAlmostEqual(float(w.std(0).mean()), 0.01, delta=0.003)
        self.assertEqual(io.sim.wheel, [0.0] * 4)

    def test_zero_noise_is_exact(self):
        io, _ = sim(enc_sigma_rad=0.0, enc_cpr=0)
        io.sim.wheel = [1.0, 2.0, 3.0, 4.0]
        self.assertEqual(io._noisy_wheels()[1], (1.0, 2.0, 3.0, 4.0))

    def test_encoder_counts_are_quantised(self):
        io, _ = sim(enc_sigma_rad=0.0, enc_cpr=100)
        io.sim.wheel = [0.5] * 4
        q = 2 * math.pi / 100
        for a in io._noisy_wheels()[1]:
            self.assertAlmostEqual(a / q, round(a / q), places=6)
        self.assertLess(abs(io._noisy_wheels()[1][0] - 0.5), q / 2 + 1e-9)

    def test_lidar_dropout_removes_beams(self):
        a, _ = sim(lidar_dropout=0.0)
        b, _ = sim(lidar_dropout=0.4)
        na, nb = len(a.sim.lidar_scan().xy), len(b.sim.lidar_scan().xy)
        self.assertLess(nb, 0.8 * na)

    def test_noisy_encoders_still_give_odometry_within_three_percent(self):
        io, cfg = sim(enc_sigma_rad=0.01, enc_cpr=0)
        odo, health = EncoderOdometry(cfg), EncoderHealth(cfg)
        s, dt = 0.0, 0.02
        for _ in range(250):
            io.sim.step(dt, DriveCommand(v=0.2, w=0.0))
            pos = io._noisy_wheels()[1]
            if odo.update(health.ingest(pos), dt):
                s += odo.ds
        true = math.hypot(io.sim.x - io.sim.start_xy[0], io.sim.y - io.sim.start_xy[1]) if hasattr(io.sim, "start_xy") else None
        r = cfg["robot"]["wheel_radius_m"]
        exact = sum(io.sim.wheel) / 4 * r
        self.assertLess(abs(s - exact) / max(exact, 1e-6), 0.03, (s, exact, true))


class FakeBoardNoiseTests(unittest.TestCase):
    def test_default_fake_is_noise_free_and_noisy_fake_is_seeded(self):
        a, b, c = (FakeMotorV2Link(noise_counts=n, seed=s) for n, s in ((0.0, 1), (3.0, 1), (3.0, 1)))
        for l in (a, b, c):
            l.angle = [1.0] * 4
        self.assertEqual(len(set(a.counts())), 1)
        self.assertEqual(b.counts(), c.counts())                      # same seed, same noise
        self.assertGreater(len(set(b.counts())), 1)

    def test_reboot_restarts_counters(self):
        l = FakeMotorV2Link(boot_counts=500)
        l.angle = [2.0] * 4
        l.reboot()
        self.assertEqual(l.counts(), [0] * 4)

    def test_dropped_lines_are_not_emitted(self):
        l = FakeMotorV2Link(drop_prob=1.0)
        l._push_enc(time.time())
        self.assertEqual(len(l.out_q), 0)


if __name__ == "__main__":
    unittest.main()
