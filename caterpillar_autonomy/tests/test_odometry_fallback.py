"""Odometry watch (autonomy/odomwatch.py): source switches, honest drift noise, wheel slip in turns, pose jump, counts_per_rev proposal."""
import math
import unittest

from autonomy.odomwatch import CprProposer, OdomWatch


def cfg(**odo):
    base = dict(switch_debounce_s=0.5, honest_noise=True, drift_rel=dict(enc=0.0, imu=0.06, cmd=0.2), max_noise_mult=40.0,
                slip_min_w=0.2, slip_ratio=0.5, cpr_min_m=2.0)
    base.update(odo)
    return dict(odometry=base, ekf=dict(q_ds_rel=0.08), robot=dict(wheel_radius_m=0.0845))


class SourceTests(unittest.TestCase):
    def test_switch_is_debounced_and_reported_once(self):
        w = OdomWatch(cfg())
        self.assertIsNone(w.source(0.0, 0.05, "enc"))
        hits = [w.source(0.05 * i, 0.05, "imu") for i in range(1, 30)]
        self.assertEqual([h for h in hits if h], [("enc", "imu")])
        self.assertEqual(len(w.switches), 1)

    def test_flicker_is_not_a_switch(self):
        w = OdomWatch(cfg())
        w.source(0.0, 0.05, "enc")
        for i in range(40):
            self.assertIsNone(w.source(0.05 * i, 0.05, "imu" if i % 3 == 0 else "enc"))

    def test_fallback_line_only_when_not_wheels(self):
        w = OdomWatch(cfg())
        w.source(0.0, 0.05, "enc")
        self.assertIsNone(w.fallback_line())
        for i in range(30):
            w.source(0.05 * i, 0.05, "cmd")
        self.assertIn("commanded", w.fallback_line())


class HonestNoiseTests(unittest.TestCase):
    def test_cmd_noise_grows_with_distance_and_resets_at_a_fix(self):
        w = OdomWatch(cfg())
        first = w.noise_mult("cmd", 0.015, 3.0)
        for _ in range(300):
            last = w.noise_mult("cmd", 0.015, 3.0)
        self.assertGreater(last, first)
        self.assertLessEqual(last, 40.0)
        w.fix(10.0)
        self.assertEqual(w.dist_since_fix, 0.0)

    def test_wheels_with_zero_rate_keep_the_filter_noise(self):
        w = OdomWatch(cfg())
        self.assertEqual(w.noise_mult("enc", 0.015, 1.0), 1.0)

    def test_std_matches_rel_times_distance(self):
        """The variance added per step (q * noise * |ds|)^2 summed over the drive must reach (rel * D)^2."""
        w = OdomWatch(cfg())
        ds, var = 0.01, 0.0
        for _ in range(500):                                  # 5 m
            m = w.noise_mult("cmd", ds, 3.0)
            var += (0.08 * m * ds) ** 2
        self.assertGreater(math.sqrt(var), 0.5 * 0.2 * 5.0)

    def test_switched_off(self):
        w = OdomWatch(cfg(honest_noise=False))
        self.assertEqual(w.noise_mult("cmd", 0.015, 3.0), 3.0)


class SlipTests(unittest.TestCase):
    def test_slip_when_wheels_report_a_different_turn(self):
        w = OdomWatch(cfg())
        for _ in range(60):
            slip = w.slip_check(0.05, 0.03, 0.01, 0.5)
        self.assertTrue(slip)

    def test_no_slip_when_they_agree(self):
        w = OdomWatch(cfg())
        for _ in range(60):
            slip = w.slip_check(0.05, 0.01, 0.0105, 0.5)
        self.assertFalse(slip)

    def test_not_judged_when_driving_straight(self):
        w = OdomWatch(cfg())
        for _ in range(60):
            slip = w.slip_check(0.05, 0.03, 0.0, 0.0)
        self.assertFalse(slip)


class JumpAndCprTests(unittest.TestCase):
    def test_pose_jump(self):
        w = OdomWatch(cfg())
        self.assertEqual(w.pose_jump(0.0, (0.0, 0.0, 0.0)), 0.0)
        self.assertAlmostEqual(w.pose_jump(0.05, (0.3, 0.4, 0.0)), 0.5)

    def test_cpr_proposal_from_a_straight_drive(self):
        c = CprProposer(cfg())
        true_cpr = 4096.0
        per_m = true_cpr / (2 * math.pi * 0.0845)
        raw = [0, 0, 0, 0]
        for _ in range(300):                                   # 3 m at 1 cm per step
            raw = [x + int(per_m * 0.01) for x in raw]
            c.update(raw, 0.01, 0.0, 0.3)
        self.assertIsNotNone(c.value)
        self.assertAlmostEqual(c.value / true_cpr, 1.0, delta=0.05)

    def test_cpr_ignores_turns_and_dead_wheels(self):
        c = CprProposer(cfg())
        raw = [0, 0, 0, 0]
        for _ in range(300):
            raw = [raw[0] + 50, raw[1], raw[2], raw[3]]        # one live wheel only
            c.update(raw, 0.01, 0.0, 0.3)
        self.assertIsNone(c.value)
        c = CprProposer(cfg())
        raw = [0, 0, 0, 0]
        for _ in range(300):
            raw = [x + 50 for x in raw]
            c.update(raw, 0.01, 0.8, 0.3)                      # turning
        self.assertIsNone(c.value)


if __name__ == "__main__":
    unittest.main()
