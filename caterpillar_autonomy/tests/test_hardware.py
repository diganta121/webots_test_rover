import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from adapters.hardware import HardwareIO, MotorEsp32, _link_failure_message
from autonomy.config import load_config
from autonomy.types import DriveCommand
from tests.fakes import FakeMotorLink


def make():
    cfg = load_config(profile="hardware", stage=1)
    link = FakeMotorLink().start()
    m = MotorEsp32(link, cfg)
    io = HardwareIO(cfg)
    io.motor = m
    return cfg, link, m, io


class LinkErrorTests(unittest.TestCase):
    def test_access_denied_explains_how_to_release_serial_port(self):
        error = RuntimeError(
            "could not open port 'COM21': PermissionError(13, 'Access is denied.')"
        )
        message = _link_failure_message("LiDAR", "COM21", error)
        self.assertIn("port is in use or access was denied", message)
        self.assertIn("Close any serial monitor or other rover process", message)
        self.assertIn("COM21", message)

    def test_other_link_errors_keep_the_original_detail(self):
        error = RuntimeError("device not found")
        self.assertEqual(
            _link_failure_message("LiDAR", "COM21", error),
            "LiDAR link failed: RuntimeError('device not found')",
        )


class MixerTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.link, self.m, self.io = make()

    def tearDown(self):
        self.m._run = False
        self.link.close()

    def test_forward_equal_and_above_deadband(self):
        l, r = self.io.mix(DriveCommand(v=0.10, w=0.0))
        self.assertEqual(l, r)
        self.assertGreaterEqual(l, self.cfg["hardware"]["pwm_min"])

    def test_ccw_turn_right_side_faster(self):
        l, r = self.io.mix(DriveCommand(v=0.0, w=0.3))
        self.assertLess(l, 0)
        self.assertGreater(r, 0)

    def test_swap_sides_turns_the_other_way(self):
        self.cfg["hardware"]["swap_sides"] = True
        l, r = self.io.mix(DriveCommand(v=0.0, w=0.3))
        self.assertGreater(l, 0)
        self.assertLess(r, 0)

    def test_invert_turn_only_affects_steering(self):
        self.cfg["hardware"]["invert_turn"] = True
        l, r = self.io.mix(DriveCommand(v=0.1, w=0.0))
        self.assertEqual(l, r)
        l, r = self.io.mix(DriveCommand(v=0.0, w=0.3))
        self.assertGreater(l, 0)

    def test_invert_sides(self):
        self.cfg["hardware"]["invert_left"] = True
        l, r = self.io.mix(DriveCommand(v=0.1, w=0.0))
        self.assertLess(l, 0)
        self.assertGreater(r, 0)

    def test_search_turn_pwm_override_is_used_raw(self):
        l, r = self.io.mix(DriveCommand(v=0.0, w=0.35, pwm_override=95))
        self.assertEqual((l, r), (-95, 95))
        l, r = self.io.mix(DriveCommand(v=0.0, w=-0.35, pwm_override=95))
        self.assertEqual((l, r), (95, -95))

    def test_tiny_command_is_zero_not_a_stall(self):
        l, r = self.io.mix(DriveCommand(v=0.001, w=0.0))
        self.assertEqual((l, r), (0, 0))


class MotorProtocolTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.link, self.m, self.io = make()

    def tearDown(self):
        self.m._run = False
        self.link.close()

    def test_handshake(self):
        self.assertTrue(self.m.handshake(1.5))
        self.assertTrue(self.m.link_ok)

    def test_drive_reaches_firmware_and_ramps_like_a_trapezoid(self):
        self.m.handshake(1.0)
        self.m.set_pwm(200, 200)
        t0 = time.time()
        vals = []
        while time.time() - t0 < 0.9:
            self.m.set_pwm(200, 200)
            time.sleep(0.05)
            vals.append(self.m.sent[0])
        self.assertEqual(vals[-1], 200)
        self.assertTrue(all(b >= a for a, b in zip(vals, vals[1:])), vals)     # monotone ramp up
        self.assertGreater(len(set(vals)), 3)                                  # actually ramped, not a step
        self.assertGreaterEqual(vals[0], self.cfg["hardware"]["pwm_min"])      # jumped over the motor deadband

    def test_ramp_down_is_steeper_than_up(self):
        self.m.handshake(1.0)
        for _ in range(25):
            self.m.set_pwm(200, 200)
            time.sleep(0.04)
        t0 = time.time()
        self.m.set_pwm(0, 0)
        while self.m.sent != (0, 0) and time.time() - t0 < 2:
            self.m.set_pwm(0, 0)
            time.sleep(0.01)
        self.assertLess(time.time() - t0, 0.35)

    def test_host_deadman_zeroes_motors_when_commands_stop(self):
        self.m.handshake(1.0)
        for _ in range(15):
            self.m.set_pwm(150, 150)
            time.sleep(0.05)
        self.assertNotEqual(self.m.sent, (0, 0))
        t0 = time.time()
        while self.m.sent != (0, 0) and time.time() - t0 < 1.5:
            time.sleep(0.02)
        self.assertLess(time.time() - t0, 0.7)
        time.sleep(0.5)
        self.assertEqual(self.link.applied, (0, 0))

    def test_manual_override_flag_follows_ch5(self):
        self.m.handshake(1.0)
        time.sleep(0.3)
        self.assertFalse(self.m.manual)
        self.link.ch5 = 1800
        time.sleep(0.3)
        self.assertTrue(self.m.manual)
        fr = self.io.read_frame()
        self.assertTrue(fr.manual)

    def test_no_receiver_means_autonomy_allowed(self):
        self.m.handshake(1.0)
        self.link.rc_valid = False
        time.sleep(0.3)
        self.assertFalse(self.m.manual)
        self.assertFalse(self.m.rc_valid)

    def test_silent_board_drops_link_ok(self):
        self.m.handshake(1.0)
        self.link._stop = True
        time.sleep(0.8)
        self.assertFalse(self.m.link_ok)


if __name__ == "__main__":
    unittest.main()
