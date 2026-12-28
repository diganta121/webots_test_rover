import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from adapters.hardware import HardwareIO, MotorEsp32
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


class PulseTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.link, self.m, self.io = make()
        self.m._run = False

    def tearDown(self):
        self.link.close()

    def test_on_then_off_and_every_motion_starts_on(self):
        self.cfg["hardware"].update(pulse_on_s=0.08, pulse_off_s=0.12)
        off = [self.m._pulse_off(10.0 + 0.02 * i, True) for i in range(20)]
        self.assertEqual(off, ([False] * 4 + [True] * 6) * 2)
        self.assertFalse(self.m._pulse_off(11.0, False))
        self.assertFalse(self.m._pulse_off(11.15, True))

    def test_off_by_default(self):
        self.assertFalse(any(self.m._pulse_off(10.0 + 0.02 * i, True) for i in range(20)))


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


class CameraRecoveryTests(unittest.TestCase):
    def test_a_stalled_webcam_is_reopened_until_it_delivers(self):
        from unittest import mock
        from adapters import hardware as hw

        class Cam(hw.Webcam):
            def __init__(self, stale):
                self.stale, self.closed, self.index = stale, False, 2

            def stalled(self, after_s, now=None):
                return self.stale

            def close(self):
                self.closed = True

        io = hw.HardwareIO.__new__(hw.HardwareIO)
        io.cfg, io.log, io.problems = {"camera": {"stall_reopen_s": 3.0}}, lambda *a: None, []
        io._problem, io._clear = lambda *a: None, lambda *a: None
        dead, good = Cam(True), Cam(False)
        io.cam, io._cam_wanted, io._cam_thread, io._cam_next = dead, True, None, 0.0
        with mock.patch.object(io, "_open_camera", side_effect=[None, good], create=True):
            io.supervise_camera()
            io._cam_thread.join(2.0)
            self.assertTrue(dead.closed)
            self.assertIs(io.cam, dead)                     # not back yet: try again later
            io._cam_next = 0.0
            io.supervise_camera()
            io._cam_thread.join(2.0)
        self.assertIs(io.cam, good)


if __name__ == "__main__":
    unittest.main()
