"""The motor ESP32 serial link comes back by itself (it used to stay dead until the program was restarted).

Everything runs against the fake firmware: no serial port. The link opener is a seam (`HardwareIO.motor_link_factory`)."""
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from adapters.hardware import HardwareIO  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from tests.fakes import FakeMotorV2Link  # noqa: E402

CPR = 2000.0


def cfg_for_test():
    cfg = load_config(profile="hardware", stage=3)
    cfg["encoders"]["counts_per_rev"] = CPR
    h = cfg["hardware"]
    h["motor_boot_s"] = 0.0                  # the real board needs ~1.6 s after the port opens; the fake does not
    h["motor_reconnect_s"] = 0.05
    h["motor_reconnect_max_s"] = 0.2
    return cfg


class ReconnectTests(unittest.TestCase):
    def setUp(self):
        self.cfg = cfg_for_test()
        self.links = []
        self.fail_opens = 0                  # the next N opens raise (cable out, port busy)
        self.open_times = []
        self.require_previous_closed = False
        self.io = HardwareIO(self.cfg, log=lambda *_: None)
        self.io.motor_link_factory = self._open
        self.assertTrue(self.io.connect_motor("COM_FAKE"))

    def tearDown(self):
        self.io.disconnect("motor")
        for link in self.links:
            link.close()

    def _open(self, port, baud):
        self.open_times.append(time.monotonic())
        if self.require_previous_closed and self.links and not self.links[-1]._test_closed:
            raise OSError("the previous handle still owns the port")
        if self.fail_opens > 0:
            self.fail_opens -= 1
            raise OSError("could not open port %s" % port)
        link = FakeMotorV2Link(cpr=CPR, max_rad_s=5.0).start()
        link._test_closed = False
        close = link.close
        def mark_closed():
            link._test_closed = True
            close()
        link.close = mark_closed
        self.links.append(link)
        return link

    def _wait(self, cond, secs=3.0):
        t0 = time.time()
        while time.time() - t0 < secs and not cond():
            self.io.supervise_motor()
            time.sleep(0.02)
        return cond()

    def _kill_link(self):
        self.links[-1].alive = False
        self.links[-1].error = "ClearCommError: device disconnected"

    def test_a_healthy_link_is_left_alone(self):
        for _ in range(10):
            self.io.supervise_motor()
            time.sleep(0.02)
        self.assertEqual(len(self.links), 1)
        self.assertEqual(self.io.health()["motor"]["reconnects"], 0)

    def test_dead_link_is_reopened_on_the_remembered_port_and_the_handshake_repeats(self):
        old = self.io.motor
        self._kill_link()
        self.assertTrue(self._wait(lambda: self.io.motor is not old and self.io.motor.link_ok))
        self.assertEqual(len(self.links), 2)
        self.assertEqual(self.io.used["motor"], "COM_FAKE")
        h = self.io.health()["motor"]
        self.assertEqual(h["reconnects"], 1)
        self.assertTrue(h["link_alive"])
        self.assertFalse(any(p.startswith("motor") for p in self.io.problems))

    def test_stale_rc_stream_reopens_live_reader_after_releasing_the_port(self):
        old = self.io.motor
        self.require_previous_closed = True
        # Keep generic ACK traffic flowing while hiding the periodic RC heartbeat.
        old.link.on_line = lambda _line: setattr(old, "tele_t", time.time())
        old.rc_t = time.time() - 3.0
        self.assertTrue(old.link.alive)
        self.assertFalse(old.link_ok)
        self.assertTrue(self._wait(lambda: self.io.motor is not old and self.io.motor.link_ok))
        self.assertTrue(old.link._test_closed)
        self.assertEqual(self.io.used["motor"], "COM_FAKE")
        self.assertEqual(self.io.health()["motor"]["reconnects"], 1)

    def test_reading_frames_is_enough_to_bring_the_link_back(self):
        """main_real and the ROS io_server only call read_frame(): nothing else has to drive the supervisor."""
        old = self.io.motor
        self._kill_link()
        t0 = time.time()
        while time.time() - t0 < 3.0 and not (self.io.motor is not old and self.io.motor.link_ok):
            self.io.read_frame()
            time.sleep(0.02)
        self.assertIsNot(self.io.motor, old)
        self.assertTrue(self.io.motor.link_ok)

    def test_encoders_are_requested_again_and_rebased_after_a_board_reset(self):
        self.assertTrue(self._wait(lambda: self.io.motor.enc_n > 3))
        self._kill_link()
        old = self.io.motor
        self.assertTrue(self._wait(lambda: self.io.motor is not old and self.io.motor.link_ok))
        self.assertIn("ENCRATE,%d" % self.cfg["encoders"]["rate_hz"], self.links[-1].cmds)
        self.assertTrue(self._wait(lambda: self.io.motor.enc_n > 3))
        f = self.io.read_frame()
        self.assertIsNotNone(f.wheels)
        self.assertEqual(f.aux["enc"]["state"], "ok")
        self.assertLess(abs(f.wheels[0]), 0.05)                 # a fresh baseline, not the old board's counts

    def test_reconnecting_never_adds_motion(self):
        self.assertTrue(self._wait(lambda: self.io.motor.link_ok))
        self.io.motor.set_pwm(200, 200)
        time.sleep(0.3)
        self._kill_link()
        old = self.io.motor
        self.assertTrue(self._wait(lambda: self.io.motor is not old and self.io.motor.link_ok))
        time.sleep(0.4)                                         # nobody commands the new link: it must only be told to stop
        driven = [c for c in self.links[-1].cmds if c.startswith("DRIVE,") and not c.endswith(",0,0")]
        self.assertEqual(driven, [])
        self.assertEqual(list(self.io.motor.sent), [0, 0])

    def test_failed_opens_back_off_report_a_problem_and_recover(self):
        old = self.io.motor
        self._kill_link()
        self.fail_opens = 3
        self.assertTrue(self._wait(lambda: any(p.startswith("motor link lost") for p in self.io.problems)))
        self.assertTrue(self._wait(lambda: self.io.motor is not old and self.io.motor.link_ok, secs=5.0))
        gaps = [b - a for a, b in zip(self.open_times[1:], self.open_times[2:])]
        self.assertGreaterEqual(len(gaps), 3)
        self.assertGreaterEqual(gaps[0], 0.04)                  # waits motor_reconnect_s between tries
        self.assertGreater(gaps[2], gaps[0])                    # and waits longer after each failure
        self.assertFalse(any(p.startswith("motor link lost") for p in self.io.problems))

    def test_nothing_to_reconnect_when_a_motor_was_never_connected(self):
        io = HardwareIO(self.cfg, log=lambda *_: None)
        io.motor_link_factory = self._open
        n = len(self.links)
        for _ in range(10):
            io.supervise_motor()
            time.sleep(0.02)
        self.assertEqual(len(self.links), n)
        self.assertIsNone(io.motor)

    def test_a_deliberate_disconnect_is_not_undone(self):
        self.io.disconnect("motor")
        n = len(self.links)
        for _ in range(10):
            self.io.supervise_motor()
            time.sleep(0.02)
        self.assertEqual(len(self.links), n)
        self.assertIsNone(self.io.motor)


if __name__ == "__main__":
    unittest.main()
