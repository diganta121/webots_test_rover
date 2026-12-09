"""RPLIDAR protocol: parser on synthetic bytes, the stream -> LidarScan (mount transform), the device against a fake serial port."""
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
import numpy as np
from adapters.hardware import HardwareIO, make_lidar_stream
from autonomy import rplidar as rp
from autonomy.config import load_config


def descriptor(length, mode, typ):
    return bytes((0xA5, 0x5A)) + (length | (mode << 30)).to_bytes(4, "little") + bytes((typ,))


def revolution(n=360, dist=1000.0, start_rev=True):
    return b"".join(rp.encode_scan_node(start_rev and i == 0, 40, i * 360.0 / n, dist) for i in range(n))


class ParserTests(unittest.TestCase):
    def test_requests(self):
        self.assertEqual(rp.build_request(rp.CMD_SCAN), b"\xa5\x20")
        self.assertEqual(rp.request_scan(True), b"\xa5\x82\x05\x00\x00\x00\x00\x00\x22")
        # A2 / A3 motor PWM is 0xF0 (SET_MOTOR_PWM); 0xA8 is the HQ speed command of the newer models
        self.assertEqual(rp.request_motor_pwm(600), bytes((0xA5, 0xF0, 2, 0x58, 0x02, 0xA5 ^ 0xF0 ^ 2 ^ 0x58 ^ 0x02)))

    def test_scan_node_roundtrip_and_check_bits(self):
        b = rp.encode_scan_node(True, 47, 123.5, 2345.25)
        s, q, a, d = rp.decode_scan_node(b)
        self.assertEqual((s, q, a, d), (True, 47, 123.5, 2345.25))
        self.assertIsNone(rp.decode_scan_node(bytes((b[0] | 3,)) + b[1:]))          # S and !S equal
        self.assertIsNone(rp.decode_scan_node(b[:1] + bytes((b[1] & 0xFE,)) + b[2:]))  # C bit clear

    def test_stream_split_into_odd_chunks_and_garbage_before_the_descriptor(self):
        data = b"\x01\x02\xa5" + descriptor(5, 1, 0x81) + revolution(100) + revolution(100, start_rev=True)
        p, pts = rp.RPLidarParser(), []
        for i in range(0, len(data), 7):
            pts += [e for e in p.feed(data[i:i + 7]) if e[0] == "point"]
        self.assertEqual(len(pts), 200)
        self.assertEqual(sum(e[1] for e in pts), 2)
        self.assertAlmostEqual(pts[50][2], 180.0)
        self.assertGreater(p.bad_bytes, 0)

    def test_lost_byte_resyncs(self):
        data = descriptor(5, 1, 0x81) + revolution(50)
        cut = data[:7 + 5 * 10] + data[7 + 5 * 10 + 2:]                             # two bytes lost mid-stream
        pts = [e for e in rp.RPLidarParser().feed(cut) if e[0] == "point"]
        self.assertGreaterEqual(len(pts), 38)
        self.assertTrue(all(0 <= e[2] < 360 for e in pts))

    def test_info_and_health(self):
        info = bytes((0x18, 0x1D, 0x01, 0x07)) + bytes(range(16))
        ev = rp.RPLidarParser().feed(descriptor(20, 0, 4) + info + descriptor(3, 0, 6) + bytes((0, 0, 0)))
        self.assertEqual(ev[0][0], "info")
        self.assertEqual(ev[0][1]["model"], 0x18)
        self.assertEqual(ev[0][1]["firmware"], "1.29")
        self.assertEqual(ev[1], ("health", "good", 0))

    def test_express_packets_roundtrip_with_the_own_encoder(self):
        meas = [(500.0 + k, (k % 7 - 3) / 8.0) for k in range(32)]
        pk = rp.encode_express_packet(10.0, True, meas)
        self.assertEqual(len(pk), 84)
        st, rev, got = rp.parse_express_packet(pk)
        self.assertEqual((st, rev), (10.0, True))
        self.assertEqual(got, meas)
        bad = bytearray(pk)
        bad[10] ^= 1
        self.assertIsNone(rp.parse_express_packet(bytes(bad)))
        p = rp.RPLidarParser()
        ev = p.feed(descriptor(84, 1, 0x82) + pk + rp.encode_express_packet(42.0, False, meas))
        pts = [e for e in ev if e[0] == "point"]
        self.assertEqual(len(pts), 32)                                              # a packet is emitted when the next one gives the angle step
        self.assertTrue(pts[0][1])
        self.assertAlmostEqual(pts[1][2] - pts[0][2], 1.0 + (meas[0][1] - meas[1][1]), places=3)


class StreamTests(unittest.TestCase):
    def test_revolutions_become_lidar_scans_with_the_mount_transform(self):
        cfg = load_config(profile="hardware", stage=5)
        cfg["lidar"].update(kind="rplidar", x_m=0.1, y_m=0.0, yaw_deg=90.0, mirror=False)
        st = make_lidar_stream(cfg)
        self.assertIsInstance(st, rp.RPLidarStream)
        data = descriptor(5, 1, 0x81) + revolution(360, 1000.0) + revolution(360, 1000.0) + rp.encode_scan_node(True, 40, 0.0, 1000.0)
        for i in range(0, len(data), 512):
            st.feed_bytes(data[i:i + 512], now=1.0 + i * 1e-5)
        sc = st.take_scan()
        self.assertIsNotNone(sc)
        self.assertEqual(sc.n_raw, 360)
        i0 = int(np.argmin(np.abs(sc.frac)))                                       # sensor angle 0 + yaw 90 -> +y, plus x offset
        self.assertAlmostEqual(sc.xy[i0][0], 0.1, places=2)
        self.assertAlmostEqual(sc.xy[i0][1], 1.0, places=2)
        self.assertAlmostEqual(float(np.hypot(sc.xy[:, 0] - 0.1, sc.xy[:, 1]).mean()), 1.0, places=2)
        self.assertGreater(sc.t, 1.0)
        self.assertIsNone(st.take_scan())

    def test_zero_distance_points_are_dropped(self):
        cfg = load_config(profile="hardware", stage=5)
        st = rp.RPLidarStream(cfg)
        pts = b"".join(rp.encode_scan_node(i == 0, 0, i, 0.0 if i % 2 else 800.0) for i in range(60))
        st.feed_bytes(descriptor(5, 1, 0x81) + pts + rp.encode_scan_node(True, 40, 0.0, 800.0), now=1.0)
        self.assertEqual(st.take_scan().n_raw, 30)


class ExtraParserTests(unittest.TestCase):
    def test_bad_express_checksum_counts_a_bad_packet_and_the_stream_goes_on(self):
        meas = [(600.0, 0.0)] * 32
        good1 = rp.encode_express_packet(10.0, True, meas)
        bad = bytearray(rp.encode_express_packet(20.0, False, meas))
        bad[30] ^= 0x10                                                             # payload byte flipped: checksum fails
        p = rp.RPLidarParser()
        ev = p.feed(descriptor(84, 1, 0x82) + good1 + bytes(bad) + rp.encode_express_packet(30.0, False, meas)
                    + rp.encode_express_packet(40.0, False, meas))
        self.assertGreaterEqual(p.bad_packets, 1)
        self.assertGreater(len([e for e in ev if e[0] == "point"]), 0)

    def test_express_packet_split_across_reads_waits_for_the_rest(self):
        meas = [(700.0, 0.0)] * 32
        pk = rp.encode_express_packet(5.0, True, meas) + rp.encode_express_packet(6.0, False, meas)
        p = rp.RPLidarParser()
        self.assertEqual(p.feed(descriptor(84, 1, 0x82) + pk[:40]), [])
        self.assertEqual(p.feed(pk[40:84]), [])                                     # the first packet alone gives no points yet
        self.assertEqual(len([e for e in p.feed(pk[84:]) if e[0] == "point"]), 32)


class FakeSerial:
    def __init__(self, port, baud):
        self.port, self.baud, self.written, self.dtr, self.closed = port, baud, [], True, False
        self.out = bytearray()
        self.t0 = time.time()

    @property
    def in_waiting(self):
        return len(self.out)

    def read(self, n=1):
        d = bytes(self.out[:n])
        del self.out[:n]
        return d

    def write(self, data):
        self.written.append(bytes(data))
        if data == rp.build_request(rp.CMD_GET_INFO):
            self.out += descriptor(20, 0, 4) + bytes((0x18, 0x1D, 1, 7)) + bytes(16)
        elif data == rp.build_request(rp.CMD_GET_HEALTH):
            self.out += descriptor(3, 0, 6) + bytes(3)
        elif data == rp.build_request(rp.CMD_SCAN):
            self.out += descriptor(5, 1, 0x81) + revolution(360) * 3 + rp.encode_scan_node(True, 40, 0.0, 1000.0)

    def close(self):
        self.closed = True


class ProbeAndHealthTests(unittest.TestCase):
    def test_probe_never_writes_to_a_text_speaking_board(self):
        class SensorEsp32(FakeSerial):
            def __init__(self, port, baud):
                super().__init__(port, baud)
                self.out += b"IMU,1,0.1,0.2,0.3\nP,1,2,3\nSTAT,ok\n" * 3
        ports = []
        ok = rp.RPLidarDevice.probe("COMX", 256000, opener=lambda p, b: ports.append(SensorEsp32(p, b)) or ports[-1])
        self.assertFalse(ok)
        self.assertEqual(ports[0].written, [])

    def test_probe_sends_only_get_info_to_a_silent_port(self):
        ports = []

        def opener(p, b):
            ports.append(FakeSerial(p, b))
            return ports[-1]
        self.assertTrue(rp.RPLidarDevice.probe("COMX", 256000, opener=opener))
        self.assertEqual(ports[0].written, [rp.build_request(rp.CMD_GET_INFO)])

    def test_probe_stops_a_lidar_left_spinning_then_asks_for_info(self):
        class Spinning(FakeSerial):
            def __init__(self, port, baud):
                super().__init__(port, baud)
                self.out += descriptor(5, 1, 0x81) + revolution(90)                  # binary stream left over from an earlier run
                self.stopped = False

            def write(self, data):
                if data == rp.build_request(rp.CMD_STOP):
                    self.stopped = True
                    self.out.clear()
                    return
                super().write(data)
        ports = []
        ok = rp.RPLidarDevice.probe("COMX", 256000, opener=lambda p, b: ports.append(Spinning(p, b)) or ports[-1])
        self.assertTrue(ok)
        self.assertTrue(ports[0].stopped)

    def test_probe_of_a_silent_port_returns_after_its_timeout(self):
        class Silent(FakeSerial):
            def write(self, data):
                self.written.append(data)
        t0 = time.monotonic()
        self.assertFalse(rp.RPLidarDevice.probe("COMY", 256000, opener=Silent, timeout=0.2))
        self.assertLess(time.monotonic() - t0, 1.5)

    def test_failed_start_closes_the_port_it_opened(self):
        class Broken(FakeSerial):
            def write(self, data):
                raise OSError("device gone")
        cfg = load_config(profile="hardware", stage=5)
        cfg["lidar"]["kind"] = "rplidar"
        ports = []
        dev = rp.RPLidarDevice(cfg, make_lidar_stream(cfg), "COMX", opener=lambda p, b: ports.append(Broken(p, b)) or ports[-1])
        with self.assertRaises(OSError):
            dev.start()
        self.assertTrue(ports[0].closed)
        self.assertFalse(dev.alive)

    def test_cmd_motor_mode_sends_pwm_on_start_and_zero_on_close(self):
        cfg = load_config(profile="hardware", stage=5)
        cfg["lidar"]["kind"] = "rplidar"
        cfg["rplidar"]["motor"], cfg["rplidar"]["motor_pwm"] = "cmd", 600
        ports = []
        dev = rp.RPLidarDevice(cfg, make_lidar_stream(cfg), "COMX", opener=lambda p, b: ports.append(FakeSerial(p, b)) or ports[-1]).start()
        self.assertTrue(dev.health()["motor_on"])
        dev.close()
        self.assertIn(rp.request_motor_pwm(600), ports[0].written)
        self.assertIn(rp.request_motor_pwm(0), ports[0].written)
        self.assertFalse(dev.health()["motor_on"])

    def test_device_health_has_motor_rates_and_errors(self):
        cfg = load_config(profile="hardware", stage=5)
        cfg["lidar"]["kind"] = "rplidar"
        st = make_lidar_stream(cfg)
        dev = rp.RPLidarDevice(cfg, st, "COMX", opener=lambda p, b: FakeSerial(p, b)).start()
        try:
            t0 = time.time()
            while st.last_scan is None and time.time() - t0 < 2:
                time.sleep(0.02)
            running = st.health(None)["rplidar"]
        finally:
            dev.close()
        h = st.health(None)["rplidar"]
        self.assertTrue(running["alive"] and running["motor_on"])                   # while it runs: motor on, reader alive
        for key in ("port", "baud", "mode", "motor_on", "alive", "rx_bytes", "bad_bytes", "bad_packets", "points", "revolutions",
                    "info", "health", "error"):
            self.assertIn(key, h)
        self.assertEqual(h["port"], "COMX")
        self.assertFalse(h["motor_on"] or h["alive"])                               # closed at the end
        self.assertGreater(h["rx_bytes"], 0)
        self.assertGreater(h["points"], 0)
        self.assertEqual(h["info"]["model"], 0x18)


class DeviceTests(unittest.TestCase):
    def test_device_starts_the_motor_requests_a_scan_and_delivers_scans(self):
        cfg = load_config(profile="hardware", stage=5)
        cfg["lidar"]["kind"] = "rplidar"
        cfg["rplidar"]["motor"] = "dtr"                                             # this test checks the A1 DTR motor line
        st = make_lidar_stream(cfg)
        ports = []
        dev = rp.RPLidarDevice(cfg, st, "COMX", opener=lambda p, b: ports.append(FakeSerial(p, b)) or ports[-1]).start()
        try:
            t0 = time.time()
            while st.last_scan is None and time.time() - t0 < 2:
                time.sleep(0.02)
            self.assertIsNotNone(st.last_scan)
        finally:
            dev.close()
        s = ports[0]
        self.assertEqual(s.baud, cfg["rplidar"]["baud"])
        self.assertEqual(st.info["model"], 0x18)
        self.assertIn(rp.build_request(rp.CMD_SCAN), s.written)
        self.assertIn(rp.build_request(rp.CMD_STOP), s.written)
        self.assertTrue(s.closed)
        self.assertTrue(s.dtr)                                                      # motor off again (DTR high)

    def test_probe_recognises_an_rplidar_and_rejects_silence(self):
        class Silent(FakeSerial):
            def write(self, data):
                self.written.append(data)
        self.assertTrue(rp.RPLidarDevice.probe("COMX", 115200, opener=FakeSerial))
        self.assertFalse(rp.RPLidarDevice.probe("COMY", 115200, opener=Silent, timeout=0.1))

    def test_hardware_io_uses_the_rplidar_stream_when_configured(self):
        cfg = load_config(profile="hardware", stage=5)
        cfg["lidar"]["kind"] = "rplidar"
        self.assertIsInstance(HardwareIO(cfg).stream, rp.RPLidarStream)


class DtrCmdMotorTests(unittest.TestCase):
    """motor: dtr+cmd (A2M12 measured on the rover): DTR low AND SET_MOTOR_PWM. Events are logged in order with their times."""

    @staticmethod
    def _logged_port(events, fail_pwm=False):
        class Logged(FakeSerial):
            @property
            def dtr(self):
                return self._dtr

            @dtr.setter
            def dtr(self, value):
                self._dtr = value
                events.append(("dtr", value, time.monotonic()))

            def write(self, data):
                events.append(("write", bytes(data), time.monotonic()))
                if fail_pwm and bytes(data)[1:2] == bytes((rp.CMD_SET_MOTOR_PWM,)):
                    raise OSError("pwm write failed")
                super().write(data)
        return Logged

    def _cfg(self, spinup=0.3):
        cfg = load_config(profile="hardware", stage=5)
        cfg["lidar"]["kind"] = "rplidar"
        cfg["rplidar"]["spinup_s"] = spinup
        return cfg

    def test_dtr_low_then_pwm_then_spin_up_then_scan(self):
        events, ports = [], []
        cls = self._logged_port(events)
        cfg = self._cfg(spinup=0.3)
        self.assertEqual(cfg["rplidar"]["motor"], "dtr+cmd")
        dev = rp.RPLidarDevice(cfg, make_lidar_stream(cfg), "COMX", opener=lambda p, b: ports.append(cls(p, b)) or ports[-1]).start()
        dev.close()
        kinds = [(e[0], e[1]) for e in events]
        dtr_low = kinds.index(("dtr", False))
        pwm600 = ("write", rp.request_motor_pwm(600))
        self.assertIn(pwm600, kinds)
        self.assertLess(dtr_low, kinds.index(pwm600), "DTR must be low BEFORE the PWM command")
        scan_t = next(e[2] for e in events if e[0] == "write" and e[1] == rp.build_request(rp.CMD_SCAN))
        motor_t = events[dtr_low][2]
        self.assertGreaterEqual(scan_t - motor_t, 0.3 - 0.02, "the SCAN request must wait the spin-up")
        self.assertTrue(dev.health()["motor_on"] is False)

    def test_close_sends_pwm_zero_then_releases_dtr(self):
        events, ports = [], []
        cls = self._logged_port(events)
        cfg = self._cfg(spinup=0.0)
        dev = rp.RPLidarDevice(cfg, make_lidar_stream(cfg), "COMX", opener=lambda p, b: ports.append(cls(p, b)) or ports[-1]).start()
        dev.close()
        self.assertIn(("write", rp.request_motor_pwm(0)), [(e[0], e[1]) for e in events])
        self.assertEqual(events[-1][:2], ("dtr", True), "motor off: DTR high last")
        self.assertTrue(ports[0].closed)

    def test_failed_pwm_write_still_leaves_dtr_high_and_the_port_closed(self):
        events, ports = [], []
        cls = self._logged_port(events, fail_pwm=True)
        cfg = self._cfg(spinup=0.0)
        dev = rp.RPLidarDevice(cfg, make_lidar_stream(cfg), "COMX", opener=lambda p, b: ports.append(cls(p, b)) or ports[-1])
        with self.assertRaises(OSError):
            dev.start()
        self.assertEqual(events[-1][:2], ("dtr", True), "a failed start must not leave the motor running")
        self.assertTrue(ports[0].closed)
        self.assertFalse(dev.alive)


class HardwareDefaultsAndPortSearchTests(unittest.TestCase):
    def test_hardware_profile_defaults_to_the_a2m12(self):
        cfg = load_config(profile="hardware", stage=5)
        self.assertEqual(cfg["lidar"]["kind"], "rplidar")
        self.assertEqual(cfg["rplidar"]["baud"], 256000)
        self.assertEqual(cfg["rplidar"]["motor"], "dtr+cmd")
        self.assertTrue(cfg["lidar"]["mirror"])
        self.assertEqual(cfg["lidar"]["max_range_m"], 12.0)
        self.assertEqual(cfg["hardware"]["lidar_port"], "auto")

    def test_auto_port_search_skips_text_boards_and_the_motor_port(self):
        from unittest import mock
        cfg = load_config(profile="hardware", stage=5)
        cfg["lidar"]["kind"] = "rplidar"
        io = HardwareIO(cfg)
        fakes = {}

        class SensorEsp32(FakeSerial):
            def __init__(self, port, baud):
                super().__init__(port, baud)
                self.out += b"IMU,1,0.1,0.2,0.3\nP,1,2,3\nSTAT,ok\n" * 3

        def opener(port, baud):
            fakes[port] = SensorEsp32(port, baud) if port == "COM3" else FakeSerial(port, baud)
            return fakes[port]
        io.list_ports = lambda: ["COM3", "COM5", "COM7"]
        io.used = {"motor": "COM7"}                                                 # the motor board is already connected: never probed
        with mock.patch.object(rp.RPLidarDevice, "_open_pyserial", staticmethod(opener)):
            ok = io._connect_rplidar("auto")
        try:
            self.assertTrue(ok)
            self.assertEqual(io.used["sensor"], "COM5")
            self.assertEqual(fakes["COM3"].written, [])                             # the sensor ESP32 was only listened to
            self.assertNotIn("COM7", fakes)
        finally:
            io.sensor_link.close()

    def test_no_rplidar_on_any_port_reports_a_problem(self):
        from unittest import mock
        cfg = load_config(profile="hardware", stage=5)
        cfg["lidar"]["kind"] = "rplidar"
        io = HardwareIO(cfg)
        io.list_ports = lambda: ["COM3"]

        class Silent(FakeSerial):
            def write(self, data):
                self.written.append(data)
        with mock.patch.object(rp.RPLidarDevice, "_open_pyserial", staticmethod(lambda p, b: Silent(p, b))):
            self.assertFalse(io._connect_rplidar("auto"))
        self.assertTrue(any("no RPLIDAR" in p for p in io.problems))


if __name__ == "__main__":
    unittest.main()
