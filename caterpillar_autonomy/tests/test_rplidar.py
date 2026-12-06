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
        self.assertEqual(rp.request_motor_pwm(600), bytes((0xA5, 0xA8, 2, 0x58, 0x02, 0xA5 ^ 0xA8 ^ 2 ^ 0x58 ^ 0x02)))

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


class DeviceTests(unittest.TestCase):
    def test_device_starts_the_motor_requests_a_scan_and_delivers_scans(self):
        cfg = load_config(profile="hardware", stage=5)
        cfg["lidar"]["kind"] = "rplidar"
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
        self.assertEqual(s.baud, 115200)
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


if __name__ == "__main__":
    unittest.main()
