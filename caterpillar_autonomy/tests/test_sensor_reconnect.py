"""A stalled BNO055 stream on the Delta2C ESP32 is recovered without blocking read_frame()."""
import collections
import os
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps the real settings and data/ out of the tests)
from adapters.hardware import HardwareIO, LineLink, make_lidar_stream  # noqa: E402
from autonomy.config import load_config  # noqa: E402


IMU_LINE = "IMU,1000000,1,0,0,0,0,0,0,0,0,0,0,9.8,0,3,3,3,0"


class FakeSensorLink(LineLink):
    def __init__(self, name):
        super().__init__(name)
        self.incoming = collections.deque()
        self.incoming_lock = threading.Lock()
        self.commands = []

    def _open(self):
        pass

    def _read(self):
        with self.incoming_lock:
            return self.incoming.popleft() if self.incoming else b""

    def _write(self, data):
        for line in data.decode("ascii").splitlines():
            self.commands.append(line)
            if line == "HELLO,1":
                with self.incoming_lock:
                    self.incoming.extend((
                        b"HELLO_ACK,1,ESP32_SENSOR,1\n",
                        b"CAPS,lidar=1,imu=1,imu_mode=IMUPLUS,fw=1\n",
                        (IMU_LINE + "\n").encode("ascii"),
                    ))

    def _close(self):
        pass


class SensorReconnectTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="hardware", stage=2)
        self.cfg["lidar"]["kind"] = "delta2c"
        self.cfg["imu"]["source"] = "bno055"
        self.cfg["hardware"]["sensor_reconnect_s"] = 0.02
        self.cfg["hardware"]["sensor_reconnect_max_s"] = 0.1
        self.io = HardwareIO(self.cfg, log=lambda *_: None)
        self.links = []

        old = FakeSensorLink("sensor-old").start()
        self.links.append(old)
        self.io.sensor_link = old
        self.io._sensor_spec = "COM_SENSOR"
        self.io._sensor_connected_t = time.monotonic() - 12.0
        self.io.used["sensor"] = "COM_SENSOR"
        self.io.stream = make_lidar_stream(self.cfg)
        self.io.stream.caps = {"imu": "1"}
        self.io.stream.last_rx = time.monotonic()   # LiDAR traffic is still live; only IMU has stalled.
        self.io.stream.imu_times.append(time.monotonic() - 12.0)
        old.on_line = lambda line: self.io.stream.feed_line(line)

        def open_sensor(spec, baud):
            self.assertEqual(spec, "COM_SENSOR")
            link = FakeSensorLink("sensor-reopened").start()
            self.links.append(link)
            return link

        self.io.sensor_link_factory = open_sensor

    def tearDown(self):
        self.io.disconnect("sensor")
        for link in self.links:
            link.close()

    def test_stale_bno_stream_reopens_same_sensor_port_and_resumes_imu(self):
        old = self.io.sensor_link
        self.io.supervise_sensor()
        self.assertTrue(self.io._sensor_lost_t is not None)

        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            self.io.supervise_sensor()
            times = self.io.stream.imu_times
            if self.io.sensor_link is not old and times and time.monotonic() - times[-1] < 1.0:
                break
            time.sleep(0.01)

        self.assertIsNot(self.io.sensor_link, old)
        self.assertTrue(self.io.sensor_link.alive)
        self.assertEqual(self.io.used["sensor"], "COM_SENSOR")
        self.assertEqual(self.io.sensor_reconnects, 1)
        self.assertEqual(list(self.io.stream.caps.items()), [("lidar", "1"), ("imu", "1"), ("imu_mode", "IMUPLUS"), ("fw", "1")])
        self.assertTrue(self.io.stream.imu_times)
        self.assertIsNone(self.io._sensor_lost_t)
        self.assertFalse(any(p.startswith("sensor link lost") for p in self.io.problems))

    def test_silent_sensor_stream_reopens_even_while_reader_thread_is_alive(self):
        old = self.io.sensor_link
        self.io.stream.last_rx = time.monotonic() - 10.0
        self.io.stream.imu_times.append(time.monotonic())  # isolate transport silence from an IMU-only dropout
        self.io.supervise_sensor()

        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            self.io.supervise_sensor()
            link = self.io.sensor_link
            if link is not None and link is not old and link.alive and self.io.sensor_reconnects:
                break
            time.sleep(0.01)

        self.assertIsNot(self.io.sensor_link, old)
        self.assertTrue(self.io.sensor_link.alive)
        self.assertEqual(self.io.sensor_reconnects, 1)

    def test_rplidar_profile_never_restarts_a_delta2c_sensor_link(self):
        self.cfg["lidar"]["kind"] = "rplidar"
        self.io.supervise_sensor()
        self.assertEqual(len(self.links), 1)
        self.assertEqual(self.io.sensor_reconnects, 0)


if __name__ == "__main__":
    unittest.main()
