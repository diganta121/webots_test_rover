"""imu.source fused on the hardware adapter: both IMUs alive -> fused; one silent -> the other carries it and the problems list /
health say which; both silent -> no IMU sample, the heartbeat goes stale and the watchdog holds the rover. Per-IMU health lines
(alive, age, why) and the driver are in the health dict. No device is opened: the adapter is built without __init__ and fed fakes.
python -m unittest tests.test_imu_fused_health -v"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from adapters.hardware import HardwareIO
from adapters.realsense import rs_imu_mount
from autonomy.config import load_config
from autonomy.delta2c import Delta2CStream
from autonomy.types import ImuSample, SensorFrame
from autonomy.watchdog import Watchdog

RATE_HZ = 100.0


def sample(t, w, phase=0.0, R=None):
    """A gyro sample with a little deterministic noise: identical samples would be a FROZEN sensor to the fuser (correctly dropped)."""
    wn = w + 0.004 * math.sin(913.0 * t + phase)
    gyro = (0.0, 0.0, wn) if R is None else tuple(float(v) for v in R.T @ (0.0, 0.0, wn))       # R: sensor -> robot, the turn as THAT sensor feels it
    return ImuSample(t=t, q=(1.0, 0.0, 0.0, 0.0), gyro=gyro, acc=(0.0, 0.0, 9.80665), lin=(0.0, 0.0, 0.0), cal=(3, 3, 3, 0))


class FakeRealSense:
    """Only what the adapter reads: take_imu, imu_last_t, imu_alive, imu_status, imu_note."""

    def __init__(self):
        self.batch, self.imu_last_t, self.imu_note = [], None, ""

    def take_imu(self):
        b, self.batch = self.batch, []
        return b

    def imu_alive(self, now=None, max_age=0.5):
        return self.imu_last_t is not None and now is not None and now - self.imu_last_t < max_age

    ok, fps, decode_ms, actual, backend = True, 0.0, 0.0, None, None

    def imu_status(self):
        return dict(running=True, note=self.imu_note)

    def status(self):
        return dict(running=True)

    def diagnosis(self):
        return None


class FakeBnoStream(Delta2CStream):
    """The sensor board's stream (a real Delta2CStream, so health() works) with the IMU batch fed by the test."""

    def __init__(self, cfg):
        super().__init__(cfg)
        self.batch = []

    def take_imu_all(self):
        b, self.batch = self.batch, []
        return b


def make_hw(source="fused"):
    hw = object.__new__(HardwareIO)
    hw.cfg = load_config(profile="hardware", stage=2, overrides={"imu": {"source": source}})
    hw.cam = FakeRealSense()
    hw.stream = FakeBnoStream(hw.cfg)
    hw.bno = None
    hw.motor, hw.mech, hw.only, hw.used = None, None, None, {}
    hw.sensor_link, hw.imu_link = object(), None                 # the custom LiDAR + BNO055 ESP32 is connected
    hw.problems = []
    hw._imu_last, hw._imu_src = None, None
    hw._fusion_second = "bno055"
    return hw


class Feed:
    """Drive `_route_imu` at 100 Hz. Each source can be switched off (its samples are not produced) from a given time on."""

    def __init__(self, hw):
        self.hw, self.t = hw, 0.0
        self.R_rs = rs_imu_mount(hw.cfg)          # the RealSense looks 20 deg down (60c4338): fed as if it stood level, the two gyros really disagreed
        self.rs_on, self.bno_on = True, True
        self.frame = None

    def run(self, seconds):
        for _ in range(int(round(seconds * RATE_HZ))):
            self.t += 1.0 / RATE_HZ
            if self.rs_on:
                self.hw.cam.batch.append(sample(self.t, 0.2, phase=1.7, R=self.R_rs))
                self.hw.cam.imu_last_t = self.t
            if self.bno_on:
                self.hw.stream.batch.append(sample(self.t, 0.2))
                self.hw.stream.imu = self.hw.stream.batch[-1]
            self.frame = SensorFrame(t=self.t)
            self.hw._route_imu(self.frame)
        return self.frame


class FusedHealthTests(unittest.TestCase):
    def test_both_alive_is_fused_and_both_lines_are_alive(self):
        hw = make_hw()
        feed = Feed(hw)
        f = feed.run(2.0)
        self.assertIsNotNone(f.imu)
        self.assertEqual(f.aux["imu_src"], "fused")
        lines = hw._imu_lines(feed.t)
        self.assertEqual(sorted(lines), ["bno055", "realsense"])
        for name in lines:
            self.assertTrue(lines[name]["alive"], name)
            self.assertLess(lines[name]["age_s"], 0.05, name)
        self.assertEqual(hw._imu_driver(), "bno055")                               # primary = bno055
        self.assertEqual(hw._imu_problems(), [])
        self.assertEqual(hw.problems, [])

    def test_bno055_silent_falls_back_to_realsense_and_says_so(self):
        hw = make_hw()
        feed = Feed(hw)
        feed.run(1.0)
        feed.bno_on = False
        f = feed.run(1.0)
        self.assertIsNotNone(f.imu, "the D435i IMU must carry the heading")
        lines = hw._imu_lines(feed.t)
        self.assertFalse(lines["bno055"]["alive"])
        self.assertTrue(lines["realsense"]["alive"])
        self.assertEqual(lines["bno055"]["why"], "stale")
        self.assertEqual(hw._imu_driver(), "realsense")
        problems = hw._imu_problems()
        self.assertEqual(len(problems), 1)
        self.assertIn("bno055 not streaming", problems[0])
        self.assertIn("the other IMU carries", problems[0])
        self.assertTrue(any(p.startswith("IMU fusion: bno055 gyro dropped") for p in hw.problems))

    def test_realsense_silent_falls_back_to_bno055(self):
        hw = make_hw()
        feed = Feed(hw)
        feed.run(1.0)
        feed.rs_on = False
        f = feed.run(1.0)
        self.assertIsNotNone(f.imu)
        lines = hw._imu_lines(feed.t)
        self.assertFalse(lines["realsense"]["alive"])
        self.assertTrue(lines["bno055"]["alive"])
        self.assertEqual(hw._imu_driver(), "bno055")
        self.assertIn("realsense not streaming", hw._imu_problems()[0])

    def test_both_silent_gives_no_sample_and_a_stale_imu_heartbeat(self):
        hw = make_hw()
        feed = Feed(hw)
        feed.run(1.0)
        feed.rs_on = feed.bno_on = False
        f = feed.run(1.5)
        self.assertIsNone(f.imu, "no IMU sample once both are silent (the hold window is 0.2 s)")
        problems = hw._imu_problems()
        self.assertEqual(len(problems), 1)
        self.assertIn("both IMUs not streaming", problems[0])
        self.assertIn("holds", problems[0])
        beats = hw.heartbeats()
        self.assertGreater(beats["imu"], 1.0)
        crit, _ = Watchdog(hw.cfg).check({"imu": beats["imu"]})
        self.assertIn("imu", crit, "the watchdog must hold the rover while no IMU streams")

    def test_a_silent_imu_comes_back_by_itself(self):
        hw = make_hw()
        feed = Feed(hw)
        feed.run(1.0)
        feed.bno_on = False
        feed.run(1.0)
        feed.bno_on = True
        feed.run(0.5)
        lines = hw._imu_lines(feed.t)
        self.assertTrue(lines["bno055"]["alive"])
        self.assertEqual(hw._imu_problems(), [])
        self.assertTrue(any("bno055 gyro is back" in p for p in hw.problems))

    def test_never_started_fused_reports_both_lines_not_streaming(self):
        hw = make_hw()
        hw._fuser()                                                                  # built, no samples yet
        lines = hw._imu_lines(10.0)
        self.assertFalse(any(v["alive"] for v in lines.values()))
        self.assertTrue(all(v["why"] == "no samples yet" for v in lines.values()))
        self.assertIn("both IMUs not streaming", hw._imu_problems()[0])


def make_rplidar_hw(source="fused"):
    """An RPLIDAR on its own USB port: no board that could carry a BNO055."""
    from autonomy.rplidar import RPLidarDevice
    hw = make_hw(source)
    hw.sensor_link = object.__new__(RPLidarDevice)
    return hw


class NoBnoBoardTests(unittest.TestCase):
    def _run(self, hw, seconds=1.0):
        feed = Feed(hw)
        feed.bno_on = False
        return feed, feed.run(seconds)

    def test_rplidar_gives_no_bno055_warning_and_the_realsense_imu_drives(self):
        hw = make_rplidar_hw()
        feed, f = self._run(hw)
        self.assertIsNotNone(f.imu)
        self.assertEqual(hw._imu_problems(), [])
        self.assertEqual(hw.problems, [])
        self.assertEqual(list(hw._imu_lines(feed.t)), ["realsense"])

    def test_rplidar_realsense_dropout_and_return_leave_no_fusion_warning(self):
        hw = make_rplidar_hw()
        feed, _ = self._run(hw)
        feed.rs_on = False
        f = feed.run(1.5)
        self.assertIsNone(f.imu)
        problems = hw._imu_problems()
        self.assertEqual(len(problems), 1)
        self.assertIn("RealSense IMU is not streaming", problems[0])
        self.assertIn("holds", problems[0])
        self.assertNotIn("bno", problems[0].lower())
        feed.rs_on = True
        feed.run(0.5)
        self.assertEqual(hw._imu_problems(), [])
        self.assertEqual(hw.problems, [])

    def test_no_sensor_link_at_all_expects_no_bno055(self):
        hw = make_hw()
        hw.sensor_link = None
        feed, _ = self._run(hw)
        self.assertEqual(hw._imu_problems(), [])

    def test_a_separate_imu_port_still_expects_the_bno055(self):
        hw = make_rplidar_hw()
        hw.imu_link = object()
        self._run(hw)
        self.assertIn("bno055 not streaming", hw._imu_problems()[0])

    def test_a_run_without_the_imu_feature_reports_no_imu_problem(self):
        hw = make_rplidar_hw()
        hw.cfg["features"]["imu"] = False                     # tools/run_part.py motors: no camera, no IMU wanted
        feed, _ = self._run(hw)
        feed.rs_on = False
        feed.run(1.5)
        self.assertEqual(hw._imu_problems(), [])

    def test_non_fused_health_has_no_bno055_line_with_an_rplidar(self):
        hw = make_rplidar_hw("realsense")
        feed, _ = self._run(hw)
        self.assertEqual(list(hw._imu_lines(feed.t)), ["realsense"])


class HealthDictTests(unittest.TestCase):
    def _health_hw(self, source):
        return make_hw(source)

    @staticmethod
    def _clock(feed):
        """health() reads time.monotonic() as "now", like the live frames: the simulated clock of the feed is that clock here."""
        from unittest import mock
        return mock.patch("adapters.hardware.time.monotonic", lambda: feed.t)

    def test_fused_health_has_both_lines_the_driver_and_the_fuser_state(self):
        hw = self._health_hw("fused")
        feed = Feed(hw)
        feed.run(1.0)
        with self._clock(feed):
            imu = hw.health()["imu"]
        self.assertEqual(imu["source"], "fused")
        self.assertEqual(imu["wanted"], "fused")
        self.assertEqual(imu["driver"], "bno055")
        self.assertEqual(sorted(imu["lines"]), ["bno055", "realsense"])
        self.assertTrue(imu["lines"]["realsense"]["alive"])
        self.assertEqual(hw.health()["imu"]["lines"]["bno055"]["why"], "")

    def test_non_fused_health_still_has_both_lines_and_the_driver(self):
        hw = self._health_hw("realsense")
        feed = Feed(hw)
        feed.run(0.5)
        feed.bno_on = False
        feed.run(1.0)
        with self._clock(feed):
            imu = hw.health()["imu"]
        self.assertEqual(imu["driver"], "realsense")
        self.assertFalse(imu["lines"]["bno055"]["alive"])
        self.assertIn("silent", imu["lines"]["bno055"]["why"])
        self.assertTrue(imu["lines"]["realsense"]["alive"])
        self.assertIsNotNone(imu["lines"]["realsense"]["age_s"])


if __name__ == "__main__":
    unittest.main()
