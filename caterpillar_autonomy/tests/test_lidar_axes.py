"""Self-test 'LiDAR axes': the object is found by what changed, not by what is nearest (rover 2026-12-28: it kept failing in a room).
python -m unittest tests.test_lidar_axes"""
import unittest

import numpy as np

import tests  # noqa: F401
from adapters.ros_io import RosIO
from autonomy.selftest import FAIL, PASS, SelfTest
from autonomy.types import LidarScan

ANGLES = np.arange(0.0, 360.0, 1.0)


def room(objects=()):
    d = np.full(len(ANGLES), 1000.0)                # walls 1 m all round: nearer than "the nearest 10 %" rule could get past
    d[170:178] = 160.0                              # a cable on the rover
    for at, mm in objects:
        d[np.abs((ANGLES - at + 180) % 360 - 180) <= 6] = mm          # a leg: 13 of 360 returns
    return ANGLES, d


class Stub:
    def __init__(self, scenes, silent=False):
        self.scenes, self.silent, self.k, self.t, self.fixed = scenes, silent, 0, 0.0, {}
        self.asked = []
        self.scan = room()
        self.app = type("A", (), {})()
        self.app.cfg = {"profile": "hardware"}
        self.app.io = type("I", (), {"raw_scan": lambda _: self.scan})()
        self.app.core = type("C", (), {"last_scan": None})()

    def ask(self, text, options):
        self.asked.append((text, options[0]))
        self.scene, self.k = self.scenes[min(self.k, len(self.scenes) - 1)], self.k + 1

    def say(self, text):
        pass

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += s
        if not self.silent and self.k:
            self.scan = (self.scene[0], self.scene[1])      # a new scan each time

    def fix(self, path, v):
        self.fixed[path] = v

    def wait_frames(self):
        pass

    _raw_profile = SelfTest._raw_profile


class LidarAxesTests(unittest.TestCase):
    def run_step(self, stub):
        return SelfTest.t_lidar_axes(stub, {})

    def test_it_finds_a_small_object_in_a_narrow_room(self):
        for front, left, mirror, yaw in ((7.0, 277.0, True, 7.0), (0.0, 90.0, False, 0.0), (358.0, 88.0, False, 2.0)):
            st = Stub([room(), room([(front, 500)]), room([(left, 500)])])
            res = self.run_step(st)
            self.assertEqual(res[0], PASS, res[1])
            self.assertEqual(st.fixed["lidar.mirror"], mirror)
            self.assertAlmostEqual(st.fixed["lidar.yaw_deg"], yaw, delta=1.5)

    def test_no_object_and_a_silent_lidar_are_said_so(self):
        res = self.run_step(Stub([room(), room(), room()]))
        self.assertEqual(res[0], FAIL)
        self.assertIn("nothing new seen in front", res[1])
        res = self.run_step(Stub([room()], silent=True))
        self.assertIn("no new scans", res[1])

    def test_a_box_not_moved_yet_is_asked_for_again(self):
        st = Stub([room(), room([(0.0, 500)]), room([(0.0, 500)]), room([(90.0, 500)])])
        res = self.run_step(st)
        self.assertEqual(res[0], PASS, res[1])
        self.assertIn("NOT ACCEPTED", st.asked[3][0])
        self.assertEqual(len({b for _, b in st.asked}), 3)          # every scan has its own button


class RosRunTests(unittest.TestCase):
    """The ROS run: the host places the points with its start-up mount; the brain must give the sensor angles and apply a new mount."""

    def test_raw_scan_and_a_changed_mount(self):
        cfg = {"lidar": dict(mirror=True, yaw_deg=-6.7, x_m=0.05, y_m=0.0)}
        io = RosIO(cfg, lambda *a: None, real_rover=True)
        deg = np.array([10.0, 100.0, 250.0])

        def placed(mirror, yaw):
            a = np.radians((-deg if mirror else deg) + yaw)
            return np.stack([np.cos(a) + 0.05, np.sin(a)], axis=1)

        io.on_scan(LidarScan(t=1.0, xy=placed(True, -6.7), n_raw=3))
        np.testing.assert_allclose(io.raw_scan()[0], deg, atol=1e-6)
        np.testing.assert_allclose(io.raw_scan()[1], 1000.0)
        np.testing.assert_allclose(io._scan.xy, placed(True, -6.7))
        first = io.raw_scan()
        cfg["lidar"].update(mirror=False, yaw_deg=3.0)                 # what the self-test applies
        io.on_scan(LidarScan(t=1.2, xy=placed(True, -6.7), n_raw=3))  # the host still uses the old mount
        np.testing.assert_allclose(io._scan.xy, placed(False, 3.0), atol=1e-9)
        self.assertIsNot(io.raw_scan(), first)


if __name__ == "__main__":
    unittest.main()
