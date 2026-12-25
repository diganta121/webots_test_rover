"""Regression tests for the bugs found in the v5 code review.   python -m unittest tests.test_review_fixes -v"""
import math
import os
import sys
import time
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy import navigator as nv
from autonomy import vision
from autonomy.config import load_config
from autonomy.imu import ImuHeading
from autonomy.mission import Mission
from autonomy.watchdog import Watchdog
from tests.apprun import SimApp
from tests.harness import test_overrides


def _quat_yaw(yaw):
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


class TurnCheckNoRotationTests(IsolatedTest):
    def test_a_rover_that_does_not_turn_never_flips_invert_turn(self):
        """Stuck rover / motors off: the left turn measures ~0 deg. That says nothing about the wiring: change nothing."""
        sa = SimApp(stage=2, speed=40).start()
        try:
            sa.wait_sim(1.0)
            sa.sim.stall_left = sa.sim.stall_right = True
            stt = sa.app.selftest
            stt.auto_answer = lambda text, opts: opts[0]
            stt.run("turn_check")
            sa.wait_thread(lambda: stt.worker, 150)
            s = stt.step("turn_check")
            self.assertNotEqual(s["status"], "pass", s["msg"])
            self.assertNotIn("hardware.invert_turn", stt.fixes, s["msg"])
            self.assertFalse(sa.app.cfg.get("hardware", {}).get("invert_turn", False))
        finally:
            sa.stop()


class _FakeNav:
    def __init__(self):
        self.mode, self.pwm_override, self.target, self.info = "VISUAL", None, None, {}

    def begin(self, target, *a, **k):
        self.target, self.mode = target, "VISUAL"

    def retry(self):
        self.mode = "VISUAL"

    def step(self, c):
        return 0.0, 0.0


class MissionRetryTests(IsolatedTest):
    def test_retry_after_a_step_timeout_gets_a_fresh_time_budget(self):
        cfg = load_config(profile="webots", stage=4, overrides=dict(test_overrides(), mission={
            "mode": "tour", "plan": [dict(kind="goto", target=1, timeout_s=5.0)]}))
        m = Mission(cfg, _FakeNav())
        mech = SimpleNamespace(seq=0, result=None)
        m.start(0.0)
        for t in np.arange(0.1, 6.0, 0.1):
            m.step(None, mech, False, float(t))
        self.assertEqual(m.state, "FAULT", m.reason)
        m.retry(6.0)
        for t in np.arange(6.1, 7.0, 0.1):
            m.step(None, mech, False, float(t))
        self.assertEqual(m.state, "GOTO", m.reason)


class NavigatorRetryTests(IsolatedTest):
    def test_retry_keeps_the_waypoint_tolerance_and_pass_through(self):
        cfg = load_config(profile="webots", stage=4, overrides=test_overrides())
        n = nv.Navigator(cfg)
        n.begin("w:wp2", {"distance_m": 0.0}, point=(2.0, 2.0, None), point_tol=0.6, pass_through=True)
        n.retry()
        self.assertEqual(n.point_tol, 0.6)
        self.assertTrue(n.pass_through)
        self.assertEqual(n.point, (2.0, 2.0, None))


class YawScaleTests(unittest.TestCase):
    def test_changing_yaw_scale_back_to_one_does_not_jump(self):
        cfg = load_config(profile="webots")
        cfg["imu"]["yaw_scale"] = 1.1
        h = ImuHeading(cfg)
        h.mount.attitude = lambda q: (0.0, 0.0, 2.0 * math.atan2(q[3], q[0]))     # identity mount, yaw from the quaternion
        yaw, t = 0.0, 0.0

        def feed(y, t):
            h.update_frame(SimpleNamespace(imu=SimpleNamespace(q=_quat_yaw(y), gyro=None, cal=(3, 3, 3, 3)), t=t, imu_yaw=None, imu_ok=False))

        for _ in range(600):                          # 600 deg of turning in 1 deg steps: scaled heading ~60 deg off the raw one
            yaw += math.radians(1.0)
            t += 0.01
            feed(yaw, t)
        before = h.raw
        cfg["imu"]["yaw_scale"] = 1.0
        yaw += math.radians(1.0)
        t += 0.01
        feed(yaw, t)
        step = math.degrees(math.atan2(math.sin(h.raw - before), math.cos(h.raw - before)))
        self.assertAlmostEqual(step, 1.0, delta=0.05)
        self.assertEqual(h.glitches, 0)


class ImuHeartbeatTests(unittest.TestCase):
    def _io(self, caps, imu_age):
        from adapters.hardware import HardwareIO
        io = object.__new__(HardwareIO)
        now = time.monotonic()
        io.motor = None
        io.sensor_link = None
        io.cam = None
        io.stream = SimpleNamespace(last_rx=0, scan_times=[], caps=caps, imu_present=imu_age < 1.0)
        io._imu_last = (object(), now - imu_age)
        io._imu_src = None                  # set in __init__ (RealSense / BNO055 source); this fake skips __init__
        return io

    def test_a_stalled_imu_is_still_reported_and_trips_the_watchdog(self):
        b = self._io({}, 5.0).heartbeats()
        self.assertIn("imu", b)
        self.assertGreater(b["imu"], 4.0)
        cfg = load_config(profile="webots", stage=2)
        crit, _ = Watchdog(cfg).check(b)
        self.assertIn("imu", crit)

    def test_a_board_without_imu_is_not_watched(self):
        self.assertNotIn("imu", self._io({"imu": "0"}, 5.0).heartbeats())


class ArucoDistortionTests(unittest.TestCase):
    def test_remapped_corners_are_not_undistorted_twice(self):
        cfg = load_config(profile="webots", stage=1)
        cfg["vision"]["backend"] = "aruco"
        cam = vision.CameraModel(640, 480, 500.0, 500.0, 320.0, 240.0, dist=np.array([-0.2, 0.05, 0, 0, 0]))
        det = vision.TagDetector(cfg, cam)
        seen = []
        real = vision.cv2.solvePnP

        def spy(obj, pts, K, dist, **k):
            seen.append(np.asarray(dist, float).copy())
            return real(obj, pts, K, dist, **k)
        corners = [np.array([[[300, 220], [340, 220], [340, 260], [300, 260]]], np.float32)]
        with mock.patch.object(vision.cv2, "solvePnP", spy):
            det._remapped = True
            det._aruco_pose(corners, np.array([[1]]))
            det._remapped = False
            det._aruco_pose(corners, np.array([[1]]))
        self.assertTrue(np.all(seen[0] == 0), seen[0])                 # already undistorted image: no second correction
        self.assertFalse(np.all(seen[1] == 0))                         # raw image: the model's distortion is used


class NullDefaultListSettingTests(unittest.TestCase):
    """imu.mount_matrix defaults to null and the IMU mount calibration saves a 3x3 list: check_value refused it ('expected a single
    value'), so every successful mount calibration failed at save (test_tools rotated-IMU test, 2026-12-06)."""

    def setUp(self):
        self.cfg = load_config(profile="webots", stage=2, overrides=test_overrides())

    def test_mount_matrix_list_is_accepted(self):
        from autonomy.app import check_value
        m = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]
        self.assertEqual(check_value(self.cfg, "imu.mount_matrix", m), m)

    def test_learned_map_box_list_is_accepted(self):
        from autonomy.app import check_value
        self.assertEqual(check_value(self.cfg, "world.learned.box", [0.0, 0.0, 6.0, 4.0]), [0.0, 0.0, 6.0, 4.0])

    def test_other_null_keys_still_refuse_a_list(self):
        from autonomy.app import check_value
        with self.assertRaises(ValueError):
            check_value(self.cfg, "camera.exposure", [1, 2])

if __name__ == "__main__":
    unittest.main()
