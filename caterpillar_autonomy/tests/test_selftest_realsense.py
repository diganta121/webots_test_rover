"""Self-tests for a RealSense-only IMU setup."""
import os
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.selftest import PASS, SKIPPED, SelfTest
from autonomy.types import ImuSample, SensorFrame


class FakeHardwareIO:
    def __init__(self, has_bno=False):
        self._has_bno = has_bno

    def connect_motor(self):
        pass

    def has_bno_board(self):
        return self._has_bno


class RealSenseSelfTestTests(unittest.TestCase):
    def test_bno_board_and_calibration_steps_skip_when_no_bno_source_exists(self):
        st = object.__new__(SelfTest)
        st.app = SimpleNamespace(io=FakeHardwareIO(), cfg={"lidar": {"kind": "delta2c"}})

        board_status, board_msg = st.t_imu_board(None)[:2]
        cal_status, cal_msg = st.t_imu_cal(None)[:2]

        self.assertEqual(board_status, SKIPPED)
        self.assertEqual(cal_status, SKIPPED)
        self.assertIn("No BNO055", board_msg)
        self.assertIn("No BNO055", cal_msg)

    def test_generic_imu_check_uses_realsense_rate_and_names_its_source(self):
        sample = ImuSample(t=1.0, q=(1.0, 0.0, 0.0, 0.0), gyro=(0.0, 0.0, 0.0),
                           acc=(0.0, 0.0, 9.80665), lin=(0.0, 0.0, 0.0), cal=(3, 3, 3, 0))
        frame = SensorFrame(t=1.0, imu=sample, imu_yaw=0.0, aux={"imu_src": "realsense"})

        class IO(FakeHardwareIO):
            def health(self):
                return {"lidar": {"imu_hz": 0.0},
                        "imu": {"source": "realsense", "realsense": {"rates_hz": [63.0, 200.0]}}}

            def raw_imu(self):
                return {"src": "realsense", "sys": 3, "gyro": 3, "accel": 3, "mag": 0}

        st = object.__new__(SelfTest)
        st.app = SimpleNamespace(io=IO(), last_frame=frame, cfg={"calibration": {"imu_noise_warn_deg": 1.0}})
        st.sleep = lambda _seconds: None
        st.yaw_now = lambda: 0.0

        status, msg, data = st.t_imu(None)

        self.assertEqual(status, PASS, msg)
        self.assertIn("RealSense", msg)
        self.assertEqual(data["source"], "realsense")
        self.assertEqual(data["rate_hz"], 200.0)

    def _floor_calibration(self, sync_camera_pitch):
        st = object.__new__(SelfTest)
        cfg = {
            "depth": {"z_m": 0.67, "pitch_deg": 0.0, "sync_camera_pitch": sync_camera_pitch},
            "camera": {"z_m": 0.35, "pitch_deg": -10.0},
            "calibration": {},
        }
        st.app = SimpleNamespace(cfg=cfg, core=SimpleNamespace(depth=object(), last_depth=object()))
        st.ask = lambda *_args, **_kwargs: None
        st.sleep = lambda _seconds: None
        st.plot = lambda *_args, **_kwargs: None
        fixes = []
        st.fix = lambda path, value, **_kwargs: fixes.append((path, value))
        fitted = SimpleNamespace(fit_floor=lambda _frame: {"z_m": 0.67, "pitch_deg": -9.25, "rms": 0.004})
        with patch("autonomy.selftest.DepthProcessor", return_value=fitted):
            result = st.t_depth_floor(None)
        return result, fixes

    def test_floor_calibration_updates_shared_camera_pitch_together_with_depth_pitch(self):
        (status, msg, _data), fixes = self._floor_calibration(True)
        self.assertEqual(status, PASS, msg)
        self.assertIn(("depth.pitch_deg", -9.25), fixes)
        self.assertIn(("camera.z_m", 0.67), fixes)
        self.assertIn(("camera.pitch_deg", -9.25), fixes)
        self.assertIn("restart ROS", msg)

    def test_floor_calibration_does_not_change_a_separate_camera_pitch(self):
        (_result, fixes) = self._floor_calibration(False)
        self.assertIn(("depth.pitch_deg", -9.25), fixes)
        self.assertNotIn("camera.pitch_deg", [path for path, _value in fixes])


if __name__ == "__main__":
    unittest.main()
