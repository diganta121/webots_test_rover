"""IMU: parsing, mount calibration, attitude, velocity, slip / stall / tilt detection, drift model, LiDAR-only fallback.
python -m unittest tests.test_imu -v"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.config import load_config
from autonomy.delta2c import Delta2CStream
from autonomy.imu import ImuHeading, ImuMount, MountCalibrator, parse_imu_full, parse_imu_line
from autonomy.imu_motion import ImuMotion
from autonomy.sim.kinsim import KinSim, rot_zyx
from autonomy.types import DriveCommand


def sim_cfg(**sim):
    return load_config(profile="webots", stage=2, overrides={"sim": dict(obstacles=[], craters=[], **sim)})


class ParseTests(unittest.TestCase):
    def test_full_and_legacy_lines(self):
        s = parse_imu_full("IMU,2000000,1,0,0,0,0.01,0.02,0.30,0.1,0.0,0.0,0.1,0.0,9.8,3,3,2,0")
        self.assertEqual(s.cal, (3, 3, 2, 0))
        self.assertAlmostEqual(s.gyro[2], 0.30)
        self.assertAlmostEqual(s.acc[2], 9.8)
        self.assertAlmostEqual(s.t, 2.0)
        s2 = parse_imu_full("IMU,5,0.7071,0,0,0.7071,3,3,3,0")
        self.assertIsNone(s2.gyro)
        self.assertAlmostEqual(parse_imu_line("IMU,5,0.7071,0,0,0.7071,3,3,3,0")["yaw"], math.pi / 2, places=3)
        for bad in ("IMU,1,nan,0,0,0,3,3,3,0", "IMU,1,0,0,0,0,3,3,3,0", "IMU,x", "IMU,1,1,0,0,0,1,2,3"):
            self.assertIsNone(parse_imu_full(bad), bad)

    def test_sensor_board_protocol(self):
        st = Delta2CStream(load_config(profile="hardware"))
        for l in ["HELLO_ACK,1,ESP32_SENSOR,1", "CAPS,lidar=1,imu=1,imu_mode=IMUPLUS,fw=1", "IMUSTAT,1,IMUPLUS,3,3,2,0,1,31.5",
                  "SCAN,4,6.0", "P,4,10.5,1234,47", "P,4,11.0,1240", "ACK,IMU_SAVE,ok",
                  "IMU,5000000,1,0,0,0,0.01,0.02,0.03,0.1,0.0,0.0,0.1,0.0,9.8,3,3,2,0"]:
            st.feed_line(l)
        self.assertTrue(st.hello)
        self.assertEqual(st.caps["imu"], "1")
        self.assertEqual(st.imustat["mode"], "IMUPLUS")
        self.assertEqual(len(st.cur), 2)                                # compact point lines with and without quality
        self.assertEqual(st.replies[-1], "ACK,IMU_SAVE,ok")
        self.assertTrue(st.imu_present)

    def test_lidar_only_board_reports_no_imu(self):
        st = Delta2CStream(load_config(profile="hardware"))
        for l in ["HELLO_ACK,1,ESP32_SENSOR,1", "CAPS,lidar=1,imu=0,imu_mode=IMUPLUS,fw=1", "SCAN,1,6.0", "P,1,10.0,1000,40"]:
            st.feed_line(l)
        self.assertFalse(st.imu_present)
        self.assertIsNone(st.take_imu())


class MountTests(unittest.TestCase):
    def _calibrate(self, mount_deg):
        cfg = sim_cfg(imu_mount_deg=list(mount_deg))
        sim = KinSim(cfg, start=dict(x=3, y=2.5, yaw=0.4))
        mc = MountCalibrator()
        for _ in range(60):
            sim.step(0.02, DriveCommand())
            mc.add_rest(sim.imu_sample())
        for _ in range(40):
            sim.step(0.02, DriveCommand(v=0.25))
            mc.add_push(sim.t, sim.imu_sample())
        for _ in range(40):
            sim.step(0.02, DriveCommand(w=0.6))
            mc.add_turn(sim.imu_sample())
        return mc.solve(), cfg, sim

    def test_recovers_rotated_mounts(self):
        for m in ((0, 0, 0), (90, 0, 0), (180, 0, 0), (-90, 0, 180), (30, 10, 0)):
            res, cfg, sim = self._calibrate(m)
            R_true = rot_zyx(*(math.radians(a) for a in m))                 # sensor -> robot
            err = math.degrees(math.acos(max(-1, min(1, (np.trace(res["R"] @ R_true.T) - 1) / 2))))
            self.assertLess(err, 6.0, f"mount {m}: {err:.1f} deg off")
            self.assertTrue(res["turn_ccw_ok"])

    def test_attitude_with_mount_is_robot_attitude(self):
        res, cfg, sim = self._calibrate((90, 0, 0))
        mount = ImuMount()
        mount.set(res["R"])
        sim.pitch_extra = math.radians(10)                               # nose up 10 deg
        roll, pitch, yaw = mount.attitude(sim.imu_sample().q)
        self.assertAlmostEqual(math.degrees(pitch), 10, delta=3)
        self.assertAlmostEqual(math.degrees(roll), 0, delta=3)

    def test_too_gentle_push_is_reported(self):
        cfg = sim_cfg()
        sim = KinSim(cfg)
        mc = MountCalibrator()
        for _ in range(30):
            sim.step(0.02, DriveCommand())
            mc.add_rest(sim.imu_sample())
            mc.add_push(sim.t, sim.imu_sample())
        with self.assertRaises(ValueError):
            mc.solve()


class MotionTests(unittest.TestCase):
    def _run(self, secs, cmd, sim, motion, ref_scale=1.0):
        dt = 0.02
        v_prev = 0.0
        for _ in range(int(secs / dt)):
            sim.step(dt, cmd)
            v_prev += max(-0.6 * dt, min(0.6 * dt, cmd.v - v_prev))
            motion.update(sim.t, dt, sim.imu_sample(), v_prev, cmd.w, v_prev * 0.85 * ref_scale)
        return motion

    def test_velocity_and_distance_track_truth(self):
        cfg = sim_cfg()
        sim = KinSim(cfg, start=dict(x=1, y=2.5, yaw=0))
        m = ImuMotion(cfg, ImuMount())
        x0 = sim.x
        self._run(6.0, DriveCommand(v=0.2), sim, m)
        self.assertAlmostEqual(m.v, sim.v_true, delta=0.05)
        self.assertAlmostEqual(m.dist, sim.x - x0, delta=0.25 * (sim.x - x0))

    def test_slip_detected_and_speed_scaled_down(self):
        cfg = sim_cfg()
        sim = KinSim(cfg, start=dict(x=1, y=2.5, yaw=0))
        m = ImuMotion(cfg, ImuMount())
        sim.slip_factor = 0.25                                           # wheels spin, rover barely moves
        for k in range(4):                                               # repeated speed steps
            self._run(1.0, DriveCommand(v=0.2), sim, m)
            self._run(0.8, DriveCommand(v=0.0), sim, m)
        self.assertTrue(m.slip_ratio < 0.6, m.slip_ratio)
        self.assertLess(m.speed_scale, 1.0)
        sim.slip_factor = 1.0
        for k in range(6):
            self._run(1.0, DriveCommand(v=0.2), sim, m)
            self._run(0.8, DriveCommand(v=0.0), sim, m)
        self.assertGreater(m.slip_ratio, 0.6)

    def test_stall_and_tilt(self):
        cfg = sim_cfg()
        sim = KinSim(cfg)
        m = ImuMotion(cfg, ImuMount())
        sim.stall_left = sim.stall_right = True
        cfg["sim"]["vib_gain"] = 0.0
        self._run(3.0, DriveCommand(v=0.2), sim, m, ref_scale=0.0)
        self.assertTrue(m.stalled)
        sim.stall_left = sim.stall_right = False
        sim.roll_extra = math.radians(30)
        self._run(0.5, DriveCommand(), sim, m)
        self.assertTrue(m.tilt_stop)

    def test_turn_ratio(self):
        cfg = sim_cfg(turn_slip=0.35)
        sim = KinSim(cfg)
        m = ImuMotion(cfg, ImuMount())
        self._run(4.0, DriveCommand(w=0.6), sim, m)
        self.assertLess(m.turn_ratio, 0.5)


class HeadingTests(unittest.TestCase):
    def test_drift_sigma_grows_and_resets_on_tag(self):
        cfg = load_config(profile="webots")
        h = ImuHeading(cfg)
        h.update(0.1, True, 0.0)
        h.zero_world(1.0, weight=1.0, t=0.0)
        s0 = h.drift_sigma(1.0)
        s1 = h.drift_sigma(120.0)
        self.assertGreater(s1, s0 + math.radians(2.5))
        h.zero_world(1.0, t=120.0)
        self.assertAlmostEqual(h.drift_sigma(121.0), s0, delta=1e-6)          # same 1 s after the new zeroing


class FallbackTests(unittest.TestCase):
    def test_core_runs_without_imu_data(self):
        """Stage 5 with no IMU in the frames (LiDAR-only board): the core keeps running on the command model + LiDAR."""
        from tests.harness import run_mission, front_of_cfg
        r = run_mission(5, seed=1, secs=90, start=front_of_cfg(1, 3.0), overrides={"mission": {"tour": [1]}, "sim": {"imu_full": False}},
                        setup=lambda cfg, io, core: setattr(io, "read_frame", _no_imu(io.read_frame)))
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertIsNone(r["core"].status["imu"]["cal"])


def _no_imu(fn):
    def wrapped():
        f = fn()
        f.imu, f.imu_yaw, f.imu_ok = None, None, False
        return f
    return wrapped


if __name__ == "__main__":
    unittest.main()


class PivotDriftTests(unittest.TestCase):
    """Rover logs 2026-12-02 (encoders off, odometry 'imu'): during a pivot (v = 0, w = 0.5) the IMU speed estimate read 0.8-1.5 m/s,
    the pose slid ~2 m in a circle, the bearing to the goal barely changed and the turn guard faulted 'turn went too far' (14 times
    that day). An IMU off the turning centre sees a steady centripetal acceleration (w^2 r) that was integrated as forward speed."""

    def _pivot(self, secs=8.0, bias=0.3, w=0.6):
        cfg = sim_cfg()
        cfg["sim"]["vib_gain"] = 0.0
        sim = KinSim(cfg, start=dict(x=4, y=2.5, yaw=0))
        m = ImuMotion(cfg, ImuMount())
        dt, dist = 0.02, 0.0
        for _ in range(int(secs / dt)):
            sim.step(dt, DriveCommand(w=w))
            s = sim.imu_sample()
            if s.lin is not None:
                s.lin = (s.lin[0] + bias, s.lin[1], s.lin[2])
            if s.acc is not None:
                s.acc = (s.acc[0] + bias, s.acc[1], s.acc[2])
            m.update(sim.t, dt, s, 0.0, w, 0.0)
            dist += m.ds
        return m, dist

    def test_pivot_with_an_off_centre_imu_does_not_invent_forward_speed(self):
        m, dist = self._pivot()
        self.assertLess(abs(m.v), 0.05, m.v)
        self.assertLess(abs(dist), 0.10, dist)

    def test_speed_is_clamped_to_a_rover_speed(self):
        cfg = sim_cfg()
        self.assertLessEqual(float(cfg["imu"].get("v_clamp_mps", 1.0)), 1.0)
