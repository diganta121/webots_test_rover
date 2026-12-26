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
from autonomy.types import DriveCommand, ImuSample, SensorFrame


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


class HeadingJumps(unittest.TestCase):
    """Readings that come late jump back in a turn and forth when they catch up. One half was left out for good: 22-31 deg wrong for 90-469 s (Webots 2026-12-25)."""
    DT = 0.064

    def run_it(self, rate, late=lambda t: 0.0, knock=lambda t: 0.0, gyro=True, secs=8.0, noise=0.002, wheels=lambda t: 1.0, spin=lambda t: 0.0, late_fix=True):
        """rate(t): true turn; late(t): age of the reading; knock(t): the board moved by this much; wheels(t): turn of the wheels / true turn (1.8 = slip); spin(t): turn rate of wheels that do not move the rover. -> [(t, heading error in deg, held)], ImuHeading"""
        n = int(secs / 0.004)
        ts, w = np.arange(n) * 0.004, np.array([rate(i * 0.004) for i in range(n)])
        cfg = load_config(profile="webots", stage=6)
        cfg["imu"]["late_fix"] = late_fix
        yaw, h, rng, out = np.cumsum(w) * 0.004, ImuHeading(cfg), np.random.default_rng(1), []
        for i in range(int(secs / self.DT) - 1):
            t = i * self.DT
            at = max(t - late(t), 0.0)
            y = float(np.interp(at, ts, yaw)) + knock(t) + rng.normal(0, noise)
            g = (0.0, 0.0, float(np.interp(at, ts, w)) + rng.normal(0, 0.01)) if gyro else None
            h.update_frame(SensorFrame(t=t, imu=ImuSample(t=t, q=(math.cos(y / 2), 0.0, 0.0, math.sin(y / 2)), gyro=g)),
                           None if wheels is None else float(np.interp(t, ts, yaw) - np.interp(max(t - self.DT, 0.0), ts, yaw)) * wheels(t) + spin(t) * self.DT)
            out.append((t, math.degrees(math.remainder(h.raw - float(np.interp(t, ts, yaw)), 2 * math.pi)), h.held))
        return out, h

    @staticmethod
    def turn(t):
        return -1.1 if 3.0 < t < 6.0 else 0.0

    def check(self, late, **k):
        out, h = self.run_it(self.turn, late, **k)
        self.assertGreater(h.steps, 0)                                                  # (the case does make a jump)
        self.assertLess(max(abs(e) for t, e, _ in out if t > 6.5), 6.0)
        self.assertEqual((h.lost, h.held), (0, 0.0))
        return out

    def test_both_halves_of_back_and_forth(self):
        for gyro in (True, False):
            self.check(lambda t: 0.6 if 4.0 < t < 4.5 else 0.01, gyro=gyro)

    def test_readings_get_late_bit_by_bit_and_catch_up_at_once(self):                   # easy3 layout 1, t = 137 s: +31 deg
        self.check(lambda t: min(max(t - 4.0, 0.0) * 0.8, 0.6) if t < 5.0 else 0.01)

    def test_late_at_once_and_catching_up_in_two_steps(self):                           # easy3 layout 3, t = 149 s: +23 deg left out, then the small steps were taken
        self.check(lambda t: 0.6 if 4.0 < t < 4.5 else 0.3 if 4.5 <= t < 5.0 else 0.01)

    def test_late_while_the_turn_starts_or_ends(self):
        """The late gyro misses a part of the turn or counts it twice: only the wheels know."""
        self.check(lambda t: 0.6 if 2.9 < t < 3.5 else 0.01)
        self.check(lambda t: 0.6 if 5.5 < t < 6.2 else 0.01)
        self.check(lambda t: 0.6 if 5.5 < t < 6.2 else 0.01, wheels=lambda t: 1.15)

    def test_slipping_wheels_do_not_confirm_a_loose_board(self):
        for sign in (1.0, -1.0):                                                        # knocked with the turn and against it
            for slip in (1.3, 1.8, 2.5):
                out, h = self.run_it(self.turn, knock=lambda t: sign * math.radians(25.0) if t > 4.5 else 0.0, wheels=lambda t: slip if t > 3.8 else 1.0)
                self.assertEqual(h.lost, 1, (sign, slip))
                self.assertLess(max(abs(e) for _, e, _ in out), 6.0)

    def test_a_loose_board_is_left_out_and_reported(self):
        for rate in (self.turn, lambda t: 0.0):                                         # while turning and while standing
            for gyro, wheels in ((True, lambda t: 1.0), (False, lambda t: 1.0), (True, None), (False, None)):
                out, h = self.run_it(rate, knock=lambda t: math.radians(25.0) if t > 4.5 else 0.0, gyro=gyro, wheels=wheels)
                self.assertLess(max(abs(e) for _, e, _ in out), 6.0)
                self.assertEqual((h.lost, h.held), (1, 0.0))
                self.assertAlmostEqual(h.lost_deg, 25.0, delta=5.0)

    def test_uncertain_and_not_zeroed_while_held(self):
        out, h = self.run_it(lambda t: 0.0, knock=lambda t: 0.5 if t > 4.5 else 0.0, secs=5.0)
        h.offset, h.t_zero = 0.3, 4.9
        h.zero_world(2.0, weight=1.0, t=5.0)
        self.assertEqual(h.offset, 0.3)
        self.assertGreater(h.drift_sigma(5.0), 0.5)


if __name__ == "__main__":
    unittest.main()


class LateReadingsTest(HeadingJumps):
    """Steps below 20 deg passed: 14-19 deg wrong for up to 3 s, the only reason why 5 of 15 easy runs failed (Webots 2026-12-26)."""

    def above(self, late, **k):
        """-> (longest time (s) and largest error (deg) above 10 deg) with the late readings of this case"""
        out, _ = self.run_it(lambda t: -0.9 if 3.0 < t < 6.0 else 0.0, late, **k)
        n = best = 0
        for _, e, _ in out:
            n = n + 1 if abs(e) > 10.0 else 0
            best = max(best, n)
        if k.get("late_fix", True):
            self.assertLess(abs(out[-1][1]), 1.5)
        return best * self.DT, max(abs(e) for _, e, _ in out)

    def test_a_step_back_of_18_deg_in_a_turn(self):
        def late(t): return 0.35 if 4.0 < t < 4.7 else 0.01
        self.assertGreater(self.above(late, late_fix=False)[1], 15.0)
        for slip in (1.0, 1.3, 1.6):
            self.assertLess(self.above(late, wheels=lambda t: slip)[1], 10.0, slip)

    def test_late_when_the_turn_ends(self):
        def late(t): return 0.35 if 5.7 < t < 6.5 else 0.01
        self.assertGreater(self.above(late, late_fix=False)[1], 15.0)
        for slip in (1.0, 1.3, 1.6):
            self.assertLess(self.above(late, wheels=lambda t: slip)[1], 10.0, slip)

    def test_late_when_the_turn_starts(self):
        """Nothing tells this from a jam at first: found after the wheels have turned on for some readings."""
        def late(t): return 0.35 if 2.5 < t < 3.7 else 0.01
        self.assertGreater(self.above(late, late_fix=False)[0], 0.3)
        for slip in (1.0, 1.3, 1.6):
            self.assertLess(self.above(late, wheels=lambda t: slip)[0], 0.2, slip)

    def test_jammed_wheels_turn_the_heading_for_a_moment_at_most(self):
        for spin in (0.5, 0.9, 1.5):
            out, h = self.run_it(lambda t: 0.0, spin=lambda t: spin if 3.0 < t < 6.0 else 0.0)
            wrong = [t for t, e, _ in out if abs(e) > 1.0]
            self.assertLess(len(wrong) * self.DT, 0.33, spin)
            self.assertEqual((h.lost, h.held), (0, 0.0))
            self.assertLess(abs(out[-1][1]), 1.0)

    def test_fresh_readings_pass_unchanged(self):
        for slip in (1.0, 1.6):
            a, _ = self.run_it(self.turn, wheels=lambda t: slip)
            b, _ = self.run_it(self.turn, wheels=lambda t: slip, late_fix=False)
            self.assertLess(max(abs(x[1] - y[1]) for x, y in zip(a, b)), 0.5)

    def test_without_wheels_as_before(self):
        def late(t): return 0.35 if 4.0 < t < 4.7 else 0.01
        self.assertEqual(self.run_it(self.turn, late, wheels=None)[0], self.run_it(self.turn, late, wheels=None, late_fix=False)[0])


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
