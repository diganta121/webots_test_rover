"""The runaway of 2026-12-28 (logs/20261228_061219: the motors stopped, commands went on, the position ran 14 m): no encoders, an accelerometer bias,
dead motors. Test bot and rover profile, kinematic simulator. Nothing here is tried on the real rover.
python -m unittest tests.test_drift_faults"""
import math
import os
import unittest
from unittest import mock

from tests import IsolatedTest
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.imu import ImuHeading
from autonomy.imu_motion import ImuMotion
from autonomy.odomfuse import OdomFuse
from autonomy.sim.kinsim import SimIO
from autonomy.types import ImuSample

BIAS = -0.2                 # + the simulator's own 0.03 = -0.17 m/s^2, as in the log
MSG = "MOTORS NOT MOVING"


def config(bot, sim=None, slam=False, imu=None):
    """bot: testbot | rover | rover_nolidar (RealSense only, config/user_overrides.field.yaml)."""
    ov = {"log": {"enabled": False}, "memory": {"autosave": False}, "dashboard": {"enabled": False}, "vision": {"fallback_passes": []},
          "sim": {"marker_noise_m": 0.0, "marker_noise_deg": 0.0, "obstacles": [], "craters": [], "vib_motor": 0.3, **(sim or {})}}
    # SLAM off: in the simulator's clean empty room the scan match holds the pose by itself and hides the odometry. On the bot it did not (the map was
    # started again every few seconds, log of 2026-12-28)
    ov["features"] = {} if slam else {"slam": False}
    if bot.startswith("rover"):
        ov["features"].update(encoders=False, lidar=bot == "rover", mechanism=False)
        ov.update(depth={"enabled": False}, terrain={"enabled": False}, map3d={"enabled": False})
    else:
        ov["world"] = {"flip_v": True}
    if imu:
        ov["imu"] = imu
    with mock.patch.dict(os.environ, {"CATERPILLAR_BOT": "testbot" if bot == "testbot" else ""}):
        return load_config(profile="hardware", stage=5, overrides=ov)


class Run:
    """One simulated run driven through the dashboard drive (no mission): only the odometry is under test. The tags are hidden."""

    def __init__(self, bot, sim=None, bias=BIAS, imu=None):
        c = config(bot, sim, imu=imu)
        self.v = 0.08 if bot == "testbot" else 0.15
        self.io = SimIO(c, start=dict(x=0.7, y=0.55, yaw=0.0) if bot == "testbot" else None)
        self.io.sim.hidden = set(c["markers"])
        self.core = AutonomyCore(c)
        self.dead_seen = self.stops = self.cmds = 0
        self.drive(0.0, 0.0, 3.0)
        self.io.sim.acc_bias = (bias, 0.0)       # it appears AFTER the standstill, as in the log: a bias that was there at rest is learned away
        self.mark()

    def mark(self):
        self.e0 = (float(self.core.ekf.x[0]), float(self.core.ekf.x[1]))
        self.t0 = (self.io.sim.x, self.io.sim.y)

    def drive(self, v, w, secs):
        self.core.override = (v, w, self.io.sim.t + secs + 1.0) if v or w else None
        for _ in range(int(secs / 0.05)):
            self.io.advance(0.05)
            cmd = self.core.step(self.io.read_frame())
            self.io.apply(cmd)
            if v or w:
                self.cmds += 1
                self.stops += abs(cmd.v) < 1e-6 and abs(cmd.w) < 1e-6
            self.dead_seen += bool(getattr(self.core, "motors_dead", False))

    def moved(self):
        """(way the pose says, way the rover really went, distance between the two)"""
        e = (float(self.core.ekf.x[0]) - self.e0[0], float(self.core.ekf.x[1]) - self.e0[1])
        t = (self.io.sim.x - self.t0[0], self.io.sim.y - self.t0[1])
        return math.hypot(*e), math.hypot(*t), math.hypot(e[0] - t[0], e[1] - t[1])

    def said(self):
        return any(MSG in str(e) for e in self.core.events)


class DeadMotorTests(IsolatedTest):
    def dead(self, bot, drive_first):
        r = Run(bot)
        if drive_first:
            r.drive(r.v, 0.0, 6.0)
            r.drive(0.0, 0.0, 1.0)
            r.mark()
        r.io.sim.motors_dead = True
        r.drive(r.v, 0.0, 30.0)
        est, true, err = r.moved()
        self.assertLess(true, 0.05)
        self.assertLess(err, 0.2, f"{bot}: the pose ran {est:.2f} m with dead motors")
        self.assertTrue(r.said(), "no 'motors not moving' message")
        self.assertGreater(r.dead_seen, 0)
        self.assertGreater(r.stops, 0.2 * r.cmds, "the command is not stopped")

    def test_testbot_dead_from_the_start(self):
        self.dead("testbot", False)

    def test_testbot_motors_die_on_the_way(self):
        self.dead("testbot", True)

    def test_rover_dead_from_the_start(self):
        self.dead("rover", False)

    def test_rover_motors_die_on_the_way(self):
        self.dead("rover", True)

    def test_rover_without_lidar(self):
        self.dead("rover_nolidar", False)

    def test_dead_motors_while_turning(self):
        r = Run("testbot")
        r.io.sim.motors_dead = True
        r.drive(0.0, 0.6, 12.0)
        self.assertTrue(r.said())
        self.assertLess(r.moved()[2], 0.1)

    def test_motors_come_back(self):
        r = Run("testbot")
        r.io.sim.motors_dead = True
        r.drive(r.v, 0.0, 3.0)
        r.io.sim.motors_dead = False
        r.drive(r.v, 0.0, 8.0)
        self.assertFalse(getattr(r.core, "motors_dead", True))
        self.assertGreater(r.moved()[1], 0.2)

    def test_the_mission_faults_after_a_few_tries(self):
        c = config("testbot", slam=True)       # the start position needs it; here only the message and the fault are judged
        io = SimIO(c, start=dict(x=0.7, y=0.55, yaw=0.0))
        core = AutonomyCore(c)
        core.start(0.0)

        def run(secs, until):
            for _ in range(int(secs / 0.05)):
                io.advance(0.05)
                io.apply(core.step(io.read_frame()))
                if until():
                    return True
            return False

        self.assertTrue(run(90, lambda: core.mission.state == "GOTO" and io.sim.x > 1.4), core.mission.reason)
        io.sim.motors_dead = True
        io.sim.acc_bias = (BIAS, 0.0)
        here = (float(core.ekf.x[0]), float(core.ekf.x[1]))
        self.assertTrue(run(60, lambda: core.mission.state == "FAULT"), core.mission.state)
        self.assertIn(MSG, core.mission.reason)
        self.assertLess(math.hypot(core.ekf.x[0] - here[0], core.ekf.x[1] - here[1]), 0.2)
        run(5, lambda: False)
        self.assertEqual((io.last_cmd.v, io.last_cmd.w, core.mission.state), (0.0, 0.0, "FAULT"))


class HealthyTests(IsolatedTest):
    def test_healthy_drive_with_the_same_bias(self):
        for bot in ("testbot", "rover"):
            with self.subTest(bot=bot):
                r = Run(bot)
                r.drive(r.v, 0.0, 8.0)
                est, true, err = r.moved()
                self.assertGreater(true, 0.4)
                self.assertLess(err, 0.15, f"{bot}: pose {est:.2f} m, truth {true:.2f} m")
                self.assertEqual(r.dead_seen, 0)

    def test_healthy_drive_with_no_lidar_and_the_same_bias(self):
        """Nothing sees the floor: the motor command is all there is (v_gain 0.85), the bias must not eat it."""
        r = Run("rover_nolidar")
        r.drive(r.v, 0.0, 8.0)
        est, true, err = r.moved()
        self.assertGreater(true, 0.8)
        self.assertLess(err, 0.35 * true, f"pose {est:.2f} m, truth {true:.2f} m")
        self.assertEqual(r.dead_seen, 0)

    def test_slow_smooth_crawl_is_not_frozen_when_the_lidar_sees_it(self):
        for bot, v in (("testbot", 0.04), ("rover", 0.05)):
            with self.subTest(bot=bot):
                r = Run(bot, sim={"vib_motor": 0.0, "vib_gain": 0.3}, bias=0.0)
                r.drive(v, 0.0, 12.0)
                est, true, err = r.moved()
                self.assertGreater(true, 0.3)
                self.assertGreater(est, 0.75 * true, f"{bot}: frozen ({est:.2f} of {true:.2f} m)")
                self.assertLess(err, 0.15)
                self.assertEqual(r.dead_seen, 0)
                self.assertFalse(r.said())

    def test_stuck_with_shaking_wheels_is_left_to_the_recovery(self):
        r = Run("testbot")
        r.io.sim.traction = [0.0] * 4
        r.drive(r.v, 0.0, 10.0)
        self.assertEqual(r.dead_seen, 0)
        self.assertFalse(r.said())


class LidarSteersTests(IsolatedTest):
    def test_the_lidar_holds_the_pose_when_the_vibration_says_nothing(self):
        """The quiet gate off: the command says it drives, only the LiDAR knows better, and it must move (hold) the position."""
        r = Run("testbot", imu={"quiet_still_s": 0.0})
        r.io.sim.motors_dead = True
        r.drive(r.v, 0.0, 30.0)
        self.assertLess(r.moved()[2], 0.25, f"the pose ran {r.moved()[0]:.2f} m")
        self.assertTrue(r.core._fuse_steers())

    def test_an_imu_distance_does_not_outvote_the_lidar(self):
        fz, t = OdomFuse(config("testbot")), 0.0
        for _ in range(100):
            t += 0.15
            m = dict(ok=True, dx=0.0, dy=0.0, dth=0.0, sx=0.005, sy=0.005, sth=0.003, t_prev=t - 0.15, t=t, reason="ok")
            out = fz.step(t, 0.15, 0.012, 0.0, "imu", [("lidar", m)], True, base_ok=False)
        self.assertFalse(fz.src["lidar"].dropped)
        self.assertLess(abs(out["ds"]), 0.003)

    def test_not_under_no_walls(self):
        c = config("testbot")
        c["competition"]["no_walls"] = True
        core = AutonomyCore(c)
        self.assertIsNone(core.lodo)
        self.assertFalse(core._fuse_steers())


class ImuMotionTests(unittest.TestCase):
    """The speed estimate alone, fed 50 samples a second."""

    def feed(self, m, secs, v_cmd, shake=0.0, ax=-0.17, see=None):
        for i in range(int(secs * 50)):
            self.t += 0.02
            a = ax + (shake if i % 2 else -shake) * (1.0 if i % 4 < 2 else 0.3)
            if see is not None and hasattr(m, "observe_motion"):
                m.observe_motion("front", self.t, see * 0.02, 0.0, 0.0)
            m.update(self.t, 0.02, ImuSample(t=self.t, q=(1.0, 0.0, 0.0, 0.0), gyro=(0.0, 0.0, 0.0), lin=(a, 0.0, 0.0)), v_cmd, 0.0, 0.85 * v_cmd)
        return m

    def motion(self):
        c = config("testbot")
        self.t = 100.0
        return ImuMotion(c, ImuHeading(c).mount)

    def test_quiet_means_standing_and_the_bias_is_learned(self):
        m = self.feed(self.motion(), 2.0, 0.0)
        self.feed(m, 10.0, 0.08)
        self.assertAlmostEqual(m.v, 0.0, delta=1e-6)
        self.assertAlmostEqual(m.bias_f, -0.17, delta=0.02)
        self.assertTrue(m.stalled)

    def test_a_camera_that_sees_it_move_keeps_the_speed(self):
        m = self.feed(self.motion(), 2.0, 0.0, ax=0.0)
        self.feed(m, 10.0, 0.08, ax=0.0, see=0.06)
        self.assertGreater(m.v, 0.04)
        self.assertFalse(m.stalled)

    def test_the_speed_never_runs_past_the_command(self):
        m = self.feed(self.motion(), 2.0, 0.0, ax=0.0)
        self.feed(m, 10.0, 0.08, shake=0.6, ax=-0.6)
        self.assertGreaterEqual(m.v, 0.0)
        self.feed(m, 10.0, 0.08, shake=0.6, ax=0.6)
        self.assertLessEqual(m.v, 0.85 * 0.08 + 1e-9)


if __name__ == "__main__":
    unittest.main()
