import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.delta2c import Delta2CStream
from autonomy.ekf import PoseEKF, tag_fix
from autonomy.encoders import FAULT, DEGRADED, EncoderHealth, EncoderOdometry
from autonomy.imu import ImuHeading, parse_imu_line
from autonomy.lidar_proc import OccupancyGrid, astar, corridor_clearance, filter_scan
from autonomy.mathutil import Pose2D, wrap
from autonomy.safety import SafetySupervisor
from autonomy.sim.kinsim import KinSim
from autonomy.types import DriveCommand, LidarScan, SensorFrame
from autonomy.vision import TagDetector


class ConfigTests(unittest.TestCase):
    def test_hardware_is_default_profile_and_webots_runs_everything(self):
        self.assertEqual(load_config()["profile"], "hardware")
        w = load_config(profile="webots")
        self.assertEqual(w["stage"], 6)
        self.assertTrue(all(w["features"][k] for k in ("camera", "imu", "encoders", "ekf", "lidar", "mechanism")))
        self.assertTrue(w["features"]["depth"])
        self.assertTrue(w["terrain"]["enabled"])
        self.assertEqual(w["terrain"]["limits"]["max_slope_deg"], 25.0)
        self.assertEqual(w["terrain"]["limits"]["max_side_slope_deg"], 25.0)
        hw = load_config(profile="hardware")
        self.assertTrue(hw["features"]["depth"])
        self.assertTrue(hw["terrain"]["enabled"])
        self.assertTrue(hw["depth"]["sync_camera_pitch"])
        for axis in ("x_m", "y_m", "z_m"):
            self.assertEqual(hw["camera"][axis], hw["depth"][axis], axis)
        self.assertEqual(hw["camera"]["y_m"], 0.30)

    def test_stage_features_are_cumulative(self):
        order = ["camera", "imu", "encoders", "ekf", "lidar", "mechanism"]
        for st in range(1, 7):
            f = load_config(stage=st)["features"]
            self.assertEqual([f[k] for k in order], [i < st for i in range(6)])
        self.assertFalse(load_config(stage=0)["features"]["motion"])


class VisionTests(unittest.TestCase):
    def test_pose_recovery_from_synthetic_image(self):
        cfg = load_config(profile="webots", stage=1)
        m = cfg["markers"][1]
        for dist, ang in ((3.0, 0.2), (4.0, -0.3), (2.5, 0.0)):
            x = m["x"] + math.cos(m["normal_yaw"] + ang) * dist
            y = m["y"] + math.sin(m["normal_yaw"] + ang) * dist
            yaw = math.atan2(m["y"] - y, m["x"] - x) + 0.1
            sim = KinSim(cfg, start=dict(x=x, y=y, yaw=yaw))
            obs = [o for o in TagDetector(cfg, sim.cam).observe(sim.render_camera(), 0) if o.id == 1]
            self.assertTrue(obs, f"tag not seen at {dist} m")
            fx, fy, fyaw = tag_fix(obs[0], sim.truth_markers[1])
            self.assertLess(math.hypot(fx - x, fy - y), 0.06 * dist)           # monocular error grows with range
            self.assertLess(abs(wrap(fyaw - yaw)), math.radians(3.0))

    def test_bearing_sign_left_is_positive(self):
        cfg = load_config(profile="webots", stage=1)
        m = cfg["markers"][1]
        n = m["normal_yaw"]
        x, y = m["x"] + 3.0 * math.cos(n), m["y"] + 3.0 * math.sin(n)
        face = math.atan2(m["y"] - y, m["x"] - x)                       # heading that looks straight at the tag

        def bearing(yaw):
            sim = KinSim(cfg, start=dict(x=x, y=y, yaw=yaw))
            sim.truth_markers[1].update(x=m["x"], y=m["y"], normal_yaw=n)
            return [o for o in TagDetector(cfg, sim.cam).observe(sim.render_camera(), 0) if o.id == 1][0].bearing
        self.assertAlmostEqual(bearing(face), 0.0, delta=0.03)
        self.assertGreater(bearing(face - 0.15), 0.05)                   # turned right (clockwise) -> tag is on the LEFT
        self.assertLess(bearing(face + 0.15), -0.05)


class ParserTests(unittest.TestCase):
    def test_imu_line(self):
        d = parse_imu_line("IMU,1250000,1.0,0.0,0.0,0.0,3,3,3,3")
        self.assertAlmostEqual(d["yaw"], 0.0)
        self.assertEqual((d["sys"], d["gyro"]), (3, 3))
        d = parse_imu_line("IMU,1,0.7071,0,0,0.7071,0,3,3,0", yaw_sign=-1.0)
        self.assertAlmostEqual(d["yaw"], -math.pi / 2, places=2)
        self.assertIsNone(parse_imu_line("IMU,garbage"))
        self.assertIsNone(parse_imu_line("IMU,1,0,0,0,0,3,3,3,3"))

    def _stream(self, **lidar):
        cfg = load_config(profile="hardware")
        cfg["lidar"].update(lidar)
        return Delta2CStream(cfg)

    def test_delta2c_scan_assembly_and_geometry(self):
        s = self._stream(mirror=False, yaw_deg=0.0)
        s.feed_line("STATUS,DELTA2C_STAGE1_BOOT", 0)
        for sid in (1, 2):
            s.feed_line(f"SCAN,{sid},5.00", sid)
            for a in range(0, 360, 2):
                s.feed_line(f"P,{sid},{a:.2f},1000.0,40,123", sid)
        sc = s.take_scan()
        self.assertEqual(len(sc.xy), 180)
        front = sc.xy[np.argmin(np.abs(np.degrees(np.arctan2(sc.xy[:, 1], sc.xy[:, 0]))))]
        self.assertAlmostEqual(front[0], 1.0 + 0.02, places=2)            # lidar.x_m offset added
        self.assertIsNone(s.take_scan())

    def test_mirror_and_yaw_offset(self):
        pt = lambda **k: self._stream(**k).to_robot([90.0], [1000.0])[0]
        a = pt(mirror=False, yaw_deg=0.0)
        self.assertGreater(a[1], 0.9)                                      # CCW sensor: 90 deg is the LEFT
        b = pt(mirror=True, yaw_deg=0.0)
        self.assertLess(b[1], -0.9)                                        # CW sensor: 90 deg is the RIGHT
        c = self._stream(mirror=False, yaw_deg=90.0).to_robot([0.0], [1000.0])[0]
        self.assertGreater(c[1], 0.9)                                      # sensor 0-axis mounted 90 deg to the left

    def test_bad_lines_do_not_crash(self):
        s = self._stream()
        for line in ("", "P,1,abc,2,3,4", "P,1,10", "STAT,1,2", "NET,AP,192.168.4.1", "XYZ", "SCAN,x,y"):
            s.feed_line(line, 0)
        self.assertGreater(s.bad, 3)

    def test_stat_and_health(self):
        s = self._stream()
        s.feed_line("STAT,100,50,2,1,5.00,12", 1.0)
        self.assertEqual(s.stat["checksum_err"], 2)
        h = s.health(921600, 1.0)
        self.assertIn("link_load", h)


class EstimationTests(unittest.TestCase):
    def test_ekf_tag_gating_rejects_outlier(self):
        cfg = load_config(profile="webots")
        e = PoseEKF(cfg)
        e.update_tag((1.0, 1.0, 0.0), 1.0, 0.0)
        e.update_tag((1.02, 0.98, 0.01), 1.0, 0.1)
        self.assertTrue(e.trusted)
        self.assertFalse(e.update_tag((5.0, 5.0, 2.0), 1.0, 0.2))
        self.assertEqual(e.rejected, 1)
        self.assertLess(abs(e.x[0] - 1.0), 0.1)

    def test_imu_zeroing_on_tag(self):
        cfg = load_config(profile="webots")
        imu = ImuHeading(cfg)
        imu.update(0.5, True, 0.0)
        self.assertIsNone(imu.world_yaw)
        imu.zero_world(1.5, weight=1.0)
        self.assertAlmostEqual(imu.world_yaw, 1.5)
        imu.update(0.7, True, 0.1)
        self.assertAlmostEqual(imu.world_yaw, 1.7)
        imu.update(0.7 + 3.0, True, 0.2)                                   # 172 degree jump: glitch, ignored
        self.assertEqual(imu.glitches, 1)

    def test_encoder_stall_and_slip_detection(self):
        cfg = load_config(profile="webots")
        odo, hl = EncoderOdometry(cfg), EncoderHealth(cfg)
        wl = wr = 0.0
        odo.update((wl, wr), 0.05)
        t = 0.0
        for i in range(80):                                                # right wheel stalls while commanded 0.2 m/s
            t += 0.05
            wl += 0.2 / cfg["robot"]["wheel_radius_m"] * 0.05
            odo.update((wl, wr), 0.05)
            hl.update(t, 0.05, 0.2, 0.2, odo, 0.0)
        self.assertEqual(hl.state, FAULT)
        self.assertEqual(hl.stalled, "right")
        odo, hl = EncoderOdometry(cfg), EncoderHealth(cfg)
        wl = wr = 0.0
        odo.update((wl, wr), 0.05)
        t = 0.0
        for i in range(40):                                                # encoders say we turn, IMU says we do not
            t += 0.05
            wl -= 0.1 / cfg["robot"]["wheel_radius_m"] * 0.05
            wr += 0.1 / cfg["robot"]["wheel_radius_m"] * 0.05
            odo.update((wl, wr), 0.05)
            hl.update(t, 0.05, -0.1, 0.1, odo, 0.0)
        self.assertEqual(hl.state, DEGRADED)
        self.assertLess(hl.trust, 1.0)


class SafetyAndLidarTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="webots", stage=5)

    def frame(self, t=1.0, **k):
        return SensorFrame(t=t, **k)

    def test_velocity_ramp_is_trapezoid_not_a_step(self):
        cfg = load_config(profile="webots", stage=1)
        s = SafetySupervisor(cfg)
        vs = []
        for i in range(30):
            vs.append(s.filter(i * 0.05, 0.05, DriveCommand(v=0.3), self.frame(i * 0.05)).v)
        self.assertLess(vs[0], 0.05)
        self.assertAlmostEqual(vs[-1], 0.3, places=2)
        slope = max(b - a for a, b in zip(vs, vs[1:])) / 0.05
        self.assertLessEqual(slope, cfg["safety"]["accel_mps2"] + 1e-6)
        down = []
        for i in range(30, 45):
            down.append(s.filter(i * 0.05, 0.05, DriveCommand(v=0.0), self.frame(i * 0.05)).v)
        self.assertEqual(down[-1], 0.0)
        self.assertGreater(max(a - b for a, b in zip([0.3] + down, down)) / 0.05, cfg["safety"]["accel_mps2"])  # ramp down is steeper

    def test_stops_for_obstacle_and_limits_speed(self):
        s = SafetySupervisor(self.cfg)
        near = np.array([[0.2, y] for y in np.linspace(-0.3, 0.3, 10)])     # inside the body-length + margin
        s.set_scan(LidarScan(1.0, near))
        self.assertEqual(s.filter(1.0, 0.05, DriveCommand(v=0.3), self.frame()).v, 0.0)
        s = SafetySupervisor(self.cfg)
        s.v_prev = 0.3
        mid = np.array([[0.36, y] for y in np.linspace(-0.3, 0.3, 10)])
        s.set_scan(LidarScan(1.0, mid))
        out = s.filter(1.0, 0.05, DriveCommand(v=0.3), self.frame())
        self.assertTrue(0.0 < out.v < 0.3)                                  # slowed, not stopped
        s = SafetySupervisor(self.cfg)
        s.set_scan(LidarScan(1.0, np.array([[1.6, y] for y in np.linspace(-0.3, 0.3, 10)])))
        self.assertGreater(s.filter(1.0, 0.05, DriveCommand(v=0.3), self.frame()).v, 0.0)

    def test_single_noisy_beam_does_not_stop_us(self):
        s = SafetySupervisor(self.cfg)
        s.set_scan(LidarScan(1.0, np.array([[0.4, 0.0], [5.0, 0.0]])))
        out = s.filter(1.0, 0.05, DriveCommand(v=0.2), self.frame())
        self.assertGreater(out.v, 0.0)

    def test_stale_lidar_stops(self):
        s = SafetySupervisor(self.cfg)
        s.set_scan(LidarScan(0.0, np.array([[5.0, 0.0]])))
        self.assertEqual(s.filter(3.0, 0.05, DriveCommand(v=0.2), self.frame(3.0)).v, 0.0)

    def test_manual_and_estop_and_link(self):
        s = SafetySupervisor(self.cfg)
        s.set_scan(LidarScan(1.0, np.array([[5.0, 0.0]])))
        for kw in ({"manual": True}, {"estop": True}, {"link_ok": False}):
            o = s.filter(1.0, 0.05, DriveCommand(v=0.2, w=0.1), self.frame(**kw))
            self.assertEqual((o.v, o.w), (0.0, 0.0), kw)

    def test_pwm_override_survives_safety_only_for_pure_turns(self):
        cfg = load_config(profile="hardware", stage=1)
        s = SafetySupervisor(cfg)
        for i in range(5):
            o = s.filter(i * 0.05, 0.05, DriveCommand(v=0.0, w=0.35, pwm_override=120), self.frame(i * 0.05))
        self.assertEqual(o.pwm_override, 120)
        o = s.filter(1.0, 0.05, DriveCommand(v=0.2, w=0.1, pwm_override=120), self.frame(1.0))
        self.assertIsNone(o.pwm_override)

    def test_astar_goes_around_obstacle(self):
        cfg = load_config(profile="webots", stage=5, overrides={"sim": {"obstacles": [{"x": 3.0, "y": 1.0, "r": 0.25}]}})
        sim = KinSim(cfg, start=dict(x=1.0, y=1.0, yaw=0.0))
        g = OccupancyGrid(cfg)
        for dx in (0.0, 1.0):
            sim.x = 1.0 + dx
            for _ in range(3):
                g.integrate(Pose2D(sim.x, sim.y, sim.yaw), filter_scan(sim.lidar_scan(), cfg).xy)
        p = astar(g, (1.0, 1.0), (5.0, 1.0))
        self.assertIsNotNone(p)
        self.assertGreater(max(abs(y - 1.0) for _, y in p), 0.3)
        self.assertFalse(g.blocked_world(*p[1]))


class SearchPwmTest(unittest.TestCase):
    def test_search_turn_uses_configured_pwm_on_hardware_profile(self):
        cfg = load_config(profile="hardware", stage=1, overrides={"search": {"turn_pwm": 133}})
        core = AutonomyCore(cfg)
        core.start(0.0)
        out = None
        for i in range(120):
            out = core.step(SensorFrame(t=i * 0.05, link_ok=True))
            if abs(out.w) > 0.2:
                break
        self.assertEqual(out.pwm_override, 133)
        self.assertIn(core.status["nav"], ("SEARCH_SCAN", "SEARCH_AIM", "SEARCH_SWEEP", "SEARCH_TURN"))   # SEARCH_SCAN: the first 360 turn (scan_first is on for the rover)


if __name__ == "__main__":
    unittest.main()
