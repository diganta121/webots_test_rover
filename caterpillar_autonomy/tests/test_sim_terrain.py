"""SIM-01 / SIM-02: seeded terrain in the kinematic simulator (autonomy/sim/terrain.py) and the Webots terrain worlds.
python -m unittest tests.test_sim_terrain -v"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.config import load_config  # noqa: E402
from autonomy.imu import G  # noqa: E402
from autonomy.sim.kinsim import KinSim, SimIO  # noqa: E402
from autonomy.sim.terrain import PRESETS, Terrain, lookup  # noqa: E402
from autonomy.types import DriveCommand  # noqa: E402
from tests.harness import test_overrides  # noqa: E402

RAMP_X0 = 3.0                       # a 10 deg ramp along +x from x = 3.0 up to 0.35 m, then a long flat top
RAMP = {"type": "hill", "x": RAMP_X0 + 1.985 + 1.0, "y": 2.5, "yaw_deg": 0, "height": 0.35, "angle_deg": 10.0, "top_m": 2.0,
        "width_m": 3.0, "side_deg": 10.0}


def cfg_with(features, start=(1.5, 2.5, 0.0), **terrain):
    ov = test_overrides(dict(x=start[0], y=start[1], yaw=start[2]))
    tc = {"enabled": True, "features": features, "edge_fade_m": 0.0, "clear_start_m": 0.0, "craters_from_layout": False,
          "depth": {"noise": False}}
    tc.update(terrain)
    ov["sim"]["terrain"] = tc
    ov["depth"] = {"enabled": True, "min_range_m": 0.3, "max_range_m": 6.0, "pitch_deg": 15.0, "z_m": 0.30, "x_m": 0.1, "y_m": 0.0}
    return load_config(profile="webots", stage=4, overrides=ov)


def sim_at(cfg, x, y, yaw):
    s = KinSim(cfg, seed=1, start=dict(x=x, y=y, yaw=yaw))
    return s


def drive(s, v, secs, dt=0.05, w=0.0):
    for _ in range(int(secs / dt)):
        s.step(dt, DriveCommand(v=v, w=w))


class GeneratorTests(unittest.TestCase):
    def test_off_by_default(self):
        cfg = load_config(profile="webots", stage=4, overrides=test_overrides())
        self.assertIsNone(Terrain.from_config(cfg))
        self.assertIsNone(KinSim(cfg).terrain)

    def test_same_seed_same_ground(self):
        a, b, c = (Terrain(PRESETS["medium"], seed=s) for s in (3, 3, 4))
        x, y = np.meshgrid(np.linspace(0, 9, 50), np.linspace(0, 5, 30))
        self.assertTrue(np.array_equal(a.height(x, y), b.height(x, y)))
        self.assertGreater(np.abs(a.height(x, y) - c.height(x, y)).max(), 1e-3)

    def test_walls_and_start_are_flat(self):
        cfg = cfg_with(None, edge_fade_m=0.6, clear_start_m=0.7, preset="hard")
        T = Terrain.from_config(cfg)
        sp = cfg["start_pose"]
        self.assertAlmostEqual(T.height(sp["x"], sp["y"]), 0.0, places=6)
        for m in cfg["markers"].values():
            self.assertAlmostEqual(T.height(m["x"], m["y"]), 0.0, places=6)

    def test_truth_layers(self):
        feats = [RAMP, {"type": "step", "x": 7.0, "y": 1.0, "yaw_deg": 0, "length_m": 0.6, "width_m": 0.6, "height": 0.20},
                 {"type": "hill", "x": 7.0, "y": 4.0, "yaw_deg": 0, "height": 0.3, "angle_deg": 35, "top_m": 0.4, "width_m": 0.4},
                 {"type": "rock", "x": 1.5, "y": 1.0, "r": 0.15, "h": 0.18}]
        T = Terrain(feats, jitter=False)
        L = T.truth_layers(dict(max_slope_deg=20, max_step_m=0.06, max_drop_m=0.10))
        self.assertFalse(lookup(L, 4.0, 2.5))                         # on the 10 deg ramp
        self.assertEqual(int(lookup(L, 4.0, 2.5, "reason")), 0)
        self.assertEqual(int(lookup(L, 7.3, 1.0, "reason")), 5)       # 20 cm vertical edge: drop (> max_drop)
        self.assertEqual(int(lookup(L, 7.0 - 0.2 - 0.3 / math.tan(math.radians(35)) / 2, 4.0, "reason")), 1)   # 35 deg flank
        self.assertEqual(int(lookup(L, 1.5, 1.0, "reason")), 7)
        self.assertAlmostEqual(float(lookup(L, 4.0, 2.5, "slope_deg")), 10.0, delta=0.3)


class KinsimTerrainTests(unittest.TestCase):
    def test_ramp_depth_matches_the_analytic_value(self):
        cfg = cfg_with([RAMP])
        s = sim_at(cfg, 1.8, 2.5, 0.0)                                  # on the flat floor, looking up the ramp
        fr = s.render_depth()
        dc = cfg["depth"]
        h, w = fr.depth.shape
        self.assertEqual((w, h), (160, 96))
        th = math.radians(dc["pitch_deg"])
        C = np.array([s.x + dc["x_m"], s.y, s.z + dc["z_m"]])
        uu, vv = np.meshgrid(np.arange(w), np.arange(h))
        xn, yn = (uu - fr.cx) / fr.fx, (vv - fr.cy) / fr.fy
        fwd = np.array([math.cos(th), 0, -math.sin(th)])
        right, down = np.array([0.0, -1.0, 0.0]), np.cross(fwd, np.array([0.0, -1.0, 0.0]))
        D = fwd[None, None] + right[None, None] * xn[..., None] + down[None, None] * yn[..., None]
        ta = math.tan(math.radians(10))
        t_floor = np.where(D[..., 2] < 0, -C[2] / D[..., 2], np.inf)
        t_ramp = (C[2] - (C[0] - RAMP_X0) * ta) / (D[..., 0] * ta - D[..., 2])
        x_ramp = C[0] + t_ramp * D[..., 0]
        z_ramp = C[2] + t_ramp * D[..., 2]
        t = np.where((C[0] + t_floor * D[..., 0]) < RAMP_X0, t_floor, np.where((t_ramp > 0) & (z_ramp < 0.35), t_ramp, np.inf))
        ok = (fr.depth > 0) & np.isfinite(t) & (np.abs(C[1] + t * D[..., 1] - 2.5) < 1.2) & (np.abs(x_ramp - RAMP_X0) > 0.05)
        self.assertGreater(ok.sum(), 2000)
        err = np.abs(fr.depth[ok] - t[ok])
        self.assertLess(float(np.median(err)), 0.002)
        self.assertLess(float(np.percentile(err, 99)), 0.01)
        self.assertEqual(s.last_gray[1].shape, fr.depth.shape)          # gray registered to the depth

    def test_pitch_on_a_10_deg_ramp_is_10_deg_and_the_imu_sees_it(self):
        cfg = cfg_with([RAMP])
        s = sim_at(cfg, RAMP_X0 + 1.0, 2.5, 0.0)                        # whole wheelbase on the ramp
        self.assertAlmostEqual(math.degrees(s.pitch_extra), 10.0, delta=0.05)
        self.assertAlmostEqual(math.degrees(s.roll_extra), 0.0, delta=0.05)
        acc = np.mean([s.imu_sample().acc for _ in range(200)], 0)
        self.assertAlmostEqual(acc[0], G * math.sin(math.radians(10)), delta=0.1)
        self.assertAlmostEqual(acc[2], G * math.cos(math.radians(10)), delta=0.1)
        s2 = sim_at(cfg, RAMP_X0 + 1.0, 2.5, math.pi / 2)              # across the ramp: roll, left side (uphill, -x) ... down
        self.assertAlmostEqual(abs(math.degrees(s2.roll_extra)), 10.0, delta=0.05)
        self.assertLess(s2.roll_extra, 0)                               # facing +y the left side points to -x (downhill): left down
        cam = np.mean([s.cam_imu_sample().acc for _ in range(200)], 0)  # D435i: +g up in the optical frame; camera pitched 15 deg down
        p = math.radians(15 - 10)                                       # on a 10 deg ramp it looks 5 deg below the horizon
        self.assertAlmostEqual(cam[1], -G * math.cos(p), delta=0.1)
        self.assertAlmostEqual(cam[2], -G * math.sin(p), delta=0.1)      # up has a backward component when looking down

    def test_driving_up_the_ramp_follows_the_ground(self):
        cfg = cfg_with([RAMP])
        s = sim_at(cfg, RAMP_X0 - 0.5, 2.5, 0.0)
        drive(s, 0.3, 6.0)
        self.assertGreater(s.x, RAMP_X0 + 0.6)
        self.assertAlmostEqual(s.z, (s.x - RAMP_X0) * math.tan(math.radians(10)), delta=0.01)
        self.assertFalse(s.collided)
        self.assertEqual([e for e in s.terrain_events if e["kind"] != "crater"], [])

    def test_a_20cm_step_blocks_and_a_20cm_drop_is_a_fall(self):
        step = {"type": "step", "x": 4.0, "y": 2.5, "yaw_deg": 0, "length_m": 1.0, "width_m": 2.0, "height": 0.20}
        cfg = cfg_with([step])
        s = sim_at(cfg, 2.8, 2.5, 0.0)
        drive(s, 0.3, 5.0)
        self.assertLess(s.x, 3.5 - 0.75 * 0.24 / 2 + 0.02)              # front wheels stopped at the face
        self.assertEqual([e["kind"] for e in s.terrain_events], ["step_blocked"])
        self.assertTrue(s.collided)
        s = sim_at(cfg, 4.0, 2.5, 0.0)                                  # on top: drive off the edge
        self.assertAlmostEqual(s.z, 0.20, places=6)
        drive(s, 0.3, 4.0)
        kinds = [e["kind"] for e in s.terrain_events]
        self.assertIn("fall", kinds)                                    # (the short rosbot wheelbase also noses over: tip_over)
        self.assertTrue(s.collided)

    def test_small_step_is_climbed(self):
        step = {"type": "step", "x": 4.0, "y": 2.5, "yaw_deg": 0, "length_m": 1.0, "width_m": 2.0, "height": 0.04}
        s = sim_at(cfg_with([step]), 2.8, 2.5, 0.0)
        drive(s, 0.3, 4.0)
        self.assertGreater(s.x, 3.8)
        self.assertFalse(s.collided)

    def test_steep_side_slope_tips_over(self):
        bank = {"type": "hill", "x": 4.5, "y": 3.5, "yaw_deg": 0, "height": 0.6, "angle_deg": 40, "top_m": 4.0, "width_m": 0.3,
                "side_deg": 40}
        s = sim_at(cfg_with([bank]), 3.0, 3.5 - 0.15 - 0.30, 0.0)        # along the 40 deg flank of a long bank
        drive(s, 0.25, 6.0)
        self.assertIn("tip_over", [e["kind"] for e in s.terrain_events])
        self.assertTrue(s.tipped)

    def test_too_steep_to_climb_makes_no_progress(self):
        hill = {"type": "hill", "x": 5.0, "y": 2.5, "yaw_deg": 0, "height": 0.5, "angle_deg": 30, "top_m": 1.0, "width_m": 2.0}
        s = sim_at(cfg_with([hill], physical={"tip_pitch_deg": 50}), 3.0, 2.5, 0.0)
        drive(s, 0.3, 12.0)
        self.assertLess(math.degrees(s.pitch_extra), 29.0)
        self.assertLess(s.x, 5.0 - 0.5 - 0.5 / math.tan(math.radians(30)) + 0.6)

    def test_lidar_sees_a_hill_but_not_a_pit(self):
        hill = {"type": "hill", "x": 4.5, "y": 2.5, "yaw_deg": 0, "height": 0.4, "angle_deg": 25, "top_m": 0.4, "width_m": 1.0}
        pit = {"type": "step", "x": 4.5, "y": 2.5, "yaw_deg": 0, "length_m": 1.0, "width_m": 1.0, "height": -0.3}
        for feat, seen in ((hill, True), (pit, False)):
            s = sim_at(cfg_with([feat]), 2.5, 2.5, 0.0)
            sc = s.lidar_scan()
            ahead = sc.xy[(np.abs(sc.xy[:, 1]) < 0.1) & (sc.xy[:, 0] > 0)]
            near = ahead[:, 0].min() if len(ahead) else 99.0
            if seen:                                                     # the scan plane (0.13 m) meets the 25 deg flank 0.28 m up it
                self.assertAlmostEqual(near, 4.5 - 0.2 - 0.4 / math.tan(math.radians(25)) + 0.13 / math.tan(math.radians(25)) - 2.5,
                                       delta=0.08)
            else:
                self.assertGreater(near, 6.0)                            # the far wall

    def test_simio_frame_carries_the_terrain_extras(self):
        cfg = cfg_with([RAMP], imu="realsense")
        io = SimIO(cfg, seed=0, start=dict(x=RAMP_X0 + 1.0, y=2.5, yaw=0.0))
        io.advance(0.05)
        f = io.read_frame()
        self.assertEqual(f.aux["imu_src"], "realsense")
        self.assertEqual(len(f.aux["truth3d"]), 6)
        g = np.array(f.aux["cam_gravity"][1:])
        self.assertAlmostEqual(float(np.linalg.norm(g)), 1.0, places=6)
        self.assertAlmostEqual(g[1], math.cos(math.radians(5)), delta=1e-3)     # camera 15 deg down on a 10 deg ramp: 5 deg net
        self.assertIsNotNone(f.depth)
        self.assertEqual(f.aux["rs_gray"][1].shape, f.depth.depth.shape)

    def test_preset_world_render_times(self):
        import time
        for name in ("easy", "medium", "hard"):
            cfg = cfg_with(None, preset=name, edge_fade_m=0.6, clear_start_m=0.7, depth={"noise": True})
            s = KinSim(cfg, seed=0)
            s.render_depth()
            t0 = time.perf_counter()
            for _ in range(5):
                s.render_depth()
            ms = (time.perf_counter() - t0) / 5 * 1000
            self.assertLess(ms, 150.0, name)                             # report-level guard only (the laptop is shared)


class WebotsWorldTests(unittest.TestCase):
    """tools/make_terrain_world.py: the ElevationGrid is the kinsim generator sampled at its nodes; the D435 devices are there."""

    def test_elevation_grid_is_the_same_ground(self):
        import re
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
        from make_terrain_world import build
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        src = open(os.path.join(root, "worlds", "lunar_arena.wbt"), encoding="utf-8").read()
        text, T, cfg = build("hard", src, res=0.1)
        self.assertEqual(text.count("{"), text.count("}"))
        m = re.search(r"xDimension (\d+)\s+xSpacing ([\d.]+)\s+yDimension (\d+)\s+ySpacing ([\d.]+)\s+thickness [\d.]+\s+height \[(.*?)\]", text, re.S)
        nx, ny = int(m.group(1)), int(m.group(3))
        H = np.array(m.group(5).split(), float).reshape(ny, nx)
        X, Y = np.meshgrid(T.x0 + np.arange(nx) * 0.1, T.y0 + np.arange(ny) * 0.1)
        self.assertLess(np.abs(H - T.height(X, Y)).max(), 0.0006)
        for dev in ('name "camera depth"', 'name "camera ir"', 'name "camera accelerometer"', 'name "camera gyro"', "supervisor TRUE",
                    'contactMaterial "sand"', "fieldOfView 1.5184"):
            self.assertIn(dev, text)
        self.assertEqual(text.count('name "rock_'), len(T.rocks))
        self.assertEqual(text.count("DEF marker_"), len(cfg["markers"]))


if __name__ == "__main__":
    unittest.main()
