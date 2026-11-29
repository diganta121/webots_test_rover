"""Depth camera, YOLO pipeline (simulated detector), ground projection calibration, obstacle map, visual odometry.
python -m unittest tests.test_perception -v"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.config import load_config
from autonomy.depth import DepthProcessor
from autonomy.sim.kinsim import KinSim
from autonomy.sim.simdetect import sim_detections
from autonomy.vo import GroundVO
from autonomy.yolo import Detection, GroundProjector, ObstacleMap, YoloManager


def cfg_(**ov):
    base = {"sim": {"obstacles": [], "craters": []}}
    for k, v in ov.items():
        base.setdefault(k, {}).update(v)
    return load_config(profile="webots", stage=5, overrides=base)


class DepthTests(unittest.TestCase):
    def setUp(self):
        self.cfg = cfg_(depth={"enabled": True, "min_range_m": 0.3, "stride": 1})
        self.sim = KinSim(self.cfg, start=dict(x=3.0, y=1.5, yaw=0.0))
        self.sim.obstacles = [dict(x=4.0, y=1.8, r=0.15)]
        self.sim.craters = [dict(x=4.6, y=1.4, r=0.3, depth=0.10)]
        self.dp = DepthProcessor(self.cfg)

    def test_rock_found_where_it_is(self):
        r = self.dp.process(self.sim.render_depth())
        d = np.hypot(r.obstacles[:, 0] - 1.0, r.obstacles[:, 1] - 0.3)
        self.assertLess(d.min(), 0.2)                                    # near face of the rock at (1.0, 0.3) robot frame

    def test_crater_found_and_lidar_blind_to_it(self):
        r = self.dp.process(self.sim.render_depth())
        self.assertGreater(len(r.craters), 3)
        c = r.craters.mean(axis=0)
        self.assertAlmostEqual(c[0], 1.75, delta=0.25)                   # a low camera sees the far half of the pit
        self.assertAlmostEqual(c[1], -0.1, delta=0.3)
        scan = self.sim.lidar_scan()                                     # a 2D LiDAR does not see the hole
        near = np.hypot(scan.xy[:, 0] - 1.6, scan.xy[:, 1] + 0.1) < 0.3
        self.assertEqual(int(near.sum()), 0)

    def test_floor_fit_recovers_height_and_pitch(self):
        self.sim.obstacles, self.sim.craters = [], []
        self.cfg["depth"]["pitch_deg"] = 8.0
        fit = self.dp.fit_floor(self.sim.render_depth())
        self.assertAlmostEqual(fit["z_m"], self.cfg["depth"]["z_m"], delta=0.01)
        self.assertAlmostEqual(fit["pitch_deg"], 8.0, delta=0.5)

    def test_wrong_floor_extrinsics_show_in_the_residual(self):
        self.sim.obstacles, self.sim.craters = [], []
        img = self.sim.render_depth()
        good = self.dp.process(img).floor_residual
        import copy
        wrong = copy.deepcopy(dict(self.cfg))
        wrong["depth"] = dict(self.cfg["depth"], z_m=self.cfg["depth"]["z_m"] + 0.03)   # processor believes a wrong height
        bad = DepthProcessor(wrong).process(img).floor_residual
        self.assertLess(abs(good), 0.01)
        self.assertGreater(abs(bad - good), 0.015)


class YoloTests(unittest.TestCase):
    def test_projection_puts_rock_and_crater_on_the_map(self):
        cfg = cfg_(yolo={"enabled": True})
        sim = KinSim(cfg, start=dict(x=3.0, y=1.5, yaw=0.0))
        sim.obstacles = [dict(x=4.0, y=1.5, r=0.15)]
        sim.craters = [dict(x=5.0, y=1.2, r=0.3)]
        gp = GroundProjector(cfg, sim.cam)
        out = {d.kind: gp.project_disc(d, cfg["yolo"]["nominal_r"]) for d in sim_detections(sim, drop=0, px_noise=0)}
        self.assertAlmostEqual(out["rock"][0], 1.0, delta=0.08)
        self.assertAlmostEqual(out["rock"][1], 0.0, delta=0.05)
        self.assertAlmostEqual(out["crater"][0], 2.0, delta=0.35)
        self.assertAlmostEqual(out["crater"][1], -0.3, delta=0.15)

    def test_pitch_calibration_from_one_rock(self):
        cfg = cfg_(camera={"pitch_deg": 6.0, "z_m": 0.35})
        sim = KinSim(cfg, start=dict(x=3.0, y=1.5, yaw=0.0))
        sim.obstacles = [dict(x=4.5, y=1.5, r=0.15)]
        det = [d for d in sim_detections(sim, drop=0, px_noise=0) if d.kind == "rock"][0]
        wrong = dict(cfg)
        wrong_cfg = load_config(profile="webots", overrides={"camera": {"pitch_deg": 0.0, "z_m": 0.35}})
        p = GroundProjector(wrong_cfg, sim.cam).calibrate_pitch(det.box[3], 1.5 - 0.15)
        self.assertAlmostEqual(p, 6.0, delta=0.6)

    def test_obstacle_map_merges_and_forgets_false_positives(self):
        cfg = cfg_()
        om = ObstacleMap(cfg)
        for k in range(5):
            om.observe("rock", 2.0 + 0.02 * k, 1.0, 0.15, 0.8, k)
        om.observe("rock", 3.5, 1.0, 0.15, 0.6, 6)                      # one-off false positive
        self.assertEqual(len(om.items), 2)
        self.assertEqual(len(om.confirmed()), 1)
        for k in range(12):                                             # looking at it, nothing there
            om.mark_missed((2.5, 1.0, 0.0), 1.0, 5.0, set())
        self.assertEqual(len([i for i in om.items if abs(i["x"] - 3.5) < 0.1]), 0)
        self.assertEqual(len(om.items), 1)

    def test_manager_end_to_end_with_sim_backend(self):
        cfg = cfg_(yolo={"enabled": True, "backend": "sim"})
        sim = KinSim(cfg, start=dict(x=3.0, y=1.5, yaw=0.0))
        sim.obstacles = [dict(x=4.2, y=1.6, r=0.15)]
        ym = YoloManager(cfg, sim.cam)
        for k in range(3):
            ym.submit(None, float(k), (sim.x, sim.y, sim.yaw), lambda: sim_detections(sim, drop=0))
            ym.integrate(ym.poll(), sim.cam.hfov)
        rocks = [i for i in ym.map.confirmed() if i["kind"] == "rock"]
        self.assertEqual(len(rocks), 1)
        self.assertAlmostEqual(rocks[0]["x"], 4.2, delta=0.12)
        self.assertAlmostEqual(rocks[0]["y"], 1.6, delta=0.12)

    def test_missing_model_disables_cleanly(self):
        off = {"pothole": {"enabled": False}, "objects": {"enabled": False}}       # the shipped extra models would find their weights in models/
        cfg = load_config(profile="hardware", overrides={"yolo": {"enabled": True, "backend": "auto", "model": "models/none.pt", "models": off}})
        self.assertEqual(cfg["yolo"]["backend"], "none")
        ym = YoloManager(cfg, KinSim(cfg_()).cam)
        ym.submit(np.zeros((10, 10, 3), np.uint8), 0.0, (0, 0, 0))
        self.assertIsNone(ym.poll())
        self.assertTrue(ym.error)


class VOTests(unittest.TestCase):
    def test_vo_tracks_floor_motion(self):
        cfg = cfg_(sim={"floor_texture": True}, camera={"pitch_deg": 12.0, "z_m": 0.35})
        sim = KinSim(cfg, start=dict(x=3.0, y=2.0, yaw=0.3))
        vo = GroundVO(cfg, sim.cam)
        vo.update(sim.render_camera(), 0.0)
        tot_true = 0.0
        for k, (ds, dth) in enumerate([(0.05, 0.0), (0.05, 0.02), (0.06, -0.03), (0.0, 0.05), (0.05, 0.0)] * 2):
            sim.x += ds * math.cos(sim.yaw + dth / 2)
            sim.y += ds * math.sin(sim.yaw + dth / 2)
            sim.yaw += dth
            tot_true += ds
            r = vo.update(sim.render_camera(), (k + 1) * 0.1)
            self.assertTrue(r["ok"], r["reason"])
            self.assertAlmostEqual(r["dx"], ds, delta=0.006)
            self.assertAlmostEqual(r["dth"], dth, delta=0.006)
        self.assertAlmostEqual(vo.total, tot_true, delta=0.03)

    def test_vo_reports_failure_on_featureless_floor(self):
        cfg = cfg_(camera={"pitch_deg": 12.0, "z_m": 0.35})          # flat grey floor
        sim = KinSim(cfg, start=dict(x=3.0, y=2.0, yaw=0.3))
        vo = GroundVO(cfg, sim.cam)
        vo.update(sim.render_camera(), 0.0)
        sim.x += 0.05
        r = vo.update(sim.render_camera(), 0.1)
        self.assertFalse(r["ok"])


if __name__ == "__main__":
    unittest.main()
