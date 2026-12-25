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
        # the mount is pinned here: the base z_m in robot.yaml is the REAL rover's and is edited for it. Pinned to the Webots rover's camera (0.6 m, 12 deg down):
        # a 0.2 m high camera looking level sees no pit at all (only the far lip), and the craters need depth >= depth.crater_min_depth (0.20 m), so the test pit is 0.30 m deep
        self.cfg = cfg_(depth={"enabled": True, "min_range_m": 0.3, "stride": 1, "z_m": 0.6, "pitch_deg": 12.0})
        self.sim = KinSim(self.cfg, start=dict(x=3.0, y=1.5, yaw=0.0))
        self.sim.obstacles = [dict(x=4.0, y=1.8, r=0.15)]
        self.sim.craters = [dict(x=4.6, y=1.4, r=0.3, depth=0.30)]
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
        wrong["depth"] = dict(self.cfg["depth"], z_m=self.cfg["depth"]["z_m"] + 0.03,   # processor believes a wrong height
                              floor_fit=dict(self.cfg["depth"]["floor_fit"], enabled=False))   # (the live fit would correct it)
        bad = DepthProcessor(wrong).process(img).floor_residual
        self.assertLess(abs(good), 0.01)
        self.assertGreater(abs(bad - good), 0.015)


class LiveFloorFitTests(unittest.TestCase):
    """Found on the rover: depth.pitch_deg 0.0 for a mount tilted 4.5 deg showed 100s of craters on a flat floor."""

    # 4.5 deg used to give 100s of false craters; since depth.crater_min_depth is 0.20 m (and the range is capped at 2.5 m) a 4.5 deg error is only 0.2 m
    # at the far end, below the threshold - the safe direction. 9 deg (0.4 m at 2.5 m) still shows the bug the live fit exists for.
    TILT_ERROR_DEG = 9.0

    def setUp(self):
        # mount and crater_min_depth pinned to the rover the bug was found on (the webots profile has the 0.6 m high mount since 2026-12-23);
        # target_rows 0: else stride 1 is not used (since 2026-12-24 the picture is thinned to about 60 rows)
        self.cfg = cfg_(depth={"enabled": True, "min_range_m": 0.3, "stride": 1, "target_rows": 0, "x_m": 0.0, "y_m": 0.011, "z_m": 0.199, "pitch_deg": 8.0, "crater_min_depth": 0.05})
        self.sim = KinSim(self.cfg, start=dict(x=3.0, y=1.5, yaw=0.0))     # renders with the TRUE mount (pitch 8 deg)
        self.sim.obstacles, self.sim.craters = [], []

    def believing(self, fit):
        """A processor whose config has the mount tilt wrong by TILT_ERROR_DEG (what an uncalibrated rover has)."""
        import copy
        cfg = copy.deepcopy(dict(self.cfg))
        cfg["depth"] = dict(self.cfg["depth"], pitch_deg=8.0 + self.TILT_ERROR_DEG, floor_fit=dict(self.cfg["depth"]["floor_fit"], enabled=fit))
        return DepthProcessor(cfg)

    def test_a_tilt_error_without_the_fit_shows_holes_on_flat_floor(self):
        r = self.believing(False).process(self.sim.render_depth())
        self.assertGreater(len(r.edges), 20)                                # the bug: the reason the fit exists (craters are judged against the local floor since 3232880: the false holes are drop-offs now)

    def test_the_live_fit_removes_them(self):
        dp = self.believing(True)
        r = dp.process(self.sim.render_depth())
        self.assertEqual((len(r.craters), len(r.edges)), (0, 0))
        self.assertAlmostEqual(r.floor_fit["dpitch_deg"], -self.TILT_ERROR_DEG, delta=0.7)    # and reports how wrong the config was

    def test_a_real_pit_is_still_found_with_the_fit_on(self):
        self.sim.craters = [dict(x=4.6, y=1.4, r=0.3, depth=0.10)]          # 0.10 belongs to the 0.2 m high mount of setUp: it cannot see into a 0.30 m deep pit
        r = self.believing(True).process(self.sim.render_depth())
        self.assertGreater(len(r.craters), 3)

    def test_a_rock_is_still_found_with_the_fit_on(self):
        self.sim.obstacles = [dict(x=4.0, y=1.8, r=0.15)]
        r = self.believing(True).process(self.sim.render_depth())
        d = np.hypot(r.obstacles[:, 0] - 1.0, r.obstacles[:, 1] - 0.3)
        self.assertLess(d.min(), 0.2)

    def test_a_wall_filling_the_image_is_not_taken_for_the_floor(self):
        class Wall:                                                       # a vertical plane 1.5 m ahead in every pixel
            depth = np.full((120, 160), 1.5, dtype=np.float32)
            fx = fy = 120.0
            cx, cy = 80.0, 60.0
        dp = self.believing(True)
        r = dp.process(Wall())
        self.assertIsNone(r.floor_fit)                                    # rejected: the configured plane stays

    def test_a_table_top_just_below_the_camera_is_not_taken_for_the_floor(self):
        """Found in the workshop: the biggest level plane in the lower rows was a table top 6 cm below the camera, not the floor."""
        H, W, fy, cy = 120, 160, 120.0, 60.0
        rows = np.arange(H, dtype=np.float32)[:, None]
        with np.errstate(divide="ignore", invalid="ignore"):
            depth = np.where(rows > cy + 1, 0.06 / ((rows - cy) / fy), 0.0).astype(np.float32).repeat(W, 1)     # level plane 6 cm below
        depth[depth > 3.0] = 0.0
        fr = type("F", (), dict(depth=depth, fx=fy, fy=fy, cx=W / 2.0, cy=cy))()
        dp = DepthProcessor(self.cfg)
        self.assertAlmostEqual(dp.fit_floor(fr, 0.5, (0.2, 3.0))["z_m"], 0.06, delta=0.02)        # without the prior it IS what gets fitted
        self.assertIsNone(dp.fit_floor(fr, 0.5, (0.2, 3.0), prior_pitch_deg=0.0, max_angle_deg=8.0, prior_z_m=self.cfg["depth"]["z_m"], max_z_dev_m=0.10))
        self.assertIsNone(dp.process(fr).floor_fit)                                                     # and the live fit keeps the configured plane

    def test_one_bad_frame_does_not_move_the_floor(self):
        dp = self.believing(True)
        img = self.sim.render_depth()
        for _ in range(7):
            dp.process(img)
        before = dp.process(img).floor_fit["pitch_deg"]
        bad = self.sim.render_depth()
        bad.depth = bad.depth + np.random.default_rng(1).normal(0, 0.3, bad.depth.shape).astype(np.float32)   # a garbage frame
        for _ in range(3):
            dp.process(bad)
        after = dp.process(img).floor_fit["pitch_deg"]
        self.assertAlmostEqual(before, after, delta=0.5)


class YoloTests(unittest.TestCase):
    def test_projection_puts_rock_and_crater_on_the_map(self):
        # camera pinned to a low level mount: the Webots profile camera (0.6 m, 12 deg down) cannot see the floor contact of a rock 1 m away (box cut at the
        # image bottom: placed by its width, ~0.16 m off), which is a different case (GroundProjector._project_cut) from what this test checks
        cfg = cfg_(yolo={"enabled": True}, camera={"z_m": 0.2, "pitch_deg": 0.0})
        sim = KinSim(cfg, start=dict(x=3.0, y=1.5, yaw=0.0))
        sim.obstacles = [dict(x=4.0, y=1.5, r=0.15)]
        sim.craters = [dict(x=5.0, y=1.2, r=0.3)]
        gp = GroundProjector(cfg, sim.cam)
        out = {d.kind: gp.project_disc(d, cfg["yolo"]["nominal_r"]) for d in sim_detections(sim, drop=0, px_noise=0)}
        self.assertAlmostEqual(out["rock"][0], 1.0, delta=0.08)
        self.assertAlmostEqual(out["rock"][1], 0.0, delta=0.05)
        self.assertAlmostEqual(out["crater"][0], 2.0, delta=0.35)
        self.assertAlmostEqual(out["crater"][1], -0.3, delta=0.15)

    def test_a_rock_cut_off_by_the_image_edge_counts_from_the_camera_not_the_rover_middle(self):
        """The camera sits 0.2 m ahead and 0.16 m left of the middle: a rock straight ahead was put 0.16 m to the right of where it is."""
        cfg = cfg_(yolo={"enabled": True}, camera={"x_m": 0.2, "y_m": 0.16, "z_m": 0.6, "pitch_deg": 12.0})
        sim = KinSim(cfg, start=dict(x=3.0, y=1.5, yaw=0.0))
        gp = GroundProjector(cfg, sim.cam)
        for left in (-0.1, 0.0, 0.15):
            sim.obstacles = [dict(x=4.0, y=1.5 + left, r=0.15)]
            det = sim_detections(sim, drop=0, px_noise=0)[0]
            x, y, _ = gp.project_disc(det, cfg["yolo"]["nominal_r"])
            self.assertTrue(det.cut)
            self.assertAlmostEqual(x, 1.0, delta=0.08)
            self.assertAlmostEqual(y, left, delta=0.05)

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
        # camera pinned to a low level mount: the Webots profile camera (0.6 m, 12 deg down) cannot see the floor contact of a rock 1 m away (box cut at the
        # image bottom: placed by its width, ~0.16 m off), which is a different case (GroundProjector._project_cut) from what this test checks
        cfg = cfg_(yolo={"enabled": True, "backend": "sim"}, camera={"z_m": 0.2, "pitch_deg": 0.0})
        sim = KinSim(cfg, start=dict(x=3.0, y=1.5, yaw=0.0))
        sim.obstacles = [dict(x=4.8, y=1.6, r=0.15)]       # 1.8 m: at 1.2 m the high mount (0.6 m) no longer sees where the rock meets the floor
        ym = YoloManager(cfg, sim.cam)
        for k in range(3):
            ym.submit(None, float(k), (sim.x, sim.y, sim.yaw), lambda: sim_detections(sim, drop=0))
            ym.integrate(ym.poll(), sim.cam.hfov)
        rocks = [i for i in ym.map.confirmed() if i["kind"] == "rock"]
        self.assertEqual(len(rocks), 1)
        self.assertAlmostEqual(rocks[0]["x"], 4.8, delta=0.12)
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
