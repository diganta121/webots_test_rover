"""tools/calib_sweep.py (calibration sweep) and the two simulator truth options it needs (sim.camera_true.cx_shift_px / cy_shift_px, sim.depth_true).
python -m unittest tests.test_calib_sweep -v   (about 40 s)"""
import math
import os
import sys
import unittest

import yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tests.apprun import SimApp
from tests.harness import front_of_cfg

import calib_sweep as CS  # noqa: E402

NOISE0 = {"marker_noise_m": 0.0, "marker_noise_deg": 0.0}


def levels():
    with open(os.path.join(CS.HERE, "calib_sweep.yaml"), encoding="utf-8") as fh:
        return yaml.safe_load(fh)


class SweepBookkeeping(unittest.TestCase):
    def test_every_case_has_a_unique_name_and_the_error_is_config_minus_truth(self):
        Y = levels()
        cases = CS.all_cases(Y)
        names = [c["name"] for c in cases]
        self.assertEqual(len(names), len(set(names)))
        c = next(c for c in cases if c["name"] == "focal_pct+15")
        t, b = CS.believed(Y, c, 640)
        inj = CS.injected(t, b, c["err"], 640)
        self.assertAlmostEqual(inj["focal_pct"], 15.0, places=6)
        self.assertLess(b["hfov_rad"], t["hfov_rad"])                       # more pixels per radian = a narrower field of view
        for k in CS.MOUNT_KEYS:
            self.assertAlmostEqual(inj[k], 0.0, places=9)

    def test_a_truth_case_renders_a_camera_the_config_does_not_know(self):
        Y = levels()
        c = next(c for c in CS.all_cases(Y) if c["name"] == "real_yaw_3deg_config_zero")
        t, b = CS.believed(Y, c, 640)
        self.assertEqual(t["yaw_deg"], 3.0)
        self.assertEqual(b["yaw_deg"], 0.0)
        self.assertAlmostEqual(CS.injected(t, b, c["err"], 640)["yaw_deg"], -3.0)

    def test_the_verdict_words(self):
        self.assertEqual(CS.verdict(8.0, 0.2, 0.7), "recovered")
        self.assertEqual(CS.verdict(8.0, 3.0, 0.7), "partly")
        self.assertEqual(CS.verdict(8.0, 7.0, 0.7), "not recovered")
        self.assertEqual(CS.verdict(8.0, None, 0.7), "no estimate")

    def test_levels_come_from_the_yaml_and_the_py_has_no_level_numbers(self):
        Y = levels()
        self.assertIn(-0.08, Y["single"]["z_m"])
        with open(os.path.join(CS.HERE, "calib_sweep.py"), encoding="utf-8") as fh:
            src = fh.read()
        self.assertNotIn("0.199", src)                                      # the mount lives in the YAML


class GroundProjectorYaw(unittest.TestCase):
    """camera.yaw_deg (the 'Camera yaw offset' / 'Camera mount' result) must rotate the floor points the YOLO ground projector returns, as it rotates the
    tag observations (vision.to_obs). Found by tools/calib_sweep.py: a camera really yawed 3 deg put every rock 3 deg to the side."""

    def test_floor_point_round_trips_through_the_camera_mount_with_a_yawed_camera(self):
        from autonomy.config import load_config
        from autonomy.vision import CameraModel, ground_to_pixel
        from autonomy.yolo import GroundProjector
        cfg = load_config(profile="webots")
        cfg["camera"].update(yaw_deg=4.0, pitch_deg=10.0, z_m=0.30, x_m=0.05, y_m=0.02)
        cam = CameraModel.from_config(cfg)
        for f, l in ((2.0, 0.0), (3.0, 0.8), (1.5, -0.5)):
            u, v = ground_to_pixel(cam, cfg["camera"], f, l)
            g = GroundProjector(cfg, cam).ground_point(u, v)
            self.assertAlmostEqual(g[0], f, delta=0.005)
            self.assertAlmostEqual(g[1], l, delta=0.005)


class SimTruthOptions(IsolatedTest):
    def test_principal_point_shift_moves_the_rendered_camera_not_the_configured_one(self):
        sa = SimApp(stage=2, speed=40, start=front_of_cfg(1, 2.0), overrides={"sim": dict(NOISE0, camera_true={"cx_shift_px": 10.0, "cy_shift_px": -6.0})}).start()
        try:
            sa.wait_sim(0.5)
            self.assertAlmostEqual(sa.sim.cam.cx - sa.core.cam.cx, 10.0, places=6)
            self.assertAlmostEqual(sa.sim.cam.cy - sa.core.cam.cy, -6.0, places=6)
        finally:
            sa.stop()

    def test_depth_true_is_what_the_depth_floor_step_finds(self):
        ov = {"depth": {"enabled": True, "min_range_m": 0.2, "z_m": 0.30, "pitch_deg": 4.0},
              "sim": dict(NOISE0, depth_true={"z_m": 0.22, "pitch_deg": 1.0})}
        sa = SimApp(stage=5, speed=30, start=front_of_cfg(1, 2.0), overrides=ov).start()
        try:
            sa.sim.x, sa.sim.y, sa.sim.yaw = 4.5, 2.5, 0.0
            sa.wait_sim(1.0)
            s, stt = CS.run_step(sa, "depth_floor", lambda text, opts: opts[0], 120)
            self.assertIn(s["status"], ("pass", "warn"), s["msg"])
            self.assertAlmostEqual(stt.fixes["depth.z_m"], 0.22, delta=0.01)
            self.assertAlmostEqual(stt.fixes["depth.pitch_deg"], 1.0, delta=0.3)
        finally:
            sa.stop()


if __name__ == "__main__":
    unittest.main()
