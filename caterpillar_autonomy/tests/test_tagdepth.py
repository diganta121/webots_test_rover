"""v8 CAL: depth-based marker / field-of-view check (autonomy/tagdepth.py) against the simulator: inject a wrong tag size / focal
length, see the disagreement detected live and the fix computed. python -m unittest tests.test_tagdepth -v"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tests.apprun import SimApp
from tests.harness import front_of_cfg
from autonomy import tagdepth

NOISE0 = {"marker_noise_m": 0.0, "marker_noise_deg": 0.0, "depth_tag_boards": True}


def collect(sa, dists=(1.6, 2.2, 2.8), per=14):
    out = []
    for d in dists:
        p = front_of_cfg(1, d)
        sa.sim.x, sa.sim.y, sa.sim.yaw = p["x"], p["y"], p["yaw"]
        sa.wait_sim(1.0)
        n0 = len(out)
        for _ in range(60):
            sa.wait_sim(0.15)
            c, fr = sa.core, sa.app.last_frame
            if c.obs_all and c.last_depth is not None:
                smp, _ = tagdepth.sample_from_obs(c.obs_all[0], c.last_depth, c.cam, c.cfg["tagdepth"])
                if smp:
                    out.append(smp)
            if len(out) - n0 >= per:
                break
    return out


def app(sim_extra, vision=None, pitch=None):
    ov = {"sim": dict(NOISE0, **sim_extra), "depth": {"enabled": True, "min_range_m": 0.2}}
    if vision:
        ov["vision"] = vision
    if pitch is not None:
        ov["camera"], ov["depth"]["pitch_deg"] = {"pitch_deg": pitch}, pitch
    return SimApp(stage=2, speed=30, start=front_of_cfg(1, 2.0), overrides=ov).start()


class TagDepthTests(IsolatedTest):
    def test_consistent_config_agrees_with_the_depth_camera(self):
        sa = app({})
        try:
            smp = collect(sa)
            r = tagdepth.solve(smp, sa.core.cam, sa.cfg["vision"]["tag_size_m"], c=sa.cfg["tagdepth"])
            self.assertEqual(r["status"], "pass", r["text"])
            self.assertAlmostEqual(r["ratio"], 1.0, delta=0.05)
            self.assertEqual(sa.core.live_problems(), [])
        finally:
            sa.stop()

    def test_wrong_tag_size_is_detected_live_and_fixed(self):
        sa = app({"camera_true": {"tag_size_m": 0.30}})                       # the printed tag is 0.30, the config says 0.40
        try:
            smp = collect(sa)
            cfgsize = sa.cfg["vision"]["tag_size_m"]
            r = tagdepth.solve(smp, sa.core.cam, cfgsize, trust="focal", c=sa.cfg["tagdepth"])
            self.assertIn(r["status"], ("warn", "fail"), r["text"])
            self.assertAlmostEqual(r["fix"]["vision.tag_size_m"], 0.30, delta=0.02, msg=r["text"])
            self.assertTrue(any("depth camera" in p for p in sa.core.live_problems()), "the live check must report it in the problems list")
            self.assertIn("vision.tag_size_m", tagdepth.solve(smp, sa.core.cam, cfgsize, c=sa.cfg["tagdepth"])["fix"])     # auto blames the tag size
        finally:
            sa.stop()

    def test_wrong_focal_length_is_blamed_on_the_focal_length_when_the_tag_is_trusted(self):
        sa = app({"camera_true": {"hfov_rad": 0.80}}, pitch=12.0)       # the lens is narrower than the config's 1.05: PnP range too short?
        # (fx_cfg smaller). Mount pinned: at 20 deg down this narrow picture cuts the tag off
        try:
            smp = collect(sa)
            cam = sa.core.cam
            r = tagdepth.solve(smp, cam, sa.cfg["vision"]["tag_size_m"], trust="tag", c=sa.cfg["tagdepth"])
            self.assertIn(r["status"], ("warn", "fail"), r["text"])
            self.assertAlmostEqual(r["fix"]["camera.hfov_rad"], 0.80, delta=0.03, msg=r["text"])
        finally:
            sa.stop()

    def test_noisy_or_too_few_samples_do_not_produce_a_fix(self):
        cam = type("C", (), dict(fx=900.0, width=1280, hfov=1.0))()
        self.assertEqual(tagdepth.solve([], cam, 0.4)["status"], "fail")
        smp = [dict(ratio=r, z_tag=2.0 * r, z_depth=2.0) for r in (0.8, 1.3, 0.9, 1.4, 1.0)]
        out = tagdepth.solve(smp, cam, 0.4)
        self.assertEqual(out["status"], "warn")
        self.assertEqual(out["fix"], {})

    def test_fov_from_pivot_needs_neither_tag_size_nor_depth(self):
        sa = app({})
        try:
            cam = sa.core.cam
            fx = cam.fx
            a, b, dyaw = 300.0, -250.0, math.atan2(300.0, fx) + math.atan2(250.0, fx)
            got = tagdepth.fov_from_rotation(cam.cx + a, cam.cx + b, dyaw, cam)
            self.assertAlmostEqual(got, fx, delta=0.01 * fx)
            self.assertIsNone(tagdepth.fov_from_rotation(cam.cx + a, cam.cx + a + 5, 0.05, cam))
        finally:
            sa.stop()


if __name__ == "__main__":
    unittest.main()
