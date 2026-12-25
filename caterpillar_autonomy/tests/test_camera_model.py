"""A6: one camera model. The simulator renders a camera whose field of view / mount differ from the config (sim.camera_true) and the
calibration steps must find the truth. python -m unittest tests.test_camera_model -v"""
import math
import os
import re
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tests.apprun import SimApp
from tests.harness import front_of_cfg

NOISE0 = {"marker_noise_m": 0.0, "marker_noise_deg": 0.0}


def _place(sa, tid, d):
    p = front_of_cfg(tid, d)
    sa.sim.x, sa.sim.y, sa.sim.yaw = p["x"], p["y"], p["yaw"]


class CamFocalTests(IsolatedTest):
    def _run(self, sa, sid, answers):
        stt = sa.app.selftest
        stt.auto_answer = answers
        stt.run(sid)
        sa.wait_thread(lambda: stt.worker, 150)
        return stt.step(sid), stt

    def test_focal_length_fit_recovers_the_rendered_fov(self):
        for true_h in (0.80, 1.30):
            sa = SimApp(stage=2, speed=40, start=front_of_cfg(1, 2.0), overrides={"sim": dict(NOISE0, camera_true={"hfov_rad": true_h}),
                                                                                  # tag centre 0.45 m high on the lens axis: the step fits side = fx * size / DISTANCE for a tag straight ahead; the webots
                                                                                  # profile camera (z 0.6 m, pitch 12 deg down) looks 0.15 m above the tag, which biases the fit by ~2 % (geometry, not a bug)
                                                                                  "camera": {"z_m": 0.45, "pitch_deg": 0.0}}).start()
            try:
                sa.wait_sim(1.0)
                self.assertGreater(abs(sa.core.cam.hfov - true_h), 0.2)               # the config really is wrong

                def answers(text, opts):
                    m = re.search(r"Distance (\d) of 3", text)
                    if m:
                        d = {1: 2.0, 2: 3.0, 3: 4.0}[int(m.group(1))]      # the sim tag is 0.45 m above the lens: too close it leaves the narrow view
                        # the step asks for the distance from the LENS; the robot origin stands camera.x_m behind it (the webots profile mount is 0.2 m forward;
                        # this test used to place the origin at d, so the fit saw a -15 cm range offset)
                        _place(sa, 1, d + sa.app.cfg["camera"]["x_m"])
                        sa.wait_sim(0.4)
                        return str(d)
                    if "Measure the PRINTED tag" in text or "Optional 4th" in text:
                        return "Skip"
                    return opts[0]
                s, stt = self._run(sa, "cam_focal", answers)
                self.assertEqual(s["status"], "pass", s["msg"])
                got = stt.fixes["camera.hfov_rad"]
                self.assertAlmostEqual(got, true_h, delta=0.02 * true_h, msg=s["msg"])
                self.assertAlmostEqual(sa.core.cam.hfov, got, places=3)               # applied live to THE model
                self.assertLess(max(s["data"]["residual_pct"]), 3.0)
                # the tag size was Skipped: the focal length is only as good as vision.tag_size_m, and the step says so (tools/calib_sweep.py: a
                # tag size 5 % off gave a focal length 5 % off, with correct tag ranges and 5-16 % floor / VO distance errors)
                self.assertFalse(s["data"]["tag_size_measured"])
                self.assertIn("NOT measured", s["msg"])
            finally:
                sa.stop()

    def test_a_typed_tag_size_is_reported_as_measured(self):
        sa = SimApp(stage=2, speed=40, start=front_of_cfg(1, 2.0), overrides={"sim": dict(NOISE0)}).start()
        try:
            sa.wait_sim(1.0)
            size = sa.cfg["vision"]["tag_size_m"]

            def answers(text, opts):
                m = re.search(r"Distance (\d) of 3", text)
                if m:
                    d = {1: 2.0, 2: 3.0, 3: 4.0}[int(m.group(1))]
                    _place(sa, 1, d)
                    sa.wait_sim(0.4)
                    return str(d)
                if "Measure the PRINTED tag" in text:
                    return str(size)
                return "Skip" if "Optional 4th" in text else opts[0]
            s, stt = self._run(sa, "cam_focal", answers)
            self.assertTrue(s["data"]["tag_size_measured"], s["msg"])
            self.assertNotIn("NOT measured", s["msg"])
        finally:
            sa.stop()

    def test_an_untrustworthy_fit_fails_and_changes_nothing(self):
        """Webots through ROS, 2026-12-23: the rover was blocked, the three "distances" were 3.060 / 3.053 / 3.053 m and the step said
        "pass" with a +363 cm offset and stored a focal length."""
        cases = {"not moved": ((3.05, 3.060), (3.05, 3.053), (3.05, 3.053)),              # (where the rover stands, what is typed)
                 "absurd offset": ((2.6, 1.0), (2.8, 1.5), (3.0, 2.0)),
                 "tag grows": ((3.0, 1.0), (2.6, 1.5), (2.2, 2.0))}
        sa = SimApp(stage=2, speed=40, start=front_of_cfg(1, 2.0), overrides={"sim": dict(NOISE0)}).start()
        try:
            sa.wait_sim(1.0)
            hfov = sa.cfg["camera"]["hfov_rad"]
            for name, pts in cases.items():
                def answers(text, opts, pts=pts):
                    m = re.search(r"Distance (\d) of 3", text)
                    if m:
                        real, typed = pts[int(m.group(1)) - 1]
                        _place(sa, 1, real)
                        sa.wait_sim(0.4)
                        return str(typed)
                    if "Measure the PRINTED tag" in text:
                        return "0.36"                                                 # a new tag size must not slip through either
                    return "Skip" if "Optional 4th" in text else opts[0]
                s, stt = self._run(sa, "cam_focal", answers)
                self.assertEqual(s["status"], "fail", f"{name}: {s['msg']}")
                self.assertIn("Nothing changed", s["msg"])
                self.assertEqual(len(s["data"]["points"]), 3, name)
                self.assertEqual(stt.fixes, {}, name)                                    # nothing that 'Save fixes' could store
                self.assertEqual(sa.cfg["camera"]["hfov_rad"], hfov, name)
        finally:
            sa.stop()

    def test_camera_step_offers_the_focal_fix_not_only_the_tag_size(self):
        # about the focal length: at 20 deg down the narrow 0.80 rad picture cuts the tag off, so the mount is pinned to 12 deg
        sa = SimApp(stage=2, speed=40, start=front_of_cfg(1, 2.0), overrides={"sim": dict(NOISE0, camera_true={"hfov_rad": 0.80}),
                                                                              "camera": {"pitch_deg": 12.0}, "depth": {"pitch_deg": 12.0}}).start()
        try:
            sa.wait_sim(1.0)
            seen = {}

            def answers(text, opts):
                if "Optional range check" in text:                      # the tape starts at the lens, 0.2 m ahead of the middle (4c57de7)
                    return str(2.0 - sa.cfg["camera"]["x_m"])
                if "Which?" in text:
                    seen["opts"] = opts
                    return "Fix the focal length"
                return opts[0]
            s, stt = self._run(sa, "camera", answers)
            self.assertIn("Fix the tag size", seen.get("opts", ()))
            self.assertNotIn("vision.tag_size_m", stt.fixes)
            self.assertAlmostEqual(stt.fixes["camera.hfov_rad"], 0.80, delta=0.04)
            self.assertEqual(s["status"], "warn", "a setting changed from ONE distance is not a pass: " + s["msg"])
        finally:
            sa.stop()


class OneModelTests(IsolatedTest):
    def test_hfov_slider_updates_every_consumer(self):
        sa = SimApp(stage=3, speed=40, start=front_of_cfg(1, 2.5), overrides={"vo": {"enabled": True}, "yolo": {"enabled": True}, "sim": NOISE0}).start()
        try:
            sa.wait_sim(1.5)
            c = sa.core
            self.assertIs(c.detector.cam, c.cam)
            self.assertIs(c.vo.cam_full, c.cam)
            self.assertIs(c.vgyro.cam_full, c.cam)
            self.assertIs(c.yolo.proj.cam, c.cam)
            r0 = c.status["tags"][0]["range"] if c.status.get("tags") else None
            fx0 = c.cam.fx
            sa.app.set_param("camera.hfov_rad", 0.8, persist=False)
            sa.wait_sim(1.0)
            self.assertGreater(c.cam.fx, fx0 * 1.3)                                  # narrower FOV = longer focal length
            self.assertAlmostEqual(c.cam.hfov, 0.8, places=3)
            c.vo.update(np.zeros((c.cam.height, c.cam.width), np.uint8), 99.0)       # re-syncs its scaled copy
            self.assertAlmostEqual(c.vo.cam.fx, c.cam.fx * c.vo.k, places=3)
            c.vgyro.update(np.zeros((c.cam.height, c.cam.width), np.uint8), 99.0)
            self.assertAlmostEqual(c.vgyro.cam.fx / c.vgyro.cam.width, c.cam.fx / c.cam.width, places=3)
            if r0:
                r1 = c.status["tags"][0]["range"]
                self.assertGreater(r1, r0 * 1.2)                                     # same pixels, longer focal length: farther tag
        finally:
            sa.stop()

    def test_image_size_mismatch_rescales_the_model(self):
        from autonomy.vision import CameraModel
        m = CameraModel.from_fov(640, 480, 1.0)
        m.resize_to(1280, 960)
        self.assertAlmostEqual(m.hfov, 1.0, places=6)
        self.assertEqual((m.width, m.height), (1280, 960))
        m.resize_to(1280, 720)                                                         # other aspect: same horizontal FOV
        self.assertAlmostEqual(m.hfov, 1.0, places=6)

    def test_normalize_matches_pinhole_without_distortion(self):
        from autonomy.vision import CameraModel
        m = CameraModel.from_fov(640, 480, 1.0)
        x, y = m.normalize(np.array([320.0, 400.0]), np.array([240.0, 300.0]))
        self.assertAlmostEqual(float(x[0]), 0.0)
        self.assertAlmostEqual(float(x[1]), 80.0 / m.fx)
        d = CameraModel(640, 480, m.fx, m.fx, 320, 240, dist=[-0.2, 0.05, 0, 0, 0])
        x2, y2 = d.normalize(500.0, 100.0)                                              # distortion changes the ray at the edge
        x1, y1 = m.normalize(500.0, 100.0)
        self.assertNotAlmostEqual(x1, x2, places=3)

    def test_overlay_draws_a_ground_grid_that_follows_the_model(self):
        from autonomy.overlay import draw_overlay
        from autonomy.vision import CameraModel, ground_to_pixel
        cam = CameraModel.from_fov(640, 480, 1.0)
        cc = dict(x_m=0.0, y_m=0.0, z_m=0.3, pitch_deg=10.0, yaw_deg=0.0)
        p1, p2 = ground_to_pixel(cam, cc, 1.0, 0.0), ground_to_pixel(cam, cc, 2.0, 0.0)
        self.assertLess(p2[1], p1[1])                                                    # farther = higher in the image
        self.assertAlmostEqual(p1[0], 320.0, places=3)
        img = np.zeros((480, 640, 3), np.uint8)
        draw_overlay(img, cam, cc, [dict(id=1, px=[300, 200], range=2.0, bearing=1.0, corners=[[280, 180], [320, 180], [320, 220], [280, 220]], size_px=40.0)], 1.0)
        self.assertGreater(int(img.sum()), 1000)


class VoScaleTests(IsolatedTest):
    def test_vo_scale_flags_a_wrong_camera_height(self):
        sa = SimApp(stage=3, speed=40, start=front_of_cfg(1, 4.0), overrides={"vo": {"enabled": True}, "camera": {"pitch_deg": 12.0, "z_m": 0.35},
                                                                              "sim": dict(NOISE0, floor_texture=True, camera_true={"z_m": 0.30})}).start()
        try:
            sa.wait_sim(2.0)
            stt = sa.app.selftest
            stt.auto_answer = lambda text, opts: ("Skip" if "Skip" in opts else opts[0])
            stt.run("vo_scale")
            sa.wait_thread(lambda: stt.worker, 150)
            s = stt.step("vo_scale")
            self.assertIn(s["status"], ("warn", "pass"), s["msg"])
            # the simulated VO already reads ~10 % short (see test_perception), so the 17 % height error shows as ~5-15 %
            self.assertGreater(s["data"]["ratio"], 1.03, msg=s["msg"])
            self.assertIn("camera.z_m", s["msg"])                                        # the suspect it names
            self.assertLess(stt.fixes["camera.z_m"], 0.345)                              # moves toward the true 0.30
            self.assertGreaterEqual(stt.fixes["camera.z_m"], 0.29)
        finally:
            sa.stop()


if __name__ == "__main__":
    unittest.main()
