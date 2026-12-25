"""Self-test: automatic floor measurement of the RealSense: keeps looking, sideways lean, can it still see the tags. python -m unittest tests.test_selftest_floor -v"""
import math
import os
import sys
import unittest
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.config import load_config
from autonomy.selftest import FAIL, META, PASS, WARN, SelfTest, tag_view
from autonomy.types import DepthFrame


def cam(hfov, w=1280, h=720):
    f = w / 2 / math.tan(hfov / 2)
    return SimpleNamespace(fx=f, fy=f, cx=w / 2, cy=h / 2, width=w, height=h)


def floor(pitch=20.0, z=0.6, roll=0.0, w=160, h=120, wall=None):
    """Depth picture of a flat floor (and of a wall `wall` m ahead that hides everything)."""
    f = w / 2 / math.tan(0.6)
    v, u = np.mgrid[0:h, 0:w]
    ray = np.stack([(u - w / 2) / f, (v - h / 2) / f, np.ones((h, w))], -1)
    p, r = math.radians(pitch), math.radians(roll)
    n = np.array([math.sin(r), -math.cos(r) * math.cos(p), -math.cos(r) * math.sin(p)])
    k = ray @ n
    d = np.where(k < -1e-3, -z / np.minimum(k, -1e-3), np.nan)
    if wall:
        d = np.full((h, w), float(wall))
    return DepthFrame(t=0.0, depth=np.where(d < 6, d, np.nan).astype(np.float32), fx=f, fy=f, cx=w / 2, cy=h / 2)


class FloorTests(IsolatedTest):
    def go(self, pictures, hfov=math.radians(69.0), **mount):
        cfg = load_config(profile="hardware", overrides={"depth": {"enabled": True}, "camera": {"source": "realsense"}})
        cfg["depth"].update(z_m=0.6, pitch_deg=20.0, **mount)
        core = SimpleNamespace(depth=object(), last_depth=None, cam=cam(hfov), t_prev=0.0)
        st = SelfTest(SimpleNamespace(cfg=cfg, core=core, notes=[], raw_pwm=None))
        self.fixed, self.asked, n = {}, [], [0]
        st.fix = lambda p, v, rebuild=False: self.fixed.update({p: v})
        st.ask = lambda *a, **k: self.asked.append(a)

        def sleep(sec):
            core.t_prev += sec
            core.last_depth = pictures(n[0])
            n[0] += 1
        st.sleep = sleep
        s = dict(id="depth_floor")
        r = st.t_depth_floor(s)
        self.assertEqual(self.asked, [])                                          # by itself
        self.assertIn("depth_floor", META)
        return r

    def test_it_measures_height_and_tilt_for_both_pictures_of_the_device(self):
        st, msg, info = self.go(lambda i: floor(18.0, 0.62))
        self.assertEqual(st, PASS, msg)
        for k, v, d in (("pitch_deg", 18.0, 0.3), ("z_m", 0.62, 0.01)):
            self.assertAlmostEqual(self.fixed["depth." + k], v, delta=d)
            self.assertEqual(self.fixed["camera." + k], self.fixed["depth." + k])

    def test_somebody_in_the_picture_for_six_seconds_does_not_end_it(self):
        st, msg, _ = self.go(lambda i: floor(wall=0.7) if i < 20 else floor())
        self.assertEqual(st, PASS, msg)

    def test_no_floor_at_all_fails_and_changes_nothing(self):
        st, _, _ = self.go(lambda i: floor(wall=0.7))
        self.assertEqual((st, self.fixed), (FAIL, {}))

    def test_a_leaning_camera_is_said(self):
        for roll in (5.0, -5.0):
            st, msg, info = self.go(lambda i: floor(roll=roll))
            self.assertEqual(st, WARN)
            self.assertIn("leans 5", msg)

    def test_too_far_down_to_see_the_tags(self):
        st, msg, info = self.go(lambda i: floor(), hfov=1.05)                      # the rover's configured field of view (evening of 2026-12-25)
        self.assertEqual(st, WARN)
        self.assertIn("tilt the camera up", msg)
        self.assertLess(info["tags_whole_to_m"], 2.0)


class TagViewTests(unittest.TestCase):
    def test_against_the_rendered_pictures_of_2026_12_25(self):
        """1280x720, 20 deg down, 0.60 m, tag 18 cm at 0.45 m: hfov 1.05 rad read to 1.5 m and not from 2 m; 69 deg read to 6 m, at 22 deg not from 4 m."""
        top = 0.54
        a, b = tag_view(cam(1.05), 20.0, 0.6, top)
        self.assertTrue(a == 0.0 and 1.5 < b < 2.0, b)
        self.assertEqual(tag_view(cam(math.radians(69.0)), 20.0, 0.6, top)[1], math.inf)
        self.assertLess(tag_view(cam(math.radians(69.0)), 22.0, 0.6, top)[1], 4.0)
        self.assertIsNone(tag_view(cam(1.05), 20.0, 0.6, 0.7))                     # above the lens, picture ends below level
        self.assertAlmostEqual(tag_view(cam(1.05), 10.0, 0.6, 0.8)[0], 0.2 / math.tan(math.atan2(360, cam(1.05).fy) - math.radians(10.0)), places=6)


if __name__ == "__main__":
    unittest.main()
