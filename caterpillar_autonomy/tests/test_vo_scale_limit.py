"""Camera motion step (vo_scale): a camera height far from the setting is not proposed, the pitch is named instead (CALIB_CROSSCHECK.md F5).
python -m unittest tests.test_vo_scale_limit -v"""
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.selftest import SelfTest, WARN


class Step:
    """Just enough of SelfTest for t_vo_scale: the tag comes 1.5 m nearer while the camera measures vo_m."""
    _cancel = False

    def __init__(self, vo_m, z=0.6):
        self.vo_m, self.fixes, self.options, self.clock = vo_m, {}, None, 0.0
        vo = types.SimpleNamespace(total=0.0, last={"reason": ""})
        self.core = types.SimpleNamespace(vo=vo, override=None, obs_all=[], cam=types.SimpleNamespace(hfov=1.04), safety=types.SimpleNamespace(info={}))
        cfg = dict(camera=dict(z_m=z, pitch_deg=12.0), vision=dict(tag_size_m=0.18), vo={}, calibration=dict(vo_max_z_change=0.30))
        self.app = types.SimpleNamespace(core=self.core, cfg=cfg)
        self.ranges = iter((3.0, 1.5))

    def _collect_tag(self, *a, **k):
        return dict(id=0, range=next(self.ranges))

    def now(self):
        return self.clock

    def sleep(self, s):
        self.clock += 5.0
        self.core.vo.total = self.vo_m

    def _number(self, *a):
        return None

    _one_device, _mount_fix = SelfTest._one_device, SelfTest._mount_fix

    def fix(self, key, value):
        self.fixes[key] = value

    def ask(self, text, options):
        self.options = options
        return options[0]


class VoScaleLimit(unittest.TestCase):
    def test_a_small_error_still_proposes_the_height(self):
        st = Step(1.65)
        r = SelfTest.t_vo_scale(st, None)
        self.assertEqual(r[0], WARN)
        self.assertAlmostEqual(st.fixes["camera.z_m"], 0.545, delta=0.001)

    def test_a_large_error_names_the_pitch_and_changes_nothing(self):
        for vo_m in (0.75, 2.4):                       # would ask for 1.2 m and 0.375 m
            st = Step(vo_m)
            r = SelfTest.t_vo_scale(st, None)
            self.assertEqual(r[0], WARN)
            self.assertNotIn("Set camera.z_m", st.options)
            self.assertEqual(st.fixes, {})
            self.assertIn("camera.pitch_deg", r[1])


if __name__ == "__main__":
    unittest.main()
