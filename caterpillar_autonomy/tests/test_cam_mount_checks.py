"""Camera mount steps against the depth floor result (CALIB_CROSSCHECK.md F3, F4, F7). No App, no camera, the pattern solve is faked.
python -m unittest tests.test_cam_mount_checks -v"""
import os
import sys
import types
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.selftest import SelfTest, PASS, WARN


class Stub:
    """Just enough of SelfTest for t_cam_mount."""
    _cancel = False
    _one_device, _mount_fix, _floor_mount = SelfTest._one_device, SelfTest._mount_fix, SelfTest._floor_mount

    def __init__(self, floor=None, x_verified=False):
        self.fixes, self.clock = {}, 0.0
        cam = dict(source="realsense", z_m=0.60, pitch_deg=20.0, yaw_deg=0.0)
        cfg = dict(camera=cam, depth=dict(z_m=0.60, pitch_deg=20.0), realsense_mount=dict(x_verified=x_verified), calibration={}, calib_pattern={})
        self.app = types.SimpleNamespace(cfg=cfg, core=types.SimpleNamespace(f=dict(camera=True), cam=None, last_image=None))
        changes = [dict(path=f"depth.{k}", after=v, state="applied") for k, v in (floor or {}).items()]
        self.steps = dict(depth_floor=dict(changes=changes), cam_mount=dict(id="cam_mount", msg=""))

    def step(self, sid):
        return self.steps[sid]

    def ask(self, *a, **k):
        return "Start"

    def now(self):
        return self.clock

    def sleep(self, s):
        self.clock += s

    def fix(self, key, value):
        self.fixes[key] = value

    def run(self, **solved):
        sol = dict(dict(x_m=0.21, y_m=0.05, z_m=0.605, pitch_deg=20.3, yaw_deg=1.0, roll_deg=0.0, rms_px=0.5), **solved)
        stub = self

        class Images:                                  # a new picture at every read
            f, cam = dict(camera=True), None

            @property
            def last_image(self):
                return np.zeros((48, 64), np.uint8)

        stub.app.core = Images()
        with mock.patch("autonomy.extrinsics.pattern_tags", return_value={0: 0, 1: 1}), \
                mock.patch("autonomy.extrinsics.solve_mount", return_value=sol), \
                mock.patch("autonomy.calreport.load_ledger", return_value={}):
            return SelfTest.t_cam_mount(stub, stub.steps["cam_mount"])


FLOOR = dict(pitch_deg=20.0, z_m=0.60)


class CamMountChecks(unittest.TestCase):
    def test_agreeing_floor_is_kept_and_y_is_proposed(self):
        st = Stub(FLOOR)
        self.assertEqual(st.run()[0], PASS)
        self.assertNotIn("camera.pitch_deg", st.fixes)
        self.assertNotIn("camera.z_m", st.fixes)
        self.assertNotIn("depth.x_m", st.fixes)                    # not tape-checked
        self.assertEqual(st.fixes["camera.y_m"], 0.05)
        self.assertEqual(st.fixes["depth.yaw_deg"], 1.0)

    def test_tape_checked_mount_gets_x_too(self):
        st = Stub(FLOOR, x_verified=True)
        st.run()
        self.assertEqual((st.fixes["camera.x_m"], st.fixes["depth.x_m"]), (0.21, 0.21))

    def test_disagreement_warns_and_proposes_no_position(self):
        for bad in (dict(pitch_deg=21.3), dict(z_m=0.64)):
            st = Stub(FLOOR, x_verified=True)
            r = st.run(**bad)
            self.assertEqual(r[0], WARN)
            self.assertIn("DISAGREES", r[1])
            self.assertFalse([k for k in st.fixes if k.split(".")[1] in ("x_m", "y_m", "z_m", "pitch_deg")])

    def test_without_a_floor_result_pitch_and_height_apply_and_no_position(self):
        st = Stub()
        self.assertEqual(st.run()[0], PASS)
        self.assertEqual((st.fixes["camera.pitch_deg"], st.fixes["depth.z_m"]), (20.3, 0.605))
        self.assertNotIn("camera.y_m", st.fixes)


if __name__ == "__main__":
    unittest.main()
