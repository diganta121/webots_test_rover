"""Camera mount from a tag pattern (autonomy/extrinsics.py) on synthetic projections, plus the setting checks found by the fuzzers."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
import numpy as np  # noqa: E402

from autonomy.extrinsics import R_from_ypr, pattern_tags, project, solve_mount, tag_corners, ypr_from_R  # noqa: E402
from autonomy.vision import CameraModel  # noqa: E402


def _pattern():
    pat = [dict(id=k, x=2.0, y=y, z=z, normal_yaw=math.pi, tilt_deg=0, size_m=0.16) for k, (y, z) in
           enumerate([(-0.6, 0.2), (0, 0.2), (0.6, 0.2), (-0.6, 0.6), (0, 0.6), (0.6, 0.6)])]
    return pat + [dict(id=6 + k, x=1.3, y=y, z=0.0, normal_yaw=math.pi, tilt_deg=60, size_m=0.16) for k, y in enumerate((-0.4, 0.4))]


class MountTests(unittest.TestCase):
    def test_angle_convention_round_trip(self):
        for y, p, r in [(0.1, 0.2, 0.0), (-0.3, -0.15, 0.05)]:
            np.testing.assert_allclose(ypr_from_R(R_from_ypr(y, p, r)), (y, p, r), atol=1e-9)

    def test_recovers_a_known_mount_from_noisy_corners(self):
        cam = CameraModel.from_fov(1280, 720, 1.05)
        mount = dict(x_m=0.2, y_m=0.02, z_m=0.35, pitch_deg=10.0, yaw_deg=-2.0, roll_deg=0.5)
        rs = np.random.default_rng(0)
        det = {t["id"]: project(tag_corners(t), mount, cam) + rs.normal(0, 0.5, (4, 2)) for t in _pattern()}
        s = solve_mount(det, _pattern(), cam)
        self.assertAlmostEqual(s["pitch_deg"], 10.0, delta=0.1)
        self.assertAlmostEqual(s["yaw_deg"], -2.0, delta=0.1)
        self.assertAlmostEqual(s["z_m"], 0.35, delta=0.005)
        self.assertLess(s["rms_px"], 1.0)

    def test_corner_order_of_a_rotated_texture_is_found(self):
        cam = CameraModel.from_fov(640, 480, 1.04)
        mount = dict(x_m=0.0, y_m=0.0, z_m=0.2, pitch_deg=3.0, yaw_deg=1.0)
        det = {t["id"]: np.roll(project(tag_corners(t), mount, cam), 1, axis=0) for t in _pattern()}    # detector reports from another corner
        s = solve_mount(det, _pattern(), cam)
        self.assertAlmostEqual(s["pitch_deg"], 3.0, delta=0.05)
        self.assertNotEqual(s["corner_order"], 0)

    def test_board_form_of_calib_pattern(self):
        tags = pattern_tags({"board": {"distance_m": 1.5, "lateral_m": 0.1, "size_m": 0.16, "tags": [[10, -0.4, 0.2], [11, 0.4, 0.55]]}})
        self.assertEqual([t["id"] for t in tags], [10, 11])
        self.assertAlmostEqual(tags[0]["y"], 0.5)                 # 0.4 m to the LEFT of the board centre, board 0.1 m left
        self.assertAlmostEqual(tags[1]["y"], -0.3)
        self.assertAlmostEqual(tags[0]["normal_yaw"], math.pi)


class SettingCheckTests(unittest.TestCase):
    """tools/fuzz_api.py: a list in camera.z_m crashed App.tick; a text in a gain faulted every tick, persisted, every start."""

    def test_check_value_rejects_wrong_types(self):
        from autonomy.app import check_value
        from autonomy.config import load_config
        cfg = load_config(profile="webots", stage=5)
        for path, v in [("camera.z_m", []), ("approach.ki_w", "../x"), ("camera.z_m", float("nan")), ("safety", 1), ("x.y.z", 1),
                        ("camera.z_m", {"a": 1}), ("", 1)]:
            with self.assertRaises(ValueError, msg=f"{path}={v!r}"):
                check_value(cfg, path, v)
        self.assertEqual(check_value(cfg, "camera.z_m", "0.3"), 0.3)
        self.assertEqual(check_value(cfg, "mission.roles.excavation", "p:excavate"), "p:excavate")
        self.assertEqual(check_value(cfg, "hardware.invert_turn", True), True)    # only the hardware profile has it (turn check fix)

    def test_garbage_in_user_overrides_is_dropped_at_load(self):
        from autonomy.config import _sanitize_user, load_config
        base = load_config(profile="webots", stage=5)
        clean, dropped = _sanitize_user({"camera": {"z_m": "high", "pitch_deg": 2.0}, "approach": 5, "mission": {"roles": {"dump": "p:dump"}}}, base)
        self.assertEqual(clean["camera"], {"pitch_deg": 2.0})
        self.assertNotIn("approach", clean)
        self.assertEqual(clean["mission"]["roles"]["dump"], "p:dump")
        self.assertEqual(len(dropped), 2)
        kept, _ = _sanitize_user({"hardware": {"invert_turn": True}}, base)      # a calibration result saved in the simulator
        self.assertEqual(kept.get("hardware"), {"invert_turn": True})


class TurnDirectionTests(unittest.TestCase):
    def test_imu_and_encoders_turning_opposite_ways_is_detected(self):
        from autonomy.config import load_config
        from autonomy.encoders import EncoderHealth
        from types import SimpleNamespace
        cfg = load_config(profile="webots", stage=4)

        def run(imu_of, n=120):
            h, t = EncoderHealth(cfg), 0.0
            for k in range(n):
                t += 0.05
                rate = 0.6 * math.sin(k * 0.05 * 2 * math.pi / 3.0)            # wiggling in ALIGN: +-0.6 rad/s, 3 s period
                odo = SimpleNamespace(vl=-rate * 0.07, vr=rate * 0.07, dth=rate * 0.05)
                h.update(t, 0.05, odo.vl, odo.vr, odo, imu_of(rate) * 0.05)
            return h.opposite
        self.assertTrue(run(lambda r: -0.85 * r))                     # IMU yaw sign wrong: a mirror of the encoders
        self.assertFalse(run(lambda r: 0.85 * r - 0.2))               # right sign, one side slipping: steady offset (the first version faulted)
        self.assertFalse(run(lambda r: -0.2 + 0.0 * r))               # wheels wiggle, the rover turns steadily right (stuck side)
        h, t = EncoderHealth(cfg), 0.0
        for _ in range(100):                                          # one steady pivot, opposite and similar: wrong sign
            t += 0.05
            odo = SimpleNamespace(vl=-0.05, vr=0.05, dth=0.6 * 0.05)
            h.update(t, 0.05, -0.05, 0.05, odo, -0.5 * 0.05)
        self.assertTrue(h.opposite)


if __name__ == "__main__":
    unittest.main()
