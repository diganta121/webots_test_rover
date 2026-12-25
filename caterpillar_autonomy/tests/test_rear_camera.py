"""The webcam that looks backwards: its tags give the same position as the front camera's, and it is believed only when it agrees."""
import json
import math
import os
import tempfile
import types
import unittest

import numpy as np

import tests  # noqa: F401
from adapters.rear_camera import RearCamera, RearTags, find_device, rear_cfg
from autonomy.config import load_config
from autonomy.ekf import tag_fix
from autonomy.rear_tags import RearTrust, to_obs
from autonomy.vision import CameraModel, render_tag_image


def picture(cfg, pose, tag):
    """What the rear camera sees of one tag from the robot pose (x, y, yaw): the tag bitmap put through the camera model."""
    import cv2
    c = rear_cfg(cfg)["camera"]
    cam = CameraModel.from_config(rear_cfg(cfg))
    bmp, b = render_tag_image(tag["id"], 200)
    n, h = tag["normal_yaw"], tag["size_m"] / 2 * (200 + 2 * b) / 200
    left = np.array([math.sin(n), -math.cos(n), 0.0])                       # the tag's left edge as somebody in front of it sees it
    mid = np.array([tag["x"], tag["y"], tag["center_z"]])
    corners = [mid + sx * h * left + np.array([0, 0, sz * h]) for sx, sz in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
    yaw, th = pose[2] + math.radians(c["yaw_deg"]), math.radians(c["pitch_deg"])
    cs, sn = math.cos(pose[2]), math.sin(pose[2])
    lens = np.array([pose[0] + cs * c["x_m"] - sn * c["y_m"], pose[1] + sn * c["x_m"] + cs * c["y_m"], c["z_m"]])
    fwd = np.array([math.cos(yaw) * math.cos(th), math.sin(yaw) * math.cos(th), -math.sin(th)])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    down = np.cross(fwd, right)
    px = []
    for p in corners:
        d = p - lens
        z = d @ fwd
        assert z > 0.1, "the tag is behind the camera"
        px.append([cam.cx + cam.fx * (d @ right) / z, cam.cy + cam.fy * (d @ down) / z])
    s = bmp.shape[0]
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [s, 0], [s, s], [0, s]]), np.float32(px))
    return cv2.warpPerspective(bmp, H, (cam.width, cam.height), flags=cv2.INTER_AREA, borderValue=120)


class RearCameraTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="webots")
        self.tag = dict(self.cfg["markers"][1], id=1)                       # west wall, facing east

    def test_a_tag_behind_the_rover_gives_the_right_position(self):
        pose = (2.6, 1.0, 0.1)                                              # drives away from the tag
        d = RearTags(self.cfg).find(picture(self.cfg, pose, self.tag), 5.0)
        self.assertEqual([o["id"] for o in d["obs"]], [1])
        d = json.loads(json.dumps(d))                                       # as over the ROS link
        o = to_obs(d["obs"][0], d["t"])
        self.assertGreater(abs(o.bearing), math.radians(150))               # behind it
        x, y, yaw = tag_fix(o, self.tag)
        self.assertAlmostEqual(x, pose[0], delta=0.12)
        self.assertAlmostEqual(y, pose[1], delta=0.15)
        self.assertAlmostEqual(yaw, pose[2], delta=math.radians(5))

    def dim(self, x, tag=None, **vision):
        """The rear camera's sightings of an 18 cm tag from (x, 1.0) in dim light (black and white 50 grey levels apart; the simulator's near margin of 28 is about 60)."""
        cfg = load_config(profile="webots", overrides={"vision": {"tag_size_m": 0.18, **vision}})
        tag = dict(tag or self.tag, size_m=0.18)
        img = np.clip(picture(cfg, (x, tag["y"] - 0.6, 0.0), tag) * (50.0 / 255.0) + 90.0, 0, 255).astype(np.uint8)
        return RearTags(cfg).find(img, 5.0)["obs"]

    def test_a_dim_tag_near_the_dig_point_still_counts(self):
        """Baseline 983a025: the last tag that counted was at x = 4.9 m, the dig point is at 8.25: its margin had fallen below min_decision_margin."""
        old = self.dim(6.7, weak_margin=None)
        self.assertEqual(old, [])
        o, = self.dim(6.7)
        self.assertEqual(o["id"], 1)
        self.assertLess(o["quality"], 25.0)
        self.assertAlmostEqual(o["range_m"], math.hypot(6.7 - self.tag["x"], 0.6), delta=0.25)

    def test_a_dim_tag_that_is_not_in_the_map_or_has_a_wrong_bit_does_not_count(self):
        self.assertEqual(self.dim(6.7, tag=dict(self.tag, id=77)), [])
        det = RearTags(self.cfg).det
        d = types.SimpleNamespace(decision_margin=15.0, hamming=0, tag_id=1)
        self.assertTrue(det._weak_ok(d))
        for k, v in (("hamming", 1), ("decision_margin", 7.0), ("tag_id", 77)):
            self.assertFalse(det._weak_ok(types.SimpleNamespace(**{**vars(d), k: v})), k)

    def test_unmeasured_camera_counts_only_when_it_agrees(self):
        pose = (2.6, 1.0, 0.1)
        o = to_obs(RearTags(self.cfg).find(picture(self.cfg, pose, self.tag), 5.0)["obs"][0], 5.0)
        t = RearTrust(False)
        for _ in range(60):
            t.check(o, self.tag, pose, False)                               # own position not sure: no judgement
        self.assertFalse(t.ok)
        for _ in range(20):
            t.check(o, self.tag, pose, True)
        self.assertTrue(t.ok, t.text)
        bad = RearTrust(False)
        for _ in range(20):
            bad.check(o, self.tag, (pose[0], pose[1], pose[2] + math.radians(10)), True)       # as if mounted 10 deg askew
        self.assertFalse(bad.ok)
        self.assertIn("NOT agree", bad.text)

    def test_the_realsense_is_never_taken_for_the_webcam(self):
        with tempfile.TemporaryDirectory() as d:
            for k, (name, index) in enumerate((("Intel(R) RealSense(TM) Depth Ca", 0), ("Intel(R) RealSense(TM) Depth Ca", 1), ("USB Camera", 1), ("USB Camera", 0))):
                os.mkdir(f"{d}/video{k}")
                open(f"{d}/video{k}/name", "w").write(name + "\n")
                open(f"{d}/video{k}/index", "w").write(f"{index}\n")
            self.assertEqual(find_device("auto", d), 3)
            self.assertEqual(find_device(7, d), 7)
        with tempfile.TemporaryDirectory() as d:
            self.assertIsNone(find_device("auto", d))

    def test_thread_delivers_sightings_and_survives_a_broken_picture(self):
        import time
        img = picture(self.cfg, (2.6, 1.0, 0.1), self.tag)
        cam = types.SimpleNamespace(ok=True, id=1, frame=None, frame_t=1.0, close=lambda: None)
        r = RearCamera(self.cfg, log=lambda *_: None, cam=cam)
        time.sleep(0.3)
        self.assertIsNone(r.latest())
        cam.frame, cam.id = img, 2
        for _ in range(50):
            time.sleep(0.05)
            if r.latest():
                break
        r.close()
        self.assertEqual([o["id"] for o in r.latest()["obs"]], [1])

    def test_off_and_unverified_on_the_real_rover_until_it_is_measured(self):
        c = load_config(profile="hardware")["camera_rear"]
        self.assertFalse(c["verified"])


if __name__ == "__main__":
    unittest.main()
