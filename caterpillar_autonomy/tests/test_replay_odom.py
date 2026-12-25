"""tools/replay_odom.py on a small synthetic recording: a camera that drives over a textured floor, in the recorder's own file format.
python -m unittest tests.test_replay_odom -v"""
import dataclasses
import json
import math
import os
import pickle
import sys
import tempfile
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.types import DepthFrame, ImuSample, SensorFrame  # noqa: E402
from tools import replay_odom as ro  # noqa: E402

H, PITCH, XM, FX = 0.66, math.radians(8.0), 0.2, 907.0
W_PX, H_PX, HZ, SPEED = 1280, 720, 10.0, 0.20


def yaw_at(t):
    return 0.10 * math.sin(1.5 * t)


def path(times):
    """x, y, yaw at the given times, integrated finely."""
    g = np.arange(0.0, max(times) + 0.01, 0.002)
    y = np.array([yaw_at(q) for q in g])
    X, Y = np.cumsum(SPEED * np.cos(y)) * 0.002, np.cumsum(SPEED * np.sin(y)) * 0.002
    return np.interp(times, g, X), np.interp(times, g, Y), np.interp(times, g, y)


def picture(tex, x, y, yaw, ppm=300.0):
    """The textured floor through the camera (the projection of autonomy/vo.py)."""
    c, s = math.cos(PITCH), math.sin(PITCH)
    K = np.array([[FX, 0, W_PX / 2], [0, FX, H_PX / 2], [0, 0, 1.0]])
    cam = np.array([[0, -1, 0], [-s, 0, H * c + XM * s], [c, 0, H * s - XM * c]])      # robot floor point (forward, left, 1) -> camera
    cy, sy = math.cos(yaw), math.sin(yaw)
    robot = np.array([[cy, sy, -cy * x - sy * y], [-sy, cy, sy * x - cy * y], [0, 0, 1.0]])
    world = np.array([[1 / ppm, 0, 0.0], [0, 1 / ppm, -3.0], [0, 0, 1.0]])
    im = cv2.warpPerspective(tex, K @ cam @ robot @ world, (W_PX, H_PX), flags=cv2.INTER_LINEAR, borderValue=120)
    im[:int(H_PX / 2 - FX * math.tan(PITCH)) + 12] = 120
    return im


def depth_picture(t, w=160, h=90):
    f, cx, cy = FX / 8, w / 2, h / 2
    yn = (np.arange(h) - cy) / f
    down = math.sin(PITCH) + yn * math.cos(PITCH)
    z = np.where(down > 0.05, H / np.maximum(down, 0.05), np.nan)
    return DepthFrame(t, np.repeat(z[:, None], w, 1).astype(np.float32), f, f, cx, cy)


def write_recording(folder, secs=6.5, imu_stamp_shift=0.0):
    """secs of driving with 10 pictures per second, 200 Hz IMU, one control step per picture. Returns the true (x, y, yaw) at the pictures."""
    rng = np.random.default_rng(1)
    tex = cv2.GaussianBlur(rng.integers(0, 255, (1800, 2400), np.uint8), (0, 0), 3.0)
    tex = cv2.normalize(tex, None, 40, 215, cv2.NORM_MINMAX)
    cfg = dict(camera=dict(width=W_PX, height=H_PX, hfov_rad=1.05, x_m=XM, y_m=0.0, z_m=H, pitch_deg=math.degrees(PITCH), yaw_deg=0.0),
               imu=dict(mount_matrix=[[1, 0, 0], [0, 1, 0], [0, 0, 1]], yaw_sign=1.0, gyro_scale=1.0), vision=dict(tag_size_m=0.18))
    with open(os.path.join(folder, "meta.json"), "w", encoding="utf-8") as f:
        json.dump(dict(format=1, profile="hardware", stage=6, cfg=cfg), f)
    n = int(secs * HZ)
    t = 100.0 + np.arange(n) / HZ
    x, y, a = path(t - 100.0)
    names = [q.name for q in dataclasses.fields(SensorFrame)]
    with open(os.path.join(folder, "ticks.pkl"), "wb") as f:
        for i in range(n):
            batch = []
            for q in np.arange(t[i] - 0.1, t[i] - 1e-9, 0.005) + 0.005:
                h = yaw_at(q - 100.0) / 2
                batch.append(ImuSample(q + imu_stamp_shift, (math.cos(h), 0.0, 0.0, math.sin(h)), (0.0, 0.0, 0.15 * math.cos(1.5 * (q - 100.0))), (0.0, 0.0, 9.81)))
            fr = SensorFrame(t=t[i] + 0.02, image_new=True, image_t=t[i], imu_ok=True, imu=batch[-1], imu_batch=batch, depth=depth_picture(t[i]), depth_new=True,
                             aux=dict(cam_intr=(W_PX, H_PX, FX, FX, W_PX / 2, H_PX / 2)))
            d = {k: getattr(fr, k) for k in names}
            d["image"] = cv2.imencode(".jpg", cv2.cvtColor(picture(tex, x[i], y[i], a[i]), cv2.COLOR_GRAY2BGR))[1].tobytes()
            f.write(pickle.dumps(dict(f=d, cmd=dict(v=SPEED, w=0.0, pwm_override=None, reason=""), pose=[0.0, 0.0, 0.0], node="MAP", mission="GOTO"), protocol=4))
    return x, y, a


def attitude(a):
    return ro.Attitude(a["imu"], ro._Mount(a["mount_rs"]), float(a["yaw_sign"]))


class ReplayOdomTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.TemporaryDirectory(prefix="rodom_")
        cls.truth = write_recording(cls.dir.name)
        cls.npz = os.path.join(cls.dir.name, "x.npz")
        ro.extract(cls.dir.name, cls.npz, tags=False, quiet=True)
        cls.a = ro.load(cls.npz)
        cls.att = attitude(cls.a)

    @classmethod
    def tearDownClass(cls):
        cls.dir.cleanup()

    def test_camera_mount_from_the_depth_picture(self):
        z, pitch = self.a["fitted"]
        self.assertAlmostEqual(z, H, delta=0.005)
        self.assertAlmostEqual(pitch, math.degrees(PITCH), delta=0.2)

    def test_both_modes_measure_the_way(self):
        x, y, _ = self.truth
        n = len(self.a["pic_t"])
        self.assertGreater(n, 40)
        for m in ("depth", "floor", "floorcfg"):
            self.assertGreater((self.a[m + "_ok"] == 1).mean(), 0.9, ro.reasons(self.a, m))
            _, tr, _ = ro.track(self.a, m, self.att)
            way = np.hypot(tr[-1, 0] - tr[0, 0], tr[-1, 1] - tr[0, 1])
            self.assertAlmostEqual(way / math.hypot(x[n - 1] - x[0], y[n - 1] - y[0]), 1.0, delta=0.05, msg=m)

    def test_one_long_step_agrees_with_the_short_ones(self):
        L = ro.long_pairs(self.a)
        self.assertGreater(len(L), 10)
        self.assertAlmostEqual(L[:, 3].sum() / L[:, 0].sum(), 1.0, delta=0.05)

    def test_time_offset_of_the_imu_is_found(self):
        self.assertAlmostEqual(ro.lag(self.a, self.att)[0], 0.0, delta=0.02)
        b = dict(self.a, imu=self.a["imu"].copy())
        b["imu"][:, 0] += 0.2                                    # the IMU stamps run 0.2 s behind the picture's clock
        s, r, k, _ = ro.lag(b, attitude(b))
        self.assertAlmostEqual(s, 0.2, delta=0.02)
        self.assertGreater(r, 0.99)
        self.assertAlmostEqual(k, 1.0, delta=0.05)

    def test_exact_wheels_stay_exact_with_the_fusion(self):
        from autonomy.config import load_config
        T, dt, _ = ro.base_steps(self.a, self.att)
        ds = SPEED * dt
        _, F, _, _, used = ro.run_fusion(self.a, self.att, load_config(profile="hardware", stage=6), ds, "enc")
        self.assertAlmostEqual(F[:, 0].sum(), ds.sum(), delta=0.03)
        self.assertGreater(sum(used.values()), 30)

    def test_report_runs(self):
        out = []
        ro.report(self.a, out.append)
        self.assertIn("control steps", out[0])
        self.assertTrue(any("wheels exact" in q for q in out))

    def test_half_written_last_tick_ends_the_recording(self):
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(self.dir.name, "ticks.pkl"), "rb") as f:
                b = f.read()
            with open(os.path.join(d, "ticks.pkl"), "wb") as f:
                f.write(b[:-1000])
            self.assertEqual(sum(1 for _ in ro.records(d)), sum(1 for _ in ro.records(self.dir.name)) - 1)


class MathsTests(unittest.TestCase):
    def arrays(self, scale=1.0, n=100):
        """Straight drive of 0.02 m per picture with a slow turn; one tag 3 m ahead. scale: what the camera odometry makes of the way."""
        t = np.arange(n) / 10.0
        yaw = 0.05 * t
        x, y = np.zeros(n), np.zeros(n)
        dx, dy = np.zeros(n), np.zeros(n)
        for i in range(1, n):
            c, s = math.cos(yaw[i - 1]), math.sin(yaw[i - 1])
            x[i], y[i] = x[i - 1] + 0.02 * c, y[i - 1] + 0.02 * s
            dx[i] = 0.02 * scale
        tx, ty = 3.0 - x, 0.2 - y                                # tag in the robot frame
        fwd, left = np.cos(yaw) * tx + np.sin(yaw) * ty, -np.sin(yaw) * tx + np.cos(yaw) * ty
        z0 = np.zeros(n)
        tags = np.column_stack([t, z0 + 2, -left, z0, fwd - XM, z0, z0, z0, fwd - XM, z0])
        imu = np.column_stack([t, np.cos(yaw / 2), z0, z0, np.sin(yaw / 2), z0, z0, z0 + 0.05, z0, z0, z0 + 9.81, t])
        return dict(pic_t=t, depth_ok=np.r_[0, np.ones(n - 1)], depth_dx=dx, depth_dy=dy, depth_dth=np.r_[0, np.diff(yaw)], depth_cx=z0 + 1.0, depth_cy=z0,
                    depth_t_prev=np.r_[np.nan, t[:-1]], tags=tags, imu=imu, mount_rs=np.eye(3), yaw_sign=1.0, fitted=np.array([H, 0.0]), camera_x=XM)

    def test_tag_reference(self):
        for scale in (1.0, 0.9):
            a = self.arrays(scale)
            R = ro.against_tags(a, "depth", attitude(a))
            self.assertGreater(len(R), 3)
            self.assertAlmostEqual(np.hypot(R[:, 3], R[:, 4]).sum() / np.hypot(R[:, 1], R[:, 2]).sum(), scale, delta=0.01)

    def test_lens_beside_the_middle_is_found_and_corrected(self):
        n = 200
        t = np.arange(n) / 10.0
        yaw = 0.6 * np.sin(0.5 * t)
        d, y0, z0 = np.r_[0, np.diff(yaw)], 0.24, np.zeros(n)
        imu = np.column_stack([t, np.cos(yaw / 2), z0, z0, np.sin(yaw / 2), z0, z0, z0, z0, z0, z0 + 9.81, t])
        a = dict(pic_t=t, depth_ok=np.r_[0, np.ones(n - 1)], depth_dx=-np.sin(d) * y0, depth_dy=-(1 - np.cos(d)) * y0, depth_dth=d, depth_cx=z0 + 1, depth_cy=z0,
                 depth_t_prev=np.r_[np.nan, t[:-1]], imu=imu, mount_rs=np.eye(3), yaw_sign=1.0, ticks=np.column_stack([t] + [z0] * 13))
        y, x, _, _ = ro.camera_offset(a, attitude(a))
        self.assertAlmostEqual(y, y0, delta=0.01)
        self.assertAlmostEqual(x, 0.0, delta=0.01)
        self.assertLess(np.abs(ro.move_camera(a, y)["depth_dx"]).max(), 0.001)

    def test_response_finds_delay_and_sign(self):
        c = np.repeat(np.random.default_rng(4).choice([-0.4, 0.0, 0.4], 60), 20)
        for gain in (2.0, -2.0):                                 # -2: the rover turns the wrong way
            d, _, k = ro.response(c, gain * np.r_[np.zeros(6), c[:-6]])
            self.assertAlmostEqual(d, 0.3)
            self.assertAlmostEqual(k, gain, delta=0.01)

    def test_a_failed_picture_cuts_the_piece(self):
        a = self.arrays()
        a["depth_ok"][::8] = 0                                   # never 0.25 m in one piece
        self.assertEqual(len(ro.against_tags(a, "depth", attitude(a))), 0)

    def test_still_spans(self):
        rng = np.random.default_rng(2)
        t = np.arange(0, 60, 0.005)
        I = np.zeros((len(t), 12))
        I[:, 0] = I[:, 11] = t
        I[:, 1], I[:, 10] = 1.0, 9.81
        I[:, 5:8] = rng.normal(0, 0.002, (len(t), 3))
        moves = (t > 20) & (t < 30)
        I[moves, 7] += 0.3
        sp = ro.still_spans(dict(imu=I))
        self.assertEqual(len(sp), 2)
        self.assertAlmostEqual(sp[0][1], 19.5, delta=1.0)
        self.assertAlmostEqual(sp[1][0], 30.5, delta=1.0)

    def test_allan_of_white_noise_falls_with_the_square_root(self):
        x = np.random.default_rng(3).normal(0, 1.0, 200000)
        s = ro.allan(x, 0.01, (0.01, 1.0))
        self.assertAlmostEqual(s[0], 1.0, delta=0.05)
        self.assertAlmostEqual(s[1], 0.1, delta=0.01)
        self.assertTrue(math.isnan(ro.allan(x[:10], 0.01, (1.0,))[0]))


if __name__ == "__main__":
    unittest.main()
