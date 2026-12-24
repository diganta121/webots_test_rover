"""Odometry fusion (autonomy/odomfuse.py): both cameras and the LiDAR against the wheels.   python -m unittest tests.test_odom_fusion"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from adapters.rear_camera import RearTags, jpg_text, rear_cfg  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.ekf import PoseEKF  # noqa: E402
from autonomy.filters import FilterBank, PosePF  # noqa: E402
from autonomy.odomfuse import LidarOdom, OdomFuse, vo_measurement  # noqa: E402
from autonomy.sim.kinsim import KinSim  # noqa: E402
from autonomy.ukf import PoseUKF, make_pose_filter  # noqa: E402
from autonomy.vision import CameraModel  # noqa: E402
from tests import IsolatedTest  # noqa: E402

CFG = load_config(profile="webots", stage=5)
DT = 0.064


def motion(a, b):
    """Robot displacement a -> b in the frame of a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return c * dx + s * dy, -s * dx + c * dy, b[2] - a[2]


def run(secs=20.0, v=0.3, w=0.0, side=0.0, wheel=lambda t: 1.0, cams=("front", "rear"), scale=None, late=0.0, base="enc", imu=True, cfg=None, seed=0, noise=0.002,
        gyro=1.0):
    """Drives for `secs` s; returns (fuse, driven forward, forward by the fusion, sideways, sideways by the fusion, events, turn by the fusion)."""
    r = np.random.default_rng(seed)
    said = []
    f = OdomFuse(cfg or CFG, lambda m, *a, **k: said.append(m))
    x, hist, pend, S, L, TH, prev = np.zeros(3), [(0.0, np.zeros(3))], [], 0.0, 0.0, 0.0, {}
    every = {"front": 1, "rear": 2, "lidar": 2}
    for i in range(1, int(secs / DT) + 1):
        t = i * DT
        th = x[2] + w * DT / 2
        x = x + [v * DT * math.cos(th) - side * DT * math.sin(th), v * DT * math.sin(th) + side * DT * math.cos(th), w * DT]
        hist.append((t, x.copy()))
        for n in cams:
            if i % every[n] == 0:
                a = prev.get(n, (0.0, np.zeros(3)))
                d = np.array(motion(a[1], x)) * [(scale or {}).get(n, 1.0), (scale or {}).get(n, 1.0), 1.0] + r.normal(0, 1, 3) * [noise, noise, 0.002]
                pend.append((t + late, n, dict(ok=True, dx=d[0], dy=d[1], dth=d[2], inliers=80, ratio=0.9, t_prev=a[0], t=t, cx=None, cy=None, reason="ok",
                                              sx=0.004, sy=0.004, sth=0.004)))
                prev[n] = (t, x.copy())
        now, pend = [p[1:] for p in pend if p[0] <= t + 1e-9], [p for p in pend if p[0] > t + 1e-9]
        o = f.step(t, DT, v * DT * wheel(t), w * DT * gyro, base, now, imu)
        S, L, TH = S + o["ds"], L + o["dl"], TH + o["dth"]
    n = int(secs / DT) * DT
    return f, v * n, S, side * n, L, said, TH


class FusionTests(unittest.TestCase):
    def test_wheel_slip_of_30_percent_is_corrected(self):
        f, true, got, *_ = run(wheel=lambda t: 1.0 / 0.7 if 5 < t < 12 else 1.0)          # the wheels count 43 % too much for 7 s
        self.assertAlmostEqual(got, true, delta=0.02 * true)
        alone = true + 7 * 0.3 * 0.43
        self.assertGreater(abs(alone - true), 0.10 * true)

    def test_a_dead_encoder_is_carried_by_the_cameras(self):
        _, true, got, *_ = run(wheel=lambda t: 0.0 if t > 4 else 1.0)
        self.assertAlmostEqual(got, true, delta=0.03 * true)

    def test_commanded_speed_only_is_corrected(self):
        _, true, got, *_ = run(wheel=lambda t: 0.5, base="cmd")
        self.assertAlmostEqual(got, true, delta=0.04 * true)

    def test_one_camera_with_a_wrong_scale_is_dropped_and_named(self):
        for bad, k in (("rear", 1.4), ("front", 0.6)):
            f, true, got, _, _, said, _ = run(scale={bad: k}, secs=30)
            self.assertAlmostEqual(got, true, delta=0.03 * true, msg=bad)
            self.assertTrue(f.src[bad].dropped)
            self.assertTrue(any(f"{bad} camera is NOT used" in m for m in said), said)
            self.assertTrue(f.problems())

    def test_nothing_is_counted_twice_with_two_cameras_and_late_pictures(self):
        for cams in (("front",), ("rear",), ("front", "rear"), ("front", "rear", "lidar")):
            for late in (0.0, 0.2):
                _, true, got, *_ = run(cams=cams, late=late, w=0.1)
                self.assertAlmostEqual(got, true, delta=0.015 * true, msg=(cams, late))

    def test_a_late_picture_still_corrects_the_slip(self):
        _, true, got, *_ = run(wheel=lambda t: 1.0 / 0.7 if 5 < t < 12 else 1.0, late=0.2)
        self.assertAlmostEqual(got, true, delta=0.03 * true)

    def test_sliding_sideways_while_turning_on_the_spot(self):
        """Webots 2026-12-24, easy layout 2: 0.6 m towards the wall during one turn; the wheels saw nothing."""
        _, _, fwd, side, got, *_ = run(secs=12, v=0.0, w=0.4, side=0.05)
        self.assertAlmostEqual(got, side, delta=0.10 * side)
        self.assertLess(abs(fwd), 0.05)

    def test_without_an_imu_the_cameras_correct_the_turn(self):
        *_, th = run(secs=15, w=0.2, gyro=0.6, imu=False, base="enc")
        self.assertAlmostEqual(th, 0.2 * int(15 / DT) * DT, delta=0.15)

    def test_no_texture_leaves_the_wheels_exactly_as_they_were(self):
        f, true, got, *_ = run(cams=())
        self.assertAlmostEqual(got, true, places=9)
        o = f.step(100.0, DT, 0.02, 0.0, "enc", [("front", vo_measurement(dict(ok=False, dx=0, dy=0, dth=0, t=100.0, t_prev=99.9, reason="floor too uniform"), f.c))])
        self.assertFalse(o["visual"])
        self.assertAlmostEqual(o["ds"], 0.02, places=9)

    def test_an_unmeasured_rear_mount_counts_only_after_it_agreed(self):
        c = load_config(profile="webots", overrides={"camera_rear": {"verified": False}})
        f, *_, said, _ = run(cams=("rear",), cfg=c)
        self.assertTrue(f.src["rear"].trusted and any("agrees with the enc distance" in m for m in said))
        f, true, got, _, _, said, _ = run(cams=("rear",), cfg=c, scale={"rear": 1.3})
        self.assertFalse(f.src["rear"].trusted)
        self.assertAlmostEqual(got, true, places=6)
        self.assertIn("check its height", f.status(20.0)["sources"]["rear"]["state"] + f.src["rear"].reason)


class WheelsFirstTests(unittest.TestCase):
    """Webots medium 2026-12-25: the floor model on hills said x0.79 / x1.2, the slip factor went to 2.7 and the position 0.9 m away."""

    def test_one_floor_picture_never_beats_sound_wheels(self):
        for k in (0.75, 1.3):
            f, true, got, *_ = run(cams=("front",), scale={"front": k}, secs=20)
            self.assertAlmostEqual(got, true, delta=0.06 * true, msg=k)
            self.assertTrue(f.src["front"].dropped)
            self.assertLessEqual(float(f.x[0]), 1.15 + 1e-9)

    def test_depth_is_believed_only_after_it_agreed_on_that_ground(self):
        f = OdomFuse(CFG)
        def go(t0, n, k, slope):
            tot = 0.0
            for i in range(1, n + 1):
                t = t0 + i * DT
                m = dict(ok=True, dx=0.02 * k, dy=0.0, dth=0.0, inliers=80, ratio=0.9, t_prev=t - DT, t=t, cx=None, cy=None, reason="ok", sx=0.004, sy=0.004, sth=0.01, mode="depth", slope=slope)
                tot += f.step(t, DT, 0.02, 0.0, "enc", [("front", m)])["ds"]
            return tot
        self.assertAlmostEqual(go(0.0, 30, 0.6, True), 0.6, delta=0.01)          # never agreed with the wheels here: the wheels go on
        self.assertAlmostEqual(go(10.0, 30, 1.0, True), 0.6, delta=0.03)
        self.assertIn("slope", f.src["front"].proven)
        self.assertAlmostEqual(go(20.0, 60, 0.6, True), 0.72, delta=0.06)        # proven: now it corrects a real slip


class SmoothWallTests(unittest.TestCase):
    """Webots 2026-12-25, easy 3, t = 372-389: creeping and turning in front of the smooth arena wall. 34-53 features instead of 100, the picture 'stands', the wheels are sound:
    the position went 14 cm wrong in half a metre."""

    def drive(self, n_feat, k, v=0.10, w=0.13, **extra):
        f, tot = OdomFuse(CFG), 0.0
        def go(t0, n, v, w, k, feat, **more):
            tot = 0.0
            for i in range(1, n + 1):
                t = t0 + i * DT
                raw = dict(ok=True, dx=v * DT * k, dy=0.0, dth=w * DT, inliers=feat, ratio=0.85, t_prev=t - DT, t=t, cx=None, cy=None, reason="ok", mode="depth", **more)
                tot += f.step(t, DT, v * DT, w * DT, "enc", [("front", vo_measurement(raw, CFG["odometry"]["fuse"]))])["ds"]
            return tot
        go(0.0, 60, 0.3, 0.0, 1.0, 110, cells=20, spread=0.4, rms=0.005)          # proven on this ground
        n = int(0.5 / v / DT)
        return f, go(10.0, n, v, w, k, n_feat, **{**dict(cells=9, spread=0.2, rms=0.01), **extra}), n * v * DT

    def test_a_weak_answer_does_not_overrule_sound_wheels(self):
        for feat, k in ((45, 0.49), (45, 0.75), (53, 0.0), (34, 0.49)):
            f, got, true = self.drive(feat, k)
            self.assertAlmostEqual(got, true, delta=0.02, msg=(feat, k))
            self.assertGreater(float(f.x[0]), 0.95)

    def test_standing_at_a_crawl_does_not_win_alone_even_with_many_features(self):
        _, got, true = self.drive(120, 0.2, w=0.0, cells=20, spread=0.4)
        self.assertAlmostEqual(got, true, delta=0.02)

    def test_a_good_answer_still_corrects_a_real_slip(self):
        _, got, true = self.drive(120, 0.7, v=0.3, w=0.0, cells=20, spread=0.4)
        self.assertAlmostEqual(got, 0.7 * true, delta=0.10 * true)

    def test_a_useless_answer_is_no_answer_and_the_log_shows_why(self):
        f, got, true = self.drive(16, 0.4, cells=3, spread=0.03)
        self.assertAlmostEqual(got, true, delta=0.005)
        st = f.status(20.0)["sources"]["front"]
        self.assertIn("not usable here", st["state"])
        self.assertEqual(st["inl"], 16)
        self.assertIsNotNone(st["sigma_mm"])

    def test_points_on_one_line_give_little_spread(self):
        from autonomy.vo import GroundVO
        cam = CameraModel.from_fov(640, 480, 1.04)
        r = np.random.default_rng(0)
        for line in (True, False):
            vo = GroundVO(CFG, cam)
            vo.prev, vo.prev_t, vo.prev_d, vo.prev_att = np.zeros((480, 640), np.uint8), 0.0, None, None
            P = np.column_stack([1.0 + (0.002 * r.normal(size=60) if line else r.uniform(0, 1.5, 60)), r.uniform(-0.6, 0.6, 60), r.uniform(0, 0.3, 60)])
            vo._points = lambda uv, d, att, P=P: (P, np.ones(60, bool), P[:, 0])
            out = dict(t=0.1, ok=False)
            px = r.uniform(0, 470, (60, 2))
            vo._motion3d(px, px, None, None, out)
            self.assertTrue(out["ok"], out.get("reason"))
            self.assertEqual(out["spread"] < 0.02, line)


class DepthMotionTests(unittest.TestCase):
    """Rendered hills: the 3D points of the features, levelled with the attitude, give the horizontal motion."""

    def test_over_a_hill_the_depth_is_right_where_the_floor_model_is_not(self):
        from autonomy.vo import GroundVO
        c = load_config(profile="webots", stage=5, overrides={"depth": {"enabled": True}, "features": {"lidar": False}, "yolo": {"enabled": False},
                                                              "sim": {"floor_texture": True, "terrain": {"enabled": True, "preset": "medium"}}})
        from autonomy.sim.kinsim import SimIO
        io = SimIO(c, seed=1, start=dict(x=3.6, y=2.4, yaw=0.0))
        sim, vo3, vof = io.sim, None, None
        true, got, flat, n = np.zeros(2), np.zeros(2), np.zeros(2), 0
        last = None
        from autonomy.types import DriveCommand
        for i in range(70):
            io.apply(DriveCommand(v=0.25, w=0.1 * math.sin(0.1 * i)))
            io.advance(DT)
            fr = io.read_frame()
            if not fr.depth_new or "rs_gray" not in fr.aux:
                continue
            _, g, (w, h, fx, fy, cx, cy), _ = fr.aux["rs_gray"]
            if vo3 is None:
                cam = CameraModel.from_fov(w, h, 2 * math.atan(w / 2 / fx))
                vo3, vof = GroundVO(c, cam), GroundVO(c, cam)
            m = ATT(c, fr)
            a, b = vo3.update(g, fr.t, fr.depth, m), vof.update(g, fr.t)
            p = (sim.x, sim.y, sim.yaw)
            if last is not None and a["ok"]:
                d = motion(last, p)
                true += [d[0], abs(d[1])]
                got += [a["dx"], abs(a["dy"] - d[1])]
                flat += [b["dx"] if b["ok"] else 0.0, 0.0]
                n += 1
            last = p
        self.assertGreater(n, 15)
        self.assertAlmostEqual(got[0], true[0], delta=0.08 * true[0])
        self.assertGreater(abs(flat[0] - true[0]), 0.15 * true[0])
        self.assertLess(got[1] / n, 0.01)


def ATT(c, fr):
    from autonomy.imu import ImuMount
    r, p, _ = ImuMount(c).attitude(fr.imu.q)
    return r, p


class FilterTests(IsolatedTest):
    def test_sideways_motion_reaches_every_filter(self):
        for F in (PoseEKF, PoseUKF, PosePF, FilterBank):
            f = F(CFG)
            f.init_pose(1.0, 1.0, math.pi / 2, 0.01, 0.01, 0.0)
            for _ in range(20):
                f.predict(0.02, 0.0, 1.0, DT, 0.01)
            self.assertAlmostEqual(float(f.x[0]), 1.0 - 0.2, delta=0.03, msg=F.__name__)          # facing +y: left is -x
            self.assertAlmostEqual(float(f.x[1]), 1.4, delta=0.03, msg=F.__name__)

    def test_auto_takes_the_ukf_only_with_a_lidar(self):
        self.assertEqual(CFG["ekf"]["kind"], "auto")
        for lidar, kind in ((True, "ukf"), (False, "ekf")):
            c = load_config(profile="webots", stage=5, overrides={"features": {"lidar": lidar}})
            self.assertEqual(make_pose_filter(c).kind, kind)
        c = load_config(profile="webots", stage=5, overrides={"features": {"lidar": False}, "ekf": {"kind": "ukf"}})
        self.assertEqual(make_pose_filter(c).kind, "ukf")

    def test_hardware_only_measures(self):
        c = load_config(profile="hardware")
        self.assertTrue(c["odometry"]["fuse"]["enabled"])
        self.assertFalse(c["odometry"]["fuse"]["steer"])


class LidarOdomTests(unittest.TestCase):
    @staticmethod
    def scan(p, r):
        a = np.linspace(-math.pi, math.pi, 360, endpoint=False) + p[2]
        c, s = np.cos(a), np.sin(a)
        with np.errstate(divide="ignore"):
            d = np.minimum.reduce([np.where(c > 0, (9 - p[0]) / c, np.inf), np.where(c < 0, -p[0] / c, np.inf), np.where(s > 0, (5 - p[1]) / s, np.inf), np.where(s < 0, -p[1] / s, np.inf)])
        d = d + r.normal(0, 0.01, len(d))
        return np.column_stack([d * np.cos(a - p[2]), d * np.sin(a - p[2])])

    def test_motion_between_scans_without_any_help(self):
        r, lo, p, tot, err = np.random.default_rng(0), LidarOdom(CFG["odometry"]["fuse"]), np.array([3.0, 2.0, 0.3]), np.zeros(2), []
        q = p.copy()
        for i in range(60):
            m = lo.update(self.scan(p, r), 0.1 * i, (0.0, 0.0, 0.0))
            if i:
                self.assertTrue(m["ok"], m["reason"])
                d = np.array(motion(q, p))
                tot += [m["dx"], d[0]]
                err.append(abs(np.array([m["dx"], m["dy"], m["dth"]]) - d))
            q = p.copy()
            p = p + [0.03 * math.cos(p[2]), 0.03 * math.sin(p[2]), 0.02]
        self.assertAlmostEqual(tot[0], tot[1], delta=0.05)
        self.assertLess(float(np.mean(err, 0)[:2].max()), 0.01)


class RearCameraTests(unittest.TestCase):
    """Rendered floor: the camera looks back, the numbers are the ROBOT's motion."""

    def test_forward_is_plus_and_left_turn_is_plus(self):
        c = load_config(profile="webots", overrides={"sim": {"floor_texture": True, "marker_noise_m": 0.0, "camera_true": {"yaw_deg": 180.0}}, "yolo": {"enabled": False}})
        rc = rear_cfg(c)
        tags = RearTags(c)
        c["camera"].update({k: rc["camera"][k] for k in ("x_m", "y_m", "z_m", "pitch_deg", "yaw_deg", "width", "height", "hfov_rad")})
        sim = KinSim(c, start=dict(x=4.0, y=2.5, yaw=0.4))
        sim.cam = CameraModel.from_config(rc)
        self.assertFalse(tags.motion(sim.render_camera(), 0.0)["ok"])
        for k, (ds, dth) in enumerate([(0.04, 0.0), (0.04, 0.03), (0.0, 0.06), (-0.03, 0.0), (0.04, -0.04)]):
            sim.x += ds * math.cos(sim.yaw + dth / 2)
            sim.y += ds * math.sin(sim.yaw + dth / 2)
            sim.yaw += dth
            r = tags.motion(sim.render_camera(), 0.125 * (k + 1))
            self.assertTrue(r["ok"], r["reason"])
            self.assertAlmostEqual(r["dx"], ds, delta=0.008, msg=(ds, dth))
            self.assertAlmostEqual(r["dy"], 0.0, delta=0.012, msg=(ds, dth))
            self.assertAlmostEqual(r["dth"], dth, delta=0.008, msg=(ds, dth))

    def test_numbers_and_picture_pass_the_ros_link(self):
        import json
        from adapters.ros_io import RosIO
        from autonomy import ioserver
        import inspect
        src = inspect.getsource(ioserver)
        self.assertIn('"rear_vo", "rear_jpg"', src)
        img = np.full((480, 640, 3), 90, np.uint8)
        img[:, :320] = (0, 0, 200)
        txt = jpg_text(img)
        self.assertLess(len(txt), 30000)
        io = RosIO(load_config(profile="webots"), lambda c, e: None)
        self.assertIsNone(io.rear_image)
        vo = dict(ok=True, dx=0.02, dy=0.0, dth=0.0, t=1.0, t_prev=0.9)
        io.on_state(1.0, json.loads(json.dumps(dict(link_ok=True, aux=dict(rear_vo=vo, rear_jpg=txt)))))
        io.on_state(1.1, dict(link_ok=True, aux=dict(rear_vo=vo)))
        f = io.read_frame()
        self.assertEqual(f.aux["rear_vo"], vo)
        self.assertNotIn("rear_jpg", f.aux)
        im = io.rear_image
        self.assertEqual(im.shape[:2], (240, 320))
        self.assertGreater(int(im[100, 50, 2]), 150)
        from types import SimpleNamespace
        from autonomy.dashboard import api_get
        import threading
        app = SimpleNamespace(io=io, cfg=load_config(profile="webots"), lock=threading.RLock())
        code, body, kind = api_get(app, "/rear.jpg", "")
        self.assertEqual((code, kind), (200, "image/jpeg"))
        self.assertGreater(len(body), 1000)


if __name__ == "__main__":
    unittest.main()
