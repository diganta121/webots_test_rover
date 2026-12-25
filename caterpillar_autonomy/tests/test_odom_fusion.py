"""Odometry fusion (autonomy/odomfuse.py): both cameras and the LiDAR against the wheels.   python -m unittest tests.test_odom_fusion"""
import dataclasses
import math
import os
import sys
import unittest

import cv2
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

    def test_the_way_compared_for_the_depth_scale_is_only_the_level_one(self):
        """Down a crater wall the rover slides 1.5 x as far as the wheels count: no sign of wrong distances (sensor_guard._see_drive)."""
        c = load_config(profile="webots", stage=5)
        fz = OdomFuse(c)
        for i in range(200):
            t, slope = 1.0 + 0.05 * i, i >= 100
            m = dict(ok=True, reason="ok", t_prev=t - 0.05, t=t, dx=0.01 * (1.5 if slope else 1.0), dy=0.0, dth=0.0, inliers=120, ratio=0.9, speed=0.2, cells=30, spread=0.6, mode="depth")
            fz.step(t, 0.05, 0.01, 0.0, "enc", [("front", vo_measurement(m, c["odometry"]["fuse"], 15.0 if slope else 0.0))], True, base_ok=True)
        cam, wheels = fz.src["front"].level_way
        self.assertAlmostEqual(cam / wheels, 1.0, delta=0.02)
        self.assertAlmostEqual(wheels, 1.0, delta=0.1)


class SmoothWallTests(unittest.TestCase):
    """Webots 2026-12-25, easy 3, t = 372-389: creeping and turning in front of the smooth arena wall. 34-53 features instead of 100, the picture 'stands', the wheels are sound:
    the position went 14 cm wrong in half a metre."""

    def drive(self, n_feat, k, v=0.10, w=0.13, way=0.5, **extra):
        f, tot = OdomFuse(CFG), 0.0
        def go(t0, n, v, w, k, feat, **more):
            tot = 0.0
            for i in range(1, n + 1):
                t = t0 + i * DT
                raw = dict(ok=True, dx=v * DT * k, dy=0.0, dth=w * DT, inliers=feat, ratio=0.85, t_prev=t - DT, t=t, cx=None, cy=None, reason="ok", mode="depth", **more)
                tot += f.step(t, DT, v * DT, w * DT, "enc", [("front", vo_measurement(raw, CFG["odometry"]["fuse"]))])["ds"]
            return tot
        go(0.0, 60, 0.3, 0.0, 1.0, 110, cells=20, spread=0.4, rms=0.005)          # proven on this ground
        n = int(way / v / DT)
        return f, go(10.0, n, v, w, k, n_feat, **{**dict(cells=9, spread=0.2, rms=0.01), **extra}), n * v * DT

    def test_a_weak_answer_does_not_overrule_sound_wheels(self):
        for feat, k in ((45, 0.49), (45, 0.75), (53, 0.0), (34, 0.49)):
            f, got, true = self.drive(feat, k)
            self.assertAlmostEqual(got, true, delta=0.02, msg=(feat, k))
            self.assertGreater(float(f.x[0]), 0.95)

    def test_standing_at_a_crawl_wins_only_after_a_longer_way(self):
        """0.10 m/s is the real rover's normal speed (recording of 2026-12-16): wheels that turn on the spot there must be found, but not by a few pictures."""
        _, got, true = self.drive(120, 0.2, w=0.0, way=0.25, cells=20, spread=0.4)
        self.assertAlmostEqual(got, true, delta=0.02)
        _, got, true = self.drive(120, 0.2, w=0.0, way=3.0, cells=20, spread=0.4)
        self.assertLess(got, 0.45 * true)
        _, got, true = self.drive(45, 0.2, w=0.0, way=3.0)                            # the smooth wall: too few features, however long it goes on
        self.assertAlmostEqual(got, true, delta=0.05)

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


class SmallSlipTests(unittest.TestCase):
    """Realistic Webots runs, 2026-12-25: the wheels counted 17 % too much, the depth camera was right to 1-2 %, and half of the error stayed: every answer lay inside agree_tol."""

    def drive(self, wheel, camera, secs=60.0, v=0.2, mode="depth", feat=120, noise=0.004):
        r, f, tot = np.random.default_rng(1), OdomFuse(CFG), 0.0
        for i in range(1, int(secs / DT) + 1):
            t = i * DT
            k = 1.0 if t < 4.0 else wheel                                         # the camera proves itself first
            raw = dict(ok=True, dx=v * DT * camera + r.normal(0, noise), dy=0.0, dth=0.0, inliers=feat, ratio=0.85, t_prev=t - DT, t=t, cx=None, cy=None, reason="ok", mode=mode,
                       cells=20, spread=0.4, rms=0.04)                                  # noisy single answers: rms 4 cm, quality 0.5
            tot += f.step(t, DT, v * DT * k, 0.0, "enc", [("front", vo_measurement(raw, CFG["odometry"]["fuse"]))])["ds"]
        return tot / (v * DT * int(secs / DT)), f

    def test_a_slip_of_12_and_17_percent_is_found(self):
        for k in (1.12, 1.17):
            got, _ = self.drive(k, 1.0)
            self.assertAlmostEqual(got, 1.0, delta=0.035, msg=k)

    def test_the_camera_s_own_few_percent_do_not_move_sound_wheels(self):
        for k in (0.96, 1.04, 1.10):                                              # 1.10: a wheel never counts too little, so the camera is wrong
            got, f = self.drive(1.0, k, noise=0.002)
            self.assertAlmostEqual(got, 1.0, delta=0.01, msg=k)
            self.assertFalse(f.src["front"].slips)
        got, _ = self.drive(1.0, 0.96)                                            # answers twice as noisy: its bias may get in, but never more than that
        self.assertGreater(got, 0.955)

    def test_the_floor_model_and_a_poor_view_cannot_claim_a_small_slip(self):
        for more in (dict(mode="floor"), dict(feat=40)):
            got, f = self.drive(1.12, 1.0, **more)
            self.assertFalse(f.src["front"].slips, more)
            self.assertAlmostEqual(got, 1.0 + 0.12 * 56 / 60, delta=0.02, msg=more)


class LateImuTests(unittest.TestCase):
    """Recording of 2026-12-16: the IMU data came 0.34 s late, with the right time stamps."""

    def drive(self, late, stamps):
        f, side, n = OdomFuse(CFG), 0.0, 0
        yaw = lambda t: 0.25 * math.sin(1.2 * max(t, 0.0))                               # noqa: E731  swinging left and right on the spot
        steps = int(40 / DT)
        for i in range(1, steps + 1):
            t = i * DT
            th = yaw(t) - yaw(t - DT)
            raw = dict(ok=True, dx=0.0, dy=0.0, dth=th, inliers=120, ratio=0.9, t_prev=t - DT, t=t, cx=1.5, cy=0.3, reason="ok", mode="depth", cells=20, spread=0.4, rms=0.005)
            o = f.step(t, DT, 0.0, yaw(t - late) - yaw(t - DT - late), "enc", [("front", vo_measurement(raw, CFG["odometry"]["fuse"]))], yaw_t=t - late if stamps else None)
            side += abs(o["dl"])
            n = max(n, len(f.held))
        return side, n

    def test_the_turn_is_taken_from_the_moment_of_the_picture(self):
        wrong, _ = self.drive(0.34, False)
        right, held = self.drive(0.34, True)
        self.assertGreater(wrong, 0.3)
        self.assertLess(right, 0.05 * wrong)
        self.assertLessEqual(held, 0.34 / DT + 2)

    def test_data_that_are_not_late_wait_for_nothing(self):
        for stamps in (True, False):
            side, held = self.drive(0.0, stamps)
            self.assertEqual(held, 0)
            self.assertLess(side, 0.02)

    def test_a_silent_imu_holds_a_picture_only_for_a_moment(self):
        f = OdomFuse(CFG)
        for i in range(1, 40):
            t = i * DT
            raw = dict(ok=True, dx=0.02, dy=0.0, dth=0.0, inliers=120, ratio=0.9, t_prev=t - DT, t=t, cx=1.5, cy=0.0, reason="ok", mode="depth", cells=20, spread=0.4, rms=0.005)
            f.step(t, DT, 0.02, 0.0, "enc", [("front", vo_measurement(raw, CFG["odometry"]["fuse"]))], yaw_t=0.5)
        self.assertLess(len(f.held), float(CFG["odometry"]["fuse"]["hold_yaw_s"]) / DT + 2)
        self.assertGreater(f.src["front"].t_used, 1.0)

    def test_an_attitude_a_little_too_old_is_better_than_none(self):
        import collections
        import types
        from autonomy.core import AutonomyCore
        fuse = dict(CFG["odometry"]["fuse"], late_imu=True)
        k = types.SimpleNamespace(cfg=dict(odometry=dict(fuse=fuse)), _att_log=collections.deque([(1.0, 0.01, 0.02), (1.1, 0.02, 0.04)]))
        self.assertEqual(AutonomyCore._attitude(k, 1.44), (0.02, 0.04))
        self.assertIsNone(AutonomyCore._attitude(k, 1.7))
        self.assertAlmostEqual(AutonomyCore._attitude(k, 1.05)[1], 0.03)
        fuse["late_imu"] = False
        self.assertIsNone(AutonomyCore._attitude(k, 1.44))
        self.assertFalse(CFG["odometry"]["fuse"]["late_imu"])


class WayDrivenTests(IsolatedTest):
    """Webots easy 3, realistic, 2026-12-25: the position was right (signed way +1.8 %), but the counted way 19 % too long: every correction back and forth was added as way."""

    def drive(self, steps):
        from autonomy.core import AutonomyCore
        from autonomy.sim.kinsim import SimIO
        from tests.harness import test_overrides
        cfg = load_config(profile="webots", stage=3, overrides=test_overrides(None, False, True))
        io, core = SimIO(cfg, seed=1), AutonomyCore(cfg)
        core.start(0.0)
        out = []
        for ds in steps:
            core._odometry = lambda frame, dt, t, ds=ds: (ds, 0.0, "enc", 1.0, ds, True)
            io.advance(DT)
            core.step(dataclasses.replace(io.read_frame(), image=None, image_new=False))
            out.append(core.dist_total)
        return out

    def test_corrections_back_and_forth_are_no_way(self):
        r = np.random.default_rng(0)
        e = r.normal(0, 0.006, 301)                                                # the position jitters by 6 mm
        driving = self.drive(0.013 + np.diff(e))[-1]
        self.assertAlmostEqual(driving, 0.013 * 300, delta=0.05)
        self.assertLess(self.drive(np.diff(e))[-1], 0.02)                          # standing

    def test_real_driving_back_is_counted_in_full(self):
        out = self.drive([0.02] * 50 + [-0.02] * 25 + [0.02] * 10)
        self.assertAlmostEqual(out[49], 1.0, delta=0.001)
        self.assertAlmostEqual(out[74], 1.5, delta=0.001)
        self.assertAlmostEqual(out[84], 1.7, delta=0.001)


class StandstillTests(unittest.TestCase):
    """Webots medium, realistic, 2026-12-25, t = 350-600: wedged in a crater, the wheels counted 11 m on the spot. The depth camera gave no answer ("only 7 features with depth"),
    so nothing spoke against the wheels."""

    def drive(self, still, secs=60.0, v=0.07, seen=(5.0, 55.0)):
        """Wheels turn with v all the time; the picture stands still in `seen`. Returns the way by the fusion after each step."""
        f, way = OdomFuse(CFG), [0.0]
        for i in range(1, int(secs / DT) + 1):
            t = i * DT
            m = dict(ok=False, dx=0.0, dy=0.0, dth=0.0, inliers=0, n=7, t_prev=t - DT, t=t, cx=None, cy=None, reason="only 7 features with depth", mode="depth")
            if still and seen[0] + 0.5 < t < seen[1]:
                m["still"] = dict(t0=max(seen[0], t - 4.0), t=t, need_m=0.06)
            way.append(way[-1] + f.step(t, DT, v * DT, 0.0, "enc", [("front", vo_measurement(m, CFG["odometry"]["fuse"]))])["ds"])
        return np.array(way), f

    def test_wheels_that_turn_on_the_spot_do_not_move_the_position(self):
        way, _ = self.drive(True)
        i, j = int(5.0 / DT), int(54.0 / DT)
        self.assertLess(abs(way[j] - way[i]), 0.02)
        self.assertLess(way[i:j].max() - way[i], 0.10)                                # what it takes to notice
        self.assertAlmostEqual(way[-1] - way[j], 0.07 * 6.0, delta=0.08)              # it drives on: the wheels count again

    def test_a_picture_that_cannot_say_leaves_the_wheels_alone(self):
        way, f = self.drive(False)
        self.assertAlmostEqual(way[-1], 0.07 * int(60 / DT) * DT, places=6)
        self.assertFalse(f.stands)

    def test_the_camera_goes_dark_while_standing(self):
        """No picture at all any more: after a moment the wheels count again."""
        f, tot = OdomFuse(CFG), 0.0
        for i in range(1, 400):
            t = i * DT
            m = dict(ok=False, dx=0.0, dy=0.0, dth=0.0, t_prev=t - DT, t=t, reason="", still=dict(t0=max(t - 4.0, 0.0), t=t, need_m=0.06))
            o = f.step(t, DT, 0.07 * DT, 0.0, "enc", [("front", vo_measurement(m, CFG["odometry"]["fuse"]))] if t < 10 else [])
            tot += o["ds"] if t > 11 else 0.0
        self.assertAlmostEqual(tot, 0.07 * (399 * DT - 11.0), delta=0.02)

    def pictures(self, change):
        """What GroundVO says after 1.5 s of pictures; change(picture, i) alters them."""
        from autonomy.vo import GroundVO
        r = np.random.default_rng(0)
        g = cv2.GaussianBlur(r.integers(0, 255, (480, 640)).astype(np.uint8), (0, 0), 2.5)
        g = cv2.normalize(g, None, 30, 225, cv2.NORM_MINMAX)
        vo, out = GroundVO(CFG, CameraModel.from_fov(640, 480, 1.04)), None
        for i in range(16):
            out = vo.update(change(g, i, r).astype(np.uint8), 0.1 * i)
        return out.get("still")

    def test_the_picture_knows_standing_from_driving(self):
        def noise(g, r):
            return np.clip(g.astype(float) + r.normal(0, 2, g.shape), 0, 255)

        def warp(g, k, x, y):
            return cv2.warpAffine(g, np.float32([[k, 0, 320 * (1 - k) + x], [0, k, 240 * (1 - k) + y]]), (640, 480), borderMode=cv2.BORDER_REFLECT)
        s = self.pictures(lambda g, i, r: noise(g, r))
        self.assertIsNotNone(s)
        self.assertLess(s["need_m"], 0.12)
        self.assertIsNotNone(self.pictures(lambda g, i, r: noise(warp(g, 1.0, 2.0 * math.sin(i), 3.0 * math.cos(i)), r)), "the body rocks")
        f = CameraModel.from_fov(640, 480, 1.04).fx * math.cos(math.radians(CFG["camera"]["pitch_deg"]))
        for way in (0.4, -0.4):                                                        # a view that turns 0.4 deg to the left moves everything to the right
            s = self.pictures(lambda g, i, r: noise(warp(g, 1.0, f * math.radians(way * i / 15.0), 0.0), r))
            self.assertAlmostEqual(math.degrees(s["turn"]), way, delta=0.05)
        self.assertIsNone(self.pictures(lambda g, i, r: noise(warp(g, 1.0 + 0.003 * i, 0, 0), r)), "driving: 4 cm per second, 2 m from a wall")
        for name, f in (("frozen", lambda g, i, r: g), ("dark", lambda g, i, r: noise(0.03 * g, r)), ("plain", lambda g, i, r: noise(0 * g + 120, r)),
                        ("blurred", lambda g, i, r: noise(cv2.GaussianBlur(g, (0, 0), 20), r)),
                        ("own arm in view", lambda g, i, r: noise(np.where(np.add.outer(np.zeros(480), np.arange(640)) < 90, g, 120), r))):
            self.assertIsNone(self.pictures(f), name)


class DriftSplitTests(unittest.TestCase):
    """tools/drift_split.py: each kind of error lands in its own column."""

    def test_each_cause_has_its_column(self):
        from tools.drift_split import split
        t = np.arange(0, 40, 0.25)
        x = 0.2 * t
        for col, P in ((5, np.c_[1.1 * x, 0 * x, 0 * x]), (6, np.c_[x, 0.05 * x, 0 * x]), (4, np.c_[x * math.cos(0.1), x * math.sin(0.1), 0 * x + 0.1])):
            A = np.c_[t, P, x, 0 * x, 0 * x, 0 * t]
            r = split(A)[0]
            self.assertAlmostEqual(r[col], r[3], delta=0.001)
            self.assertAlmostEqual(sum(r[4:7]) - r[col], 0.0, delta=0.001)
        A[80:, 7] = 1                                            # a tag fix in the middle: two stretches, the step of the fix belongs to neither
        A[80:, 1] += 5.0
        R = split(A, secs=15.0)
        self.assertEqual(len(R), 2)
        self.assertLess(R[:, 3].max(), 1.0)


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

    def test_hardware_moves_the_position_with_it(self):
        c = load_config(profile="hardware")
        self.assertTrue(c["odometry"]["fuse"]["enabled"])
        self.assertTrue(c["odometry"]["fuse"]["steer"] and c["vo"]["use_for_odometry"])        # steer needs both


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


class PlainFloor(unittest.TestCase):
    """No encoders, a plain floor: a few answers of tracking noise ("standing") must not stop the position; many in a row must (the rover is stuck)."""

    def way(self, n_wrong):
        from autonomy.config import load_config
        from autonomy.odomfuse import OdomFuse
        f, S, t = OdomFuse(load_config(profile="webots", stage=1)), 0.0, 0.0
        for k in range(1, 61):                                     # 3 s at 0.3 m/s, a picture every 0.1 s
            t = 0.05 * k
            m = dict(t_prev=t - 0.1, t=t, dx=0.0, dy=0.0, dth=0.0, ok=True, sx=0.003, sy=0.006, sth=0.004, inliers=60, reason="ok", mode="floor")
            S += f.step(t, 0.05, 0.015, 0.0, "cmd", [("front", m)] if k % 2 == 0 and 20 <= k < 20 + 2 * n_wrong else [])["ds"]
        return S

    def test_two_wrong_answers_do_not_stop_the_position(self):
        self.assertAlmostEqual(self.way(2), 0.9, delta=0.05)

    def test_a_rover_that_stands_for_long_is_believed(self):
        self.assertLess(self.way(20), 0.5)


if __name__ == "__main__":
    unittest.main()
