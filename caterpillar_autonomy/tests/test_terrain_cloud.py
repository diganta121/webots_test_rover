"""MAP-01 / MAP-02: depth -> robot-frame cloud, voxel filter, gravity alignment, attitude source order.
python -m unittest tests.test_terrain_cloud -v"""
import math
import os
import sys
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.terrain import synth  # noqa: E402
from autonomy.terrain.cloud import (Cloud, align_gravity, attitude_for, attitude_from_cam_gravity, cloud_for_frame, depth_to_cloud,  # noqa: E402
                                    fit_floor_plane, mount_rotation)
from autonomy.types import DepthFrame, SensorFrame  # noqa: E402

MOUNT = dict(x_m=0.35, y_m=0.02, z_m=0.45, pitch_deg=18.0)


def render(scene, mount=MOUNT, xyz=(0, 0, 0), yaw=0.0, pitch_up=0.0, roll=0.0, w=212, h=120, noise=None, rng=(0.1, 6.0)):
    C, R = synth.camera_pose(xyz, yaw, mount, pitch_up, roll)
    return synth.render_depth(scene, C, R, w, h, noise=noise, rng_lim=rng)


class CloudGeometryTests(unittest.TestCase):
    def test_flat_floor_noiseless_is_exact(self):
        c = depth_to_cloud(render(synth.Scene()), MOUNT, 0.0, (0.1, 6.0))
        self.assertGreater(len(c.pts), 10000)
        self.assertLess(float(np.abs(c.pts[:, 2]).max()), 0.001)          # gate: < 1 mm
        self.assertEqual(c.pts.dtype, np.float32)
        self.assertEqual(len(c.rng), len(c.pts))

    def test_box_noiseless_is_exact(self):
        x0, x1, y0, y1, hb = 1.2, 1.6, -0.3, 0.25, 0.15
        s = synth.Scene().box(x0, x1, y0, y1, hb)
        c = depth_to_cloud(render(s), MOUNT, 0.0, (0.1, 6.0))
        p = c.pts.astype(np.float64)
        e_top = np.abs(p[:, 2] - s.height(p[:, 0], p[:, 1]))
        on_face = np.zeros(len(p), bool)
        inside_y = (p[:, 1] > y0 - 1e-3) & (p[:, 1] < y1 + 1e-3)
        inside_x = (p[:, 0] > x0 - 1e-3) & (p[:, 0] < x1 + 1e-3)
        low = (p[:, 2] > -1e-3) & (p[:, 2] < hb + 1e-3)
        for xf in (x0, x1):
            on_face |= (np.abs(p[:, 0] - xf) < 1e-3) & inside_y & low
        for yf in (y0, y1):
            on_face |= (np.abs(p[:, 1] - yf) < 1e-3) & inside_x & low
        err = np.where(on_face, 0.0, e_top)
        self.assertLess(float(err.max()), 0.001)
        self.assertGreater(int(((p[:, 2] > hb - 1e-3) & inside_x & inside_y).sum()), 50)   # the top was seen
        self.assertGreater(int(on_face.sum()), 50)                                         # and the front face

    def test_matches_the_old_depth_processor_math(self):
        from autonomy.depth import DepthProcessor
        fr = render(synth.Scene().box(1.0, 1.3, -0.2, 0.2, 0.2))
        dp = DepthProcessor({"depth": dict(MOUNT, stride=1, min_range_m=0.1, max_range_m=6.0)})
        x, y, hgt, rng, _ = dp.points_robot(fr, 1)
        c = depth_to_cloud(fr, MOUNT, 0.0, (0.1, 6.0))
        old = np.stack([x, y, hgt], 1)
        self.assertEqual(old.shape, c.pts.shape)
        self.assertLess(float(np.abs(old - c.pts).max()), 1e-4)
        self.assertLess(float(np.abs(rng - c.rng).max()), 1e-6)

    def test_global_cloud_uses_the_accepted_live_floor_mount(self):
        from types import SimpleNamespace
        actual = dict(MOUNT)
        fr = render(synth.Scene(), actual)
        cfg = {"depth": dict(actual, z_m=actual["z_m"] - 0.2, pitch_deg=actual["pitch_deg"] - 8.0), "terrain": {}}
        core = SimpleNamespace(depth=SimpleNamespace(_live=(actual["z_m"], actual["pitch_deg"])), imu=None)
        cloud, _att = cloud_for_frame(fr, cfg, core=core)
        self.assertLess(float(np.abs(cloud.pts[:, 2]).max()), 0.001)

    def test_mount_roll_and_yaw_signs(self):
        R = mount_rotation(dict(yaw_deg=90.0))
        np.testing.assert_allclose(R @ [0, 0, 1], [0, 1, 0], atol=1e-9)    # optical forward -> robot left when yawed CCW 90
        R = mount_rotation(dict(roll_deg=10.0))
        v = R @ [1, 0, 0]                                                   # optical right: roll + = left side up -> right side down
        self.assertLess(v[2], -0.15)
        R = mount_rotation(dict(pitch_deg=10.0))
        self.assertLess((R @ [0, 0, 1])[2], -0.15)                          # pitch + = looks down

    def test_rolled_and_yawed_mount_over_a_floor(self):
        m = dict(x_m=0.2, y_m=-0.1, z_m=0.5, pitch_deg=20.0, roll_deg=6.0, yaw_deg=-12.0)
        c = depth_to_cloud(render(synth.Scene(), m), m, 0.0, (0.1, 6.0))
        self.assertLess(float(np.abs(c.pts[:, 2]).max()), 0.001)
        self.assertLess(float(np.median(np.arctan2(c.pts[:, 1] - m["y_m"], c.pts[:, 0] - m["x_m"]))), -0.1)   # looks right of fwd

    def test_voxel_filter_keeps_the_geometry_and_cuts_points(self):
        fr = render(synth.Scene(), w=424, h=240)
        c0 = depth_to_cloud(fr, MOUNT, 0.0, (0.1, 6.0))
        c1 = depth_to_cloud(fr, MOUNT, 0.05, (0.1, 6.0))
        self.assertLess(len(c1.pts), len(c0.pts) / 3)
        self.assertLess(float(np.abs(c1.pts[:, 2]).max()), 0.001)                    # centroids of a plane stay on the plane
        q = np.floor(c1.pts / 0.05).astype(np.int64)
        self.assertEqual(len(np.unique(q, axis=0)), len(q))                          # one point per voxel
        self.assertEqual(c1.n_valid, len(c0.pts))

    def test_uint16_depth_and_range_limits(self):
        fr = render(synth.Scene())
        u16 = DepthFrame(fr.t, np.round(fr.depth * 1000).astype(np.uint16), fr.fx, fr.fy, fr.cx, fr.cy)
        c = depth_to_cloud(u16, MOUNT, 0.0, (0.5, 2.0))
        self.assertGreater(len(c.pts), 1000)
        self.assertTrue(((c.rng > 0.5) & (c.rng < 2.0)).all())
        self.assertLess(float(np.abs(c.pts[:, 2]).max()), 0.003)                     # mm quantisation

    def test_speed_848x480(self):
        import cv2
        fr = render(synth.Scene().box(1.2, 1.5, -0.2, 0.2, 0.15), w=212, h=120)
        big = DepthFrame(0.0, cv2.resize(fr.depth, (848, 480), interpolation=cv2.INTER_NEAREST), fr.fx * 4, fr.fy * 4, fr.cx * 4, fr.cy * 4)
        out = {}
        for stride, vox in ((1, 0.0), (2, 0.0), (2, 0.03)):
            ts = []
            for _ in range(25):
                t0 = time.perf_counter()
                depth_to_cloud(big, MOUNT, vox, (0.3, 4.0), stride)
                ts.append((time.perf_counter() - t0) * 1e3)
            out[(stride, vox)] = (np.percentile(ts, 50), np.percentile(ts, 95))
        print("\ncloud 848x480 ms (p50, p95):", {k: tuple(round(v, 2) for v in vv) for k, vv in out.items()})
        self.assertLess(out[(2, 0.0)][0], 100.0)         # sanity only (shared CPU); gate measured with tools/terrain_debug_png.py --bench


class GravityTests(unittest.TestCase):
    def test_tilted_robot_over_a_flat_floor_reads_flat_after_alignment(self):
        for pitch_up, roll in ((math.radians(8), math.radians(5)), (math.radians(-10), math.radians(-7)), (0.0, math.radians(12))):
            fr = render(synth.Scene(), pitch_up=pitch_up, roll=roll, noise=(0.002, 0.004))
            c = depth_to_cloud(fr, MOUNT, 0.0, (0.3, 4.0))
            raw = float(np.percentile(np.abs(c.pts[:, 2]), 95))
            r, p = synth.imu_attitude(0.0, pitch_up, roll)
            a = align_gravity(c, r, p, "test")
            near = np.hypot(a.pts[:, 0], a.pts[:, 1]) < 2.5
            med = float(np.median(a.pts[near, 2]))
            self.assertLess(abs(med), 0.01, (pitch_up, roll))                       # gate: |h| < 1 cm after alignment
            nf = depth_to_cloud(render(synth.Scene(), pitch_up=pitch_up, roll=roll), MOUNT, 0.0, (0.3, 4.0))
            self.assertLess(float(np.abs(align_gravity(nf, r, p, "t").pts[:, 2]).max()), 0.001)
            self.assertGreater(raw, 0.08)                                            # without alignment it was far from flat
            self.assertTrue(a.aligned)

    def test_a_ten_degree_ramp_stays_a_ramp(self):
        g = math.tan(math.radians(10))
        s = synth.Scene().ramp(0.8, 4.0, -3, 3, 10.0)
        # (a) level robot in front of the ramp, (b) robot standing ON the ramp (pitched 10 deg nose up)
        for xyz, pitch_up in (((0, 0, 0), 0.0), ((1.5, 0, 0.7 * g), math.radians(10))):
            c = depth_to_cloud(render(s, xyz=xyz, pitch_up=pitch_up), MOUNT, 0.0, (0.3, 3.0))
            r, p = synth.imu_attitude(0.0, pitch_up, 0.0)
            a = align_gravity(c, r, p, "t")
            wx = a.pts[:, 0] + xyz[0]
            on = wx > 1.0
            A = np.stack([wx[on], np.ones(on.sum())], 1)
            k, b = np.linalg.lstsq(A, a.pts[on, 2] + xyz[2], rcond=None)[0]
            self.assertAlmostEqual(math.degrees(math.atan(k)), 10.0, delta=0.2)     # it is a 10 deg slope, not a wall / obstacle
            self.assertAlmostEqual(-b / k, 0.8, delta=0.02)


class AttitudeSourceTests(unittest.TestCase):
    def _cam_gravity(self, pitch_up, roll, mount=MOUNT):
        _, R_wo = synth.camera_pose((0, 0, 0), 0.0, mount, pitch_up, roll)
        return R_wo.T @ np.array([0.0, 0.0, -1.0])                                  # gravity (down) in the optical frame

    def test_realsense_gravity_gives_the_robot_attitude(self):
        pu, ro = math.radians(7), math.radians(-4)
        g = self._cam_gravity(pu, ro)
        r, p = attitude_from_cam_gravity(g, MOUNT)
        r0, p0 = synth.imu_attitude(0.0, pu, ro)
        self.assertAlmostEqual(r, r0, places=6)
        self.assertAlmostEqual(p, p0, places=6)
        fr = SensorFrame(t=10.0, aux={"cam_gravity": (9.9, *g)})
        att = attitude_for(fr, None, None, {"depth": MOUNT})
        self.assertEqual(att.src, "realsense")
        self.assertAlmostEqual(att.pitch, p0, places=6)

    def test_order_bno_then_plane_then_static_and_disagreement(self):
        class Imu:
            sample = object()
            roll, pitch = 0.0, math.radians(5.0)

            def fresh(self, t):
                return True

        class Core:
            imu = Imu()

        cfg = {"depth": MOUNT}
        g = self._cam_gravity(0.0, 0.0)
        att = attitude_for(SensorFrame(t=1.0, aux={"cam_gravity": (1.0, *g)}), Core(), None, cfg)
        self.assertEqual(att.src, "realsense")
        self.assertAlmostEqual(att.disagree_deg, 5.0, delta=0.01)                    # > 3 deg: reported
        self.assertEqual(att.other, "bno055")
        stale = attitude_for(SensorFrame(t=5.0, aux={"cam_gravity": (1.0, *g)}), Core(), None, cfg)
        self.assertEqual(stale.src, "bno055")                                       # RealSense gravity too old
        fr = render(synth.Scene(), pitch_up=math.radians(6))
        c = depth_to_cloud(fr, MOUNT, 0.0, (0.3, 4.0))
        pl = attitude_for(SensorFrame(t=0.0), None, c, cfg)
        self.assertEqual(pl.src, "plane")
        self.assertAlmostEqual(math.degrees(pl.pitch), 6.0, delta=0.1)
        self.assertEqual(attitude_for(SensorFrame(t=0.0), None, None, cfg).src, "static")

    def test_plane_fit_rejects_a_wall(self):
        pts = np.stack([np.full(2000, 1.5), np.random.default_rng(0).uniform(-1, 1, 2000),
                        np.random.default_rng(1).uniform(0, 1, 2000)], 1).astype(np.float32)
        self.assertIsNone(fit_floor_plane(Cloud(pts, np.ones(2000, np.float32))))


if __name__ == "__main__":
    unittest.main()
