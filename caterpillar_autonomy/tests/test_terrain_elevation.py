"""MAP-03 / MAP-04: elevation map (Kalman per cell, jump replace, ray clearing, z matching, persistence) and the local map.
python -m unittest tests.test_terrain_elevation -v"""
import math
import os
import sys
import tempfile
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.terrain import synth  # noqa: E402
from autonomy.terrain.cloud import align_gravity, depth_to_cloud  # noqa: E402
from autonomy.terrain.elevation import ElevationMap, LocalMap  # noqa: E402

MOUNT = dict(x_m=0.35, y_m=0.0, z_m=0.45, pitch_deg=18.0)
NOISE = (0.002, 0.004)


def frame_cloud(scene, x, y, yaw, pitch_up=0.0, roll=0.0, z=None, w=212, h=120, noise=NOISE, seed=0, t=0.0, stride=1, voxel=0.0,
                rng=(0.3, 4.0)):
    zg = float(scene.height(x, y)) if z is None else z
    C, R = synth.camera_pose((x, y, zg), yaw, MOUNT, pitch_up, roll)
    fr = synth.render_depth(scene, C, R, w, h, noise=noise, seed=seed, t=t)
    c = depth_to_cloud(fr, MOUNT, voxel, rng, stride)
    r, p = synth.imu_attitude(yaw, pitch_up, roll)
    return align_gravity(c, r, p, "test")


def emap(size=(8.0, 6.0), origin=(-1.0, -3.0)):
    return ElevationMap(None, res=0.05, origin=origin, size=size)


def rms_vs_truth(m, scene, cam_xy, max_d=2.5, skip_edges=True):
    iy, ix = np.nonzero(m.seen)
    x, y = m.cell_to_world(ix, iy)
    near = np.hypot(x - cam_xy[0], y - cam_xy[1]) < max_d
    x, y, hh = x[near], y[near], m.h[iy[near], ix[near]]
    q = m.res * 0.45
    sub = np.stack([scene.height(x + a, y + b) for a in (-q, q) for b in (-q, q)], 0)
    truth = scene.height(x, y)
    flat = (sub.max(0) - sub.min(0)) < 0.01                       # cell does not straddle a step
    e = hh - truth
    sel = flat if skip_edges else np.ones(len(e), bool)
    return float(np.sqrt(np.mean(e[sel] ** 2))), int(sel.sum()), float(np.sqrt(np.mean(e ** 2)))


class ElevationAccuracyTests(unittest.TestCase):
    def test_kinsim_flat_floor_with_a_rock(self):
        from autonomy.config import load_config
        from autonomy.sim.kinsim import KinSim
        cfg = load_config(profile="webots", stage=5, overrides={"sim": {"obstacles": [], "craters": []},
                                                                "depth": {"enabled": True, "pitch_deg": 15.0, "min_range_m": 0.3}})
        sim = KinSim(cfg, start=dict(x=2.0, y=2.5, yaw=0.0))
        sim.obstacles = [dict(x=3.6, y=2.3, r=0.15, h=0.18)]
        m = ElevationMap(cfg)
        for k in range(10):
            fr = sim.render_depth(160, 120)
            c = align_gravity(depth_to_cloud(fr, cfg["depth"], 0.0, (0.3, 4.0)), 0.0, 0.0, "static")
            m.integrate(c, (sim.x, sim.y, sim.yaw), 0.0, t=0.1 * k)
        scene = synth.Scene().disc(3.6, 2.3, 0.15, 0.18)
        cam = (sim.x + cfg["depth"]["x_m"], sim.y)
        rms, n, rms_all = rms_vs_truth(m, scene, cam)
        print(f"\nkinsim flat + rock: RMS {rms * 100:.2f} cm over {n} cells within 2.5 m (all cells incl. edges {rms_all * 100:.2f} cm)")
        self.assertGreater(n, 300)
        self.assertLess(rms, 0.03)                                                   # gate
        hr = m.height(np.linspace(3.46, 3.74, 8), np.full(8, 2.3))[0]           # a low camera (0.2 m) sees the front of the rock
        self.assertAlmostEqual(float(np.nanmax(hr)), 0.18, delta=0.03)

    def test_synthetic_ramp_step_box_hole_static(self):
        s = synth.demo_scene()
        m = emap()
        for k in range(8):
            m.integrate(frame_cloud(s, 0.0, 0.0, 0.0, seed=k, t=0.1 * k), (0.0, 0.0, 0.0), 0.02, t=0.1 * k)
        rms, n, rms_all = rms_vs_truth(m, s, (MOUNT["x_m"], 0.0))
        print(f"\nsynthetic demo scene static: RMS {rms * 100:.2f} cm over {n} cells (incl. edge cells {rms_all * 100:.2f} cm)")
        self.assertLess(rms, 0.03)
        self.assertAlmostEqual(m.height(1.35, 0.05)[0], 0.15, delta=0.02)            # box top
        self.assertAlmostEqual(m.height(1.9, -1.0)[0], 0.9 * math.tan(math.radians(10)), delta=0.02)   # on the ramp
        self.assertAlmostEqual(m.height(2.5, 1.0)[0], 0.08, delta=0.02)               # step
        iy, ix = np.nonzero(m.seen)
        x, y = m.cell_to_world(ix, iy)
        inside = np.hypot(x - 2.0, y) < 0.2                                            # the hole: its bottom is in the lip's shadow
        self.assertTrue((m.h[iy[inside], ix[inside]] < -0.05).all())                  # never filled in as flat floor

    def test_driving_onto_a_ramp_keeps_the_heights_world_fixed(self):
        """The 2D pose has no z: the ground height of the robot is matched against the map frame by frame."""
        g = math.tan(math.radians(10))
        s = synth.Scene().ramp(1.0, 2.6, -3, 3, 10.0).box(3.4, 3.8, -0.3, 0.3, 0.15)
        m = emap()
        for k, x in enumerate(np.arange(0.0, 2.21, 0.1)):
            pitch = math.radians(10) if 1.0 < x < 2.6 else 0.0          # (crude: the robot pitches as its origin is on the ramp)
            m.integrate(frame_cloud(s, x, 0.0, 0.0, pitch_up=pitch, seed=k, t=0.2 * k), (x, 0.0, 0.0), 0.02, t=0.2 * k)
        self.assertAlmostEqual(m.z0, 1.2 * g, delta=0.03)
        self.assertAlmostEqual(m.height(3.0, 0.0)[0], 1.6 * g, delta=0.03)             # plateau
        self.assertAlmostEqual(m.height(3.6, 0.0)[0], 1.6 * g + 0.15, delta=0.04)      # box on the plateau
        rms, n, _ = rms_vs_truth(m, s, (2.2 + MOUNT["x_m"], 0.0))
        print(f"\nramp drive: RMS {rms * 100:.2f} cm over {n} cells, z0 {m.z0:.3f} (truth {1.2 * g:.3f})")
        self.assertLess(rms, 0.03)


class ElevationBehaviourTests(unittest.TestCase):
    def test_obstacle_appears_at_once_and_leaves_after_clearing(self):
        floor, box = synth.Scene(), synth.Scene().box(1.6, 1.9, -0.2, 0.2, 0.2)
        m = emap()
        for k in range(4):
            m.integrate(frame_cloud(floor, 0, 0, 0, seed=k, t=k * 0.1), (0, 0, 0), 0.0, t=k * 0.1)
        rev = m.rev
        m.integrate(frame_cloud(box, 0, 0, 0, seed=9, t=0.5), (0, 0, 0), 0.0, t=0.5)
        self.assertGreater(m.rev, rev)
        self.assertAlmostEqual(m.height(1.75, 0.0)[0], 0.2, delta=0.02)                # one frame is enough (jump replace)
        for k in range(6):
            m.integrate(frame_cloud(floor, 0, 0, 0, seed=20 + k, t=0.6 + k * 0.1), (0, 0, 0), 0.0, t=0.6 + k * 0.1)
        hh = m.height(np.array([1.65, 1.75, 1.85]), np.zeros(3))[0]
        self.assertLess(float(np.nanmax(hh)), 0.03, hh)                               # gone: the box left

    def test_single_low_reading_does_not_erase_an_obstacle(self):
        box = synth.Scene().box(1.6, 1.9, -0.2, 0.2, 0.2)
        m = emap()
        m.tc["clear"]["every"] = 0
        for k in range(4):
            m.integrate(frame_cloud(box, 0, 0, 0, seed=k, t=k * 0.1), (0, 0, 0), 0.0, t=k * 0.1)
        m.integrate(frame_cloud(synth.Scene(), 0, 0, 0, seed=7, t=0.5), (0, 0, 0), 0.0, t=0.5)
        self.assertAlmostEqual(m.height(1.75, 0.0)[0], 0.2, delta=0.02)                # one low frame = mixed pixel, kept

    def test_known_age_and_height_api(self):
        m = emap()
        self.assertTrue(np.isnan(m.height(1.0, 0.0)[0]))
        m.integrate(frame_cloud(synth.Scene(), 0, 0, 0, t=5.0), (0, 0, 0), 0.0, t=5.0)
        age = m.known_age(7.5)
        ix, iy = m.world_to_cell(1.5, 0.0)
        self.assertAlmostEqual(float(age[iy, ix]), 2.5, places=6)
        self.assertTrue(np.isinf(age[0, 0]))
        hh, vv = m.height(np.array([1.5, -0.9]), np.array([0.0, 2.9]))
        self.assertAlmostEqual(hh[0], 0.0, delta=0.01)
        self.assertTrue(np.isnan(hh[1]))
        self.assertGreater(vv[0], 0.0)

    def test_local_crop_has_robot_frame_axes(self):
        s = synth.Scene().box(2.0, 2.3, 1.0, 1.4, 0.2)                                  # world: ahead-left of the robot below
        m = emap()
        pose = (1.0, 0.0, math.radians(45))
        m.integrate(frame_cloud(s, *pose), pose, 0.0, t=0.0)
        loc = m.local(pose, 2.0)
        # world (2.15, 1.2) in the robot frame
        dx, dy = 2.15 - pose[0], 1.2 - pose[1]
        c, s_ = math.cos(pose[2]), math.sin(pose[2])
        rx, ry = c * dx + s_ * dy, -s_ * dx + c * dy
        self.assertAlmostEqual(loc.height(rx, ry)[0], 0.2, delta=0.02)
        self.assertEqual(loc.h.shape, (80, 80))

    def test_save_load_round_trip_signature_and_corrupt_file(self):
        m = emap()
        m.integrate(frame_cloud(synth.demo_scene(), 0, 0, 0), (0, 0, 0), 0.0, t=1.0)
        d = tempfile.mkdtemp(prefix="cat_elev_")
        p = os.path.join(d, "elevation.npz")
        sig = dict(W=9.0, H=5.0, flip_h=False, flip_v=False, res=0.05)
        m.save(p, sig)
        m2 = emap()
        self.assertTrue(m2.load(p, sig))
        np.testing.assert_array_equal(m2.seen, m.seen)
        np.testing.assert_allclose(m2.h[m.seen], m.h[m.seen])
        self.assertTrue(np.isinf(m2.known_age(10.0)[m.seen]).all())
        msgs = []
        self.assertFalse(emap().load(p, dict(sig, flip_h=True), log=lambda *a: msgs.append(a)))   # other arena: ignored
        self.assertTrue(msgs)
        self.assertFalse(emap(size=(6.0, 6.0)).load(p, sig))                         # other grid
        bad = os.path.join(d, "bad.npz")
        with open(bad, "wb") as f:
            f.write(b"not a zip at all")
        self.assertFalse(emap().load(bad))
        self.assertFalse(emap().load(os.path.join(d, "missing.npz")))

    def test_integrate_speed_848x480(self):
        import cv2
        from autonomy.types import DepthFrame
        s = synth.demo_scene()
        C, R = synth.camera_pose((0, 0, 0), 0.0, MOUNT)
        fr = synth.render_depth(s, C, R, 212, 120, noise=NOISE)
        big = DepthFrame(0.0, cv2.resize(fr.depth, (848, 480), interpolation=cv2.INTER_NEAREST), fr.fx * 4, fr.fy * 4,
                         fr.cx * 4 + 1.5, fr.cy * 4 + 1.5)
        m = emap()
        ts, tc = [], []
        for k in range(40):
            t0 = time.perf_counter()
            c = align_gravity(depth_to_cloud(big, MOUNT, 0.0, (0.3, 4.0), 2), 0.0, 0.0, "s")
            t1 = time.perf_counter()
            m.integrate(c, (0.0, 0.0, 0.0), 0.02, t=0.03 * k)
            t2 = time.perf_counter()
            tc.append((t1 - t0) * 1e3)
            ts.append((t2 - t1) * 1e3)
        print(f"\n848x480 stride 2 ({len(c.pts)} pts): cloud+align p50 {np.percentile(tc, 50):.2f} p95 {np.percentile(tc, 95):.2f} ms, "
              f"integrate p50 {np.percentile(ts, 50):.2f} p95 {np.percentile(ts, 95):.2f} ms")
        self.assertLess(np.percentile(ts, 50), 250.0)         # sanity only: the CPU is shared; gate measured with tools/terrain_debug_png.py --bench


class StandingStillTests(unittest.TestCase):
    """Webots 2026-12-24: the rover stood in front of a wall while digging; matched against wall cells ten times a second, its height estimate crept
    up 0.34 m and the next turn lifted the whole floor around it."""

    @staticmethod
    def cloud(floor_z, x0=0.7, x1=2.0, n=1500, seed=0):
        from autonomy.terrain.cloud import Cloud
        r = np.random.default_rng(seed)
        P = np.column_stack([r.uniform(x0, x1, n), r.uniform(-0.8, 0.8, n), np.full(n, floor_z) + r.normal(0, 0.003, n)]).astype(np.float32)
        return Cloud(pts=P, rng=np.hypot(P[:, 0], P[:, 1]).astype(np.float32), t=0.0, src="test", aligned=True, att_src="test",
                     origin=np.array([0.0, 0.0, 0.6], np.float32), att=(0.0, 0.0), n_valid=n, valid_frac=1.0)

    def test_a_standing_rover_does_not_change_its_height(self):
        m = emap()
        m.integrate(self.cloud(0.0), (0.0, 0.0, 0.0), 0.02, 0.0)
        for i in range(60):                                   # a wrong match again and again (every point seems 0.3 m too low)
            m.integrate(self.cloud(-0.3, seed=i), (0.0, 0.0, 0.0), 0.02, 0.1 * (i + 1))
        self.assertLess(abs(m.z0), 0.02)

    def test_a_driving_rover_still_follows_the_ground_up_a_slope(self):
        m = emap()
        a = math.tan(math.radians(12.0))
        for i in range(40):                                   # floor rising at 12 deg, the cloud is level-aligned
            x = 0.05 * i
            c = self.cloud(0.0, seed=i)
            c.pts[:, 2] += a * c.pts[:, 0]
            m.integrate(c, (x, 0.0, 0.0), 0.02, 0.1 * i)
        self.assertAlmostEqual(m.z0, a * 0.05 * 39, delta=0.04)

    def test_a_wrong_height_does_not_repaint_the_map(self):
        m = emap()
        for i in range(6):
            m.integrate(self.cloud(0.0, n=6000, seed=i), (0.1 * i, 0.0, 0.0), 0.02, 0.3 * i, dist=0.1 * i)
        m.z0 += 0.13                                             # the height slipped (slope, wheel slip, a pose jump)
        for i in range(6, 12):
            m.integrate(self.cloud(0.0, n=6000, seed=i), (0.1 * i, 0.0, 0.0), 0.02, 0.3 * i, dist=0.1 * i)
        self.assertLess(abs(m.z0), 0.03)
        self.assertLess(float(np.quantile(np.abs(m.h[m.seen]), 0.95)), 0.03)


class RockingTests(unittest.TestCase):
    """Webots 2026-12-24 (run floor2): one picture taken while the rover rocked over a stone wrote rows of cells 10 cm too low 3-4 m away; nine out of ten
    "obstacle" cells of the map were false and both planners found no way."""

    def test_a_lone_wrong_cell_is_levelled_and_a_stone_is_not(self):
        m = emap()
        m.integrate(StandingStillTests.cloud(0.0, n=9000), (0.0, 0.0, 0.0), 0.02, 0.0)
        iy, ix = m.world_to_cell(1.2, 0.0)[::-1] if hasattr(m, "world_to_cell") else (int((0.0 - m.oy) / m.res), int((1.2 - m.ox) / m.res))
        m.h[iy, ix] = -0.12                                      # lone
        m.h[iy + 8:iy + 10, ix:ix + 2] = 0.12                    # a stone of 10 x 10 cm
        m._dirty()
        c = m.despeckled()
        self.assertLess(abs(float(c.h[iy, ix])), 0.02)
        self.assertGreater(float(c.h[iy + 8:iy + 10, ix:ix + 2].min()), 0.1)
        self.assertAlmostEqual(float(m.h[iy, ix]), -0.12, places=5)      # the map itself is not changed

    def test_a_tilted_picture_while_rocking_leaves_the_far_floor_alone(self):
        m = emap()
        for i in range(5):
            m.integrate(StandingStillTests.cloud(0.0, x0=0.5, x1=3.8, n=9000, seed=i), (0.0, 0.0, 0.0), 0.02, 0.1 * i, dist=0.0)
        before = m.h.copy()
        for i in range(3):                                       # tilt 2 deg wrong while the attitude moves 25 deg/s
            c = StandingStillTests.cloud(0.0, x0=0.5, x1=3.8, n=9000, seed=20 + i)
            c.pts[:, 2] -= math.tan(math.radians(2.0)) * c.pts[:, 0]
            m.integrate(c._replace(att=(0.0, 0.044 * (i + 1))) if hasattr(c, "_replace") else __import__("dataclasses").replace(c, att=(0.0, 0.044 * (i + 1))),
                        (0.0, 0.0, 0.0), 0.02, 0.5 + 0.1 * i, dist=0.0)
        self.assertLess(float(np.abs(m.h - before)[m.seen & np.isfinite(before)].max()), 0.05)


class SeamTests(unittest.TestCase):
    """Webots medium, 2026-12-25: the far half of the map stood 8 cm higher than the near half; the seam between them became a wall."""

    def classes(self, m):
        from autonomy.terrain import classes as C
        from autonomy.terrain.traversability import Traversability
        t = Traversability({"terrain": m.tc})
        c = m.despeckled()
        t.update(c)
        return C.classify(c, t, m.tc), C

    def test_a_seam_between_two_visits_is_hard_ground_not_a_wall(self):
        m = emap()
        for i in range(3):
            m.integrate(StandingStillTests.cloud(0.0, x0=0.5, x1=1.5, n=9000, seed=i), (0.0, 0.0, 0.0), 0.0, 0.3 * i, z0=0.0)
        for i in range(3):
            m.integrate(StandingStillTests.cloud(0.0, x0=0.5, x1=1.5, n=9000, seed=9 + i), (1.0, 0.0, 0.0), 0.0, 5.0 + 0.3 * i, z0=0.08)
        cls, C = self.classes(m)
        self.assertFalse(np.isin(cls, C.IMPASSABLE).any())

    def test_a_step_smeared_over_two_cells_keeps_the_route_off(self):
        """Webots medium, 2026-12-26: 8 cm lay in the map as 4.6 + 3.2 cm (the edge falls inside a cell): medium ground, the route led over it."""
        n = {}
        for lim in (0.0, 0.055):
            m = emap()
            m.tc = {**m.tc, "classes": {**(m.tc.get("classes") or {}), "ledge_m": lim}}
            m.seen[:], m.var[:] = True, 1e-4
            k = m.nx // 2
            m.h[:, k:], m.h[:, k] = 0.078, 0.046
            m.edge_n[:, k - 1:k + 2] = 3                                         # single pictures have shown it
            cls, C = self.classes(m)
            n[lim] = int((cls[:, k - 1:k + 2] == C.STEEP).any(axis=1).sum())
            self.assertFalse(np.isin(cls[:, :k - 2], C.IMPASSABLE).any())
        self.assertEqual(n[0.0], 0)
        self.assertGreater(n[0.055], 0.9 * m.ny)
        m.edge_n[:] = 0                                                          # no picture has shown it: a seam
        self.assertFalse((self.classes(m)[0] == C.STEEP).any())

    def test_a_step_seen_in_one_picture_is_a_wall(self):
        m = emap()
        for i in range(3):
            c = StandingStillTests.cloud(0.0, x0=0.5, x1=2.5, n=16000, seed=i)
            c.pts[c.pts[:, 0] > 1.5, 2] += 0.12
            m.integrate(c, (0.0, 0.0, 0.0), 0.0, 0.3 * i, z0=0.0)
        cls, C = self.classes(m)
        self.assertGreater(int((cls == C.OBSTACLE).sum()), 20)


class LocalMapTests(unittest.TestCase):
    def test_obstacle_seen_at_1_5_m_is_still_there_at_0_2_m(self):
        """MAP-04: the box leaves the view (blind zone / below the FOV) while the rover closes in; the local map keeps it."""
        face = 1.5 + MOUNT["x_m"]                                    # box face 1.5 m ahead of the CAMERA at the start
        s = synth.Scene().box(face, face + 0.3, -0.2, 0.2, 0.15)
        lm = LocalMap(None)
        rs = np.random.default_rng(3)
        odo_err = np.zeros(3)
        x, k = 0.0, 0
        seen_at = []
        while face - (x + MOUNT["x_m"]) > 0.2 - 1e-9:
            c = frame_cloud(s, x, 0.0, 0.0, seed=k, t=0.25 * k)
            strip = (c.pts[:, 0] + x > face - 0.01) & (c.pts[:, 0] + x < face + 0.05)  # the near 5 cm of the box
            box_pts = int((strip & (c.pts[:, 2] > 0.05)).sum())
            seen_at.append((round(face - x - MOUNT["x_m"], 2), box_pts))
            odo = (x + odo_err[0], odo_err[1], odo_err[2])           # odometry with a slow drift (the world pose is not used)
            lm.add(c, odo, t=0.25 * k)
            x += 0.1
            odo_err += rs.normal(0, [0.003, 0.002, 0.002])
            k += 1
        self.assertGreater(seen_at[0][1], 20, seen_at)                # seen at 1.5 m
        self.assertEqual(seen_at[-1][1], 0, seen_at)                  # not in view any more at 0.2 m (below the FOV / blind zone)
        odo = (x - 0.1 + odo_err[0], odo_err[1], odo_err[2])
        t_now = 0.25 * k
        crop = lm.crop(odo)
        fx = face - (x - 0.1)                                         # box face in the robot frame now
        hh = crop.height(np.array([fx + 0.025, fx + 0.025]), np.array([-0.1, 0.1]))[0]
        self.assertTrue(np.all(np.abs(hh - 0.15) < 0.03), (fx, hh))
        age = crop.known_age(t_now)
        ix, iy = crop.world_to_cell(fx + 0.025, 0.0)
        self.assertGreater(float(age[iy, ix]), 0.4)                   # known but stale: the planner / safety can tell
        x_, y_, h_, v_, a_ = lm.points(t_now, odo)
        self.assertTrue(((h_ > 0.1) & (np.abs(x_ - fx - 0.025) < 0.03)).any())

    def test_recenter_and_expiry(self):
        lm = LocalMap({"terrain": {"local": {"half_m": 2.0, "keep_s": 1.0}}})
        s = synth.Scene().box(1.4, 1.6, -0.1, 0.1, 0.2)
        lm.add(frame_cloud(s, 0, 0, 0), (0.0, 0.0, 0.0), t=0.0)
        lm.move(1.0, 0.0, 0.0)                                        # integrate odometry inside the map
        self.assertAlmostEqual(lm.crop().height(0.5, 0.0)[0], 0.2, delta=0.02)
        lm.add(frame_cloud(synth.Scene(), 1.3, 0.0, 0.0), (1.3, 0.0, 0.0), t=0.5)   # moved 1.3 m -> the window scrolls
        self.assertGreater(lm.shifts, 0)
        self.assertAlmostEqual(lm.map.ox, -2.0 + 1.3, delta=0.051)
        self.assertAlmostEqual(lm.crop((1.0, 0.0, 0.0)).height(0.5, 0.0)[0], 0.2, delta=0.02)   # the box (now behind the view) kept
        lm.add(frame_cloud(synth.Scene(), 4.0, 0.0, 0.0), (4.0, 0.0, 0.0), t=1.0)  # scrolls past the box: it leaves the window
        self.assertTrue(np.isnan(lm.crop((1.0, 0.0, 0.0)).height(0.5, 0.0)[0]))
        lm2 = LocalMap({"terrain": {"local": {"half_m": 2.0, "keep_s": 1.0}}})
        lm2.add(frame_cloud(s, 0, 0, 0), (0.0, 0.0, 0.0), t=0.0)
        lm2.add(frame_cloud(synth.Scene(), 0.0, 0.0, math.pi), (0.0, 0.0, math.pi), t=2.0)   # looks away; 2 s > keep_s
        self.assertTrue(np.isnan(lm2.crop((0.0, 0.0, 0.0)).height(1.5, 0.0)[0]))     # forgotten


if __name__ == "__main__":
    unittest.main()
