"""v8 CAL: self-detection mask (autonomy/selfmask.py). Parts of the rover that stick out of the footprint (sim.self_parts) are seen by the
simulated LiDAR and depth camera; calibrated with the rover standing still they must stop being obstacles, a real rock must never be hidden.
python -m unittest tests.test_selfmask -v"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tests.harness import front_of_cfg, run_mission, test_overrides
from autonomy.config import load_config
from autonomy.lidar_proc import filter_scan
from autonomy.selfmask import SelfMask, sensor_angles
from autonomy.sim.kinsim import SimIO

PART = {"x": 0.32, "y": 0.0, "r": 0.04, "z0": 0.0, "z1": 0.4}          # 0.2 m beyond the 0.24 m simulated body: a sensor-visible arm
MID = (4.5, 2.5, 0.0)                                                    # open space: the nearest wall is 2.5 m away


LOW = {"x_m": 0.0, "y_m": 0.048, "z_m": 0.199, "pitch_deg": 0.0}         # the small rover's camera: it sees the floor closer than the self range


def make(parts, depth=False, obstacles=None, mount=None):
    sim_ov = {"obstacles": obstacles or [], "craters": [], "self_parts": parts}
    ov = dict(test_overrides(front_of_cfg(1, 2.5)), sim=sim_ov)
    if depth:
        ov["depth"] = {"enabled": True, "min_range_m": 0.2, **(mount or {})}
    cfg = load_config(profile="webots", stage=5, overrides=ov)
    io = SimIO(cfg, start=front_of_cfg(1, 2.5))
    io.sim.x, io.sim.y, io.sim.yaw = MID
    return cfg, io


def scans(cfg, io, n=30):
    out = []
    for _ in range(n):
        io.sim.t += 0.1
        out.append(filter_scan(io.sim.lidar_scan(), cfg).xy)
    return out


class LidarMaskTests(IsolatedTest):
    def test_part_is_a_phantom_without_the_mask_and_gone_with_it(self):
        cfg, io = make([PART])
        sc = scans(cfg, io)
        ahead = lambda xy: int(((np.abs(xy[:, 1]) < 0.1) & (xy[:, 0] > 0.2) & (xy[:, 0] < 0.5)).sum())     # noqa: E731
        self.assertGreater(ahead(sc[0]), 0, "the simulated part must be seen by the LiDAR")
        sm = SelfMask(cfg)
        n = sm.calibrate_lidar(sc, cfg["lidar"])
        self.assertGreater(n, 2)
        self.assertLess(n, 20, "only the arm, not the world")
        self.assertEqual(ahead(sm.apply_scan_xy(sc[3], cfg["lidar"])), 0)
        self.assertEqual(ahead(filter_scan(io.sim.lidar_scan(), cfg, sm).xy), 0)

    def test_empty_mask_changes_nothing(self):
        cfg, io = make([])
        sc = scans(cfg, io, 5)
        sm = SelfMask(cfg)
        self.assertEqual(sm.calibrate_lidar(sc, cfg["lidar"]), 0)
        self.assertEqual(len(sm.apply_scan_xy(sc[0], cfg["lidar"])), len(sc[0]))
        sm2 = SelfMask(cfg)                                                 # no calibration at all
        self.assertIs(sm2.apply_scan_xy(sc[0], cfg["lidar"]), sc[0])

    def test_a_rock_further_out_in_the_same_direction_is_never_hidden(self):
        cfg, io = make([PART])
        sm = SelfMask(cfg)
        sm.calibrate_lidar(scans(cfg, io), cfg["lidar"])
        lc = cfg["lidar"]
        xs = sm.lidar_r[np.isfinite(sm.lidar_r)].max()
        for extra in (0.1, 0.3, 0.5):                                       # a return the same direction as the arm, but beyond it
            r = float(xs) + extra
            xy = np.array([[lc["x_m"] + r, 0.0], [lc["x_m"] + float(xs) - 0.01, 0.0]])
            kept = sm.apply_scan_xy(xy, lc)
            self.assertEqual(len(kept), 1, f"rock {extra} m beyond the arm must stay, the arm return must go")
            self.assertAlmostEqual(kept[0, 0], xy[0, 0])

    def test_pivot_pair_removes_the_world_keeps_the_rover(self):
        cfg, io = make([PART], obstacles=[{"x": 4.5 + 0.9, "y": 2.5 + 0.25, "r": 0.12}])    # a rock near the rover: "self" in one pose only
        sm = SelfMask(cfg)
        a = scans(cfg, io)
        io.sim.yaw = 0.7                                                     # the pivot
        b = scans(cfg, io)
        io.sim.yaw = 0.0
        sa, sb = SelfMask(cfg), SelfMask(cfg)
        sa.calibrate_lidar(a, cfg["lidar"])
        sb.calibrate_lidar(b, cfg["lidar"])
        both = SelfMask.combine_lidar(sa.lidar_r, sb.lidar_r, sm.c["lidar_tol_m"])
        self.assertGreater(np.isfinite(sa.lidar_r).sum(), np.isfinite(both).sum() - 1, "pivot can only remove")
        sm.lidar_r = both
        ang, r = sensor_angles(filter_scan(io.sim.lidar_scan(), cfg).xy, cfg["lidar"])
        rock = (np.abs(np.degrees(ang) - 15) < 12) & (r > 0.6) & (r < 1.2)
        kept = sm.apply_scan_xy(filter_scan(io.sim.lidar_scan(), cfg).xy, cfg["lidar"])
        self.assertGreaterEqual(len(kept), int(rock.sum()), "the near rock is still an obstacle after the pivot check")

    def test_mask_file_roundtrip_and_a_corrupt_file_is_ignored(self):
        cfg, io = make([PART])
        cfg["memory"]["dir"] = tests.tempfile.mkdtemp(prefix="cat_mask_")
        sm = SelfMask(cfg)
        sm.calibrate_lidar(scans(cfg, io), cfg["lidar"])
        sm.save()
        ld = SelfMask(cfg)
        self.assertTrue(ld.load())
        self.assertTrue(np.array_equal(ld.lidar_r, sm.lidar_r))
        with open(sm.path(), "wb") as f:
            f.write(b"garbage")
        bad = SelfMask(cfg, log=lambda *a, **k: None)
        self.assertFalse(bad.load())                                         # CLAUDE.md invariant 6: logged, never a start-up failure
        self.assertIsNone(bad.lidar_r)

    def test_live_watch_flags_a_new_part_fixed_to_the_rover(self):
        cfg, io = make([PART])
        sm = SelfMask(cfg)
        lc = cfg["lidar"]
        sus = []
        for i in range(40):
            io.sim.t += 0.1
            xy = filter_scan(io.sim.lidar_scan(), cfg).xy
            sus = sm.watch(xy, lc, travel_m=i * 0.05)                        # 2 m driven; the arm return never moves relative to the rover
        self.assertTrue(sus, "an unmasked return fixed to the rover while driving must be reported")
        self.assertLess(abs(sus[0][0]), 15.0)
        sm2 = SelfMask(cfg)
        for i in range(40):                                                  # a wall passing by changes range with the travel: not reported
            xy = np.array([[0.5 + 0.02 * i, 0.0]])
            self.assertEqual(sm2.watch(xy, lc, travel_m=i * 0.05), [])


class DepthMaskTests(IsolatedTest):
    def test_depth_mask_covers_an_arm_seen_by_the_tilted_camera_on_the_post(self):
        part = {"x": 0.60, "y": 0.16, "r": 0.05, "z0": 0.08, "z1": 0.40}     # 0.4 m ahead of the lens: below that the arm is under the picture
        cfg, io = make([part], depth=True, mount={"z_m": 0.6, "pitch_deg": 12.0})      # the 0.9 m below separates arm and floor only at this tilt
        fr = [io.sim.render_depth() for _ in range(20)]
        f, d0 = fr[0], fr[0].depth
        arm = (d0 > 0) & (d0 < 0.9)                                          # the floor starts at 1.04 m in this view
        self.assertGreater(arm.sum(), 20)
        sm = SelfMask(cfg)
        self.assertGreater(sm.calibrate_depth([x.depth for x in fr], intr=(f.fx, f.fy, f.cx, f.cy), mount=cfg["depth"]), 0)
        out = sm.apply_depth(d0)
        self.assertLessEqual(int(((out > 0) & arm).sum()), 0.1 * int(arm.sum()))
        self.assertLess(int(((d0 > 0) & (out == 0)).sum()), 2.5 * int(arm.sum()))

    def test_depth_mask_covers_the_part_and_never_the_floor(self):
        # the webots camera / depth mount is now x 0.2, y 0.16, z 0.6 m, pitch 12 deg down: the old arm (x 0.45, z 0.08-0.30) is 0.25 m ahead and 0.3-0.5 m BELOW
        # the lens, outside its field of view (the "arm" pixels were only floor noise). Put the part in view, 0.5 m in front of the lens, on its axis.
        part = {"x": 0.70, "y": 0.16, "r": 0.05, "z0": 0.30, "z1": 0.60}
        cfg, io = make([part], depth=True)
        fr = []
        for _ in range(20):
            io.sim.t += 0.1
            fr.append(io.sim.render_depth())
        f = fr[0]
        d0 = f.depth
        cfg["sim"]["self_parts"] = []
        ref = io.sim.render_depth().depth                                    # the same view without the arm
        cfg["sim"]["self_parts"] = [part]
        arm = (d0 > 0) & (ref - d0 > 0.05)                                   # the arm is NEARER than the same view without it (|diff| also caught render noise on the far floor)
        self.assertGreater(arm.sum(), 20, "the simulated arm must be visible in the depth image")
        sm = SelfMask(cfg)
        n = sm.calibrate_depth([x.depth for x in fr], intr=(f.fx, f.fy, f.cx, f.cy), mount=cfg["depth"])
        self.assertGreater(n, 0)
        out = sm.apply_depth(d0)
        self.assertLessEqual(int(((out > 0) & arm).sum()), 0.1 * int(arm.sum()), "the arm pixels are gone")
        floor = (d0 > 0) & ~arm
        lost = int(((d0 > 0) & (out == 0)).sum())
        self.assertLess(lost, 2.5 * int(arm.sum()), "a coarse cell mask around the arm, never the floor / world")
        naive = SelfMask(cfg)                                                # without the floor model the near floor at the bottom rows would be 'self'
        # With the camera 0.6 m high (pitch 12 deg) the nearest visible floor is ~1 m away, beyond selfmask.depth_max_m (0.9 m): the floor model has nothing
        # left to exclude in this view, so the naive mask is no longer 2x larger, only never smaller.
        self.assertGreaterEqual(naive.calibrate_depth([x.depth for x in fr]), n)
        self.assertGreater(int(floor.sum()), 0)

    def test_a_rock_next_to_the_arm_survives(self):
        part = {"x": 0.45, "y": 0.0, "r": 0.05, "z0": 0.08, "z1": 0.30}
        cfg, io = make([part], depth=True)
        f0 = [io.sim.render_depth() for _ in range(20)]
        sm = SelfMask(cfg)
        sm.calibrate_depth([x.depth for x in f0], intr=(f0[0].fx, f0[0].fy, f0[0].cx, f0[0].cy), mount=cfg["depth"])
        io.sim.obstacles.append({"x": MID[0] + 0.8, "y": MID[1] + 0.35, "r": 0.1, "h": 0.2})    # a real rock, 0.35 m to the left, 0.35 m beyond the arm
        d = io.sim.render_depth().depth
        rock = (d > 0.6) & (d < 0.9)
        self.assertGreater(rock.sum(), 10)
        out = sm.apply_depth(d)
        self.assertGreaterEqual(int(((out > 0.6) & (out < 0.9)).sum()), 0.9 * int(rock.sum()))

    def test_one_array_when_there_is_no_mask_and_other_resolutions_scale(self):
        sm = SelfMask({})
        d = np.ones((10, 12), np.float32)
        self.assertIs(sm.apply_depth(d), d)
        sm.depth = np.zeros((15, 20), bool)
        sm.depth[7, 9] = True
        sm.depth_shape = (120, 160)
        big = np.ones((480, 640), np.float32)
        out = sm.apply_depth(big)
        self.assertEqual(int((out == 0).sum()), 32 * 32)                     # one 8x8 cell of the 160x120 image = 32x32 px at 640x480
        self.assertEqual(float(big.min()), 1.0, "the input is never changed")


class MissionTests(IsolatedTest):
    def test_the_mission_faults_on_the_phantom_and_completes_with_the_mask(self):
        def setup_masked(cfg, io, core):
            sm, sim = core.selfmask, io.sim
            x0 = (sim.x, sim.y, sim.yaw)
            sim.x, sim.y, sim.yaw = MID
            sm.calibrate_lidar(scans(cfg, io), cfg["lidar"])
            sim.x, sim.y, sim.yaw = x0
            sim.t = 0.0
        ov = {"sim": {"self_parts": [PART]}}
        masked = run_mission(stage=5, start=front_of_cfg(1, 2.5), overrides=ov, setup=setup_masked, secs=150)
        self.assertEqual(masked["state"], "DONE", masked["reason"])
        self.assertEqual(len(masked["arrivals"]), 3)
        bare = run_mission(stage=5, start=front_of_cfg(1, 2.5), overrides=ov, secs=150)
        self.assertNotEqual(bare["state"], "DONE", "without the mask the arm is a phantom obstacle (this is what the calibration fixes)")


if __name__ == "__main__":
    unittest.main()
