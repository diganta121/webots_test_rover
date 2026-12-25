"""v8 MAP: the spatio-temporal voxel layer (autonomy/stvl.py): voxel set, marking, frustum clearing, decay, height band, core wiring.
python -m unittest tests.test_stvl -v"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.stvl import Stvl, pack, stvl_cfg, unpack  # noqa: E402
from autonomy.terrain.cloud import Cloud  # noqa: E402


def _stvl(**kw):
    cfg = {"stvl": dict(enabled=True, decay_s=10.0, **kw)}
    return Stvl(cfg)


def _wall_cloud(x=2.0, y_half=0.5, z=(0.1, 0.5), cam_z=0.2, n=40):
    """A vertical wall at forward distance x seen from a camera at (0, 0, cam_z): gravity-aligned robot-frame cloud."""
    ys = np.linspace(-y_half, y_half, n)
    zs = np.linspace(z[0], z[1], 8)
    Y, Z = np.meshgrid(ys, zs)
    pts = np.stack([np.full(Y.size, x), Y.ravel(), Z.ravel()], 1).astype(np.float32)
    rng = np.hypot(pts[:, 0], pts[:, 1]).astype(np.float32)
    return Cloud(pts=pts, rng=rng, aligned=True, origin=np.array([0.0, 0.0, cam_z], np.float32))


class VoxelSetTests(unittest.TestCase):
    def test_pack_unpack_round_trip_with_negative_indices(self):
        ix = np.array([-5, 0, 7, -100000, 99999])
        iy = np.array([3, -2, 0, 55, -77])
        iz = np.array([0, 1, -1, 30, 2])
        a, b, c = unpack(pack(ix, iy, iz))
        self.assertTrue((a == ix).all() and (b == iy).all() and (c == iz).all())

    def test_mark_is_idempotent_and_refreshes_the_time(self):
        s = _stvl()
        p = np.array([[1.0, 1.0, 0.2], [1.01, 1.01, 0.21], [2.0, 0.0, 0.3]])
        s.mark(p, 1.0)
        self.assertEqual(len(s), 2)                         # the first two points share a voxel
        s.mark(p, 5.0)
        self.assertEqual(len(s), 2)
        self.assertTrue((s.t == 5.0).all())
        self.assertTrue((np.diff(s.keys) > 0).all())        # stays sorted and unique

    def test_min_pts_needs_several_points_in_one_voxel(self):
        s = _stvl()
        p = np.array([[1.0, 1.0, 0.2], [1.01, 1.01, 0.21], [2.0, 0.0, 0.3]])
        s.mark(p, 1.0, min_pts=2)
        self.assertEqual(len(s), 1)

    def test_expiry_and_cap(self):
        s = _stvl()
        s.mark(np.array([[1.0, 0.0, 0.2]]), 0.0)
        s.mark(np.array([[2.0, 0.0, 0.2]]), 8.0)
        s.expire(11.0)                                       # decay 10 s: the first one is 11 s old
        self.assertEqual(len(s), 1)
        s.c["decay_s"] = 0.0                                 # 0 = never
        s.expire(1e6)
        self.assertEqual(len(s), 1)
        s.c["max_voxels"] = 3
        s.mark(np.array([[3.0 + 0.2 * i, 0.0, 0.2] for i in range(6)]), 9.0)
        s.expire(9.0)
        self.assertEqual(len(s), 3)

    def test_frustum_clearing_removes_free_space_only(self):
        s = _stvl()
        s.mark(np.array([[1.0, 0.0, 0.2], [3.5, 0.0, 0.2], [1.0, 2.0, 0.2]]), 0.0)
        n = s.clear_rays(np.array([0.0, 0.0, 0.2]), np.array([[3.0, 0.0, 0.2]]), t=1.0, max_rays=10, margin_m=0.1)
        self.assertEqual(n, 1)                               # (1,0) is on the ray; (3.5,0) is beyond the hit; (1,2) is off the ray
        left = sorted(map(tuple, np.round(s.voxel_centres()[:, :2], 1)))
        self.assertEqual(left, [(1.0, 2.0), (3.5, 0.0)])

    def test_a_frame_never_clears_what_it_marked_itself(self):
        s = _stvl()
        s.mark(np.array([[1.0, 0.0, 0.2]]), 5.0)
        self.assertEqual(s.clear_rays(np.array([0.0, 0.0, 0.2]), np.array([[3.0, 0.0, 0.2]]), t=5.0), 0)
        self.assertEqual(len(s), 1)


class DepthFrameTests(unittest.TestCase):
    def test_wall_is_marked_then_cleared_when_the_view_goes_through(self):
        s = _stvl(min_pts=1)
        pose = (0.0, 0.0, 0.0)
        s.update_depth(_wall_cloud(2.0), pose, 1.0)
        n1 = len(s)
        self.assertGreater(n1, 20)
        self.assertGreater(len(s.band_points()), 5)
        s.update_depth(_wall_cloud(3.5), pose, 2.0)           # the wall at 2 m is gone: the rays now end at 3.5 m
        c = s.voxel_centres()
        xs, ys, zs = c[:, 0], c[:, 1], c[:, 2]
        inside = (np.abs(ys) < 0.25) & (zs > 0.17) & (zs < 0.33)     # the new frustum covers |y| < 0.29, z 0.14 .. 0.37 at x = 2 m
        self.assertFalse((inside & (xs > 1.9) & (xs < 2.2)).any(), "the old wall voxels in the new view should be cleared")
        self.assertTrue(((~inside) & (xs > 1.9) & (xs < 2.2)).any(), "voxels OUTSIDE the new view must stay (not observed)")
        self.assertTrue(((xs > 3.4) & (xs < 3.6)).any())

    def test_floor_points_are_not_marked(self):
        s = _stvl(min_pts=1)
        c = _wall_cloud(2.0, z=(0.0, 0.02))                   # a flat strip on the floor
        s.update_depth(c, (0.0, 0.0, 0.0), 1.0)
        self.assertEqual(len(s), 0)

    def test_pose_rotation_and_translation_are_applied(self):
        s = _stvl(min_pts=1)
        s.update_depth(_wall_cloud(2.0), (1.0, 1.0, math.pi / 2), 1.0)     # facing +y: the wall is at world y = 3
        c = s.voxel_centres()
        self.assertTrue(np.allclose(c[:, 1].mean(), 3.0, atol=0.1))
        self.assertTrue(abs(c[:, 0].mean() - 1.0) < 0.1)

    def test_planner_layer_waits_for_confirm_frames_but_safety_points_do_not(self):
        s = _stvl(min_pts=1, band_m=[0.06, 0.6], confirm_frames=3)

        class G:
            ox, oy, res, nx, ny = -1.0, -1.0, 0.05, 160, 120
        s.mark(np.array([[2.0, 0.0, 0.3]]), 1.0)
        s.mark(np.array([[2.0, 0.0, 0.3], [3.0, 0.0, 0.3]]), 2.0)
        self.assertEqual(int(s.layer_mask(G).sum()), 0)                       # nothing seen 3 times yet
        self.assertEqual(len(s.near_points((1.0, 0.0, math.pi / 2), radius=3.0)), 2)   # safety sees every voxel
        s.mark(np.array([[2.0, 0.0, 0.3]]), 3.0)
        self.assertEqual(int(s.layer_mask(G).sum()), 1)                       # only the repeated one

    def test_read_outs_height_band_mask_and_robot_frame_points(self):
        s = _stvl(min_pts=1, band_m=[0.06, 0.6], confirm_frames=1)
        s.mark(np.array([[2.0, 0.0, 0.3], [2.0, 0.5, 1.0], [4.0, 0.0, 0.2]]), 1.0)      # the 1.0 m one is above the band
        self.assertEqual(len(s.band_points()), 2)

        class G:                                              # minimal grid
            ox, oy, res, nx, ny = -1.0, -1.0, 0.05, 160, 120
        m = s.layer_mask(G)
        self.assertEqual(int(m.sum()), 2)
        near = s.near_points((1.0, 0.0, math.pi / 2), radius=1.5)     # rover at (1, 0) facing +y: the (2, 0) cell is on its RIGHT (left = -1)
        self.assertEqual(len(near), 1)
        self.assertAlmostEqual(float(near[0, 0]), 0.0, delta=0.06)
        self.assertAlmostEqual(float(near[0, 1]), -1.0, delta=0.06)


class SnapshotTests(unittest.TestCase):
    """snapshot(): what the telemetry `stvl` channel sends (voxel centres + age)."""

    def test_centres_and_ages_and_an_empty_layer(self):
        s = _stvl(min_pts=1)
        self.assertEqual(len(s.snapshot(5.0, 100)["age"]), 0)
        s.mark(np.array([[1.02, 2.02, 0.12]]), 1.0)
        s.mark(np.array([[-0.5, 0.3, 0.52]]), 4.0)
        snap = s.snapshot(6.0, 100)
        self.assertEqual((snap["xyz"].dtype, snap["age"].dtype, snap["total"]), (np.float32, np.float32, 2))
        order = np.argsort(snap["age"])
        self.assertTrue(np.allclose(snap["age"][order], [2.0, 5.0]))                       # marked at 4 and 1, now 6
        res = s.res
        self.assertTrue(np.allclose(snap["xyz"][order[1]], (np.floor(np.array([1.02, 2.02, 0.12]) / res) + 0.5) * res, atol=1e-6))
        self.assertTrue((s.snapshot(0.0, 100)["age"] >= 0).all())                          # a clock behind the mark never gives a negative age

    def test_over_the_cap_every_kth_voxel_is_kept_and_the_total_is_reported(self):
        s = _stvl(min_pts=1)
        pts = np.stack([np.arange(100) * 0.05 + 0.01, np.zeros(100) + 0.01, np.full(100, 0.1)], 1)
        s.mark(pts, 1.0)
        snap = s.snapshot(2.0, 10)
        self.assertEqual((len(snap["age"]), snap["total"]), (10, 100))
        self.assertEqual(snap["xyz"][:, 0].min(), s.snapshot(2.0, 1000)["xyz"][:, 0].min())      # the thinning reaches both ends
        self.assertEqual(snap["xyz"][:, 0].max(), s.snapshot(2.0, 1000)["xyz"][:, 0].max())
        self.assertEqual(len(s.snapshot(2.0, 0)["age"]), 100)                                    # cap 0 = no cap

    def test_mismatched_arrays_mid_update_give_none_not_garbage(self):
        s = _stvl(min_pts=1)
        s.mark(np.array([[1.0, 1.0, 0.1], [2.0, 1.0, 0.1]]), 1.0)
        s.t = s.t[:1]
        self.assertIsNone(s.snapshot(2.0, 10))


class CoreWiringTests(tests.IsolatedTest):
    def test_default_core_has_no_stvl(self):
        from autonomy.config import load_config
        from autonomy.core import AutonomyCore
        from tests.harness import test_overrides
        c = AutonomyCore(load_config(profile="webots", stage=6, overrides=test_overrides()))
        self.addCleanup(c.close)
        self.assertIsNone(c.stvl)

    def test_garage_run_marks_voxels_gives_a_planner_layer_and_stays_collision_free(self):
        from tools.map_eval import garage_overrides
        from tests.harness import run_mission, wide_garage
        import tempfile
        ov = garage_overrides(tempfile.mkdtemp(prefix="cat_stvl_"), True, False,
                              extra={"stvl": {"enabled": True, "decay_s": 0.0}, "mission": {"tour": ["p:west", "p:east"], "mode": "tour"},
                                     "world": {"arena_file": wide_garage()}})       # the 0.51 m wide rover needs more than the 1.1 m passage
        r = run_mission(6, seed=1, secs=150, start=dict(x=1.0, y=1.0, yaw=0.0), overrides=ov)
        c = r["core"]
        self.assertIsNotNone(c.stvl)
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertFalse(r["collided"])
        self.assertGreater(len(c.stvl), 100)
        self.assertTrue(c.grid.stvl.any(), "the voxel layer should reach the planner grid")
        st = c.stvl.status()
        self.assertGreater(st["frames"], 10)


if __name__ == "__main__":
    unittest.main()
