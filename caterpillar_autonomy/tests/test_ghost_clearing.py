"""Temporary obstacles clear from the map (MAPPING.md section 6, v10 T3).

A box is mapped while the rover stands still; then it is removed. Clearing must come from the sensors' free space, not from a restart:
  * the occupancy grid (LiDAR log-odds): a beam that ends beyond grid_max_ray_m still sees free space up to that range (it used to be dropped);
  * the STVL voxel layer: a depth point beyond stvl.max_range_m clears its ray up to that range (it used to be ignored);
  * a static obstacle that is only OUT OF VIEW stays (clearing only along the rays that pass through a cell).
python -m unittest tests.test_ghost_clearing -v
"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.config import load_config  # noqa: E402
from autonomy.lidar_proc import OccupancyGrid  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402
from autonomy.stvl import Stvl  # noqa: E402
from autonomy.terrain.cloud import Cloud  # noqa: E402

START = dict(x=1.0, y=1.5, yaw=0.0)            # interior start (the arena boundary is at y = 0)
BOX = dict(x=2.2, y=1.5, w=0.3, h=0.3, height=0.3)
CLEAR_S = 5.0                                    # the stated time: a removed obstacle is gone from every layer within this much time


def _grid(max_ray=6.0):
    cfg = load_config(profile="webots", stage=5, overrides={"sim": {"obstacles": [], "craters": []}, "slam": {"use_prior_map": False},
                                                            "lidar": {"grid_max_ray_m": max_ray, "map_mode": "binary"}})
    return OccupancyGrid(cfg)


def _cell_mask(g, x, y, r):
    yy, xx = np.mgrid[0:g.ny, 0:g.nx]
    cx, cy = g.ox + (xx + 0.5) * g.res, g.oy + (yy + 0.5) * g.res
    return np.hypot(cx - x, cy - y) < r


class GridLongBeamTests(unittest.TestCase):
    def test_beams_beyond_the_grid_range_clear_the_space_they_crossed(self):
        g = _grid(6.0)
        pose = Pose2D(START["x"], START["y"], 0.0)
        hit = np.array([[BOX["x"] - START["x"], 0.0]])                          # the box, 1.2 m ahead, in the robot frame
        for _ in range(10):
            g.integrate(pose, hit)
        m = _cell_mask(g, BOX["x"], BOX["y"], 0.15)
        self.assertGreater(float(g.L[m].max()), g.thresh, "the box should be mapped first")
        far = np.array([[6.9, 0.0]])                                            # the box is gone: the beam ends beyond 6 m, no hit
        for _ in range(20):
            g.integrate(pose, far)
        self.assertLess(float(g.L[m].max()), g.thresh, "a beam that passes the box range-limited must clear it (was dropped before)")

    def test_a_beam_that_does_not_cross_the_cell_does_not_clear_it(self):
        g = _grid(6.0)
        pose = Pose2D(START["x"], START["y"], 0.0)
        for _ in range(10):
            g.integrate(pose, np.array([[BOX["x"] - START["x"], 0.0]]))
        m = _cell_mask(g, BOX["x"], BOX["y"], 0.15)
        before = float(g.L[m].max())
        for _ in range(20):
            g.integrate(pose, np.array([[-3.0, 0.0], [-6.5, 0.0]]))             # looking the other way: the box is out of view
        self.assertAlmostEqual(float(g.L[m].max()), before, places=4, msg="an obstacle out of view must not be cleared")


def _stvl(**kw):
    return Stvl({"stvl": dict(enabled=True, decay_s=0.0, min_pts=1, **kw)})


def _wall_cloud(x, y_half=0.5, z=(0.1, 0.5), cam_z=0.2, n=40):
    ys = np.linspace(-y_half, y_half, n)
    zs = np.linspace(z[0], z[1], 8)
    Y, Z = np.meshgrid(ys, zs)
    pts = np.stack([np.full(Y.size, x), Y.ravel(), Z.ravel()], 1).astype(np.float32)
    rng = np.hypot(pts[:, 0], pts[:, 1]).astype(np.float32)
    return Cloud(pts=pts, rng=rng, aligned=True, origin=np.array([0.0, 0.0, cam_z], np.float32))


class StvlFarPointTests(unittest.TestCase):
    def test_points_beyond_max_range_clear_their_ray_up_to_max_range(self):
        s = _stvl(max_range_m=4.0)
        pose = (0.0, 0.0, 0.0)
        s.update_depth(_wall_cloud(2.0), pose, 1.0)                             # a wall at 2 m is marked
        self.assertTrue(((c := s.voxel_centres())[:, 0] > 1.9).any())
        s.update_depth(_wall_cloud(5.0), pose, 2.0)                             # the wall is gone; what is seen is beyond 4 m
        c = s.voxel_centres()
        near_old = (c[:, 0] > 1.9) & (c[:, 0] < 2.2) & (np.abs(c[:, 1]) < 0.25) & (c[:, 2] > 0.14) & (c[:, 2] < 0.37)
        self.assertFalse(near_old.any(), "the old voxels on the ray must be cleared up to max_range")
        self.assertFalse((c[:, 0] > 4.2).any(), "points beyond max_range are not MARKED")


class NoReturnEndpointTests(unittest.TestCase):
    """terrain.cloud.no_return_endpoints: pixels with no depth (or at / beyond the range) give free-space endpoints at the range."""

    class _Frame:
        def __init__(self, depth):
            self.depth, self.fx, self.fy, self.cx, self.cy = depth, 100.0, 100.0, 8.0, 6.0

    def test_invalid_and_far_pixels_end_at_the_range_and_near_valid_ones_do_not(self):
        from autonomy.terrain.cloud import no_return_endpoints
        d = np.full((12, 16), 0.0, np.float32)            # all invalid
        d[:, :4] = 2.0                                     # a valid wall on the left: NOT a free endpoint
        d[:, 4:8] = 0.1                                    # closer than the depth minimum: unknown, not free
        d[0, 8:] = 5.0                                     # beyond the range (4 m): free up to the range
        ends = no_return_endpoints(self._Frame(d), {"x_m": 0.0, "y_m": 0.0, "z_m": 0.2, "pitch_deg": 0.0}, 0.0, 0.0, 4.0, stride=1)
        free_expected = (d == 0.0) | (d >= 4.0)
        self.assertEqual(len(ends), int(free_expected.sum()))
        # the range is the depth ALONG THE AXIS: the straight-line distance from the camera is at least that
        dist = np.linalg.norm(ends - np.array([0.0, 0.0, 0.2]), axis=1)
        self.assertTrue((dist >= 4.0 - 1e-4).all())

    def test_stride_and_empty_frames(self):
        from autonomy.terrain.cloud import no_return_endpoints
        d = np.zeros((12, 16), np.float32)
        ends = no_return_endpoints(self._Frame(d), {"x_m": 0.0, "y_m": 0.0, "z_m": 0.2, "pitch_deg": 0.0}, 0.0, 0.0, 4.0, stride=4)
        self.assertEqual(len(ends), 3 * 4)                 # every 4th pixel of 12 x 16
        full = no_return_endpoints(self._Frame(np.full((12, 16), 2.0, np.float32)), {"x_m": 0.0, "y_m": 0.0, "z_m": 0.2}, 0.0, 0.0, 4.0)
        self.assertEqual(len(full), 0, "a frame with depth everywhere has no free-space endpoints")

    def test_uint16_depth_is_scaled_like_the_cloud(self):
        from autonomy.terrain.cloud import no_return_endpoints
        d = np.zeros((4, 4), np.uint16)
        d[0, 0] = 2000                                     # 2.0 m valid in mm: not free
        ends = no_return_endpoints(self._Frame(d), {"x_m": 0.0, "y_m": 0.0, "z_m": 0.2}, 0.0, 0.0, 4.0, stride=1)
        self.assertEqual(len(ends), 15)


class SimulatedRemovalTests(tests.IsolatedTest):
    """The whole chain in the kinematic simulator: depth + LiDAR + STVL, the rover stands still (commands are never applied)."""

    def _core(self, stvl_on=True):
        from autonomy.core import AutonomyCore
        from autonomy.sim.kinsim import SimIO
        from tests.harness import test_overrides
        ov = test_overrides(start=START, clutter=False, fast=True)
        ov.setdefault("stvl", {}).update({"enabled": stvl_on, "decay_s": 0.0})   # no time decay: only the ray clearing may remove it
        ov.setdefault("depth", {}).update({"enabled": True})
        cfg = load_config(profile="webots", stage=5, overrides=ov)
        io = SimIO(cfg, seed=1, start=START)
        core = AutonomyCore(cfg)
        self.addCleanup(core.close)
        core.start(0.0)
        return cfg, io, core

    def _run(self, io, core, sec, dt=0.05):
        for _ in range(int(round(sec / dt))):
            io.advance(dt)
            fr = io.read_frame()
            core.step(fr)
        return fr

    def _stop_points_near_box(self, io, core):
        pts = core.stvl.near_points(core.ekf.x[:3]) if core.stvl is not None else np.zeros((0, 2))
        if not len(pts):
            return 0
        x, y, yaw = float(core.ekf.x[0]), float(core.ekf.x[1]), float(core.ekf.x[2])
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x + c * pts[:, 0] - s * pts[:, 1]
        wy = y + s * pts[:, 0] + c * pts[:, 1]
        return int((np.hypot(wx - BOX["x"], wy - BOX["y"]) < 0.25).sum())

    def test_removed_box_is_gone_from_the_grid_planner_stvl_and_stop_points_within_clear_s(self):
        cfg, io, core = self._core(stvl_on=True)
        io.sim.boxes = [dict(BOX)]
        self._run(io, core, 4.0)
        g = core.grid
        m = _cell_mask(g, BOX["x"], BOX["y"], 0.25)
        self.assertGreater(float(g.L[m].max()), g.thresh, "precondition: the box is mapped while it is there")
        io.sim.boxes = []
        self._run(io, core, CLEAR_S)
        self.assertLessEqual(float(g.L[m].max()), g.thresh, "occupancy evidence still holds the ghost")
        self.assertFalse(g.inflated()[m].any(), "the planner's inflated grid still blocks the box")
        self.assertFalse(g.stvl[m].any(), "the STVL height-band layer still holds the box")
        self.assertEqual(self._stop_points_near_box(io, core), 0, "a safety stop point still sits on the box")

    def test_static_obstacle_that_stays_is_still_there_after_the_same_time(self):
        cfg, io, core = self._core(stvl_on=True)
        io.sim.boxes = [dict(BOX)]
        self._run(io, core, 4.0)
        self._run(io, core, CLEAR_S)
        g = core.grid
        m = _cell_mask(g, BOX["x"], BOX["y"], 0.15)
        self.assertGreater(float(g.L[m].max()), g.thresh, "a box that is still there must stay in the map")
        self.assertTrue(g.occupied()[m].any())


if __name__ == "__main__":
    unittest.main()
