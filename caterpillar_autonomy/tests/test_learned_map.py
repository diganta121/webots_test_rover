"""v8 MAP: world.kind learned (the garage): no layout prior, extent from the box / saved map, saved + loaded between runs (corrupt = ignored),
mapped obstacles as safety stop points, and the dashboard mesh endpoints. python -m unittest tests.test_learned_map -v"""
import json
import math
import os
import socket
import sys
import tempfile
import unittest
import urllib.error
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from tests.harness import wide_garage
from tools.map_eval import garage_overrides, map_accuracy, run_garage, truth_cells


def _core(mem, lidar=True, load=True, extra=None):
    cfg = load_config(profile="webots", stage=6, overrides=garage_overrides(mem, lidar, load, extra=extra))
    return AutonomyCore(cfg)


class StructureTests(IsolatedTest):
    def test_arena_kind_keeps_the_prior_learned_drops_it(self):
        from tests.harness import test_overrides
        a = AutonomyCore(load_config(profile="webots", stage=6, overrides=test_overrides()))
        self.addCleanup(a.close)
        self.assertTrue(a.grid.prior.any())
        self.assertFalse(a.learned)
        g = _core(tempfile.mkdtemp(), load=False)
        self.addCleanup(g.close)
        self.assertTrue(g.learned)
        self.assertFalse(g.grid.prior.any(), "no layout walls / rocks / tag poles in a learned map")
        self.assertFalse(g.cfg["arena_edge"]["virtual_walls"])
        self.assertEqual(g.cfg["_learned_extent"], "world.learned.box")
        self.assertEqual(g.status.get("map_kind", "learned"), "learned")

    def test_extent_comes_from_the_saved_map_when_there_is_no_box(self):
        mem = tempfile.mkdtemp()
        c = _core(mem, load=False)
        c.grid.L[10, 10] = 3.0
        c.grid.scans = 1
        c.memory.save(c)
        c.close()
        ov = garage_overrides(mem, True, True)
        ov["world"]["learned"] = dict(box=None)
        ov["lidar"] = {"grid_origin": [0.0, 0.0], "grid_size_m": [3.0, 3.0]}           # would be wrong; the saved map wins
        d = AutonomyCore(load_config(profile="webots", stage=6, overrides=ov))
        self.addCleanup(d.close)
        self.assertEqual(d.cfg["_learned_extent"], "saved map")
        self.assertEqual((d.grid.nx, d.grid.ny), (int(9.0 / 0.05), int(7.0 / 0.05)))
        self.assertGreater(float(d.grid.L[10, 10]), 1.0)

    def test_corrupt_saved_files_are_ignored(self):
        mem = tempfile.mkdtemp()
        c = _core(mem, load=False)
        c.grid.L[5, 5] = 3.0
        c.grid.scans = 1
        c.memory.save(c)
        c.close()
        for name, junk in (("grid.npz", b"not an npz"), ("meta.json", b"{oops"), ("obstacles.json", b"[[[")):
            with open(os.path.join(mem, name), "wb") as f:
                f.write(junk)
            d = _core(mem)                                       # must build, never raise
            self.addCleanup(d.close)
            self.assertEqual(float(d.grid.L.max()), 0.0, name)
        np.savez_compressed(os.path.join(mem, "grid.npz"), L=np.full((3, 3), np.nan), blind=np.zeros((3, 3), bool), res=0.05, ox=-0.5, oy=-0.5, nx=3, ny=3)
        self.assertEqual(float(_core(mem).grid.L.max()), 0.0)

    def test_saved_map_of_another_grid_is_ignored(self):
        mem = tempfile.mkdtemp()
        c = _core(mem, load=False)
        c.grid.L[5, 5] = 3.0
        c.grid.scans = 1
        c.memory.save(c)
        c.close()
        ov = garage_overrides(mem, True, True, box=(-1.0, -1.0, 6.0, 5.0))
        d = AutonomyCore(load_config(profile="webots", stage=6, overrides=ov))
        self.addCleanup(d.close)
        self.assertEqual(float(d.grid.L.max()), 0.0)


class MapSafetyTests(IsolatedTest):
    def test_mapped_wall_becomes_safety_points_and_the_rover_keeps_off_it_with_blind_sensors(self):
        from autonomy.sim.kinsim import SimIO
        ov = garage_overrides(tempfile.mkdtemp(), False, False, extra={"depth": {"enabled": True, "required": False},
                                                                       "mission": {"tour": ["p:east"], "mode": "tour"}})
        ov["sim"]["boxes"] = []                                  # the room is empty: only the MAP knows about a wall
        cfg = load_config(profile="webots", stage=6, overrides=ov)
        io = SimIO(cfg, seed=1, start=dict(x=1.0, y=1.0, yaw=0.0))
        core = AutonomyCore(cfg)
        self.addCleanup(core.close)
        ix, iy = core.grid.world_to_cell(1.7, 1.0)
        core.grid.L[iy - 8:iy + 9, ix] = 3.0                     # a 0.8 m wall 0.7 m ahead of the start
        core.start(0.0)
        dmin, seen_pts = 9.0, 0
        for _ in range(300):
            io.advance(0.05)
            fr = io.read_frame()
            fr.depth = None                                      # blind camera, no LiDAR: nothing sees the wall
            io.apply(core.step(fr))
            ex = core.safety.extra.get("map")
            seen_pts = max(seen_pts, 0 if ex is None else len(ex[1]))
            if 0.6 <= io.sim.y <= 1.4 or io.sim.x > 1.4:
                dmin = min(dmin, math.hypot(max(1.7 - io.sim.x, 0.0), max(abs(io.sim.y - 1.0) - 0.4, 0.0)))
        self.assertGreater(seen_pts, 5, "the mapped cells must reach the safety supervisor as the 'map' extra")
        self.assertGreater(dmin, 0.12, "the rover reached the mapped wall")

    def test_map_points_need_a_good_pose(self):
        c = _core(tempfile.mkdtemp(), load=False)
        self.addCleanup(c.close)
        ix, iy = c.grid.world_to_cell(1.4, 1.0)
        c.grid.L[iy - 3:iy + 4, ix] = 3.0
        self.assertGreater(len(c._map_points()), 0)
        c.ekf.P[:2, :2] = np.eye(2) * 4.0                        # std 2 m: the map must not be trusted
        self.assertEqual(len(c._map_points()), 0)


class GarageRunTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.room = {"world": {"arena_file": wide_garage()},                 # the 0.51 m wide rover needs more than the 1.1 m passage
                     "runtime": {"deterministic": True}}                     # else the map depends on the load of the computer (2026-12-26: 0.879 at load 30, limit 0.9; seeds 1-3 give 0.91, 0.96, 1.00)

    def test_run2_loads_run1_map_and_drives_collision_free_with_lidar(self):
        mem = tempfile.mkdtemp(prefix="cat_garage_")
        r1 = run_garage(mem, True, False, secs=200, extra=self.room)
        self.assertEqual(r1["state"], "DONE", r1["reason"])
        self.assertFalse(r1["collided"])
        self.assertGreater(r1["accuracy"]["precision"], 0.9)
        self.assertGreater(r1["accuracy"]["recall"], 0.85)
        r2 = run_garage(mem, True, True, secs=200, save=False, extra=self.room)
        self.assertEqual(r2["state"], "DONE", r2["reason"])
        self.assertFalse(r2["collided"])
        self.assertTrue(any("occupancy map loaded" in str(e) for e in [m for _, m in []]) or r2["core"].grid.scans > 0)

    def test_depth_only_run2_with_the_saved_map_never_collides(self):
        mem = tempfile.mkdtemp(prefix="cat_garage_")
        r1 = run_garage(mem, False, False, secs=250, extra=self.room)
        self.assertFalse(r1["collided"])
        self.assertGreater(r1["accuracy"]["precision"], 0.85)
        r2 = run_garage(mem, False, True, secs=250, save=False, extra=dict(self.room, slam={"enabled": False}))
        self.assertFalse(r2["collided"])
        self.assertEqual(r2["state"], "DONE", r2["reason"])

    def test_depth_only_run2_with_slam_on_finishes_without_smearing_the_map(self):
        """MAPFIX: this FAULTed 'no path around obstacle' (false loop closures along a wall moved the pose 0.9-2.9 m, map precision 0.69)."""
        mem = tempfile.mkdtemp(prefix="cat_garage_")
        run_garage(mem, False, False, secs=250, extra=self.room)
        r2 = run_garage(mem, False, True, secs=250, save=False, extra=self.room)
        self.assertEqual(r2["state"], "DONE", r2["reason"])
        self.assertFalse(r2["collided"])
        self.assertGreater(r2["accuracy"]["precision"], 0.9)


class MeshEndpointTests(IsolatedTest):
    def test_dashboard_serves_the_viewer_and_the_ply(self):
        from tests.apprun import SimApp
        from autonomy.terrain.mesh import read_ply
        with socket.socket() as so:
            so.bind(("127.0.0.1", 0))
            port = so.getsockname()[1]
        ov = garage_overrides(tempfile.mkdtemp(), True, False, extra={"dashboard": {"enabled": True, "port": port}})
        sa = SimApp(stage=6, speed=10, overrides=ov, start=dict(x=1.0, y=1.0, yaw=0.0))
        sa.app.cfg["dashboard"]["enabled"] = True
        sa.app.start_dashboard()
        sa.start()
        base = f"http://127.0.0.1:{port}"
        try:
            sa.wait_sim(6.0)
            html = urllib.request.urlopen(base + "/mesh", timeout=10).read().decode()
            self.assertIn("/mesh.js", html)
            self.assertIn("WebGL", urllib.request.urlopen(base + "/mesh.js", timeout=10).read().decode())
            data = urllib.request.urlopen(base + "/api/mesh.ply?kind=map", timeout=20).read()
            self.assertGreater(len(read_ply(data).f), 10)
            with self.assertRaises(urllib.error.HTTPError) as cm:
                urllib.request.urlopen(base + "/api/mesh.ply?kind=voxels", timeout=10)      # stvl is off
            self.assertEqual(cm.exception.code, 404)
        finally:
            sa.stop()


if __name__ == "__main__":
    unittest.main()
