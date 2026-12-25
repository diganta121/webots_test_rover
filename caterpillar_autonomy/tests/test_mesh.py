"""v8 MAP: 3-D mesh generation (autonomy/terrain/mesh.py), the exporter tool and the dashboard mesh service.
python -m unittest tests.test_mesh -v"""
import math
import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.terrain.elevation import ElevationMap  # noqa: E402
from autonomy.terrain.mesh import (Mesh, grid_mesh, heightfield_mesh, obj_text, ply_bytes, ramp, read_ply, voxel_mesh,  # noqa: E402
                                   write_obj, write_ply)


def _slope_map(slope=0.2, n=40, res=0.05, hole=None):
    m = ElevationMap(None, res=res, origin=(0.0, 0.0), size=(n * res, n * res))
    xs = (np.arange(n) + 0.5) * res
    m.h[:] = (slope * xs)[None, :]
    m.seen[:] = True
    m.var[:] = 1e-4
    if hole:
        m.seen[hole[0]:hole[1], hole[0]:hole[1]] = False
    return m


def _outward(mesh):
    """Share of triangles whose geometric normal agrees with the stored vertex normals (winding sanity)."""
    a, b, c = (mesh.v[mesh.f[:, k]].astype(np.float64) for k in range(3))
    g = np.cross(b - a, c - a)
    n = mesh.n[mesh.f[:, 0]].astype(np.float64)
    return float(((g * n).sum(1) > 0).mean())


class HeightfieldTests(unittest.TestCase):
    def test_plane_slope_area_and_normals(self):
        m = _slope_map(0.2)
        mesh = heightfield_mesh(m)
        n = 40
        # cells -> vertices at the centres of the outer ring excluded: (n-1)^2 quads of 2 triangles
        self.assertEqual(len(mesh.f), 2 * (n - 1) ** 2)
        side = (n - 1) * 0.05
        self.assertAlmostEqual(mesh.area(), side * side * math.sqrt(1 + 0.2 ** 2), delta=0.002)
        want = np.array([-0.2, 0.0, 1.0]) / math.sqrt(1.04)
        self.assertTrue(np.allclose(mesh.n[len(mesh.n) // 2], want, atol=1e-3))
        self.assertGreater(_outward(mesh), 0.999)

    def test_unseen_cells_are_holes_not_invented(self):
        full = heightfield_mesh(_slope_map())
        holey = heightfield_mesh(_slope_map(hole=(15, 25)))
        self.assertLess(len(holey.f), len(full.f))
        # nothing is placed inside the hole (vertices of the 10 x 10 unseen cells are absent)
        hx = (np.arange(15, 25) + 0.5) * 0.05
        inside = (holey.v[:, 0] > hx[0]) & (holey.v[:, 0] < hx[-1]) & (holey.v[:, 1] > hx[0]) & (holey.v[:, 1] < hx[-1])
        self.assertFalse(inside.any())

    def test_empty_map_gives_an_empty_mesh_and_big_maps_are_thinned(self):
        e = heightfield_mesh(ElevationMap(None, res=0.05, origin=(0, 0), size=(1, 1)))
        self.assertTrue(e.empty)
        big = heightfield_mesh(_slope_map(n=200), max_cells=5000)
        self.assertGreater(big.info["step"], 1)
        self.assertLessEqual(len(big.v), 5000)

    def test_colours_modes(self):
        m = _slope_map(0.5)
        for mode in ("height", "slope", "sigma", "flat"):
            c = heightfield_mesh(m, color=mode).c
            self.assertEqual(c.dtype, np.uint8)
            self.assertEqual(c.shape[1], 3)
        c = ramp(np.array([0.0, 1.0]))
        self.assertFalse((c[0] == c[1]).all())


class VoxelTests(unittest.TestCase):
    def test_single_voxel_is_a_closed_cube(self):
        mesh = voxel_mesh(np.array([[0.025, 0.025, 0.025]]), 0.05)
        self.assertEqual(len(mesh.f), 12)
        self.assertAlmostEqual(mesh.area(), 6 * 0.05 ** 2, places=6)
        self.assertGreater(_outward(mesh), 0.999)

    def test_shared_faces_are_removed(self):
        mesh = voxel_mesh(np.array([[0.025, 0.025, 0.025], [0.075, 0.025, 0.025]]), 0.05)
        self.assertEqual(len(mesh.f), 20)
        self.assertAlmostEqual(mesh.area(), 10 * 0.05 ** 2, places=6)

    def test_a_solid_block_only_has_its_surface(self):
        g = np.stack(np.meshgrid(*[np.arange(4)] * 3), -1).reshape(-1, 3) * 0.05 + 0.025
        mesh = voxel_mesh(g, 0.05)
        self.assertEqual(len(mesh.f), 6 * 16 * 2)               # 6 sides of 4 x 4 quads
        self.assertAlmostEqual(mesh.area(), 6 * (0.2 ** 2), places=5)

    def test_truncation_flag(self):
        g = np.stack(np.meshgrid(*[np.arange(0, 12, 2)] * 3), -1).reshape(-1, 3) * 0.05 + 0.025
        mesh = voxel_mesh(g, 0.05, max_faces=100)
        self.assertTrue(mesh.info["truncated"])
        self.assertLessEqual(len(mesh.f), 130)       # about max_faces (each of the 6 directions rounds up)


class WriterTests(unittest.TestCase):
    def test_ply_round_trip(self):
        mesh = heightfield_mesh(_slope_map(n=12))
        data = ply_bytes(mesh)
        self.assertTrue(data.startswith(b"ply\nformat binary_little_endian 1.0"))
        back = read_ply(data)
        self.assertTrue(np.array_equal(back.f, mesh.f))
        self.assertTrue(np.allclose(back.v, mesh.v) and np.allclose(back.n, mesh.n))
        self.assertTrue(np.array_equal(back.c, mesh.c))
        with self.assertRaises(ValueError):
            read_ply(data[:-5])                                  # truncated file

    def test_obj_lines(self):
        mesh = voxel_mesh(np.array([[0.025, 0.025, 0.025]]), 0.05)
        txt = obj_text(mesh)
        lines = txt.strip().split("\n")
        self.assertEqual(sum(1 for ln in lines if ln.startswith("v ")), len(mesh.v))
        self.assertEqual(sum(1 for ln in lines if ln.startswith("vn ")), len(mesh.v))
        self.assertEqual(sum(1 for ln in lines if ln.startswith("f ")), 12)
        self.assertEqual(len(lines[1].split()), 7)               # v x y z r g b
        self.assertTrue(all(int(t.split("//")[0]) <= len(mesh.v) for ln in lines if ln.startswith("f ") for t in ln.split()[1:]))

    def test_files(self):
        d = tempfile.mkdtemp(prefix="cat_mesh_")
        mesh = heightfield_mesh(_slope_map(n=8))
        self.assertGreater(write_ply(mesh, os.path.join(d, "a.ply")), 100)
        self.assertGreater(write_obj(mesh, os.path.join(d, "a.obj")), 100)


class GridMeshTests(unittest.TestCase):
    def test_occupancy_grid_is_extruded(self):
        from autonomy.lidar_proc import OccupancyGrid
        from autonomy.config import load_config
        from tests.harness import test_overrides
        cfg = load_config(profile="webots", stage=5, overrides=test_overrides())
        g = OccupancyGrid(cfg)
        g.L[40:44, 50:60] = 3.0                                  # a 4 x 10 cell wall
        mesh = grid_mesh(g, height_m=0.5, include=("learned",))
        self.assertFalse(mesh.empty)
        self.assertLessEqual(float(mesh.v[:, 2].max()), 0.5 + 1e-4)
        self.assertEqual(mesh.info["cells"], 40)
        top = 40 * g.res ** 2
        self.assertGreater(mesh.area(), top)                    # top + the four sides
        self.assertTrue(grid_mesh(OccupancyGrid(cfg)).empty)


class ToolAndServiceTests(tests.IsolatedTest):
    def test_export_tool_from_a_saved_elevation_map_and_synthetic(self):
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
        import export_mesh
        d = tempfile.mkdtemp(prefix="cat_exp_")
        m = _slope_map(n=20)
        em = os.path.join(d, "elev.npz")
        m.save(em)
        out = os.path.join(d, "m")
        info = export_mesh.export(dict(source="elevation", file=em), out, formats=("ply", "obj"))
        self.assertTrue(os.path.getsize(out + ".ply") > 100 and os.path.getsize(out + ".obj") > 100)
        self.assertEqual(info["triangles"], 2 * 19 * 19)
        with self.assertRaises(SystemExit):                      # a missing file is a clear error, not a traceback
            export_mesh.export(dict(source="elevation", file=os.path.join(d, "nope.npz")), out)

    def test_service_builds_off_thread_and_caches_by_revision(self):
        from autonomy.terrain.mesh_service import MeshService
        m = _slope_map(n=20)

        class Core:
            terrain = type("T", (), {"emap": m})()
            stvl = None
            grid = None

        svc = MeshService(lambda: Core(), lock=None)
        self.addCleanup(svc.close)
        r = svc.get("elevation", wait_s=10.0)
        self.assertEqual(r["state"], "ready")
        mesh = read_ply(r["data"])
        self.assertEqual(len(mesh.f), 2 * 19 * 19)
        r2 = svc.get("elevation", wait_s=1.0)
        self.assertIs(r2["data"], r["data"])                     # unchanged revision: the same bytes, no rebuild
        m.h[:] += 0.1
        m._dirty()
        r3 = svc.get("elevation", wait_s=10.0)
        self.assertIsNot(r3["data"], r["data"])
        self.assertEqual(svc.get("voxels", wait_s=1.0)["state"], "unavailable")      # stvl off

    def test_every_layer_of_the_page_loads_with_the_3d_map_and_the_voxel_layer_off(self):
        """2026-12-25: on /mesh only the difficulty map came; the obstacle blocks and the voxel layer have no source in the usual settings."""
        import types
        from autonomy.terrain import classes as K
        from autonomy.terrain.cloud import Cloud
        from autonomy.terrain.mesh_service import MeshService
        m = _slope_map(0.0, n=40)
        m.h[20:23, 20:23] = 0.2                                        # a stone at (1.0..1.15, 1.0..1.15)
        cls = np.full(m.h.shape, K.SMOOTH, np.uint8)
        cls[20:23, 20:23] = K.OBSTACLE
        cloud = Cloud(np.array([[1.0, 0.0, 0.11], [1.0, 0.0, 0.01]], np.float32), np.ones(2, np.float32), t=3.0)
        core = types.SimpleNamespace(terrain=types.SimpleNamespace(emap=m, classes=cls, cls_rev=1, last_cloud=cloud), stvl=None, map3d=None, grid=None, route=None, cfg={},
                                     ekf=types.SimpleNamespace(initialised=True, x=np.array([0.5, 0.5, math.pi / 2])),
                                     hist=types.SimpleNamespace(delta=lambda t: (0.1, 0.0, 0.0)))          # 0.1 m driven since the picture
        svc = MeshService(lambda: core)
        self.addCleanup(svc.close)
        got = {k: svc.get(k, wait_s=10.0) for k in ("terrain", "elevation", "map3d", "voxels")}
        self.assertEqual({k: r["state"] for k, r in got.items()}, dict.fromkeys(got, "ready"), {k: r["info"] for k, r in got.items()})
        v = read_ply(got["map3d"]["data"]).v
        np.testing.assert_allclose([v.min(0), v.max(0)], [[1.0, 1.0, 0.0], [1.15, 1.15, 0.25]], atol=1e-5)
        v = read_ply(got["voxels"]["data"]).v
        np.testing.assert_allclose([v.min(0), v.max(0)], [[0.5, 1.4, 0.0], [0.55, 1.45, 0.15]], atol=0.0501)
        for k in ("map3d", "voxels"):
            self.assertIn("is off", got[k]["info"]["note"])
            self.assertIn(b"comment note", got[k]["data"][:600])
        r = svc.get("map")
        self.assertEqual(r["state"], "unavailable")
        self.assertIn("no range sensor", r["info"]["why"], "the page says why")


if __name__ == "__main__":
    unittest.main()
