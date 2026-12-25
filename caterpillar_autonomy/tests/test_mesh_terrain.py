"""The floor-map mesh of the /mesh page: the rover box, the clamped display heights, the own colour of too-steep ground, the route ribbon."""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.terrain import classes as K  # noqa: E402
from autonomy.terrain import mesh as M  # noqa: E402
from tests.test_terrain_elevation import emap  # noqa: E402


def floor():
    m = emap(size=(4.0, 3.0), origin=(0.0, 0.0))
    m.seen[:] = True
    m.h[:] = 0.0
    m.h[10:14, 10:14] = 2.0                                        # a tall spike (a wall)
    cls = np.full(m.h.shape, K.SMOOTH, np.uint8)
    cls[30:36, 30:36] = K.STEEP
    return m, cls


class TerrainMeshTests(unittest.TestCase):
    def test_heights_are_clamped_for_display(self):
        m, cls = floor()
        z = M.terrain_mesh(m, cls, z_scale=1.0).v[:, 2]
        self.assertLessEqual(float(z.max()), M.DISPLAY_H_MAX_M + 1e-4)

    def test_too_steep_has_its_own_colour(self):
        m, cls = floor()
        c = M.terrain_mesh(m, cls).c
        self.assertTrue((c == np.array(M.STEEP_RGB, np.uint8)).all(axis=1).any())
        self.assertFalse((np.array(M.STEEP_RGB) == K.COLORS[K.OBSTACLE]).all())

    def test_rover_box_is_added_only_when_given(self):
        m, cls = floor()
        a = M.terrain_mesh(m, cls)
        b = M.terrain_mesh(m, cls, rover=(2.0, 1.5, 0.3, 0.47, 0.51))
        self.assertGreater(len(b.v), len(a.v))
        self.assertEqual(len(b.f) - len(a.f), 11)                   # 4 sides x 2 + top x 2 + nose
        rv = b.v[len(a.v):]
        cols = {tuple(int(q) for q in c) for c in b.c[len(a.v):]}
        self.assertIn(tuple(M.ROVER_RGB), cols)                     # the roof
        self.assertIn(tuple(M.ROVER_NOSE_RGB), cols)                # the arrow that shows the heading
        self.assertTrue(all(max(c) > 0 for c in cols))
        nz = b.n[len(a.v):, 2]
        self.assertTrue(((nz == 0.0) | (nz == 1.0)).all())          # sides have horizontal normals, roof and nose point up (lit differently)
        self.assertLess(float(np.hypot(rv[:, 0] - 2.0, rv[:, 1] - 1.5).max()), 0.6)

    def test_walls_along_the_map_edge_are_drawn_as_one_low_rim(self):
        m, cls = floor()
        m.h[5, 2:-2] = 0.4                                         # a noisy wall in the edge strip: 0.4 m high here
        m.h[5, 5] = 0.1
        cls[5, :] = K.OBSTACLE
        cls[:, 0] = K.SMOOTH
        z = M.terrain_mesh(m, cls, z_scale=1.0).v
        wall = z[(abs(z[:, 1] - (m.oy + 5.5 * m.res)) < 1e-4)]
        self.assertTrue(len(wall) > 0)
        self.assertLessEqual(float(wall[:, 2].max()), M.WALL_DISPLAY_H_M + 1e-4)

    def test_meta_goes_into_the_info(self):
        m, cls = floor()
        meta = dict(rover=dict(x=1.0, y=1.0, yaw=0.0), routes=dict(fastest=dict(time_s=12.0, length_m=3.0)))
        mesh = M.terrain_mesh(m, cls, meta=meta)
        self.assertEqual(mesh.info["routes"]["fastest"]["time_s"], 12.0)
        self.assertEqual(mesh.info["kind"], "terrain")

    def test_route_ribbon_lies_on_the_floor(self):
        m, cls = floor()
        path = np.array([[1.0, 0.3], [3.0, 1.2]])                   # (clear of the spike)
        a = M.terrain_mesh(m, cls)
        b = M.terrain_mesh(m, cls, routes=[(path, (255, 255, 255))])
        self.assertGreater(len(b.v), len(a.v))
        z = b.v[len(a.v):, 2]
        self.assertTrue(((z > 0.0) & (z < 0.2)).all())

    def test_ply_round_trip_keeps_rover_and_route(self):
        m, cls = floor()
        mesh = M.terrain_mesh(m, cls, routes=[(np.array([[0.5, 0.5], [3.0, 2.0]]), (60, 200, 255))], rover=(2.0, 1.5, 0.0, 0.47, 0.51))
        back = M.read_ply(M.ply_bytes(mesh))
        self.assertEqual(len(back.v), len(mesh.v))
        self.assertEqual(len(back.f), len(mesh.f))


if __name__ == "__main__":
    unittest.main()
