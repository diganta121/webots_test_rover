"""REGR-F hardening: the depth camera's "blind stop row" (near_memory.py: the lower image suddenly empty = something closer than
depth.min_range_m) is written into the occupancy grid once per blind episode (depth.blind_to_grid), so that after a back-off A* does not
replan across the obstacle corner it never mapped.

The blindness is injected into the simulator's depth frames (the lower centre band goes invalid for 0.3 s) instead of building a geometry that
happens to blind the camera: the test is deterministic and says exactly what it tests.
python -m unittest tests.test_blind_grid -v"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402

import numpy as np  # noqa: E402

from autonomy.config import load_config  # noqa: E402
from autonomy.lidar_proc import astar  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402
from autonomy.near_memory import NearMemory  # noqa: E402
from autonomy.types import DepthFrame  # noqa: E402
from tests.harness import run_mission, test_overrides  # noqa: E402

BLIND_FROM, BLIND_TO = 3.0, 3.3          # s: the camera is blind in this window
START = dict(x=5.0, y=2.5, yaw=0.0)


def _overrides(blind_to_grid=True, extra=None):
    ov = {"features": {"lidar": False}, "depth": {"enabled": True, "blind_to_grid": blind_to_grid},
          "mission": {"tour": [2], "mode": "tour"}, "sim": {"obstacles": [], "craters": []}}
    for k, v in (extra or {}).items():
        ov.setdefault(k, {}).update(v)
    return ov


def run_blind_episode(blind_to_grid=True, extra=None):
    """Sim, depth only, a blind window; returns dict(core, row_world (world points of the stop row at the rising edge or None), L_before)."""
    out = dict(row_world=None, pose=None, L_before=None)

    def setup(cfg, io, core):
        orig = io.read_frame

        def read():
            fr = orig()
            if BLIND_FROM <= fr.t < BLIND_TO and fr.depth is not None:
                d = fr.depth.depth.copy()
                h, w = d.shape
                d[int(h * 0.5):, int(w * 0.25):int(w * 0.75)] = 0.0
                fr.depth = DepthFrame(fr.depth.t, d, fr.depth.fx, fr.depth.fy, fr.depth.cx, fr.depth.cy)
            return fr
        io.read_frame = read

    prev = {}

    def hook(i, t, cfg, io, core, cmd):
        if out["row_world"] is None and core.near_mem is not None and core.near_mem.blind and "L" in prev:
            out["L_before"] = prev["L"]                                  # the grid one tick earlier (this tick's step already wrote the row)
        prev["L"] = core.grid.L.copy()
        if out["row_world"] is None and core.near_mem is not None and core.near_mem.blind:
            rb, c = cfg["robot"], cfg["depth"]
            d0 = 0.5 * math.hypot(rb["length_m"], rb["width_m"]) + 0.5 * cfg["safety"]["margin_m"] + 0.01
            pose = Pose2D(*core.ekf.x)
            out["pose"] = (pose.x, pose.y, pose.yaw)
            out["row_world"] = np.array([pose.to_world((d0, y + c["y_m"])) for y in np.linspace(-0.15, 0.15, 7)])

    r = run_mission(6, seed=1, secs=8.0, start=START, overrides=_overrides(blind_to_grid, extra), setup=setup, hook=hook,
                    stop_when=lambda core, io: io.sim.t >= BLIND_TO + 0.2)
    out.update(core=r["core"], run=r)
    return out


def path_clearance(path, pts, step=0.02):
    """Smallest distance between the polyline `path` (A* returns the pruned corner points only) and the points `pts`."""
    dense = []
    for (ax, ay), (bx, by) in zip(path[:-1], path[1:]):
        n = max(int(math.hypot(bx - ax, by - ay) / step), 1)
        dense += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n + 1)]
    return min(math.hypot(px - mx, py - my) for px, py in dense for mx, my in pts)


def cells(grid, pts):
    return [(int((y - grid.oy) / grid.res), int((x - grid.ox) / grid.res)) for x, y in pts]


class UnitTests(unittest.TestCase):
    """NearMemory hands out the stop row (robot frame) only on the first blind frame of an episode."""

    def _cfg(self):
        ov = test_overrides()
        ov["depth"] = {"enabled": True, "min_range_m": 0.6, "x_m": 0.0, "y_m": 0.0}
        return load_config(profile="webots", stage=6, overrides=ov)

    @staticmethod
    def _frame(valid, w=160, h=120):
        return DepthFrame(t=0.0, depth=np.full((h, w), 2.0 if valid else 0.0, np.float32), fx=140.0, fy=140.0, cx=w / 2, cy=h / 2)

    def test_row_is_new_on_the_rising_edge_only(self):
        m = NearMemory(self._cfg())
        for i in range(5):
            m.update(None, self._frame(True), (0.0, 0.0, 0.0), 0.1 * i)
        self.assertEqual(len(m.blind_new), 0)
        m.update(None, self._frame(False), (0.0, 0.0, 0.0), 0.6)
        self.assertTrue(m.blind)
        self.assertEqual(m.blind_new.shape, (7, 2))
        self.assertTrue((m.blind_new[:, 0] > 0.2).all(), "the row is ahead of the robot")
        m.update(None, self._frame(False), (0.0, 0.0, 0.0), 0.7)       # still blind: nothing new
        self.assertTrue(m.blind)
        self.assertEqual(len(m.blind_new), 0)
        m.update(None, self._frame(True), (0.0, 0.0, 0.0), 0.8)
        m.update(None, self._frame(False), (0.0, 0.0, 0.0), 0.9)       # a second episode: new again
        self.assertEqual(len(m.blind_new), 7)

    def test_switch_off_hands_out_nothing(self):
        c = self._cfg()
        c["depth"]["blind_to_grid"] = False
        m = NearMemory(c)
        for i in range(5):
            m.update(None, self._frame(True), (0.0, 0.0, 0.0), 0.1 * i)
        m.update(None, self._frame(False), (0.0, 0.0, 0.0), 0.6)
        self.assertTrue(m.blind)                                         # the safety stop row itself is unchanged
        self.assertEqual(len(m.blind_new), 0)


class GridTests(unittest.TestCase):
    def test_the_stop_row_is_in_the_grid_after_the_episode(self):
        o = run_blind_episode(True)
        self.assertIsNotNone(o["row_world"], "the injected blindness must trigger near_mem.blind")
        g = o["core"].grid
        idx = cells(g, o["row_world"])
        before = [float(o["L_before"][iy, ix]) for iy, ix in idx]
        after = [float(g.L[iy, ix]) for iy, ix in idx]
        self.assertLess(max(before), g.thresh, f"empty arena, nothing there before: {before}")
        marked = sum(a >= g.thresh for a in after)
        self.assertGreaterEqual(marked, 5, f"the stop row must be occupied in the grid after the episode: {after} (thresh {g.thresh})")

    def test_switch_off_leaves_the_grid_alone(self):
        o = run_blind_episode(False)
        self.assertIsNotNone(o["row_world"])
        g = o["core"].grid
        after = [float(g.L[iy, ix]) for iy, ix in cells(g, o["row_world"])]
        self.assertLess(max(after), g.thresh, f"blind_to_grid false: the grid must not get the row: {after}")

    def test_astar_does_not_cut_through_the_remembered_corner(self):
        """After the episode (and, in the real case, after a back-off) a path from behind the row to beyond it must go around it."""
        for on in (True, False):
            o = run_blind_episode(on)
            g = o["core"].grid
            x, y, yaw = o["pose"]
            mid = o["row_world"].mean(0)
            ux, uy = math.cos(yaw), math.sin(yaw)
            start = (x - 0.8 * ux, y - 0.8 * uy)                      # 0.8 m behind the rover (it backed off)
            goal = (mid[0] + 1.0 * ux, mid[1] + 1.0 * uy)             # 1 m beyond the row, straight ahead
            path = astar(g, start, goal)
            self.assertTrue(path, "a path around the row exists (open arena)")
            dmin = path_clearance(path, o["row_world"])
            if on:
                self.assertGreater(dmin, 0.12, f"on: the path must keep clear of the remembered row (min distance {dmin:.2f} m)")
            else:
                self.assertLess(dmin, 0.12, f"off (the old behaviour): the straight path crosses the unmapped row (min distance {dmin:.2f} m)")


if __name__ == "__main__":
    unittest.main()
