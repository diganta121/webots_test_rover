"""v11 phase 3 / 4 (docs/NAVIGATION_V11_PLAN.md): the ESCAPE ladder and the terrain-steered route planner.

Phase 3. Blocked by the safety corridor with no A* path from here used to mean "back off" (or, with no LiDAR, hold until NO_PATH).
The owner (2026-12-16): never reverse blind. Wanted: the navigator never commands a reverse in ESCAPE; it pivots toward the freer side,
creeps forward, replans after each rung, and ends in NO_PATH (the mission's recovery) when the rungs are used up; a path that opens
hands over to AVOID; the blocking spot becomes a temporary grid mark that expires after lidar.escape.cooldown_s; every recorded change is
an edge of fsm_spec.

Phase 4. terrain.steer routes through the terrain planner, falls back to A* on an exception / empty path / a path through an occupied
cell, and keeps A* for the rest of that leg (no chatter between planners).
python -m unittest tests.test_escape -v"""
import math
import os
import sys
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy import fsm_spec as fs  # noqa: E402
from autonomy import navigator as nv  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.lidar_proc import OccupancyGrid  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402
from autonomy.timeline import Timeline  # noqa: E402
from tests.harness import test_overrides  # noqa: E402

DT = 0.05
WALL = (3.95, -1.0, 4.1, 6.0)          # across the whole grid (x -0.5..9.5, y -0.5..5.5 in the test config)


class Rig:
    """A scripted world for the navigator alone: `truth` (bool, grid shape) is what the safety corridor sees; the grid the navigator plans
    on starts as a copy of it (the ESCAPE marks are added to the grid only, never to the truth). A forward command is stopped ("obstacle
    ahead") when a truth cell lies in the body-wide corridor within `stop_m` of the bumper; pivots and reverses are never stopped here, so a
    reverse would show up in `reverses`."""

    def __init__(self, cfg, truth_boxes, pose, goal, stop_m=0.15):
        self.cfg = cfg
        self.grid = OccupancyGrid(cfg)
        self.grid.L[:] = -2.0                              # seen free everywhere
        self.truth = np.zeros_like(self.grid.prior)
        for (x0, y0, x1, y1) in truth_boxes:
            self.box(self.truth, x0, y0, x1, y1)
        self.grid.prior |= self.truth
        self.grid._dirty()
        self.nav = nv.Navigator(cfg)
        self.tl = Timeline()
        self.nav.tl = self.tl
        self.nav.begin("p:g", {"distance_m": 0.0}, point=(goal[0], goal[1], None))
        self.pose = Pose2D(*pose)
        self.t, self.blocked, self.clearance = 0.0, False, None
        self.stop_m = stop_m
        self.reverses, self.modes, self.cmds = 0, [], []

    def box(self, mask, x0, y0, x1, y1):
        g = self.grid
        ix0, iy0 = g.world_to_cell(x0, y0)
        ix1, iy1 = g.world_to_cell(x1, y1)
        mask[max(iy0, 0):iy1 + 1, max(ix0, 0):ix1 + 1] = True

    def clear_box(self, x0, y0, x1, y1):
        """New evidence: part of an obstacle was a ghost (removed from the truth and the grid)."""
        m = np.zeros_like(self.truth)
        self.box(m, x0, y0, x1, y1)
        self.truth &= ~m
        self.grid.prior &= ~m
        self.grid._dirty()

    def _ahead_clear(self):
        """Distance from the bumper to the nearest truth cell in the corridor ahead (None = nothing within 1 m)."""
        rb = self.cfg["robot"]
        hw = rb["width_m"] / 2.0 + self.cfg["safety"]["margin_m"]
        half = rb["length_m"] / 2.0
        c, s = math.cos(self.pose.yaw), math.sin(self.pose.yaw)
        best = None
        for d in np.arange(0.0, 1.0, self.grid.res / 2):
            for lat in np.linspace(-hw, hw, 9):
                x = self.pose.x + c * (half + d) - s * lat
                y = self.pose.y + s * (half + d) + c * lat
                ix, iy = self.grid.world_to_cell(x, y)
                if 0 <= ix < self.grid.nx and 0 <= iy < self.grid.ny and self.truth[iy, ix]:
                    return d
        return best

    def step(self):
        self.t += DT
        c = nv.make_ctx(t=self.t, dt=DT, pose=Pose2D(self.pose.x, self.pose.y, self.pose.yaw), grid=self.grid, blocked=self.blocked,
                        map_ok=True, avoid_ok=True, measured=True, imu=True, clearance=self.clearance, ds=self._ds, dth=self._dth)
        v, w = self.nav.step(c)
        self.cmds.append((v, w))
        self.modes.append(self.nav.mode)
        if v < -1e-3:
            self.reverses += 1
        clear = self._ahead_clear()
        self.blocked, self.clearance = False, None
        if v > 1e-3:
            self.clearance = clear if clear is not None else 1.0
            if clear is not None and clear < self.stop_m:
                v, self.blocked = 0.0, True
        self._ds, self._dth = v * DT, w * DT
        self.pose = Pose2D(self.pose.x + v * DT * math.cos(self.pose.yaw), self.pose.y + v * DT * math.sin(self.pose.yaw),
                           self.pose.yaw + w * DT)
        return v, w

    _ds = 0.0
    _dth = 0.0

    def run(self, secs, until=None):
        for _ in range(int(secs / DT)):
            self.step()
            if until is not None and until(self):
                return True
        return False


class EscapeLadderTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.cfg = load_config(profile="webots", overrides=test_overrides())
        self.ec = dict(nv.ESCAPE_DEFAULTS, **(self.cfg["lidar"].get("escape") or {}))

    def _boxed(self):
        # rover at (3, 2.5) facing +x; a wall 0.9 m ahead across the whole grid (it reaches past the arena): the goal behind it can never be reached
        return Rig(self.cfg, [WALL], (3.0, 2.5, 0.0), (6.0, 2.5))

    def test_escape_is_on_by_default(self):
        self.assertTrue(self.ec["enabled"])

    def test_no_path_runs_the_ladder_forwards_only_then_no_path(self):
        r = self._boxed()
        r.run(120.0, until=lambda r: r.nav.mode == nv.NO_PATH)
        self.assertIn(nv.ESCAPE, r.modes, "blocked with no path must enter ESCAPE")
        self.assertEqual(r.reverses, 0, "ESCAPE (and the approach) must never command a reverse")
        self.assertEqual(r.nav.mode, nv.NO_PATH, "all rungs used: NO_PATH (the mission's recovery takes over)")
        esc_s = r.modes.count(nv.ESCAPE) * DT
        bound = int(self.ec["rungs"]) * 2 * float(self.ec["rung_timeout_s"]) + 5.0
        self.assertLess(esc_s, bound, "the ladder is bounded by its rungs")
        pivots = [w for (v, w), m in zip(r.cmds, r.modes) if m == nv.ESCAPE and abs(v) < 1e-3 and abs(w) > 0.05]
        self.assertTrue(any(w > 0 for w in pivots) and any(w < 0 for w in pivots), "the rungs alternate sides")

    def test_every_recorded_change_is_an_edge(self):
        r = self._boxed()
        r.run(120.0, until=lambda r: r.nav.mode == nv.NO_PATH)
        pairs = fs.nav_pairs()
        entries = [e for e in r.tl.ring if e["which"] == "nav"]
        self.assertTrue(entries)
        for e in entries:
            self.assertNotIn("not annotated", e["why"], e)
            if e["frm"] is not None and e["to"] != nv.START:
                self.assertIn((e["frm"], e["to"]), pairs, e)

    def test_the_block_spot_becomes_a_grid_mark_that_expires(self):
        r = self._boxed()
        r.run(60.0, until=lambda r: r.nav.mode == nv.ESCAPE)
        self.assertEqual(r.nav.mode, nv.ESCAPE)
        self.assertTrue(r.nav.marks, "the spot where the corridor stopped the rover is remembered")
        self.assertTrue(r.grid.marks.any(), "... and is an obstacle in the planner's grid")
        self.assertTrue(r.grid.occupied()[r.grid.marks].all())
        x, y, _, t_exp = r.nav.marks[0]
        self.assertGreater(x, r.pose.x, "the mark is ahead of the rover")
        self.assertAlmostEqual(t_exp - r.t, float(self.ec["cooldown_s"]), delta=1.0)
        r.t = t_exp + 0.1                                   # cooldown over
        r.step()
        self.assertFalse(r.nav.marks)
        self.assertFalse(r.grid.marks.any(), "an expired mark leaves the grid")

    def test_pivots_toward_the_freer_side(self):
        # wall ahead; the right side (y < 2.5) is cluttered, the left is open: the first pivot goes left (w > 0)
        r = Rig(self.cfg, [WALL, (2.4, 1.6, 3.9, 2.05)], (3.0, 2.5, 0.0), (6.0, 2.5))
        r.run(60.0, until=lambda r: r.nav.mode == nv.ESCAPE)
        r.step()
        v, w = r.cmds[-1]
        self.assertGreater(w, 0.0, "the first pivot turns toward the open (left) side")
        # mirror: clutter on the left -> right
        r = Rig(self.cfg, [WALL, (2.4, 2.95, 3.9, 3.4)], (3.0, 2.5, 0.0), (6.0, 2.5))
        r.run(60.0, until=lambda r: r.nav.mode == nv.ESCAPE)
        r.step()
        self.assertLess(r.cmds[-1][1], 0.0, "the first pivot turns toward the open (right) side")

    def test_a_path_that_opens_hands_over_to_avoid(self):
        r = self._boxed()
        r.run(60.0, until=lambda r: r.nav.mode == nv.ESCAPE)
        self.assertEqual(r.nav.mode, nv.ESCAPE)
        r.clear_box(3.9, 3.6, 4.2, 6.0)                    # the top of the wall was a ghost: a gap opens on the left
        r.run(30.0, until=lambda r: r.nav.mode != nv.ESCAPE)
        self.assertEqual(r.nav.mode, nv.AVOID, [e["why"] for e in r.tl.ring][-3:])
        self.assertTrue(r.nav.follower.path, "AVOID follows the new path")
        self.assertEqual(r.reverses, 0)

    def test_switch_off_brings_back_the_old_answer(self):
        self.cfg["lidar"]["escape"]["enabled"] = False
        r = self._boxed()
        r.run(60.0, until=lambda r: r.nav.mode == nv.NO_PATH)
        self.assertNotIn(nv.ESCAPE, r.modes)


class EscapeSpecTests(unittest.TestCase):
    def test_escape_is_a_node_with_edges_in_and_out(self):
        ids = {n[0] for n in fs._NODES}
        self.assertIn(nv.ESCAPE, ids)
        pairs = fs.nav_pairs()
        for p in [(nv.VISUAL, nv.ESCAPE), (nv.MAP, nv.ESCAPE), (nv.AVOID, nv.ESCAPE), (nv.ESCAPE, nv.AVOID), (nv.ESCAPE, nv.VISUAL),
                  (nv.ESCAPE, nv.NO_PATH), (nv.ESCAPE, nv.TURN_FAULT), (nv.SWEEP, nv.ESCAPE)]:
            self.assertIn(p, pairs, p)


class FakeTrav:
    shape = (10, 10)
    cost = np.zeros((10, 10))


class TerrainSteerTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.cfg = load_config(profile="webots", overrides=test_overrides())
        self.cfg["terrain"]["steer"] = True
        self.nav = nv.Navigator(self.cfg)
        self.nav.begin("p:g", {"distance_m": 0.0}, point=(6.0, 2.5, None))
        self.grid = OccupancyGrid(self.cfg)
        self.grid.L[:] = -2.0
        self.c = nv.make_ctx(t=1.0, pose=Pose2D(2.0, 2.5, 0.0), grid=self.grid, trav=FakeTrav(), map_ok=True, avoid_ok=True)

    def test_the_terrain_planner_plans_when_steer_is_on(self):
        want = [(2.0, 2.5), (4.0, 3.0), (6.0, 2.5)]
        with mock.patch("autonomy.terrain.planner.plan", return_value=(want, 4.2, "")) as p:
            got = self.nav._plan_route(self.c, (2.0, 2.5), (6.0, 2.5))
        self.assertEqual(got, want)
        self.assertEqual(p.call_count, 1)
        self.assertEqual(self.nav.planner_used, "terrain")

    def test_an_error_falls_back_to_astar_for_the_rest_of_the_leg(self):
        with mock.patch("autonomy.terrain.planner.plan", side_effect=RuntimeError("boom")) as p:
            got = self.nav._plan_route(self.c, (2.0, 2.5), (6.0, 2.5))
            self.assertTrue(got, "A* plans when the terrain planner fails")
            self.assertEqual(self.nav.planner_used, "astar")
            self.nav._plan_route(self.c, (2.0, 2.5), (6.0, 2.5))
            self.assertEqual(p.call_count, 1, "hysteresis: A* keeps the rest of this leg")
            self.nav.begin("p:g2", {"distance_m": 0.0}, point=(6.0, 3.0, None))
            self.nav._plan_route(self.c, (2.0, 2.5), (6.0, 3.0))
            self.assertEqual(p.call_count, 2, "a new leg tries the terrain planner again")

    def test_an_empty_path_falls_back_to_astar(self):
        with mock.patch("autonomy.terrain.planner.plan", return_value=([], math.inf, "blocked by slope cells")):
            got = self.nav._plan_route(self.c, (2.0, 2.5), (6.0, 2.5))
        self.assertTrue(got)
        self.assertEqual(self.nav.planner_used, "astar")

    def test_a_path_through_an_occupied_cell_is_refused(self):
        ix, iy = self.grid.world_to_cell(4.0, 3.0)
        self.grid.prior[iy, ix] = True
        self.grid._dirty()
        with mock.patch("autonomy.terrain.planner.plan", return_value=([(2.0, 2.5), (4.0, 3.0), (6.0, 2.5)], 4.2, "")):
            got = self.nav._plan_route(self.c, (2.0, 2.5), (6.0, 2.5))
        self.assertNotIn((4.0, 3.0), got)
        self.assertEqual(self.nav.planner_used, "astar")

    def test_steer_off_or_no_traversability_never_calls_it(self):
        with mock.patch("autonomy.terrain.planner.plan") as p:
            self.cfg["terrain"]["steer"] = False
            self.nav._plan_route(self.c, (2.0, 2.5), (6.0, 2.5))
            self.cfg["terrain"]["steer"] = True
            self.c.trav = None
            self.nav._plan_route(self.c, (2.0, 2.5), (6.0, 2.5))
        self.assertEqual(p.call_count, 0)

    def test_steer_is_off_by_default(self):
        self.assertFalse(load_config(profile="webots", overrides=test_overrides())["terrain"]["steer"])

    def test_core_hands_the_traversability_only_with_steer_on(self):
        from autonomy.core import AutonomyCore
        fake = SimpleNamespace(cfg={"terrain": {"steer": False}}, terrain=SimpleNamespace(trav="T"))
        self.assertIsNone(AutonomyCore._steer_trav(fake))
        fake.cfg["terrain"]["steer"] = True
        self.assertEqual(AutonomyCore._steer_trav(fake), "T")
        fake.terrain = None
        self.assertIsNone(AutonomyCore._steer_trav(fake))


if __name__ == "__main__":
    unittest.main()
