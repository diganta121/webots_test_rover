"""The arena walls are not used with competition.no_walls (docs/NO_WALLS.md).  python -m unittest tests.test_no_walls -v"""
import math
import os
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
import no_wall_proof as N  # noqa: E402
from autonomy.arena_edge import ArenaEdge, box_marks, keep_in_box, walls_allowed  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.safety import SafetySupervisor  # noqa: E402
from autonomy.types import DriveCommand, SensorFrame  # noqa: E402
from autonomy.zones import ZoneMap  # noqa: E402


def rules_run():
    """The rover started with --no-walls. Even a setting that says otherwise does not switch the walls on."""
    with mock.patch.dict(os.environ, {"CATERPILLAR_NO_WALLS": "1"}):
        return load_config(profile="hardware", overrides={"competition": {"no_walls": False}})


def cfg(no_walls=True, box=False, **over):
    return load_config(profile="webots", stage=6, overrides=dict({"competition": {"no_walls": no_walls, "keep_in_box": box}}, **over))


class SwitchTests(IsolatedTest):
    def test_defaults(self):
        self.assertFalse(walls_allowed(rules_run()))
        self.assertTrue(walls_allowed(load_config(profile="webots")))
        self.assertIsNone(keep_in_box(rules_run()))
        self.assertFalse(walls_allowed({"profile": "hardware"}))                 # no such key: never on the rover
        self.assertTrue(walls_allowed({"profile": "webots"}))

    def test_the_field_settings_do_not_switch_it_off(self):
        import shutil
        d = tempfile.mkdtemp(prefix="cat_cfg_")
        shutil.copy(os.path.join(N.ROOT, "config", "user_overrides.field.yaml"), os.path.join(d, "user_overrides.yaml"))
        os.environ["CATERPILLAR_CONFIG_DIR"] = d
        self.assertFalse(walls_allowed(rules_run()))

    def test_every_function_is_off_with_the_switch_and_the_question_is_a_real_one(self):
        zone = {"mission": {"zones": {"enabled": True}}}
        self.assertEqual([w for w, on in N.probe(cfg(True, **zone)) if on], [])
        self.assertEqual([w for w, on in N.probe(cfg(False, **zone)) if not on], [])          # the same questions, switch off: all answer "on"


class NothingReadsTheWallsTests(IsolatedTest):
    def test_a_drive_beside_real_walls_touches_no_wall_data(self):
        trap, core = N.guarded_drive(40.0)                                       # raises WallRead at the first read
        self.assertEqual(trap.reads, [])
        self.assertGreater(core.dist_total, 0.5)                                 # it did drive
        self.assertEqual(core.edge_stats["fence"], 0)

    def test_the_trap_works(self):
        trap, _ = N.guarded_drive(20.0, no_walls=False, raise_=False)
        what = {r[0] for r in trap.reads}
        self.assertIn("scan matching", what)
        self.assertIn("wall seen by a sensor", what)
        self.assertIn(("autonomy/arena_edge.py", "arena_rect"), {r[1:] for r in trap.reads})
        with self.assertRaises(N.WallRead):
            N.guarded_drive(2.0, no_walls=False)

    def test_every_read_in_the_source_is_explained(self):
        self.assertEqual(N.unknown_reads(), [])
        found = {(r[0], r[1]) for r in N.scan_source()}
        self.assertEqual({k for k in N.READS if k not in found}, set())          # no stale excuses

    def test_a_new_read_in_the_source_is_found(self):
        d = tempfile.mkdtemp(prefix="cat_src_")
        os.makedirs(os.path.join(d, "autonomy"))
        with open(os.path.join(d, "autonomy", "new.py"), "w") as f:
            f.write("def a(cfg):\n    return cfg['sim']['arena']['w']\ndef b(w):\n    return w.W\ndef c(cfg):\n    return arena_rect(cfg)\n"
                    "def ok(cfg):\n    return arena_rect(cfg) if walls_allowed(cfg) else None\n")
        self.assertEqual([r[1] for r in N.unknown_reads(N.scan_source(d))], ["a", "b", "c"])


class WhatStaysTests(IsolatedTest):
    def test_a_seen_wall_still_stops_the_rover_like_a_rock(self):
        c = cfg(True)
        s, half = SafetySupervisor(c), c["robot"]["length_m"] / 2
        seen = np.stack([np.full(41, half + 0.06), np.linspace(-1, 1, 41)], 1)
        for k in range(20):
            t = 1.0 + 0.05 * k
            s.set_extra("depth", t, seen)
            out = s.filter(t, 0.05, DriveCommand(v=0.2, w=0.0), SensorFrame(t=t, link_ok=True))
        self.assertEqual(out.v, 0.0)

    def test_rocks_and_poles_stay_in_the_prior_map_the_walls_do_not(self):
        from autonomy.lidar_proc import OccupancyGrid
        c = cfg(True)
        g = OccupancyGrid(c)
        g.set_prior(c)
        a = c["sim"]["arena"]
        ix, iy = g.world_to_cell(a["w"] / 2, 0.0)
        far = [m for m in c["markers"].values()][0]
        self.assertFalse(g.prior[iy, ix])
        mx, my = g.world_to_cell(far["x"], far["y"])
        self.assertTrue(g.prior[max(my - 2, 0):my + 3, max(mx - 2, 0):mx + 3].any())
        full = OccupancyGrid(cfg(False))
        full.set_prior(cfg(False))
        self.assertTrue(full.prior[iy, ix])

    def test_the_zone_shown_needs_no_walls(self):
        z = ZoneMap(cfg(True, world={"arena_file": "config/arena_2026_zones.yaml"}))      # draws the start zone only
        r = z.rects()["start"]
        self.assertEqual(z.readout(((r[1] + r[2]) / 2, (r[3] + r[4]) / 2, 0.0), 0.05)["key"], "start")
        self.assertEqual(z.readout((4.0, 2.5, 0.0), 0.05)["key"], "between")


class SavedMapTests(IsolatedTest):
    def test_maps_of_an_earlier_run_are_not_loaded_and_it_is_said_once(self):
        from unittest import mock
        from autonomy.core import AutonomyCore
        from autonomy.memory import WorldMemory
        on = {"terrain": {"enabled": True, "load": True}, "map3d": {"enabled": True, "load": True}, "depth": {"enabled": True}, "yolo": {"enabled": False}, "memory": {"load_map": True}}
        for no_walls, kind in ((True, "arena"), (False, "arena"), (True, "learned")):       # learned = a garage: that map is the point of it
            with mock.patch.object(WorldMemory, "load_terrain", return_value=[]) as a, \
                    mock.patch.object(WorldMemory, "load_map3d", return_value=[]) as b, \
                    mock.patch.object(WorldMemory, "load", return_value=[]) as g, \
                    mock.patch.object(AutonomyCore, "_event", autospec=True) as ev:
                core = AutonomyCore(cfg(no_walls, world={"kind": kind}, **on))
                said = [c.args[1] for c in ev.call_args_list if "saved maps not loaded" in c.args[1]]
            self.assertTrue(core.terrain is not None and core.map3d is not None)
            self.assertEqual((a.called, b.called, g.called, len(said)), (False, False, False, 1) if no_walls and kind == "arena" else (True, True, True, 0))


class KeepInBoxTests(IsolatedTest):
    def route(self, c, start, goal):
        from autonomy.terrain.route import Route
        n = (120, 200)
        emap = type("E", (), dict(res=0.05, ox=-0.5, oy=-0.5, ny=n[0], nx=n[1]))()
        r = Route(c, inline=True)
        r.marks = box_marks(c)
        return np.array(r.update(0.0, emap, np.ones(n, np.uint8), None, np.zeros(n, bool), start, goal, 0.3)["path"])

    def test_off_gives_nothing(self):
        self.assertEqual(box_marks(cfg(True)), [])

    def test_it_only_shapes_the_route(self):
        c = cfg(True, box=True)
        e = ArenaEdge(c)
        self.assertIsNone(e.rect())
        self.assertEqual(len(e.fence_points((0.4, 2.5, math.pi), 0.05)), 0)      # no stop comes from it
        start, goal = (1.0, 0.35), (8.0, 0.35)                                    # along the lower edge
        free, box = self.route(cfg(True), start, goal), self.route(c, start, goal)
        self.assertLess(free[:, 1].max(), 0.45)
        mid = box[(box[:, 0] > 2.5) & (box[:, 0] < 6.5)]
        self.assertGreater(mid[:, 1].min(), 0.5)                                  # moves away from the edge ...
        self.assertLess(np.hypot(*(box[-1] - goal)), 0.15)                        # ... and a goal near the edge is still reached


if __name__ == "__main__":
    unittest.main()
