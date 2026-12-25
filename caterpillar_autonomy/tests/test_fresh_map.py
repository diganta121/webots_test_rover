"""The map holds only what the rover measured in THIS run (owner 2026-12-25): a planted old map and layout change neither map nor route, Start and
Stop + Start begin empty, and what lies at the bumper stays known. python -m unittest tests.test_fresh_map -v"""
import json
import os
import tempfile
import unittest

import numpy as np

import autonomy  # noqa: F401
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.lidar_proc import astar
from autonomy.logger import RunLogger  # noqa: F401
from tests import IsolatedTest
from tests.apprun import SimApp


def conf(d, profile="webots", **memory):
    return load_config(profile=profile, stage=5, overrides={"memory": dict(dir=d, autosave=False, **memory), "sim": {"obstacles": [], "craters": []},
                                                            "depth": {"enabled": True}, "terrain": {"enabled": True}, "yolo": {"enabled": False}})


def wall(core):
    """A long obstacle across the arena at x = 4.5, as an old run could have left it."""
    g = core.grid
    for y in np.arange(0.0, 3.6, g.res):
        ix, iy = g.world_to_cell(4.5, y)
        g.L[iy, ix] = 5.0
    g._dirty()
    g.scans = max(g.scans, 1)                       # (an untouched grid is not saved)
    core.obstacles.items.append(dict(kind="rock", x=4.5, y=2.0, r=0.3, hits=9, miss=0, last_t=0.0, src="depth"))
    e = core.terrain.emap
    for a, v in ((e.h, 0.4), (e.hmin, 0.4), (e.hmax, 0.4), (e.var, 1e-4), (e.n, 9), (e.last_t, 1.0), (e.seen, True)):
        a[20:60, 80:90] = v
    e._dirty()


class Defaults(IsolatedTest):
    def test_no_profile_loads_anything_saved(self):
        for p in ("webots", "hardware"):
            c = load_config(profile=p)
            self.assertEqual((c["memory"]["load_map"], c["memory"]["use_saved_layout"], c["memory"]["resume_pose"], c["terrain"]["load"], c["map3d"]["load"]), (False,) * 5, p)
            self.assertTrue(c["memory"]["clear_at_start"], p)


class PlantedOldMap(IsolatedTest):
    def test_an_old_map_and_layout_change_neither_map_nor_route(self):
        clean = AutonomyCore(conf(tempfile.mkdtemp()))
        way = astar(clean.grid, (1.5, 1.5), (7.5, 1.5))
        with tempfile.TemporaryDirectory() as d:
            old = AutonomyCore(conf(d))
            wall(old)
            old.memory.save(old, wait=True)
            L = conf(d)["_world"].L
            with open(os.path.join(d, "layout.json"), "w") as f:
                json.dump({"obstacles": [dict(uid=1, kind="rock", x=4.5, y=3.0, r=0.5)], "markers": {str(k): dict(m, x=5.0) for k, m in L["markers"].items()}}, f)
            self.assertTrue({"grid.npz", "terrain.npz", "obstacles.json"} <= set(os.listdir(d)))
            kept = AutonomyCore(conf(d, load_map=True))                     # the planted map really is one that counts when somebody asks for it
            self.assertNotEqual(astar(kept.grid, (1.5, 1.5), (7.5, 1.5)), way)
            new = AutonomyCore(conf(d))
            self.assertFalse(new.terrain.emap.seen.any())
            self.assertTrue(np.array_equal(new.grid.L, clean.grid.L))
            self.assertEqual(new.cfg["markers"], clean.cfg["markers"])
            self.assertEqual(len(new.obstacles.items), len(clean.obstacles.items))
            self.assertEqual(astar(new.grid, (1.5, 1.5), (7.5, 1.5)), way)
            kept.start(0.0)
            self.assertGreater(kept.grid.L.max(), 1.0)                     # loaded on purpose: Start leaves it


class EmptyAtStart(IsolatedTest):
    def test_start_and_stop_and_start_are_empty_retry_is_not(self):
        c = AutonomyCore(conf(tempfile.mkdtemp()))
        empty = c.grid.L.copy()
        for _ in range(2):
            wall(c)
            c.crumbs.append((0.0, 1.0, 1.0, 0.0))
            c.start(0.0)
            self.assertTrue(np.array_equal(c.grid.L, empty))
            self.assertEqual([i for i in c.obstacles.items if i["src"] != "layout"], [])
            self.assertEqual(c.crumbs, [])
            self.assertFalse(c.terrain.emap.seen.any())
            wall(c)
            c.retry()
            c.start(0.0)                                                    # pressed again while it runs: nothing is thrown away
            self.assertGreater(c.grid.L.max(), 1.0)
            c.stop()

    def test_what_is_at_the_bumper_stays_known(self):
        c = AutonomyCore(conf(tempfile.mkdtemp()))
        local, near = c.terrain.local, c.near_mem
        c.terrain.safety_pts = np.array([[0.4, 0.0]])
        c.start(0.0)
        self.assertIs(c.terrain.local, local)
        self.assertIs(c.near_mem, near)
        self.assertEqual(len(c.terrain.safety_pts), 1)


class SetupEdits(IsolatedTest):
    def test_edits_of_this_session_survive_a_rebuild_but_not_a_new_start_of_the_program(self):
        sa = SimApp(stage=3, speed=10)
        a = sa.app
        mid = sorted(a.cfg["markers"])[0]
        a.world_edit(dict(op="set_marker", id=mid, x=2.22, y=1.11))
        a.rebuild()
        self.assertAlmostEqual(a.cfg["_world"].L["markers"][mid]["x"], 2.22, places=2)
        again = load_config(profile="webots", stage=3, overrides=a.overrides)
        self.assertNotAlmostEqual(again["_world"].L["markers"][mid]["x"], 2.22, places=2)


if __name__ == "__main__":
    unittest.main()
