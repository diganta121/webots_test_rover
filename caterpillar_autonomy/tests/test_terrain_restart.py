"""The floor map across a restart, at the level of what the rover does with it (tests/test_terrain_map.py covers the file itself and the anchor maths).

  * the ground classes derived from a LOADED floor map are the classes of the map that was saved (same rock, same crater, same hill), within 1 %
  * the route planner keeps using a loaded map: it goes round a remembered rock (a remembered-only obstacle is dear, never a wall)
  * a real tag correction of 0.3 m in the run AFTER the restart moves only the cells measured in that run: the loaded cells stay, and the rock
    that is measured again after the correction is not doubled
python -m unittest tests.test_terrain_restart -v"""
import math
import os
import sys
import tempfile
import unittest
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.config import load_config  # noqa: E402
from autonomy.terrain import classes as C  # noqa: E402
from autonomy.terrain.route import Route  # noqa: E402
from autonomy.terrain.runtime import TerrainRuntime  # noqa: E402
from tests.test_terrain_map import SIG, blobs, drive, scene  # noqa: E402

GRID = {"grid_origin": (-1.0, -3.0), "grid_size_m": (8.0, 6.0)}
ROCK, CRATER = (3.4, 0.6), (3.4, -0.7)                       # where scene() puts them
CLASSES_AGREE = 0.99                                          # share of the seen cells that keep their class


def make_cfg():
    return load_config(profile="webots", overrides={"lidar": dict(GRID), "terrain": {"enabled": True, "route": {"enabled": True}}})


def classify(rt):
    """What the core does every trav_hz: traversability, then the ground classes."""
    rt.trav.update(rt.emap.despeckled(), None, rt.risk)
    rt._update_classes()
    return rt.classes


def near(m, centre, r):
    X, Y = m.cell_to_world(*np.meshgrid(np.arange(m.nx), np.arange(m.ny)))
    return np.hypot(X - centre[0], Y - centre[1]) < r


class RestartTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = make_cfg()
        cls.sc = scene()
        cls.rt1 = TerrainRuntime(cls.cfg)
        d = drive(cls.rt1.emap, cls.sc, np.arange(0.0, 2.2, 0.1))
        drive(cls.rt1.emap, cls.sc, np.arange(2.0, 2.9, 0.1), t0=5.0, dist0=d)
        cls.cls1 = classify(cls.rt1).copy()
        cls.dir = tempfile.mkdtemp(prefix="cat_terrain_restart_")
        cls.path = os.path.join(cls.dir, "terrain.npz")
        assert cls.rt1.save(cls.path, SIG, wait=True)
        cls.rt2 = TerrainRuntime(cls.cfg)
        assert cls.rt2.load(cls.path, SIG)
        cls.cls2 = classify(cls.rt2).copy()

    def test_the_loaded_map_has_the_classes_of_the_saved_one(self):
        seen = self.rt1.emap.seen
        self.assertGreater(int(seen.sum()), 1000)
        self.assertTrue(np.array_equal(seen, self.rt2.emap.seen))
        same = float((self.cls1 == self.cls2)[seen].mean())
        self.assertGreater(same, CLASSES_AGREE, f"only {same:.4f} of the seen cells keep their class after a restart")
        m = self.rt2.emap
        rock, crater = near(m, ROCK, 0.5), near(m, CRATER, 0.5)
        self.assertTrue(((self.cls2 == C.OBSTACLE) & rock).any(), "the rock is an obstacle in the loaded map")
        self.assertTrue(((self.cls2 == C.CRATER) & crater).any(), "the crater is a crater in the loaded map")
        for k in (C.SMOOTH, C.OBSTACLE, C.CRATER):                                  # the area of each class is the same, not only the cells
            a, b = int((self.cls1[seen] == k).sum()), int((self.cls2[seen] == k).sum())
            self.assertLessEqual(abs(a - b), max(3, int(0.03 * a)), f"class {C.NAMES[k]}: {a} cells saved, {b} loaded")

    def test_loaded_cells_are_remembered_not_measured_this_run(self):
        self.assertFalse(self.rt2.seen_now.any(), "nothing has been measured since the load")

    def test_the_route_planner_goes_round_a_remembered_rock(self):
        """Straight from west of the rock to east of it, over the loaded map: the way goes round it, and there is one."""
        rt = self.rt2
        start, goal = (ROCK[0] - 0.9, ROCK[1]), (ROCK[0] + 0.9, ROCK[1])
        route = Route(self.cfg, inline=True)
        radius = 0.3
        r = route.update(0.0, rt.emap, self.cls2, rt.seen_now, None, start, goal, radius)
        self.assertIsNotNone(r)
        self.assertTrue(r["ok"], r["why"])
        for mode in ("fastest", "optimal"):
            self.assertIsNotNone(r["shown"][mode], f"{mode} way is shown")
        path = np.asarray(r["shown"]["optimal"])
        d = float(np.min(np.hypot(path[:, 0] - ROCK[0], path[:, 1] - ROCK[1])))
        self.assertGreater(d, 0.25, f"the optimal way passes {d:.2f} m from the rock's centre (radius 0.15): through it")
        length = float(np.sum(np.hypot(*np.diff(path, axis=0).T)))
        self.assertGreater(length, 1.02 * math.dist(start, goal), "it bends")
        self.assertLess(length, 1.8 * math.dist(start, goal), "a short detour, not a lap round the map")
        self.assertTrue(np.isclose(path[0], start, atol=0.3).all() and np.isclose(path[-1], goal, atol=0.3).all())


class CorrectionAfterRestartTests(unittest.TestCase):
    def test_a_tag_correction_moves_only_this_runs_cells_and_does_not_double_the_rock(self):
        cfg, sc = make_cfg(), scene()
        rt1 = TerrainRuntime(cfg)
        drive(rt1.emap, sc, np.arange(0.0, 1.9, 0.1))                           # run 1: the hill and a stretch of floor
        path = os.path.join(tempfile.mkdtemp(prefix="cat_terrain_restart_"), "terrain.npz")
        self.assertTrue(rt1.save(path, SIG, wait=True))
        rt = TerrainRuntime(cfg)                                                 # run 2: restart, then the pose drifts 0.3 m on the way to the rock
        self.assertTrue(rt.load(path, SIG))
        core = SimpleNamespace(hist=None, _event=lambda *a, **k: None)
        rt._dist_total = 0.0
        rt.anchor((1.9, 0.0, 0.0), (1.9, 0.0, 0.0), core)                        # the start fix of run 2 (nothing to move yet)
        xs = np.arange(1.9, 2.45, 0.05)
        d = drive(rt.emap, sc, xs, err=lambda x: 0.3 * (x - 1.9) / (xs[-1] - 1.9))
        committed = rt.emap.seen & ~np.isfinite(rt.emap.ds)
        mine = np.isfinite(rt.emap.ds) & rt.emap.seen
        self.assertGreater(int(mine.sum()), 200, "run 2 measured something new")
        self.assertGreater(int(committed.sum()), 500, "and the loaded part is still there")
        X, _ = rt.emap.cell_to_world(*np.meshgrid(np.arange(rt.emap.nx), np.arange(rt.emap.ny)))
        behind = committed & (X < 2.2)                                           # the loaded part the rover has driven over, behind the new cells
        self.assertGreater(int(behind.sum()), 300)
        h0 = rt.emap.h.copy()
        rt._dist_total = d
        st = rt.anchor((xs[-1] + 0.3, 0.0, 0.0), (xs[-1], 0.0, 0.0), core)       # the tag fix: the rover is really 0.3 m behind where it believed
        self.assertGreater(st["moved"], 100)
        self.assertEqual(st["dropped"], 0)
        self.assertTrue(rt.emap.seen[behind].all() and np.array_equal(rt.emap.h[behind], h0[behind]), "a cell from the file moved")
        self.assertFalse(np.isfinite(rt.emap.ds).any(), "after the fix every cell is committed")
        drive(rt.emap, sc, np.arange(2.0, 2.65, 0.1), t0=20.0, dist0=d + 0.1)    # with the right pose the rock and the crater are seen again
        m = rt.emap.despeckled()
        n_rock, n_crater = blobs(m.seen & (m.h > 0.12) & near(m, ROCK, 1.0))[0], blobs(m.seen & (m.h < -0.09) & near(m, CRATER, 1.0))[0]
        self.assertEqual((n_rock, n_crater), (1, 1), "one rock and one crater after the correction")
        iy, ix = np.nonzero(m.seen & (m.h > 0.12) & near(m, ROCK, 1.0))
        x, y = m.cell_to_world(ix, iy)
        self.assertLess(math.hypot(float(x.mean()) - ROCK[0], float(y.mean()) - ROCK[1]), 0.15, "the rock stands where it is")


if __name__ == "__main__":
    unittest.main()
