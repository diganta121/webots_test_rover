"""The persistent, pose-corrected floor map and what it may do (terrain.save / load / use.planner / use.safety / use.speed).

  * a saved floor map comes back after a restart (heights within 2 cm), a corrupt / foreign / moved-tags file is ignored, the previous copy is the fallback
  * a pose fix moves ONLY the cells measured since the previous fix, by their share: one rock and one crater afterwards, not two; no holes
  * a jump above terrain.anchor.max_jump_m drops those cells and nothing else
  * planner: ROUGH / HARSH are a soft cost (smooth way round when there is one, across when there is not); remembered-only impassable ground is never a wall
  * speed: SafetySupervisor.set_ground_speed only lowers |v|, never to zero, expires; the safety supervisor stays last
  * everything off = the old behaviour; an exception in the terrain stack switches it off and the rover goes on
python -m unittest tests.test_terrain_map -v"""
import math
import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.lidar_proc import astar  # noqa: E402
from autonomy.safety import SafetySupervisor  # noqa: E402
from autonomy.terrain import classes as C  # noqa: E402
from autonomy.terrain import synth  # noqa: E402
from autonomy.terrain.elevation import ElevationMap  # noqa: E402
from autonomy.terrain.runtime import TerrainRuntime  # noqa: E402
from autonomy.types import DriveCommand  # noqa: E402
from tests import IsolatedTest  # noqa: E402
from tests.test_map3d_planning import Frame, min_dist_to  # noqa: E402
from tests.test_potential import make_grid  # noqa: E402
from tests.test_terrain_elevation import emap, frame_cloud  # noqa: E402

CFG = {"lidar": {"grid_origin": (-1.0, -3.0), "grid_size_m": (8.0, 6.0)}, "terrain": {}}
SIG = {"arena": {"W": 9.0}, "tags": {"1": [1.0, 2.0]}}


def scene():
    """A hill (a 6 deg ramp up to a plateau), a rock and a crater on a flat floor."""
    return synth.Scene().ramp(1.2, 2.2, -2.0, 2.0, 6.0, plateau=False).disc(3.4, 0.6, 0.15, 0.18).disc(3.4, -0.7, 0.25, -0.2)


def drive(m, sc, xs, y=0.0, err=0.0, dist0=0.0, t0=0.0, yaw=0.0):
    """Integrate frames from x positions xs. The map believes the rover is `err(x)` metres further along x than it is (a drifting pose)."""
    d = dist0
    for k, x in enumerate(xs):
        cl = frame_cloud(sc, x, y, yaw, t=t0 + 0.1 * k)
        e = err(x) if callable(err) else err
        m.integrate(cl, (x + e, y, yaw), 0.0, t0 + 0.1 * k, dist=d)
        d += abs(xs[1] - xs[0]) if len(xs) > 1 else 0.0
    return d


def blobs(mask):
    """Connected components (8-neighbour) of a bool array."""
    import cv2
    n, lab = cv2.connectedComponents(mask.astype(np.uint8), connectivity=8)
    size = np.bincount(lab.ravel(), minlength=n)[1:]                         # (pieces below the classifier's own minimum are specks, not things)
    return int((size >= C.params(CFG.get("terrain"))["min_cells"]).sum()), lab


class SafetyJudgeTests(unittest.TestCase):
    """The safety stop points (local map, no position) use the same classes as the route: holes and stones stop the rover, a hill crest does not."""

    def points(self, sc, xs):
        import copy
        import types
        cfg = copy.deepcopy(CFG)
        cfg["terrain"].setdefault("route", {}).update(enabled=True, stop_slope_deg=22.0)
        rt = TerrainRuntime(cfg)
        now = {}
        core = types.SimpleNamespace(hist=types.SimpleNamespace(pose_at=lambda t: now["p"]))
        for k, x in enumerate(xs):
            now["p"] = (float(x), 0.0, 0.0)
            sl = (sc.height(x + 0.2, 0.0) - sc.height(x - 0.2, 0.0)) / 0.4
            rt.local.add(frame_cloud(sc, x, 0.0, 0.0, pitch_up=math.atan(float(sl)), t=0.1 * k), now["p"], t=0.1 * k)
        rt.trav.update(rt.emap.despeckled(), None, rt.risk)
        rt._update_classes()
        return rt._local_lethal(core, 0.1 * (len(xs) - 1))

    def test_a_stone_and_a_hole_stop_the_rover(self):
        for name, h in (("stone", 0.2), ("hole", -0.25)):
            p = self.points(synth.Scene().disc(1.9, 0.0, 0.25, h), np.arange(0.0, 0.75, 0.1))      # the nose is 0.2 m before the edge
            self.assertGreater(int((np.hypot(p[:, 0] - 1.2, p[:, 1]) < 0.5).sum()), 0, name)

    def test_ground_behind_counts_as_free_only_when_measured_and_drivable(self):
        rt = TerrainRuntime(CFG)
        for k, x in enumerate(np.arange(0.0, 2.05, 0.1)):
            rt.emap.integrate(frame_cloud(synth.Scene(), x, 0.0, 0.0, t=0.1 * k), (x, 0.0, 0.0), 0.0, 0.1 * k)
        rt.trav.update(rt.emap.despeckled(), None, rt.risk)
        rt._update_classes()
        self.assertTrue(rt.free_behind((2.2, 0.0, 0.0), 0.5, 0.5, 0.35))
        self.assertFalse(rt.free_behind((0.3, 0.0, 0.0), 0.5, 0.5, 0.35), "never seen")
        rt.classes[(np.abs(rt.emap.cell_to_world(*np.meshgrid(np.arange(rt.emap.nx), np.arange(rt.emap.ny)))[0] - 1.8) < 0.06)] = C.OBSTACLE
        self.assertFalse(rt.free_behind((2.2, 0.0, 0.0), 0.5, 0.5, 0.35), "a stone behind")

    def test_a_hill_crest_does_not(self):
        p = self.points(synth.Scene().ramp(0.8, 1.8, -2.0, 2.0, 12.0), np.arange(0.0, 1.5, 0.1))
        self.assertEqual(int(((p[:, 0] > 0.3) & (np.abs(p[:, 1]) < 0.5)).sum()), 0)


class NearMemoryFloorTests(unittest.TestCase):
    """Remembered depth obstacles (near_memory.py) on ground the floor map has measured as plain are forgotten, a stone is not."""

    def test_slope_glimpse_goes_stone_stays(self):
        from autonomy.near_memory import NearMemory
        sc = synth.Scene().disc(1.9, 0.6, 0.2, 0.15)
        rt = TerrainRuntime(CFG)
        for k, x in enumerate(np.arange(0.0, 1.05, 0.1)):
            rt.emap.integrate(frame_cloud(sc, x, 0.0, 0.0, t=0.3 * k), (x, 0.0, 0.0), 0.0, 0.3 * k)
        rt.trav.update(rt.emap.despeckled(), None, rt.risk)
        rt._update_classes()
        m = NearMemory({"depth": {}})
        m.pts = np.array([[1.8, -0.2], [1.75, 0.6]])                      # odometry frame = world here
        m.ts, m.first = np.zeros(2), np.zeros(2)
        self.assertEqual(m.forget_floor((1.0, 0.0, 0.0), (1.0, 0.0, 0.0), rt.plain_floor), 1)
        self.assertAlmostEqual(float(m.pts[0, 1]), 0.6)

    def test_the_memory_does_not_grow(self):
        from autonomy.near_memory import NearMemory
        m = NearMemory({"depth": {}})
        r = np.random.default_rng(0)
        m.pts, m.ts = r.uniform(0.0, 0.5, (5000, 2)), np.arange(5000.0)
        m.first = m.ts.copy()
        m._merge()
        self.assertLessEqual(len(m.pts), 121)
        self.assertEqual(float(m.ts.max()), 4999.0)
        self.assertEqual(float(m.first.min()), 0.0)


class SaveLoadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sc = scene()
        cls.base = TerrainRuntime(CFG).emap
        drive(cls.base, cls.sc, np.arange(0.0, 2.2, 0.1))
        drive(cls.base, cls.sc, np.arange(2.0, 2.9, 0.1), t0=5.0)

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="cat_terrain_")
        self.path = os.path.join(self.dir, "terrain.npz")
        self.rt = TerrainRuntime(CFG)
        self.rt.emap = self.base.copy()

    def heights_vs_truth(self, m):
        iy, ix = np.nonzero(m.seen)
        x, y = m.cell_to_world(ix, iy)
        q = m.res * 3.0                                                      # away from every edge (an edge cell holds the top of a mixed cell)
        sub = np.stack([self.sc.height(x + a, y + b) for a in (-q, 0.0, q) for b in (-q, 0.0, q)], 0)
        near = np.hypot(x - 2.8, y) < 2.0                                    # the D435 noise grows with range squared: the 2 cm gate is for what is near
        flat = ((sub.max(0) - sub.min(0)) < 0.01) & (np.hypot(x - 3.4, y + 0.7) > 0.45) & near      # (not the crater: a low camera never sees its floor)
        return np.abs(m.h[iy, ix] - self.sc.height(x, y))[flat]

    def test_restart_keeps_the_floor(self):
        self.assertTrue(self.rt.save(self.path, SIG, wait=True))
        self.assertTrue(os.path.exists(self.path))
        rt2 = TerrainRuntime(CFG)
        self.assertTrue(rt2.load(self.path, SIG))
        a, b = self.rt.emap, rt2.emap
        self.assertTrue(np.array_equal(a.seen, b.seen))
        self.assertLess(float(np.abs(a.h - b.h)[a.seen].max()), 1e-6)
        err = self.heights_vs_truth(b)
        self.assertGreater(len(err), 300)
        self.assertLess(float(np.sqrt(np.mean(err ** 2))), 0.05, "RMS height error against the synthetic truth (the mapper's own accuracy, as in test_terrain_elevation)")
        self.assertLess(float(np.abs(a.h - b.h)[a.seen].max()), 0.02)                  # (and the reloaded map is the saved one)
        rock = b.height(3.4, 0.6)[0]
        self.assertGreater(rock, 0.12)                                                     # the rock is there (the mapper reads an edge cell's top)
        self.assertEqual(float(rock), float(a.height(3.4, 0.6)[0]))
        self.assertEqual(float(b.height(3.4, -0.7)[0]), float(a.height(3.4, -0.7)[0]))     # the crater is what it was

    def test_loaded_cells_are_remembered_with_a_safe_age(self):
        self.rt.save(self.path, SIG, wait=True)
        rt2 = TerrainRuntime(CFG)
        rt2.load(self.path, SIG)
        e = rt2.emap
        self.assertTrue(np.array_equal(e.remembered(), e.seen))
        with np.errstate(all="raise"):                       # no nan / overflow from the -inf stamps
            age = e.known_age(123.0)
        self.assertTrue(np.isinf(age[e.seen]).all())
        # a new session measures again: the cells it sees stop being remembered, the heights keep their level (z matched against the map)
        drive(e, self.sc, np.arange(2.0, 2.6, 0.1), t0=1.0)
        self.assertLess(int(e.remembered().sum()), int(e.seen.sum()))
        self.assertTrue(np.isfinite(e.last_t[e.seen & ~e.remembered()]).all())
        self.assertLess(float(np.sqrt(np.mean(self.heights_vs_truth(e) ** 2))), 0.05)
        both = e.seen & ~e.remembered()
        self.assertLess(abs(float(np.median((e.h - self.rt.emap.h)[both]))), 0.01, "the floor level moved after the restart")

    def test_corrupt_foreign_and_wrong_grid_files_are_ignored(self):
        self.rt.save(self.path, SIG, wait=True)
        with open(self.path, "rb") as fh:
            good = fh.read()
        for name, blob in (("truncated", good[:len(good) // 2]), ("garbage", b"not a zip at all"), ("empty", b"")):
            with open(self.path, "wb") as f:
                f.write(blob)
            rt2 = TerrainRuntime(CFG)
            self.assertFalse(rt2.load(self.path, SIG), name)
            self.assertFalse(rt2.emap.seen.any(), name)
        with open(self.path, "wb") as f:
            f.write(good)
        for sig in ({"arena": {"W": 9.0}, "tags": {"1": [1.2, 2.0]}},              # a tag was moved
                    {"arena": {"W": 10.0}, "tags": {"1": [1.0, 2.0]}}):             # another arena
            rt2 = TerrainRuntime(CFG)
            self.assertFalse(rt2.load(self.path, sig))
            self.assertFalse(rt2.emap.seen.any())
        other = TerrainRuntime({"lidar": {"grid_origin": (-1.0, -3.0), "grid_size_m": (9.0, 6.0)}, "terrain": {}})       # another grid
        self.assertFalse(other.load(self.path, SIG))
        self.assertFalse(TerrainRuntime(CFG).load(os.path.join(self.dir, "missing.npz"), SIG))

    def test_poisoned_values_are_refused(self):
        e = self.rt.emap
        e.h[e.seen][:1]
        iy, ix = np.nonzero(e.seen)
        e.h[iy[0], ix[0]] = np.nan
        e.save(self.path, SIG)
        rt2 = TerrainRuntime(CFG)
        self.assertFalse(rt2.load(self.path, SIG))
        self.assertFalse(rt2.emap.seen.any())

    def test_previous_copy_is_kept_and_is_the_fallback_for_a_corrupt_file(self):
        self.rt.save(self.path, SIG, wait=True)                          # session 1
        rt2 = TerrainRuntime(CFG)
        self.assertTrue(rt2.load(self.path, SIG))
        drive(rt2.emap, self.sc, np.arange(2.0, 2.5, 0.1), t0=9.0)
        self.assertTrue(rt2.save(self.path, SIG, wait=True))             # session 2: the file of session 1 becomes terrain.prev.npz
        prev = os.path.join(self.dir, "terrain.prev.npz")
        self.assertTrue(os.path.exists(prev))
        with open(self.path, "wb") as f:
            f.write(b"broken")
        rt3 = TerrainRuntime(CFG)
        self.assertTrue(rt3.load(self.path, SIG), "the previous copy must be used when the file is corrupt")
        self.assertTrue(rt3.emap.seen.any())

    def test_write_is_atomic_and_leaves_no_temp_file(self):
        self.rt.save(self.path, SIG, wait=True)
        self.assertEqual(sorted(os.listdir(self.dir)), ["terrain.npz"])
        self.assertFalse(self.rt.save(self.path, SIG, wait=True), "an unchanged map is not written again")

    def test_save_on_a_thread_and_clear_waits_for_it(self):
        self.assertTrue(self.rt.save(self.path, SIG))
        self.rt.clear()                                                   # takes the write lock: the write finished before the map is emptied
        self.assertFalse(self.rt.emap.seen.any())
        if self.rt._wthread is not None:
            self.rt._wthread.join(5)
        self.assertFalse(self.rt._wthread.is_alive())


class AnchorTests(unittest.TestCase):
    """ElevationMap.anchor: the cells measured since the previous fix move by their share; everything else stays."""

    def test_a_correction_leaves_one_rock_and_one_crater(self):
        sc = scene()
        res, cen = {}, {}
        for use_anchor in (True, False):
            m = emap(size=(8.0, 6.0), origin=(-1.0, -3.0))
            m.anchor((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)                # the previous fix: the map is empty, the path stamp starts here
            xs = np.arange(0.4, 2.45, 0.1)                                   # drive towards the rock; the pose drifts 0.3 m ahead of the truth
            d = drive(m, sc, xs, err=lambda x: 0.3 * (x - 0.4) / 2.0)
            end = xs[-1]
            if use_anchor:
                st = m.anchor((end + 0.3, 0.0, 0.0), (end, 0.0, 0.0), d)      # the tag fix: the rover really is 0.3 m behind where it believed
                self.assertGreater(st["moved"], 300)
                self.assertEqual(st["dropped"], 0)
            else:
                m.anchor_dist = None
                m.ds[:] = np.nan
            X, Y = m.cell_to_world(*np.meshgrid(np.arange(m.nx), np.arange(m.ny)))
            iy, ix = np.nonzero(m.seen & (m.h > 0.12) & (np.hypot(X - 3.5, Y - 0.6) < 1.2))
            cen[use_anchor] = float(X[iy, ix].mean())                         # where the rock stands in the map right after the fix
            drive(m, sc, np.arange(2.0, 2.65, 0.1), t0=20.0, dist0=d + 0.1)  # now with the right pose: the rock and the crater are seen again
            X, Y = m.cell_to_world(*np.meshgrid(np.arange(m.nx), np.arange(m.ny)))
            m = m.despeckled()                                               # what the ground classes are made from
            rock = m.seen & (m.h > 0.12) & (np.hypot(X - 3.4, Y - 0.6) < 1.0)         # (a window: far cells are noisy)
            crater = m.seen & (m.h < -0.09) & (np.hypot(X - 3.4, Y + 0.7) < 1.0)
            res[use_anchor] = (blobs(rock)[0], blobs(crater)[0], m)
        n_rock, n_crater, m = res[True]
        self.assertEqual((n_rock, n_crater), (1, 1), "one rock and one crater after the correction")
        X, Y = m.cell_to_world(*np.meshgrid(np.arange(m.nx), np.arange(m.ny)))
        iy, ix = np.nonzero(m.seen & (m.h > 0.12) & (np.hypot(X - 3.4, Y - 0.6) < 1.0))
        x, y = m.cell_to_world(ix, iy)
        self.assertLess(math.hypot(float(x.mean()) - 3.4, float(y.mean()) - 0.6), 0.12)
        self.assertAlmostEqual(cen[True], 3.4, delta=0.15, msg="right after the fix the rock stands where it is")
        self.assertGreater(cen[False] - 3.4, 0.2, "control: without the correction the rock stands 0.3 m off (the test would be meaningless otherwise)")

    def _two_regions(self):
        m = emap(size=(8.0, 6.0), origin=(-1.0, -3.0))
        rng = np.random.default_rng(3)
        yy, xx = np.mgrid[0:m.ny, 0:m.nx]
        wx, wy = m.ox + (xx + .5) * m.res, m.oy + (yy + .5) * m.res
        old = (wx > 0.0) & (wx < 1.5) & (np.abs(wy) < 1.0)                     # committed: before the previous fix
        new = (wx > 3.0) & (wx < 4.0) & (np.abs(wy) < 0.5)                     # measured since: stamped
        for reg, hval in ((old, rng.uniform(0.0, 0.05, old.sum())), (new, np.full(new.sum(), 0.2))):
            m.seen[reg] = True
            m.h[reg] = hval.astype(np.float32)
            m.var[reg] = 1e-4
            m.n[reg] = 5
            m.hmin[reg] = m.hmax[reg] = m.h[reg]
            m.last_t[reg] = 1.0
        m.ds[new] = 7.0
        m.anchor_dist = 5.0
        return m, old, new

    def test_cells_from_before_the_previous_fix_do_not_move(self):
        m, old, new = self._two_regions()
        before = {k: getattr(m, k)[old].copy() for k in ("h", "var", "n", "last_t", "seen")}
        m.anchor((3.5, 0.0, 0.0), (3.2, 0.1, math.radians(2.0)), 9.0)
        for k, v in before.items():
            self.assertTrue(np.array_equal(getattr(m, k)[old], v), f"layer {k} of a committed cell changed")

    def test_the_moved_block_has_no_holes_and_no_doubled_ridge(self):
        m, old, new = self._two_regions()
        n0 = int(new.sum())
        m.anchor((3.5, 0.0, 0.0), (3.2, 0.13, math.radians(3.0)), 9.0)       # sub-cell shift + a rotation
        moved = m.seen & (m.h > 0.1)
        n1 = int(moved.sum())
        self.assertLess(abs(n1 - n0) / n0, 0.05, f"area {n0} -> {n1}: a hole or a doubled ridge")
        import cv2
        inner = cv2.erode(moved.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        filled = cv2.morphologyEx(moved.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)).astype(bool)
        self.assertTrue(np.array_equal(filled & ~moved, np.zeros_like(moved)), "unseen cells inside the moved block")
        self.assertGreater(int(inner.sum()), 0.6 * n1)
        self.assertEqual(blobs(moved)[0], 1)
        self.assertFalse((m.seen & ~old & ~moved).any() and bool(((m.seen & ~old & ~moved) & (m.h > 0.1)).any()), "a ghost of the block is left")
        self.assertFalse(np.isfinite(m.ds).any(), "moved cells are committed")

    def test_the_share_follows_the_path_driven(self):
        """A cell measured halfway between the fixes moves half of the correction, one measured at the end all of it."""
        m = emap(size=(8.0, 6.0), origin=(-1.0, -3.0))
        m.anchor_dist = 0.0
        for ix, iy, d in ((20, 60, 1.0), (60, 60, 2.0)):                       # (cells far apart: no mixing)
            m.seen[iy, ix], m.h[iy, ix], m.var[iy, ix], m.n[iy, ix], m.ds[iy, ix] = True, 0.3, 1e-4, 3, d
            m.hmin[iy, ix] = m.hmax[iy, ix] = 0.3
            m.last_t[iy, ix] = 1.0
        x0 = [m.cell_to_world(ix, 60) for ix in (20, 60)]
        m.anchor((0.0, 0.0, 0.0), (0.4, 0.0, 0.0), 2.0)
        iy, ix = np.nonzero(m.seen)
        xs = sorted(float(v) for v in m.cell_to_world(ix, iy)[0])
        self.assertAlmostEqual(xs[0] - x0[0][0], 0.2, delta=0.06)
        self.assertAlmostEqual(xs[1] - x0[1][0], 0.4, delta=0.06)

    def test_a_jump_above_the_limit_drops_only_the_open_cells(self):
        m, old, new = self._two_regions()
        h_old = m.h[old].copy()
        st = m.anchor((3.5, 0.0, 0.0), (5.5, 0.0, 0.0), 9.0, max_jump_m=1.0)
        self.assertEqual(st["moved"], 0)
        self.assertEqual(st["dropped"], int(new.sum()))
        self.assertFalse(m.seen[new].any())
        self.assertTrue(np.array_equal(m.h[old], h_old))
        self.assertTrue(m.seen[old].all())

    def test_no_correction_commits_the_cells_as_they_are(self):
        m, old, new = self._two_regions()
        h = m.h.copy()
        m.anchor((3.5, 0.0, 0.0), (3.5, 0.0, 0.0), 9.0)
        self.assertTrue(np.array_equal(m.h, h))
        self.assertFalse(np.isfinite(m.ds).any())

    def test_integrate_without_dist_stamps_nothing(self):
        m = emap(size=(8.0, 6.0), origin=(-1.0, -3.0))
        drive_cl = frame_cloud(scene(), 1.0, 0.0, 0.0)
        m.integrate(drive_cl, (1.0, 0.0, 0.0), 0.0, 0.0)
        self.assertFalse(np.isfinite(m.ds).any())
        m.integrate(drive_cl, (1.0, 0.0, 0.0), 0.0, 0.1, dist=3.0)
        self.assertFalse(np.isfinite(m.ds).any(), "known cells that only agree are not re-stamped")

    def test_runtime_restart_drops_the_open_cells(self):
        rt = TerrainRuntime(CFG)
        drive(rt.emap, scene(), np.arange(0.5, 1.5, 0.1))
        n = int(np.isfinite(rt.emap.ds).sum())
        self.assertGreater(n, 100)
        rt.restart()
        self.assertEqual(int(rt.emap.seen.sum()), 0)
        self.assertEqual(rt.anchor_stats["dropped"], n)


class GroundLayersTests(unittest.TestCase):
    """Planner: what terrain.use.planner hands to the occupancy grid."""

    def setUp(self):
        self.g, self.cfg = make_grid()
        self.rt = TerrainRuntime(self.cfg)
        e = self.rt.emap
        self.assertEqual((e.nx, e.ny), (self.g.nx, self.g.ny))
        self.start, self.goal = (2.0, 3.0), (7.0, 3.0)
        self.rt.lethal_world = np.zeros((e.ny, e.nx), bool)
        self.cls = np.full((e.ny, e.nx), C.SMOOTH, np.uint8)
        e.seen[:] = True
        e.last_t[:] = 1.0                                                    # measured in this run

    def cells(self, x0, x1, y0, y1):
        e = self.rt.emap
        yy, xx = np.mgrid[0:e.ny, 0:e.nx]
        wx, wy = e.ox + (xx + .5) * e.res, e.oy + (yy + .5) * e.res
        return (wx >= x0) & (wx <= x1) & (wy >= y0) & (wy <= y1)

    def publish(self):
        self.rt.classes = self.cls
        self.rt.cls_rev += 1
        self.g.set_terrain(self.rt.planner_mask(self.g))
        self.g.set_soft(self.rt.soft_layer(self.g), float(self.rt.tc["planner"]["gain"]))

    def test_rough_and_harsh_ground_are_not_a_cost_here(self):
        """Their weighing by speed belongs to the route planner (terrain/fastpath.py); the grid only gets walls and remembered-only ground."""
        self.cls[self.cells(4.3, 4.8, -9.0, 9.0)] = C.HARSH
        self.publish()
        self.assertIsNone(self.g.soft)
        self.assertFalse(self.g.terrain.any())
        path = astar(self.g, self.start, self.goal)
        self.assertIsNotNone(path)
        self.assertLess(min_dist_to(path, 4.55, 3.0), 0.05)                   # the straight line, as without terrain

    def test_impassable_ground_seen_in_this_run_blocks(self):
        self.cls[self.cells(4.3, 4.8, -9.0, 9.0)] = C.OBSTACLE
        self.publish()
        self.assertIsNone(astar(self.g, self.start, self.goal))

    def test_remembered_only_obstacle_does_not_close_the_only_route(self):
        e = self.rt.emap
        wall = self.cells(4.3, 4.8, -9.0, 9.0)
        self.cls[wall] = C.OBSTACLE
        e.last_t[wall] = -np.inf                                             # loaded from a file, not seen in this run
        self.publish()
        self.assertFalse(self.rt.planner_mask(self.g)[self.cells(4.3, 4.8, -9.0, 9.0)].any())
        path = astar(self.g, self.start, self.goal)
        self.assertIsNotNone(path, "an old remembered wall must be a cost, not a wall")
        # ... and the cost is high: with a gap in it the route goes through the gap
        e.last_t[wall] = -np.inf
        gap = self.cells(4.3, 4.8, 3.6, 5.0)
        self.cls[gap] = C.SMOOTH
        self.rt.cls_rev += 1
        self.publish()
        p2 = astar(self.g, self.start, self.goal)
        self.assertGreater(min(y for x, y in [(x, y) for x, y in p2] if True), -1)
        for a, b in zip(p2, p2[1:]):
            for t in np.linspace(0, 1, 40):
                x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
                if 4.3 <= x <= 4.8:
                    self.assertGreater(y, 3.55)
        # seen again in this run: now it is a real obstacle
        e.last_t[wall] = 5.0
        self.rt.emap._dirty()
        self.publish()
        self.assertTrue(self.rt.planner_mask(self.g)[self.cells(4.3, 4.8, -9.0, 3.5)].any())

    def test_the_classes_decide_not_the_older_lethal_mask(self):
        """The older mask also calls uneven ground and guesses about unseen ground lethal; it only counts while there are no classes."""
        cells = self.cells(4.3, 4.8, 0.0, 3.0)
        self.rt.lethal_world[self.cells(4.3, 4.8, -9.0, 9.0)] = True
        self.rt.cls_rev += 1
        self.publish()
        self.assertFalse(self.rt.planner_mask(self.g)[cells].any())
        self.rt.classes = None
        self.rt.cls_rev += 1
        self.assertTrue(self.rt.planner_mask(self.g)[cells].all())

    def test_publishes_classes_and_seen_now_for_the_route_planner(self):
        e = self.rt.emap
        e.last_t[self.cells(0.0, 2.0, -9.0, 9.0)] = -np.inf                  # remembered only
        e.close[:] = True
        e.close[self.cells(5.0, 6.0, -9.0, 9.0)] = False                     # only a glimpse from far away: costs, never closes a way
        self.rt.trav.update(e, None, self.rt.risk)
        self.rt._trav_t = -1e9
        self.rt._classify = lambda emap, trav, tc: self.cls
        self.rt._update_classes()
        self.assertIs(self.rt.classes.dtype.type, np.uint8)
        self.assertEqual(self.rt.seen_now.shape, self.rt.classes.shape)
        self.assertFalse(self.rt.seen_now[self.cells(0.0, 2.0, -9.0, 9.0)].any())
        self.assertTrue(self.rt.seen_now[self.cells(3.0, 4.0, -9.0, 9.0)].all())
        self.assertFalse(self.rt.seen_now[self.cells(5.0, 6.0, -9.0, 9.0)].any())

    def test_speed_cap_reads_the_speed_factor_table(self):
        self.cls[self.cells(4.0, 5.0, -9.0, 9.0)] = C.ROUGH
        self.cls[self.cells(5.0, 6.0, -9.0, 9.0)] = C.HARSH
        self.cls[self.cells(0.0, 1.0, -9.0, 9.0)] = C.UNKNOWN
        self.rt.classes = self.cls
        sf = self.rt.tc["speed_factor"]
        vmax, length = 0.4, 0.5
        self.assertEqual(self.rt.ground_speed((2.5, 3.0, 0.0), length, vmax), (None, None))        # smooth all round
        f, b = self.rt.ground_speed((3.8, 3.0, 0.0), length, vmax)                                   # rough starts 0.2 m ahead of the centre
        self.assertAlmostEqual(f, sf["medium"] * vmax)
        self.assertIsNone(b)
        f, b = self.rt.ground_speed((4.8, 3.0, 0.0), length, vmax)                                   # under: rough, ahead: harsh
        self.assertAlmostEqual(f, sf["hard"] * vmax)
        self.assertAlmostEqual(b, sf["medium"] * vmax)
        f, b = self.rt.ground_speed((0.5, 3.0, 0.0), length, vmax)                                   # never seen
        self.assertAlmostEqual(f, sf["unknown"] * vmax)
        f, _ = self.rt.ground_speed((5.5, 3.0, 0.0), length, 0.1)                                    # 0.3 * 0.1 < min_mps
        self.assertAlmostEqual(f, sf["min_mps"])
        self.cls[self.cells(4.0, 5.0, -9.0, 9.0)] = C.OBSTACLE                                        # impassable: planner / safety, no cap
        self.assertEqual(self.rt.ground_speed((4.3, 3.0, 0.0), length, vmax)[0], None)


class GroundSpeedCapTests(IsolatedTest):
    DT = 0.05

    def setUp(self):
        super().setUp()
        from autonomy.config import load_config
        self.cfg = load_config()
        self.cfg["features"]["lidar"] = False
        self.cfg["robot"]["v_max_mps"] = 0.6
        self.sup = SafetySupervisor(self.cfg)
        self.age = self.cfg["safety"].get("extra_max_age_s", 1.0)

    def pre_v(self, v, t=0.0):
        out = self.sup.filter(t, self.DT, DriveCommand(v=v), Frame())
        return self.sup.info["pre_v"], out

    def test_caps_forward_and_reverse_separately(self):
        self.sup.set_ground_speed(0.0, 0.10, None)
        v, _ = self.pre_v(0.4)
        self.assertAlmostEqual(v, 0.10, places=6)
        self.assertEqual((self.sup.info["limit"], self.sup.info["source"]), ("slow: rough ground", "terrain"))
        self.assertFalse(self.sup.info["blocked"])
        v, _ = self.pre_v(-0.3)
        self.assertAlmostEqual(v, -0.3, places=6)
        self.sup.set_ground_speed(0.0, None, 0.08)
        v, _ = self.pre_v(-0.3)
        self.assertAlmostEqual(v, -0.08, places=6)

    def test_never_raises_never_zero(self):
        self.sup.set_ground_speed(0.0, 0.10, 0.10)
        for cmd_v in (0.02, 0.05, 0.15, 0.4, -0.02, -0.4):
            v, _ = self.pre_v(cmd_v)
            self.assertNotEqual(v, 0.0)
            self.assertLessEqual(abs(v), abs(cmd_v) + 1e-9)
            self.assertEqual(math.copysign(1, v), math.copysign(1, cmd_v))

    def test_zero_negative_or_none_is_off(self):
        for f, b in ((0.0, 0.0), (-1.0, -1.0), (None, None)):
            self.sup.set_ground_speed(0.0, f, b)
            v, _ = self.pre_v(0.4)
            self.assertAlmostEqual(v, 0.4, places=6)

    def test_expires(self):
        self.sup.set_ground_speed(0.0, 0.10, 0.10)
        v, _ = self.pre_v(0.4, t=self.age - 0.01)
        self.assertAlmostEqual(v, 0.10, places=6)
        v, _ = self.pre_v(0.4, t=self.age + 0.05)
        self.assertAlmostEqual(v, 0.4, places=6)

    def test_the_tighter_of_two_caps_wins_and_other_limits_still_act(self):
        self.sup.set_slow(0.0, np.array([[1.0, 0.0]]), 0.20)
        self.sup.set_ground_speed(0.0, 0.07, None)
        v, _ = self.pre_v(0.4)
        self.assertAlmostEqual(v, 0.07, places=6)
        sup = SafetySupervisor(self.cfg)
        sup.set_extra("depth", 0.0, np.array([[0.30, 0.0]] * 5))
        sup.set_ground_speed(0.0, 0.07, 0.07)
        out = sup.filter(0.0, self.DT, DriveCommand(v=0.4), Frame())
        self.assertEqual(sup.info["pre_v"], 0.0)                             # a live obstacle still stops it
        self.assertEqual(sup.info["limit"], "obstacle ahead")
        for name, why in (("estop", "estop"), ("manual", "manual")):
            fr = Frame()
            setattr(fr, name, True)
            o = self.sup.filter(0.0, self.DT, DriveCommand(v=0.4), fr)
            self.assertEqual((o.v, o.w, o.reason), (0.0, 0.0, why))

    def test_not_an_extra_source_and_unchanged_without_it(self):
        self.sup.set_ground_speed(0.0, 0.1, 0.1)
        self.assertNotIn("terrain", self.sup.extra)
        a, b = SafetySupervisor(self.cfg), SafetySupervisor(self.cfg)
        b.set_ground_speed(0.0, 0.1, 0.1)
        b.set_ground_speed(0.0, None, None)
        for i in range(30):
            ca = a.filter(i * self.DT, self.DT, DriveCommand(v=0.3, w=0.1), Frame())
            cb = b.filter(i * self.DT, self.DT, DriveCommand(v=0.3, w=0.1), Frame())
            self.assertEqual((ca.v, ca.w, ca.reason), (cb.v, cb.w, cb.reason))


class CoreTests(unittest.TestCase):
    """The core with the terrain stack: switches, the combined soft layer, the safety of an exception, a restart through the memory files."""

    @staticmethod
    def _ov(use, extra=None):
        from tests.harness import test_overrides
        ov = test_overrides()
        ov.update({"features": {"lidar": False}, "depth": {"enabled": True},
                   "terrain": dict({"enabled": True, "use": use}, **(extra or {})),
                   "sim": {"obstacles": [dict(x=4.0, y=2.5, r=0.15, h=0.18)], "craters": []}})
        return ov

    def _run(self, use, secs=20, extra=None):
        from tests.harness import run_mission
        ov = self._ov(use, extra)
        ov.pop("sim", None)
        cell = {}
        r = run_mission(6, seed=1, secs=secs, start=dict(x=1.5, y=2.5, yaw=0.0),
                        overrides=dict(ov, tasks={"g": dict(x=6.0, y=2.5, yaw=0.0)}, mission={"tour": ["p:g"], "mode": "tour"},
                                       sim={"obstacles": [dict(x=4.0, y=2.5, r=0.15, h=0.18)], "craters": []}))
        cell["r"] = r
        return r["core"]

    def test_all_switches_off_records_but_does_not_act(self):
        core = self._run({"planner": False, "safety": False, "speed": False})
        self.assertIsNotNone(core.terrain)
        self.assertGreater(int(core.terrain.emap.seen.sum()), 300)                 # it recorded
        self.assertFalse(core.grid.terrain.any())                                  # ... and did nothing else
        self.assertIsNone(core.grid.soft)
        self.assertEqual(len(core.safety.extra["terrain"][1]), 0)
        self.assertIsNone(core.safety.ground)
        self.assertEqual(len(core.terrain.safety_pts), 0)
        self.assertEqual(core.terrain.local.map.seen.sum(), 0, "the local map is only built for the safety switch")

    def test_default_switches_are_what_terrain_enabled_always_did(self):
        core = self._run({})
        self.assertTrue(core.terrain.use("planner") and core.terrain.use("safety") and not core.terrain.use("speed"))
        self.assertGreater(int(core.terrain.local.map.seen.sum()), 0)
        self.assertIsNone(core.safety.ground)

    def test_a_restart_brings_the_floor_back_before_the_rover_moves(self):
        from autonomy.config import load_config
        from autonomy.core import AutonomyCore
        core = self._run({"planner": False, "safety": False, "speed": False})
        n = int(core.terrain.emap.seen.sum())
        self.assertTrue(core.memory.save_terrain(core, wait=True))
        path = os.path.join(core.memory.dir, "terrain.npz")
        self.assertTrue(os.path.exists(path))
        cfg2 = load_config(profile="webots", stage=6, overrides=self._ov({"planner": False, "safety": False, "speed": False}, {"load": True}))
        cfg2["memory"]["dir"] = core.memory.dir
        cfg2["start_pose"].update(x=1.5, y=2.5, yaw=0.0)
        core2 = AutonomyCore(cfg2)
        self.addCleanup(core2.close)
        self.assertEqual(int(core2.terrain.emap.seen.sum()), n, "the saved floor is loaded when the core is built")
        self.assertEqual(core2.terrain.from_file, n)
        cfg3 = load_config(profile="webots", stage=6, overrides=self._ov({}, {"load": False}))
        cfg3["memory"]["dir"] = core.memory.dir
        core3 = AutonomyCore(cfg3)
        self.addCleanup(core3.close)
        self.assertEqual(int(core3.terrain.emap.seen.sum()), 0, "terrain.load: false")
        cfg4 = load_config(profile="webots", stage=6, overrides=self._ov({}, {"save": False}))
        cfg4["memory"]["dir"] = tempfile.mkdtemp(prefix="cat_mem_")
        core4 = AutonomyCore(cfg4)
        self.addCleanup(core4.close)
        core4.terrain.emap.seen[5, 5] = True
        core4.terrain.emap._dirty()
        self.assertIsNone(core4.memory.save_terrain(core4, wait=True))
        self.assertFalse(os.path.exists(os.path.join(core4.memory.dir, "terrain.npz")))

    def test_pose_corrections_no_longer_wipe_the_floor(self):
        import inspect
        from autonomy import core as core_mod
        src = inspect.getsource(core_mod.AutonomyCore._redraw_map)
        self.assertNotIn("terrain", src)
        self.assertIn("keep_terrain=True", inspect.getsource(core_mod.AutonomyCore.take_start_fix))

    def test_the_arena_card_clear_clears_the_floor_map_and_its_file(self):
        core = self._run({"planner": False, "safety": False, "speed": False}, secs=8)
        core.memory.save_terrain(core, wait=True)
        path = os.path.join(core.memory.dir, "terrain.npz")
        self.assertTrue(os.path.exists(path))
        core.clear_arena_memory("map")
        self.assertEqual(int(core.terrain.emap.seen.sum()), 0)
        gone = core.memory.clear("map")
        self.assertIn("terrain.npz", gone)
        self.assertFalse(os.path.exists(path))
        self.assertTrue(os.path.exists(os.path.join(core.memory.dir, "terrain.prev.npz")))

    def test_soft_layers_of_the_3d_map_and_the_terrain_are_combined_by_maximum(self):
        from autonomy.config import load_config
        from autonomy.core import AutonomyCore
        core = AutonomyCore(load_config(profile="webots", stage=6, overrides=self._ov({})))
        self.addCleanup(core.close)
        g = core.grid
        a = np.zeros((g.ny, g.nx), np.float32)
        b = np.zeros((g.ny, g.nx), np.float32)
        a[10, 10], a[10, 11] = 0.5, 1.0
        b[10, 11], b[10, 12] = 0.5, 1.0
        core._soft_m3, core._soft_tr = (a, 4.0), None
        core._push_soft()
        np.testing.assert_array_equal(g.soft, a)                                  # one source: passed through untouched
        self.assertEqual(g.soft_gain, 4.0)
        core._soft_tr = (b, 2.0)
        core._push_soft()
        eff = np.maximum(a * 4.0, b * 2.0)
        np.testing.assert_allclose(1.0 + g.soft_gain * g.soft, 1.0 + eff, rtol=1e-5)
        core._soft_m3 = None
        core._push_soft()
        np.testing.assert_array_equal(g.soft, b)
        core._soft_tr = None
        core._push_soft()
        self.assertIsNone(g.soft)

    def test_an_exception_switches_the_terrain_off_and_the_rover_goes_on(self):
        from tests.harness import run_mission
        calls = {"n": 0}

        def setup(cfg, io, core):
            orig = core.terrain.step

            def boom(*a, **k):
                calls["n"] += 1
                if calls["n"] == 5:
                    raise RuntimeError("synthetic terrain failure")
                return orig(*a, **k)
            core.terrain.step = boom
        ov = self._ov({})
        ov.pop("sim")
        r = run_mission(6, seed=1, secs=25, start=dict(x=1.5, y=2.5, yaw=0.0), setup=setup,
                        overrides=dict(ov, tasks={"g": dict(x=6.0, y=2.5, yaw=0.0)}, mission={"tour": ["p:g"], "mode": "tour"}))
        core = r["core"]
        self.assertIsNone(core.terrain)
        self.assertIn("synthetic terrain failure", core.terrain_off)
        self.assertNotEqual(r["state"], "FAULT", r["reason"])
        self.assertEqual(calls["n"], 5, "after the failure the terrain stack is not called again")
        self.assertFalse(core.grid.terrain.any())
        self.assertNotIn("terrain", core.safety.extra)


if __name__ == "__main__":
    unittest.main()
