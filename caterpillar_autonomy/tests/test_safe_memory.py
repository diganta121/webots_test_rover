"""TRV-02 / TRV-03: safe-region memory (proven / bad ground), invalidation, retreat target, persistence, soft ground."""
import heapq
import math
import os
import tempfile
import unittest
from types import SimpleNamespace

import numpy as np

import tests  # noqa: F401  (temp config / data dirs)
from autonomy.terrain.safe_memory import SafeMemory, footprint, KIND_CODE
from autonomy.terrain.traversability import Traversability
from tests.test_traversability import FakeElevation

RES = 0.05
L, W = 0.50, 0.45


def mem(w=4.0, h=3.0, **cfg):
    return SafeMemory(RES, 0.0, 0.0, int(w / RES), int(h / RES), {"terrain": {"safe_memory": cfg}} if cfg else None)


def motion(**flags):
    m = SimpleNamespace(bump=False, tilt_warn=False, stalled=False, turn_stalled=False, slip=False)
    m.__dict__.update(flags)
    return m


def drive(sm, path, t0=0.0, dt=0.1, slip_in=None, emap=None):
    """Feed sm.observe along a list of poses; slip_in(x, y) -> True makes the fake IMU report slip there."""
    t = t0
    for p in path:
        mo = motion(slip=bool(slip_in and slip_in(p[0], p[1])))
        sm.observe(p, t, mo, True, 0.05, L, W, emap)
        t += dt
    for _ in range(int(2 * sm.c["lag_s"] / dt) + 2):        # stand still: pending footprints older than lag_s are committed
        sm.observe(path[-1], t, motion(), False, 0.05, L, W, emap)
        t += dt
    return t


def line(a, b, step=0.015):
    n = max(int(math.hypot(b[0] - a[0], b[1] - a[1]) / step), 1)
    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, yaw) for i in range(n + 1)]


def cell_mask(sm, x, y):
    return int((x - sm.ox) // sm.res), int((y - sm.oy) // sm.res)


class MarkTests(unittest.TestCase):
    def test_driving_a_loop_marks_the_swept_cells(self):
        sm = mem()
        loop = line((1, 1), (3, 1)) + line((3, 1), (3, 2)) + line((3, 2), (1, 2)) + line((1, 2), (1, 1))
        drive(sm, loop)
        for (x, y) in ((2.0, 1.0), (3.0, 1.5), (2.0, 2.0), (1.0, 1.5), (2.0, 1.2)):
            ix, iy = cell_mask(sm, x, y)
            self.assertGreater(sm.proven[iy, ix], 0, (x, y))
        ix, iy = cell_mask(sm, 2.0, 1.5)                    # the middle of the loop was never under the rover
        self.assertEqual(sm.proven[iy, ix], 0)
        ix, iy = cell_mask(sm, 0.3, 0.3)
        self.assertEqual(sm.proven[iy, ix], 0)
        swept = (sm.proven > 0).sum() * RES * RES
        expect = 2 * (2.0 + 1.0) * W                        # perimeter x width, roughly (corners overlap / stick out)
        self.assertAlmostEqual(swept, expect, delta=0.35 * expect)
        self.assertFalse((sm.bad > 0).any())

    def test_a_slip_marks_bad_and_the_lagging_footprints_too(self):
        sm = mem()
        drive(sm, line((0.5, 1.5), (3.5, 1.5)), slip_in=lambda x, y: 2.0 <= x <= 2.3)
        ix, iy = cell_mask(sm, 2.1, 1.5)
        self.assertGreater(sm.bad[iy, ix], 0)
        self.assertEqual(sm.bad_kind[iy, ix], KIND_CODE["slip"])
        self.assertEqual(sm.proven[iy, ix], 0)
        ix, iy = cell_mask(sm, 1.0, 1.5)                    # well before the patch (> lag): proven
        self.assertGreater(sm.proven[iy, ix], 0)
        ix, iy = cell_mask(sm, 3.4, 1.5)                    # after the patch: proven again
        self.assertGreater(sm.proven[iy, ix], 0)
        # the footprints of the last lag_s before the (delayed) report are bad as well: the slip started there
        ix, iy = cell_mask(sm, 1.85, 1.5)
        self.assertGreater(sm.bad[iy, ix], 0)

    def test_event_priority_and_lost_pose(self):
        self.assertEqual(SafeMemory.event_of(motion(slip=True, bump=True)), "bump")
        self.assertEqual(SafeMemory.event_of(motion(turn_stalled=True)), "stall")
        self.assertIsNone(SafeMemory.event_of(motion()))
        sm = mem()
        for i, p in enumerate(line((1, 1), (3, 1))):
            sm.observe(p, i * 0.1, motion(), True, 0.8, L, W)    # pose std 0.8 m: nothing is marked
        self.assertFalse((sm.proven > 0).any() or (sm.bad > 0).any())


class PlanningTests(unittest.TestCase):
    def test_proven_is_cheaper_bad_is_dearer_lethal_stays(self):
        sm = mem()
        drive(sm, line((0.5, 1.5), (3.5, 1.5)), slip_in=lambda x, y: 2.0 <= x <= 2.3)
        cost = np.full((sm.ny, sm.nx), 0.4, np.float32)
        out = sm.apply(cost)
        ix, iy = cell_mask(sm, 1.0, 1.5)
        self.assertLess(out[iy, ix], 0.4)
        ix, iy = cell_mask(sm, 2.1, 1.5)
        self.assertGreater(out[iy, ix], 0.4)
        self.assertLessEqual(out.max(), 0.95)

    def test_a_new_rock_on_a_proven_cell_is_still_lethal_and_loses_the_flag(self):
        sm = mem()
        h = np.zeros((sm.ny, sm.nx), np.float32)
        em = FakeElevation(h.copy())
        drive(sm, line((0.5, 1.5), (3.5, 1.5)), emap=em)
        ix, iy = cell_mask(sm, 2.0, 1.5)
        self.assertGreater(sm.proven[iy, ix], 0)
        h2 = h.copy()
        h2[iy - 3:iy + 3, ix - 3:ix + 3] = 0.15                 # someone put a rock there
        em2 = FakeElevation(h2)
        t = Traversability({})
        t.update(em2)
        self.assertTrue(t.lethal[iy, ix])
        out = sm.apply(t.cost, t.lethal)
        self.assertEqual(out[iy, ix], 1.0)                      # memory never overrides lethal
        n = sm.invalidate(em2, 0.05)
        self.assertGreaterEqual(n, 36)
        self.assertEqual(sm.proven[iy, ix], 0)
        jx, jy = cell_mask(sm, 1.0, 1.5)
        self.assertGreater(sm.proven[jy, jx], 0)                # untouched ground keeps its flag

    def test_nearest_proven_is_reachable(self):
        sm = mem()
        drive(sm, line((0.5, 0.7), (1.5, 0.7)))                 # proven strip at y = 0.7, x 0.5..1.5
        drive(sm, line((3.0, 2.4), (3.6, 2.4)), t0=100.0)       # and one far away at the top right
        reach = np.ones((sm.ny, sm.nx), bool)
        wall = cell_mask(sm, 0, 1.2)[1]
        reach[wall - 1:wall + 2, :] = False                     # a wall at y = 1.2 splits the arena
        p = sm.nearest_proven((2.5, 2.0, 0.0), reach)
        self.assertIsNotNone(p)
        self.assertGreater(p[1], 1.2)                           # the strip below the wall is closer but not reachable
        reach[:] = True
        p = sm.nearest_proven((2.0, 0.7, 0.0), reach)
        self.assertLess(p[1], 1.2)
        self.assertGreaterEqual(math.hypot(p[0] - 2.0, p[1] - 0.7), sm.c["retreat_min_m"] - 1e-9)
        self.assertIsNone(mem().nearest_proven((2.0, 1.0, 0.0), reach))


class PersistTests(unittest.TestCase):
    def test_round_trip_and_foreign_or_corrupt_files(self):
        d = tempfile.mkdtemp(prefix="trav_sm_")
        path = os.path.join(d, "safe_memory.npz")
        sig = {"W": 9.0, "H": 5.0, "flip_h": False}
        sm = mem()
        drive(sm, line((0.5, 1.5), (3.5, 1.5)), slip_in=lambda x, y: 2.0 <= x <= 2.3)
        sm.save(path, sig)
        sm2 = mem()
        self.assertTrue(sm2.load(path, sig))
        for k in ("proven", "proven_t", "bad", "bad_kind", "bad_t"):
            np.testing.assert_array_equal(getattr(sm, k), getattr(sm2, k))
        np.testing.assert_array_equal(np.isnan(sm.h_ref), np.isnan(sm2.h_ref))
        logs = []
        sm3 = SafeMemory(RES, 0, 0, sm.nx, sm.ny, log=lambda m, lvl="INFO": logs.append(m))
        self.assertFalse(sm3.load(path, dict(sig, W=8.0)))      # another arena
        sm4 = SafeMemory(RES, 0, 0, sm.nx + 1, sm.ny, log=lambda m, lvl="INFO": logs.append(m))
        self.assertFalse(sm4.load(path, sig))                   # another grid
        with open(path, "wb") as f:
            f.write(b"not an npz")
        self.assertFalse(sm3.load(path, sig))                   # corrupt: ignored
        self.assertFalse(sm3.load(os.path.join(d, "missing.npz"), sig))
        self.assertEqual(len(logs), 3)
        self.assertFalse((sm3.proven > 0).any())


def dijkstra(cost, lethal, start, goal):
    """Test-local 8-connected Dijkstra (stand-in for the planner): step cost = length * (1 + 4 * cost)."""
    ny, nx = cost.shape
    dist = {start: 0.0}
    came = {}
    q = [(0.0, start)]
    while q:
        d, cur = heapq.heappop(q)
        if cur == goal:
            break
        if d > dist.get(cur, 1e18):
            continue
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            n = (cur[0] + dx, cur[1] + dy)
            if not (0 <= n[0] < nx and 0 <= n[1] < ny) or lethal[n[1], n[0]]:
                continue
            nd = d + math.hypot(dx, dy) * (1.0 + 4.0 * float(cost[n[1], n[0]]))
            if nd < dist.get(n, 1e18):
                dist[n] = nd
                came[n] = cur
                heapq.heappush(q, (nd, n))
    path = [goal]
    while path[-1] in came:
        path.append(came[path[-1]])
    return path[::-1]


class SoftGroundTests(unittest.TestCase):
    def test_a_soft_patch_that_caused_slip_is_avoided_next_time(self):
        """TRV-03 (unit level; the kinsim version needs a soft-ground model in the simulator): two equally long corridors around
        a block. The first plan takes one of them; driving it, the rover slips on a sand patch there. The next plan does not
        cross any cell marked bad."""
        sm = mem(6.0, 3.0)
        lethal = np.zeros((sm.ny, sm.nx), bool)
        bx0, bx1 = int(2.0 / RES), int(4.0 / RES)
        lethal[int(1.2 / RES):int(1.8 / RES), bx0:bx1] = True                 # block in the middle, corridors above and below
        cost = np.full(lethal.shape, 0.1, np.float32)
        start, goal = (int(0.5 / RES), int(1.5 / RES)), (int(5.5 / RES), int(1.5 / RES))

        def side(path):
            ys = [c[1] * RES for c in path if bx0 <= c[0] < bx1]
            return "low" if max(ys) < 1.2 - 1e-9 else ("high" if min(ys) >= 1.8 - 1e-9 else "mixed")
        p1 = dijkstra(sm.apply(cost, lethal), lethal, start, goal)
        s1 = side(p1)
        self.assertIn(s1, ("low", "high"))
        poses = []
        for a, b in zip(p1[:-1], p1[1:]):
            poses += line(((a[0] + .5) * RES, (a[1] + .5) * RES), ((b[0] + .5) * RES, (b[1] + .5) * RES))[:-1]
        drive(sm, poses, slip_in=lambda x, y: 2.8 <= x <= 3.2)                   # sand on the corridor it took
        self.assertGreater(sm.status()["slip_m2"], 0.1)
        p2 = dijkstra(sm.apply(cost, lethal), lethal, start, goal)
        self.assertTrue(any(sm.bad[c[1], c[0]] for c in p1), "the first route crosses the patch that slipped")
        self.assertFalse(any(sm.bad[c[1], c[0]] for c in p2), "the second route avoids it (around it or by the other corridor)")
        for c in p2:                                                            # ... with the rover BODY, not only its centre
            fp = sm._mask(footprint(((c[0] + .5) * RES, (c[1] + .5) * RES, 0.0), RES, W))
            self.assertFalse((sm.bad[fp] > 0).any(), f"body over the sand at {c}")
        y_sand = [(c[1] + 0.5) * RES for c in p1 if c[0] == int(3.0 / RES)][0]
        self.assertLess(sm.speed_scale((3.0, y_sand, 0.0), L, W), 1.0)
        self.assertEqual(sm.speed_scale((0.6, 2.9 if s1 == "low" else 0.1, 0.0), L, W), 1.0)

    def test_speed_scale_from_roughness(self):
        sm = mem()
        rng = np.random.default_rng(0)
        h = np.zeros((sm.ny, sm.nx), np.float32)
        h[:, 40:] += rng.normal(0, 0.02, (sm.ny, sm.nx - 40)).astype(np.float32)
        t = Traversability({})
        t.update(FakeElevation(h, std=0.001))
        self.assertGreater(sm.speed_scale((0.8, 1.5, 0.0), L, W, t), 0.95)
        s = sm.speed_scale((3.0, 1.5, 0.0), L, W, t)
        self.assertLess(s, 0.8)
        self.assertGreaterEqual(s, sm.c["rough_speed_min"])


class FootprintTests(unittest.TestCase):
    def test_footprint_corners(self):
        p = footprint((1.0, 2.0, math.pi / 2), 0.5, 0.4)
        np.testing.assert_allclose(p[0], (1.0 - 0.2, 2.0 + 0.25), atol=1e-9)    # front-left: forward = +y, left = -x


if __name__ == "__main__":
    unittest.main()
