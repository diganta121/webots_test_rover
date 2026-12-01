"""TRV-01: traversability on synthetic elevation grids (no dependency on the mapper's ElevationMap: a stand-in with its attributes).

Truth per terrain: ``truth`` = lethal cells, ``dc`` = "don't care" band at boundaries (cells within half a footprint window of a
kink / edge, where a robot-centred verdict and a cell verdict legitimately differ; the planner inflates lethal cells by the rover
radius, wider than this band). Precision / recall of the lethal mask are measured outside ``dc``.
"""
import math
import time
import unittest

import cv2
import numpy as np

import tests  # noqa: F401  (temp config / data dirs)
from autonomy.terrain import traversability as tv
from autonomy.terrain.traversability import Traversability, REASONS, DEFAULTS

RES = 0.05


class FakeElevation:
    """Stand-in with the ElevationMap attributes of PLAN_v7.md W2."""

    def __init__(self, h, seen=None, res=RES, ox=0.0, oy=0.0, std=0.005):
        self.h = np.asarray(h, np.float32)
        self.ny, self.nx = self.h.shape
        self.seen = np.ones(self.h.shape, bool) if seen is None else np.asarray(seen, bool)
        self.var = np.full(self.h.shape, std * std, np.float32)
        self.res, self.ox, self.oy = res, ox, oy
        self.rev = 1
        self.h[~self.seen] = np.nan


def grid(w=4.0, hgt=3.0, res=RES):
    nx, ny = int(round(w / res)), int(round(hgt / res))
    x = (np.arange(nx) + 0.5) * res
    y = (np.arange(ny) + 0.5) * res
    return np.meshgrid(x, y)


def visible(h, cam, res=RES, max_range=4.0, n=160):
    """Cells whose top is visible from the camera point cam = (x, y, z) (2.5D ray cast, nearest-cell lookup)."""
    ny, nx = h.shape
    X, Y = grid(nx * res, ny * res, res)
    cx, cy, cz = cam
    zt = h + 0.01
    vis = np.ones(h.shape, bool)
    for t in np.linspace(0.02, 0.97, n):
        px, py = cx + t * (X - cx), cy + t * (Y - cy)
        ix = np.clip((px / res).astype(int), 0, nx - 1)
        iy = np.clip((py / res).astype(int), 0, ny - 1)
        zr = cz + t * (zt - cz)
        vis &= h[iy, ix] <= zr + 1e-3
    return vis & (np.hypot(X - cx, Y - cy) <= max_range)


def band(mask, cells):
    k = 2 * cells + 1
    return cv2.dilate(mask.astype(np.uint8), np.ones((k, k), np.uint8)).astype(bool)


HALF_W = int(math.ceil(DEFAULTS["window_m"] / 2 / RES))


def ramp(deg, axis="x"):
    X, Y = grid()
    u = X if axis == "x" else Y
    t = math.tan(math.radians(deg))
    h = np.clip(u - 1.0, 0, 1.5) * t
    on = (u > 1.0) & (u < 2.5)
    truth = on if deg > DEFAULTS["limits"]["max_slope_deg"] else np.zeros_like(on)
    kinks = (np.abs(u - 1.0) < RES) | (np.abs(u - 2.5) < RES)
    return h, None, truth, band(kinks, HALF_W + 1)


def ledge(height):
    X, Y = grid()
    h = np.where(X >= 2.0, height, 0.0)
    edge = np.abs(X - 2.0) < RES
    truth = edge if height > DEFAULTS["limits"]["max_step_m"] else np.zeros_like(edge)
    return h, None, truth, band(edge, HALF_W + 1) & ~truth


def box(height, size=0.3, at=(2.0, 1.5)):
    X, Y = grid()
    on = (np.abs(X - at[0]) < size / 2) & (np.abs(Y - at[1]) < size / 2)
    h = np.where(on, height, 0.0)
    truth = on if height > DEFAULTS["limits"]["max_step_m"] else np.zeros_like(on)
    return h, None, truth, band(on, 2) & ~on


def hole(depth=0.2, diam=0.4, at=(2.0, 1.5), occluded=False):
    X, Y = grid()
    on = np.hypot(X - at[0], Y - at[1]) < diam / 2
    h = np.where(on, -depth, 0.0)
    seen = visible(h, (at[0] - 1.5, at[1], 0.25)) if occluded else None
    if seen is not None:
        seen |= np.hypot(X - at[0], Y - at[1]) > 2.0         # the rover saw the rest of the floor on its way
    return h, seen, on.copy(), band(on, 2) & ~on


def gravel(rms, corr_cells=1.5, seed=1, clip=None):
    rng = np.random.default_rng(seed)
    X, Y = grid()
    n = rng.normal(0, 1, X.shape).astype(np.float32)
    n = cv2.GaussianBlur(n, (0, 0), corr_cells)
    n *= rms / n.std()
    if clip:
        n = np.clip(n, -clip, clip)                           # stones / dips no taller than this
    on = (np.abs(X - 2.0) < 0.75) & (np.abs(Y - 1.5) < 0.75)
    h = np.where(on, n, 0.0)
    truth = on if rms > DEFAULTS["limits"]["max_roughness_m"] else np.zeros_like(on)
    edge = on & ~cv2.erode(on.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    return h, None, truth, band(edge, HALF_W + 1)


def dunes(amp=0.08, wl=2.0):
    X, Y = grid()
    h = amp * np.sin(2 * math.pi * X / wl)
    return h, None, np.zeros(X.shape, bool), np.zeros(X.shape, bool)


def unknown_patches():
    X, Y = grid()
    h = np.zeros(X.shape)
    seen = ~(((np.abs(X - 1.0) < 0.3) & (np.abs(Y - 1.0) < 0.3)) | ((np.abs(X - 3.0) < 0.5) & (np.abs(Y - 2.0) < 0.2)))
    return h, seen, np.zeros(X.shape, bool), np.zeros(X.shape, bool)


def ledge_down(height=0.15):
    """A drop-off seen from the high side: the foot of the ledge is in the occlusion shadow. Truth: the first low cells (where a
    wheel falls); the rest of the hidden foot is unobservable (don't care), as is the band around the edge."""
    X, Y = grid()
    h = np.where(X >= 2.0, -height, 0.0)
    seen = visible(h, (0.5, 1.5, 0.25))
    edge = np.abs(X - 2.0) < RES
    truth = (X > 2.0) & (X < 2.0 + RES)
    return h, seen, truth, (band(edge, HALF_W + 1) | ~seen) & ~truth


def terrains():
    out = {}
    for d in (5, 10, 15, 20, 25):
        out[f"ramp_{d}"] = ramp(d)
    out["side_ramp_15"] = ramp(15, axis="y")
    for s in (0.03, 0.08, 0.15):
        out[f"step_{int(s * 100)}cm"] = ledge(s)
    out["ledge_down_15cm"] = ledge_down(0.15)
    for b in (0.06, 0.15, 0.30):
        out[f"box_{int(b * 100)}cm"] = box(b)
    out["hole_20cm"] = hole()
    out["hole_20cm_occluded"] = hole(occluded=True)
    out["gravel_fine"] = gravel(0.008)
    out["gravel_rough"] = gravel(0.015, clip=0.02)         # peak-to-valley <= 4 cm (< max_step 5 cm + noise margin): soft cost
    out["rock_field"] = gravel(0.045)
    out["dunes_8cm"] = dunes()
    out["unknown_patches"] = unknown_patches()
    return out


def run(name, terr, noise=0.005, seed=0, **kw):
    h, seen, truth, dc = terr
    rng = np.random.default_rng(seed)
    hn = np.asarray(h, np.float32) + rng.normal(0, noise, np.shape(h)).astype(np.float32) if noise else np.asarray(h, np.float32)
    em = FakeElevation(hn, seen, std=max(noise, 1e-3))
    t = Traversability({})
    t.update(em, **kw)
    return t, em


def score(t, truth, dc):
    m = ~dc
    tp = int((t.lethal & truth & m).sum())
    fp = int((t.lethal & ~truth & m).sum())
    fn = int((~t.lethal & truth & m).sum())
    return tp, fp, fn


def table(noise=0.005):
    rows = []
    for name, terr in terrains().items():
        t, _ = run(name, terr, noise)
        tp, fp, fn = score(t, terr[2], terr[3])
        rows.append((name, tp, fp, fn, t.summary()))
    return rows


class GateTests(unittest.TestCase):
    def test_precision_recall_over_all_terrains(self):
        """Gate: lethal precision >= 0.9 and recall >= 0.95 over every terrain and 5 noise seeds. The rock field is scored at cell
        level for the record but gated on the planner's inflated mask: its lethal cells are the rocks / pits / edges themselves,
        the valleys between them are not hazards on their own (hazard semantics)."""
        agg = {"all_terrains": [0, 0, 0], "without_rock_field": [0, 0, 0]}
        per = {}
        for seed in range(5):
            for name, terr in terrains().items():
                t, _ = run(name, terr, seed=seed)
                tp, fp, fn = score(t, terr[2], terr[3])
                r = per.setdefault(name, [0, 0, 0])
                for i, v in enumerate((tp, fp, fn)):
                    r[i] += v
                    agg["all_terrains"][i] += v
                    if name != "rock_field":
                        agg["without_rock_field"][i] += v
                if name == "rock_field":
                    core = terr[2] & ~terr[3]
                    self.assertTrue(inflate(t.lethal)[core].all())
        lines = [f"{n:22s} tp {r[0]:5d} fp {r[1]:5d} fn {r[2]:5d}" for n, r in per.items()]
        for k, (tp, fp, fn) in agg.items():
            lines.append(f"{k:22s} precision {tp / max(tp + fp, 1):.3f} recall {tp / max(tp + fn, 1):.3f}")
        print("\n" + "\n".join(lines))
        tp, fp, fn = agg["without_rock_field"]
        self.assertGreaterEqual(tp / max(tp + fp, 1), 0.9)
        self.assertGreaterEqual(tp / max(tp + fn, 1), 0.95)

    def test_ramps_under_the_limit_are_not_lethal_anywhere(self):
        for d in (5, 10, 15):
            for seed in range(3):
                t, _ = run("r", ramp(d), seed=seed)
                self.assertEqual(int(t.lethal.sum()), 0, f"ramp {d} deg seed {seed}: {t.summary()}")

    def test_ramps_over_the_limit_are_lethal_slope(self):
        for d in (20, 25):
            h, s, truth, dc = ramp(d)
            t, _ = run("r", (h, s, truth, dc))
            core = truth & ~dc
            self.assertGreater(t.lethal[core].mean(), 0.99)
            self.assertTrue((t.reason[core] == tv.SLOPE).mean() > 0.99)

    def test_measured_slope_matches_the_ramp(self):
        for d in (5, 10, 15, 20, 25):
            h, s, truth, dc = ramp(d)
            t, _ = run("r", (h, s, truth, dc))
            X, Y = grid()
            mid = (X > 1.4) & (X < 2.1)
            self.assertAlmostEqual(float(np.degrees(np.nanmedian(t.slope[mid]))), d, delta=0.5)

    def test_steps(self):
        t, _ = run("s", ledge(0.03))
        self.assertEqual(int(t.lethal.sum()), 0, t.summary())
        for s in (0.08, 0.15):
            h, sn, truth, dc = ledge(s)
            t, _ = run("s", (h, sn, truth, dc))
            self.assertTrue(t.lethal[truth].all())
            self.assertTrue((t.reason[truth] == tv.STEP).all())

    def test_hole_is_lethal_drop_even_when_its_bottom_was_not_seen(self):
        for occ in (False, True):
            h, seen, truth, dc = hole(occluded=occ)
            t, em = run("h", (h, seen, truth, dc))
            self.assertGreater(t.lethal[truth].mean(), 0.95, f"occluded={occ}")
            if occ:
                self.assertTrue((~em.seen & truth).any(), "the test must really hide part of the hole")
                self.assertTrue(t.lethal[~em.seen & truth].all())
                self.assertTrue((t.reason[~em.seen & truth] == tv.DROP).all())

    def test_down_ledge_shadow_is_a_drop(self):
        h, seen, truth, dc = ledge_down()
        self.assertFalse(seen[truth].all(), "the foot of the ledge must be hidden")
        t, _ = run("l", (h, seen, truth, dc))
        X, Y = grid()
        foot = ~seen & (X > 2.0) & (X < 2.2) & (np.abs(Y - 1.5) < 1.0)
        self.assertTrue(foot.any())
        self.assertTrue(t.lethal[foot].all())

    def test_gravel(self):
        for rms in (0.008, 0.015):                               # fine / rough gravel (peak-to-valley <= max_step): soft only
            t, _ = run("g", gravel(rms, clip=0.02))
            self.assertEqual(int(t.lethal.sum()), 0, t.summary())
        h, s, truth, dc = gravel(0.045)                          # rock field: +-10 cm bumps 0.2 m apart
        t, _ = run("g", (h, s, truth, dc))
        core = truth & ~dc
        # the lethal cells are the bumps, steps and pits themselves (hazard semantics); the valleys between them are not lethal
        # on their own, but the planner's inflation by the rover radius closes the whole patch
        self.assertGreater(t.lethal[core].mean(), 0.5)
        self.assertTrue(inflate(t.lethal)[core].all())

    def test_dune_crests_are_not_obstacles(self):
        for seed in range(3):
            t, _ = run("d", dunes(), seed=seed)
            self.assertEqual(int(t.lethal.sum()), 0, t.summary())

    def test_unknown_policies(self):
        h, seen, truth, dc = unknown_patches()
        t, _ = run("u", (h, seen, truth, dc))
        self.assertEqual(int(t.lethal.sum()), 0)
        self.assertTrue((t.reason[~seen] == tv.UNKNOWN).all())
        self.assertTrue((t.cost[~seen] > 0).all())
        t, _ = run("u", (h, seen, truth, dc), limits={"unknown": "lethal"})
        self.assertTrue(t.lethal[~seen].all())
        self.assertFalse(t.lethal[seen].any())
        t, _ = run("u", (h, seen, truth, dc), limits={"unknown": "allowed_near_known", })
        X, Y = grid()
        inner = (np.abs(X - 1.0) < 0.05) & (np.abs(Y - 1.0) < 0.05)       # 0.25 m from known ground: within near_known_m 0.3
        self.assertFalse(t.lethal[inner].any())
        t, _ = run("u", (h, seen, truth, dc), limits={"unknown": "allowed_near_known"})
        t2 = Traversability({"terrain": {"near_known_m": 0.1}})
        em = FakeElevation(np.asarray(h, np.float32), seen)
        t2.update(em, limits={"unknown": "allowed_near_known"})
        self.assertTrue(t2.lethal[inner].all())


def inflate(mask, rad=0.5 * math.hypot(0.5, 0.45) + 0.12):
    """The planner's inflation (lidar_proc.OccupancyGrid.inflated, binary mode): rover half-diagonal + safety margin."""
    k = int(math.ceil(rad / RES))
    return cv2.dilate(mask.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))).astype(bool)


class ShadowTests(unittest.TestCase):
    def test_small_enclosed_unseen_blob_is_a_hole_unless_driven(self):
        X, Y = grid()
        h = np.zeros(X.shape)
        blob = np.hypot(X - 2.0, Y - 1.5) < 0.2                  # 0.13 m2: the size of a hole
        seen = ~blob
        t, _ = run("b", (h, seen, blob, blob))
        self.assertTrue(t.lethal[blob].all())
        self.assertTrue((t.reason[blob] == tv.DROP).all())
        em = FakeElevation(np.asarray(h, np.float32), seen)
        t2 = Traversability({})
        t2.update(em, driven=blob)                               # the rover drove there (e.g. its start spot): not a hole
        self.assertFalse(t2.lethal.any())

    def test_sensor_dropouts_are_not_holes(self):
        rng = np.random.default_rng(3)
        X, Y = grid()
        seen = rng.random(X.shape) > 0.05                        # 5 % single-cell dropouts
        t, _ = run("d", (np.zeros(X.shape), seen, None, None))
        self.assertEqual(int(t.lethal.sum()), 0)

    def test_unseen_gap_across_a_ramp_kink_is_not_a_drop(self):
        for d in (10, 15):
            h, _, _, _ = ramp(d)
            X, Y = grid()
            seen = ~((X > 0.7) & (X < 1.3))                       # the kink at x = 1.0 hidden in a 0.6 m gap
            t, _ = run("k", (h, seen, None, None))
            self.assertEqual(int(t.lethal.sum()), 0, f"{d} deg: {t.summary()}")

    def test_unexplored_ground_is_not_a_hole(self):
        X, Y = grid()
        seen = X < 2.0                                           # the far half never seen: touches the map border
        t, _ = run("u", (np.zeros(X.shape), seen, None, None))
        self.assertEqual(int(t.lethal.sum()), 0)


class SupersetTests(unittest.TestCase):
    def test_lethal_covers_the_old_depth_band_on_flat_ground(self):
        """Old 2D depth: a point 0.06..0.5 m above the flat floor is an obstacle. Terrain lethal must contain every such cell for
        the objects the arena has (narrower than ground_win_m), and its inflated set must contain them for wider ones."""
        lo, hi = 0.06, 0.5
        for hh in (0.06, 0.08, 0.15, 0.3, 0.5):
            for size in (0.1, 0.2, 0.3, 0.45):
                for seed in range(2):
                    h, s, truth, dc = box(hh, size)
                    t, _ = run("b", (h, s, truth, dc), seed=seed)
                    old = (h >= lo) & (h <= hi)
                    miss = old & ~t.lethal
                    self.assertFalse(miss.any(), f"box {hh} m x {size} m: {int(miss.sum())} old-band cells not lethal")
        # wider than the ground window: edges lethal, the interior is inside the planner's inflation
        h, s, truth, dc = box(0.15, 0.8)
        t, _ = run("b", (h, s, truth, dc))
        infl = inflate(t.lethal)
        self.assertFalse((((h >= lo) & (h <= hi)) & ~infl).any())


class SlopeAlongTests(unittest.TestCase):
    def test_side_slope_is_heading_dependent_and_not_lethal(self):
        h, s, truth, dc = ramp(15, axis="y")                 # rises along +y
        t, _ = run("s", (h, s, truth, dc))
        X, Y = grid()
        mid = (Y > 1.4) & (Y < 2.1)
        self.assertFalse(t.lethal.any())
        self.assertTrue((t.reason[mid] == tv.SIDE_SLOPE).mean() > 0.95)
        iy, ix = np.nonzero(mid)
        p, r = t.slope_along(0.0, ix, iy)                    # driving +x: across the slope; left (+y) side is UP
        self.assertAlmostEqual(float(np.degrees(np.median(r))), 15.0, delta=0.7)
        self.assertLess(abs(float(np.degrees(np.median(p)))), 0.7)
        p, r = t.slope_along(math.pi / 2, ix, iy)            # driving +y: straight up
        self.assertAlmostEqual(float(np.degrees(np.median(p))), 15.0, delta=0.7)
        self.assertFalse(t.heading_ok(0.0, ix, iy).any())    # roll 15 > max_side_slope 12
        self.assertTrue(t.heading_ok(math.pi / 2, ix, iy).all())
        self.assertTrue(t.heading_ok(-math.pi / 2, ix, iy).all())   # straight down: pitch -15, |.| <= 18


class RiskTests(unittest.TestCase):
    def test_risk_scales_soft_costs_only(self):
        h, s, truth, dc = box(0.15)
        X, Y = grid()
        hh = np.where(X > 2.6, (X - 2.6) * math.tan(math.radians(10)), h)
        terr = (hh, s, truth, dc)
        t0, _ = run("r", terr, risk=0.0)
        t1, _ = run("r", terr, risk=1.0)
        np.testing.assert_array_equal(t0.lethal, t1.lethal)
        soft = ~t0.lethal & (t0.cost > 0.05)
        self.assertTrue(soft.any())
        self.assertTrue((t1.cost[soft] < t0.cost[soft]).all())
        self.assertTrue((t1.cost[t1.lethal] == 1.0).all())
        self.assertTrue((t0.cost[~t0.lethal] < 1.0).all())

    def test_cache_and_rev(self):
        t, em = run("c", box(0.15))
        r = t.rev
        self.assertFalse(t.update(em))
        self.assertEqual(t.rev, r)
        em.rev += 1
        self.assertTrue(t.update(em))
        self.assertTrue(t.update(em, risk=0.9))
        self.assertEqual(t.rev, r + 2)

    def test_explain_and_summary(self):
        t, _ = run("e", box(0.15))
        e = t.explain(2.0, 1.5)
        self.assertTrue(e["lethal"])
        self.assertIn(e["reason"], ("obstacle", "step"))
        self.assertIsNone(t.explain(-5, -5))
        self.assertEqual(set(REASONS.values()) <= set(t.summary()), True)


class DeriveTests(unittest.TestCase):
    def test_defaults_match_the_rover_geometry(self):
        from autonomy.config import load_config
        cfg = load_config()
        if cfg.get("profile") != "hardware":
            self.skipTest("hardware profile not active")
        lim, why = tv.derive_limits(cfg)
        for k in ("max_slope_deg", "max_side_slope_deg", "max_step_m", "max_drop_m"):
            self.assertAlmostEqual(lim[k], DEFAULTS["limits"][k], places=3, msg=f"{k}: {why}")
        self.assertLess(DEFAULTS["limits"]["max_step_m"], cfg["depth"]["obstacle_min_h"])


class SpeedTests(unittest.TestCase):
    def test_full_arena_update_is_fast(self):
        rng = np.random.default_rng(0)
        for (w, hh) in ((9.0, 5.0), (10.0, 6.0)):
            X, Y = grid(w, hh)
            h = 0.05 * np.sin(X) * np.cos(Y) + rng.normal(0, 0.005, X.shape)
            h[(np.abs(X - 3) < 0.2) & (np.abs(Y - 2) < 0.2)] += 0.2
            seen = rng.random(X.shape) > 0.2
            em = FakeElevation(h, seen)
            t = Traversability({})
            ms = []
            for i in range(15):
                em.rev += 1
                t0 = time.perf_counter()
                t.update(em)
                ms.append((time.perf_counter() - t0) * 1000)
            ms = sorted(ms[3:])
            print(f"\nupdate {X.shape[1]}x{X.shape[0]}: median {ms[len(ms) // 2]:.1f} ms, max {ms[-1]:.1f} ms")
            self.assertLess(ms[len(ms) // 2], 20.0)


if __name__ == "__main__":
    unittest.main()
