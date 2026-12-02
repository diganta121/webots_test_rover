"""Render the terrain planner's routes over the cost map (PLN-01 / PLN-02 debug pictures) and measure its speed.

    python tools/plan_debug_png.py                 # every scene of tests/terrain_scenes.py -> data_v7/plan_debug/plan_<scene>.png
    python tools/plan_debug_png.py --scene ridge_15 --risk 0.0 --w 4
    python tools/plan_debug_png.py --bench 200     # plan time over 200 random routes on the merged scene (p50 / p95 / max)
    python tools/plan_debug_png.py --arcs          # the arc planner's fan on the arc test terrains -> data_v7/plan_debug/arcs_*.png

Left panel: soft cost (0..1, dark = cheap), lethal terrain red, the blocked set (inflation) grey, height contours every 5 cm, the
route cyan (start green, goal yellow), the relaxed route of a failed plan dashed. Right panel: how many of the 8 step directions the
heading check allows per cell (8 = any heading; a side slope between the limits shows 2-6: head-on only)."""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np  # noqa: E402

import tests  # noqa: F401,E402  (temp config / data dirs: this tool never writes the owner's settings)
from autonomy.lidar_proc import astar  # noqa: E402
from autonomy.terrain.planner import TerrainPlanner  # noqa: E402
from tests import terrain_scenes as ts  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "data_v7", "plan_debug")


def merged_scene():
    fn = ts.add(ts.cone(2.0, 1.2, 0.8, 25.0), ts.side_strip(3.6, 4.6, 15.0), ts.plateau(7.5, 1.5, 0.6, 0.3),
                ts.rough_patch(5.0, 2.0, 0.8, 0.8), ts.basin_with_ramp(5.0, 2.0, 0.6, 0.2, 1.2, 10.0))
    return fn, (0.5, 0.5), (8.5, 4.5)


def render(name, scene, risk=0.3, w=None, out=OUT):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    cfg, grid, trav, emap, s, g = ts.build(scene, risk=risk)
    if w is not None:
        cfg["terrain"] = dict(cfg.get("terrain") or {}, w_terrain=w)
    tp = TerrainPlanner(cfg)
    path, cost, why = tp.plan(grid, trav, None, s, g)
    lay = tp.layers(grid, trav, None)
    ext = (grid.ox, grid.ox + grid.nx * grid.res, grid.oy, grid.oy + grid.ny * grid.res)
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.4))
    a = ax[0]
    a.imshow(lay["soft"], origin="lower", extent=ext, cmap="magma", vmin=0, vmax=1)
    blocked = grid.inflated() | (lay["block"] if lay["block"] is not None else False)
    ov = np.zeros(blocked.shape + (4,))
    ov[blocked] = (0.6, 0.6, 0.6, 0.45)
    ov[lay["lethal"]] = (1.0, 0.1, 0.1, 0.9)
    a.imshow(ov, origin="lower", extent=ext)
    X, Y = ts.xy(grid)
    h = np.asarray(emap.h)
    lv = np.arange(np.floor(np.nanmin(h) / 0.05) * 0.05, np.nanmax(h) + 0.05, 0.05)
    if len(lv) > 1:
        a.contour(X, Y, h, levels=lv, colors="white", linewidths=0.4, alpha=0.6)
    if path:
        P = np.array(path)
        a.plot(P[:, 0], P[:, 1], "-o", color="cyan", lw=2, ms=3)
    else:
        rel = astar(grid if not grid.terrain.any() else _no_terrain(grid), s, g)
        if rel:
            R = np.array(rel)
            a.plot(R[:, 0], R[:, 1], "--", color="cyan", lw=1.2)
    a.plot(*s, "o", color="lime", ms=9)
    a.plot(*g, "*", color="yellow", ms=14, mec="k")
    a.set_title(f"{name}  risk {risk}  w {tp.cfg['terrain'].get('w_terrain', 'def') if 'terrain' in tp.cfg else 'def'}\n"
                f"cost {cost:.2f}  {tp.last['ms']:.0f} ms  {why or 'ok'}", fontsize=9)
    a.set_aspect("equal")
    b = ax[1]
    if lay["step_ok"] is not None:
        nd = lay["step_ok"].sum(axis=0)
        im = b.imshow(nd, origin="lower", extent=ext, cmap="viridis", vmin=0, vmax=8)
        fig.colorbar(im, ax=b, fraction=0.03, label="allowed step directions")
    if path:
        b.plot(P[:, 0], P[:, 1], "-", color="w", lw=1.5)
    b.set_title("heading check: allowed directions per cell (8 = all)", fontsize=9)
    b.set_aspect("equal")
    fig.tight_layout()
    os.makedirs(out, exist_ok=True)
    fn = os.path.join(out, f"plan_{name}.png")
    fig.savefig(fn, dpi=70)
    plt.close(fig)
    return fn, path, cost, why, tp.last


def _no_terrain(grid):
    import copy
    g0 = copy.copy(grid)
    g0.terrain = np.zeros_like(grid.terrain)
    g0._inflated = None
    g0._field = None
    return g0


def bench(n):
    from tests.test_terrain_planner import no_power_throttling
    thr = no_power_throttling()
    cfg, grid, trav, emap, s, g = ts.build(merged_scene())
    tp = TerrainPlanner(cfg)
    tp.plan(grid, trav, None, s, g)
    free = np.argwhere(~grid.inflated() & ~tp.layers(grid, trav, None)["lethal"])
    rng = np.random.default_rng(11)
    ms, ex, fails = [], [], 0
    for _ in range(n):
        a, b = free[rng.integers(len(free))], free[rng.integers(len(free))]
        st, gl = grid.cell_to_world(a[1], a[0]), grid.cell_to_world(b[1], b[0])
        t0 = time.perf_counter()
        path, cost, why = tp.plan(grid, trav, None, st, gl)
        ms.append((time.perf_counter() - t0) * 1e3)
        ex.append(tp.last["expanded"])
        fails += not path
    p50, p95 = np.percentile(ms, [50, 95])
    print(f"plan over {n} random routes (200 x 120 cells, merged scene): p50 {p50:.1f} ms  p95 {p95:.1f} ms  max {max(ms):.1f} ms  "
          f"expanded p95 {np.percentile(ex, 95):.0f}  unreachable {fails}  (power throttling off: {thr})")
    plain = []
    for _ in range(n // 4):
        a, b = free[rng.integers(len(free))], free[rng.integers(len(free))]
        st, gl = grid.cell_to_world(a[1], a[0]), grid.cell_to_world(b[1], b[0])
        t0 = time.perf_counter()
        astar(grid, st, gl)
        plain.append((time.perf_counter() - t0) * 1e3)
    print(f"plain astar (same grid, potential mode, no terrain cost): p50 {np.percentile(plain, 50):.1f} ms  p95 {np.percentile(plain, 95):.1f} ms")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=None)
    ap.add_argument("--risk", type=float, default=0.3)
    ap.add_argument("--w", type=float, default=None)
    ap.add_argument("--bench", type=int, default=0)
    ap.add_argument("--arcs", action="store_true")
    ap.add_argument("--out", default=OUT)
    a = ap.parse_args()
    if a.bench:
        bench(a.bench)
        return
    if a.arcs:
        from tests.test_arc_planner import render_all
        for fn in render_all(a.out):
            print(fn)
        return
    scenes = dict(ts.SCENES, merged=merged_scene())
    names = [a.scene] if a.scene else list(scenes)
    for nm in names:
        fn, path, cost, why, last = render(nm, scenes[nm], a.risk, a.w, a.out)
        print(f"{fn}  n={len(path)}  cost={cost:.2f}  {last['ms']} ms  {why or 'ok'}")
    if not a.scene:
        for r in (0.0, 1.0):
            fn, path, cost, why, last = render(f"rough_risk{r:g}", scenes["rough"], r, None, a.out)
            print(f"{fn}  n={len(path)}  cost={cost:.2f}  {why or 'ok'}")


if __name__ == "__main__":
    main()
