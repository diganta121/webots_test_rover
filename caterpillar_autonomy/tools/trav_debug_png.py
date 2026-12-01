"""Render the synthetic traversability terrains of tests/test_traversability.py as PNGs (height, reason, cost, truth vs lethal).

  python tools/trav_debug_png.py [--out trav_png] [--only ramp_20,hole_20cm_occluded] [--noise 0.005] [--risk 0.3]

One PNG per terrain + an overview of all lethal masks. Offline tool (matplotlib)."""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402

from tests import test_traversability as T  # noqa: E402
from autonomy.terrain.traversability import REASONS  # noqa: E402

# reason colours: ok, slope, side_slope, step, rough, drop, unknown, obstacle
REASON_COLORS = ["#e8e8e8", "#e6a23c", "#f3d27a", "#c0392b", "#8e44ad", "#1f4e9c", "#9e9e9e", "#111111"]


def render(name, terr, out, noise, risk):
    t, em = T.run(name, terr, noise, risk=risk)
    h, seen, truth, dc = terr
    ext = [0, em.nx * em.res, 0, em.ny * em.res]
    fig, ax = plt.subplots(2, 2, figsize=(11, 8))
    hv = np.where(em.seen, em.h, np.nan)
    im = ax[0, 0].imshow(hv, origin="lower", extent=ext, cmap="terrain")
    fig.colorbar(im, ax=ax[0, 0], label="height (m)")
    ax[0, 0].set_title(f"{name}: height (grey = unseen)")
    ax[0, 0].set_facecolor("#bbbbbb")
    cmap = ListedColormap(REASON_COLORS)
    r = t.reason.astype(float)
    ax[0, 1].imshow(r, origin="lower", extent=ext, cmap=cmap, vmin=-0.5, vmax=7.5, interpolation="nearest")
    lm = np.ma.masked_where(~t.lethal, np.ones_like(r))
    ax[0, 1].contour(t.lethal.astype(float), levels=[0.5], colors="red", linewidths=0.8, extent=ext, origin="lower")
    ax[0, 1].set_title("reason (red outline = lethal)")
    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c in REASON_COLORS]
    ax[0, 1].legend(handles, list(REASONS.values()), loc="upper left", fontsize=7, ncol=2)
    im = ax[1, 0].imshow(t.cost, origin="lower", extent=ext, cmap="magma_r", vmin=0, vmax=1)
    fig.colorbar(im, ax=ax[1, 0], label="cost")
    ax[1, 0].set_title(f"cost (risk {t.risk})")
    # truth vs lethal: green TP, red FP, blue FN, grey dc
    cmp = np.zeros(h.shape + (3,))
    cmp[:] = 0.95
    cmp[dc] = (0.75, 0.75, 0.75)
    m = ~dc
    cmp[t.lethal & truth & m] = (0.1, 0.7, 0.2)
    cmp[t.lethal & ~truth & m] = (0.9, 0.1, 0.1)
    cmp[~t.lethal & truth & m] = (0.1, 0.2, 0.9)
    ax[1, 1].imshow(cmp, origin="lower", extent=ext, interpolation="nearest")
    tp, fp, fn = T.score(t, truth, dc)
    ax[1, 1].set_title(f"truth: green TP {tp}, red FP {fp}, blue FN {fn}, grey don't care")
    for a in ax.flat:
        a.set_xlabel("x (m)")
        a.set_ylabel("y (m)")
    fig.suptitle(f"{name}  update {t.ms:.1f} ms  slope median {np.degrees(np.nanmedian(t.slope)):.1f} deg")
    fig.tight_layout()
    p = os.path.join(out, f"trav_{name}.png")
    fig.savefig(p, dpi=80)
    plt.close(fig)
    return p, t


def overview(results, out):
    n = len(results)
    cols = 5
    rows = (n + cols - 1) // cols
    fig, ax = plt.subplots(rows, cols, figsize=(3.2 * cols, 2.6 * rows))
    cmap = ListedColormap(REASON_COLORS)
    for a in ax.flat:
        a.axis("off")
    for a, (name, t) in zip(ax.flat, results):
        a.imshow(t.reason, origin="lower", cmap=cmap, vmin=-0.5, vmax=7.5, interpolation="nearest")
        a.contour(t.lethal.astype(float), levels=[0.5], colors="red", linewidths=0.6)
        a.set_title(name, fontsize=8)
    fig.tight_layout()
    p = os.path.join(out, "trav_overview.png")
    fig.savefig(p, dpi=70)
    plt.close(fig)
    return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="trav_png")
    ap.add_argument("--only", default="")
    ap.add_argument("--noise", type=float, default=0.005)
    ap.add_argument("--risk", type=float, default=0.3)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    res = []
    only = [s for s in a.only.split(",") if s]
    for name, terr in T.terrains().items():
        if only and name not in only:
            continue
        p, t = render(name, terr, a.out, a.noise, a.risk)
        res.append((name, t))
        print(p)
    print(overview(res, a.out))


if __name__ == "__main__":
    main()
