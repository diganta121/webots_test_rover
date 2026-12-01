"""Offline renders of the terrain layer (W2 mapper) to check it by eye, and the speed / accuracy numbers of its gates.

python tools/terrain_debug_png.py                     # synthetic ramp + step + box + hole -> PNGs in --out
python tools/terrain_debug_png.py --bench             # also time cloud / integrate / scan on an 848x480 frame
python tools/terrain_debug_png.py --rec DIR           # a RealSense recording (depth npz per frame), static scene check

PNGs: terrain_scene.png (depth, truth, elevation, error, scan), terrain_gravity.png (one frame of a tilted robot mapped without /
with gravity alignment, side view of the cloud). matplotlib only here (tools), never in the core.
"""
import argparse
import glob
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.terrain import synth  # noqa: E402
from autonomy.terrain.cloud import align_gravity, depth_to_cloud  # noqa: E402
from autonomy.terrain.elevation import ElevationMap  # noqa: E402
from autonomy.terrain.scan import cloud_to_scan  # noqa: E402

MOUNT = dict(x_m=0.35, y_m=0.0, z_m=0.45, pitch_deg=18.0)
NOISE = (0.002, 0.004)


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def frame(scene, x, y, yaw, pitch_up=0.0, roll=0.0, seed=0, w=424, h=240, t=0.0):
    zg = float(scene.height(x, y))
    C, R = synth.camera_pose((x, y, zg), yaw, MOUNT, pitch_up, roll)
    return synth.render_depth(scene, C, R, w, h, noise=NOISE, seed=seed, t=t)


def show_map(ax, m, title, vmin=-0.25, vmax=0.25, cmap="terrain", data=None):
    hh = np.where(m.seen, m.h if data is None else data, np.nan)
    ext = (m.ox, m.ox + m.nx * m.res, m.oy, m.oy + m.ny * m.res)
    ax.set_facecolor("#bbbbbb")
    im = ax.imshow(hh, origin="lower", extent=ext, vmin=vmin, vmax=vmax, cmap=cmap, interpolation="nearest")
    ax.set_title(title, fontsize=9)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    return im


def scene_png(out):
    plt = _plt()
    s = synth.demo_scene()
    m = ElevationMap(None, res=0.05, origin=(-0.5, -2.0), size=(4.5, 4.0))
    poses = [(0.0, 0.0, 0.0), (0.2, 0.1, 0.15), (0.4, -0.1, -0.15), (0.6, 0.0, 0.0)]
    for k, (x, y, yaw) in enumerate(poses):
        fr = frame(s, x, y, yaw, seed=k, t=0.1 * k)
        c = align_gravity(depth_to_cloud(fr, MOUNT, 0.0, (0.3, 4.0), 1), 0.0, 0.0, "synthetic")
        m.integrate(c, (x, y, yaw), 0.02, t=0.1 * k)
    iy, ix = np.nonzero(np.ones((m.ny, m.nx), bool))
    X, Y = m.cell_to_world(np.arange(m.nx), np.arange(m.ny))
    GX, GY = np.meshgrid(X, Y)
    truth = s.height(GX, GY)
    fr0 = frame(s, *poses[-1], seed=9)
    c0 = align_gravity(depth_to_cloud(fr0, MOUNT, 0.0, (0.3, 4.0), 1), 0.0, 0.0, "synthetic")
    sc, free = cloud_to_scan(c0, with_free=True)
    fig, axs = plt.subplots(2, 3, figsize=(15, 9))
    a = axs[0, 0]
    a.imshow(fr0.depth, cmap="turbo", vmin=0, vmax=4)
    a.set_title("synthetic depth (z, m) from the last pose, 424x240, D435 noise", fontsize=9)
    a = axs[0, 1]
    a.set_facecolor("#bbbbbb")
    im = a.imshow(truth, origin="lower", extent=(m.ox, m.ox + m.nx * m.res, m.oy, m.oy + m.ny * m.res), vmin=-0.25, vmax=0.25,
                  cmap="terrain")
    a.set_title("truth: 10 deg ramp (right), 15 cm box, 8 cm step (left), 20 cm hole", fontsize=9)
    fig.colorbar(im, ax=a, fraction=0.04, label="height (m)")
    im = show_map(axs[0, 2], m, f"elevation map, 4 frames (grey = unseen), z0 {m.z0:+.3f}")
    for x, y, yaw in poses:
        axs[0, 2].arrow(x, y, 0.25 * math.cos(yaw), 0.25 * math.sin(yaw), width=0.02, color="k")
    fig.colorbar(im, ax=axs[0, 2], fraction=0.04, label="height (m)")
    err = m.h - truth
    im = show_map(axs[1, 0], m, "error h - truth (edge cells show the step blur)", -0.05, 0.05, "coolwarm", data=err)
    fig.colorbar(im, ax=axs[1, 0], fraction=0.04, label="m")
    near = m.seen & (np.hypot(GX - 0.95, GY) < 2.5)
    q = m.res * 0.45
    sub = np.stack([s.height(GX + aa, GY + bb) for aa in (-q, q) for bb in (-q, q)], 0)
    flat = (sub.max(0) - sub.min(0)) < 0.01
    rms_flat = float(np.sqrt(np.mean(err[near & flat] ** 2)))
    rms_all = float(np.sqrt(np.mean(err[near] ** 2)))
    sd = np.where(m.seen, np.sqrt(np.minimum(m.var, 1.0)), np.nan)
    im = show_map(axs[1, 1], m, "height sigma sqrt(var) (m)", 0.0, 0.03, "viridis", data=sd)
    fig.colorbar(im, ax=axs[1, 1], fraction=0.04)
    # scan in the world frame of the last pose
    x, y, yaw = poses[-1]
    cy_, sy_ = math.cos(yaw), math.sin(yaw)
    w = lambda p: (x + cy_ * p[:, 0] - sy_ * p[:, 1], y + sy_ * p[:, 0] + cy_ * p[:, 1])   # noqa: E731
    show_map(axs[1, 2], m, f"pseudo-scan from the last frame: {len(sc.xy)} hits (red), {len(free)} free ends (blue)")
    if len(free):
        fx, fy = w(free)
        axs[1, 2].scatter(fx, fy, s=6, c="tab:blue")
    if len(sc.xy):
        hx, hy = w(sc.xy)
        axs[1, 2].scatter(hx, hy, s=10, c="red")
    fig.suptitle(f"terrain W2: RMS within 2.5 m {rms_flat * 100:.2f} cm (cells not on a step), {rms_all * 100:.2f} cm all cells", fontsize=11)
    fig.tight_layout()
    p = os.path.join(out, "terrain_scene.png")
    fig.savefig(p, dpi=90)
    plt.close(fig)
    return p, dict(rms_flat_cm=round(rms_flat * 100, 2), rms_all_cm=round(rms_all * 100, 2), hits=len(sc.xy), free=len(free))


def gravity_png(out):
    plt = _plt()
    s = synth.Scene().ramp(1.6, 3.5, -3, 3, 10.0).box(1.0, 1.25, -0.6, -0.3, 0.12)
    pu, ro = math.radians(8), math.radians(5)
    fr = frame(s, 0.0, 0.0, 0.0, pu, ro, seed=1)
    c = depth_to_cloud(fr, MOUNT, 0.0, (0.3, 4.0), 1)
    r, p = synth.imu_attitude(0.0, pu, ro)
    a = align_gravity(c, r, p, "imu")
    raw = align_gravity(c, 0.0, 0.0, "static")                  # what the old flat-floor assumption does
    maps = []
    for cl in (raw, a):
        m = ElevationMap(None, res=0.05, origin=(-0.5, -2.0), size=(4.5, 4.0))
        m.integrate(cl, (0.0, 0.0, 0.0), 0.0, t=0.0)
        maps.append(m)
    fig, axs = plt.subplots(1, 3, figsize=(16, 5))
    show_map(axs[0], maps[0], "robot pitched 8 deg up, rolled 5 deg: NOT aligned (static)")
    im = show_map(axs[1], maps[1], "same frame, gravity-aligned (IMU attitude)")
    fig.colorbar(im, ax=axs[1], fraction=0.04, label="height (m)")
    band = np.abs(c.pts[:, 1]) < 0.15
    axs[2].scatter(raw.pts[band, 0], raw.pts[band, 2], s=1, c="tab:red", label="not aligned")
    axs[2].scatter(a.pts[band, 0], a.pts[band, 2], s=1, c="tab:green", label="aligned")
    xs = np.linspace(0, 4, 200)
    axs[2].plot(xs, s.height(xs, np.zeros_like(xs)), "k--", lw=1, label="truth (y = 0)")
    axs[2].set_xlabel("x forward (m)")
    axs[2].set_ylabel("z (m)")
    axs[2].set_title("side view |y| < 0.15 m: flat floor, then the 10 deg ramp", fontsize=9)
    axs[2].legend(fontsize=8)
    axs[2].set_ylim(-0.6, 0.6)
    fig.tight_layout()
    p = os.path.join(out, "terrain_gravity.png")
    fig.savefig(p, dpi=90)
    plt.close(fig)
    near = np.hypot(a.pts[:, 0], a.pts[:, 1]) < 1.5
    floor = near & (a.pts[:, 0] < 0.95)
    return p, dict(raw_p95_abs_h=round(float(np.percentile(np.abs(raw.pts[floor, 2]), 95)), 3),
                   aligned_median_h=round(float(np.median(a.pts[floor, 2])), 4))


def bench(n=60):
    import cv2
    from autonomy.types import DepthFrame
    s = synth.demo_scene()
    fr = frame(s, 0.0, 0.0, 0.0, w=212, h=120)
    big = DepthFrame(0.0, cv2.resize(fr.depth, (848, 480), interpolation=cv2.INTER_NEAREST), fr.fx * 4, fr.fy * 4, fr.cx * 4 + 1.5,
                     fr.cy * 4 + 1.5)
    m = ElevationMap(None, res=0.05, origin=(-1.0, -3.0), size=(8.0, 6.0))
    res = {}
    for stride, vox in ((1, 0.0), (2, 0.0), (2, 0.03)):
        ts = []
        for _ in range(n):
            t0 = time.perf_counter()
            depth_to_cloud(big, MOUNT, vox, (0.3, 4.0), stride)
            ts.append((time.perf_counter() - t0) * 1e3)
        res[f"cloud_s{stride}_v{vox}"] = (round(float(np.percentile(ts, 50)), 2), round(float(np.percentile(ts, 95)), 2))
    ti, ts_, ta = [], [], []
    for k in range(n):
        t0 = time.perf_counter()
        c = align_gravity(depth_to_cloud(big, MOUNT, 0.0, (0.3, 4.0), 2), 0.02, -0.03, "b")
        t1 = time.perf_counter()
        m.integrate(c, (0.0, 0.0, 0.0), 0.02, t=0.033 * k)
        t2 = time.perf_counter()
        cloud_to_scan(c, with_free=True)
        t3 = time.perf_counter()
        ta.append((t1 - t0) * 1e3)
        ti.append((t2 - t1) * 1e3)
        ts_.append((t3 - t2) * 1e3)
    for name, v in (("cloud+align_s2", ta), ("integrate_s2", ti), ("scan_s2", ts_)):
        res[name] = (round(float(np.percentile(v, 50)), 2), round(float(np.percentile(v, 95)), 2))
    res["points_s2"] = int(len(c.pts))
    return res


def rec_check(d, out, max_frames=200):
    """Static RealSense recording (npz per frame with depth uint16 / float + intrinsics in meta.json): map it with a static pose and
    report the per-cell height spread and the scan hits (a flat static scene must not grow obstacles)."""
    from autonomy.types import DepthFrame
    meta = {}
    mp = os.path.join(d, "meta.json")
    if os.path.exists(mp):
        with open(mp) as f:
            meta = json.load(f)
    files = sorted(glob.glob(os.path.join(d, "*.npz")))[:max_frames]
    if not files:
        return None, {"error": f"no npz frames in {d}"}
    intr = meta.get("depth_intrinsics") or meta.get("intrinsics") or {}
    scale = float(meta.get("depth_scale", 0.001))
    mount = dict(meta.get("mount", MOUNT))
    m = ElevationMap(None, res=0.05, origin=(-1.0, -3.0), size=(7.0, 6.0))
    hist, hits = [], []
    for k, fp in enumerate(files):
        z = np.load(fp, allow_pickle=False)
        dep = z["depth"]
        fx = float(intr.get("fx", z["fx"] if "fx" in z else 0))
        fy = float(intr.get("fy", z["fy"] if "fy" in z else fx))
        cx = float(intr.get("ppx", intr.get("cx", z["cx"] if "cx" in z else dep.shape[1] / 2)))
        cy = float(intr.get("ppy", intr.get("cy", z["cy"] if "cy" in z else dep.shape[0] / 2)))
        t = float(z["t"]) if "t" in z else 0.033 * k
        fr = DepthFrame(t, dep, fx, fy, cx, cy)
        c = depth_to_cloud(fr, mount, 0.0, (0.3, 4.0), 2, depth_scale=scale)
        a = align_gravity(c, 0.0, 0.0, "static")
        m.integrate(a, (0.0, 0.0, 0.0), 0.0, t=t)
        hist.append(m.h.copy())
        hits.append(len(cloud_to_scan(a).xy))
    H = np.stack(hist[len(hist) // 2:], 0)
    sd = np.nanstd(np.where(m.seen, H, np.nan), axis=0)
    return None, dict(frames=len(files), cells=int(m.seen.sum()), cell_std_median_cm=round(float(np.nanmedian(sd)) * 100, 2),
                      scan_hits_median=float(np.median(hits)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "..", "..", "v7data",
                                                  "mapper"))
    ap.add_argument("--bench", action="store_true")
    ap.add_argument("--rec", default="")
    a = ap.parse_args()
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)
    print(scene_png(out))
    print(gravity_png(out))
    if a.bench:
        print(json.dumps(bench(), indent=1))
    if a.rec:
        print(rec_check(a.rec, out))


if __name__ == "__main__":
    main()
