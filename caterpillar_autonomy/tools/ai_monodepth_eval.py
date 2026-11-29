#!/usr/bin/env python3
"""Camera-only obstacle ranging with monocular depth, checked against the truth on the probe frames (tools/ai_probe.py collect).

    python tools/ai_monodepth_eval.py --set data_ai/probe [--limit 40] [--save 6]

Truth per image column: a 2D ray from the camera (true pose) against the rocks (cylinders, 0.18 m high), the flat tag plates (0.5 m wide,
tools/make_world.py flat_node) and the arena walls (RectangleArena, 0.1 m high), up to --max-range. Mono: autonomy/ai/monodepth.MonoDepth
(Depth Anything V2 Small, floor-fitted to metric). Reported: per-column detection (obstacle within --near m: hit / miss / false) and the
range error where both see one; ms per frame. --save N writes the first N frames' depth + scan pictures next to the set.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def ray_circle(p, d, c, r):
    fx, fy = p[0] - c[0], p[1] - c[1]
    b = fx * d[0] + fy * d[1]
    q = fx * fx + fy * fy - r * r
    disc = b * b - q
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t > 0 else None


def ray_seg(p, d, a, b):
    ex, ey = b[0] - a[0], b[1] - a[1]
    den = d[0] * ey - d[1] * ex
    if abs(den) < 1e-9:
        return None
    t = ((a[0] - p[0]) * ey - (a[1] - p[1]) * ex) / den
    s = ((a[0] - p[0]) * d[1] - (a[1] - p[1]) * d[0]) / den
    return t if (t > 0 and 0 <= s <= 1) else None


def truth_range(cfg, pose, bearing, max_r):
    x, y, yaw = pose
    a = yaw + bearing
    d = (math.cos(a), math.sin(a))
    ts = []
    for o in cfg["sim"].get("obstacles", []):
        if o.get("kind", "rock") == "rock":
            ts.append(ray_circle((x, y), d, (o["x"], o["y"]), o["r"]))
    for m in cfg["markers"].values():
        w = float(m.get("size_m", 0.4)) * 1.25 / 2
        ex, ey = -math.sin(m["normal_yaw"]) * w, math.cos(m["normal_yaw"]) * w
        ts.append(ray_seg((x, y), d, (m["x"] - ex, m["y"] - ey), (m["x"] + ex, m["y"] + ey)))
    A = cfg["sim"]["arena"]
    x0, x1, y0, y1 = A["cx"] - A["w"] / 2, A["cx"] + A["w"] / 2, A["cy"] - A["h"] / 2, A["cy"] + A["h"] / 2
    for s in (((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))):
        ts.append(ray_seg((x, y), d, *s))
    ts = [t for t in ts if t is not None]
    t = min(ts) if ts else None
    return t if (t is not None and t <= max_r) else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", default=os.path.join(ROOT, "data_ai", "probe"))
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--near", type=float, default=3.0)
    ap.add_argument("--max-range", type=float, default=5.0)
    ap.add_argument("--save", type=int, default=4)
    a = ap.parse_args()
    import cv2
    import tests  # noqa: F401  (temp config dirs: never reads your user_overrides)
    from autonomy.config import load_config
    from autonomy.vision import CameraModel
    from autonomy.ai.monodepth import MonoDepth
    cfg = load_config(profile="webots", stage=1)
    meta = json.load(open(os.path.join(a.set, "labels.json")))
    W, H = meta["image"]
    cam = CameraModel.from_fov(W, H, meta["hfov_rad"])
    md = MonoDepth(dict(max_range_m=a.max_range), cam_height_m=cfg["camera"].get("z_m", 0.2), pitch_deg=cfg["camera"].get("pitch_deg", 0.0))
    labels = meta["labels"][: a.limit] if a.limit else meta["labels"]
    hit = miss = false = tn = 0
    errs, rel, ms = [], [], []
    outdir = os.path.join(a.set, "monodepth")
    os.makedirs(outdir, exist_ok=True)
    for i, l in enumerate(labels):
        img = cv2.imread(os.path.join(a.set, l["file"]))
        t0 = time.perf_counter()
        res = md.process(img, cam)
        ms.append((time.perf_counter() - t0) * 1000)
        if res.get("error"):
            print(l["file"], "error", res["error"])
            continue
        pose = l["pose"]
        for b, r in res["scan"]:
            tr = truth_range(cfg, pose, b, a.max_range)
            tn_ = tr is not None and tr < a.near
            mn = r is not None and r < a.near
            hit += tn_ and mn
            miss += tn_ and not mn
            false += mn and not tn_
            tn += (not tn_) and (not mn)
            if tr is not None and r is not None and tr < a.max_range:
                errs.append(abs(r - tr))
                rel.append(abs(r - tr) / tr)
        if i < a.save:
            d = res["disp"]
            v = ((d - d.min()) / max(d.max() - d.min(), 1e-6) * 255).astype(np.uint8)
            vis = np.hstack([img, cv2.applyColorMap(v, cv2.COLORMAP_INFERNO)])
            top = np.full((240, 2 * W, 3), 255, np.uint8)                   # bird's eye: truth (green) vs mono (red), 50 px / m
            for b, r in res["scan"]:
                tr = truth_range(cfg, pose, b, a.max_range)
                for rr, col in ((tr, (0, 160, 0)), (r, (0, 0, 220))):
                    if rr is not None:
                        cv2.circle(top, (int(W + -math.sin(b) * rr * 50), int(235 - math.cos(b) * rr * 50)), 2, col, -1)
            cv2.imwrite(os.path.join(outdir, l["file"].replace(".png", "_md.jpg")), np.vstack([vis, top]))
        if (i + 1) % 20 == 0:
            print(f"{i + 1} frames ...", flush=True)
    errs.sort()
    rel.sort()
    ms.sort()
    n = hit + miss
    out = dict(frames=len(labels), columns=hit + miss + false + tn, near_m=a.near, hit=hit, miss=miss, false=false,
               recall=round(hit / max(n, 1), 3), precision=round(hit / max(hit + false, 1), 3),
               range_err_med_m=round(errs[len(errs) // 2], 3) if errs else None, range_err_p90_m=round(errs[int(len(errs) * 0.9)], 3) if errs else None,
               rel_err_med=round(rel[len(rel) // 2], 3) if rel else None, ms_med=round(ms[len(ms) // 2], 1), ms_p90=round(ms[int(len(ms) * 0.9)], 1))
    json.dump(out, open(os.path.join(outdir, "result.json"), "w"), indent=1)
    print(json.dumps(out))


if __name__ == "__main__":
    main()
