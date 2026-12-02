#!/usr/bin/env python3
"""Run the RGB-D VIO (autonomy/vio.py) over RealSense recordings and report drift + feature statistics.

    python tools/vio_eval.py                                   # every recording under C:/Users/dutta/projects/v7data/rec
    python tools/vio_eval.py --rec C:/.../rec/desk_static_01   # one recording
    python tools/vio_eval.py --set max_width=848 --set zupt_px=0.2 --json out.json
    python tools/vio_eval.py --static                          # the camera did not move: gate |drift| < 1 cm / 60 s

Reader: adapters.rs_recording.RsRecording (branch v7/realsense) when it can be imported, else the files are read directly:
  <rec>/meta.json            intrinsics of the gray / depth image (w, h, fx, fy, cx, cy; nested under any key), depth_scale
  <rec>/*.npz  (or frames/)  one per frame: depth (uint16 or float m), gray | ir | ir1 | ir_left | color (uint8), t (s)
  <rec>/imu.jsonl            one JSON object per line: t, and gyro [x, y, z] rad/s (or gx gy gz / type=='gyro' with xyz)
The D435i gyro axes are the depth optical axes, so the samples go to integrate_gyro as they are (camera frame).

Per recording and per variant (with / without the gyro prior): frames, duration, modes (rgbd / zupt / flow_*), fails, tracked
features and inliers (median), median flow, keyframes, time per frame (p50 / p95), the integrated camera translation and
yaw at the end, the largest excursion, and the drift per 60 s. Nothing is opened on the device (recordings only).
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np  # noqa: E402

from autonomy.vio import RgbdVio, euler_zyx, integrate_gyro  # noqa: E402

REC_ROOT = "C:/Users/dutta/projects/v7data/rec"
GRAY_KEYS = ("gray", "ir", "ir1", "ir_left", "infrared", "color", "rgb", "image")
DEPTH_KEYS = ("depth", "depth_u16", "z16", "depth_m")


# ---------------------------------------------------------------------------- reading
def _find_intr(obj, prefer=("gray", "ir1", "ir", "depth", "color")):
    """(w, h, fx, fy, cx, cy) from a nested meta dict: the first dict that has fx, fy, cx (cy) (preferring the named keys)."""
    def as_intr(d):
        if not isinstance(d, dict):
            return None
        if all(k in d for k in ("fx", "fy", "cx", "cy")):
            w = d.get("w", d.get("width"))
            h = d.get("h", d.get("height"))
            return (int(w) if w else 0, int(h) if h else 0, float(d["fx"]), float(d["fy"]), float(d["cx"]), float(d["cy"]))
        if isinstance(d.get("intr"), (list, tuple)) and len(d["intr"]) >= 6:
            return tuple(float(x) for x in d["intr"][:6])
        return None

    if isinstance(obj, dict):
        for k in prefer:
            for key in (k, k + "_intr", k + "_intrinsics", "intr_" + k):
                if key in obj:
                    r = as_intr(obj[key]) or (tuple(float(x) for x in obj[key][:6]) if isinstance(obj[key], (list, tuple)) and len(obj[key]) >= 6 else None)
                    if r:
                        return r
        r = as_intr(obj)
        if r:
            return r
        for v in obj.values():
            r = _find_intr(v, prefer)
            if r:
                return r
    return None


def _imu_lines(path):
    out = []
    if not os.path.exists(path):
        return out
    with open(path) as f:
        for line in f:
            try:
                o = json.loads(line)
            except ValueError:
                continue
            t = o.get("t", o.get("ts"))
            g = None
            if "gyro" in o and o["gyro"] is not None:
                g = o["gyro"]
            elif all(k in o for k in ("gx", "gy", "gz")):
                g = (o["gx"], o["gy"], o["gz"])
            elif o.get("type") in ("gyro", "g") and all(k in o for k in ("x", "y", "z")):
                g = (o["x"], o["y"], o["z"])
            if t is not None and g is not None:
                out.append((float(t), float(g[0]), float(g[1]), float(g[2])))
    out.sort()
    return out


def read_direct(rec):
    """Yield (t, gray, depth, intr, gyro_samples) from the files of a recording directory."""
    meta = {}
    if os.path.exists(os.path.join(rec, "meta.json")):
        with open(os.path.join(rec, "meta.json")) as f:
            meta = json.load(f)
    scale = float(meta.get("depth_scale", 0.001)) if isinstance(meta, dict) else 0.001
    intr = _find_intr(meta)
    files = sorted(glob.glob(os.path.join(rec, "*.npz")) + glob.glob(os.path.join(rec, "frames", "*.npz")))
    gyro = _imu_lines(os.path.join(rec, "imu.jsonl"))
    for i, fn in enumerate(files):
        z = np.load(fn, allow_pickle=False)
        gk = next((k for k in GRAY_KEYS if k in z.files), None)
        dk = next((k for k in DEPTH_KEYS if k in z.files), None)
        if gk is None or dk is None:
            continue
        depth = z[dk]
        if depth.dtype == np.uint16:
            depth = depth.astype(np.float32) * scale
        t = float(z["t"]) if "t" in z.files else i / 30.0
        fi = intr
        if "intr" in z.files:
            fi = tuple(float(x) for x in z["intr"][:6])
        gray = z[gk]
        if fi is None:                                       # last resort: D435 depth HFOV 87 deg
            w = gray.shape[1]
            f = (w / 2) / math.tan(math.radians(87) / 2)
            fi = (w, gray.shape[0], f, f, w / 2 - 0.5, gray.shape[0] / 2 - 0.5)
        yield t, gray, depth, fi, gyro


def read_rsrecording(rec):
    """Yield the same tuples from adapters.rs_recording.RsRecording (SensorFrames with aux['rs_gray'], depth, imu_batch)."""
    from adapters.rs_recording import RsRecording                     # noqa: WPS433 (optional, on branch v7/realsense)
    gyro = []
    for fr in RsRecording(rec):
        for s in (fr.imu_batch or []):
            if s.gyro is not None:
                gyro.append((float(s.t), float(s.gyro[0]), float(s.gyro[1]), float(s.gyro[2])))
        g = fr.aux.get("rs_gray") if fr.aux else None
        if g is None or fr.depth is None:
            continue
        t, gray, intr = g[0], g[1], tuple(g[2][:6])
        yield t, gray, fr.depth.depth, intr, gyro


def frames_of(rec):
    try:
        import adapters.rs_recording  # noqa: F401
        return read_rsrecording(rec), "RsRecording"
    except Exception:                                                  # not merged yet / different API: read the files
        return read_direct(rec), "files"


# ---------------------------------------------------------------------------- evaluation
def evaluate(rec, vcfg, dcfg, use_gyro=(True, False), max_frames=None):
    gen, how = frames_of(rec)
    vios = {g: RgbdVio({"depth": dcfg, "vio": vcfg}) for g in use_gyro}
    acc = {g: dict(ms=[], n=[], inl=[], flow=[], modes={}, fail=0, kf=0, exc=0.0, yaw_exc=0.0) for g in use_gyro}
    t_first = t_prev = None
    k = 0
    for t, gray, depth, intr, gyro in gen:
        if max_frames and k >= max_frames:
            break
        gR = None
        if t_prev is not None and gyro:
            sel = [s for s in gyro if t_prev - 0.02 <= s[0] <= t + 0.02]
            gR = integrate_gyro(sel, t_prev, t) if sel else None
        for g, v in vios.items():
            r = v.update(gray, depth, intr, t, gR if g else None)
            a = acc[g]
            if t_prev is not None:
                a["ms"].append(r["ms"])
                a["n"].append(r["n"])
                a["inl"].append(r["inliers"])
                a["flow"].append(r["flow_px"])
                a["modes"][r["mode"]] = a["modes"].get(r["mode"], 0) + 1
                a["fail"] += 0 if r["ok"] else 1
                a["kf"] += 1 if r["kf"] else 0
                a["exc"] = max(a["exc"], float(np.linalg.norm(v.T_wc[:3, 3])))
                a["yaw_exc"] = max(a["yaw_exc"], abs(math.degrees(euler_zyx(v.T_wr[:3, :3])[2])))
        if t_first is None:
            t_first = t
        t_prev = t
        k += 1
    dur = (t_prev - t_first) if (t_prev is not None and t_first is not None) else 0.0
    rows = []
    for g, v in vios.items():
        a = acc[g]
        if not a["ms"]:
            continue
        drift = float(np.linalg.norm(v.T_wc[:3, 3]))
        yaw = math.degrees(euler_zyx(v.T_wr[:3, :3])[2])
        rows.append(dict(rec=os.path.basename(rec.rstrip("/\\")), reader=how, gyro=g and bool(gyro), frames=k, duration_s=round(dur, 1),
                         modes=a["modes"], fail=a["fail"], keyframes=a["kf"], tracked_med=int(np.median(a["n"])),
                         inliers_med=int(np.median(a["inl"])), flow_px_med=round(float(np.median(a["flow"])), 3),
                         p50_ms=round(float(np.percentile(a["ms"], 50)), 2), p95_ms=round(float(np.percentile(a["ms"], 95)), 2),
                         drift_cm=round(100 * drift, 3), max_excursion_cm=round(100 * a["exc"], 3),
                         drift_cm_per_60s=round(100 * drift * 60.0 / max(dur, 1e-6), 3) if dur > 0 else None,
                         yaw_deg=round(yaw, 3), max_yaw_deg=round(a["yaw_exc"], 3)))
    return rows


def _parse_set(items):
    out = {}
    for s in items or []:
        k, _, v = s.partition("=")
        try:
            out[k] = json.loads(v)
        except ValueError:
            out[k] = v
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rec", nargs="*", help="recording directories (default: every folder under --root)")
    ap.add_argument("--root", default=REC_ROOT)
    ap.add_argument("--set", action="append", help="vio.<key>=<json value> override, e.g. --set zupt_px=0.2")
    ap.add_argument("--mount", default='{"x_m": 0.0, "y_m": 0.0, "z_m": 0.37, "pitch_deg": 20.0}',
                    help="depth mount JSON (robot-frame output only; the drift numbers use the camera frame)")
    ap.add_argument("--static", action="store_true", help="the camera did not move: check |drift| < 1 cm / 60 s")
    ap.add_argument("--max-frames", type=int)
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    recs = a.rec or sorted(d for d in glob.glob(os.path.join(a.root, "*")) if os.path.isdir(d))
    if not recs:
        print(f"no recordings under {a.root} (written by tools/rs_record.py on branch v7/realsense)")
        return 2
    vcfg, dcfg = _parse_set(a.set), json.loads(a.mount)
    allrows = []
    for rec in recs:
        t0 = time.perf_counter()
        rows = evaluate(rec, vcfg, dcfg, max_frames=a.max_frames)
        for r in rows:
            r["wall_s"] = round(time.perf_counter() - t0, 1)
            if a.static:
                r["static_gate"] = "PASS" if (r["drift_cm_per_60s"] is not None and abs(r["drift_cm_per_60s"]) < 1.0
                                              and r["max_excursion_cm"] < 1.0 * max(1.0, r["duration_s"] / 60.0)) else "FAIL"
            print(json.dumps(r), flush=True)
        if not rows:
            print(json.dumps(dict(rec=rec, error="no usable frames (gray + depth)")))
        allrows += rows
    if a.json:
        with open(a.json, "w") as f:
            json.dump(allrows, f, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
