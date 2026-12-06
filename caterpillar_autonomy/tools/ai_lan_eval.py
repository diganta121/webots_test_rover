#!/usr/bin/env python3
"""Measure the VLM hint path: latency (p50 / p95), GPU memory and hint quality on labelled simulator scenes. See AI_LAN.md.

    python tools/ai_lan_eval.py --url http://127.0.0.1:8771 --n 12 --out ai_results/lan_eval_<model>.json
    python tools/ai_lan_eval.py --save-scenes data_ai/lan_scenes           # only write the scene images + truth

Scenes (autonomy/sim KinSim camera, SYNTHETIC: flat-shaded floor, the tag is a texture warped onto a plane, rocks are DRAWN grey cylinders,
the walls are not drawn; far more simple than the real arena, so this is a plumbing / sanity measurement, not a field accuracy):
  * marker task: tag 1 in the field of view, 1.5 .. 3.5 m away, bearing -25 .. +25 deg (truth: visible yes)  vs  the same poses facing away (no)
  * hazard task: a rock drawn ahead in the lower middle (truth: not free) vs none (free)
Every question goes through the real HTTP path (POST /hint) so the numbers include JPEG, base64, loopback and the server queue.
"""
import argparse
import base64
import json
import math
import os
import subprocess
import sys
import time
import urllib.request

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def scenes(n, seed=0):
    import cv2
    from autonomy.config import load_config
    from autonomy.sim.kinsim import SimIO
    from tests.harness import test_overrides, front_of_cfg
    rng = np.random.default_rng(seed)
    cfg0 = load_config(profile="webots", stage=1)
    out = []
    for i in range(n):
        dist = float(rng.uniform(1.5, 3.5))
        off = float(rng.uniform(-0.8, 0.8))
        yaw_err = float(math.radians(rng.uniform(-20, 20)))
        for facing in (True, False):
            st = front_of_cfg(1, dist, off, yaw_err)
            if not facing:
                st = dict(st, yaw=st["yaw"] + math.pi)
            ov = test_overrides(st)
            ov["sim"].update(floor_texture=True)
            cfg = load_config(profile="webots", stage=1, overrides=ov)
            io = SimIO(cfg, seed=i, start=st)
            gray = io.sim.render_camera()
            img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            cam = io.sim.cam
            m = cfg["markers"][1]
            s = io.sim
            b = math.atan2(math.sin(math.atan2(m["y"] - s.y, m["x"] - s.x) - s.yaw), math.cos(math.atan2(m["y"] - s.y, m["x"] - s.x) - s.yaw))
            vis = bool(abs(b) < cam.hfov / 2 - math.radians(3) and facing)
            out.append(dict(name=f"m{i:02d}{'a' if facing else 'b'}", img=img, tag_visible=vis, bearing_deg=round(math.degrees(b), 1),
                            range_m=round(math.hypot(m["x"] - s.x, m["y"] - s.y), 2), hfov_deg=math.degrees(cam.hfov)))
    return out


def draw_rock(img, rng):
    """A grey cylinder in the lower middle of the frame (a rock ahead). Returns the new image."""
    import cv2
    h, w = img.shape[:2]
    out = img.copy()
    cx = int(w * rng.uniform(0.4, 0.6))
    base = int(h * rng.uniform(0.80, 0.92))
    rw = int(w * rng.uniform(0.12, 0.2))
    rh = int(h * rng.uniform(0.18, 0.28))
    cv2.rectangle(out, (cx - rw, base - rh), (cx + rw, base), (105, 105, 105), -1)
    cv2.ellipse(out, (cx, base), (rw, rw // 3), 0, 0, 180, (95, 95, 95), -1)
    cv2.ellipse(out, (cx, base - rh), (rw, rw // 3), 0, 0, 360, (150, 150, 150), -1)
    return out


def jpeg_b64(img, q=85):
    import cv2
    return base64.b64encode(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])[1].tobytes()).decode()


def ask(url, task, img, hfov, timeout=120.0):
    body = json.dumps(dict(task=task, image_b64=jpeg_b64(img), hfov_deg=hfov)).encode()
    t0 = time.perf_counter()
    r = urllib.request.Request(url + "/hint", data=body, headers={"Content-Type": "application/json"})
    d = json.loads(urllib.request.urlopen(r, timeout=timeout).read())
    d["wall_ms"] = (time.perf_counter() - t0) * 1000.0
    return d


def gpu_mem_mib():
    try:
        o = subprocess.check_output(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"], timeout=5).decode().split()
        return int(o[0])
    except Exception:
        return None


def pct(v, p):
    v = sorted(v)
    return round(v[min(len(v) - 1, int(len(v) * p))], 1) if v else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="http://127.0.0.1:8771")
    ap.add_argument("--n", type=int, default=12, help="poses (each gives one tag-facing and one tag-away scene)")
    ap.add_argument("--out")
    ap.add_argument("--save-scenes")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    import cv2
    sc = scenes(a.n, a.seed)
    rng = np.random.default_rng(a.seed + 1)
    if a.save_scenes:
        os.makedirs(a.save_scenes, exist_ok=True)
        for s in sc:
            cv2.imwrite(os.path.join(a.save_scenes, s["name"] + ".jpg"), s["img"])
            cv2.imwrite(os.path.join(a.save_scenes, s["name"] + "_rock.jpg"), draw_rock(s["img"], rng))
    if a.out is None and a.save_scenes:
        return
    health = json.loads(urllib.request.urlopen(a.url + "/health", timeout=10).read())
    print("server:", health.get("backend"), "warm", health.get("warm"))
    gpu0 = gpu_mem_mib()
    rows, lat = [], []
    mem = []
    for s in sc:
        d = ask(a.url, "marker", s["img"], s["hfov_deg"])
        h = d.get("hint") or {}
        ok = bool(d.get("ok"))
        right = ok and bool(h.get("seen")) == s["tag_visible"]
        berr = None
        if ok and h.get("seen") and s["tag_visible"] and h.get("bearing_deg") is not None:
            berr = round(abs(h["bearing_deg"] - s["bearing_deg"]), 1)
        rows.append(dict(task="marker", scene=s["name"], truth=s["tag_visible"], answer=h.get("seen"), right=right, bearing_err_deg=berr,
                         range_m=s["range_m"], server_ms=d.get("ms"), wall_ms=round(d["wall_ms"]), error=d.get("error", "")))
        lat.append(d["wall_ms"])
        mem.append(gpu_mem_mib())
        rock = draw_rock(s["img"], rng)
        for tag, im, free in (("free", s["img"], True), ("rock", rock, False)):
            d = ask(a.url, "hazard", im, s["hfov_deg"])
            h = d.get("hint") or {}
            ok = bool(d.get("ok"))
            rows.append(dict(task="hazard", scene=s["name"] + "_" + tag, truth_free=free, answer_free=h.get("free"),
                             right=ok and h.get("free") is free, server_ms=d.get("ms"), wall_ms=round(d["wall_ms"]), error=d.get("error", "")))
            lat.append(d["wall_ms"])
        mem.append(gpu_mem_mib())
        print(f"{s['name']}: tag {rows[-3]['truth']}->{rows[-3]['answer']}  free {rows[-2]['answer_free']} rock {rows[-1]['answer_free']}  "
              f"{rows[-3]['wall_ms']} ms", flush=True)

    def acc(task, key=None):
        r = [x for x in rows if x["task"] == task and not x["error"]]
        return dict(n=len(r), correct=sum(1 for x in r if x["right"]), errors=sum(1 for x in rows if x["task"] == task and x["error"]))
    mk = [x for x in rows if x["task"] == "marker" and x["truth"] and x["bearing_err_deg"] is not None]
    res = dict(backend=health.get("backend"), url=a.url, scenes=len(sc), questions=len(rows), note="synthetic simulator scenes, loopback or LAN HTTP path",
               latency_wall_ms=dict(p50=pct(lat, 0.5), p95=pct(lat, 0.95), max=round(max(lat)) if lat else None),
               gpu_mib=dict(before=gpu0, during_max=max([m for m in mem if m is not None], default=None)),
               marker=acc("marker"), hazard=acc("hazard"),
               marker_bearing_err_deg_median=round(float(np.median([x["bearing_err_deg"] for x in mk])), 1) if mk else None, rows=rows)
    print(json.dumps({k: v for k, v in res.items() if k != "rows"}, indent=1))
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
