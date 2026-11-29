#!/usr/bin/env python3
"""Step 1 of PLAN_AI.md: can a local vision-language model tell whether (and where) a marker board is in a Webots camera image?

    python tools/ai_probe.py collect --n 80 --out data_ai/probe      # headless Webots: teleport to random poses, save frames + truth
    python tools/ai_probe.py ask --set data_ai/probe --backend ollama:qwen2.5vl:3b [--limit 40]
    python tools/ai_probe.py report --set data_ai/probe                # table of every answers_*.jsonl in the set

Truth per frame (labels.json): for every marker, whether its FRONT is in the camera field of view, its bearing (deg, + = left)
and range, whether a rock blocks the line of sight, plus whether the classic AprilTag decoder decoded it. A marker counts as
"visible" when it is inside the horizontal FOV (minus 2 deg), closer than 9.5 m, facing the camera (< 75 deg off its normal)
and not blocked.
"""
import argparse
import json
import math
import os
import random
import sys
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))


def _seg_circle(p, q, c, r):
    """Does the segment p-q pass within r of c?"""
    px, py = p
    dx, dy = q[0] - px, q[1] - py
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((c[0] - px) * dx + (c[1] - py) * dy) / L2))
    return math.hypot(px + t * dx - c[0], py + t * dy - c[1]) < r


ROCK_H = 0.18                                                           # tools/make_world.py rock cylinder height


def marker_truth(cfg, pose, hfov):
    x, y, yaw = pose
    cx = x + cfg["camera"].get("x_m", 0.0) * math.cos(yaw)
    cy = y + cfg["camera"].get("x_m", 0.0) * math.sin(yaw)
    rocks = [o for o in cfg["sim"].get("obstacles", []) if o.get("kind", "rock") == "rock"]
    out = {}
    for mid, m in cfg["markers"].items():
        dx, dy = m["x"] - cx, m["y"] - cy
        rng = math.hypot(dx, dy)
        b = math.atan2(dy, dx) - yaw
        b = math.atan2(math.sin(b), math.cos(b))
        back = math.atan2(-dy, -dx) - m["normal_yaw"]                        # direction tag -> camera vs the tag's facing
        facing = abs(math.atan2(math.sin(back), math.cos(back)))
        # a rock hides the tag only if it is taller than the sight line to the tag's bottom edge at the rock's distance
        zc, s = m.get("center_z", 0.45), m.get("size_m", 0.4)
        zcam = cfg["camera"].get("z_m", 0.2)
        blocked = False
        for o in rocks:
            if _seg_circle((cx, cy), (m["x"], m["y"]), (o["x"], o["y"]), o["r"] + 0.02):
                f = min(math.hypot(o["x"] - cx, o["y"] - cy) / max(rng, 1e-6), 1.0)
                blocked = blocked or ROCK_H > zcam + (zc - s / 2 - zcam) * f
        in_fov = abs(b) < hfov / 2 - math.radians(2)
        # both side edges of the black square inside the image (a tag cut by the image edge cannot be decoded)
        ex, ey = -math.sin(m["normal_yaw"]) * s / 2, math.cos(m["normal_yaw"]) * s / 2
        eb = [math.atan2(m["y"] + k * ey - cy, m["x"] + k * ex - cx) - yaw for k in (-1, 1)]
        full = all(abs(math.atan2(math.sin(e), math.cos(e))) < hfov / 2 - math.radians(1) for e in eb) and (zc + s / 2 - zcam) / max(rng, 0.1) < math.tan(0.75 * hfov / 2)
        vis = bool(in_fov and rng < 9.5 and facing < math.radians(75) and not blocked)
        out[int(mid)] = dict(bearing_deg=round(math.degrees(b), 1), range_m=round(rng, 2), facing_deg=round(math.degrees(facing), 1),
                             in_fov=in_fov, blocked=blocked, visible=vis, full_in_view=bool(vis and full))
    return out


def collect(args):
    from webots_calib_check import Webots
    from autonomy.config import load_config
    cfg = load_config(profile="webots", stage=1)
    A = cfg["sim"]["arena"]
    hfov = 1.04                                                          # worlds/lunar_arena.wbt camera rgb fieldOfView
    rocks = cfg["sim"].get("obstacles", [])
    os.makedirs(args.out, exist_ok=True)
    rnd = random.Random(args.seed)
    wb = Webots("probe", port=args.port, stage=1, flat_tags=not args.boards).start()
    labels = []
    try:
        time.sleep(3.0)
        i = 0
        while i < args.n:
            x = rnd.uniform(A["cx"] - A["w"] / 2 + 0.6, A["cx"] + A["w"] / 2 - 0.6)
            y = rnd.uniform(A["cy"] - A["h"] / 2 + 0.6, A["cy"] + A["h"] / 2 - 0.6)
            if any(math.hypot(x - o["x"], y - o["y"]) < o["r"] + 0.8 for o in rocks):
                continue
            if rnd.random() < 0.55:                                      # half the frames aim near a marker (else few positives)
                m = cfg["markers"][rnd.choice(list(cfg["markers"]))]
                yaw = math.atan2(m["y"] - y, m["x"] - x) + math.radians(rnd.uniform(-35, 35))
            else:
                yaw = rnd.uniform(-math.pi, math.pi)
            wb.cmd("teleport", dict(x=x, y=y, yaw=yaw))
            time.sleep(args.settle)
            st = wb.state()
            tr = st.get("truth") or [x, y, yaw]
            png = urllib.request.urlopen(f"http://127.0.0.1:{args.port}/frame_raw.png", timeout=20).read()
            name = f"f{i:03d}.png"
            open(os.path.join(args.out, name), "wb").write(png)
            truth = marker_truth(cfg, tr, hfov)
            decoded = sorted({int(t["id"]) for t in (st.get("tags") or [])})
            labels.append(dict(file=name, pose=[round(v, 3) for v in tr[:3]], markers=truth, decoded=decoded,
                               any_visible=any(v["visible"] for v in truth.values()), any_full=any(v["full_in_view"] for v in truth.values())))
            print(f"{name} pose ({tr[0]:.2f}, {tr[1]:.2f}, {math.degrees(tr[2]):+.0f}) visible "
                  f"{[k for k, v in truth.items() if v['visible']]} decoded {decoded}", flush=True)
            i += 1
    finally:
        wb.stop()
    json.dump(dict(hfov_rad=hfov, image=[640, 480], labels=labels), open(os.path.join(args.out, "labels.json"), "w"), indent=1)
    print(f"{len(labels)} frames, {sum(l['any_visible'] for l in labels)} with a visible marker "
          f"({sum(l['any_full'] for l in labels)} whole tag in view), "
          f"{sum(bool(l['decoded']) for l in labels)} decoded by the tag detector -> {args.out}")


def score(labels, answers, hfov_deg):
    """Accuracy of 'is a marker visible', bearing error of the answers that said yes and were right."""
    by = {a["file"]: a for a in answers}
    tp = fp = tn = fn = 0
    berr, ms, bad = [], [], 0
    for l in labels:
        a = by.get(l["file"])
        if a is None:
            continue
        ms.append(a.get("ms", 0))
        if a.get("error"):
            bad += 1
        said = bool(a.get("seen"))
        truth = l["any_visible"]
        tp += said and truth
        fp += said and not truth
        tn += (not said) and not truth
        fn += (not said) and truth
        if said and truth and a.get("bearing_deg") is not None:
            vis = [v["bearing_deg"] for v in l["markers"].values() if v["visible"]]
            berr.append(min(abs(a["bearing_deg"] - b) for b in vis))
    n = tp + fp + tn + fn
    ms.sort()
    berr.sort()
    return dict(n=n, acc=round((tp + tn) / max(n, 1), 3), tp=tp, fp=fp, tn=tn, fn=fn,
                precision=round(tp / max(tp + fp, 1), 3), recall=round(tp / max(tp + fn, 1), 3),
                bearing_med_deg=round(berr[len(berr) // 2], 1) if berr else None,
                bearing_p90_deg=round(berr[int(len(berr) * 0.9)], 1) if berr else None,
                ms_med=round(ms[len(ms) // 2]) if ms else None, ms_p90=round(ms[int(len(ms) * 0.9)]) if ms else None, errors=bad)


def ask(args):
    import cv2
    from autonomy.ai.backends import make_backend
    from autonomy.ai.prompts import MARKER_BOX_PROMPT, MARKER_HYBRID_PROMPT, MARKER_PROMPT, parse_marker
    meta = json.load(open(os.path.join(args.set, "labels.json")))
    labels = meta["labels"][: args.limit] if args.limit else meta["labels"]
    be = make_backend(args.backend, dict(timeout_s=args.timeout))
    if args.backend.startswith("ollama:"):                   # one VLM in the 6 GB GPU at a time: unload the others first (empty answers otherwise)
        import urllib.request as ur
        try:
            for m in json.loads(ur.urlopen(be.url + "/api/ps", timeout=5).read()).get("models", []):
                if m.get("name") != be.model:
                    ur.urlopen(ur.Request(be.url + "/api/generate", data=json.dumps(dict(model=m["name"], keep_alive=0)).encode()), timeout=30).read()
            be.ask(cv2.imread(os.path.join(args.set, meta["labels"][0]["file"])), "Say OK.")      # load it before timing anything
        except Exception as e:
            print("warm-up:", e)
    print("backend:", be.describe(), flush=True)
    tag = args.backend.replace(":", "_").replace("/", "_") + ("" if args.prompt == "percent" else "_" + args.prompt) + (f"_{args.tag}" if args.tag else "")
    out = open(os.path.join(args.set, f"answers_{tag}.jsonl"), "w")
    answers = []
    W = meta["image"][0]
    for l in labels:
        img = cv2.imread(os.path.join(args.set, l["file"]))
        ans = be.ask(img, dict(box=MARKER_BOX_PROMPT, hybrid=MARKER_HYBRID_PROMPT).get(args.prompt, MARKER_PROMPT), want_json=True)
        sw = be.sent_size(img)[0] if hasattr(be, "sent_size") else img.shape[1]
        p = parse_marker(ans, sw, img.shape[0], math.degrees(meta["hfov_rad"]), be.coords() if hasattr(be, "coords") else "auto")
        rec = dict(file=l["file"], seen=p["seen"], bearing_deg=p["bearing_deg"], box=p["box"], conf=p["conf"], ms=round(ans.ms),
                   error=ans.error, raw=(ans.text or "")[:300], truth=l["any_visible"],
                   truth_bearing=[v["bearing_deg"] for v in l["markers"].values() if v["visible"]])
        answers.append(rec)
        out.write(json.dumps(rec) + "\n")
        out.flush()
        print(f"{l['file']} truth {'Y' if l['any_visible'] else 'n'} {rec['truth_bearing']}  said {'Y' if p['seen'] else 'n'} "
              f"{p['bearing_deg']}  {rec['ms']} ms  {(ans.error or '')[:60]}  {(ans.text or '')[:90]!r}", flush=True)
    s = score(labels, answers, math.degrees(meta["hfov_rad"]))
    print(json.dumps(s))
    return s


def report(args):
    meta = json.load(open(os.path.join(args.set, "labels.json")))
    labels = meta["labels"]
    dec = [dict(file=l["file"], seen=bool(l["decoded"]), bearing_deg=None, ms=0) for l in labels]
    rows = [("AprilTag decoder (classic)", score(labels, dec, 0))]
    for f in sorted(os.listdir(args.set)):
        if f.startswith("answers_") and f.endswith(".jsonl"):
            ans = [json.loads(x) for x in open(os.path.join(args.set, f)) if x.strip()]
            rows.append((f[8:-6], score(labels, ans, 0)))
    print(f"{len(labels)} frames, {sum(l['any_visible'] for l in labels)} with a visible marker")
    print(f"{'model':40s} {'n':>3s} {'acc':>5s} {'prec':>5s} {'rec':>5s} {'TP':>3s} {'FP':>3s} {'FN':>3s} {'bear med/p90':>13s} {'ms med/p90':>11s}")
    for name, s in rows:
        b = f"{s['bearing_med_deg']}/{s['bearing_p90_deg']}" if s["bearing_med_deg"] is not None else "-"
        t = f"{s['ms_med']}/{s['ms_p90']}" if s["ms_med"] else "-"
        print(f"{name:40s} {s['n']:3d} {s['acc']:5.2f} {s['precision']:5.2f} {s['recall']:5.2f} {s['tp']:3d} {s['fp']:3d} {s['fn']:3d} {b:>13s} {t:>11s}")
    return rows


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("collect")
    c.add_argument("--n", type=int, default=80)
    c.add_argument("--out", default=os.path.join(ROOT, "data_ai", "probe"))
    c.add_argument("--seed", type=int, default=1)
    c.add_argument("--port", type=int, default=8793)
    c.add_argument("--settle", type=float, default=1.2)
    c.add_argument("--boards", action="store_true", help="the world's AdvertisingBoards instead of flat tags (make_world.py)")
    a = sub.add_parser("ask")
    a.add_argument("--set", default=os.path.join(ROOT, "data_ai", "probe"))
    a.add_argument("--backend", required=True)
    a.add_argument("--limit", type=int, default=0)
    a.add_argument("--timeout", type=float, default=60.0)
    a.add_argument("--tag", default="")
    a.add_argument("--prompt", choices=("percent", "box", "hybrid"), default="percent")
    r = sub.add_parser("report")
    r.add_argument("--set", default=os.path.join(ROOT, "data_ai", "probe"))
    args = ap.parse_args()
    dict(collect=collect, ask=ask, report=report)[args.cmd](args)


if __name__ == "__main__":
    main()
