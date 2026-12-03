#!/usr/bin/env python3
"""The "blind" experiment of PLAN_AI.md: a vision-language model drives the rover in Webots from the CAMERA IMAGE ALONE.

    python tools/ai_drive.py --backend ollama:qwen2.5vl:3b --starts 6 --out data_ai/drive

No map, no pose filter, no tag decoder in the loop: every step the model gets the current camera frame, the goal and its own last
actions, and answers one discrete action (prompts.DRIVE_PROMPT): left / right (30 deg), forward (0.5 m), forward_far (1.5 m), done.
The action is executed with the dashboard's `drive` command (still through the safety supervisor), then the next frame is taken.
Success: the model says "done" within --success-m of ANY marker's front (the stand-off ~1 m), with the marker within 30 deg of
straight ahead. Each run keeps its frames, answers and the truth path (<out>/<run>/), so the errors can be looked at one by one.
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

W_TURN, V_FWD = 0.5, 0.2                    # rad/s, m/s for the executed actions


def wrapa(a):
    return math.atan2(math.sin(a), math.cos(a))


def near_marker(cfg, pose, success_m):
    """(ok, id, distance, bearing_deg) of the best marker: in front of its face and roughly facing it."""
    best = None
    for mid, m in cfg["markers"].items():
        d = math.hypot(pose[0] - m["x"], pose[1] - m["y"])
        face = abs(wrapa(math.atan2(pose[1] - m["y"], pose[0] - m["x"]) - m["normal_yaw"]))
        b = wrapa(math.atan2(m["y"] - pose[1], m["x"] - pose[0]) - pose[2])
        ok = d < success_m and face < math.radians(60) and abs(b) < math.radians(30)
        if best is None or (ok, -d) > (best[0], -best[2]):
            best = (ok, int(mid), round(d, 2), round(math.degrees(b), 1))
    return best


def run(args, k, start, be, cfg, out):
    import cv2
    import numpy as np
    from webots_calib_check import Webots
    from autonomy.ai.prompts import DRIVE_PROMPT, parse_drive
    rd = os.path.join(out, f"run{k:02d}")
    os.makedirs(rd, exist_ok=True)
    wb = Webots(f"drive{k}", port=args.port, stage=1, flat_tags=True, overrides={"mission": {"tour": [1]}})
    rec = dict(run=k, start=start, steps=[], ok=False)
    try:
        wb.start()
        time.sleep(2.0)
        wb.cmd("teleport", dict(x=start[0], y=start[1], yaw=start[2]))
        time.sleep(1.0)
        hist = []
        goal = "drive to the black-and-white AprilTag marker board and stop about 1 metre in front of it, facing it"
        for i in range(args.max_steps):
            st = wb.state()
            png = urllib.request.urlopen(f"http://127.0.0.1:{args.port}/frame_raw.png", timeout=20).read()
            img = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
            cv2.imwrite(os.path.join(rd, f"s{i:02d}.jpg"), img)
            tr = st.get("truth") or [0, 0, 0]
            ans = be.ask(img, DRIVE_PROMPT.format(goal=goal, history=", ".join(hist[-6:]) or "none"), want_json=True)
            p = parse_drive(ans)
            nm = near_marker(cfg, tr, args.success_m)
            step = dict(i=i, t=st.get("t"), truth=[round(v, 3) for v in tr[:3]], action=p["action"], see=p["see"], why=p["why"],
                        ms=round(ans.ms), error=ans.error, near=nm, collided=bool((st.get("safety") or {}).get("blocked")))
            rec["steps"].append(step)
            print(f"  run {k} step {i}: at ({tr[0]:.2f}, {tr[1]:.2f}, {math.degrees(tr[2]):+.0f}) -> {p['action']:11s} see={p['see']!s:5s} "
                  f"{ans.ms:5.0f} ms  nearest {nm}  {p['why'][:50]!r}", flush=True)
            if p["action"] == "done":
                rec["ok"] = bool(nm[0])
                break
            hist.append(p["action"])
            if p["action"] in ("left", "right"):
                v, w, sec, reps = 0.0, (W_TURN if p["action"] == "left" else -W_TURN), math.radians(30) / W_TURN, 1
            else:
                dist = 0.5 if p["action"] == "forward" else 1.5
                v, w, sec, reps = V_FWD, 0.0, min(dist / V_FWD, 2.5), (1 if dist <= 0.5 else 3)
            for _ in range(reps):
                t0 = float(wb.state().get("t") or 0.0)
                wb.cmd("drive", dict(v=v, w=w, sec=sec))
                while float(wb.state().get("t") or 0.0) < t0 + sec + 0.3:
                    time.sleep(0.05)
        fin = wb.state().get("truth") or [0, 0, 0]
        rec.update(final=[round(v, 3) for v in fin[:3]], final_near=near_marker(cfg, fin, args.success_m), n_steps=len(rec["steps"]))
    except Exception as e:
        rec["error"] = repr(e)[:300]
    finally:
        wb.stop()
    json.dump(rec, open(os.path.join(rd, "run.json"), "w"), indent=1)
    return rec


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", default="ollama:qwen2.5vl:3b")
    ap.add_argument("--starts", type=int, default=6)
    ap.add_argument("--max-steps", type=int, default=30)
    ap.add_argument("--success-m", type=float, default=1.6)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--port", type=int, default=8797)
    ap.add_argument("--out", default=os.path.join(ROOT, "data_ai", "drive"))
    a = ap.parse_args()
    from autonomy.ai.backends import make_backend
    from autonomy.config import load_config
    cfg = load_config(profile="webots", stage=1)
    be = make_backend(a.backend, dict(timeout_s=90.0))
    rnd = random.Random(a.seed)
    rocks = cfg["sim"].get("obstacles", [])
    A = cfg["sim"]["arena"]
    starts = []
    while len(starts) < a.starts:
        x, y = rnd.uniform(1.0, A["w"] - 1.0), rnd.uniform(0.8, A["h"] - 0.8)
        if all(math.hypot(x - o["x"], y - o["y"]) > o["r"] + 0.7 for o in rocks):
            starts.append((round(x, 2), round(y, 2), round(rnd.uniform(-math.pi, math.pi), 2)))
    out = os.path.join(a.out, a.backend.replace(":", "_"))
    os.makedirs(out, exist_ok=True)
    res = []
    for k, s in enumerate(starts):
        print(f"run {k}: start {s}", flush=True)
        r = run(a, k, s, be, cfg, out)
        res.append(r)
        print(f"run {k}: {'SUCCESS' if r.get('ok') else 'fail'} in {r.get('n_steps')} steps; final nearest {r.get('final_near')} {r.get('error', '')}", flush=True)
    ok = sum(r.get("ok", False) for r in res)
    ms = sorted(s["ms"] for r in res for s in r["steps"])
    summ = dict(backend=a.backend, runs=len(res), success=ok, steps_mean=round(sum(r.get("n_steps", 0) for r in res) / max(len(res), 1), 1),
                said_done=sum(1 for r in res if r["steps"] and r["steps"][-1]["action"] == "done"),
                ms_med=ms[len(ms) // 2] if ms else None,
                final_dist=[(r.get("final_near") or [None, None, None])[2] for r in res])
    json.dump(dict(summary=summ, runs=res), open(os.path.join(out, "summary.json"), "w"), indent=1)
    print(json.dumps(summ))


if __name__ == "__main__":
    main()
