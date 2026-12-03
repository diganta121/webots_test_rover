#!/usr/bin/env python3
"""Staged Webots experiments for the ai-vlm branch (PLAN_AI.md section 4): classic stack vs the same stack + the VLM search guide.

    python tools/ai_eval.py --configs S0 S0+ai --scen B1 C1 B2 --unknown both --out data_ai/eval
    python tools/ai_eval.py --report data_ai/eval

Each run: a fresh headless Webots (temp world copy with FLAT tags, own config / data / log folders, own port), the robot teleported to the
scenario start, a one-tag mission, the dashboard state polled for the truth path, the navigator node, the AI calls and the end. The
core's start pose is either the true one ("known") or a wrong one ("unknown": the arena centre, yaw 0, so the map hint points the wrong
way): the camera-only case where a guide should matter most.

Configs (stages of sensing, PLAN_AI.md): S0 = stage 1 camera only; S1 = stage 2 + IMU; S2 = stage 4 + encoders + pose filter; "+ai" adds
the VLM search guide (`ai.enabled`, backend from --backend, lockstep: the simulator waits for the model and applies the answer after its
latency x --latency-scale of sim time).
Metrics per run (JSON lines in <out>/runs.jsonl + each run's log): success, sim time, path length, spin (deg turned), min clearance to rocks,
final stand-off error (truth), AI calls / legs / latency.
"""
import argparse
import json
import math
import os
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))

CONFIGS = {"S0": 1, "S1": 2, "S2": 4, "S3": 5}

# (target tag, start x, y, yaw): A = tag in view, B = tag behind, C = far / across the arena
SCEN = {
    "A1": (1, 3.6, 1.3, math.pi),
    "B1": (1, 3.0, 1.3, 0.3),
    "C1": (1, 6.2, 3.4, -0.4),
    "B2": (2, 6.0, 2.1, math.pi),
    "C2": (2, 2.6, 3.7, 2.6),
}


def wrapa(a):
    return math.atan2(math.sin(a), math.cos(a))


def run_one(cfg_name, scen, unknown, args, idx):
    from webots_calib_check import Webots
    from autonomy.config import load_config
    stage = CONFIGS[cfg_name.split("+")[0]]
    ai = "+ai" in cfg_name                     # names: S0, S0+ai, S2+md, S2+md+ai ...
    tid, sx, sy, syaw = SCEN[scen]
    start = dict(x=sx, y=sy, yaw=syaw, sigma_m=0.15, sigma_yaw=0.14)
    if unknown:
        start = dict(x=4.5, y=2.5, yaw=0.0, sigma_m=0.15, sigma_yaw=0.14)       # confidently wrong
    ov = {"mission": {"tour": [tid]}, "start_pose": start, "search": {"max_time_s": float(args.max_search_s)}}
    if ai:
        ov["ai"] = {"enabled": True, "backend": args.backend, "latency_scale": args.latency_scale, "timeout_s": 60.0, "prompt": args.prompt,
                    "every_s": {"marker": args.every_s, "hazard": 0.0, "narrate": 0.0}}
    if args.decoder_m:                         # the real rover's decoder misses tags beyond ~3.7 m (probe); Webots reads to 7 m
        ov["vision"] = {"max_range_m": float(args.decoder_m)}
    if "+md" in cfg_name:
        ov.setdefault("ai", {})["monodepth"] = {"enabled": True, "latency_scale": args.latency_scale}
    logdir = tempfile.mkdtemp(prefix="aieval_log_")
    os.environ["CATERPILLAR_LOG_DIR"] = logdir
    wb = Webots(f"ev{idx}", overrides=ov, port=args.port, stage=stage, flat_tags=True)
    cfg = load_config(profile="webots", stage=stage)
    rocks = [o for o in cfg["sim"].get("obstacles", []) if o.get("kind", "rock") == "rock"]
    m = cfg["markers"][tid]
    t_wall = time.time()
    rec = dict(config=cfg_name, scen=scen, unknown=unknown, target=tid, stage=stage, ai=ai, ok=False, decoder_m=args.decoder_m or None)
    try:
        wb.start()
        time.sleep(2.0)
        if "+md" in cfg_name:                  # the depth model loads on its own thread: start once it is there
            t0 = time.time()
            while time.time() - t0 < 300:
                md = (wb.state().get("monodepth") or {})
                if md.get("loaded") or md.get("error"):
                    break
                time.sleep(1.0)
        wb.cmd("teleport", dict(x=sx, y=sy, yaw=syaw))
        time.sleep(1.0)
        # the core started before the teleport: its IMU zero belongs to the world's initial pose. Re-initialise the filter and the
        # IMU offset at the (scenario) start pose, or every stage >= 2 run starts ~130 deg off (found in the first S2 / S3 runs)
        wb.cmd("reset_pose")
        time.sleep(0.5)
        wb.cmd("start")
        path, nodes, last_node = [], [], None
        spin, prev_yaw, t_sim = 0.0, None, 0.0
        st = {}
        while time.time() - t_wall < args.wall_limit:
            try:
                st = wb.state()
            except Exception:
                time.sleep(0.5)
                continue
            t_sim = float(st.get("t") or 0.0)
            tr = st.get("truth")
            if tr:
                path.append((t_sim, tr[0], tr[1], tr[2], abs(float((st.get("cmd") or {}).get("v") or 0.0))))
                if prev_yaw is not None:
                    spin += abs(wrapa(tr[2] - prev_yaw))
                prev_yaw = tr[2]
            node = st.get("nav")
            if node != last_node:
                nodes.append((round(t_sim, 1), node))
                last_node = node
            if st.get("mission") in ("DONE", "FAULT") or t_sim > args.sim_limit:
                break
            time.sleep(args.poll)
        stuck = 0.0                            # sim time the truth did not move while the core commanded motion (pushing an obstacle)
        for a_, b_ in zip(path, path[1:]):
            if math.hypot(b_[1] - a_[1], b_[2] - a_[2]) < 0.002 and abs(wrapa(b_[3] - a_[3])) < 0.002 and b_[0] - a_[0] < 1.0 and b_[4] > 0.05:
                stuck += b_[0] - a_[0]
        L = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(path, path[1:]))
        clear = min((math.hypot(p[1] - o["x"], p[2] - o["y"]) - o["r"] for p in path for o in rocks), default=None)
        # the stand-off point of the target (truth): in front of the tag along its normal
        dist = float(((cfg["mission"].get("offsets") or {}).get(tid) or {}).get("distance_m", 1.0))
        S = (m["x"] + math.cos(m["normal_yaw"]) * dist, m["y"] + math.sin(m["normal_yaw"]) * dist)
        fin = path[-1] if path else None
        aist = st.get("ai") or {}
        rec.update(ok=st.get("mission") == "DONE", state=st.get("mission"), reason=st.get("reason"), t=round(t_sim, 1),
                   path_m=round(L, 2), spin_deg=round(math.degrees(spin)), clearance_m=None if clear is None else round(clear, 2),
                   final=None if fin is None else [round(v, 2) for v in fin[1:4]],
                   tag_dist_m=None if fin is None else round(math.hypot(fin[1] - m["x"], fin[2] - m["y"]), 2),
                   standoff_err_m=None if fin is None else round(math.hypot(fin[1] - S[0], fin[2] - S[1]), 2),
                   ai_calls=aist.get("calls"), ai_ms_p50=aist.get("ms_p50"), ai_fails=aist.get("fails"),
                   ai_legs=sum(1 for _, n in nodes if n == "AI_AIM"), md=st.get("monodepth"),
                   avoid=sum(1 for _, n in nodes if n == "AVOID"), stuck_s=round(stuck, 1), nodes=nodes[:80], wall_s=round(time.time() - t_wall), log_dir=logdir)
    except Exception as e:
        rec.update(error=repr(e)[:300])
    finally:
        wb.stop()
        os.environ.pop("CATERPILLAR_LOG_DIR", None)
    return rec


def report(out):
    import collections
    rows = [json.loads(x) for x in open(os.path.join(out, "runs.jsonl")) if x.strip()]
    g = collections.defaultdict(list)
    for r in rows:
        g[(r["config"], "unknown" if r["unknown"] else "known")].append(r)
    print(f"{'config':10s} {'start':8s} {'runs':>4s} {'ok':>3s} {'t mean':>7s} {'path m':>7s} {'spin deg':>8s} {'clear min':>9s} {'AI legs':>7s} {'AI ms':>6s}")
    for (c, k), v in sorted(g.items()):
        ok = [r for r in v if r.get("ok")]
        mean = lambda key, rs: (sum(r[key] for r in rs if r.get(key) is not None) / max(len([r for r in rs if r.get(key) is not None]), 1)) if rs else float("nan")
        cl = [r["clearance_m"] for r in v if r.get("clearance_m") is not None]
        ms = [r["ai_ms_p50"] for r in v if r.get("ai_ms_p50")]
        print(f"{c:10s} {k:8s} {len(v):4d} {len(ok):3d} {mean('t', v):7.1f} {mean('path_m', v):7.1f} {mean('spin_deg', v):8.0f} "
              f"{(min(cl) if cl else float('nan')):9.2f} {mean('ai_legs', v):7.1f} {(sum(ms) / len(ms) if ms else 0):6.0f}")
    print()
    for r in rows:
        print(f"{r['config']:7s} {r['scen']} {'unk' if r['unknown'] else 'kno'} {('OK ' if r.get('ok') else 'BAD')} t={r.get('t')} path={r.get('path_m')} "
              f"spin={r.get('spin_deg')} legs={r.get('ai_legs')} avoid={r.get('avoid')} stuck={r.get('stuck_s')} clear={r.get('clearance_m')} {r.get('state')} {(r.get('reason') or r.get('error') or '')[:60]}")
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--configs", nargs="+", default=["S0", "S0+ai"])
    ap.add_argument("--scen", nargs="+", default=["B1", "C1", "B2", "C2"])
    ap.add_argument("--unknown", choices=("no", "yes", "both"), default="both")
    ap.add_argument("--backend", default="ollama:qwen2.5vl:3b")
    ap.add_argument("--latency-scale", type=float, default=1.0)
    ap.add_argument("--every-s", type=float, default=1.5)
    ap.add_argument("--decoder-m", type=float, default=0.0, help="limit the tag decoder's reach (vision.max_range_m), 0 = config")
    ap.add_argument("--prompt", default="hybrid", choices=("percent", "box", "hybrid"))
    ap.add_argument("--sim-limit", type=float, default=150.0)
    ap.add_argument("--max-search-s", type=float, default=120.0)
    ap.add_argument("--wall-limit", type=float, default=900.0)
    ap.add_argument("--poll", type=float, default=0.25)
    ap.add_argument("--port", type=int, default=8795)
    ap.add_argument("--out", default=os.path.join(ROOT, "data_ai", "eval"))
    ap.add_argument("--report", default="")
    a = ap.parse_args()
    if a.report:
        report(a.report)
        return
    os.makedirs(a.out, exist_ok=True)
    unk = {"no": [False], "yes": [True], "both": [False, True]}[a.unknown]
    i = 0
    with open(os.path.join(a.out, "runs.jsonl"), "a") as f:
        for u in unk:
            for s in a.scen:
                for c in a.configs:
                    i += 1
                    r = run_one(c, s, u, a, i)
                    f.write(json.dumps(r) + "\n")
                    f.flush()
                    print(f"[{i}] {c} {s} {'unknown' if u else 'known'}: {'OK' if r.get('ok') else 'FAIL'} t={r.get('t')} path={r.get('path_m')} "
                          f"spin={r.get('spin_deg')} legs={r.get('ai_legs')} calls={r.get('ai_calls')} {r.get('reason') or r.get('error') or ''} "
                          f"(wall {r.get('wall_s')} s)", flush=True)
    report(a.out)


if __name__ == "__main__":
    main()
