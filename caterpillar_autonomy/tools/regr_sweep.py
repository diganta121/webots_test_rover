"""Run one of the three regressed sim scenarios over several seeds, against any caterpillar_autonomy checkout.

    python tools/regr_sweep.py slam_crosses --seeds 1-8 --root <caterpillar_autonomy folder> --out results.jsonl

The scenario is exactly the one the test runs (stage, secs, overrides, start, setup, hook); only the seed varies.
`--root` is put first on sys.path and made the working directory, so this one script can measure old commits
(use `git worktree add --detach <dir> <sha>`) without copying code into them. The helpers (run_mission,
pose_errors, front_of, tour) are imported from that tree's tests/, never copied.
Memory/data go to temp folders (tests/__init__.py sets CATERPILLAR_DATA_DIR; this script also does, as a guard).
"""
import argparse
import json
import math
import os
import statistics
import sys
import tempfile
import traceback

SCENARIOS = {
    # name: (metric name, limit the test asserts on that metric)
    "slam_crosses": ("max_err_m", 0.2),
    "tag_hidden": ("pos_err_m", 0.35),
    "depth_yolo": ("learned_crater", None),
}


def parse_seeds(text):
    seeds = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            seeds += list(range(int(a), int(b) + 1))
        else:
            seeds.append(int(part))
    return seeds


def run_slam_crosses(seed, h):
    errs, hook = h["pose_errors"]()
    r = h["run_mission"](5, seed=seed, secs=300, clutter=True, hook=hook, overrides={"mission": {"tour": [2, 0]}})
    st = r["core"].slam.stats
    out = dict(state=r["state"], reason=r["reason"], collided=bool(r["collided"]), craters=r["craters"],
               max_err_m=round(max(errs), 4) if errs else None,
               loops=st.get("loops"), accepted=st.get("accepted"), matches=st.get("matches"))
    if "loop_degenerate" in st:
        out["loop_degenerate"] = st["loop_degenerate"]
    out["metric"] = out["max_err_m"]
    out["passed"] = (r["state"] == "DONE" and not r["collided"] and r["craters"] == 0 and out["metric"] is not None
                     and out["metric"] < 0.2 and (st.get("loops") or 0) > 0 and (st.get("accepted") or 0) > 0.9 * (st.get("matches") or 0))
    return out


def run_depth_yolo(seed, h):
    errs, hook = h["pose_errors"]()
    r = h["run_mission"](5, seed=seed, secs=300, clutter=True, hook=hook,
                         overrides={"mission": {"tour": [2, 0]}, "depth": {"enabled": True},
                                    "yolo": {"enabled": True, "use_layout_prior": False}, "slam": {"use_prior_map": False}})
    learned = [o for o in r["core"].obstacles.confirmed() if o["src"] != "layout"]
    crater = any(o["kind"] == "crater" for o in learned)
    out = dict(state=r["state"], reason=r["reason"], collided=bool(r["collided"]), craters=r["craters"],
               learned_crater=crater, learned_n=len(learned), max_err_m=round(max(errs), 4) if errs else None)
    out["metric"] = f"{r['state']}/{'crater' if crater else 'no-crater'}"
    out["passed"] = r["state"] == "DONE" and not r["collided"] and r["craters"] == 0 and crater
    return out


def run_tag_hidden(seed, h):
    cfg = h["load_config"](profile="webots", stage=1)
    start = h["front_of"](cfg, 1, 3.5)
    seen = {"d": 0.0, "last": None}

    def setup(cfg_, io, core):
        io.sim.hidden.add(1)

    def hook(i, t, cfg_, io, core, cmd):
        s = io.sim
        if seen["last"] is not None:
            seen["d"] += math.hypot(s.x - seen["last"][0], s.y - seen["last"][1])
        seen["last"] = (s.x, s.y)
        if t > 150:
            s.hidden.discard(1)

    r = h["run_mission"](1, seed=seed, secs=420, start=start, overrides=h["tour"](1), setup=setup, hook=hook)
    pos = r["arrivals"][0]["pos_err"] if r["arrivals"] else None
    out = dict(state=r["state"], reason=r["reason"], nav_mode=r["core"].nav.mode, moved_m=round(seen["d"], 2),
               pos_err_m=pos, n_arrivals=len(r["arrivals"]))
    out["metric"] = pos
    out["passed"] = r["state"] == "DONE" and seen["d"] > 1.5 and pos is not None and pos < 0.35
    return out


RUNNERS = {"slam_crosses": run_slam_crosses, "tag_hidden": run_tag_hidden, "depth_yolo": run_depth_yolo}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", choices=sorted(SCENARIOS))
    ap.add_argument("--seeds", default="1-8", help="e.g. 1-8 or 1,3,5")
    ap.add_argument("--root", required=True, help="path to a caterpillar_autonomy folder (any commit)")
    ap.add_argument("--out", help="JSON-lines file, one line per seed")
    args = ap.parse_args()

    root = os.path.abspath(args.root)
    os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="cat_data_"))
    sys.path.insert(0, root)
    os.chdir(root)
    import tests  # noqa: F401  (keeps real settings and data/ out of the run)
    from tests.harness import run_mission
    from tests.test_arena import pose_errors
    from tests.test_sim_missions import front_of, tour
    from autonomy.config import load_config
    h = dict(run_mission=run_mission, pose_errors=pose_errors, front_of=front_of, tour=tour, load_config=load_config)

    rows = []
    out_f = open(args.out, "a", encoding="utf-8") if args.out else None
    for seed in parse_seeds(args.seeds):
        try:
            row = RUNNERS[args.scenario](seed, h)
        except Exception as e:  # noqa: BLE001  (a crashed seed is a data point, keep sweeping)
            traceback.print_exc()
            row = dict(error=f"{type(e).__name__}: {e}", metric=None, passed=False)
        row.update(scenario=args.scenario, seed=seed, root=root)
        rows.append(row)
        print(json.dumps({k: v for k, v in row.items() if k != "root"}), flush=True)
        if out_f:
            out_f.write(json.dumps(row) + "\n")
            out_f.flush()

    nums = [r["metric"] for r in rows if isinstance(r.get("metric"), (int, float))]
    npass = sum(1 for r in rows if r["passed"])
    print(f"SUMMARY {args.scenario} root={root} seeds={len(rows)} pass={npass}/{len(rows)}"
          + (f" median={statistics.median(nums):.4f} max={max(nums):.4f} limit={SCENARIOS[args.scenario][1]}" if nums else ""), flush=True)


if __name__ == "__main__":
    main()
