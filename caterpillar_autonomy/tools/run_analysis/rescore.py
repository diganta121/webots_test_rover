"""Score saved zone_eval runs again with the rules of this checkout: python3 tools/run_analysis/rescore.py <series folder>/eval [--json out]

Reads runs.jsonl and rows.jsonl of every <run>/ below the folder, builds the same course again (world_sha must agree, else it says so) and prints one line per
run: verdict by the new rule (dig 1.0 m + the arm's reach free), by the old one (0.5 m), and the clearances of the arm. `recorded` differs = this checkout
scores something else than the run's own code did; it is printed, never hidden."""
import argparse
import glob
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import zone_eval as Z  # noqa: E402


def rescore(run_dir):
    rec = json.loads(open(os.path.join(run_dir, "runs.jsonl")).read().splitlines()[-1])
    tmp = os.path.dirname(glob.glob(os.path.join(run_dir, "zeval*", "rows.jsonl"))[0])
    rows = [json.loads(x) for x in open(os.path.join(tmp, "rows.jsonl"))]
    p = rec["case"].split("_")
    case = Z.parse_case(":".join(p))
    run = Z.make_run(case, rec["seed"], tempfile.mkdtemp(prefix="rescore_"))
    new = dict(rec, **Z.score(rows, run, case, rec["cycles"]))
    new.update(Z.more_scores(rows, run, case, new, tmp))
    if rec.get("state") != "DONE":
        new["fails"].insert(0, f"ended in {rec.get('state')}: {rec.get('reason')}")
    new["fails_old_rule"] = Z.old_rule(new["fails"], new["digs"])
    new["same_world"] = Z.hashlib.sha256(run["text"].encode()).hexdigest()[:12] == rec["world_sha"]
    new["recorded"] = rec["fails"]
    return new


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("--json", default="")
    a = ap.parse_args()
    out = []
    for f in sorted(glob.glob(os.path.join(a.folder, "*", "runs.jsonl"))):
        r = rescore(os.path.dirname(f))
        out.append(r)
        v = lambda x: "FAIL" if x else "PASS"                              # noqa: E731
        low = {n: {k: min([e[n][k] for e in r["arm"]] or [9.0]) for k in ("wall", "rock", "crater")} for n in ("config", "cad")}
        print(f"{os.path.basename(os.path.dirname(f))[:42]:42} new {v(r['fails'])} old {v(r['fails_old_rule'])} digs {[d['err'] for d in r['digs']]} arm {low}"
              f"{'' if r['same_world'] else ' OTHER WORLD'}{'' if sorted(r['recorded']) == sorted(r['fails_old_rule']) else ' RECORDED ' + str(r['recorded'])} | {'; '.join(r['fails'])}", flush=True)
    print(f"{len(out)} runs: {sum(not r['fails'] for r in out)} pass by the new rule, {sum(not r['fails_old_rule'] for r in out)} by the old one")
    if a.json:
        json.dump(out, open(a.json, "w"), default=str)


if __name__ == "__main__":
    main()
