#!/usr/bin/env python3
"""2026 rules in headless Webots: tags only in the start zone (flat tags placed from config/arena_2026.yaml), the tour
p:reloc -> p:excavate -> p:dump -> p:reloc, the truth error at every arrival and the closest the robot came to a wall.

    python tools/rules2026_webots.py [--stage 5] [--tour p:reloc p:excavate p:dump p:reloc] [--limit 300]

The world file is never edited (a temp copy, tools/webots_calib_check.Webots). The robot starts where the world puts it (the layout
start pose), so no teleport. Wall clearance: robot centre to the nearest wall minus half the footprint diagonal (conservative).
"""
import argparse
import json
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stage", type=int, default=5)
    ap.add_argument("--tour", nargs="+", default=["p:reloc", "p:excavate", "p:dump", "p:reloc"])
    ap.add_argument("--arena", default="config/arena_2026.yaml")
    ap.add_argument("--limit", type=float, default=300.0, help="sim seconds")
    ap.add_argument("--port", type=int, default=8799)
    ap.add_argument("--no-pair", action="store_true")
    a = ap.parse_args()
    from webots_calib_check import Webots
    from autonomy.config import load_config
    tour = [int(x) if x.isdigit() else x for x in a.tour]
    import tempfile
    ov = {"world": {"arena_file": a.arena}, "mission": {"tour": tour, "mode": "tour"}, "ekf": {"pair_fix": not a.no_pair},
          # the factory layout of --arena, NOT your saved Setup layout (data/layout.json overrides tags / task points when it exists)
          "memory": {"dir": tempfile.mkdtemp(prefix="r26_mem_"), "use_saved_layout": False, "load_map": False, "autosave": False}}
    cfg = load_config(profile="webots", stage=a.stage, overrides=ov)
    A = cfg["sim"]["arena"]
    x0, x1, y0, y1 = A["cx"] - A["w"] / 2, A["cx"] + A["w"] / 2, A["cy"] - A["h"] / 2, A["cy"] + A["h"] / 2
    half = math.hypot(cfg["robot"]["length_m"], cfg["robot"]["width_m"]) / 2
    wb = Webots("rules26", overrides=ov, port=a.port, stage=a.stage, flat_tags=True)
    res = dict(stage=a.stage, tour=a.tour, arrivals=[], wall_min_m=1e9)
    try:
        wb.start()
        time.sleep(2.0)
        wb.cmd("start")
        last_step, last_nav, st = None, None, {}
        while True:
            st = wb.state()
            tr = st.get("truth")
            if tr:
                res["wall_min_m"] = min(res["wall_min_m"], min(tr[0] - x0, x1 - tr[0], tr[1] - y0, y1 - tr[1]) - half)
            nav = st.get("nav")
            if nav == "ARRIVED" and last_nav != "ARRIVED" and tr:
                tgt = st.get("target")
                if isinstance(tgt, str) and tgt.startswith("p:"):
                    p = cfg["tasks"][tgt[2:]]
                    err = math.hypot(tr[0] - p["x"], tr[1] - p["y"])
                else:
                    m = cfg["markers"][int(tgt)]
                    d = cfg["mission"]["offsets"][int(tgt)]["distance_m"]
                    err = math.hypot(tr[0] - (m["x"] + d * math.cos(m["normal_yaw"])), tr[1] - (m["y"] + d * math.sin(m["normal_yaw"])))
                pose = st.get("pose") or {}
                res["arrivals"].append(dict(target=tgt, t=st.get("t"), err_m=round(err, 3),
                                            est_vs_truth_m=round(math.hypot(pose.get("x", 0) - tr[0], pose.get("y", 0) - tr[1]), 3)))
                print(f"  arrived {tgt} at t={st.get('t')}: {err:.3f} m from the point (estimate vs truth {res['arrivals'][-1]['est_vs_truth_m']} m)",
                      flush=True)
            last_nav = nav
            if st.get("mission") in ("DONE", "FAULT") or float(st.get("t") or 0) > a.limit:
                break
            time.sleep(0.2)
        res.update(state=st.get("mission"), reason=st.get("reason"), t=st.get("t"), wall_min_m=round(res["wall_min_m"], 3))
    finally:
        wb.stop()
    print(json.dumps(res))


if __name__ == "__main__":
    main()
