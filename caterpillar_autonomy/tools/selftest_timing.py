"""Per-step durations of the self-test in the kinematic simulator (no rover): every step is run on its own with automatic answers
(Skip where offered, else the first option), the wall time and the SIMULATION time are printed. The simulation time is what the
rover would spend (the sim runs faster than real time here).

    python tools/selftest_timing.py                 # all steps, stage 5 + depth, a tag 2 m ahead
    python tools/selftest_timing.py --quick         # also time the quick check (new in v8)
    python tools/selftest_timing.py --json out.json

Used for the v8 before / after table in CALIB_REVIEW.md.
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: E402,F401  (temporary config / data dirs: never the user's)
from tests.apprun import SimApp  # noqa: E402
from tests.harness import front_of_cfg  # noqa: E402


_SA = {}


def answers(text, opts):
    if "COUNTER-CLOCKWISE" in text and _SA.get("sa") is not None:        # "turn the rover by hand": the operator is the simulator
        _SA["sa"].sim.yaw += 1.0
        _SA["sa"].wait_sim(0.3)
    for o in ("Skip", "Keep", "Neither", "Discard"):
        if o in opts:
            return o
    return opts[0]


def run(steps=None, quick=False, speed=30.0, guided=False):
    sa = SimApp(stage=5, speed=speed, start=front_of_cfg(1, 2.0),
                overrides={"depth": {"enabled": True, "min_range_m": 0.2}, "sim": {"marker_noise_m": 0.0, "marker_noise_deg": 0.0, "depth_tag_boards": True}}).start()
    rows = []
    try:
        sa.wait_sim(1.5)
        stt = sa.app.selftest
        stt.auto_answer = answers
        _SA["sa"] = sa
        ids = steps or [s["id"] for s in stt.steps]
        if guided:                                       # the real "Run all": passive steps share one capture window, failed dependencies block
            t_sim, t_wall = sa.io.t, time.time()
            stt.run("all")
            sa.wait_thread(lambda: stt.worker, 600)
            for s in stt.steps:
                rows.append(dict(step=s["id"], status=s["status"], sim_s=s["dur_s"] or 0.0, wall_s=0.0, msg=str(s["msg"])[:90]))
            rows.append(dict(step="GUIDED RUN (total)", status="", sim_s=round(sa.io.t - t_sim, 2), wall_s=round(time.time() - t_wall, 2), msg=""))
            ids = []
        for sid in ids:
            t_sim, t_wall = sa.io.t, time.time()
            stt.run(sid)
            sa.wait_thread(lambda: stt.worker, 300)
            s = stt.step(sid)
            rows.append(dict(step=sid, status=s["status"], sim_s=round(sa.io.t - t_sim, 2), wall_s=round(time.time() - t_wall, 2),
                             msg=str(s["msg"])[:90]))
        if quick and hasattr(stt, "run_quick"):
            t_sim, t_wall = sa.io.t, time.time()
            stt.run_quick()
            sa.wait_thread(lambda: stt.worker, 300)
            rows.append(dict(step="QUICK CHECK", status=stt.quick_result.get("status", "?") if stt.quick_result else "?",
                             sim_s=round(sa.io.t - t_sim, 2), wall_s=round(time.time() - t_wall, 2),
                             msg=str((stt.quick_result or {}).get("msg", ""))[:90]))
    finally:
        sa.stop()
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", nargs="*")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--guided", action="store_true", help="time the guided Run all (passive steps in one window)")
    ap.add_argument("--json")
    a = ap.parse_args()
    rows = run(a.steps, a.quick, guided=a.guided)
    print(f"{'step':16s} {'status':8s} {'sim s':>7s} {'wall s':>7s}  message")
    for r in rows:
        print(f"{r['step']:16s} {r['status']:8s} {r['sim_s']:7.2f} {r['wall_s']:7.2f}  {r['msg']}")
    if not a.guided:
        print(f"{'TOTAL':16s} {'':8s} {sum(r['sim_s'] for r in rows):7.2f} {sum(r['wall_s'] for r in rows):7.2f}")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rows, f, indent=1)


if __name__ == "__main__":
    main()
