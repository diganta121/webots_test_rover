"""Run the core against the kinematic simulator and measure how well each tag standoff was reached."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.sim.kinsim import SimIO
from autonomy.mathutil import wrap


def standoff_world(cfg, tid):
    m, off = cfg["markers"][tid], cfg["mission"]["offsets"][tid]
    n = (math.cos(m["normal_yaw"]), math.sin(m["normal_yaw"]))
    D, lat = off["distance_m"], off.get("lateral_m", 0.0)
    return (m["x"] + n[0] * D + n[1] * lat, m["y"] + n[1] * D - n[0] * lat), wrap(m["normal_yaw"] + math.pi)


def run_mission(stage=1, seed=0, secs=400, start=None, overrides=None, dt=0.05, setup=None, fast=True, hook=None, stop_when=None):
    ov = {"vision": {"fallback_passes": []}} if fast else {}
    for k, v in (overrides or {}).items():
        ov.setdefault(k, {}).update(v) if isinstance(v, dict) else ov.__setitem__(k, v)
    cfg = load_config(profile="webots", stage=stage, overrides=ov)
    io = SimIO(cfg, seed=seed, start=start)
    core = AutonomyCore(cfg)
    if setup:
        setup(cfg, io, core)
    core.start(0.0)
    arrivals, prev_state = [], None
    n = int(secs / dt)
    mech_calls = []
    for i in range(n):
        io.advance(dt)
        fr = io.read_frame()
        cmd = core.step(fr)
        if hook:
            hook(i, fr.t, cfg, io, core, cmd)
        if cmd.mech_action:
            mech_calls.append((round(fr.t, 1), cmd.mech_action))
        io.apply(cmd)
        st = core.mission.state
        if prev_state == "GOTO" and st in ("PAUSE", "SETTLE"):
            tid = core.nav.target
            S, hd = standoff_world(cfg, tid)
            s = io.sim
            arrivals.append(dict(id=tid, t=round(fr.t, 1), pos_err=round(math.hypot(s.x - S[0], s.y - S[1]), 3),
                                 head_err_deg=round(math.degrees(abs(wrap(s.yaw - hd))), 1), by=core.nav.arrived_by))
        prev_state = st
        if st in ("DONE", "FAULT") or (stop_when and stop_when(core, io)):
            break
    return dict(state=core.mission.state, reason=core.mission.reason, t=round(io.sim.t, 1), arrivals=arrivals,
                collided=io.sim.collided, min_obst=round(io.sim.min_dist_to_obstacle, 2), mech=mech_calls, core=core, io=io)


if __name__ == "__main__":
    stage = int(sys.argv[1])
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    r = run_mission(stage, seed)
    print(f"stage {stage} seed {seed}: {r['state']} {r['reason']} sim_t={r['t']} collided={r['collided']}")
    for a in r["arrivals"]:
        print("   ", a)
    if r["mech"]:
        print("    mech:", r["mech"])
