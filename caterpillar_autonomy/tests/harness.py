"""Run the core against the kinematic simulator and measure how well each tag standoff was reached."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.sim.kinsim import SimIO
from autonomy.mathutil import wrap


# The small stock rover the webots profile described until 2026-12-23 (since then: the owner's, 0.47 x 0.51 m). For tests about one exact place
# in the full test layout: its gaps (0.37 m from the middle of the route to the nearest edge) are too narrow for the real rover.
SMALL_ROVER = {"robot": {"wheel_radius_m": 0.043, "track_width_m": 0.14, "length_m": 0.24, "width_m": 0.20, "max_wheel_rad_s": 26.0},
               "camera": {"x_m": 0.0, "y_m": 0.011, "z_m": 0.199, "pitch_deg": 0.0},
               "depth": {"min_range_m": 0.6, "x_m": 0.0, "y_m": 0.048, "z_m": 0.199, "pitch_deg": 0.0}}


def passable_layout():
    """sim.obstacles / craters the 0.51 m wide rover can get through: the rocks and craters of the competition drawing (arena.yaml, first block) and
    of the extra ones only the crater ON the straight way (0.25 m further north, or it closes the way past the next one). The crater 0.3 m from the stand-off of tag 2 (nearer than the rover's corners) is moved 0.7 m."""
    sim = load_config(profile="webots", stage=5)["sim"]
    craters = [dict(c, y=1.6) if c["x"] > 8.0 else dict(c) for c in sim["craters"][:3]] + [dict(c, y=3.75) for c in sim["craters"][3:] if abs(c["x"] - 3.3) < 0.01]
    assert len(craters) == 4 and len(sim["obstacles"]) == 13, "config/arena.yaml changed: choose the rocks and craters again"
    return {"obstacles": [dict(o) for o in sim["obstacles"][:9]], "craters": craters}


def wide_garage():
    """A copy of config/arena_garage.yaml whose passage is 1.4 m wide instead of 1.1 m: the planner keeps 0.5 m from the rover's middle to each side
    (half diagonal 0.35 + margin 0.12, whole cells), so 1.1 m was open or shut by one map cell. Returns the file's path."""
    import tempfile
    import yaml
    with open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "arena_garage.yaml")) as f:
        a = yaml.safe_load(f)
    south = a["boxes"][1]
    assert (south["y"], south["h"]) == (4.55, 2.9), "config/arena_garage.yaml changed: widen the passage again"
    south.update(y=4.7, h=2.6)
    path = os.path.join(tempfile.mkdtemp(prefix="cat_garage_"), "arena_garage_wide.yaml")
    with open(path, "w") as f:
        yaml.safe_dump(a, f)
    return path


def standoff_world(cfg, tid, markers=None):
    m, off = (markers or cfg["markers"])[tid], cfg["mission"]["offsets"][tid]
    n = (math.cos(m["normal_yaw"]), math.sin(m["normal_yaw"]))
    D, lat = off["distance_m"], off.get("lateral_m", 0.0)
    return (m["x"] + n[0] * D + n[1] * lat, m["y"] + n[1] * D - n[0] * lat), wrap(m["normal_yaw"] + math.pi)


def front_of_cfg(tid, dist, off=0.0, yaw_err=0.0, profile="webots"):
    """Start pose `dist` m in front of tag `tid` (along its normal), facing it (+yaw_err), shifted `off` m sideways."""
    m = load_config(profile=profile)["markers"][tid]
    n = m["normal_yaw"]
    x = m["x"] + dist * math.cos(n) - off * math.sin(n)
    y = m["y"] + dist * math.sin(n) + off * math.cos(n)
    return dict(x=x, y=y, yaw=wrap(n + math.pi + yaw_err))


def test_overrides(start=None, clutter=False, fast=True):
    """Overrides every simulated test uses: temporary memory folder, start pose = where the sim starts, clean arena."""
    import tempfile
    ov = {"vision": {"fallback_passes": []}} if fast else {}
    ov["autonomy"] = {"mode": "debug"}                # the older tests expect a fault to stay a fault; recovery tests ask for competition
    ov["memory"] = {"dir": tempfile.mkdtemp(prefix="cat_mem_"), "use_saved_layout": False, "load_map": False, "autosave": False}
    if start is not None:
        ov["start_pose"] = {"x": start["x"], "y": start["y"], "yaw": start["yaw"], "sigma_m": start.get("sigma_m", 0.15),
                            "sigma_yaw": start.get("sigma_yaw", 0.1)}
    if not clutter:                                   # clean arena unless the test wants the layout's rocks/craters
        ov["sim"] = {"obstacles": [], "craters": []}
    return ov


# The rulebook layout (cfg sim.obstacles / sim.craters) was drawn for a bigger gap budget than the CAD rover leaves: the planner's lethal
# radius is 0.5 m (half the 0.47 x 0.51 m diagonal + margin 0.12 m, whole cells), so every gap narrower than ~1.1 m between two things is
# closed, and with the full layout NO route exists from the start zone to the tag 2 stand-off (7.9, 2.5; its crater at (8.45, 2.28) is
# 0.25 m from the stand-off point). Found while debugging tests/test_arena.py (docs/KNOWN_TEST_FAILURES.md, Group D): connectivity of the
# free space at 0.55 m clearance needs these four removals at the least (exhaustive search over all subsets of 1-3: none works). The other
# 15 things, incl. 5 craters, stay, so the arena is still cluttered and a crater still lies on the straight way to tag 2.
CAD_LAYOUT_DROP = ((3.0, 2.8), (6.0, 2.6), (4.0, 2.1), (8.45, 2.28))      # (x, y) in the internal frame, matched within DROP_TOL_M
DROP_TOL_M = 0.05


def cad_clutter(profile="webots", drop=CAD_LAYOUT_DROP):
    """`sim` override for run_mission(..., clutter=True): the rulebook layout minus `drop` (default CAD_LAYOUT_DROP, see above)."""
    sim = load_config(profile=profile)["sim"]

    def keep(o):
        return not any(math.hypot(o["x"] - x, o["y"] - y) <= DROP_TOL_M for x, y in drop)
    return {"obstacles": [dict(o) for o in sim["obstacles"] if keep(o)], "craters": [dict(o) for o in sim.get("craters", []) if keep(o)]}



def run_mission(stage=1, seed=0, secs=400, start=None, overrides=None, dt=0.05, setup=None, fast=True, hook=None, stop_when=None,
                clutter=False):
    ov = test_overrides(start, clutter, fast)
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
            if isinstance(tid, int):
                S, hd = standoff_world(cfg, tid, io.sim.truth_markers)
            else:
                pt = (cfg["waypoints"] if tid.startswith("w:") else cfg["tasks"])[tid[2:]]
                S, hd = (pt["x"], pt["y"]), (pt["yaw"] if pt.get("yaw") is not None else io.sim.yaw)
            s = io.sim
            arrivals.append(dict(id=tid, t=round(fr.t, 1), pos_err=round(math.hypot(s.x - S[0], s.y - S[1]), 3),
                                 head_err_deg=round(math.degrees(abs(wrap(s.yaw - hd))), 1), by=core.nav.arrived_by))
        prev_state = st
        if st in ("DONE", "FAULT") or (stop_when and stop_when(core, io)):
            break
    return dict(state=core.mission.state, reason=core.mission.reason, t=round(io.sim.t, 1), arrivals=arrivals,
                collided=io.sim.collided, min_obst=round(io.sim.min_dist_to_obstacle, 2), mech=mech_calls, core=core, io=io,
                craters=io.sim.crater_falls)


def assert_median_and_worst(test, by_seed, median_limit, worst_limit, what):
    """Multi-seed assertion for a chaotic metric (REGR, TODO.md): the median over the seeds must stay under the old single-seed limit and
    the worst seed under a looser one (good commit's worst + 10 %). by_seed = {seed: value}; the message lists every seed's value."""
    vals = sorted(by_seed.values())
    n = len(vals)
    median = vals[n // 2] if n % 2 else 0.5 * (vals[n // 2 - 1] + vals[n // 2])
    msg = f"{what} per seed {by_seed}: median {median:.4f} (limit {median_limit}), worst {vals[-1]:.4f} (limit {worst_limit})"
    test.assertLess(median, median_limit, msg)
    test.assertLess(vals[-1], worst_limit, msg)


if __name__ == "__main__":
    stage = int(sys.argv[1])
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    r = run_mission(stage, seed)
    print(f"stage {stage} seed {seed}: {r['state']} {r['reason']} sim_t={r['t']} collided={r['collided']}")
    for a in r["arrivals"]:
        print("   ", a)
    if r["mech"]:
        print("    mech:", r["mech"])
