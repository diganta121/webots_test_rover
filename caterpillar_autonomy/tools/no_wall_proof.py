#!/usr/bin/env python3
"""Shows that the rover does not use the arena walls (docs/NO_WALLS.md, competition.no_walls). Nothing here opens a port or moves a rover.

    python tools/no_wall_proof.py                                             # the real rover with ITS settings (config/user_overrides.yaml)
    python tools/no_wall_proof.py --overrides config/user_overrides.field.yaml   # ... with the field settings
    python tools/no_wall_proof.py --profile webots                            # the simulators
    python tools/no_wall_proof.py --drive 60                                  # also drive 60 s in the simulator with the wall data booby-trapped
    python tools/no_wall_proof.py --cost --seeds 1 2 3                        # what the switch costs over a zone mission (hours)

Three checks, all must hold (exit code 0):
 1. every function that can use a wall is built with the present settings and asked: does it answer with a wall?
 2. the source is searched for every place that reads the arena size; each one must be in READS below with a reason. New ones fail the check.
 3. (--drive, tests/test_no_walls.py) the arena size and the wall matching raise an error when touched while the rover drives.
"""
import argparse
import ast
import contextlib
import glob
import json
import math
import os
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in (ROOT, os.path.join(ROOT, "tools")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from autonomy.arena_edge import box_marks, walls_allowed  # noqa: E402
from autonomy.config import Cfg, deep_merge, load_config  # noqa: E402

# Every place that may read the arena size (file, function): (kind, why). Kinds: "gate" asks walls_allowed / keep_in_box first, so it must be silent
# while the switch is on; "harmless" may run, because it does not reach position, map, route or stops; "sim" is the simulated world itself.
READS = {
    ("autonomy/arena_edge.py", "arena_rect"): ("gate", "the one raw read; every caller asks first (checked below)"),
    ("autonomy/core.py", "__init__"): ("gate", "size for the wall position fix"),
    ("autonomy/explore.py", "__init__"): ("harmless", "search area; core hands it the extent of the map grid instead of the arena (arena_edge.search_cfg)"),
    ("autonomy/zones.py", "rects"): ("harmless", "height of the drawing, to turn the zones' y axis round; the arena rectangle itself is left out"),
    ("autonomy/world.py", "W"): ("harmless", "the drawing"), ("autonomy/world.py", "H"): ("harmless", "the drawing"),
    ("autonomy/world.py", "l2d"): ("harmless", "mirrors the drawing"), ("autonomy/world.py", "d2i"): ("harmless", "turns the y axis round"),
    ("autonomy/world.py", "i2d"): ("harmless", "turns the y axis round"), ("autonomy/world.py", "display_json"): ("harmless", "web page"),
    ("autonomy/world.py", "inject_world"): ("harmless", "loads the drawing"),
    ("autonomy/zone_run.py", "corner_xy"): ("harmless", "where the zones lie: the rules give the berm in metres from the corner of the start zone"),
    ("autonomy/worldview.py", "world_view"): ("harmless", "web page"),
    ("autonomy/dashboard.py", "render_map"): ("harmless", "web page: draws the outline"),
    ("autonomy/core.py", "world_snapshot"): ("harmless", "first line of the run log"),
    ("autonomy/memory.py", "signature"): ("harmless", "saved files of another arena are not loaded"),
    ("autonomy/map3d.py", "_sig_ok"): ("harmless", "saved files of another arena are not loaded"),
    ("autonomy/autocheck.py", "judge"): ("harmless", "not the arena size: a result with that name"),
    ("autonomy/autocheck_run.py", "_pass"): ("harmless", "not the arena size: a result with that name"),
    ("ros2_ws/src/caterpillar_ros/caterpillar_ros/params.py", "values"): ("harmless", "how many metres Nav2's empty map covers"),
}
HARMLESS_RUNTIME = {k for k, v in READS.items() if v[0] == "harmless"} - {("autonomy/explore.py", "__init__")}


class WallRead(BaseException):
    """Not an Exception: the core catches those (and stops), this must reach the test."""


# ------------------------------------------------------------------------------------------------ 2. the source
def scan_source(root=ROOT):
    """[(file, function, line, what)] of every read of the arena size in the rover's code, plus unguarded uses of arena_rect."""
    out = []
    files = [f for d in ("autonomy", "adapters", os.path.join("ros2_ws", "src")) for f in glob.glob(os.path.join(root, d, "**", "*.py"), recursive=True)]
    for f in sorted(files + glob.glob(os.path.join(root, "*.py"))):
        rel = os.path.relpath(f, root).replace("\\", "/")
        if rel.startswith("autonomy/sim/"):
            continue                                                         # the simulated world has walls, of course
        with open(f, encoding="utf-8") as fh:
            _walk(ast.parse(fh.read()), "", rel, out)
    return out


def _walk(node, fn, rel, out):
    for c in ast.iter_child_nodes(node):
        name = fn
        if isinstance(c, (ast.FunctionDef, ast.AsyncFunctionDef)):
            name = c.name
            words = {n.id for n in ast.walk(c) if isinstance(n, ast.Name)}
            if "arena_rect" in words and not words & {"walls_allowed", "keep_in_box", "_comp"}:
                out.append((rel, name, c.lineno, "arena_rect without asking"))
        if isinstance(c, ast.Subscript) and isinstance(c.slice, ast.Constant) and c.slice.value == "arena":
            out.append((rel, name, c.lineno, "arena"))
        elif isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute) and c.func.attr == "get" and c.args and isinstance(c.args[0], ast.Constant) \
                and c.args[0].value == "arena":
            out.append((rel, name, c.lineno, "arena"))
        elif isinstance(c, ast.Attribute) and c.attr in ("W", "H") and rel != "autonomy/wall_fix.py":       # there: WallFix's own numbers, given by core
            out.append((rel, name, c.lineno, c.attr))
        _walk(c, name, rel, out)


def unknown_reads(found=None):
    return [r for r in (scan_source() if found is None else found) if (r[0], r[1]) not in READS or r[3] == "arena_rect without asking"]


# ------------------------------------------------------------------------------------------------ 3. booby-trapped wall data
class Trap:
    """Records every read of wall data that is not in the harmless list and raises WallRead (raise_=False: only records, the control run)."""

    def __init__(self, raise_=True):
        self.reads, self.raise_, self.armed = [], raise_, True

    def hit(self, what, skip=()):
        if not self.armed:
            return
        f = sys._getframe(2)
        while f is not None:
            rel = os.path.relpath(f.f_code.co_filename, ROOT).replace("\\", "/") if os.path.splitdrive(f.f_code.co_filename)[0] == os.path.splitdrive(ROOT)[0] else ""
            if rel.startswith(("autonomy/", "adapters/")) and (rel, f.f_code.co_name) not in skip:
                break
            f = f.f_back
        who = ("?", "?") if f is None else (rel, f.f_code.co_name)
        if who in HARMLESS_RUNTIME and not (who == ("autonomy/zones.py", "rects") and what != "arena height"):
            return
        self.reads.append((what, *who))
        if self.raise_:
            raise WallRead(f"{what} read by {who[0]}:{who[1]} while competition.no_walls is on")


def _guard(data, trap):
    class Guarded(Cfg):
        def __getitem__(self, k):
            trap.hit(f"arena[{k}]")
            return dict.__getitem__(self, k)

        def get(self, k, d=None):
            trap.hit(f"arena[{k}]")
            return dict.get(self, k, d)

        def items(self):
            trap.hit("arena")
            return dict.items(self)

        def values(self):
            trap.hit("arena")
            return dict.values(self)
    return Guarded(data)


@contextlib.contextmanager
def trapped(cfg, raise_=True):
    """Arena size in cfg and in every WorldMap, and the functions that work on walls seen by a sensor (wall fix, scan matching), replaced by traps."""
    from autonomy import odomfuse, slam, wall_fix, world
    trap = Trap(raise_)
    keep_arena = cfg["sim"]["arena"]
    old = []

    def patch(obj, name, new):
        old.append((obj, name, getattr(obj, name)))
        setattr(obj, name, new)

    def watch(obj, name, what):
        f = getattr(obj, name)

        def wrapped(*a, **k):
            trap.reads.append((what, "", name))
            if trap.raise_:
                raise WallRead(what)
            return f(*a, **k)
        patch(obj, name, wrapped)
    W, H = world.WorldMap.W, world.WorldMap.H
    patch(world.WorldMap, "W", property(lambda s: (trap.hit("arena width"), W.fget(s))[1]))
    patch(world.WorldMap, "H", property(lambda s: (trap.hit("arena height"), H.fget(s))[1]))
    watch(wall_fix, "find_wall", "wall seen by a sensor")
    watch(slam.ScanMatcher, "match", "scan matching")
    watch(odomfuse.LidarOdom, "update", "LiDAR scan-to-scan motion")
    cfg["sim"]["arena"] = _guard(dict(keep_arena), trap)
    try:
        yield trap
    finally:
        trap.armed = False
        cfg["sim"]["arena"] = keep_arena
        for obj, name, f in reversed(old):
            setattr(obj, name, f)


def ask_everything(core):
    """Calls every function that would use a wall, also the ones a short drive does not reach."""
    e, m = core.ekf, core.mission
    x, P, init, mission = e.x.copy(), e.P.copy(), e.initialised, (m.running, m.idx, m.plan)
    try:
        e.x[:], e.P[:], e.initialised = (0.4, 2.5, math.pi), np.diag([1e-4] * 3), True
        pose = tuple(float(v) for v in e.x)
        core.edge.give_way(pose, 0.05)
        out = dict(fence=len(core.edge.fence_points(pose, 0.05)), far=np.array([[30.0, 0.0]]))
        out["outside"] = int((~core.edge.inside_robot(out.pop("far"), pose, 0.05)).sum())
        core.pcheck.lidar(0.0, wall_scan(), pose, 0.05)
        out["check"] = core.pcheck.lidar_score is not None
        m.running, m.idx, m.plan = True, 0, [dict(kind="goto_waypoint", target="w:z_dig_0", cycle=0, phase="dig")]        # some ask only in a zone mission
        out["edges"] = 1 - len(core._real_edges(np.array([[-1.5, 0.0]])))
        g = core._fresh_grid() if core.grid is not None else None
        out["prior"] = 0 if g is None else int(g.prior[:, g.world_to_cell(0.0, 2.5)[0]].sum())
        core.planner.obstacle_mask()
        out["search"] = abs(core.coverage.x0) < 1e-6
        core.zonemap.readout(pose, 0.05)
        out["zones"] = core.zonemap.rects().get("_arena") is not None
        z = core.mission.zone
        z.dig_heading(core_ctx(core, pose))
        z.next_spot(core_ctx(core, pose), pose, (1.0, 2.5), 0.5, 0.4)
        out["zone_run"] = core.edge.rect() is not None
        core._route_update(0.0, None)
        return out
    finally:
        e.x[:], e.P[:], e.initialised = x, P, init
        m.running, m.idx, m.plan = mission


def core_ctx(core, pose):
    from types import SimpleNamespace
    return SimpleNamespace(pose=pose, grid=core.grid, t=0.0)


def wall_scan():
    """The west wall seen from 0.4 m, heading at it (robot frame)."""
    y = np.linspace(-1.5, 1.5, 60)
    return np.stack([np.full_like(y, 0.4), y], 1)


ZONE_OV = {"mission": {"mode": "auto", "cycles_total": 1, "zones": {"enabled": True, "excavation": {"x_m": 6.6, "y_m": -1.2}, "dump": {"x_m": 0.2, "y_m": -2.4}}},
           "features": {"lidar": True}, "depth": {"enabled": True}, "yolo": {"enabled": False}, "vision": {"fallback_passes": [], "tag_size_m": 0.18},
           "runtime": {"vision_worker": "inline", "deterministic": True}, "memory": {"use_saved_layout": False, "load_map": False, "autosave": False},
           "world": {"arena_file": "config/arena_2026_zones.yaml"}}


def guarded_drive(secs=30.0, no_walls=True, raise_=True, dt=0.05):
    """A zone mission in the kinematic simulator (LiDAR, depth camera and solid walls on: every wall is in full view) with trapped wall data -> (trap, core)."""
    from autonomy.core import AutonomyCore
    from autonomy.sim.kinsim import SimIO
    ov = deep_merge(ZONE_OV, {"competition": {"no_walls": bool(no_walls)}})
    cfg = load_config(profile="webots", stage=6, overrides=ov)
    io = SimIO(load_config(profile="webots", stage=6, overrides=ov), seed=1)          # the simulator keeps its own, real walls
    with trapped(cfg, raise_) as trap:
        core = AutonomyCore(cfg)
        ask_everything(core)
        core.start(0.0)
        while io.sim.t < secs:
            io.advance(dt)
            io.apply(core.step(io.read_frame()))
        ask_everything(core)
        core.close() if hasattr(core, "close") else None
    return trap, core


# ------------------------------------------------------------------------------------------------ 1. what is on with these settings
def probe(cfg):
    """[(what, on, why it matters)]: the real core is built with cfg and every wall function is asked."""
    from autonomy.core import AutonomyCore
    cfg = load_probe(cfg)
    core = AutonomyCore(cfg)
    a = ask_everything(core)
    match = bool(core.slam is not None and walls_allowed(cfg))
    rows = [("position from a wall in view (ekf.wall_fix)", core.wall_fix is not None),
            ("position from matching the view with the map (slam)", match),
            ("loop closure on wall views (slam.loop_closure)", match and bool(cfg["slam"]["loop_closure"])),
            ("LiDAR scan-to-scan motion (odometry.fuse.lidar)", core.lodo is not None),
            ("walls drawn into the obstacle map (slam.use_prior_map)", a["prior"] > 3),
            ("virtual wall in front of the safety check, Nav2 hazards (arena_edge)", a["fence"] > 0),
            ("things beyond the walls ignored (arena_edge outside filter)", a["outside"] > 0),
            ("drop-offs inside the walls ignored (core._real_edges)", a["edges"] > 0),
            ("LiDAR compared with the walls (plausibility.lidar_walls)", a["check"] and core.f["lidar"] and not core.edge.acrylic),
            ("dig heading, next scoop, lanes clear of the walls (zone_run)", a["zone_run"]),
            ("search area ends at the walls (explore)", a["search"]),
            ("'outside the arena' shown (zones, display only)", a["zones"])]
    core.close() if hasattr(core, "close") else None
    return rows


def load_probe(cfg):
    """No saved files are read or written by the probe, and no thread is left behind."""
    import tempfile
    cfg["memory"].update(dir=tempfile.mkdtemp(prefix="nowall_"), load_map=False, autosave=False, resume_pose=False)
    cfg["runtime"]["vision_worker"] = "inline"
    cfg["yolo"]["enabled"] = cfg["features"]["yolo"] = False
    if cfg.get("ai"):
        cfg["ai"]["enabled"] = False
    return cfg


def also_look_at(cfg):
    """Not walls by name, but a judge may ask."""
    out = []
    if cfg["memory"]["load_map"] and walls_allowed(cfg):              # no_walls: the core does not load it
        out.append("memory.load_map is true: an obstacle map saved in an EARLIER run is loaded; walls and rocks seen then are in it")
    for k in ("terrain", "map3d"):
        if (cfg.get(k) or {}).get("enabled") and cfg[k].get("load", True) and walls_allowed(cfg):      # no_walls: the core does not load them
            out.append(f"{k}.load is true: ground and objects saved in an EARLIER run are loaded")
    if str((cfg.get("world") or {}).get("kind")) == "learned":
        out.append("world.kind is learned (a room, not the arena): the map of an EARLIER run is loaded. Set it to arena for the competition")
    if cfg["sim"].get("obstacles") or cfg["sim"].get("craters"):
        out.append(f"the arena file {cfg['world'].get('arena_file')} lists rocks / craters: obstacle positions must not be loaded (use config/arena_2026_zones.yaml)")
    if (cfg.get("vo") or {}).get("use_for_odometry"):
        out.append("camera odometry is on: it measures the rover's own motion from any still texture in view, which can include a wall or something behind it")
    return out


def report(cfg, title):
    allowed = walls_allowed(cfg)
    print(f"{title}\n  competition.no_walls = {not allowed}    competition.keep_in_box = {bool(box_marks(cfg))}")
    rows = probe(cfg)
    for what, on in rows:
        print(f"  {'USES WALLS' if on else 'off       '}  {what}")
    print("  allowed     stop for what the depth camera sees in front of the rover, whatever it is")
    print("  allowed     tags in the start zone")
    for s in also_look_at(cfg):
        print(f"  LOOK AT     {s}")
    return not allowed and not any(on for _, on in rows)


# ------------------------------------------------------------------------------------------------ what it costs
ARMS = {"walls": ("solid", {}),                                                                 # today's simulator runs
        "no_walls": ("solid", {"competition": {"no_walls": True}}),
        "clear_today": ("acrylic", {"arena_edge": {"walls": "acrylic"}}),                       # clear walls with today's field settings: virtual walls on
        "clear_no_walls": ("acrylic", {"arena_edge": {"walls": "acrylic"}, "competition": {"no_walls": True}}),
        "clear_box": ("acrylic", {"arena_edge": {"walls": "acrylic"}, "competition": {"no_walls": True, "keep_in_box": True}})}


def cost(case, seeds, arms, cycles, sim_limit, out):
    """One run after the other in this process (kinematic simulator, tools/zone_batch.py). One JSON line per run in `out`."""
    import zone_batch as B
    import zone_eval as Z
    make, score = Z.make_run, Z.score
    B.lower_priority()
    extra = {}

    def scored(rows, run, c, n):
        L, Wd = run["cfg"]["robot"]["length_m"], run["cfg"]["robot"]["width_m"]
        hits, inside, err = 0, False, []
        for r in rows:
            x, y, yaw = r["truth"]
            F = Z.footprint(x, y, yaw, L, Wd)
            now = min(F[:, 0].min(), F[:, 1].min(), c["W"] - F[:, 0].max(), c["H"] - F[:, 1].max()) <= 0.0
            hits, inside = hits + int(now and not inside), bool(now)
            err.append(math.hypot(r["pose"][0] - x, r["pose"][1] - y))
        s = score(rows, run, c, n)
        extra.update(wall_hits=hits, err_max=round(max(err), 3), err_p50=round(float(np.median(err)), 3), err_p95=round(float(np.percentile(err, 95)), 3),
                     yaw_max=s["yaw_err_max_deg"], dig_err=[d["pose_err"] for d in s["digs"]], dump_err=[d["pose_err"] for d in s["dumps"]])
        return s
    Z.score = scored
    try:
        with open(out, "a", encoding="utf-8") as fh:
            for seed in seeds:
                for arm in arms:
                    walls, ov = ARMS[arm]

                    def made(*a, _w=walls, **k):
                        r = make(*a, **k)
                        r["cfg"]["sim"]["walls"] = _w                         # what the simulated cameras see
                        return r
                    Z.make_run = made
                    extra.clear()
                    t0 = time.time()
                    r = B.run_case(case, seed, ov, cycles=cycles, sim_limit=sim_limit)
                    rec = dict(arm=arm, case=case, seed=seed, **extra, **{k: r[k] for k in ("state", "reason", "t", "digs", "dumps", "contacts", "wall_clear_m", "fails")},
                               wall_s=round(time.time() - t0))
                    fh.write(json.dumps(rec, default=float) + "\n")
                    fh.flush()
                    print(json.dumps(rec, default=float), flush=True)
    finally:
        Z.make_run, Z.score = make, score


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--profile", default="hardware", choices=("hardware", "webots"))
    ap.add_argument("--overrides", default="", help="a user_overrides file to use instead of config/user_overrides.yaml")
    ap.add_argument("--drive", type=float, default=0.0, help="also drive this many simulated seconds with trapped wall data")
    ap.add_argument("--cost", action="store_true", help="measure what the switch costs (kinematic simulator, slow)")
    ap.add_argument("--case", default="easy3:9x5")
    ap.add_argument("--seeds", nargs="+", type=int, default=[1, 2, 3])
    ap.add_argument("--arms", nargs="+", default=["walls", "no_walls", "clear_today", "clear_no_walls"], choices=list(ARMS))
    ap.add_argument("--cycles", type=int, default=2)
    ap.add_argument("--sim-limit", type=float, default=900.0)
    ap.add_argument("--out", default=os.path.join(ROOT, "logs", "no_walls_cost.jsonl"))
    a = ap.parse_args()
    if a.cost:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        return cost(a.case, a.seeds, a.arms, a.cycles, a.sim_limit, a.out)
    if a.overrides:
        import shutil
        import tempfile
        d = tempfile.mkdtemp(prefix="nowall_cfg_")
        shutil.copy(a.overrides, os.path.join(d, "user_overrides.yaml"))
        os.environ["CATERPILLAR_CONFIG_DIR"] = d
    os.environ["CATERPILLAR_NO_WALLS"] = "1"             # the proof is about a run started with --no-walls
    ok = report(load_config(profile=a.profile), f"1. Profile {a.profile}, settings {a.overrides or 'as saved on this computer'}")
    found = scan_source()
    bad = unknown_reads(found)
    print(f"2. Source: {len(found)} reads of the arena size in {len({r[:2] for r in found})} functions, {len(bad)} not explained")
    for r in bad:
        print(f"   NOT EXPLAINED  {r[0]}:{r[2]} {r[1]} ({r[3]})")
    ok = ok and not bad
    if a.drive > 0:
        try:
            guarded_drive(a.drive)
            print(f"3. Drove {a.drive:.0f} s (simulator) with trapped wall data: nothing touched it")
        except WallRead as e:
            ok = False
            print(f"3. TRAP: {e}")
    print("RESULT: the walls are not used" if ok else "RESULT: THE WALLS ARE USED, or a check failed (see above)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
