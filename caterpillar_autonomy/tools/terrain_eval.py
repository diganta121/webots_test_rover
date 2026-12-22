#!/usr/bin/env python3
"""Terrain evaluation harness (PLAN_v7 W7, SIM-03): the same scenarios on the same seeded terrain worlds under named configs.

    python tools/terrain_eval.py --worlds easy medium hard --configs D0 L --seeds 0 --out ../../v7data/terrain_eval/base
    python tools/terrain_eval.py --configs D0 D3 L --config-file d3.json     # D3 = whatever the lead puts in d3.json
    python tools/terrain_eval.py --report <out>                              # table from <out>/runs.jsonl
    python tools/terrain_eval.py --render-worlds <out>                        # height / truth-lethal map PNG per world with the scenarios
    python tools/terrain_eval.py --probe hard --out <dir>                     # Webots: depth at fixed poses vs the generator truth (SIM-02)
    python tools/terrain_eval.py --webots --worlds medium --scen T1 ...       # the same runs in headless Webots (one instance at a time)
    python tools/terrain_eval.py --webots --worlds easy --scen T1 --configs D0 RX --distro cac-jazzy   # RX rows: the ROS explorer
    python tools/terrain_eval.py --webots --worlds easy medium hard --configs RX2 --cycles 4 --out logs/eval/cycles   # 4 full cycles, 3-D map

Cycle mode (--cycles N > 0): one scenario per world, named C<N>, that starts at the robot pose already in worlds/v7_terrain_<world>.wbt
and has no goal. The run is the whole mission: stage 6 (mechanism on), mission {mode: cycle, cycles_total: N}, lidar off, depth on
(the sensors of D0 / RX) with the chosen config's overrides. It needs --webots (kinsim is not used for cycle runs). Its limits are
--cycle-limit (sim s, default 1800 = the 30 min competition run limit) and --cycle-wall (wall s, default 2400). Scoring: arrived = the mission is DONE; cycles_done = the
number of dump steps the mission has passed (plan index below the current step; the plan kinds come from /api/fsm, the step from
/api/state). The ROS runs (RX / RX2) also export RTAB-Map's 3-D cloud after `rover.sh down` (rtabmap-export on the run's database,
map3d = <out>/map3d_<world>_<scen>_<config>.ply, map3d_points; render it with tools/render_map3d.py).

Backends: kinsim (default, autonomy/sim/kinsim.py with sim.terrain from autonomy.sim.terrain.world_overrides) or --webots
(worlds/v7_terrain_<world>.wbt, made by tools/make_terrain_world.py from the same generator; temp world copy, temp config / data / log
folders, own dashboard port, teleport + reset_pose, wall-clock limit, the Webots process tree killed at the end).
--webots runs every config through run_webots, except a config that has "ros" (RX): those go through run_ros (see below).
RX needs --webots, a WSL distro (--distro, default cac-jazzy) with ros2_ws built and rtabmap_ros installed, and it runs one ROS
stack at a time (the RX runs go last, after the plain Webots runs). The ROS run is the explorer (`scripts/rover.sh up webots --nav
explorer`): RTAB-Map + Nav2 drive, our mission chooses the goal. The start pose is written into the world file (no teleport).

--randomize (Webots / ROS runs only): per run a random start heading (xy kept) and the preset rocks moved by up to --rand-move-m,
reproducible from (--rand-seed, world, scenario, run index); craters / bumps are baked into the terrain and stay where they are.
Records carry rand_seed, start_yaw and moved.

Configs (`CONFIGS`, extend / replace with --config-file JSON {name: {"stage": N, "overrides": {...}}}):
    D0  old 2D depth only (stage 4: camera, IMU, encoders, pose filter; depth on; LiDAR off)
    L   LiDAR on (stage 5), depth off: the reference
    LD  LiDAR + the old 2D depth
    D3  the terrain stack: a placeholder until the lead integrates it (= D0 + {"terrain": {"enabled": true}}); give the real set in
        --config-file
    RX  the ROS explorer (needs --webots): the same sensors as D0 (depth only, LiDAR off), RTAB-Map + Nav2 drive
Metrics per run (JSON line in <out>/runs.jsonl): arrived, state / reason, sim time, path length, min clearance to rocks (truth),
truth-lethal entries / time (any wheel contact in a truth-lethal cell; limits = sim.terrain.physical unless --truth-limits), terrain
failure events (step_blocked, fall, tip_over, high_centered), crater entries, collisions, max |roll| / |pitch|, time above tilt_warn,
and a path PNG.
"""
import argparse
import copy
import glob
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import traceback
import urllib.request
import zlib

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import tests  # noqa: F401,E402  (temp CATERPILLAR_CONFIG_DIR / DATA_DIR: never the owner's config or data)

import numpy as np  # noqa: E402
import render_map3d as R  # noqa: E402  (numpy-only PLY reader; matplotlib is imported only when a PNG is drawn)

from adapters import webots_env as E  # noqa: E402  (ENV_OVERRIDES only; no Webots import)
from autonomy.navigator import TargetTracker  # noqa: E402  (TargetTracker.standoff: the stand-off rule of the tags)
from autonomy.sim.terrain import WORLDS, deep_merge, lookup, world_overrides  # noqa: E402
from make_terrain_world import rock_z  # noqa: E402  (the rock node height, shared with the world generator)

CONFIGS = {
    "D0": {"stage": 4, "overrides": {"depth": {"enabled": True}}},
    "L": {"stage": 5, "overrides": {"depth": {"enabled": False}}},
    "LD": {"stage": 5, "overrides": {"depth": {"enabled": True}}},
    "D3": {"stage": 4, "overrides": {"depth": {"enabled": True}, "terrain": {"enabled": True}}},
    # the ROS explorer (run_ros): same sensors as D0 (depth only, LiDAR off); RTAB-Map + Nav2 drive, our mission decides the goal
    "RX": {"stage": 4, "overrides": {"depth": {"enabled": True}}, "ros": "explorer"},
    # RX with the core's tag-corrected pose as RTAB-Map's odometry (explorer.odom_source: fused); same dispatch as RX (the "ros" key)
    "RX2": {"stage": 4, "overrides": {"depth": {"enabled": True}, "explorer": {"odom_source": "fused"}}, "ros": "explorer"},
    # RX2 + the 3D terrain map: hills (slopes) the map judges walkable are erased from the 2D grid (no phantom walls); LiDAR is off in every RX
    "RX3": {"stage": 4, "overrides": {"depth": {"enabled": True}, "lidar": {"avoid_backoff_needs_known": False}, "terrain": {"enabled": True, "clear_slope_walls": True},
                                      "explorer": {"odom_source": "fused"}}, "ros": "explorer"},
    "RX4": {"stage": 4, "overrides": {"depth": {"enabled": True, "edge_detect": False}, "lidar": {"avoid_backoff_needs_known": False}, "terrain": {"enabled": True, "clear_slope_walls": True},
                                      "explorer": {"odom_source": "fused"}}, "ros": "explorer"},
}

# (start x, y, yaw), goal (x, y), what it tests. Worlds: autonomy/sim/terrain.PRESETS (positions jitter +-8 cm with the seed).
SCENARIOS = {
    "easy": {
        "T1": ((1.5, 2.5, 0.0), (7.8, 2.5), "straight over dunes and a 6 deg hill"),
        "T3": ((1.8, 1.45, 0.0), (5.6, 1.45), "along the 8 deg flank of the hill (side slope) past bumps"),
        "T6": ((3.2, 4.0, 0.0), (6.6, 4.4), "rock on uneven ground, over the 10 deg cross hill"),
    },
    "easy2": {
        "T1": ((1.5, 2.5, 0.0), (7.8, 2.5), "straight over the wide swell and past four rocks"),
        "T3": ((1.8, 1.45, 0.0), (5.6, 1.45), "along the low swell and around a bump"),
        "T6": ((3.2, 4.0, 0.0), (6.6, 4.4), "past the 45 deg cross hill to the north"),
    },
    "easy3": {
        "T1": ((1.5, 2.5, 0.0), (7.8, 2.5), "straight through eight small rocks and short dunes"),
        "T3": ((1.8, 1.45, 0.0), (5.6, 1.45), "over the low hill, between small bumps"),
        "T6": ((3.2, 4.0, 0.0), (6.6, 4.4), "across the 9 deg middle hill and a dip"),
    },
    "medium": {
        "T1": ((1.5, 2.5, 0.0), (7.9, 2.9), "straight over the 15 deg hill (climbable), crater near the goal line"),
        "T3": ((3.9, 3.3, 0.0), (8.0, 3.4), "along the 12 deg flank of the north bank (side slope)"),
        "T4": ((3.9, 0.7, 0.0), (7.9, 1.4), "crater field (bowls 30-34 deg walls)"),
        "T5": ((1.4, 1.3, 0.0), (4.1, 1.3), "8 cm step straight ahead (above the 6 cm a wheel climbs)"),
    },
    "hard": {
        "T2": ((2.0, 2.6, 0.0), (6.1, 2.3), "30 deg hill on the straight line (steeper than the 28 deg climb limit)"),
        "T3": ((1.9, 3.05, 0.0), (5.0, 4.6), "20 deg side slope of the bank, then past the 20 cm step block"),
        "T4": ((4.7, 1.05, 0.0), (7.9, 1.9), "deep craters (45 deg walls) and a 15 cm pit"),
        "T5": ((1.2, 1.1, 0.0), (4.5, 1.1), "ramp onto the platform, 20 cm drop-off edge straight ahead"),
    },
}


def _cfg(world, cfg_name, configs, start, extra=None):
    c = configs[cfg_name]
    ov = deep_merge(world_overrides(world), c.get("overrides") or {})
    ov = deep_merge(ov, extra or {})
    ov["start_pose"] = dict(x=start[0], y=start[1], yaw=start[2], sigma_m=0.1, sigma_yaw=0.05)
    return int(c.get("stage", 4)), ov


def _start_for(scen, seed):
    (x, y, yaw), _, _ = scen
    if seed:                                            # seeds > 0 jitter the start a little (same ground)
        rs = np.random.default_rng(100 + seed)
        x, y, yaw = x + rs.uniform(-0.1, 0.1), y + rs.uniform(-0.1, 0.1), yaw + rs.uniform(-0.15, 0.15)
    return (float(x), float(y), float(yaw))


# ------------------------------------------------------------------------------------------------------ --randomize (Webots / ROS)
# What is randomised per run: the start HEADING (xy kept) and the position of every preset rock (moved by up to --rand-move-m).
# Craters and bumps are baked into the terrain's ElevationGrid and the truth heights, so they are NOT moved (only rocks are separate
# nodes in the world file and discs in the truth); the report says so. The rng is derived from (rand seed, world, scenario, run index):
# crc32 of the names, because Python's hash() is salted per process.
def rand_rng(rand_seed, world, scen_name, idx):
    """Reproducible generator of one run: the same four values always give the same numbers, in any process."""
    return np.random.default_rng([int(rand_seed), zlib.crc32(world.encode("utf-8")), zlib.crc32(scen_name.encode("utf-8")), int(idx)])


def keep_points(cfg, start, clear_m):
    """(x, y, clear) points a moved rock centre must stay away from (distance >= rock radius + clear): the start pose (clear = the robot's
    half diagonal + clear_m), the tasks (start, excavate, dump) and the tags themselves and their stand-off points (the navigator's own
    stand-off rule, TargetTracker.standoff, with the configured mission offsets): clear_m each."""
    rb = cfg["robot"]
    pts = [(float(start[0]), float(start[1]), math.hypot(rb["length_m"], rb["width_m"]) / 2 + clear_m)]
    for t in (cfg.get("tasks") or {}).values():
        pts.append((float(t["x"]), float(t["y"]), clear_m))
    offsets = (cfg.get("mission") or {}).get("offsets") or {}
    for tid, m in cfg["markers"].items():
        tag = (float(m["x"]), float(m["y"]))
        pts.append((tag[0], tag[1], clear_m))
        off = offsets.get(tid) or {"distance_m": 1.0, "lateral_m": 0.0}
        sx, sy = TargetTracker.standoff(tag, float(m["normal_yaw"]), off)
        pts.append((sx, sy, clear_m))
    return pts


def plan_random_run(rng, start, rocks, bounds, keep, move_m, clear_m, edge_m, tries=50):
    """Pure. The random start heading and the moved rocks of one run.

    start (x, y, yaw); rocks: [dict x, y, r, ...]; bounds (x0, x1, y0, y1) of the arena; keep: keep_points(...) output.
    The heading is uniform in [0, 2 pi). Each rock draws up to `tries` points uniformly in a disc of radius move_m around its own centre
    and takes the first that keeps: inside the arena by r + edge_m, >= r + clear of every keep point, and >= r + r' + clear_m from every
    other rock (moved already, or still at its original centre). A rock without such a point stays where it is.
    Returns (x, y, yaw, moved rocks [dict copies], moved count = rocks whose centre changed)."""
    yaw = float(rng.uniform(0.0, 2.0 * math.pi))
    x0, x1, y0, y1 = bounds
    cur = [(float(o["x"]), float(o["y"])) for o in rocks]
    out = []
    for i, o in enumerate(rocks):
        r = float(o["r"])
        new = (float(o["x"]), float(o["y"]))
        for _ in range(tries):
            rad = move_m * math.sqrt(float(rng.uniform()))
            ang = float(rng.uniform(0.0, 2.0 * math.pi))
            cx, cy = o["x"] + rad * math.cos(ang), o["y"] + rad * math.sin(ang)
            if not (x0 + r + edge_m <= cx <= x1 - r - edge_m and y0 + r + edge_m <= cy <= y1 - r - edge_m):
                continue
            if any(math.hypot(cx - px, cy - py) < r + c for px, py, c in keep):
                continue
            if any(math.hypot(cx - ox, cy - oy) < r + float(rocks[j]["r"]) + clear_m for j, (ox, oy) in enumerate(cur) if j != i):
                continue
            new = (cx, cy)
            break
        cur[i] = new
        out.append(dict(o, x=new[0], y=new[1]))
    moved = sum(1 for o, n in zip(rocks, out) if (o["x"], o["y"]) != (n["x"], n["y"]))
    return float(start[0]), float(start[1]), yaw, out, moved


def move_rock_nodes(text, T, old_rocks, new_rocks):
    """The world text with the rock nodes (name "rock_<i>", i = index in the truth rock list, as make_terrain_world writes them) moved to
    the new centres: the node's translation line is rewritten (z = make_terrain_world.rock_z on the terrain). Unmoved rocks are untouched.
    Raises ValueError when a rock node is not in the text (the world and the truth rock list do not match)."""
    for i, (o, n) in enumerate(zip(old_rocks, new_rocks)):
        if (o["x"], o["y"]) == (n["x"], n["y"]):
            continue
        k = text.find(f'name "rock_{i}"')
        if k < 0:
            raise ValueError(f'the world has no node name "rock_{i}"')
        node = text.rfind("Solid {", 0, k)
        t = text.rfind("\n  translation ", node, k) if node >= 0 else -1
        if t < 0:
            raise ValueError(f"rock_{i}: no translation line in its node")
        e = text.index("\n", t + 1)
        line = f"\n  translation {n['x']:.3f} {n['y']:.3f} {rock_z(T, n):.4f}"
        text = text[:t] + line + text[e:]
    return text


def randomize_run(world, scen_name, idx, args, start, text):
    """--randomize for one run: the run's start (new heading, same xy), its world text (rocks moved), its Terrain (T.rocks moved: the
    truth and the clearance use these) and its truth layers. Returns dict(start, text, T, layers, rand_seed, start_yaw, moved)."""
    from autonomy.config import load_config
    from autonomy.sim.terrain import Terrain
    cfg = load_config(profile="webots", overrides=world_overrides(world))
    T = Terrain.from_config(cfg)
    rng = rand_rng(args.rand_seed, world, scen_name, idx)
    bounds = (T.x0, T.x1, T.y0, T.y1)
    x, y, yaw, rocks, moved = plan_random_run(rng, start, T.rocks, bounds, keep_points(cfg, start, args.rand_clear_m),
                                              args.rand_move_m, args.rand_clear_m, args.rand_edge_m)
    text = move_rock_nodes(text, T, T.rocks, rocks)
    T.rocks = rocks
    return dict(start=(x, y, yaw), text=text, T=T, layers=run_layers(T, args), rand_seed=int(args.rand_seed),
                start_yaw=round(yaw, 4), moved=moved)


def rand_record(rnd, start):
    """The randomisation fields of a result record (also for runs without --randomize: rand_seed None, moved 0)."""
    if rnd is None:
        return dict(rand_seed=None, start_yaw=round(float(start[2]), 4), moved=0)
    return dict(rand_seed=rnd["rand_seed"], start_yaw=rnd["start_yaw"], moved=rnd["moved"])


def world_start(text):
    """(x, y, yaw) of the top-level Robot node of a world file: its translation line and its rotation about z (the rotation axis must be
    +z or -z, as the terrain worlds have it: `rotation 0 0 1 <yaw>`). Raises ValueError when the lines are not there."""
    head = re.search(r"^Robot \{", text, re.M)
    if head is None:
        raise ValueError("no top-level 'Robot {' node in the world")
    tr = re.compile(r"^  translation (\S+) (\S+) (\S+)\s*$", re.M).search(text, head.end())
    rot = re.compile(r"^  rotation (\S+) (\S+) (\S+) (\S+)\s*$", re.M).search(text, head.end())
    if tr is None or rot is None:
        raise ValueError("the Robot node has no translation / rotation line")
    ax, ay, az, angle = (float(v) for v in rot.groups())
    if abs(abs(az) - 1.0) > 1e-6 or abs(ax) > 1e-6 or abs(ay) > 1e-6:
        raise ValueError(f"the Robot rotation is not about the z axis: {rot.group(0).strip()}")
    return (float(tr.group(1)), float(tr.group(2)), angle * (1.0 if az > 0 else -1.0))


WORLD_SUFFIX = ""      # --world-suffix: use worlds/v7_terrain_<world><suffix>.wbt (same config / truth, e.g. the _tagoff variant)


def world_text(world):
    """The text of worlds/v7_terrain_<world>.wbt."""
    with open(os.path.join(ROOT, "worlds", f"v7_terrain_{world}{WORLD_SUFFIX}.wbt"), encoding="utf-8") as fh:
        return fh.read()


def cycle_scenario(world, n):
    """The one cycle scenario of a world: name C<n>, start = the robot pose in the world file, no goal (the mission is the goal)."""
    x, y, yaw = world_start(world_text(world))
    return f"C{n}", ((x, y, yaw), None, f"{n} full mission cycles (excavate, dump) from the world's start pose")


def zones_for(world, args):
    """mission.zones values for a world from --zones (a JSON object or a file: {"<world>" or "*": {"excavation": {x_m, y_m, tol_m}, "dump": {...}}}).
    {} when --zones is not given (the tag-based cycle plan runs)."""
    spec = getattr(args, "zones", None)
    if not spec:
        return {}
    if os.path.isfile(spec):
        with open(spec, encoding="utf-8") as fh:
            spec = fh.read()
    table = json.loads(spec)
    return dict(table.get(world) or table.get("*") or {})


def run_setup(world, cfg_name, configs, start, goal, args):
    """(stage, overrides) of one Webots / ROS run, the same for both backends. goal None = a cycle run: stage 6, mission cycle mode
    with args.cycles cycles, no waypoints or plan, lidar off (depth on, from the config). A goal run drives to the goal (tour of one)."""
    stage, ov = _cfg(world, cfg_name, configs, start)
    ov.pop("sim", None)                                   # the ground is the world file's, not kinsim's
    if goal is None:
        stage = 6
        ov["features"] = dict(ov.get("features") or {}, lidar=False)
        ov["mission"] = dict(ov.get("mission") or {}, mode="cycle", cycles_total=int(args.cycles))
        ov["mission"].pop("plan", None)
        zc = zones_for(world, args)
        if zc:                                            # zone mission: offsets from the start pose, no tag search
            ov["mission"]["zones"] = dict(ov["mission"].get("zones") or {}, enabled=True, **zc)
    else:
        ov["waypoints"] = {"goal": dict(x=goal[0], y=goal[1], yaw=None, tol_m=args.goal_tol, pass_through=False)}
        ov.setdefault("mission", {})["plan"] = [dict(kind="goto_waypoint", target="w:goal")]
    ov.setdefault("depth", {})["sim_noise"] = [0.002, 0.001]
    if getattr(args, "max_link_resumes", None) is not None:   # sim link stalls (rtabmap load) are not real motor losses
        ov.setdefault("autonomy", {})["max_link_resumes"] = int(args.max_link_resumes)
    return stage, ov


class CycleCounter:
    """cycles_done of a cycle run: the dump steps the mission has passed = plan steps of kind dump with an index below the current step.
    The plan kinds come from /api/fsm (plan.steps) and are fetched again when the plan length changes (recovery appends steps)."""

    def __init__(self, fetch_fsm):
        self.fetch_fsm, self.kinds, self.last = fetch_fsm, [], None

    def update(self, st):
        """st: the /api/state answer (mission step / steps). Returns cycles_done (also kept as .last); None before the first step."""
        n, step = st.get("steps"), st.get("step")
        if n is None or step is None:
            return self.last
        if int(n) != len(self.kinds):
            try:
                self.kinds = [s.get("kind") for s in self.fetch_fsm()["plan"]["steps"]]
            except Exception:
                return self.last
        self.last = sum(1 for k in self.kinds[:int(step)] if k == "dump")
        return self.last


def _final_err(fin, goal):
    """Distance of the last recorded truth pose to the goal (None for a run without one: cycle runs)."""
    if fin is None or goal is None:
        return None
    return round(math.hypot(fin[1] - goal[0], fin[2] - goal[1]), 2)


def footprint(x, y, yaw, L, W):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(0, 0)] + [(sx * L / 2, sy * W / 2) for sx in (-1, 1) for sy in (-1, 1)]
    return np.array([(x + c * a - s * b, y + s * a + c * b) for a, b in pts])


def score_path(path, layers, rocks, L, W, dt=None, gap_s=1.0):
    """path: [(t, x, y, yaw, ...)] -> (lethal entries, lethal time, path length, min clearance) against the TRUTH layers.
    An entry = the footprint (centre + 4 corners) touches a truth-lethal cell after being clear of them for >= gap_s (so touching
    the same edge on and off while stopped counts once)."""
    entries, ltime, last_in = 0, 0.0, None
    for k, p in enumerate(path):
        f = footprint(p[1], p[2], p[3], L, W)
        now = bool(lookup(layers, f[:, 0], f[:, 1]).any())
        step = (path[k + 1][0] - p[0]) if k + 1 < len(path) else 0.0
        if now:
            if last_in is None or p[0] - last_in > gap_s:
                entries += 1
            last_in = p[0]
            ltime += step
    plen = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(path, path[1:]))
    clear = min((math.hypot(p[1] - o["x"], p[2] - o["y"]) - o["r"] for p in path for o in rocks), default=None)
    return entries, ltime, plen, clear


def plot_run(png, layers, path, start, goal, events, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ext = [layers["x0"] - layers["res"] / 2, layers["x0"] + (layers["nx"] - 0.5) * layers["res"],
           layers["y0"] - layers["res"] / 2, layers["y0"] + (layers["ny"] - 0.5) * layers["res"]]
    fig, ax = plt.subplots(figsize=(10, 6))
    im = ax.imshow(layers["h"], origin="lower", extent=ext, cmap="terrain", vmin=-0.25, vmax=0.5)
    leth = np.ma.masked_where(~layers["lethal"], layers["reason"].astype(float))
    ax.imshow(leth, origin="lower", extent=ext, cmap="autumn", alpha=0.75, vmin=1, vmax=7)
    if path:
        P = np.array([(p[1], p[2]) for p in path])
        ax.plot(P[:, 0], P[:, 1], "-", color="blue", lw=1.8)
    ax.plot(start[0], start[1], "go", ms=9)
    if goal is not None:
        ax.plot(goal[0], goal[1], "m*", ms=14)
    for e in events or []:
        ax.plot(e["x"], e["y"], "kx", ms=11, mew=2.5)
        ax.annotate(e["kind"], (e["x"], e["y"]), fontsize=8, xytext=(4, 4), textcoords="offset points")
    fig.colorbar(im, ax=ax, label="height (m); red-yellow = truth lethal")
    ax.set_title(title, fontsize=9)
    ax.set_aspect("equal")
    fig.tight_layout()
    fig.savefig(png, dpi=80)
    plt.close(fig)


def run_layers(T, args):
    """The truth layers of a Terrain (its CURRENT rock list) with the --truth-limits of the command line."""
    lim = json.loads(args.truth_limits) if args.truth_limits else None
    return T.truth_layers(lim)


def truth_for(world, args):
    from autonomy.config import load_config
    from autonomy.sim.terrain import Terrain
    cfg = load_config(profile="webots", overrides=world_overrides(world))
    T = Terrain.from_config(cfg)
    return cfg, T, run_layers(T, args)


# ------------------------------------------------------------------------------------------------------ kinsim backend
def run_kinsim(world, scen_name, cfg_name, seed, args, configs):
    from tests.harness import run_mission
    scen = SCENARIOS[world][scen_name]
    start = _start_for(scen, seed)
    goal = scen[1]
    stage, ov = _cfg(world, cfg_name, configs, start)
    path, t_wall = [], time.time()
    every = max(1, int(round(0.2 / args.dt)))

    def setup(cfg, io, core):
        cfg["waypoints"] = {"goal": dict(x=goal[0], y=goal[1], yaw=None, tol_m=args.goal_tol, pass_through=False)}
        cfg["mission"]["plan"] = [dict(kind="goto_waypoint", target="w:goal")]
        core.mission.reload_plan()

    def hook(i, t, cfg, io, core, cmd):
        if i % every == 0:
            s = io.sim
            path.append((round(t, 2), s.x, s.y, s.yaw, s.z, s.roll_extra, s.pitch_extra))

    r = run_mission(stage=stage, seed=seed, secs=args.sim_limit, start=dict(x=start[0], y=start[1], yaw=start[2], sigma_m=0.1, sigma_yaw=0.05),
                    overrides=ov, dt=args.dt, setup=setup, hook=hook, stop_when=lambda core, io: getattr(io.sim, "tipped", False))
    sim, cfg = r["io"].sim, r["core"].cfg
    rec = _record(world, scen_name, cfg_name, seed, start, goal, path, sim.terrain, cfg, args, every * args.dt)
    fails = [e for e in sim.terrain_events if e["kind"] in ("step_blocked", "fall", "tip_over", "high_centered")]
    rec.update(backend="kinsim", arrived=r["state"] == "DONE", state=r["state"], reason=(r["reason"] or "")[:160], t=r["t"],
               collided=bool(r["collided"]), terrain_fail=len(fails), events=sim.terrain_events[:40],
               craters=sum(1 for e in sim.terrain_events if e["kind"] == "crater"), max_roll_deg=round(sim.max_roll, 1),
               max_pitch_deg=round(sim.max_pitch, 1), tilt_warn_s=round(sim.tilt_warn_s, 1), wall_s=round(time.time() - t_wall, 1))
    rec["final_err_m"] = round(math.hypot(sim.x - goal[0], sim.y - goal[1]), 2)
    if args.png:
        plot_run(rec["png"], args._layers[world], path, start, goal, sim.terrain_events,
                 f"{world} {scen_name} {cfg_name} seed {seed}: {'ARRIVED' if rec['arrived'] else rec['state']} t={rec['t']} "
                 f"lethal entries {rec['lethal_entries']} fails {rec['terrain_fail']} coll {rec['collided']}\n{scen[2]}")
    return rec


def _record(world, scen_name, cfg_name, seed, start, goal, path, T, cfg, args, dt, layers=None):
    rb = cfg["robot"]
    layers = args._layers[world] if layers is None else layers             # a --randomize run has its own truth (moved rocks)
    rocks = list(T.rocks) + [o for o in cfg["sim"].get("obstacles", []) if o not in T.rocks]
    entries, ltime, plen, clear = score_path(path, layers, rocks, rb["length_m"], rb["width_m"], dt)
    tag = f"{world}_{scen_name}_{cfg_name}_s{seed}"
    return dict(world=world, scen=scen_name, config=cfg_name, seed=seed, start=[round(v, 3) for v in start], goal=None if goal is None else list(goal),
                path_m=round(plen, 2), clearance_m=None if clear is None else round(clear, 2), lethal_entries=entries,
                lethal_s=round(ltime, 1), png=os.path.join(args.out, tag + ".png"), truth_limits=layers["limits"],
                path=[[round(v, 3) for v in p[:4]] for p in path])            # (t, x, y, yaw) every 0.2 s: re-score with other limits


# ------------------------------------------------------------------------------------------------------ Webots backend
def webots_world(world, edit=None):
    """A Webots launcher (tools/webots_calib_check.Webots) on a temp copy of worlds/v7_terrain_<world>.wbt (+ its texture)."""
    import shutil
    from webots_calib_check import Webots
    src = os.path.join(ROOT, "worlds", f"v7_terrain_{world}{WORLD_SUFFIX}.wbt")
    text = open(src, encoding="utf-8").read()
    if edit:
        text = edit(text)
    return text, lambda wb: shutil.copytree(os.path.join(ROOT, "worlds", "textures"), os.path.join(wb.dir, "worlds", "textures"),
                                            dirs_exist_ok=True), Webots


def run_webots(world, scen_name, cfg_name, seed, args, configs, idx):
    from autonomy.config import load_config
    from autonomy.sim.terrain import Terrain
    scen = SCENARIOS[world][scen_name]
    start = _start_for(scen, seed)
    goal = scen[1]
    cycle = goal is None
    text, prep, Webots = webots_world(world)
    rnd = randomize_run(world, scen_name, idx, args, start, text) if args.randomize else None
    if rnd is not None:                                   # the run's own start heading, world (rocks moved) and truth
        start, text = rnd["start"], rnd["text"]
    layers = rnd["layers"] if rnd is not None else args._layers[world]
    stage, ov = run_setup(world, cfg_name, configs, start, goal, args)
    sim_limit, wall_limit = (args.cycle_limit, args.cycle_wall) if cycle else (args.sim_limit, args.wall_limit)
    logdir = tempfile.mkdtemp(prefix="tereval_log_")
    os.environ["CATERPILLAR_LOG_DIR"] = logdir
    wb = Webots(f"ter{idx}", edit=lambda _t: text, overrides=ov, port=args.port, stage=stage)
    prep(wb)
    cfg = load_config(profile="webots", overrides=world_overrides(world))
    T = rnd["T"] if rnd is not None else Terrain.from_config(cfg)
    rec, path, t_wall, st = {}, [], time.time(), {}
    counter = CycleCounter(lambda: wb.get("/api/fsm")) if cycle else None
    try:
        wb.start()
        time.sleep(2.0)
        wb.cmd("teleport", dict(x=start[0], y=start[1], yaw=start[2]))
        time.sleep(1.0)
        wb.cmd("reset_pose")                              # the IMU zero / filter belong to the world's start pose otherwise
        time.sleep(0.5)
        wb.cmd("start")
        while time.time() - t_wall < wall_limit:
            try:
                st = wb.state()
            except Exception:
                time.sleep(0.5)
                continue
            tr = st.get("truth")
            if tr:
                path.append((float(st.get("t") or 0.0), tr[0], tr[1], tr[2]))
            if counter is not None:
                counter.update(st)
            if st.get("mission") in ("DONE", "FAULT") or float(st.get("t") or 0.0) > sim_limit:
                break
            time.sleep(args.poll)
        rec = _record(world, scen_name, cfg_name, seed, start, goal, path, T, cfg, args, 0.0, layers)
        fin = path[-1] if path else None
        rec.update(backend="webots", arrived=st.get("mission") == "DONE", state=st.get("mission"), reason=(st.get("reason") or "")[:160],
                   t=round(float(st.get("t") or 0.0), 1), final_err_m=_final_err(fin, goal),
                   wall_s=round(time.time() - t_wall), log_dir=logdir, **rand_record(rnd, start))
        if cycle:
            rec.update(cycles_done=counter.last, steps_total=st.get("steps"), step_reached=st.get("step"))
        if args.png:
            plot_run(rec["png"].replace(".png", "_webots.png"), layers, path, start, goal, [],
                     f"WEBOTS {world} {scen_name} {cfg_name} seed {seed}: {'ARRIVED' if rec['arrived'] else rec['state']} t={rec['t']} "
                     f"lethal entries {rec['lethal_entries']}\n{scen[2]}")
    except Exception as e:
        rec.update(world=world, scen=scen_name, config=cfg_name, seed=seed, backend="webots", error=repr(e)[:300], **rand_record(rnd, start))
    finally:
        wb.stop()
        os.environ.pop("CATERPILLAR_LOG_DIR", None)
    return rec


# ------------------------------------------------------------------------------------------------------ ROS explorer backend (RX)
ALIGN_TAG = "ALIGN "                          # brain_node's log line: "ALIGN " + JSON {"rtab": [x, y, yaw] | null, "core": ..., "truth": [x, y, yaw] | null}
RTAB_UP = 'ALIGN {"rtab": ['                  # present once RTAB-Map gives the map -> base_link pose
ROS_ENV_MAX = 30000                           # Windows environment block is ~32 KB: a longer override JSON cannot reach WSL
RTAB_DB_ENV = "CATERPILLAR_RTAB_DB"           # = ros2_ws caterpillar_ros/params.RTAB_DB_ENV: RTAB-Map's database path (a WSL path), one per run
# the 3-D export after `rover.sh down`: the assembled cloud of the run's database, voxel 3 cm (rtabmap-export --help in WSL, jazzy); the
# output is <out>/map3d_cloud.ply
RTAB_EXPORT = "rtabmap-export --cloud --voxel 0.03 --output map3d --output_dir {out} {db}"


def win_to_wsl(path):
    """A Windows path -> the same folder as WSL sees it: C:\\Users\\x -> /mnt/c/Users/x. Pure string work (no OS calls)."""
    p = str(path).replace("\\", "/")
    if len(p) >= 2 and p[1] == ":" and p[0].isalpha():
        return f"/mnt/{p[0].lower()}{p[2:]}"
    return p


def place_robot(text, x, y, z, yaw):
    """The world text with the Robot node's translation and rotation lines replaced (the first ones after the top-level `Robot {`).
    ROS mode has no teleport, so the start pose is written into the world. Raises ValueError when the lines are not there."""
    head = re.search(r"^Robot \{", text, re.M)
    if head is None:
        raise ValueError("no top-level 'Robot {' node in the world")
    tr = re.compile(r"^  translation [^\n]*$", re.M).search(text, head.end())
    rot = re.compile(r"^  rotation [^\n]*$", re.M).search(text, tr.end()) if tr else None
    if tr is None or rot is None or rot.start() - tr.end() > 200:
        raise ValueError("the Robot node has no translation line followed by its rotation line")
    return (text[:tr.start()] + f"  translation {x:.4f} {y:.4f} {z:.4f}" + text[tr.end():rot.start()]
            + f"  rotation 0 0 1 {yaw:.5f}" + text[rot.end():])


def align_errors(lines):
    """RTAB-Map's map frame vs the simulator truth, from the brain's ALIGN log lines (text lines of ros.log; other lines are skipped).
    The map frame starts at the odometry origin, so the two are compared by DISPLACEMENTS: the RTAB-Map displacement since the first
    line that has both an rtab and a truth pose, turned by (truth yaw0 - rtab yaw0), against the truth displacement since that line.
    Returns align_n (such lines), align_err_mean_m and align_err_max_m (None when there are none)."""
    samples = []
    for line in lines:
        i = line.find(ALIGN_TAG)
        if i < 0:
            continue
        try:
            d = json.loads(line[i + len(ALIGN_TAG):])
        except ValueError:
            continue
        if not isinstance(d, dict) or d.get("rtab") is None or d.get("truth") is None:
            continue
        samples.append(([float(v) for v in d["rtab"][:3]], [float(v) for v in d["truth"][:3]]))
    out = dict(align_n=len(samples), align_err_mean_m=None, align_err_max_m=None)
    if not samples:
        return out
    (rx0, ry0, ryaw0), (tx0, ty0, tyaw0) = samples[0][0], samples[0][1]
    a = tyaw0 - ryaw0
    c, s = math.cos(a), math.sin(a)
    errs = []
    for rt, tr in samples:
        dx, dy = rt[0] - rx0, rt[1] - ry0
        errs.append(math.hypot(c * dx - s * dy - (tr[0] - tx0), s * dx + c * dy - (tr[1] - ty0)))
    out.update(align_err_mean_m=round(sum(errs) / len(errs), 3), align_err_max_m=round(max(errs), 3))
    return out


def ros_cmd(args, distro="", stack=ROOT):
    """The command line of `scripts/rover.sh <args>`: straight in bash on Linux, through `wsl -d <distro>` on Windows."""
    if os.name != "nt":
        return ["bash", os.path.join(stack, "scripts", "rover.sh"), *args]
    return ["wsl", "-d", distro, "--", "bash", f"{win_to_wsl(stack)}/scripts/rover.sh", *args]


def ros_shell(line, distro=""):
    """A bash line with ROS sourced, on Linux directly or in WSL."""
    line = f"source /opt/ros/jazzy/setup.bash && {line}"
    return ["bash", "-c", line] if os.name != "nt" else ["wsl", "-d", distro, "--", "bash", "-lc", line]


def _wslenv(existing, passed=(E.ENV_OVERRIDES,)):
    """WSLENV with the given variables passed into WSL (kept: whatever the user already had). Values are WSL paths or JSON: no /p flag."""
    names = [p for p in (existing or "").split(":") if p]
    for var in passed:
        if not any(p.split("/")[0] == var for p in names):
            names.append(var)
    return ":".join(names)


def export_map3d(distro, db_win, out_win, dest):
    """After `rover.sh down` (RTAB-Map saved its database): export the assembled cloud of the run's database in WSL with rtabmap-export
    (RTAB_EXPORT), copy the PLY to dest. Returns dict(map3d=dest, map3d_points=n) or dict(map3d_error=why)."""
    if not os.path.exists(db_win):
        return dict(map3d_error="no RTAB-Map database was saved (the rtabmap node did not write one)")
    os.makedirs(out_win, exist_ok=True)
    cmd = RTAB_EXPORT.format(out=win_to_wsl(out_win), db=win_to_wsl(db_win))
    r = subprocess.run(ros_shell(cmd, distro),
                       capture_output=True, timeout=900, encoding="utf-8", errors="replace")
    plys = sorted(glob.glob(os.path.join(out_win, "*.ply")))
    if r.returncode or not plys:
        return dict(map3d_error=f"rtabmap-export exit {r.returncode}, {len(plys)} PLY: {(r.stderr or r.stdout or '')[-200:]}")
    shutil.copyfile(plys[0], dest)
    return dict(map3d=dest, map3d_points=int(R.read_ply(dest)["xyz"].shape[0]))


def _api(port, path, body=None, timeout=20):
    """GET (body None) or POST JSON to the brain's dashboard API on 127.0.0.1 (the answers webots_calib_check.Webots reads)."""
    data = None if body is None else json.dumps(body).encode("utf-8")
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=data, headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(req, timeout=timeout).read())


def _wait_until(ok, timeout_s, poll_s, alive=None):
    """Poll ok() until it is true (False on timeout). alive() returning False ends the wait at once (the ROS stack exited)."""
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        if alive is not None and not alive():
            return False
        try:
            if ok():
                return True
        except Exception:
            pass
        time.sleep(poll_s)
    return False


def _read(path):
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            return fh.read()
    except OSError:
        return ""


def run_ros(world, scen_name, cfg_name, seed, args, configs, idx):
    """The RX backend: the ROS explorer (`scripts/rover.sh up webots --nav explorer`, RTAB-Map + Nav2 in WSL) drives the headless Webots
    world while our mission picks the goal. Webots runs the controller as the hardware host (CATERPILLAR_IO_SERVER=1); the ROS nodes get the
    SAME overrides through the CATERPILLAR_OVERRIDES variable (common.load_for, ROS invariant b). No teleport: the start pose is written
    into the world file. The ROS stack is always stopped (rover.sh down) and Webots too. The ALIGN lines of ros.log give the RTAB-Map vs
    truth error (align_errors). The ROS log is kept (ros_log in the record)."""
    from autonomy.config import load_config
    from autonomy.sim.terrain import Terrain
    from webots_launch import WebotsRun, stop_process_tree
    scen = SCENARIOS[world][scen_name]
    start = _start_for(scen, seed)
    goal = scen[1]
    cycle = goal is None
    rnd = randomize_run(world, scen_name, idx, args, start, world_text(world)) if args.randomize else None
    if rnd is not None:                                   # the run's own start heading, world (rocks moved) and truth
        start = rnd["start"]
    stage, ov = run_setup(world, cfg_name, configs, start, goal, args)
    sim_limit, wall_limit = (args.cycle_limit, args.cycle_wall) if cycle else (args.sim_limit, args.wall_limit)
    cfg = load_config(profile="webots", overrides=world_overrides(world))
    T = rnd["T"] if rnd is not None else Terrain.from_config(cfg)
    layers = rnd["layers"] if rnd is not None else args._layers[world]
    z = float(T.height(start[0], start[1])) + 0.002
    text = place_robot(rnd["text"] if rnd is not None else world_text(world), start[0], start[1], z, start[2])
    tmp = tempfile.mkdtemp(prefix="tereval_ros_")
    ros_log = os.path.join(tmp, "ros.log")
    db_win, out3d = os.path.join(tmp, "rtabmap.db"), os.path.join(tmp, "map3d")      # this run's RTAB-Map database and its 3-D export
    down = ros_cmd(["down"], args.distro)
    rec, path, st, t_wall, ros, ros_out, wb, note = {}, [], {}, time.time(), None, None, None, ""
    counter = CycleCounter(lambda: _api(port, "/api/fsm", timeout=20)) if cycle else None
    port = int(cfg["dashboard"]["port"])
    try:
        overrides_json = json.dumps(ov)
        if len(overrides_json) > ROS_ENV_MAX:
            raise ValueError(f"the overrides are {len(overrides_json)} characters; the environment carries at most {ROS_ENV_MAX}")
        wb = WebotsRun(f"rx{idx}", world_text=text, overrides=ov, dashboard=False, realtime=True, autostart=False, stage=stage,
                       env={"CATERPILLAR_IO_SERVER": "1"})
        shutil.copytree(os.path.join(ROOT, "worlds", "textures"), os.path.join(wb.dir, "worlds", "textures"), dirs_exist_ok=True)
        wb.start(ready=lambda: True)                          # the controller serves the ROS nodes; they connect when they start
        ros_out = open(ros_log, "w", encoding="utf-8")
        ros_env = dict(os.environ, CATERPILLAR_OVERRIDES=overrides_json, CATERPILLAR_RTAB_DB=win_to_wsl(db_win),
                       WSLENV=_wslenv(os.environ.get("WSLENV"), (E.ENV_OVERRIDES, RTAB_DB_ENV)))
        ros = subprocess.Popen(ros_cmd(["up", "webots", "--no-server", "--nav", "explorer", *([] if args.show else ["--no-rviz"]), "--no-gui",
                                        "--stage", str(stage)], args.distro),
                               env=ros_env, stdout=ros_out, stderr=subprocess.STDOUT, start_new_session=os.name != "nt")
        poll = max(float(args.poll), 0.5)
        alive = lambda: ros.poll() is None                    # noqa: E731
        def api_answers():
            _api(port, "/api/state", timeout=5)
            return True

        if not _wait_until(api_answers, args.ros_ready_s, poll, alive):
            raise RuntimeError(f"the brain's dashboard did not answer on {port} in {args.ros_ready_s:.0f} s "
                               f"(ros exit {ros.poll()}; log {ros_log})")
        if not _wait_until(lambda: RTAB_UP in _read(ros_log), args.rtab_ready_s, poll, alive):
            raise RuntimeError(f"rtabmap not up: no RTAB-Map pose in ros.log after {args.rtab_ready_s:.0f} s (log {ros_log})")
        _api(port, "/api/cmd", {"name": "start", "arg": None})
        while time.time() - t_wall < wall_limit:
            if not alive():
                note = f"ROS stack exited ({ros.returncode})"
                break
            try:
                st = _api(port, "/api/state", timeout=10)
            except Exception:
                time.sleep(0.5)
                continue
            tr = st.get("truth")
            if tr:
                path.append((float(st.get("t") or 0.0), tr[0], tr[1], tr[2]))
            if counter is not None:
                counter.update(st)
            if st.get("mission") in ("DONE", "FAULT") or float(st.get("t") or 0.0) > sim_limit:
                break
            time.sleep(poll)
        rec = _record(world, scen_name, cfg_name, seed, start, goal, path, T, cfg, args, 0.0, layers)
        fin = path[-1] if path else None
        rec.update(backend="ros-explorer", arrived=st.get("mission") == "DONE", state=st.get("mission"),
                   reason=(note or st.get("reason") or "")[:160], t=round(float(st.get("t") or 0.0), 1),
                   final_err_m=_final_err(fin, goal), wall_s=round(time.time() - t_wall), ros_log=ros_log, **rand_record(rnd, start))
        if cycle:
            rec.update(cycles_done=counter.last, steps_total=st.get("steps"), step_reached=st.get("step"))
        rec.update(align_errors(_read(ros_log).splitlines()))
        if args.png:
            plot_run(rec["png"].replace(".png", "_ros.png"), layers, path, start, goal, [],
                     f"ROS-EXPLORER {world} {scen_name} {cfg_name} seed {seed}: {'ARRIVED' if rec['arrived'] else rec['state']} "
                     f"t={rec['t']} lethal entries {rec['lethal_entries']} align {rec['align_err_mean_m']} m\n{scen[2]}")
    except Exception as e:
        rec.update(world=world, scen=scen_name, config=cfg_name, seed=seed, backend="ros-explorer", error=repr(e)[:300], ros_log=ros_log,
                   trace=traceback.format_exc()[-600:], **rand_record(rnd, start))
    finally:
        try:
            r = subprocess.run(down, capture_output=True, timeout=60)
            if r.returncode:
                rec["down_error"] = f"rover.sh down exit {r.returncode}"
        except (OSError, subprocess.TimeoutExpired) as e:
            rec["down_error"] = repr(e)[:200]
        if ros is not None and ros.poll() is None:
            stop_process_tree(ros, 10.0)                      # the wsl.exe process; the WSL side was stopped by `down`
        if ros_out is not None:
            ros_out.close()
        if wb is not None:
            wb.stop()
        if ros is not None:                                   # `down` saved the RTAB-Map database: export its 3-D cloud
            try:
                rec.update(export_map3d(args.distro, db_win, out3d, os.path.join(args.out, f"map3d_{world}_{scen_name}_{cfg_name}.ply")))
            except Exception as e:
                rec["map3d_error"] = repr(e)[:200]
    return rec


def probe_webots(world, out, poses=None, timeout=240):
    """Depth at fixed poses in headless Webots -> world points (camera pose from the supervisor) vs the generator's height: the
    SIM-02 acceptance check (RMS < 3 cm within 2.5 m). Returns a dict of numbers; saves PNGs of depth / gray / error."""
    import shutil
    import subprocess
    from autonomy.config import load_config
    from autonomy.sim.terrain import Terrain
    from webots_calib_check import WEBOTS
    cfg = load_config(profile="webots", overrides=world_overrides(world))
    T = Terrain.from_config(cfg)
    poses = poses or {"easy": [(2.4, 2.5, 0.0), (5.5, 2.0, 1.2)], "easy2": [(2.4, 2.5, 0.0), (5.5, 2.0, 1.2)],
                      "easy3": [(2.4, 2.5, 0.0), (5.5, 2.0, 1.2)],"medium": [(2.6, 2.5, 0.0), (4.6, 0.9, 0.0), (1.8, 1.3, 0.0)],
                      "hard": [(2.2, 2.6, 0.0), (1.8, 1.1, 0.0), (5.0, 1.2, 0.0)]}[world]
    d = tempfile.mkdtemp(prefix=f"terprobe_{world}_")
    os.makedirs(os.path.join(d, "worlds"))
    os.makedirs(os.path.join(d, "controllers", "terrain_probe"))
    shutil.copytree(os.path.join(ROOT, "worlds", "textures"), os.path.join(d, "worlds", "textures"))
    shutil.copytree(os.path.join(ROOT, "aprilTags"), os.path.join(d, "aprilTags"))
    shutil.copy(os.path.join(ROOT, "tools", "terrain_probe_ctrl.py"), os.path.join(d, "controllers", "terrain_probe", "terrain_probe.py"))
    text = open(os.path.join(ROOT, "worlds", f"v7_terrain_{world}{WORLD_SUFFIX}.wbt"), encoding="utf-8").read()
    text = text.replace('controller "caterpillar_controller"', 'controller "terrain_probe"', 1)
    wpath = os.path.join(d, "worlds", "probe.wbt")
    open(wpath, "w", encoding="utf-8").write(text)
    raw = os.path.join(out, f"probe_{world}")
    os.makedirs(raw, exist_ok=True)
    env = dict(os.environ, PROBE_OUT=raw, PROBE_POSES=json.dumps([(x, y, float(T.height(x, y)) + 0.03, yaw) for x, y, yaw in poses]))
    log = open(os.path.join(d, "webots.log"), "w")
    t0 = time.time()
    proc = subprocess.Popen([WEBOTS, "--batch", "--mode=fast", "--no-rendering", "--stdout", "--stderr", wpath], env=env, stdout=log,
                            stderr=subprocess.STDOUT)
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        pass
    finally:
        subprocess.run(["taskkill", "/PID", str(proc.pid), "/T", "/F"], capture_output=True)       # only the tree this tool started
    res = dict(world=world, wall_s=round(time.time() - t0, 1), done=os.path.exists(os.path.join(raw, "done.txt")), log=os.path.join(d, "webots.log"))
    res["poses"] = [analyse_probe(os.path.join(raw, f"pose_{i}.npz"), T, out, f"{world}_{i}") for i in range(len(poses))
                    if os.path.exists(os.path.join(raw, f"pose_{i}.npz"))]
    return res


def analyse_probe(npz, T, out, tag, max_r=2.5):
    import cv2
    z = np.load(npz)
    dep, R, C = z["depth"], z["cam_rot"], z["cam_pos"]
    h, w = dep.shape
    f = (w / 2.0) / math.tan(float(z["fov"]) / 2.0)
    uu, vv = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
    xn, yn = (uu - w / 2.0) / f, (vv - h / 2.0) / f
    fwd, right, down = R[:, 0], -R[:, 1], -R[:, 2]          # Webots camera: looks along +x, y left, z up
    D = fwd[None, None] + right[None, None] * xn[..., None] + down[None, None] * yn[..., None]
    ok = np.isfinite(dep) & (dep > 0.3) & (dep < 6.0)
    out_ = {}
    for model, scale in (("zdepth", np.ones_like(dep)), ("range", 1.0 / np.linalg.norm(D, axis=-1))):
        P = C[None, None] + (dep * scale)[..., None] * D
        dist = np.hypot(P[..., 0] - C[0], P[..., 1] - C[1])
        # ground pixels only: not rocks / walls / tag posts (above the truth by > 6 cm) - those are scored as outliers separately
        m = ok & (dist < max_r) & (P[..., 0] > T.x0 + 0.06) & (P[..., 0] < T.x1 - 0.06) & (P[..., 1] > T.y0 + 0.06) & (P[..., 1] < T.y1 - 0.06)
        e = P[..., 2][m] - T.height(P[..., 0][m], P[..., 1][m])
        g = np.abs(e) < 0.06
        out_[model] = dict(n=int(m.sum()), rms_m=round(float(np.sqrt(np.mean(e[g] ** 2))) if g.any() else -1, 4),
                           median_m=round(float(np.median(e)) if len(e) else -1, 4), outlier_frac=round(float(1 - g.mean()) if len(e) else -1, 3))
    vis = np.clip(dep / 6.0 * 255, 0, 255).astype(np.uint8)
    vis = cv2.applyColorMap(255 - vis, cv2.COLORMAP_JET)
    vis[~ok] = 0
    gray = cv2.cvtColor(z["gray"], cv2.COLOR_GRAY2BGR) if z["gray"].ndim == 2 else z["gray"]
    cv2.imwrite(os.path.join(out, f"probe_{tag}.png"), np.vstack([vis, cv2.resize(gray, (w, h))]))
    a = z["acc"]
    out_.update(png=os.path.join(out, f"probe_{tag}.png"), cam_pos=[round(v, 3) for v in C], acc=[round(float(v), 2) for v in a],
                robot_z=round(float(z["robot_pos"][2]), 3), truth_z=round(float(T.height(z["robot_pos"][0], z["robot_pos"][1])), 3))
    return out_


# ------------------------------------------------------------------------------------------------------ report / world maps
def report(out):
    import collections
    rows = [json.loads(x) for x in open(os.path.join(out, "runs.jsonl")) if x.strip()]
    has_align = any(r.get("align_err_mean_m") is not None for r in rows)          # the align columns only when some run has them
    has_cyc = any("cycles_done" in r for r in rows)                                 # the cycles column only for cycle runs
    has_rand = any(r.get("rand_seed") is not None for r in rows)                     # the randomise columns only for --randomize runs
    lines = ["| world | scen | config | runs | arrived | t mean (s) | path m | lethal entries | terrain fails | collisions | max roll / pitch | tilt>warn s |"
             + (" cycles done mean |" if has_cyc else "") + (" align err mean / max m |" if has_align else "")
             + (" rand seed | start yaw deg (min..max) | rocks moved mean |" if has_rand else ""),
             "|---|---|---|---|---|---|---|---|---|---|---|---|" + ("---|" if has_cyc else "") + ("---|" if has_align else "")
             + ("---|---|---|" if has_rand else "")]
    g = collections.defaultdict(list)
    for r in rows:
        if "error" not in r:
            g[(r["world"], r["scen"], r["config"], r.get("backend", "kinsim"))].append(r)
    for (w, s, c, b), v in sorted(g.items()):
        mean = lambda k: sum(r.get(k) or 0 for r in v) / len(v)
        line = (f"| {w} | {s} | {c}{'' if b == 'kinsim' else ' (' + b + ')'} | {len(v)} | {sum(1 for r in v if r.get('arrived'))} | {mean('t'):.0f} | "
                f"{mean('path_m'):.1f} | {sum(r.get('lethal_entries') or 0 for r in v)} | {sum(r.get('terrain_fail') or 0 for r in v)} | "
                f"{sum(1 for r in v if r.get('collided'))} | {max((r.get('max_roll_deg') or 0) for r in v):.0f} / "
                f"{max((r.get('max_pitch_deg') or 0) for r in v):.0f} | {mean('tilt_warn_s'):.0f} |")
        if has_cyc:
            cy = [r for r in v if r.get("cycles_done") is not None]
            line += (f" {sum(r['cycles_done'] for r in cy) / len(cy):.1f} |" if cy else " - |")
        if has_align:
            al = [r for r in v if r.get("align_err_mean_m") is not None]
            line += (f" {sum(r['align_err_mean_m'] for r in al) / len(al):.2f} / {max(r['align_err_max_m'] for r in al):.2f} |" if al else " - |")
        if has_rand:
            rd = [r for r in v if r.get("rand_seed") is not None]
            yaws = [math.degrees(r["start_yaw"]) for r in rd if r.get("start_yaw") is not None]
            seeds = sorted({r["rand_seed"] for r in rd})
            line += (f" {','.join(str(x) for x in seeds)} | {min(yaws):.0f}..{max(yaws):.0f} | {sum(r.get('moved') or 0 for r in rd) / len(rd):.1f} |"
                     if rd and yaws else " - | - | - |")
        lines.append(line)
    tot = collections.defaultdict(lambda: [0, 0, 0, 0, 0])
    for r in rows:
        if "error" in r:
            continue
        k = tot[r["config"]]
        k[0] += 1
        k[1] += bool(r.get("arrived"))
        k[2] += bool(r.get("lethal_entries"))
        k[3] += bool(r.get("terrain_fail"))
        k[4] += bool(r.get("arrived")) and not r.get("lethal_entries") and not r.get("collided")
    lines += ["", "| config | runs | arrived | runs with lethal entry | runs with terrain fail | clean arrivals |", "|---|---|---|---|---|---|"]
    lines += [f"| {c} | {k[0]} | {k[1]} | {k[2]} | {k[3]} | {k[4]} |" for c, k in sorted(tot.items())]
    txt = "\n".join(lines)
    print(txt)
    open(os.path.join(out, "table.md"), "w").write(txt + "\n")
    return rows


def render_worlds(out, args):
    os.makedirs(out, exist_ok=True)
    for w in args.worlds:
        cfg, T, L = truth_for(w, args)
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        ext = [L["x0"] - L["res"] / 2, L["x0"] + (L["nx"] - 0.5) * L["res"], L["y0"] - L["res"] / 2, L["y0"] + (L["ny"] - 0.5) * L["res"]]
        fig, ax = plt.subplots(1, 2, figsize=(16, 5))
        im = ax[0].imshow(L["h"], origin="lower", extent=ext, cmap="terrain", vmin=-0.25, vmax=0.5)
        fig.colorbar(im, ax=ax[0], label="height (m)")
        im2 = ax[1].imshow(np.where(L["lethal"], L["reason"], np.nan), origin="lower", extent=ext, cmap="tab10", vmin=0, vmax=9)
        fig.colorbar(im2, ax=ax[1], label="reason 1 slope 3 step 4 rough 5 drop 7 rock")
        for a in ax:
            for name, (s, g_, _) in SCENARIOS.get(w, {}).items():
                a.annotate("", g_, s[:2], arrowprops=dict(arrowstyle="->", color="k"))
                a.text(s[0], s[1], name, fontsize=9)
            for m in cfg["markers"].values():
                a.plot(m["x"], m["y"], "ks")
            a.set_aspect("equal")
        ax[0].set_title(f"{w}: preset {T.cfg['preset']} seed {T.cfg['seed']} (h {L['h'].min():.2f}..{L['h'].max():.2f} m)")
        ax[1].set_title(f"truth lethal ({L['limits']})", fontsize=8)
        fig.tight_layout()
        p = os.path.join(out, f"world_{w}.png")
        fig.savefig(p, dpi=70)
        plt.close(fig)
        print("wrote", p, "lethal fraction", round(float(L["lethal"].mean()), 3))


def _job(a):
    world, s, c, seed, args, configs = a
    try:
        return run_kinsim(world, s, c, seed, args, configs)
    except Exception as e:
        import traceback
        return dict(world=world, scen=s, config=c, seed=seed, backend="kinsim", error=repr(e)[:300], tb=traceback.format_exc()[-800:])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--worlds", nargs="+", default=list(WORLDS))
    ap.add_argument("--scen", nargs="*", default=None, help="scenario names (default: all of each world)")
    ap.add_argument("--configs", nargs="+", default=["D0", "L"])
    ap.add_argument("--config-file", default="", help='JSON {name: {"stage": N, "overrides": {...}}} added to / replacing CONFIGS')
    ap.add_argument("--seeds", nargs="+", type=int, default=[0])
    ap.add_argument("--sim-limit", type=float, default=150.0)
    ap.add_argument("--wall-limit", type=float, default=900.0, help="Webots: wall-clock limit per run (s)")
    ap.add_argument("--dt", type=float, default=0.05)
    ap.add_argument("--goal-tol", type=float, default=0.3)
    ap.add_argument("--truth-limits", default="", help='JSON {max_slope_deg, max_step_m, max_drop_m, max_roughness_m} (default: physical)')
    ap.add_argument("--jobs", type=int, default=1, help="kinsim runs in parallel processes")
    ap.add_argument("--webots", action="store_true")
    ap.add_argument("--distro", default="cac-jazzy", help="RX (ROS explorer): the WSL distro with the built ros2_ws and rtabmap_ros")
    ap.add_argument("--ros-ready-s", type=float, default=120.0, help="RX: wait this long for the brain's dashboard API")
    ap.add_argument("--rtab-ready-s", type=float, default=90.0, help="RX: wait this long for RTAB-Map's first pose (ALIGN line)")
    ap.add_argument("--port", type=int, default=8797)
    ap.add_argument("--poll", type=float, default=0.25)
    ap.add_argument("--no-png", dest="png", action="store_false")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.dirname(ROOT)), "..", "v7data", "terrain_eval", "run"))
    ap.add_argument("--report", default="")
    ap.add_argument("--render-worlds", default="")
    ap.add_argument("--probe", nargs="*", default=None, help="Webots depth probe of these worlds (SIM-02 RMS check)")
    ap.add_argument("--cycles", type=int, default=0, help="cycle mode: N full mission cycles per world (one scenario C<N>, no goal; needs --webots)")
    ap.add_argument("--world-suffix", default="", help="world file suffix, e.g. _tagoff (physical tags moved, internal map unchanged)")
    ap.add_argument("--max-link-resumes", type=int, default=None, help="override autonomy.max_link_resumes for the run")
    ap.add_argument("--show", action="store_true", help="watch it: Webots renders a 3D view and RViz opens (live 3D map); slower")
    ap.add_argument("--zones", default="", help="cycle runs: zone mission (offsets from the start pose, no tag search). JSON or a file: "
                    "{\"*\": {\"excavation\": {\"x_m\": 3, \"y_m\": 0, \"tol_m\": 0.5}, \"dump\": {\"x_m\": 0.5, \"y_m\": 2, \"tol_m\": 0.3}}}")
    ap.add_argument("--cycle-limit", type=float, default=1800.0, help="cycle runs: sim-time limit (s)")
    ap.add_argument("--cycle-wall", type=float, default=2400.0, help="cycle runs: wall-clock limit (s)")
    ap.add_argument("--randomize", action="store_true", help="Webots / ROS runs: a random start heading and moved rocks per run (needs --webots)")
    ap.add_argument("--rand-seed", type=int, default=0, help="--randomize: the seed of all the random draws (reproducible)")
    ap.add_argument("--rand-move-m", type=float, default=0.5, help="--randomize: a rock moves by up to this far (m)")
    ap.add_argument("--rand-clear-m", type=float, default=0.5,
                    help="--randomize: clearance (beyond the rock radius) of a moved rock from the start, the tasks, the tags, their stand-offs and other rocks")
    ap.add_argument("--rand-edge-m", type=float, default=0.3, help="--randomize: margin (beyond the rock radius) of a moved rock from the arena walls")
    a = ap.parse_args()
    if a.show:
        os.environ["WEBOTS_RENDER"] = "1"                  # webots_launch uses flags_render (a real 3D view)
    global WORLD_SUFFIX
    WORLD_SUFFIX = a.world_suffix
    a.out = os.path.abspath(a.out)
    if a.report:
        report(a.report)
        return
    if a.render_worlds:
        render_worlds(a.render_worlds, a)
        return
    os.makedirs(a.out, exist_ok=True)
    if a.probe is not None:
        for w in (a.probe or a.worlds):
            r = probe_webots(w, a.out)
            print(json.dumps(r, indent=1), flush=True)
            with open(os.path.join(a.out, "probe.jsonl"), "a") as fh:
                fh.write(json.dumps(r) + "\n")
        return
    configs = copy.deepcopy(CONFIGS)
    if a.config_file:
        configs.update(json.load(open(a.config_file)))
    ros_cfgs = [c for c in a.configs if configs[c].get("ros")]
    if ros_cfgs and not a.webots:
        ap.error(f"{', '.join(ros_cfgs)}: the ROS explorer runs need --webots (Linux, or Windows with WSL, with the built ros2_ws; see the module docstring)")
    if a.randomize and not a.webots:
        ap.error("--randomize needs --webots (the kinematic simulator does not randomise its runs)")
    if a.cycles > 0:
        if not a.webots:
            ap.error("--cycles needs --webots (cycle mode is not run in kinsim)")
        for w in a.worlds:                                # one scenario per world: C<N>, start = the world file's robot pose, no goal
            name, scen = cycle_scenario(w, a.cycles)
            SCENARIOS[w] = {name: scen}
    a._layers = {w: truth_for(w, a)[2] for w in a.worlds}
    jobs = [(w, s, c, seed, a, configs) for w in a.worlds for s in (a.scen or SCENARIOS.get(w, {})) if s in SCENARIOS.get(w, {})
            for seed in a.seeds for c in a.configs]
    print(f"{len(jobs)} runs -> {a.out}", flush=True)
    with open(os.path.join(a.out, "runs.jsonl"), "a") as fh:
        def emit(i, r):
            fh.write(json.dumps(r, default=str) + "\n")
            fh.flush()
            rand = f" rand={r.get('rand_seed')} yaw={r.get('start_yaw')} moved={r.get('moved')}" if a.randomize else ""
            print(f"[{i}/{len(jobs)}] {r.get('world')} {r.get('scen')} {r.get('config')} s{r.get('seed')}: "
                  f"{'ARRIVED' if r.get('arrived') else (r.get('state') or 'ERROR')} t={r.get('t')} path={r.get('path_m')} "
                  f"lethal={r.get('lethal_entries')} fails={r.get('terrain_fail')} coll={r.get('collided')}{rand} "
                  f"{(r.get('reason') or r.get('error') or '')[:70]} (wall {r.get('wall_s')} s)", flush=True)
        if a.webots:
            # one Webots instance at a time; the ROS explorer runs (RX) go last, after the plain Webots runs (one ROS stack at a time)
            for i, j in enumerate(sorted(jobs, key=lambda j: bool(configs[j[2]].get("ros"))), 1):
                runner = run_ros if configs[j[2]].get("ros") else run_webots
                emit(i, runner(*j[:4], a, configs, i))
        elif a.jobs > 1:
            from concurrent.futures import ProcessPoolExecutor
            with ProcessPoolExecutor(a.jobs) as ex:
                for i, r in enumerate(ex.map(_job, jobs), 1):
                    emit(i, r)
        else:
            for i, j in enumerate(jobs, 1):
                emit(i, _job(j))
    report(a.out)


if __name__ == "__main__":
    main()
