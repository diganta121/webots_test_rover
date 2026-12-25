#!/usr/bin/env python3
"""Zone mission runs in Webots through ROS 2 with tags ONLY in the start zone (2026 rules), scored against the simulator's truth.

    python3 tools/zone_eval.py --out /tmp/z --case flat:9x5 --seeds 1 2 3 --cycles 3            # Nav2 explorer
    python3 tools/zone_eval.py --out /tmp/z --case medium:18x10 easy:36x20 flat:open flat:18x10:untold --seeds 1 --cycles 1
    python3 tools/zone_eval.py --out /tmp/z --case flat:9x5:stuck --nav native
    python3 tools/zone_eval.py --out /tmp/z0 --slot 0 ...  and, at the same time,  --out /tmp/z1 --slot 1 ...      # two runs side by side (docs/PLAN_STRATEGY.md 1.2)

Case = terrain:size[:option...]. Terrain: a preset of autonomy/sim/terrain.py. Size WxH in metres, or `open` (18 x 10 m ground, no walls).
Options: untold (the rover is not told where the walls are), stuck (an unannounced block closes off the excavation point), headon (the point
is 0.3 m from the wall), acrylic, tag18 (18 cm tags as on the real field instead of 40 cm). A generated world per run: the layout of config/arena_2026.yaml (tags in the start corner), excavation beside
the far wall with no rock within 1.2 m, rocks and start heading drawn from the seed. The rover gets the arena size, the tags, a rough start pose and
the two zone offsets. It never gets rocks, terrain, world names or the truth: `rover_overrides` is all it knows; truth is read back only for scoring.

REALISTIC MODE: `easy3:9x5:real` = the same course as `easy3:9x5` with the errors of a healthy real rover: clear walls, 18 cm tags, 0.15 m/s, imperfect IMU, depth
picture, camera mounts, wheels, motors, clocks and start pose (config `sim_real:`). One cause alone: real-walls real-tags real-slow real-imu real-depth real-mount
real-slip real-grip real-time real-start real-arm; a speed: real-v0.25 (real-slow = 0.15, the field setting); they combine (`easy3:9x5:real-imu:real-mount`). What the rover was not told: sim_real_hidden.json in the run folder.
A real case runs 3 cycles in 600 s (config sim_real.cycles / limit_s) unless --cycles / --sim-limit say otherwise.
"""
import argparse
import hashlib
import heapq
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import tests  # noqa: F401,E402  (throw-away config / data folders)

import numpy as np  # noqa: E402
import yaml  # noqa: E402

from autonomy.config import load_config  # noqa: E402
from autonomy.mathutil import wrap  # noqa: E402
from autonomy import runinfo  # noqa: E402
from autonomy.sim.sensor_errors import REAL_SWITCHES, RealWorld, real_mount, real_start  # noqa: E402
from autonomy.sim.terrain import PRESETS, Terrain, deep_merge, lookup  # noqa: E402
import arm_reach  # noqa: E402
from make_terrain_world import build  # noqa: E402
from terrain_eval import RTAB_DB_ENV, ROS_ENV_MAX, _api, _read, _wait_until, _wslenv, align_errors, footprint, plot_run, ros_cmd, win_to_wsl  # noqa: E402
from webots_launch import WebotsRun, available_mb, run_config, stop_process_tree, tcp_ready  # noqa: E402

ZONE_CFG = None


def zone_cfg():
    """The `zone_eval:` block of config/robot.yaml (scoring tolerances, waits, defaults). Loaded once, on first use."""
    global ZONE_CFG
    if ZONE_CFG is None:
        ZONE_CFG = load_config(profile="webots")["zone_eval"]
    return ZONE_CFG


ACCEPT_DIG, ACCEPT_DUMP = zone_cfg()["accept_dig_old_m"], zone_cfg()["accept_dump_m"]    # read by tools/sensor_tamper.py, which does not judge the arm: the old limit


WEBOTS_BASE_PORT = 1234         # Webots' own default for --port; a run slot moves it by zone_eval.slot_webots_step per slot
_BASE_CFG = None


def base_cfg():
    """The webots-profile config once (ports, ROS domain): what slot 0 uses."""
    global _BASE_CFG
    if _BASE_CFG is None:
        _BASE_CFG = load_config(profile="webots")
    return _BASE_CFG


def slot_plan(cfg, n):
    """Everything a run slot changes: dashboard port, the four link ports, ROS domain, Webots port. Slot 0 = the config as it is."""
    if n < 0:
        raise SystemExit(f"--slot must be 0 or more, got {n}")
    zc = cfg["zone_eval"]
    step = int(zc["slot_port_step"])
    plan = dict(slot=n, dashboard=int(cfg["dashboard"]["port"]) + n * step, domain=int(cfg["ros"]["domain_id"]) + n,
                link={k: int(v) + n * step for k, v in cfg["ros"]["link"]["ports"].items()}, webots=WEBOTS_BASE_PORT + n * int(zc["slot_webots_step"]))
    if max([plan["dashboard"], plan["webots"], *plan["link"].values()]) > 65535:
        raise SystemExit(f"--slot {n}: a port would be above 65535 (step {step}): use a smaller slot number")
    return plan


def slot_overrides(plan):
    """The config overrides of a slot (merged into what the brain AND the Webots controller read, so both sides use the same ports). Slot 0: none."""
    if plan["slot"] == 0:
        return {}
    return {"dashboard": {"port": plan["dashboard"]}, "ros": {"link": {"ports": dict(plan["link"])}}}


def slot_run_config(plan):
    """webots_run: of robot.yaml with `--port=N` for this slot (slot 0: None = as today, Webots picks its default)."""
    if plan["slot"] == 0:
        return None
    rc = dict(run_config())
    for key in ("flags", "flags_render"):
        rc[key] = [f for f in rc[key] if not f.startswith("--port")] + [f"--port={plan['webots']}"]
    return rc


def slot_refusals(plan, explicit, zc, is_listening=tcp_ready, free_mb=available_mb):
    """-> reasons not to start: a port of this run already answers (another run, or the rover), or memory is short (only when --slot was given)."""
    bad, host = [], "127.0.0.1"
    ports = [("dashboard", plan["dashboard"])] + [(f"link {k}", v) for k, v in plan["link"].items()]
    if plan["slot"] > 0:
        ports.append(("Webots", plan["webots"]))                       # slot 0 leaves Webots on its own default: not ours to check
    for what, port in ports:
        if is_listening(host, port):
            bad.append(f"{what} port {port} already answers: another run or program owns it (a run would poll ITS brain). Use another --slot or stop it")
    mb = free_mb() if explicit else None
    if mb is not None and mb < zc["slot_min_free_mb"]:
        bad.append(f"only {mb:.0f} MB free (slot_min_free_mb {zc['slot_min_free_mb']}): another run would not fit")
    return bad


def parse_case(text):
    p = text.split(":")
    if p[0] not in PRESETS or len(p) < 2:
        raise SystemExit(f"case {text!r}: need terrain:size, terrain one of {sorted(PRESETS)}")
    W, H = (18.0, 10.0) if p[1] == "open" else (float(v) for v in p[1].split("x"))
    real, speed, opts = set(), None, set(p[2:]) | ({"untold"} if p[1] == "open" else set())
    for o in sorted(opts):                                                  # `real` = everything, `real-imu`, `real-slip` ... = that cause alone
        if o == "real":
            real |= set(REAL_SWITCHES)
        elif re.fullmatch(r"real-v0?\.\d+", o):                               # real-v0.25: the field settings, but this fast (0.15 = real-slow)
            real.add("slow")
            speed = float(o[6:])
        elif o.startswith("real"):
            if o[5:] not in REAL_SWITCHES or o[4] != "-":
                raise SystemExit(f"case {text!r}: {o!r} is not one of real, " + ", ".join("real-" + s for s in REAL_SWITCHES) + ", real-v0.25 (a speed in m/s)")
            real.add(o[5:])
    opts = {o for o in opts if not o.startswith("real")} | ({"acrylic"} if "walls" in real else set()) | ({"tag18"} if "tags" in real else set())
    # the course (rocks, craters, start heading) is drawn from the name WITHOUT the real options: the same course as the plain case, so runs can be compared
    same = "_".join(o for o in p if not o.startswith("real") and o != "pile")
    return dict(name=text.replace(":", "_"), rng_name=same, terrain=p[0], W=W, H=H, walls=p[1] != "open", opts=opts, real=real, speed=speed)


# ------------------------------------------------------------------------------------------------ the realistic mode (config `sim_real:`)
def _axis_angle(R):
    """3x3 rotation matrix -> "x y z angle" for a Webots rotation field."""
    a = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))
    if a < 1e-9:
        return "0 1 0 0"
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * math.sin(a))
    return f"{v[0]:.6f} {v[1]:.6f} {v[2]:.6f} {a:.6f}"


def _tilt_matrix(pitch, roll, yaw):
    cy, sy, cp, sp, cr, sr = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]]) @ np.array([[cp, 0, sp], [0, 1.0, 0], [-sp, 0, cp]]) @ np.array([[1.0, 0, 0], [0, cr, -sr], [0, sr, cr]])


def shift_mounts(text, off):
    """Tilt and lift both cameras of a generated world by `off` (sensor_errors.real_mount). The config keeps the old numbers: that is the point."""
    num = r"[-\d.e]+"
    for key, slot in (("front", "DEF CAMERA_SLOT Pose {"), ("rear", "DEF REAR_CAMERA_SLOT Pose {")):
        i = text.index(slot)
        m = re.compile(rf"translation ({num}) ({num}) ({num})").search(text, i)
        o = off[key]
        text = text[:m.start()] + f"translation {m.group(1)} {m.group(2)} {float(m.group(3)) + o['z']:.4f}" + text[m.end():]
        m = re.compile(rf"rotation 0 1 0 ({num})").search(text, i)          # the slot's tilt (front) / the inner pose's (rear, behind the 180 deg turn)
        if m is None or m.start() - i > 400:
            raise RuntimeError(f"no camera tilt found in {slot}")
        text = text[:m.start()] + "rotation " + _axis_angle(_tilt_matrix(float(m.group(1)) + o["pitch"], o["roll"], o["yaw"])) + text[m.end():]
    return text


def set_grip(text, g):
    """Motor torque, joint friction and sand friction of a generated world."""
    for pat, new, n in ((r"maxTorque 100\b", f"maxTorque {float(g['motor_torque_nm']):g}", 4), (r"dampingConstant 5\b", f"dampingConstant {float(g['joint_damping']):g}", 4),
                        (r"coulombFriction \[ 0\.45 \]", f"coulombFriction [ {float(g['sand_friction']):g} ]", 1)):
        text, k = re.subn(pat, new, text)
        if k != n:
            raise RuntimeError(f"world file: {pat} found {k} times, expected {n}")
    return text


def field_speed(v=None):
    """What the rover drives with in the field, or the same with another top speed v (profiles.hardware of robot.yaml + 0.15 m/s of user_overrides.field.yaml): speed caps and safety distances."""
    hw = yaml.safe_load(open(os.path.join(ROOT, "config", "robot.yaml"), encoding="utf-8"))["profiles"]["hardware"]
    fld = yaml.safe_load(open(os.path.join(ROOT, "config", "user_overrides.field.yaml"), encoding="utf-8"))["hardware"]
    return {"robot": {"v_max_mps": float(v or fld["robot"]["v_max_mps"])}, "approach": {"v_max_mps": float(v or fld["approach"]["v_max_mps"])},
            "safety": {k: float(hw["safety"][k]) for k in ("margin_m", "cmd_delay_s")}}


def make_features(case, rng, keep):
    """The preset's features, repeated over a larger arena (same sizes, so the same difficulty per metre); rocks at random places."""
    W, H, out = case["W"], case["H"], []
    nx, ny = max(1, round(W / 9.0)), max(1, round(H / 5.0))
    for f in PRESETS[case["terrain"]]:
        if "x" not in f:
            out.append(dict(f))
            continue
        for i in range(nx):
            for j in range(ny):
                g = dict(f)
                if f["type"] == "rock":
                    for _ in range(200):
                        x, y = rng.uniform(1.8, W - 1.6), rng.uniform(0.5, H - 0.5)
                        if all(math.hypot(x - kx, y - ky) > r + f["r"] for kx, ky, r in keep) and \
                           all(math.hypot(x - o["x"], y - o["y"]) > o["r"] + f["r"] + 0.7 for o in out if o["type"] == "rock"):
                            g.update(x=float(x), y=float(y))
                            break
                    else:
                        continue
                else:
                    g.update(x=f["x"] + 9.0 * i + float(rng.uniform(-0.2, 0.2)), y=f["y"] + 5.0 * j + float(rng.uniform(-0.2, 0.2)))
                    if any(math.hypot(g["x"] - kx, g["y"] - ky) < r + g.get("r", 0.6) for kx, ky, r in keep):
                        continue
                out.append(g)
    return out


def clutter(case, rng, keep, feats, n_rocks, n_craters):
    """Case option `clutter` / `clutterN`: N more rocks (default 10) of random size and place plus N // 4 craters, a new layout for every seed. Gaps between
    two things are at least 0.85 m, so the rover (0.51 m wide) fits everywhere. The rover is told nothing about them."""
    out = [f for f in feats if f["type"] in ("rock", "crater")]
    new = []
    for k in range(n_rocks + n_craters):
        rock = k >= n_craters                               # the craters first: they need the most room
        r = float(rng.uniform(0.07, 0.20) if rock else rng.uniform(0.20, 0.35))
        for _ in range(300):
            x, y = float(rng.uniform(1.7, case["W"] - 0.6)), float(rng.uniform(0.5, case["H"] - 0.5))
            if all(math.hypot(x - kx, y - ky) > kr + r for kx, ky, kr in keep) and all(math.hypot(x - o["x"], y - o["y"]) > o["r"] + r + 0.85 for o in out + new):
                new.append(dict(type="rock", x=x, y=y, r=r, h=float(rng.uniform(0.08, 0.30))) if rock
                           else dict(type="crater", x=x, y=y, r=r, depth=float(rng.uniform(0.08, 0.15)), rim_h=0.02))
                break
    return new


def make_run(case, seed, tmp, salt=0):
    """-> dict(text = the world file, truth, rover = what the rover is told, start, dig, dump)."""
    rng = np.random.default_rng([int(seed), *[ord(ch) for ch in case.get("rng_name", case["name"])]])
    real = case.get("real") or set()
    W, H = case["W"], case["H"]
    L = yaml.safe_load(open(os.path.join(ROOT, "config", "arena_2026.yaml"), encoding="utf-8"))
    sx, sy = 0.8, 0.8                                                       # layout frame: y down from the start corner
    ex, ey = W - (0.30 if "headon" in case["opts"] else 0.75), min(2.0, H / 2)
    dx, dy = 1.0, 3.2
    L["arena"] = dict(width=W, height=H)
    L["obstacles"] = []                                                     # nobody tells the rover where the rocks are
    L["zones"] = {"start": L["zones"]["start"]}
    L.pop("berm", None)
    L.pop("mission", None)
    L["tasks"] = {}
    if "tag18" in case["opts"]:                                             # 18 cm tags, as in config/arena_2026_zones.yaml (the real rover)
        for v in L["markers"].values():
            v["size_m"] = 0.18
    L["start_pose"].update(x=sx, y=sy, heading_deg=45.0)
    lay = os.path.join(tmp, "layout.yaml")
    yaml.safe_dump(L, open(lay, "w", encoding="utf-8"))
    yaw = -math.pi / 4 if seed == 0 else float(rng.uniform(-math.pi, math.pi))
    start, dig, dump = (sx, H - sy, yaw), (ex, H - ey), (dx, H - dy)
    if "random" in case["opts"]:                                            # anywhere in the start zone, any heading; the rover is told nothing about it
        rs = np.random.default_rng([77, int(seed)])
        start = (float(rs.uniform(0.45, 1.75)), H - float(rs.uniform(0.45, 1.75)), float(rs.uniform(-math.pi, math.pi)))
    keep = [(start[0], start[1], 1.0), (dig[0], dig[1], 1.2), (dump[0], dump[1], 0.9)]
    feats = make_features(case, rng, keep)
    if "stuck" in case["opts"]:                                             # a low wall of blocks right around the point, open side away from nothing
        for a in range(0, 360, 30):
            x, y = dig[0] + 0.75 * math.cos(math.radians(a)), dig[1] + 0.75 * math.sin(math.radians(a))
            if x < W - 0.12:
                feats.append(dict(type="rock", x=x, y=y, r=0.17, h=0.35))
    dense = [o for o in case["opts"] if o.startswith("clutter")]
    if dense:
        n = int(dense[0][7:] or 10)
        feats += clutter(case, np.random.default_rng([99, int(seed), int(salt)]), keep, feats, n, n // 4)
    base = dict(world={"arena_file": lay}, memory={"use_saved_layout": False, "load_map": False, "autosave": False})
    sim_ov = deep_merge(base, {"sim": {"terrain": {"enabled": True, "preset": "flat", "features": feats, "seed": int(seed), "clear_start_m": 0.0,
                                                   "clear": [dict(x=start[0], y=start[1], r=0.7), dict(x=dig[0], y=dig[1], r=0.7), dict(x=dump[0], y=dump[1], r=0.7)]}},
                               "start_pose": dict(x=start[0], y=start[1], yaw=start[2], sigma_m=0.1, sigma_yaw=0.05)})
    cfg = load_config(profile="webots", overrides=sim_ov)
    zc = cfg["zone_eval"]
    text, T, cfg = build(case["name"], open(os.path.join(ROOT, "worlds", "lunar_arena.wbt"), encoding="utf-8").read(), cfg=cfg,
                         acrylic="acrylic" in case["opts"], with_walls=case["walls"])
    if dense and salt < 40:                                                 # only layouts with a real way: the rover's half width + 5 cm, both legs
        lay_t = T.truth_layers()
        if any(shortest(lay_t, T.rocks, a, b, 0.31, W, H) is None for a, b in ((start, dig), (dig, dump))):
            return make_run(case, seed, tmp, salt + 1)
    # what the team would type in: start pose to within a hand's width and a few degrees, zone offsets from it as given
    told = (start[0] + float(rng.normal(0, 0.05)), start[1] + float(rng.normal(0, 0.05)), wrap(start[2] + float(rng.normal(0, math.radians(3)))))
    zero = told                                                             # the point the zone offsets count from
    if "start" in real:
        ex_, ey_, ea_ = real_start(cfg["sim_real"], seed)
        told = (start[0] + ex_, start[1] + ey_, wrap(start[2] + ea_))
        zero = told                                                         # (the organisers give the zones in the arena, not from where the rover really stands)
    if "random" in case["opts"]:
        zero = told = (sx, H - sy, -math.pi / 4)                                   # the layout's start pose: only the point the zone offsets count from
    rover = deep_merge(base, {
        "start_pose": dict(x=told[0], y=told[1], yaw=told[2], sigma_m=0.1, sigma_yaw=0.08), "yolo": {"enabled": False}, "features": {"lidar": False},
        "mission": {"mode": "auto", "zones": {"enabled": True, "excavation": dict(x_m=dig[0] - zero[0], y_m=dig[1] - zero[1], tol_m=zc["dig_tol_told_m"]),
                                              "dump": dict(x_m=dump[0] - zero[0], y_m=dump[1] - zero[1], tol_m=zc["accept_dump_m"])}}})
    if "tag18" in case["opts"]:
        rover = deep_merge(rover, {"vision": {"tag_size_m": 0.18}})         # else every tag looks 2.2 x as far away as it is
    if "untold" in case["opts"]:
        rover = deep_merge(rover, {"world": {"kind": "learned", "learned": {"box": [-4.0, -4.0, W + 8.0, H + 8.0]}}})
    else:
        rover = deep_merge(rover, {"lidar": {"grid_origin": [-0.5, -0.5], "grid_size_m": [W + 1.0, H + 1.0]}})
    if "walls" in real:
        rover = deep_merge(rover, {"arena_edge": {"walls": "acrylic"}})     # as user_overrides.field.yaml: no position fixes from walls
    if "slow" in real:
        rover = deep_merge(rover, field_speed(case.get("speed")))
    host, hidden = {}, {}                                                   # host: only the Webots controller gets this; hidden: for the run record
    if "pile" in case["opts"]:                                              # every dump leaves sand on the ground (sim.pile): a judge's matter, the rover is not told
        host["sim"] = {"pile": {"enabled": True}}
    if real:
        c = cfg["sim_real"]
        host = {"sim_real": {"enabled": True, "seed": int(seed), "switches": sorted(real)}}
        if "arm" in real:
            host["mechanism"] = {"sim_arm_s": float(c["arm"]["dig_s"]), "sim_dump_s": float(c["arm"]["dump_s"])}
        rover = deep_merge(rover, {"mission": {"zones": {"limits": {"run_s": float(c["limit_s"])}}}})
        if "mount" in real:
            off = real_mount(c, seed)
            text = shift_mounts(text, off)
            hidden["mount"] = {k: dict(pitch_deg=round(math.degrees(o["pitch"]), 2), roll_deg=round(math.degrees(o["roll"]), 2), yaw_deg=round(math.degrees(o["yaw"]), 2),
                                       z_m=round(o["z"], 3)) for k, o in off.items()}
        if "grip" in real:
            text = set_grip(text, c["grip"])
            hidden["grip"] = dict(c["grip"])
        if "start" in real:
            hidden["start_told_wrong_by"] = dict(m=round(math.hypot(ex_, ey_), 3), deg=round(math.degrees(ea_), 1))
        hidden.update(RealWorld(deep_merge(json.loads(json.dumps({k: cfg[k] for k in ("sim_real", "robot", "camera")})), host)).constants())
    return dict(text=text, host=host, hidden=hidden, T=T, layers=T.truth_layers(), rover=rover, start=start, dig=dig, dump=dump, cfg=cfg,
                scoops=int((cfg["mission"]["zones"].get("dig") or {}).get("scoops", 1)))


# ------------------------------------------------------------------------------------------------ scoring
def shortest(layers, rocks, a, b, half, W, H):
    """Length of the shortest clear route in the TRUTH (8-connected grid, rover half-width kept from rocks, walls and lethal ground)."""
    import cv2
    res, x0, y0 = layers["res"], layers["x0"], layers["y0"]
    occ = layers["lethal"].astype(np.uint8)
    for o in rocks:
        cv2.circle(occ, (int(round((o["x"] - x0) / res)), int(round((o["y"] - y0) / res))), int(math.ceil(o["r"] / res)), 1, -1)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = 1
    k = int(math.ceil(half / res))
    occ = cv2.dilate(occ, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1)))
    cell = lambda p: (int(round((p[1] - y0) / res)), int(round((p[0] - x0) / res)))      # noqa: E731
    s, g = cell(a), cell(b)
    for c in (s, g):
        cv2.circle(occ, (c[1], c[0]), k + 1, 0, -1)
    dist, q = {s: 0.0}, [(0.0, 0.0, s)]
    while q:
        _, d, c = heapq.heappop(q)
        if c == g:
            return max(d * res, 0.01)
        if d > dist.get(c, 1e18):
            continue
        for dj, di, w in ((0, 1, 1), (0, -1, 1), (1, 0, 1), (-1, 0, 1), (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)):
            n = (c[0] + dj, c[1] + di)
            if 0 <= n[0] < occ.shape[0] and 0 <= n[1] < occ.shape[1] and not occ[n] and d + w < dist.get(n, 1e18):
                dist[n] = d + w
                heapq.heappush(q, (d + w + math.hypot(n[0] - g[0], n[1] - g[1]), d + w, n))
    return None


def jam_stats(rows, zc):
    """-> dict(jams, jam_s, jam_max_s): stretches where the wheels were commanded (cmd v / w, after the safety) but the TRUTH did not move.
    A stretch counts from `jam_min_s`; a hold by the safety supervisor is not a jam (it commands zero). Keys `jam_min_s`, `jam_cmd_v`, `jam_cmd_w`
    of `zone_eval:` (defaults below until they are in robot.yaml)."""
    min_s, cmd_v, cmd_w = float(zc.get("jam_min_s", 2.0)), float(zc.get("jam_cmd_v", 0.05)), float(zc.get("jam_cmd_w", 0.1))
    stretches, start, end, last = [], None, None, None
    for r in rows:
        c = r.get("cmd") or {}
        driven = abs(float(c.get("v") or 0.0)) > cmd_v or abs(float(c.get("w") or 0.0)) > cmd_w
        if last is not None:
            dt = r["t"] - last["t"]
            still = dt > 0 and math.hypot(r["truth"][0] - last["truth"][0], r["truth"][1] - last["truth"][1]) < zc["still_speed_frac"] * dt \
                and abs(wrap(r["truth"][2] - last["truth"][2])) < zc["still_yaw_frac"] * dt
            if driven and still:
                start = last["t"] if start is None else start
                end = r["t"]
            else:
                if start is not None:
                    stretches.append(end - start)
                start = None
        last = r
    if start is not None:
        stretches.append(end - start)
    jams = [d for d in stretches if d >= min_s]
    return dict(jams=len(jams), jam_s=round(sum(jams), 1), jam_max_s=round(max(jams), 1) if jams else 0.0)


def score(rows, run, case, cycles):
    """rows: dicts t, truth, pose, err, state, step, dist, nav, rec. Everything is judged on the truth."""
    rb, layers, T, zc = run["cfg"]["robot"], run["layers"], run["T"], run["cfg"]["zone_eval"]
    L, Wd = rb["length_m"], rb["width_m"]
    digs, dumps, prev = [], [], None
    wall, rock, lethal, inside, n_in, yaw_max, pmax = 9.0, 9.0, 0, 0, 0, 0.0, 0.0
    touches, touching = 0, False                                 # entries into contact with a rock (clearance <= 0), counted apart from the jams
    dig_state = "EXC_ARM_DOWN" if any(r["state"] == "EXC_ARM_DOWN" for r in rows) else "EXC_ADVANCE"      # features.mechanism off: no arm step
    legs, cur = [], dict(kind="dig", len=0.0, a=run["start"][:2])
    last, was, pend = None, False, None
    slot = dict(GOTO=0.0, RECOVER=0.0, work=0.0, still=0.0)
    for r in rows:
        x, y, yaw = r["truth"]
        F = footprint(x, y, yaw, L, Wd)
        if case["walls"]:
            wall = min(wall, F[:, 0].min(), F[:, 1].min(), case["W"] - F[:, 0].max(), case["H"] - F[:, 1].max())
        here = min([float(np.hypot(F[:, 0] - o["x"], F[:, 1] - o["y"]).min()) - o["r"] for o in T.rocks] or [9.0])
        rock = min(rock, here)
        touches += here <= 0.0 and not touching
        touching = here <= 0.0
        now = bool(lookup(layers, F[:, 0], F[:, 1]).any())
        lethal += now and not was
        was = now
        if r["pose"]:
            ex, ey = r["pose"][0] - x, r["pose"][1] - y
            yaw_max, pmax = max(yaw_max, abs(math.degrees(wrap(r["pose"][2] - yaw)))), max(pmax, math.hypot(ex, ey))
            e = r["err"]
            if e:
                c, s = math.cos(e["th"]), math.sin(e["th"])
                n_in += 1
                inside += ((c * ex + s * ey) / max(e["a"], 1e-3)) ** 2 + ((-s * ex + c * ey) / max(e["b"], 1e-3)) ** 2 <= 1.0
        if last is not None:
            d, dt = math.hypot(x - last["truth"][0], y - last["truth"][1]), r["t"] - last["t"]
            cur["len"] += d if r["state"] in ("GOTO", "RECOVER") else 0.0
            key = r["state"] if r["state"] in ("GOTO", "RECOVER") else "work"
            slot[key] += dt
            slot["still"] += dt if key == "GOTO" and d < zc["still_speed_frac"] * dt and abs(wrap(yaw - last["truth"][2])) < zc["still_yaw_frac"] * dt else 0.0
        if r["state"] == "SETTLE" and prev == "GOTO" and cur["kind"] == "dump":
            pend = r                                             # arrived with a load: without a mechanism the dump itself is shorter than one poll
        if r["state"] in ("GOTO", "DONE") and prev == "SETTLE" and pend is not None:
            px, py = pend["truth"][:2]
            dumps.append(dict(t=pend["t"], err=round(math.hypot(px - run["dump"][0], py - run["dump"][1]), 3),
                              pose_err=round(math.hypot(pend["pose"][0] - px, pend["pose"][1] - py), 3)))
            cur.update(b=(px, py))
            legs.append(cur)
            cur, pend = dict(kind="dig", len=0.0, a=(px, py)), None
        if r["state"] in ("DUMP", dig_state):
            pend = None                                          # it was a real dump step, or the way to the next scoop of the same cycle
        if r["state"] != prev:
            if r["state"] == dig_state and prev != dig_state:
                digs.append(dict(t=r["t"], err=round(math.hypot(x - run["dig"][0], y - run["dig"][1]), 3), pose_err=round(math.hypot(ex, ey), 3), at=[round(x, 2), round(y, 2)],
                                 heading=round(math.degrees(yaw))))
            if r["state"] == "DUMP":
                dumps.append(dict(t=r["t"], err=round(math.hypot(x - run["dump"][0], y - run["dump"][1]), 3), pose_err=round(math.hypot(ex, ey), 3)))
            if r["state"] in (dig_state, "DUMP"):
                cur.update(b=(x, y))
                legs.append(cur)
                cur = dict(kind="dump" if r["state"] == dig_state else "dig", len=0.0, a=(x, y))
        prev, last = r["state"], r
    for g in legs:
        s = shortest(layers, T.rocks, g["a"], g["b"], Wd / 2 + 0.05, case["W"], case["H"])
        g.update(short=None if s is None else round(s, 2), len=round(g["len"], 2), ratio=None if not s else round(g["len"] / s, 2))
    tot, sh = sum(g["len"] for g in legs), sum(g["short"] or 0 for g in legs)
    true_len = sum(math.hypot(b["truth"][0] - a["truth"][0], b["truth"][1] - a["truth"][1]) for a, b in zip(rows, rows[1:]))
    odo = rows[-1]["dist"] - rows[0]["dist"] if rows else 0.0
    out = dict(digs=digs, dumps=dumps, legs=[{k: g[k] for k in ("kind", "len", "short", "ratio")} for g in legs], wall_clear_m=round(wall, 3), rock_clear_m=round(rock, 3),
               lethal=int(lethal), ellipse_in=round(inside / n_in, 3) if n_in else None, yaw_err_max_deg=round(yaw_max, 1), pos_err_max_m=round(pmax, 2),
               path_ratio=round(tot / sh, 2) if sh else None, dist_true_m=round(true_len, 2), dist_odo_m=round(odo, 2),
               dist_err_pct=round(100 * abs(odo - true_len) / max(true_len, 0.1), 1), time_s={k: round(v) for k, v in slot.items()},
               rock_touches=int(touches), **jam_stats(rows, zc))
    out["arm"] = arm_reach.check(rows, run["cfg"], T, *((case["W"], case["H"]) if case["walls"] else ()))
    fails = arm_reach.fails(out["arm"])                          # before the dig limit: 1.0 m is allowed only because this is checked (owner 2026-12-26)
    scoops = int(run.get("scoops", 1))                           # excavate commands per cycle (mission.zones.dig, 2026-12-23)
    want_dig = 0 if "stuck" in case["opts"] else cycles * scoops
    if "stuck" not in case["opts"] and len(digs) != want_dig:
        fails.append(f"{len(digs)} digs, planned {want_dig}")
    if len(dumps) != cycles:
        fails.append(f"{len(dumps)} dumps, planned {cycles}")
    fails += [f"dig {i + 1} is {d['err']} m off" for i, d in enumerate(digs) if d["err"] > zc["accept_dig_m"]]
    fails += [f"dump {i + 1} is {d['err']} m off" for i, d in enumerate(dumps) if d["err"] > zc["accept_dump_m"]]
    if wall <= 0.0:
        fails.append("touched a wall")
    if rock <= 0.0:
        fails.append("touched a rock")
    if lethal:
        fails.append(f"{lethal} entries into lethal ground")
    if out["ellipse_in"] is not None and out["ellipse_in"] < zc["pass_ellipse_in_min"]:
        fails.append(f"ellipse holds the truth in only {100 * out['ellipse_in']:.0f} %")
    if out["dist_err_pct"] > zc["pass_dist_err_pct_max"]:
        fails.append(f"distance {out['dist_err_pct']} % off")
    if yaw_max > zc["pass_yaw_err_max_deg"]:
        fails.append(f"heading up to {yaw_max:.0f} deg off")
    if "stuck" not in case["opts"] and case["terrain"] in ("flat", "easy") and out["path_ratio"] and out["path_ratio"] > zc["pass_path_ratio_max"]:
        fails.append(f"path {out['path_ratio']} x the shortest")
    out["fails"] = fails
    return out


def old_rule(fails, digs, zc=None):
    """The fails by the rule before 2026-12-26 (a dig at most accept_dig_old_m off, the arm not judged), so that old and new runs can be compared."""
    zc = zone_cfg() if zc is None else zc
    lo, hi = zc["accept_dig_old_m"], zc["accept_dig_m"]
    return [f for f in fails if not f.startswith(arm_reach.MARK)] + [f"dig {i + 1} is {d['err']} m off" for i, d in enumerate(digs) if lo < d["err"] <= hi]


# ------------------------------------------------------------------------------------------------ what the brain believes


def check_brain_world(world, expected, zc=None):
    """-> list of mismatches between /api/world of the BRAIN (what it loaded) and the world the generator meant to give it (display frames).
    Owner rule: the rover is never told where rocks or craters are, so the layout it loaded must hold no obstacles at all."""
    zc = zone_cfg() if zc is None else zc
    bad = []
    if (world.get("W"), world.get("H")) != (expected["W"], expected["H"]):
        bad.append(f"arena {world.get('W')}x{world.get('H')} instead of {expected['W']}x{expected['H']}")
    got, want = world.get("markers") or {}, expected["markers"]
    if sorted(map(int, got)) != sorted(map(int, want)):
        bad.append(f"marker ids {sorted(map(int, got))} instead of {sorted(map(int, want))}")
    for mid, m in want.items():
        g = got.get(str(mid), got.get(mid))
        if g is None:
            continue
        dyaw = abs((g["facing_deg"] - m["facing_deg"] + 180.0) % 360.0 - 180.0)
        if math.hypot(g["x"] - m["x"], g["y"] - m["y"]) > zc["marker_tol_m"] or dyaw > zc["marker_tol_deg"]:
            bad.append(f"marker {mid} at ({g['x']:.2f}, {g['y']:.2f}) {g['facing_deg']:.0f} deg instead of ({m['x']:.2f}, {m['y']:.2f}) {m['facing_deg']:.0f} deg")
    if world.get("obstacles"):
        bad.append(f"the brain's layout holds {len(world['obstacles'])} obstacles (rocks / craters must never be given to it)")
    return bad


def detection_report(learned, rocks, craters, H, zc=None):
    """What the brain found by itself (/api/world `learned`, display frame) against the truth (internal frame): per true rock / crater found or
    missed, and learned items that match nothing."""
    zc = zone_cfg() if zc is None else zc
    L = [dict(kind=o["kind"], x=o["x"], y=H - o["y"], r=o["r"], src=o.get("src")) for o in learned]
    used, out = set(), {}
    for name, truth in (("rock", rocks), ("crater", craters)):
        found, missed = [], []
        for t in truth:
            hit = [i for i, o in enumerate(L) if math.hypot(o["x"] - t["x"], o["y"] - t["y"]) <= t["r"] + o["r"] + zc["detect_slack_m"]]
            used.update(hit)
            (found if hit else missed).append([round(t["x"], 2), round(t["y"], 2), round(t["r"], 2)])
        out[name] = dict(truth=len(truth), found=len(found), missed=missed)
    out["false"] = [[round(o["x"], 2), round(o["y"], 2), o["kind"]] for i, o in enumerate(L) if i not in used]
    out["learned"] = len(L)
    return out


def brain_env(text, tmp, plan=None, name=""):
    """The environment for `rover.sh up` AND `rover.sh down` of one run. On Windows the brain runs in WSL: it gets WSL paths, and WSLENV carries the
    variables across. With a slot plan it also carries the slot (the kill filter of rover.sh) and the ROS domain; without one nothing changes."""
    vals = {"CATERPILLAR_OVERRIDES": text, "CATERPILLAR_LOG_DIR": os.path.join(tmp, "logs"), RTAB_DB_ENV: os.path.join(tmp, "rtabmap.db")}
    if os.name == "nt":
        vals = {k: (v if k == "CATERPILLAR_OVERRIDES" else win_to_wsl(v)) for k, v in vals.items()}
    if name:
        vals[runinfo.ENV_CASE] = name                                        # for the log only
    if plan is not None:
        vals.update(CATERPILLAR_SLOT=str(plan["slot"]), ROS_DOMAIN_ID=str(plan["domain"]))
        vals["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"                  # everything of a run is on this computer: never meet a rover on the same network and domain
    env = dict(os.environ, **vals)
    if os.name == "nt":
        env["WSLENV"] = _wslenv(os.environ.get("WSLENV"), tuple(vals))
    return env


# ------------------------------------------------------------------------------------------------ one run
# What `rover.sh up webots` switches on by default (floor_map_overrides steer in scripts/rover.sh; tests compare the two)
STEER = {"explorer": {"controller": "pursuit", "odom_source": "fused"},
         "terrain": {"enabled": True, "use": {"planner": True, "safety": True, "speed": True}, "route": {"enabled": True}}}


def run_length(case, args):
    """(cycles, time limit s) of a run: the command line, else 3 cycles in 600 s for a realistic case (sim_real.cycles / limit_s), else zone_eval's defaults."""
    zc, sr = zone_cfg(), base_cfg()["sim_real"]
    c, lim = getattr(args, "cycles", None), getattr(args, "sim_limit", None)
    if case.get("real"):
        return int(c or sr["cycles"]), float(lim or sr["limit_s"])
    return int(c or zc["cycles"]), float(lim or zc["sim_limit_s"])


def drivers(st):
    """Who drove (explorer mode): seconds per driver and switches between Nav2 and our own driver, from the last /api/state. {} = another mode."""
    e = st.get("explorer") or {}
    return {"drivers": dict(seconds=e.get("seconds"), switches=e.get("switches"))} if e.get("seconds") else {}


def more_scores(rows, run, case, rec, tmp):
    """Judges a run driven with a mission profile (mission.profiles.use, e.g. cac10) by what counts in the competition: how much of every dump lands on the berm
    target, from the TRUE pose (tools/berm_score.py). It replaces the older distance rule for dumps, which knew nothing about the heading."""
    f = os.path.join(tmp, "rover_overrides.json")
    try:
        with open(f, encoding="utf-8") as fh:
            ov = json.load(fh)
    except (OSError, ValueError):
        return {}
    if not ((ov.get("mission") or {}).get("profiles") or {}).get("use"):
        return {}
    import berm_score
    from autonomy.mission import apply_profile
    cfg = load_config(profile="webots", overrides=ov)
    apply_profile(cfg)
    b = berm_score.score(rows, berm_score.params(cfg, case["W"], case["H"]), float(rec.get("limit_s") or cfg["mission"]["zones"]["limits"]["run_s"]), int(cfg["mission"]["cycles_total"]))
    scoops = int((cfg["mission"]["zones"].get("dig") or {}).get("scoops", 1))
    old = [x for x in rec["fails"] if not (x.startswith("dump ") and x.endswith(" m off"))
           and not (" digs, planned " in x and len(rec.get("digs") or []) == int(cfg["mission"]["cycles_total"]) * scoops)]
    return dict(berm=b, fails=old + b["fails"])


def speed_overrides(factor):
    """What `--speed-factor` adds to the settings of the brain AND the Webots controller (autonomy/simspeed.py). 1.0: nothing, the run is as before."""
    from autonomy.simspeed import speed_factor
    f = speed_factor({"webots": {"speed_factor": factor}})                   # refuses nonsense
    return {} if f == 1.0 else {"webots": {"speed_factor": f}}


def run_one(case, seed, args, extra):
    slot = getattr(args, "slot", None)                                      # other tools (moved_rocks.py) build their own args
    cfg0 = base_cfg()
    plan = slot_plan(cfg0, slot or 0)
    bad = slot_refusals(plan, slot is not None, cfg0["zone_eval"])
    if bad:                                                                 # BEFORE anything starts: the cleanup below must never stop someone else's run
        raise SystemExit("refusing to start: " + "; ".join(bad))
    tmp = tempfile.mkdtemp(prefix="zeval_", dir=args.out)
    tag = f"{case['name']}_{args.nav}_s{seed}{args.label}"
    rec = dict(case=case["name"], seed=seed, nav=args.nav, label=args.label, dir=tmp, overrides=extra, run=runinfo.git_info())
    run = make_run(case, seed, tmp)
    rec["world_sha"] = hashlib.sha256(run["text"].encode()).hexdigest()[:12]
    cycles, limit_s = run_length(case, args)
    rec.update(cycles=cycles, limit_s=limit_s)
    if case.get("real"):
        run["rover"]["mission"]["zones"]["limits"]["run_s"] = limit_s       # the rover knows how long an attempt lasts
    ov = deep_merge(run["rover"], {"mission": {"cycles_total": cycles}, "explorer": {"odom_source": "fused", "native_fallback": True}})      # as on the rover
    if args.nav == "explorer":
        ov = deep_merge(ov, STEER)
    fast = speed_overrides(getattr(args, "speed_factor", 1.0))
    asked = fast["webots"]["speed_factor"] if fast else 1.0
    ov = deep_merge(deep_merge(deep_merge(ov, extra), slot_overrides(plan)), fast)
    rec["asked_speed"] = asked
    brain_ov = json.loads(json.dumps(ov))                                   # the brain (WSL on Windows) reads the layout file through its own path
    if os.name == "nt":
        brain_ov["world"]["arena_file"] = win_to_wsl(brain_ov["world"]["arena_file"])
    text = json.dumps(brain_ov)
    assert len(text) < ROS_ENV_MAX
    json.dump(ov, open(os.path.join(tmp, "rover_overrides.json"), "w"), indent=1)
    if run["host"]:                                                         # what the rover is NOT told
        rec["real"] = run["hidden"]
        json.dump(run["hidden"], open(os.path.join(tmp, "sim_real_hidden.json"), "w"), indent=1)
    log = os.path.join(tmp, "ros.log")
    zc = run["cfg"]["zone_eval"]
    port, rows, st, wb, ros, fh, note = plan["dashboard"], [], {}, None, None, None, ""
    env = brain_env(text, tmp, plan if slot is not None else None, f"{case['name']}|{seed}")     # up AND down get the same one
    t_wall = time.time()
    try:
        wb = WebotsRun("zone", world_text=run["text"], overrides=deep_merge(ov, run["host"]), dashboard=False, realtime=not fast, autostart=False, stage=6, render=args.render,
                       env={"CATERPILLAR_IO_SERVER": "1"}, rc=slot_run_config(plan))
        shutil.copytree(os.path.join(ROOT, "worlds", "textures"), os.path.join(wb.dir, "worlds", "textures"), dirs_exist_ok=True)
        wb.start(ready=lambda: True)
        fh = open(log, "w", encoding="utf-8")
        ros = subprocess.Popen(ros_cmd(["up", "webots", "--no-server", "--nav", args.nav, "--no-rviz", "--no-gui"], args.distro), env=env, stdout=fh, stderr=subprocess.STDOUT,
                               start_new_session=True)
        alive = lambda: ros.poll() is None and wb.alive()                      # noqa: E731
        if not _wait_until(lambda: _api(port, "/api/state", timeout=zc["api_check_s"]).get("truth"), zc["brain_wait_s"], zc["brain_step_s"], alive):
            raise RuntimeError("the brain did not answer")
        bad = check_brain_world(_api(port, "/api/world", timeout=zc["world_read_s"]), run["cfg"]["_world"].display_json(), zc)
        rec["brain_world"] = "ok" if not bad else bad
        if bad:
            raise RuntimeError("the brain's world is not the generated one: " + "; ".join(bad))
        if args.nav == "explorer" and not _wait_until(lambda: 'ALIGN {"rtab": [' in _read(log), zc["rtab_wait_s"], zc["rtab_step_s"], alive):
            raise RuntimeError("RTAB-Map gave no pose")
        if args.nav != "native":
            _wait_until(lambda: "Managed nodes are active" in _read(log), zc["nodes_wait_s"], zc["nodes_step_s"], alive)
        _api(port, "/api/cmd", {"name": "start", "arg": None})
        t0 = w0 = None
        while time.time() - t_wall < args.wall:
            if not alive():
                note = "Webots or the ROS stack exited"
                break
            try:
                st = _api(port, "/api/state", timeout=zc["api_poll_s"])
            except Exception:
                time.sleep(zc["retry_s"])
                continue
            t = float(st.get("t") or 0.0)
            if t0 is None:
                t0, w0 = t, time.time()
            p = st.get("pose") or {}
            if st.get("truth") and (not rows or t > rows[-1]["t"]):
                rows.append(dict(t=t - t0, truth=[float(v) for v in st["truth"][:3]], pose=[p["x"], p["y"], p["yaw"]] if p else None, err=p.get("err"),
                                 state=st.get("mission"), step=st.get("step"), nav=st.get("nav"), dist=float(st.get("dist_total") or 0.0), cmd=st.get("cmd"),
                                 lim=(st.get("safety") or {}).get("limit") if isinstance(st.get("safety"), dict) else None,
                                 drv=(st.get("explorer") or {}).get("driver")))
            if st.get("mission") in ("DONE", "FAULT") or t - t0 > limit_s:
                break
            time.sleep(args.poll / asked)                                    # the same number of rows per simulated second
        rec.update(state=st.get("mission"), reason=(note or st.get("reason") or "")[:160], t=round(rows[-1]["t"], 1) if rows else None, zone=st.get("zone_log"),
                   speed=round(rows[-1]["t"] / max(time.time() - (w0 or t_wall), 1), 2) if rows else None)
        with open(os.path.join(tmp, "rows.jsonl"), "w") as f:
            f.writelines(json.dumps(r) + "\n" for r in rows)
        rec.update(score(rows, run, case, cycles))
        rec.update(more_scores(rows, run, case, rec, tmp))
        rec.update(drivers(st))
        if st.get("mission") != "DONE":
            rec["fails"].insert(0, f"ended in {st.get('mission')}: {rec['reason']}")
        rec.update(align_errors(_read(log).splitlines()) if args.nav == "explorer" else {})
        try:
            craters = [f for f in run["T"].features if f.get("type") == "crater"]
            rec["detect"] = detection_report(_api(port, "/api/world", timeout=zc["world_read_s"]).get("learned") or [], run["T"].rocks, craters, case["H"], zc)
        except Exception as e:                                              # the brain may be gone already: no score, not a failed run
            rec["detect"] = f"not read: {e!r}"[:120]
        text_log = _read(log)
        rec["nav2_goals"] = text_log.count("Begin navigating from current location")
        rec["recoveries"] = text_log.count("recovery: ")
        try:
            import types
            path = [(r["t"], *r["truth"]) for r in rows]
            L2 = types.SimpleNamespace(**{})                                    # noqa: F841
            plot_run(os.path.join(args.out, tag + ".png"), run["layers"], path, run["start"], run["dig"], [dict(kind="dump", x=run["dump"][0], y=run["dump"][1])]
                     + [dict(kind="", x=o["x"], y=o["y"]) for o in run["T"].rocks], f"{tag}: {rec['state']} t={rec['t']} {'; '.join(rec['fails']) or 'PASS'}"[:150])
        except Exception as e:
            rec["plot_error"] = repr(e)[:100]
    except Exception as e:
        rec.update(error=repr(e)[:300], fails=[f"error: {e!r}"[:200]])
    finally:
        try:
            subprocess.run(ros_cmd(["down"], args.distro), env=env, capture_output=True, timeout=zc["down_s"])
        except (OSError, subprocess.TimeoutExpired) as e:
            rec["down_error"] = repr(e)[:100]
        if ros is not None:
            stop_process_tree(ros, zc["stop_tree_s"])
        if fh is not None:
            fh.close()
        if wb is not None:
            wb.stop(cleanup=True)
    rec["fails_old_rule"] = old_rule(rec["fails"], rec.get("digs") or [])
    rec["wall_s"] = round(time.time() - t_wall)
    rec["run"] = brain_run_info(tmp) or rec["run"]
    return rec


def brain_run_info(tmp):
    """What the brain itself wrote at the top of its run log (autonomy/runinfo.py): the code and settings that really drove. None = no such log."""
    try:
        for f in sorted(os.listdir(os.path.join(tmp, "logs"))):
            with open(os.path.join(tmp, "logs", f), encoding="utf-8", errors="replace") as fh:
                for line in fh:
                    if '"world"' in line[:60]:
                        return json.loads(line)["world"].get("run")
    except (OSError, ValueError, KeyError, AttributeError):
        pass
    return None


def main():
    zc = zone_cfg()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--case", nargs="+", default=["flat:9x5"])
    ap.add_argument("--seeds", nargs="+", type=int, default=[1, 2, 3])
    ap.add_argument("--cycles", type=int, default=None)
    ap.add_argument("--nav", default="explorer", choices=("explorer", "native", "nav2"))
    ap.add_argument("--sim-limit", type=float, default=None)
    ap.add_argument("--wall", type=float, default=zc["wall_s"])
    ap.add_argument("--poll", type=float, default=zc["poll_s"])
    ap.add_argument("--render", action="store_true")
    ap.add_argument("--distro", default=zc["distro"], help="Windows only: the WSL distro with the built ros2_ws (ignored on Linux)")
    ap.add_argument("--slot", type=int, default=None, help="run slot N for parallel runs: ports, ROS domain and the stop rules are separate (default: none = slot 0 as before)")
    ap.add_argument("--label", default="")
    ap.add_argument("--speed-factor", type=float, default=1.0, help="Webots at this many times real time (autonomy/simspeed.py); 1.0 = real time as before")
    ap.add_argument("--overrides", default="{}", help="JSON or @file, merged into what the rover is told (experiments)")
    ap.add_argument("--stop-after", type=int, default=zc["stop_after"], help="stop a case after this many failed runs")
    ap.add_argument("--make-only", action="store_true", help="only write the world files")
    a = ap.parse_args()
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    extra = json.loads(open(a.overrides[1:]).read() if a.overrides.startswith("@") else a.overrides)
    for c in a.case:
        case, bad = parse_case(c), 0
        for seed in a.seeds:
            if a.make_only:
                r = make_run(case, seed, tempfile.mkdtemp(prefix="zmake_", dir=a.out))
                p = os.path.join(a.out, f"{case['name']}_s{seed}.wbt")
                open(p, "w").write(r["text"])
                print(p, "start", r["start"], "dig", r["dig"], "dump", r["dump"], "rocks", len(r["T"].rocks), flush=True)
                continue
            rec = run_one(case, seed, a, extra)
            with open(os.path.join(a.out, "runs.jsonl"), "a") as f:
                f.write(json.dumps(rec, default=str) + "\n")
            print(f"{'PASS' if not rec['fails'] else 'FAIL'} {c} {a.nav} s{seed}{a.label}: {rec.get('state')} t={rec.get('t')} digs={[d['err'] for d in rec.get('digs', [])]} "
                  f"dumps={[d['err'] for d in rec.get('dumps', [])]} wall={rec.get('wall_clear_m')} rock={rec.get('rock_clear_m')} path x{rec.get('path_ratio')} ellipse={rec.get('ellipse_in')} "
                  f"dist%={rec.get('dist_err_pct')} yaw={rec.get('yaw_err_max_deg')} time={rec.get('time_s')} speed={rec.get('speed')} berm={[round(100 * d['share']) for d in (rec.get('berm') or {}).get('dumps', [])]} rock_touches={rec.get('rock_touches')} jams={rec.get('jams')} ({rec.get('jam_s')} s) (wall {rec.get('wall_s')} s) {runinfo.code_text(rec['run'])} world {rec.get('world_sha')} "
                  f"digs<={zc['accept_dig_m']:g}m+arm={'FAIL' if rec['fails'] else 'PASS'} old-rule<={zc['accept_dig_old_m']:g}m={'FAIL' if rec['fails_old_rule'] else 'PASS'} {'; '.join(rec['fails'])}", flush=True)
            d = rec.get("detect")
            if isinstance(d, dict):
                print(f"   learned by itself: rocks {d['rock']['found']}/{d['rock']['truth']}, craters {d['crater']['found']}/{d['crater']['truth']}, "
                      f"false {len(d['false'])}; missed {d['rock']['missed'] + d['crater']['missed']}", flush=True)
            bad += bool(rec["fails"])
            if bad >= a.stop_after and seed != a.seeds[-1]:
                print(f"{c}: {bad} failed runs, setup stopped early", flush=True)
                break


if __name__ == "__main__":
    main()
