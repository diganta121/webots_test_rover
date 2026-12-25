"""Would the arm have touched something? Judged on the simulator's truth for every dig and dump (tools/zone_eval.py). Pure functions.

The arm does not move in the simulators (features.mechanism only waits), so the AREA IT WOULD SWEEP is checked, from the true pose during the arm step.
ASSUMPTION, two arms, because nobody has measured the real one: a touch of either is a touch.
  config  the arm of robot.yaml `arm:` (CALIBRATE placeholders, bucket 1.00 - 1.10 m ahead of the rover's middle): the planned path of autonomy/arm/excavate.py,
          every link at every step, stow -> dig -> stow and stow -> dump -> stow
  cad     the arm of the CAD model (tools/cad_rover.py; front right corner, 0.62 m long): swung from upright straight forward down to the ground
Widths of links and bucket are those of the CAD shapes. The rover's roll and pitch, a scoop that is retried shallower and an arm turned to the side are left out.

Touch = a wall within the swept area at any height (an arm above a wall is outside the arena); a rock when the arm is there no higher than the top of the
rock + SLACK_M; a crater when the arm is over the bowl or its rim no higher than the ground beside it + SLACK_M (the bucket scoops there).
"""
import functools
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import cad_rover  # noqa: E402
from autonomy.arm.excavate import Excavator  # noqa: E402

ASSUMPTION = "the arm is off in the simulator: the area it would sweep, arm of robot.yaml (placeholders) and arm of the CAD model"
MARK = "the arm would touch"
KINDS = ("wall", "rock", "crater")
CELL_M, SLACK_M = 0.02, 0.03
DIG_STATES = ("EXC_ARM_DOWN", "EXC_ADVANCE", "EXC_ARM_UP", "EXC_RETREAT")
MOVED_M, MOVED_RAD = 0.01, 0.01         # a pose nearer than this to the last one judged is the same place


@functools.lru_cache(maxsize=1)
def cad_arm():
    """-> dict(x, y = the yaw axis on the robot, reach = to the bucket's edge, link, bucket = half widths), from the meshes (arm stretched out to the right)."""
    base = cad_rover.to_base(cad_rover.SHOULDER)
    link = np.concatenate([cad_rover.to_base(cad_rover.stl(n)).reshape(-1, 3) for n in ("arm_3_1", "arm_4_1")])
    bucket = cad_rover.to_base(cad_rover.stl("collector_1")).reshape(-1, 3)
    return dict(x=float(base[0]), y=float(base[1]), reach=float(base[1] - bucket[:, 1].min()), link=float(np.ptp(link[:, 0])) / 2, bucket=float(np.ptp(bucket[:, 0])) / 2)


def _lowest(P):
    """(N, 3) points -> one per CELL_M cell of the ground plan, the lowest."""
    k = np.round(P[:, :2] / CELL_M).astype(int)
    o = np.lexsort((P[:, 2], k[:, 1], k[:, 0]))
    k, P = k[o], P[o]
    return P[np.r_[True, np.any(k[1:] != k[:-1], axis=1)]]


def config_sweep(cfg, task):
    """The robot-frame points (x, y, z above the ground) the arm of robot.yaml passes during `task` (dig | dump), as wide as links and bucket are."""
    ex, w = Excavator(cfg), cad_arm()
    segs, why = (ex.plan_dig if task == "dig" else ex.plan_dump)(ex.chain.home_servo())
    if why:
        raise ValueError(f"arm: in robot.yaml cannot {task}: {why}")            # no silent pass: without a plan there is nothing to judge
    out = []
    for q in (q for s in segs for q in s.qs):
        pts, R = ex.chain.fk_points(q)
        side = R[:, 1]
        for i, (a, b) in enumerate(zip(pts[:-1], pts[1:])):
            half = w["bucket"] if i == len(pts) - 2 else w["link"]
            f = np.linspace(0.0, 1.0, max(2, int(math.ceil(np.linalg.norm(b - a) / CELL_M)) + 1))[:, None]
            s = np.linspace(-half, half, int(math.ceil(2 * half / CELL_M)) + 1)
            out.append(((a + f * (b - a))[:, None, :] + s[None, :, None] * side).reshape(-1, 3))
    return _lowest(np.concatenate(out))


def cad_sweep():
    """The same for the CAD arm: anywhere from the yaw axis to its full length ahead, down to the ground, as wide as its bucket."""
    w = cad_arm()
    x = np.linspace(w["x"], w["x"] + w["reach"], int(math.ceil(w["reach"] / CELL_M)) + 1)
    y = np.linspace(w["y"] - w["bucket"], w["y"] + w["bucket"], int(math.ceil(2 * w["bucket"] / CELL_M)) + 1)
    X, Y = np.meshgrid(x, y)
    return np.stack([X.ravel(), Y.ravel(), np.zeros(X.size)], -1)


@functools.lru_cache(maxsize=8)
def _sweeps(arm_json):
    cfg = {"arm": json.loads(arm_json)}
    return {t: {"config": config_sweep(cfg, t), "cad": cad_sweep()} for t in ("dig", "dump")}


def sweeps(cfg):
    return _sweeps(json.dumps(cfg["arm"], sort_keys=True))


def clearances(pose, points, T, W=None, H=None):
    """-> {wall, rock, crater: metres between the swept points and the nearest of them (9.0 = none near); <= 0 = touch}. W, H None: no walls."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    px, py = x + c * points[:, 0] - s * points[:, 1], y + s * points[:, 0] + c * points[:, 1]
    z = points[:, 2] + float(T.height(x, y))
    out = dict.fromkeys(KINDS, 9.0)
    if W is not None:
        out["wall"] = float(min(px.min(), py.min(), W - px.max(), H - py.max()))
    for kind, things in (("rock", T.rocks), ("crater", [f for f in T.features if f["type"] == "crater"])):
        for o in things:
            r = float(o["r"])
            if kind == "rock":
                top = float(T.height(o["x"], o["y"])) + float(o["h"])
            else:                                                # the ground beside the bowl, and the rim on top of it (Terrain: gone at about 1.25 r)
                a = np.linspace(0.0, 2 * math.pi, 16, endpoint=False)
                top, r = float(np.max(T.height(o["x"] + 1.25 * r * np.cos(a), o["y"] + 1.25 * r * np.sin(a)))) + float(o.get("rim_h", 0.0)), 1.25 * r
            low = z <= top + SLACK_M
            if low.any():
                out[kind] = min(out[kind], float(np.hypot(px[low] - o["x"], py[low] - o["y"]).min()) - r)
    return out


def check(rows, cfg, T, W=None, H=None):
    """-> one dict(kind dig | dump, n, t, config = {wall, rock, crater}, cad = {...}, touch = [...]) per arm action: the least clearance over all true poses in it."""
    sw, out, prev, last, n = sweeps(cfg), [], None, None, dict(dig=0, dump=0)
    for r in rows:
        kind = "dump" if r["state"] == "DUMP" else "dig" if r["state"] in DIG_STATES else None
        if kind is not None:
            pose = tuple(float(v) for v in r["truth"][:3])
            if kind != prev:
                n[kind] += 1
                out.append(dict(kind=kind, n=n[kind], t=round(r["t"], 1), config=dict.fromkeys(KINDS, 9.0), cad=dict.fromkeys(KINDS, 9.0)))
                last = None
            if last is None or math.hypot(pose[0] - last[0], pose[1] - last[1]) > MOVED_M or abs(math.remainder(pose[2] - last[2], 2 * math.pi)) > MOVED_RAD:
                last = pose
                for name, pts in sw[kind].items():
                    for k, v in clearances(pose, pts, T, W, H).items():
                        out[-1][name][k] = min(out[-1][name][k], round(v, 3))
        prev = kind
    for e in out:
        e["touch"] = [f"{k} ({a} arm)" for k in KINDS for a in ("config", "cad") if e[a][k] <= 0.0]
    return out


def fails(events):
    """One line per arm action that touches something. All begin with MARK: the rule is new since 2026-12-26 (zone_eval.old_rule)."""
    return [f"{MARK} a {', a '.join(e['touch'])} at {e['kind']} {e['n']}" for e in events if e["touch"]]
