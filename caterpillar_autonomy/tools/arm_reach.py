"""Would the arm have touched something? Judged on the simulator's truth for every dig and dump (tools/zone_eval.py). Pure functions.

The arm does not move in the simulators (features.mechanism only waits), so the AREA IT WOULD SWEEP is checked, from the true pose during the arm step.
ASSUMPTION, two arms, because nobody has measured the real one: a touch of either is a touch.
  config  the arm of robot.yaml `arm:` (CALIBRATE placeholders): the rectangle from the front of the body to arm.dig.reach_x_m / arm.dump.x_m, as wide as
          zone_eval.arm_width_m, at its end as wide as zone_eval.bucket_width_m
  cad     the arm of the CAD model (tools/cad_rover.py; front right corner, 0.62 m long): from its yaw axis straight ahead to its full length
Both lie on the GROUND (strict: a low rock under a raised arm counts as a touch). Roll, pitch and an arm turned to the side are left out.

Touch = a wall within the swept area at any height (an arm above a wall is outside the arena); a rock when the arm is there no higher than the top of the
rock + SLACK_M; a crater when the arm is over the bowl or its rim no higher than the ground beside it + SLACK_M (the bucket scoops there).
"""
import functools
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import cad_rover  # noqa: E402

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


def _rect(x0, x1, y, width):
    x = np.linspace(x0, x1, max(2, int(math.ceil((x1 - x0) / CELL_M)) + 1))
    Y, X = np.meshgrid(np.linspace(y - width / 2, y + width / 2, max(2, int(math.ceil(width / CELL_M)) + 1)), x)
    return np.stack([X.ravel(), Y.ravel(), np.zeros(X.size)], -1)


def config_sweep(cfg, task):
    """The robot-frame points (x, y, z = 0, the ground) under the arm of robot.yaml during `task` (dig | dump): a strip as wide as the arm from the front of the
    body to the bucket's point, and one as wide as the bucket where the bucket works (dig: also the drag towards the rover)."""
    a, z, front = cfg["arm"], cfg["zone_eval"], cfg["robot"]["length_m"] / 2
    dig = task == "dig"
    reach, y = (float(a["dig"]["reach_x_m"]), float(a["dig"]["reach_y_m"])) if dig else (float(a["dump"]["x_m"]), float(a["dump"]["y_m"]))
    if reach <= front:
        raise ValueError(f"arm.{task}: the bucket's point ({reach} m) is not ahead of the body ({front} m)")       # no silent pass: nothing would be judged
    back = (float(a["dig"]["drag_m"]) if dig else 0.0) + z["bucket_width_m"] / 2
    return np.concatenate([_rect(front, reach, y, z["arm_width_m"]), _rect(max(front, reach - back), reach, y, z["bucket_width_m"])])


def cad_sweep():
    """The same for the CAD arm: anywhere from the yaw axis to its full length ahead, down to the ground, as wide as its bucket."""
    w = cad_arm()
    x = np.linspace(w["x"], w["x"] + w["reach"], int(math.ceil(w["reach"] / CELL_M)) + 1)
    y = np.linspace(w["y"] - w["bucket"], w["y"] + w["bucket"], int(math.ceil(2 * w["bucket"] / CELL_M)) + 1)
    X, Y = np.meshgrid(x, y)
    return np.stack([X.ravel(), Y.ravel(), np.zeros(X.size)], -1)


def sweeps(cfg):
    return {t: {"config": config_sweep(cfg, t), "cad": cad_sweep()} for t in ("dig", "dump")}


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
