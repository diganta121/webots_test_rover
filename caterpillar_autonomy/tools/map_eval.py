"""Map accuracy and garage runs in the kinematic simulator (v8 MAP). Not used by the rover.

  python tools/map_eval.py                 # run 1 maps the simulated garage, run 2 loads the map and drives the same tour, LiDAR and depth-only
  python tools/map_eval.py --secs 400

truth_cells() is the simulator's room (walls + furniture) as surface cells of the grid; map_accuracy() compares the learned grid with it:
  precision = share of the map's occupied cells that lie within tol_m of a true surface (the rest is false obstacle / drift)
  recall    = share of the true surface cells within tol_m of an occupied map cell (only surfaces the rover could see count: the inner
              faces of boxes are never seen, so recall is measured on the cells the map's free space reached, see below)
"""
import argparse
import json
import math
import os
import sys
import tempfile
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def truth_cells(cfg, grid):
    """Bool grid-shaped mask of the true SURFACES (box outlines + the room's walls) from cfg['sim']."""
    m = np.zeros((grid.ny, grid.nx), np.uint8)

    def pt(x, y):
        return int(round((x - grid.ox) / grid.res - 0.5)), int(round((y - grid.oy) / grid.res - 0.5))

    a = cfg["sim"]["arena"]
    x0, x1, y0, y1 = a["cx"] - a["w"] / 2, a["cx"] + a["w"] / 2, a["cy"] - a["h"] / 2, a["cy"] + a["h"] / 2
    rects = [(x0, y0, x1, y1)]
    rects += [(b["x"] - b["w"] / 2, b["y"] - b["h"] / 2, b["x"] + b["w"] / 2, b["y"] + b["h"] / 2) for b in cfg["sim"].get("boxes") or []]
    for (xa, ya, xb, yb) in rects:
        cv2.rectangle(m, pt(xa, ya), pt(xb, yb), 1, 1)
    for o in cfg["sim"].get("obstacles") or []:
        cv2.circle(m, pt(o["x"], o["y"]), max(int(round(o["r"] / grid.res)), 1), 1, 1)
    return m > 0


def map_accuracy(cfg, grid, tol_m=0.10):
    truth = truth_cells(cfg, grid)
    occ = grid.L > grid.thresh
    k = int(math.ceil(tol_m / grid.res))
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
    near_truth = cv2.dilate(truth.astype(np.uint8), ker) > 0
    near_map = cv2.dilate(occ.astype(np.uint8), ker) > 0
    seen = grid.L != 0.0                                    # cells any ray touched
    seen_near = cv2.dilate(seen.astype(np.uint8), ker) > 0
    n_occ, n_truth = int(occ.sum()), int((truth & seen_near).sum())
    prec = float((occ & near_truth).sum()) / max(n_occ, 1)
    rec = float((truth & seen_near & near_map).sum()) / max(n_truth, 1)
    return dict(precision=round(prec, 3), recall=round(rec, 3), occupied_cells=n_occ, truth_cells_seen=n_truth,
                false_cells=int((occ & ~near_truth).sum()))


# Depth-only garage runs model the RealSense D435i (robot.yaml depth.min_range_m default 0.3 m), not the Webots profile's Astra RangeFinder
# (0.6 m). With 0.6 m the simulated camera cannot see a face 0.3-0.5 m beside the rover, the planner (which routes at the lethal radius from
# known cells) cuts an unseen box corner, and 2 of 4 seeds touch it with either version of lidar_proc._prune (REGR-F, TODO.md).
GARAGE_DEPTH_ONLY_MIN_RANGE_M = 0.3


def garage_overrides(mem_dir, lidar, load, box=(-0.5, -0.5, 9.0, 7.0), extra=None):
    from tests.harness import test_overrides
    ov = test_overrides(dict(x=1.0, y=1.0, yaw=0.0))
    ov["memory"] = dict(dir=mem_dir, use_saved_layout=False, load_map=load, autosave=False)
    ov["world"] = dict(arena_file="config/arena_garage.yaml", kind="learned", learned=dict(box=list(box)))
    ov["sim"] = {"collide_walls": True, "obstacles": []}
    ov["features"] = {"lidar": bool(lidar)}
    ov["depth"] = {"enabled": True}
    if not lidar:                                              # the camera is the only range sensor: use the real camera's blind range
        ov["depth"]["min_range_m"] = GARAGE_DEPTH_ONLY_MIN_RANGE_M
    for k, v in (extra or {}).items():
        ov.setdefault(k, {}).update(v) if isinstance(v, dict) else ov.__setitem__(k, v)
    return ov


def run_garage(mem_dir, lidar, load, secs=300, seed=1, save=True, extra=None, stage=6):
    """One tour of the simulated garage. Returns the run_mission dict plus accuracy / timing."""
    from tests.harness import run_mission
    ov = garage_overrides(mem_dir, lidar, load, extra=extra)
    t0 = time.time()
    r = run_mission(stage, seed=seed, secs=secs, start=dict(x=1.0, y=1.0, yaw=0.0), overrides=ov)
    core = r["core"]
    r["wall_s"] = round(time.time() - t0, 1)
    r["accuracy"] = map_accuracy(core.cfg, core.grid) if core.grid is not None else None
    if save:
        r["saved"] = core.memory.save(core)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--secs", type=float, default=300.0)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    out = {}
    for name, lidar in (("lidar+depth", True), ("depth-only", False)):
        mem = tempfile.mkdtemp(prefix="garage_mem_")
        for run, load in (("run1", False), ("run2", True)):
            r = run_garage(mem, lidar, load, a.secs, a.seed)
            out[f"{name}/{run}"] = dict(state=r["state"], reason=r["reason"], sim_t=r["t"], collided=r["collided"], min_obstacle_m=r["min_obst"],
                                        wall_s=r["wall_s"], accuracy=r["accuracy"])
            print(name, run, json.dumps(out[f"{name}/{run}"]))
    return out


if __name__ == "__main__":
    main()
