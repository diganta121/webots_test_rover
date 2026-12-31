#!/usr/bin/env python3
"""Is this setup allowed in a CAC 2027 run? Reads the rover's settings; opens no port and moves nothing.

    python tools/comp_preflight.py          # exit 0 = go, 1 = NO-GO

It checks what a file can show. Tag places against the real arena, the arm, the sensors and the walls proof (tools/no_wall_proof.py) stay yours.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from autonomy.config import load_config  # noqa: E402

TAG_MAX_M, TAG_TOP_M = 0.25, 0.60      # rules: a marker is at most 25 x 25 cm and within 60 cm of height, in the start zone only


def check(cfg):
    """-> (fails, warns): lists of plain sentences."""
    fails, warns = [], []
    comp = cfg.get("competition") or {}
    if not comp.get("no_walls"):
        fails.append("the arena walls are used: start with --no-walls")
    if (comp.get("keep_in") or {}).get("enabled") or comp.get("keep_in_box"):
        warns.append("a keep-in limit from the arena size is on: not yet allowed by the judges (docs/NO_WALLS.md)")
    if cfg.get("bot") not in (None, "", "final"):
        fails.append(f"the settings of another robot are loaded (bot {cfg['bot']!r})")
    world = getattr(cfg.get("_world"), "L", None) or {}
    start = (world.get("zones") or {}).get("start")
    markers = world.get("markers") or {}
    if not start or not markers:
        fails.append("the arena file has no start zone or no tags")
    for i, m in markers.items() if start else []:
        size, z = float(m.get("size_m", cfg["vision"]["tag_size_m"])), float(m.get("center_z", 0.0))
        if not (start["x"] <= m["x"] <= start["x"] + start["w"] and start["y"] <= m["y"] <= start["y"] + start["h"]):
            fails.append(f"tag {i} is outside the start zone")
        if size > TAG_MAX_M:
            fails.append(f"tag {i} is {size:.2f} m in the arena file (at most {TAG_MAX_M})")
        if z + size / 2.0 > TAG_TOP_M + 1e-9:
            fails.append(f"tag {i} reaches {z + size / 2.0:.2f} m high (at most {TAG_TOP_M})")
        if abs(size - float(cfg["vision"]["tag_size_m"])) > 0.005:
            fails.append(f"tag {i}: arena file says {size:.2f} m, vision.tag_size_m says {cfg['vision']['tag_size_m']:.2f}: distances would be wrong")
    if world.get("obstacles"):
        fails.append(f"the arena file lists {len(world['obstacles'])} rocks / craters: no obstacle places may be loaded")
    feats = cfg["features"]
    if not feats.get("lidar"):
        fails.append("the LiDAR is off (features.lidar): the competition rover has one (owner 2026-12-31)")
    if not feats.get("depth"):
        fails.append("the depth camera is off: a flat LiDAR does not see craters")
    if ((cfg["mission"].get("profiles") or {}).get("use")) != "cac10":
        fails.append("the 10 minute run clock is off: set mission.profiles.use: cac10")
    if not feats.get("mechanism"):
        warns.append("the arm / dump mechanism is off: no sand, so only the travel points")
    if int(cfg["mission"].get("cycles_total", 0)) < 2:
        warns.append("fewer than 2 cycles planned: 600 points need 2")
    return fails, warns + list(cfg.get("_config_warnings") or [])


def main():
    cfg = load_config(profile="hardware")
    fails, warns = check(cfg)
    for w in warns:
        print("WARN  " + w)
    for f in fails:
        print("FAIL  " + f)
    print("NO-GO" if fails else "GO (file checks only)")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
