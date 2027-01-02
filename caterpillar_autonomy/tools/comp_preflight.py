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
    if cfg.get("bot") == "final":
        check_final(cfg, fails, warns)
    if arm_playback_on(cfg):
        fails.extend(arm_playback_problems(cfg))
        if no_current_sensors(cfg):
            warns.append(NO_CURRENT_WARNING)
    return fails, warns + list(cfg.get("_config_warnings") or [])


NO_CURRENT_WARNING = "the arm has NO current sensors: no overload or jam protection, keep the servo supply switch in reach"


def arm_playback_on(cfg):
    return bool(((cfg.get("arm") or {}).get("playback") or {}).get("enabled"))


def no_current_sensors(cfg):
    return not ((cfg.get("arm") or {}).get("current") or {}).get("fitted", True)


def arm_playback_problems(cfg):
    """Why a recorded motion or the gate would be refused (arm.playback), read with the player's own loaders. No port, nothing moves."""
    from autonomy.arm.playback import Playback
    pb = cfg["arm"]["playback"]
    player, out = Playback(pb), []
    motions = pb.get("motions") or {}
    if not motions.get("EXCAVATE"):
        out.append("arm: no recorded motion for EXCAVATE (arm.playback.motions)")
    for action, names in motions.items():
        for name in names:
            path = os.path.join(player.dir, "motions", name)
            if not os.path.isfile(path):
                out.append(f"arm: motion file for {action} is missing: {os.path.relpath(path, ROOT)}")
                continue
            try:
                if not player._motion([name], 0.0):
                    out.append(f"arm: motion file for {action} has no poses: {os.path.relpath(path, ROOT)}")
            except Exception as e:
                out.append(f"arm: motion file for {action} cannot be read: {os.path.relpath(path, ROOT)} ({e})")
    path = os.path.join(player.dir, pb["gate_file"])
    why = ""
    if not os.path.isfile(path):
        why = "missing"
    else:
        try:
            if len(player._gate([0.0] * 5)) < 2:
                why = "incomplete (every gate time is 0)"
        except Exception as e:
            why = f"incomplete or unreadable ({e})"
    if why:
        out.append(f"arm: gate settings {os.path.relpath(path, ROOT)} {why}: DUMP is refused, no sand on the berm "
                   "(set them on the GATE page of movis/Arm_GUI)")
    return out


def check_final(cfg, fails, warns):
    """What the owner said the competition bot has (2027-01-01): two cameras, the RealSense IMU and a BNO086, an RPLIDAR."""
    cam, rear, imu = cfg.get("camera") or {}, cfg.get("camera_rear") or {}, cfg.get("imu") or {}
    if int(cfg.get("stage", 0)) < 6:
        fails.append(f"stage {cfg.get('stage')}: the dig / dump mission needs stage 6")
    if cam.get("source") != "realsense":
        fails.append(f"the front camera is {cam.get('source')!r}, not the RealSense")
    if not rear.get("enabled"):
        fails.append("the rear camera is off (camera_rear.enabled)")
    if str(imu.get("source")) != "fused" or str((imu.get("fusion") or {}).get("primary")) != "bno085":
        fails.append("the two IMUs are not fused (imu.source: fused, imu.fusion.primary: bno085)")
    if (cfg.get("lidar") or {}).get("kind") != "rplidar":
        fails.append("the LiDAR kind is not rplidar")
    if not rear.get("verified"):
        warns.append("the rear camera's position is not measured (camera_rear.verified)")
    if not (cfg.get("realsense_mount") or {}).get("x_verified"):
        warns.append("the RealSense position is not measured (realsense_mount.x_verified)")
    warns.extend("not measured yet: " + line for line in calibrate_lines())


def calibrate_lines(path=os.path.join(ROOT, "config", "robot.yaml")):
    """The lines of bots.final in robot.yaml that are still marked CALIBRATE or EDIT."""
    out, inside = [], False
    with open(path, encoding="utf-8") as f:
        for line in f:
            if line.startswith("  final:"):
                inside = True
            elif inside and line.strip() and not line.startswith("    "):
                break
            elif inside and ("CALIBRATE" in line or "EDIT" in line):
                out.append(" ".join(line.split()))
    return out


def main():
    os.environ.setdefault("CATERPILLAR_BOT", "final")     # the same default as rover.sh up hw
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
