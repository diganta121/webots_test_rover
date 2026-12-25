#!/usr/bin/env python3
"""Webots terrain worlds from the SAME seeded generator as the kinematic simulator (autonomy/sim/terrain.py, PLAN_v7 W7 / SIM-02):

    python tools/make_terrain_world.py                       # worlds/v7_terrain_easy.wbt, _medium.wbt, _hard.wbt
    python tools/make_terrain_world.py --worlds hard --res 0.05 --cam-pitch-deg 15 --cam-z 0.37 --suffix _p15

Reads worlds/lunar_arena.wbt (never written) for the robot node and builds a NEW world:
  * the floor is an ElevationGrid sampled from Terrain.height at --res (default 0.05 m) with contactMaterial "sand" and a
    ContactProperties entry (lower Coulomb friction, soft contact) so the wheels slip; 4 walls 0.5 m high around the 9 x 5 m arena;
  * flat printed tags (tools/make_world.flat_node) at the layout poses, the preset's rocks seated on the ground;
  * the rover: supervisor TRUE, at the layout start; its "camera depth" RangeFinder is a D435 (87 deg horizontal, 424 x 240 -> 56.5 deg
    vertical, 0.3-6 m, Webots noise 0: the z^2 noise is added by adapters/webots_io.py from depth.sim_noise); a "camera ir" Camera
    co-located with it (same FOV / size: the gray image registered to the depth, like the D435 IR1) and a "camera accelerometer" +
    "camera gyro" at the depth camera (the D435i IMU). --cam-pitch-deg / --cam-z move the whole camera slot (pitch + = down).
The kinsim twin of a world: autonomy.sim.terrain.world_overrides(name).
"""
import argparse
import math
import os
import re
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
from autonomy.config import load_config  # noqa: E402
from autonomy.sim.terrain import WORLDS, Terrain, world_overrides  # noqa: E402
from make_world import flat_node, match_brace  # noqa: E402

D435_HFOV = math.radians(87.0)
SAND_TEX = "textures/v7_sand.png"


def _fmt(v):
    s = f"{v:.3f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def sand_texture(path, w=480, h=280):
    """Gray sand-noise texture (world-fixed; the visual camera / VIO need texture)."""
    import cv2
    rs = np.random.default_rng(4321)
    tex = np.zeros((h, w), np.float32)
    for sc, amp in ((2, 30), (6, 25), (20, 20)):
        small = rs.normal(0, 1, (h // sc + 2, w // sc + 2)).astype(np.float32)
        tex += amp * cv2.resize(small, (w, h), interpolation=cv2.INTER_CUBIC)
    img = np.clip(170 + tex, 60, 245).astype(np.uint8)
    rgb = np.stack([img * 0.80, img * 0.72, img * 0.58], -1).astype(np.uint8)       # sand tint (BGR)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, rgb, [cv2.IMWRITE_PNG_COMPRESSION, 9])


def elevation_node(T, res):
    nx = int(round(T.w / res)) + 1
    ny = int(round(T.h / res)) + 1
    xs, ys = T.x0 + np.arange(nx) * res, T.y0 + np.arange(ny) * res
    X, Y = np.meshgrid(xs, ys)
    H = T.height(X, Y)                                                   # row j = y, column i = x: index i + j * nx (Webots)
    rows = [" ".join(_fmt(v) for v in H[j]) for j in range(ny)]
    body = "\n".join(rows)
    return H, f'''DEF TERRAIN Solid {{
  translation {T.x0:.4f} {T.y0:.4f} 0
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 1 1 1 roughness 1 metalness 0 baseColorMap ImageTexture {{ url [ "{SAND_TEX}" ] }} }}
      geometry DEF EG ElevationGrid {{
        xDimension {nx}
        xSpacing {res}
        yDimension {ny}
        ySpacing {res}
        thickness 0.3
        height [
{body}
        ]
      }}
    }}
  ]
  name "terrain"
  contactMaterial "sand"
  boundingObject USE EG
  locked TRUE
}}
'''


def walls(T, hgt=0.5, th=0.05, acrylic=False):
    """4 walls. acrylic=True: the real arena (2026) has clear acrylic walls the depth camera / LiDAR do not see reliably: the shape is
    almost fully transparent (Webots range sensors skip transparent shapes) but the wall still blocks the rover (boundingObject)."""
    look = "baseColor 0.8 0.9 1.0 transparency 0.95 roughness 0.1" if acrylic else "baseColor 0.55 0.55 0.6 roughness 1"
    out = []
    for name, cx, cy, sx, sy in (("wall_s", T.cx, T.y0 - th / 2, T.w + 2 * th, th), ("wall_n", T.cx, T.y1 + th / 2, T.w + 2 * th, th),
                                 ("wall_w", T.x0 - th / 2, T.cy, th, T.h), ("wall_e", T.x1 + th / 2, T.cy, th, T.h)):
        out.append(f'Solid {{\n  translation {cx:.3f} {cy:.3f} {hgt / 2 - 0.1:.3f}\n  children [ Shape {{ appearance PBRAppearance {{ {look} '
                   f'metalness 0 }} geometry Box {{ size {sx:.3f} {sy:.3f} {hgt + 0.2:.3f} }} }} ]\n  name "{name}"\n'
                   f'  boundingObject Box {{ size {sx:.3f} {sy:.3f} {hgt + 0.2:.3f} }}\n  locked TRUE\n}}')
    return "\n".join(out) + "\n"


def rock_z(T, o):
    """Centre height of a rock node: 5 cm into the ground (it stands on a slope). Shared with terrain_eval's rock moves."""
    h = float(o.get("h", 0.18)) + 0.05
    return float(T.height(o["x"], o["y"])) - 0.05 + h / 2


def rock_nodes(T, rocks):
    out = []
    for i, o in enumerate(rocks):
        h = float(o.get("h", 0.18)) + 0.05
        out.append(f'Solid {{\n  translation {o["x"]:.3f} {o["y"]:.3f} {rock_z(T, o):.4f}\n  children [ Shape {{ appearance PBRAppearance {{ '
                   f'baseColor 0.45 0.43 0.40 roughness 1 metalness 0 }} geometry Cylinder {{ height {h:.3f} radius {o["r"]} }} }} ]\n'
                   f'  name "rock_{i}"\n  boundingObject Cylinder {{ height {h:.3f} radius {o["r"]} }}\n  locked TRUE\n}}')
    return "\n".join(out) + "\n"


def d435_robot(robot, cam_pitch_deg=None, cam_z=None, width=424, height=240):
    """The rover node with a D435-like depth camera, a registered IR camera and a camera IMU."""
    i = robot.index('name "camera depth"')
    a = robot.rindex("RangeFinder {", 0, i)
    b = match_brace(robot, a)
    m = re.search(r"translation ([-\d.]+) ([-\d.]+) ([-\d.]+)", robot[a:b])
    tr = f"{m.group(1)} {m.group(2)} {m.group(3)}"
    rf = (f'RangeFinder {{\n              translation {tr}\n              name "camera depth"\n              fieldOfView {D435_HFOV:.4f}\n'
          f'              width {width}\n              height {height}\n              near 0.1\n              minRange 0.3\n              maxRange 6\n'
          f'              noise 0\n            }}\n            Camera {{\n              translation {tr}\n              name "camera ir"\n'
          f'              fieldOfView {D435_HFOV:.4f}\n              width {width}\n              height {height}\n            }}\n'
          f'            Accelerometer {{\n              translation {tr}\n              name "camera accelerometer"\n            }}\n'
          f'            Gyro {{\n              translation {tr}\n              name "camera gyro"\n            }}')
    robot = robot[:a] + rf + robot[b:]
    if cam_pitch_deg is not None or cam_z is not None:
        j = robot.index("DEF CAMERA_SLOT Pose {")
        k = robot.index("\n", robot.index("translation", j))
        mm = re.search(r"translation ([-\d.]+) ([-\d.]+) ([-\d.]+)", robot[j:k])
        z = float(mm.group(3)) if cam_z is None else float(cam_z) - float(m.group(3))          # the devices may sit above the slot
        line = f"translation {mm.group(1)} {mm.group(2)} {z:.4f}"
        if cam_pitch_deg is not None:
            robot = robot[:k] + re.sub(r"^\n\s*rotation 0 1 0 [^\n]*", "", robot[k:], count=1)      # the slot's own tilt
        if cam_pitch_deg:
            line += f"\n      rotation 0 1 0 {math.radians(cam_pitch_deg):.6f}"
        robot = robot[:j] + robot[j:k].replace(mm.group(0), line) + robot[k:]
    return robot


def misplace_markers(markers, shift_m, yaw_deg, seed):
    """Copies of the markers as a human would place them: each tag moved by a random vector of length <= shift_m and turned by a random
    angle in +-yaw_deg (uniform, seeded: the same seed gives the same errors). The internal map (cfg["markers"]) is NOT touched."""
    rng = np.random.default_rng(int(seed))
    out = {}
    for mid, mk in sorted(markers.items()):
        r, a = shift_m * math.sqrt(float(rng.uniform())), float(rng.uniform(0.0, 2.0 * math.pi))
        dyaw = math.radians(float(rng.uniform(-yaw_deg, yaw_deg)))
        out[mid] = dict(mk, x=float(mk["x"]) + r * math.cos(a), y=float(mk["y"]) + r * math.sin(a), normal_yaw=float(mk["normal_yaw"]) + dyaw)
        print(f"  tag {mid}: moved {r:.3f} m, turned {math.degrees(dyaw):+.1f} deg")
    return out


def build(name, src_text, res=0.05, seed=None, cam_pitch_deg=None, cam_z=None, acrylic=False, tag_shift_m=0.0, tag_yaw_deg=0.0, tag_seed=0, cfg=None, with_walls=True):
    """cfg: a ready config (its arena, tags, start pose and sim.terrain) instead of the named world (tools/zone_eval.py)."""
    cfg = cfg or load_config(profile="webots", overrides=world_overrides(name, seed))
    T = Terrain.from_config(cfg)
    ri = src_text.index("\nRobot {") + 1
    robot = src_text[ri:match_brace(src_text, ri)]
    sp = cfg["start_pose"]
    robot = re.sub(r"^Robot \{\s*\n\s*translation [^\n]*\n\s*rotation [^\n]*\n",
                   f"Robot {{\n  translation {sp['x']:.4f} {sp['y']:.4f} {float(T.height(sp['x'], sp['y'])) + 0.002:.4f}\n"
                   f"  rotation 0 0 1 {sp['yaw']:.5f}\n", robot, count=1)
    if "supervisor TRUE" not in robot:
        robot = robot.replace('controller "caterpillar_controller"', 'controller "caterpillar_controller"\n  supervisor TRUE', 1)
    mount = cfg["camera"]                                                # one place for the simulated mount: profiles.webots.camera in robot.yaml
    robot = d435_robot(robot, mount["pitch_deg"] if cam_pitch_deg is None else cam_pitch_deg, mount["z_m"] if cam_z is None else cam_z)
    head = src_text[:src_text.index("WorldInfo {")]
    head = "\n".join(ln for ln in head.splitlines() if "Rosbot.proto" not in ln and "RectangleArena.proto" not in ln
                     and "AdvertisingBoard.proto" not in ln) + "\n"
    vp = re.search(r"Viewpoint \{.*?\n\}\n", src_text, re.S).group(0)
    bg = "TexturedBackground {\n}\nTexturedBackgroundLight {\n}\n"
    tc = T.cfg
    info = (f'WorldInfo {{\n  info [ "v7 terrain world {name}: preset {tc["preset"]} seed {tc["seed"]} res {res} m (tools/make_terrain_world.py)" ]\n'
            '  contactProperties [\n    ContactProperties {\n      material1 "sand"\n      coulombFriction [ 0.45 ]\n      bounce 0\n'
            '      softERP 0.3\n      softCFM 0.002\n    }\n  ]\n}\n')
    _, eg = elevation_node(T, res)
    placed = misplace_markers(cfg["markers"], tag_shift_m, tag_yaw_deg, tag_seed) if (tag_shift_m or tag_yaw_deg) else cfg["markers"]
    tags = "".join(flat_node(mid, mk) for mid, mk in sorted(placed.items()))
    text = head + info + vp + bg + eg + (walls(T, acrylic=acrylic) if with_walls else "") + robot + "\n" + tags + rock_nodes(T, list(cfg["sim"]["obstacles"]) + T.rocks)
    if text.count("{") != text.count("}"):
        raise SystemExit("generated world has unbalanced braces - not written")
    return text, T, cfg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--worlds", nargs="+", default=list(WORLDS))
    ap.add_argument("--src", default=os.path.join(ROOT, "worlds", "lunar_arena.wbt"))
    ap.add_argument("--res", type=float, default=0.05)
    ap.add_argument("--seed", type=int, default=None, help="override the world's seed (default: the WORLDS table)")
    ap.add_argument("--cam-pitch-deg", type=float, default=None)
    ap.add_argument("--cam-z", type=float, default=None, help="camera height above the ground (m)")
    ap.add_argument("--acrylic", action="store_true", help="clear acrylic walls (not seen by the depth camera), as in the real arena")
    ap.add_argument("--tag-shift-m", type=float, default=0.0, help="physical tags moved by up to this many m (internal map unchanged)")
    ap.add_argument("--tag-yaw-deg", type=float, default=0.0, help="physical tags turned by up to +- this many degrees (internal map unchanged)")
    ap.add_argument("--tag-seed", type=int, default=0)
    ap.add_argument("--suffix", default="")
    ap.add_argument("--outdir", default=os.path.join(ROOT, "worlds"))
    a = ap.parse_args()
    src = open(a.src, encoding="utf-8").read()
    tex = os.path.join(a.outdir, SAND_TEX)
    if not os.path.exists(tex):
        sand_texture(tex)
    for name in a.worlds:
        text, T, cfg = build(name, src, a.res, a.seed, a.cam_pitch_deg, a.cam_z, a.acrylic, a.tag_shift_m, a.tag_yaw_deg, a.tag_seed)
        out = os.path.join(a.outdir, f"v7_terrain_{name}{a.suffix}.wbt")
        if os.path.basename(out) in ("lunar_arena.wbt", "catterpillar-rover.wbt"):
            raise SystemExit("refusing to overwrite an owner world")
        open(out, "w", encoding="utf-8").write(text)
        print(f"wrote {out}: {len(text) // 1024} KB, preset {T.cfg['preset']} seed {T.cfg['seed']}, h {T.raster and T.hmin:.3f}..{T.hmax:.3f} m, "
              f"{len(cfg['sim']['obstacles']) + len(T.rocks)} rocks")


if __name__ == "__main__":
    main()
