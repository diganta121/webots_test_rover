#!/usr/bin/env python3
"""Generate a Webots world from the arena layout:
    python tools/make_world.py [--src worlds/catterpillar-rover.wbt] [--out worlds/lunar_arena.wbt]

Takes your original world (robot, lights, protos untouched) and
  * sets the arena to 9 x 5 m with its corner at (0, 0), so Webots coordinates == the core's internal frame (x right, y up),
  * moves the robot to the layout start pose and sets supervisor TRUE (ground truth for logs, pattern test, simulated YOLO),
  * replaces the AprilTag boards with FLAT tags at the layout tag poses (--markers flat, the default: the texture 1 mm in front of a
    white quiet-zone plate on a thin post, the tag plane exactly at the layout position, like a printed tag) or the old
    AdvertisingBoard (--markers board). The board is NOT flat: its proto resets a frameThickness below 0.1 to 0.6 m and recesses
    the display 6 cm behind a 10 cm frame, so seen 15+ deg off-axis the frame hides part of the tag border and the decoder fails
    (in a probe of 28 views with a tag in sight only 5-8 decoded), and the tag plane sits 0.24 m in front of the layout position.
  * adds rocks (cylinders the LiDAR and depth camera see), craters (dark discs: visual only, NOT real holes in Webots)
    and translucent zone markings.
Re-run it after changing flips / start pose / tags / obstacles in the dashboard Setup tab (with the same profile).
"""
import argparse
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from autonomy.config import load_config  # noqa: E402


def match_brace(text, start):
    depth, i = 0, text.index("{", start)
    while i < len(text):
        depth += (text[i] == "{") - (text[i] == "}")
        i += 1
        if depth == 0:
            return i
    raise ValueError("unbalanced braces")


def hex_to_rgb(h):
    h = h.lstrip("#")
    return tuple(round(int(h[i:i + 2], 16) / 255.0, 3) for i in (0, 2, 4))


def board_node(mid, mk, pole_height=0.2):
    return f'''DEF marker_{mid} AdvertisingBoard {{
  translation {mk['x']:.4f} {mk['y']:.4f} 0
  rotation 0 0 1 {mk['normal_yaw']:.5f}
  name "advertising board({mid})"
  frontTexture [
    "../aprilTags/marker {mid}.png"
  ]
  displayWidth {mk.get('size_m', 0.4)}
  displayHeight {mk.get('size_m', 0.4)}
  frameThickness 0.05
  poleType "box"
  poleHeight {pole_height}
}}
'''


def flat_node(mid, mk, quiet=1.25):
    """A printed tag: textured plane (the 8x8-cell tag, black square = size_m) 1 mm in front of a white plate `quiet` x larger (one
    white cell around it), centre at center_z, on a thin post behind it. Local +x = the tag's facing (normal_yaw), like the board."""
    s = float(mk.get("size_m", 0.4))
    zc = float(mk.get("center_z", 0.45))
    q = s * quiet
    post_h = max(zc - q / 2.0, 0.01)
    return f'''DEF marker_{mid} Solid {{
  translation {mk['x']:.4f} {mk['y']:.4f} 0
  rotation 0 0 1 {mk['normal_yaw']:.5f}
  children [
    Pose {{
      translation 0.001 0 {zc:.4f}
      rotation 0.577351 0.577351 0.577349 2.0944
      children [ Shape {{ appearance PBRAppearance {{ baseColor 1 1 1 roughness 0.6 metalness 0 baseColorMap ImageTexture {{ url [ "../aprilTags/marker {mid}.png" ] }} }} geometry Plane {{ size {s:.4f} {s:.4f} }} }} ]
    }}
    Pose {{
      translation -0.006 0 {zc:.4f}
      children [ Shape {{ appearance PBRAppearance {{ baseColor 1 1 1 roughness 0.8 metalness 0 }} geometry Box {{ size 0.012 {q:.4f} {q:.4f} }} }} ]
    }}
    Pose {{
      translation -0.03 0 {post_h / 2:.4f}
      children [ Shape {{ appearance PBRAppearance {{ baseColor 0.6 0.6 0.6 roughness 1 metalness 0 }} geometry Box {{ size 0.04 0.04 {post_h:.4f} }} }} ]
    }}
  ]
  name "tag({mid})"
  boundingObject Pose {{ translation -0.006 0 {zc:.4f} children [ Box {{ size 0.012 {q:.4f} {q:.4f} }} ] }}
}}
'''


def replace_markers(text, cfg, style="flat", pole_height=0.2):
    """Remove every `DEF marker_N AdvertisingBoard / Solid` node and append one per layout marker in `style`. Used by build() and by the
    Webots test harnesses on their TEMP copies of the world (tools/webots_calib_check.Webots(flat_tags=True))."""
    for mid in list(re.finditer(r"DEF marker_(\d+) (AdvertisingBoard|Solid) \{", text))[::-1]:
        end = match_brace(text, mid.start())
        text = text[:mid.start()] + text[end:].lstrip("\n")
    nodes = [(flat_node(mid, mk) if style == "flat" else board_node(mid, mk, pole_height)) for mid, mk in sorted(cfg["markers"].items())]
    return text.rstrip() + "\n" + "".join(nodes)


def rock_node(o, h=0.18):
    """A rock: a cylinder with a bounding object, so the LiDAR and the depth camera see it and the rover cannot drive through it.
    `o` = {x, y, r, uid} (tools/webots_selffix.py puts a blocker rock on a stand-off with it)."""
    return (f'Solid {{\n  translation {o["x"]:.3f} {o["y"]:.3f} {h / 2}\n  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.45 0.43 0.40 roughness 1 metalness 0 }} '
            f'geometry Cylinder {{ height {h} radius {o["r"]} }} }} ]\n  name "rock_{o["uid"]}"\n  boundingObject Cylinder {{ height {h} radius {o["r"]} }}\n}}')


def build(src, cfg, pole_height=0.2, markers="flat"):
    w = cfg["_world"]
    W, H = w.W, w.H
    out = re.sub(r"RectangleArena \{\s*translation [^\n]*\n\s*floorSize [^\n]*\n", f"RectangleArena {{\n  translation {W / 2} {H / 2} 0\n  floorSize {W} {H}\n", src, count=1)
    sp = cfg["start_pose"]
    m = re.search(r"Robot \{\s*\n\s*translation ([-\d.eE+]+) ([-\d.eE+]+) ([-\d.eE+]+)\s*\n\s*rotation [^\n]*\n", out)
    z = m.group(3) if m else "0"
    out = re.sub(r"(Robot \{\s*\n)\s*translation [^\n]*\n\s*rotation [^\n]*\n",
                 lambda mm: f"{mm.group(1)}  translation {sp['x']:.4f} {sp['y']:.4f} {z}\n  rotation 0 0 1 {sp['yaw']:.5f}\n", out, count=1)
    if "supervisor TRUE" not in out:
        out = out.replace('controller "caterpillar_controller"', 'controller "caterpillar_controller"\n  supervisor TRUE', 1)
    out = replace_markers(out, cfg, markers, pole_height)
    extra = []
    for name, z_ in w.L["zones"].items():
        if name == "obstacle":
            continue
        x0, y0 = w.l2i(z_["x"], z_["y"])
        x1, y1 = w.l2i(z_["x"] + z_["w"], z_["y"] + z_["h"])
        cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, abs(x1 - x0), abs(y1 - y0)
        r, g, b = hex_to_rgb(z_.get("color", "#777777"))
        extra.append(f'Solid {{\n  translation {cx:.3f} {cy:.3f} 0.001\n  children [ Shape {{ appearance PBRAppearance {{ baseColor {r} {g} {b} roughness 1 metalness 0 transparency 0.55 }} '
                     f'geometry Box {{ size {sx:.3f} {sy:.3f} 0.002 }} }} ]\n  name "zone_{name}"\n}}')
    for o in w.obstacles_internal():
        if o["kind"] == "rock":
            extra.append(rock_node(o))
        else:
            extra.append(f'Solid {{\n  translation {o["x"]:.3f} {o["y"]:.3f} 0.0025\n  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.22 0.13 0.07 roughness 1 metalness 0 }} '
                         f'geometry Cylinder {{ height 0.003 radius {o["r"]} }} }} ]\n  name "crater_{o["uid"]}"\n}}')
    return out.rstrip() + "\n" + "\n".join(extra) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", default=os.path.join(ROOT, "worlds", "catterpillar-rover.wbt"))
    ap.add_argument("--out", default=os.path.join(ROOT, "worlds", "lunar_arena.wbt"))
    ap.add_argument("--profile", default="webots")
    ap.add_argument("--pole-height", type=float, default=0.2, help="AdvertisingBoard poleHeight (m), --markers board only")
    ap.add_argument("--markers", choices=("flat", "board"), default="flat", help="flat printed tags (default) or the old AdvertisingBoard")
    a = ap.parse_args()
    cfg = load_config(profile=a.profile)
    text = build(open(a.src, encoding="utf-8").read(), cfg, a.pole_height, a.markers)
    if text.count("{") != text.count("}"):
        raise SystemExit("generated world has unbalanced braces - not written")
    open(a.out, "w", encoding="utf-8").write(text)
    print(f"wrote {a.out}: arena {cfg['_world'].W} x {cfg['_world'].H} m, {len(cfg['markers'])} tags, {len(cfg['sim']['obstacles'])} rocks, "
          f"{len(cfg['sim']['craters'])} craters, start ({cfg['start_pose']['x']:.2f}, {cfg['start_pose']['y']:.2f})")


if __name__ == "__main__":
    main()
