"""The owner's rover (CAD export BOT_URDF of 2026-12-19) as a Webots robot, in place of the small stock ROSbot the worlds started with.

    python tools/cad_rover.py                 # replaces the robot in every world of worlds/ that has our controller (not catterpillar-rover.wbt)
    python tools/cad_rover.py --check         # only says which worlds still have the old one

From the CAD: body, wheel, gate and arm shapes, wheel positions, radius and width, outline 0.47 x 0.51 m, the camera post (front left, 0.59 m high).
NOT from the CAD (it gives every part the density of steel, 257 kg in all): body 12 kg, each wheel 0.8 kg. GUESSED, weigh the rover.
The arm stands upright, folded away, and is only drawn (no collision): the excavation arm is off in every test.
Camera positions: profiles.webots of config/robot.yaml (camera, camera_rear), so the software is told exactly where they are."""
import argparse
import glob
import math
import os
import re
import struct
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
MESHES = os.path.join(ROOT, "ros2_ws", "src", "caterpillar_description", "meshes", "cac_bot")
R_WHEEL, W_WHEEL, X_WHEEL, Y_WHEEL = 0.0845, 0.080, 0.150, 0.2135        # wheel centres +-X, +-Y in base_link (ground, centre of the four contacts)
MASS_BODY, MASS_WHEEL = 12.0, 0.8
SHOULDER = np.array([0.231632, 0.145637, 0.102988])                     # CAD frame: joint "Revolute 16"


def match_brace(s, i):
    d = 0
    for k in range(s.index("{", i), len(s)):
        d += (s[k] == "{") - (s[k] == "}")
        if d == 0:
            return k + 1
    raise ValueError("unbalanced braces")


def stl(name):
    """(N, 3, 3) triangles in metres, CAD frame."""
    b = open(os.path.join(MESHES, name + ".stl"), "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    return np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))["v"].reshape(-1, 3, 3).astype(float) * 0.001


def to_base(v):
    """CAD frame -> base_link (x forward, y left, z up from the ground): the same numbers as rover.urdf.xacro."""
    return np.stack([v[..., 1] + 0.004311, -v[..., 0] + 0.0045, v[..., 2] + 0.15], -1)


def shape(tri, color, name=""):
    p, k = np.unique(np.round(tri.reshape(-1, 3), 4), axis=0, return_inverse=True)
    f = k.reshape(-1, 3)
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    pts = ", ".join("%g %g %g" % tuple(q) for q in p)
    idx = " ".join("%d %d %d -1" % tuple(q) for q in f)
    return (f"{name}Shape {{\n  appearance PBRAppearance {{ baseColor {color} roughness 0.6 metalness 0 }}\n"
            f"  geometry IndexedFaceSet {{\n    coord Coordinate {{ point [ {pts} ] }}\n    coordIndex [ {idx} ]\n  }}\n}}")


def wheel(prefix, long_name, x, y, first):
    s = "DEF CAD_WHEEL " if first else ""
    vis = shape(to_base(stl("Wheels_1")) - np.array([X_WHEEL, -Y_WHEEL, R_WHEEL]), "0.06 0.06 0.06", s) if first else "USE CAD_WHEEL"
    return f'''HingeJoint {{
  jointParameters HingeJointParameters {{ axis 0 1 0 anchor {x} {y} {R_WHEEL} dampingConstant 5 staticFriction 1 }}
  device [
    RotationalMotor {{ name "{prefix}_wheel_joint" maxVelocity 13 maxTorque 100 }}
    PositionSensor {{ name "{long_name} wheel motor sensor" }}
  ]
  endPoint Solid {{
    translation {x} {y} {R_WHEEL}
    children [ {vis} ]
    name "{long_name} wheel"
    boundingObject Pose {{ rotation 1 0 0 -1.5708 children [ Cylinder {{ height {W_WHEEL} radius {R_WHEEL} }} ] }}
    physics Physics {{ density -1 mass {MASS_WHEEL} }}
  }}
}}'''


def robot_node(x=0.8, y=4.2, yaw=-math.pi / 4, cfg=None):
    if cfg is None:
        from autonomy.config import load_config
        cfg = load_config(profile="webots")
    c, r, lid = cfg["camera"], cfg["camera_rear"], cfg["lidar"]
    arm = np.concatenate([stl(n) for n in ("arm_2_1", "arm_3_1", "arm_4_1", "collector_1")]) - SHOULDER
    arm = np.stack([-arm[..., 2], arm[..., 1], arm[..., 0]], -1) + SHOULDER                 # stretched out to the right -> straight up
    body = [shape(to_base(stl("base_link")), "0.62 0.64 0.68"), shape(to_base(stl("Gate_1")), "0.55 0.57 0.6"),
            shape(to_base(np.concatenate([stl("arm_1_1"), arm])), "0.95 0.75 0.1")]
    wheels = [wheel(p, n, sx * X_WHEEL, sy * Y_WHEEL, k == 0) for k, (p, n, sx, sy) in enumerate(
        (("fl", "front left", 1, 1), ("fr", "front right", 1, -1), ("rl", "rear left", -1, 1), ("rr", "rear right", -1, -1)))]
    pr, yr = math.radians(r["pitch_deg"]), math.radians(r["yaw_deg"])
    nl = "\n"
    return f'''Robot {{
  translation {x:.4f} {y:.4f} 0
  rotation 0 0 1 {yaw:.5f}
  children [
{nl.join(body)}
{nl.join(wheels)}
Solid {{
  translation 0 0 0.12
  children [
    Accelerometer {{ name "imu accelerometer" lookupTable [ -200 -200 0.004, 200 200 0.004 ] }}
    Gyro {{ name "imu gyro" lookupTable [ -20 -20 0.0001, 20 20 0.0001 ] }}
    Compass {{ name "imu compass" }}
    InertialUnit {{ name "imu inertial_unit" }}
  ]
  name "imu"
}}
DEF CAMERA_SLOT Pose {{
  translation {c["x_m"]} {c["y_m"]} {c["z_m"]}
  rotation 0 1 0 {math.radians(c["pitch_deg"]):.6f}
  children [
    Solid {{
      children [
        Camera {{
          translation 0 0 0
          name "camera rgb"
          fieldOfView {c["hfov_rad"]}
          width {c["width"]}
          height {c["height"]}
        }}
        RangeFinder {{
          translation 0 0 0
          name "camera depth"
          fieldOfView {c["hfov_rad"]}
          width {c["width"]}
          height {c["height"]}
          minRange 0.3
          maxRange 8
        }}
      ]
      name "camera"
    }}
  ]
}}
DEF REAR_CAMERA_SLOT Pose {{
  translation {r["x_m"]} {r["y_m"]} {r["z_m"]}
  rotation 0 0 1 {yr:.6f}
  children [
    Pose {{
      rotation 0 1 0 {pr:.6f}
      children [
        Camera {{
          name "camera rear"
          fieldOfView {r["hfov_rad"]}
          width {r["width"]}
          height {r["height"]}
        }}
      ]
    }}
  ]
}}
DEF LIDAR_SLOT Pose {{
  translation {lid["x_m"]} {lid["y_m"]} {cfg["ros_bridge"]["lidar_z_m"]}
  children [
    Lidar {{
      name "laser"
      horizontalResolution 400
      fieldOfView 6.283184
      numberOfLayers 1
      near 0.37
      minRange 0.37
      maxRange 12
      type "fixed"
      noise 0.000833
      resolution 0.01
      defaultFrequency 12
    }}
  ]
}}
  ]
  name "caterpillar rover"
  boundingObject Group {{
    children [
      Pose {{ translation 0.0025 0 0.24 children [ Box {{ size 0.405 0.346 0.35 }} ] }}
      Pose {{ translation 0.19 0.1615 0.505 children [ Box {{ size 0.02 0.023 0.18 }} ] }}
    ]
  }}
  physics Physics {{ density -1 mass {MASS_BODY} centerOfMass [ 0 0 0.17 ] }}
  controller "caterpillar_controller"
  supervisor TRUE
}}'''


def is_ours(text):
    return 'controller "caterpillar_controller"' in text


def replace_robot(text, cfg=None, keep_d435=True):
    """The world text with its rover replaced; the place, heading and controllerArgs of the old one are kept."""
    k = text.index('controller "caterpillar_controller"')
    i = [m.start() + 1 for m in re.finditer(r"\nRobot \{", text) if m.start() < k][-1]
    j = match_brace(text, i)
    old = text[i:j]
    x, y, z = map(float, re.search(r"translation ([-\d.e]+) ([-\d.e]+) ([-\d.e]+)", old).groups())
    m = re.search(r"\n\s*rotation ([-\d.e]+) ([-\d.e]+) ([-\d.e]+) ([-\d.e]+)", old)
    yaw = float(m.group(4)) * (1 if float(m.group(3)) > 0 else -1)
    new = robot_node(x, y, yaw, cfg).replace(f"translation {x:.4f} {y:.4f} 0", f"translation {x:.4f} {y:.4f} {max(z, 0.0):.4f}", 1)
    args = re.search(r"\n\s*controllerArgs \[.*?\]", old, re.S)
    if args:
        new = new.replace('controller "caterpillar_controller"', 'controller "caterpillar_controller"' + args.group(0), 1)
    if keep_d435 and 'name "camera ir"' in old:
        from make_terrain_world import d435_robot
        new = d435_robot(new)
    return text[:i] + new + text[j:]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    for p in sorted(glob.glob(os.path.join(ROOT, "worlds", "*.wbt"))):
        text = open(p, encoding="utf-8").read()
        if os.path.basename(p) == "catterpillar-rover.wbt" or not is_ours(text):
            continue
        old = 'name "rosbot"' in text
        print(os.path.basename(p), "old robot" if old else "CAD rover")
        if not a.check:
            open(p, "w", encoding="utf-8").write(replace_robot(text))


if __name__ == "__main__":
    main()
