#!/usr/bin/env python3
"""Generate the CAC 2027 arena for Gazebo (Harmonic, ROS 2 Jazzy) from gazebo/arena_2027.yaml.

    python tools/make_gazebo_world.py                      # the layout read off the drawing  -> gazebo/worlds/cac2027_arena.sdf
    python tools/make_gazebo_world.py --seed 7             # a random valid layout (same seed = same layout)
    python tools/make_gazebo_world.py --check-only         # validate the layout and the tags against the rules, write nothing
    python tools/make_gazebo_world.py --no-textures        # skip PNGs (tags and the painted zones); needs no OpenCV

Writes (default --out-dir gazebo):
    worlds/cac2027_arena.sdf          the world (SDF 1.10): sand terrain, base slab, frame, rocks, tag boards, light, physics
    worlds/cac2027_arena.layout.json  the obstacle layout used (layout frame) and the seed, so a run can be reproduced
    media/terrain.dae                 sand surface mesh with the craters as real depressions (Collada, Z_UP), UV-painted with
    media/terrain_zones.png           the zone markings, berm target and labels (so a crater inside a zone is not covered by a panel)
    media/tag36h11_<id>.png           the AprilTag textures

Frames: the YAML is in the LAYOUT frame (origin top-left, y down, like config/arena.yaml); the output is the Gazebo / stack INTERNAL
frame (x right, y UP, origin = bottom-left corner of the arena: y_gz = H - y_layout), so Gazebo coordinates equal core coordinates.
Nothing here needs Gazebo; the result is checked by tests/test_gazebo_world.py (XML, rules, frame, mesh). Written on Windows: the
Gazebo side (`gz sdf --check`, looking at it) is the owner's first-run checklist in gazebo/README.md.
"""
import argparse
import json
import math
import os
import random
import sys
from xml.sax.saxutils import escape

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_SPEC = os.path.join(ROOT, "gazebo", "arena_2027.yaml")
DEFAULT_OUT = os.path.join(ROOT, "gazebo")


# ---------------------------------------------------------------------- spec and frames
def load_spec(path=None):
    import yaml
    with open(path or DEFAULT_SPEC, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def arena_size(spec):
    return float(spec["arena"]["width"]), float(spec["arena"]["height"])


def yaw_from_layout_heading(heading_deg):
    """Layout heading (0 = east, 90 = south/down on the drawing) -> internal yaw in radians (CCW from +x, y up)."""
    h = math.radians(heading_deg)
    return math.atan2(-math.sin(h), math.cos(h))


def rect_of(zone):
    return float(zone["x"]), float(zone["y"]), float(zone["w"]), float(zone["h"])


def circle_rect_distance(cx, cy, rect):
    """Distance from a circle CENTRE to a rectangle (0 when inside)."""
    rx, ry, rw, rh = rect
    dx = max(rx - cx, 0.0, cx - (rx + rw))
    dy = max(ry - cy, 0.0, cy - (ry + rh))
    return math.hypot(dx, dy)


def edge_gap(a, b):
    """Free space between two circular obstacles (negative = overlap). Items are dicts with x, y, d."""
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"]) - (a["d"] + b["d"]) / 2.0


# ---------------------------------------------------------------------- layout: validation and random generation
def validate(spec, obstacles, check_gap=False):
    """(errors, warnings). Errors break a rule of the document (the generator stops); warnings are advice (spacing, zones)."""
    W, H = arena_size(spec)
    rules, errors, warnings = spec["rules"], [], []
    start = rect_of(spec["zones"]["start"])
    rocks = [o for o in obstacles if o.get("kind") == "rock"]
    craters = [o for o in obstacles if o.get("kind") == "crater"]
    for i, o in enumerate(obstacles):
        tag = f"obstacle {i} ({o.get('kind')} at {o.get('x')}, {o.get('y')})"
        if o.get("kind") not in ("rock", "crater"):
            errors.append(f"{tag}: kind must be rock or crater")
            continue
        r = o["d"] / 2.0
        if o["x"] - r < 0 or o["y"] - r < 0 or o["x"] + r > W or o["y"] + r > H:
            errors.append(f"{tag}: outside the arena")
        lo, hi = rules["rock_diameter_m"] if o["kind"] == "rock" else rules["crater_diameter_m"]
        if not lo - 1e-9 <= o["d"] <= hi + 1e-9:
            errors.append(f"{tag}: diameter {o['d']} m outside the allowed {lo}-{hi} m")
        if rules.get("start_zone_clear") and circle_rect_distance(o["x"], o["y"], start) < r:
            errors.append(f"{tag}: inside the start zone (must be free of rocks and craters)")
        for name in ("construction",):
            if circle_rect_distance(o["x"], o["y"], rect_of(spec["zones"][name])) < r:
                warnings.append(f"{tag}: inside the {name} zone")
    if len(rocks) < rules["min_rocks"]:
        errors.append(f"{len(rocks)} rocks, the rules need at least {rules['min_rocks']}")
    if len(craters) < rules["min_craters"]:
        errors.append(f"{len(craters)} craters, the rules need at least {rules['min_craters']}")
    if check_gap:
        gap = float(spec["random"]["min_gap_m"])
        for i, a in enumerate(obstacles):
            for b in obstacles[i + 1:]:
                if "d" in a and "d" in b and edge_gap(a, b) < gap:
                    warnings.append(f"obstacles at ({a['x']}, {a['y']}) and ({b['x']}, {b['y']}) are {edge_gap(a, b):.2f} m apart (< {gap} m)")
    errors += validate_tags(spec)
    return errors, warnings


def validate_tags(spec):
    t, rules, errors = spec["tags"], spec["rules"], []
    start = rect_of(spec["zones"]["start"])
    if t["size_m"] > rules["tag_max_size_m"] + 1e-9:
        errors.append(f"tag size {t['size_m']} m is over the {rules['tag_max_size_m']} m limit")
    plate = t["size_m"] + 2 * t["plate_margin_m"]
    if t["center_z"] + plate / 2.0 > rules["tag_max_height_m"] + 1e-9:
        errors.append(f"tag plate top {t['center_z'] + plate / 2.0:.3f} m is over the {rules['tag_max_height_m']} m limit")
    ids = [i["id"] for i in t["items"]]
    if len(set(ids)) != len(ids):
        errors.append("duplicate tag ids")
    if rules.get("tags_in_start_zone_only"):
        for i in t["items"]:
            if circle_rect_distance(i["x"], i["y"], start) > 0:
                errors.append(f"tag {i['id']} at ({i['x']}, {i['y']}) is outside the start zone")
    return errors


def random_layout(spec, seed):
    """A random layout inside the rules and the `random:` limits. Same seed, same layout. Raises ValueError when it cannot fit."""
    W, H = arena_size(spec)
    cfg, rules = spec["random"], spec["rules"]
    rng = random.Random(seed)
    keep_out = [rect_of(spec["zones"][z]) for z in cfg["clear_zones"]]
    margin, gap = float(cfg["wall_margin_m"]), float(cfg["min_gap_m"])
    placed, tries = [], 0
    for kind, n, (lo, hi) in (("crater", cfg["n_craters"], rules["crater_diameter_m"]), ("rock", cfg["n_rocks"], rules["rock_diameter_m"])):
        for _ in range(int(n)):
            while True:
                tries += 1
                if tries > int(cfg["max_tries"]):
                    raise ValueError(f"cannot place the obstacles with seed {seed}: relax random.min_gap_m / counts")
                d = round(rng.uniform(lo, hi), 2)
                r = d / 2.0
                x = round(rng.uniform(margin + r, W - margin - r), 2)
                y = round(rng.uniform(margin + r, H - margin - r), 2)
                cand = dict(kind=kind, x=x, y=y, d=d)
                if any(circle_rect_distance(x, y, z) < r + 0.1 for z in keep_out):
                    continue
                if any(edge_gap(cand, p) < gap for p in placed):
                    continue
                placed.append(cand)
                break
    return placed


# ---------------------------------------------------------------------- terrain mesh
def crater_depth_at(r, radius, depth):
    """Smooth bowl: 0 at the rim (zero slope), -depth at the centre, cosine profile."""
    if r >= radius:
        return 0.0
    return -depth * 0.5 * (1.0 + math.cos(math.pi * r / radius))


def build_heightfield(spec, craters):
    """(xs, ys, Z) on a regular grid over the arena in the INTERNAL frame; Z is 0 on the sand surface and negative in craters."""
    import numpy as np
    W, H = arena_size(spec)
    res = float(spec["terrain"]["resolution_m"])
    nx, ny = int(round(W / res)) + 1, int(round(H / res)) + 1
    xs, ys = np.linspace(0.0, W, nx), np.linspace(0.0, H, ny)
    X, Y = np.meshgrid(xs, ys)
    Z = np.zeros_like(X)
    depth = float(spec["terrain"]["crater_depth_m"])
    for c in craters:
        cx, cy, R = c["x"], H - c["y"], c["d"] / 2.0
        r = np.hypot(X - cx, Y - cy)
        bowl = np.where(r < R, -depth * 0.5 * (1.0 + np.cos(np.pi * np.minimum(r, R) / R)), 0.0)
        Z = np.minimum(Z, bowl)
    return xs, ys, Z


def write_dae(path, spec, xs, ys, Z, paint=True):
    """Collada (up_axis Z_UP, metres): the sand surface, smooth normals, UVs over the whole arena (u = x / W, v = y_gz / H)."""
    import numpy as np
    W, H = arena_size(spec)
    nx, ny = len(xs), len(ys)
    X, Y = np.meshgrid(xs, ys)
    P = np.stack([X, Y, Z], axis=-1).reshape(-1, 3)
    dzdy, dzdx = np.gradient(Z, ys, xs)
    N = np.stack([-dzdx, -dzdy, np.ones_like(Z)], axis=-1)
    N = (N / np.linalg.norm(N, axis=-1, keepdims=True)).reshape(-1, 3)
    UV = np.stack([X / W, Y / H], axis=-1).reshape(-1, 2)
    i, j = np.meshgrid(np.arange(nx - 1), np.arange(ny - 1))
    v00 = (j * nx + i).ravel()
    v10, v01, v11 = v00 + 1, v00 + nx, v00 + nx + 1
    tris = np.stack([np.stack([v00, v10, v11], axis=1), np.stack([v00, v11, v01], axis=1)], axis=1).reshape(-1, 3)   # CCW seen from +z

    def floats(a):
        return " ".join(f"{v:.5f}" for v in a.ravel())
    sand = spec["terrain"]["sand_color"]
    if paint:
        image = '<library_images><image id="zones-img"><init_from>terrain_zones.png</init_from></image></library_images>'
        diffuse = '<texture texture="samp" texcoord="UVMAP"/>'
        newparams = ('<newparam sid="surf"><surface type="2D"><init_from>zones-img</init_from></surface></newparam>'
                     '<newparam sid="samp"><sampler2D><source>surf</source></sampler2D></newparam>')
    else:
        image, newparams = "", ""
        diffuse = f"<color>{sand[0]} {sand[1]} {sand[2]} 1</color>"
    uv_source = (f'<source id="uv"><float_array id="uv-array" count="{UV.size}">{floats(UV)}</float_array><technique_common>'
                 f'<accessor source="#uv-array" count="{len(UV)}" stride="2"><param name="S" type="float"/><param name="T" type="float"/>'
                 f'</accessor></technique_common></source>')
    uv_input = '<input semantic="TEXCOORD" source="#uv" offset="0" set="0"/>'

    def src(name, arr):
        return (f'<source id="{name}"><float_array id="{name}-array" count="{arr.size}">{floats(arr)}</float_array><technique_common>'
                f'<accessor source="#{name}-array" count="{len(arr)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/>'
                f'<param name="Z" type="float"/></accessor></technique_common></source>')
    text = (
        '<?xml version="1.0" encoding="utf-8"?>\n'
        '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">'
        '<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>'
        f'{image}'
        f'<library_effects><effect id="sand-fx"><profile_COMMON>{newparams}<technique sid="common"><phong>'
        f'<ambient><color>0.6 0.6 0.6 1</color></ambient><diffuse>{diffuse}</diffuse><specular><color>0 0 0 1</color></specular>'
        '</phong></technique></profile_COMMON></effect></library_effects>'
        '<library_materials><material id="sand-mat" name="sand"><instance_effect url="#sand-fx"/></material></library_materials>'
        '<library_geometries><geometry id="terrain-mesh" name="terrain"><mesh>'
        f'{src("pos", P)}{src("nrm", N)}{uv_source}'
        '<vertices id="verts"><input semantic="POSITION" source="#pos"/></vertices>'
        f'<triangles material="sand" count="{len(tris)}"><input semantic="VERTEX" source="#verts" offset="0"/>'
        f'<input semantic="NORMAL" source="#nrm" offset="0"/>{uv_input}<p>{" ".join(str(v) for v in tris.ravel())}</p></triangles>'
        '</mesh></geometry></library_geometries>'
        '<library_visual_scenes><visual_scene id="Scene"><node id="terrain" name="terrain"><instance_geometry url="#terrain-mesh">'
        '<bind_material><technique_common><instance_material symbol="sand" target="#sand-mat">'
        '<bind_vertex_input semantic="UVMAP" input_semantic="TEXCOORD" input_set="0"/></instance_material></technique_common></bind_material>'
        '</instance_geometry></node></visual_scene></library_visual_scenes>'
        '<scene><instance_visual_scene url="#Scene"/></scene></COLLADA>\n')
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    return dict(vertices=len(P), triangles=len(tris))


# ---------------------------------------------------------------------- textures
def zone_image(spec, ppm=100):
    """The painted arena map, in the LAYOUT orientation (row 0 = north): zones, borders, labels, berm rectangle and berm outline."""
    import cv2
    import numpy as np
    W, H = arena_size(spec)
    sand = spec["terrain"]["sand_color"]
    img = np.zeros((int(round(H * ppm)), int(round(W * ppm)), 3), np.float32)
    img[:] = [sand[2], sand[1], sand[0]]                                   # BGR
    alpha = float(spec["zone_paint_alpha"])
    for z in spec["zones"].values():
        x, y, w, h = (int(round(v * ppm)) for v in rect_of(z))
        c = np.array([z["color"][2], z["color"][1], z["color"][0]], np.float32)
        img[y:y + h, x:x + w] = (1 - alpha) * img[y:y + h, x:x + w] + alpha * c
    img = (img * 255).clip(0, 255).astype(np.uint8)
    for z in spec["zones"].values():
        x, y, w, h = (int(round(v * ppm)) for v in rect_of(z))
        cv2.rectangle(img, (x, y), (x + w - 1, y + h - 1), (40, 40, 40), 2)
        scale = 0.55
        while scale > 0.25 and cv2.getTextSize(z["label"], cv2.FONT_HERSHEY_SIMPLEX, scale, 1)[0][0] > w - 14:
            scale -= 0.05                                                    # a narrow zone must not clip its label
        cv2.putText(img, z["label"], (x + 8, y + 22), cv2.FONT_HERSHEY_SIMPLEX, scale, (30, 30, 30), 1, cv2.LINE_AA)
    b = spec["berm"]
    bx, by, bw, bh = int(round((b["x"] - b["w"] / 2) * ppm)), int(round((b["y"] - b["h"] / 2) * ppm)), int(round(b["w"] * ppm)), int(round(b["h"] * ppm))
    cv2.rectangle(img, (bx, by), (bx + bw, by + bh), (40, 40, 220), 3)                                    # target rectangle (red)
    cx, cy = bx + bw // 2, by + bh // 2
    ax, ay = int(bw * 0.40), int(bh * 0.36)
    cv2.ellipse(img, (cx, cy), (ax, ay), 0, 0, 360, (60, 150, 60), 3)                                     # berm outline (green)
    cv2.putText(img, "Berm", (cx - 22, cy + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (30, 30, 30), 1, cv2.LINE_AA)
    return img


def write_textures(spec, media_dir):
    import cv2
    tags = spec["tags"]
    px = int(tags["texture_px"])
    if px % 8:
        raise ValueError("tags.texture_px must be a multiple of 8 (a tag36h11 is 8 x 8 modules including its border)")
    cv2.imwrite(os.path.join(media_dir, "terrain_zones.png"), zone_image(spec))
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    out = []
    for it in tags["items"]:
        img = cv2.aruco.generateImageMarker(dic, int(it["id"]), px)
        if tags.get("flip_texture"):
            img = cv2.flip(img, 1)
        path = os.path.join(media_dir, f"tag36h11_{it['id']}.png")
        cv2.imwrite(path, cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
        out.append(path)
    return out


# ---------------------------------------------------------------------- SDF
def n(v):
    """A short, stable number for the SDF."""
    return f"{round(float(v), 5):g}"


def ang(v):
    """An angle in radians with 9 significant digits (the :g default of 6 puts a pi/2 turn 4e-6 rad off)."""
    return format(round(float(v), 8), ".9g")


def pose(x=0, y=0, z=0, roll=0, pitch=0, yaw=0):
    return f"<pose>{n(x)} {n(y)} {n(z)} {ang(roll)} {ang(pitch)} {ang(yaw)}</pose>"


def rgba(c, a=1.0):
    return f"{n(c[0])} {n(c[1])} {n(c[2])} {n(a)}"


def box(name, size, pos, color, collision=True, friction=None, rpy=(0, 0, 0)):
    """A visual (and by default a collision) box; pos = (x, y, z) centre in the model frame."""
    sx, sy, sz = size
    p = pose(*pos, *rpy)
    geo = f"<geometry><box><size>{n(sx)} {n(sy)} {n(sz)}</size></box></geometry>"
    mat = f"<material><ambient>{rgba(color)}</ambient><diffuse>{rgba(color)}</diffuse><specular>0.05 0.05 0.05 1</specular></material>"
    vis = f'<visual name="{name}_vis">{p}{geo}{mat}</visual>'
    if not collision:
        return vis
    fr = f"<surface><friction><ode><mu>{n(friction)}</mu><mu2>{n(friction)}</mu2></ode></friction></surface>" if friction else ""
    return vis + f'<collision name="{name}_col">{p}{geo}{fr}</collision>'


def static_model(name, body, model_pose=""):
    return f'<model name="{name}"><static>true</static>{model_pose}<link name="link">{body}</link></model>'


def tag_model(spec, item):
    """Plate on a post. The model frame is rotated so its +z is the direction the tag faces and its +y is up: texture up = world up."""
    H = arena_size(spec)[1]
    t = spec["tags"]
    plate = t["size_m"] + 2 * t["plate_margin_m"]
    thick = t["plate_thickness_m"]
    yaw = yaw_from_layout_heading(item["facing_deg"])
    x, y = item["x"], H - item["y"]
    posture = pose(x, y, t["center_z"], math.pi / 2, 0, yaw + math.pi / 2)
    post_h = t["center_z"]
    geo_plate = f"<geometry><box><size>{n(plate)} {n(plate)} {n(thick)}</size></box></geometry>"
    geo_face = f"<geometry><box><size>{n(t['size_m'])} {n(t['size_m'])} 0.002</size></box></geometry>"
    geo_post = f"<geometry><box><size>0.02 {n(post_h)} 0.02</size></box></geometry>"
    white = "<material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse><specular>0 0 0 1</specular></material>"
    face_mat = (f"<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><pbr><metal>"
                f"<albedo_map>../media/tag36h11_{item['id']}.png</albedo_map><roughness>1.0</roughness><metalness>0.0</metalness>"
                f"</metal></pbr></material>")
    grey = "<material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material>"
    body = (f'<visual name="plate_vis">{geo_plate}{white}</visual><collision name="plate_col">{geo_plate}</collision>'
            f'<visual name="tag_vis">{pose(0, 0, thick / 2 + 0.001)}{geo_face}{face_mat}</visual>'
            f'<visual name="post_vis">{pose(0, -post_h / 2, -thick / 2 - 0.012)}{geo_post}{grey}</visual>'
            f'<collision name="post_col">{pose(0, -post_h / 2, -thick / 2 - 0.012)}{geo_post}</collision>')
    return static_model(f"tag_{item['id']}", body, posture)


def build_sdf(spec, obstacles):
    """The world as SDF text. `obstacles` are in the LAYOUT frame; everything is converted to the internal frame here."""
    W, H = arena_size(spec)
    ter, wcfg, w = spec["terrain"], spec["walls"], spec["world"]
    parts = []
    # sand surface with craters (visual + collision mesh) and a flat slab below so nothing can fall through the mesh
    mesh = "<geometry><mesh><uri>../media/terrain.dae</uri></mesh></geometry>"
    friction = f"<surface><friction><ode><mu>{n(ter['sand_friction'])}</mu><mu2>{n(ter['sand_friction'])}</mu2></ode></friction></surface>"
    parts.append(static_model("sand_terrain", f'<visual name="surface_vis">{mesh}</visual><collision name="surface_col">{mesh}{friction}</collision>'))
    slab_top = -(float(ter["crater_depth_m"]) + 0.05)
    slab_h = float(spec["sand_depth_m"]) + slab_top
    slab_h = max(slab_h, 0.05)
    parts.append(static_model("sand_base", box("slab", (W, H, slab_h), (W / 2, H / 2, slab_top - slab_h / 2), ter["sand_color"], friction=ter["sand_friction"])))
    if wcfg["enabled"]:
        t, h = float(wcfg["thickness_m"]), float(wcfg["height_m"])
        grey = (0.35, 0.35, 0.38)
        body = (box("south", (W + 2 * t, t, h), (W / 2, -t / 2, h / 2), grey) + box("north", (W + 2 * t, t, h), (W / 2, H + t / 2, h / 2), grey)
                + box("west", (t, H, h), (-t / 2, H / 2, h / 2), grey) + box("east", (t, H, h), (W + t / 2, H / 2, h / 2), grey))
        parts.append(static_model("frame", body))
    rc = spec["rocks"]
    count = 0
    for o in obstacles:
        if o["kind"] != "rock":
            continue
        r = o["d"] / 2.0
        z = r * (1.0 - float(rc["embed_frac"]))
        geo = f"<geometry><sphere><radius>{n(r)}</radius></sphere></geometry>"
        mat = f"<material><ambient>{rgba(rc['color'])}</ambient><diffuse>{rgba(rc['color'])}</diffuse><specular>0.05 0.05 0.05 1</specular></material>"
        body = (f'<visual name="vis">{geo}{mat}</visual><collision name="col">{geo}'
                f"<surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface></collision>")
        parts.append(static_model(f"rock_{count}", body, pose(o["x"], H - o["y"], z)))
        count += 1
    for it in spec["tags"]["items"]:
        parts.append(tag_model(spec, it))
    sx, sy, sz = w["sun_direction"]
    head = (
        f'<?xml version="1.0" ?>\n<sdf version="1.10">\n<world name="{escape(w["name"])}">\n'
        f'<physics name="default_physics" type="dart"><max_step_size>{n(w["max_step_size_s"])}</max_step_size>'
        f'<real_time_factor>{n(w["real_time_factor"])}</real_time_factor></physics>\n'
        '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>\n'
        '<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>\n'
        '<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>\n'
        '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>\n'
        '<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>\n'
        '<gravity>0 0 -9.81</gravity>\n'
        '<scene><ambient>0.55 0.55 0.55 1</ambient><background>0.62 0.76 0.9 1</background><shadows>true</shadows></scene>\n'
        '<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>'
        f'<diffuse>0.9 0.9 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>{n(sx)} {n(sy)} {n(sz)}</direction></light>\n')
    return head + "\n".join(parts) + "\n</world>\n</sdf>\n"


# ---------------------------------------------------------------------- driver
def generate(spec, out_dir, seed=None, textures=True, resolution=None):
    """Write everything. Returns a dict(paths, obstacles, errors, warnings, mesh). Nothing is written when the rules are broken."""
    if resolution is not None:
        spec["terrain"]["resolution_m"] = float(resolution)
    obstacles = random_layout(spec, seed) if seed is not None else [dict(o) for o in spec["obstacles"]]
    errors, warnings = validate(spec, obstacles, check_gap=seed is not None)
    result = dict(obstacles=obstacles, errors=errors, warnings=warnings, paths=[], mesh=None, seed=seed)
    if errors:
        return result
    worlds, media = os.path.join(out_dir, "worlds"), os.path.join(out_dir, "media")
    os.makedirs(worlds, exist_ok=True)
    os.makedirs(media, exist_ok=True)
    craters = [o for o in obstacles if o["kind"] == "crater"]
    xs, ys, Z = build_heightfield(spec, craters)
    dae = os.path.join(media, "terrain.dae")
    result["mesh"] = write_dae(dae, spec, xs, ys, Z, paint=textures)
    result["paths"].append(dae)
    if textures:
        result["paths"] += [os.path.join(media, "terrain_zones.png")] + write_textures(spec, media)
    sdf = os.path.join(worlds, f"{spec['world']['name']}.sdf")
    with open(sdf, "w", encoding="utf-8", newline="\n") as f:
        f.write(build_sdf(spec, obstacles))
    layout = os.path.join(worlds, f"{spec['world']['name']}.layout.json")
    with open(layout, "w", encoding="utf-8", newline="\n") as f:
        json.dump(dict(frame="layout: origin top-left, x right, y down, metres", seed=seed, arena=spec["arena"], obstacles=obstacles), f, indent=1)
    result["paths"] += [sdf, layout]
    return result


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--spec", default=DEFAULT_SPEC)
    ap.add_argument("--out-dir", default=DEFAULT_OUT)
    ap.add_argument("--seed", type=int, default=None, help="random layout (default: the layout of the drawing)")
    ap.add_argument("--resolution", type=float, default=None, help="terrain grid step in metres (overrides terrain.resolution_m)")
    ap.add_argument("--no-textures", action="store_true")
    ap.add_argument("--check-only", action="store_true")
    a = ap.parse_args(argv)
    spec = load_spec(a.spec)
    if a.check_only:
        obstacles = random_layout(spec, a.seed) if a.seed is not None else spec["obstacles"]
        errors, warnings = validate(spec, obstacles, check_gap=a.seed is not None)
        res = dict(errors=errors, warnings=warnings, paths=[], obstacles=obstacles)
    else:
        res = generate(spec, a.out_dir, a.seed, textures=not a.no_textures, resolution=a.resolution)
    for w in res["warnings"]:
        print("[warn]", w)
    for e in res["errors"]:
        print("[ERROR]", e)
    if res["errors"]:
        return 1
    rocks = sum(1 for o in res["obstacles"] if o["kind"] == "rock")
    print(f"layout: {rocks} rocks, {len(res['obstacles']) - rocks} craters" + (f" (seed {a.seed})" if a.seed is not None else " (the drawing)"))
    for p in res["paths"]:
        print("wrote", os.path.relpath(p, ROOT))
    if res.get("mesh"):
        print(f"terrain mesh: {res['mesh']['vertices']} vertices, {res['mesh']['triangles']} triangles")
    return 0


if __name__ == "__main__":
    sys.exit(main())
