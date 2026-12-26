"""Fills the Nav2 / collision monitor / costmap templates (config/*.yaml) from the stack config at launch time.

A template is plain YAML with tokens such as __FOOTPRINT__ inside quotes. Every token must be filled: a token left over is an error,
so a template can never reach Nav2 half-written. A template may also hold blocks ("#@if NAME" ... "#@endif" on lines of their own, see
select_blocks): config/nav2_explorer.yaml has one copy of everything common and one block per controller / costmap variant. The values come from robot.yaml (robot.length_m / width_m / v_max_mps / w_max_rad_s)
and the arena size (cfg["_world"].W / .H). No numbers are typed here.
"""
import json
import math
import os
import re
import tempfile

TOKEN = re.compile(r"__[A-Z][A-Z0-9_]*__")
STOP_REACH_M = 0.08          # stop box: from just outside the front edge to this far beyond it
STOP_MARGIN_M = 0.02         # gap between the body and the boxes (metres)
SLOW_REACH_M = 0.50          # slowdown box: beyond the stop box, out to this distance
SIDE_EXTRA_M = 0.05          # stop box is this much wider than the body on each side
SLOW_SIDE_EXTRA_M = 0.10     # slowdown box is this much wider than the body on each side


def half_sizes(cfg):
    """(half length, half width) of the footprint in metres, from robot.yaml."""
    rb = cfg["robot"]
    return float(rb["length_m"]) / 2.0, float(rb["width_m"]) / 2.0


def footprint_points(cfg):
    hl, hw = half_sizes(cfg)
    return [[hl, hw], [hl, -hw], [-hl, -hw], [-hl, hw]]


def padded_footprint_points(cfg):
    """The explorer's Nav2 footprint: the robot box grown by explorer.footprint_padding_m on EVERY side (0 = footprint_points exactly).
    Nav2's costmap lets the rover CENTRE come as close as the inscribed radius (half width) to a rock cell, which is less than the
    corner radius, so a plain box overlapped rocks by 1-6 cm (easy3, docs/EASY3_REAL_FOOTPRINT_ANALYSIS.md). A polygon (not Nav2's
    footprint_padding parameter) so the same numbers reach the local and the global costmap and show in published_footprint."""
    pad = float((cfg.get("explorer") or {})["footprint_padding_m"])
    if pad < 0.0:
        raise ValueError(f"explorer.footprint_padding_m must be >= 0, got {pad}")
    hl, hw = half_sizes(cfg)
    hl, hw = hl + pad, hw + pad
    return [[hl, hw], [hl, -hw], [-hl, -hw], [-hl, hw]]


def explorer_inflation_m(cfg):
    """Nav2 inflation radius of the explorer (metres): OUR pivot-veto radius (half diagonal of the UNPADDED body + safety.margin_m / 2)
    + explorer.inflation_margin_m, so Nav2 keeps routes where our own vetoes do not fire. The footprint padding does NOT grow this
    total: the veto radius belongs to the real body (the supervisor is unchanged), and a bigger total would fill the 1.1 m passages
    with cost. The padding only moves the lethal / inscribed boundary outwards (to half width + padding). Floor: never below the
    padded inscribed radius (half width + padding), else Nav2 would have no cost gradient outside the lethal zone. Padding 0 gives the
    old value exactly."""
    hl, hw = half_sizes(cfg)
    pad = float((cfg.get("explorer") or {})["footprint_padding_m"])
    veto = math.hypot(hl, hw) + 0.5 * float(cfg["safety"]["margin_m"]) + float(cfg["explorer"]["inflation_margin_m"])
    return max(veto, hw + pad)


CONTROLLERS = ("dwb", "pursuit")
BLOCK_NAMES = ("dwb", "pursuit", "terrain", "noterrain", "depth", "nodepth", "lidar", "nolidar", "cleanmap", "rawmap")
BT_FILE = "bt_explorer.xml"
BLOCK_IF = "#@if "
BLOCK_END = "#@endif"


def explorer_controller(cfg):
    """explorer.controller: "dwb" (NavFn + rotation shim + DWB, the setup before 2026-12-24) or "pursuit" (Smac 2D + Regulated Pure Pursuit)."""
    name = str((cfg.get("explorer") or {})["controller"])
    if name not in CONTROLLERS:
        raise ValueError(f"explorer.controller must be one of {CONTROLLERS}, got {name!r}")
    return name


def terrain_layer_on(cfg):
    """True when Nav2 gets our floor map as a costmap layer: pursuit controller, terrain.enabled, terrain.use.planner AND explorer.odom_source
    fused. fused is required because /terrain/costs is published in frame `odom` and only then is odom the arena frame the floor map is in
    (brain_node._send_tf: odom -> base_link is the core's tag-corrected pose); with another odom_source brain_node publishes nothing."""
    terrain = cfg.get("terrain") or {}
    use = terrain.get("use") or {}
    return (explorer_controller(cfg) == "pursuit" and range_sensors(cfg)[0] and bool(terrain.get("enabled", False)) and bool(use.get("planner", False))
            and str((cfg.get("explorer") or {}).get("odom_source", "raw")) == "fused")


def range_sensors(cfg):
    """(depth, lidar) of this run: depth.enabled and features.lidar, the two switches the core reads too (autonomy/explorer.py SensorWatch)."""
    return bool((cfg.get("depth") or {}).get("enabled", True)), bool((cfg.get("features") or {}).get("lidar", False))


def lidar_only(cfg):
    depth, lidar = range_sensors(cfg)
    return lidar and not depth


def odom_fused(cfg):
    """True when odom -> base_link carries the core's own pose. LiDAR only: always (RTAB-Map does not run, nothing else corrects the odometry)."""
    return str((cfg.get("explorer") or {}).get("odom_source", "raw")) == "fused" or lidar_only(cfg)


def clean_map(cfg):
    """True when the global costmap stands on a persistent map in the arena frame: our floor map, or the core's SLAM grid (LiDAR only)."""
    return lidar_only(cfg) or terrain_layer_on(cfg)


def plan_frame(cfg):
    """The frame Nav2 plans in: odom (= the arena frame, corrected by the tags) with a clean map, else RTAB-Map's map."""
    return "odom" if clean_map(cfg) else "map"


def bt_xml_path():
    """config/bt_explorer.xml: the installed copy, else the one beside this package's sources (tests without ROS)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("caterpillar_ros"), "config", BT_FILE)
        if os.path.isfile(path):
            return path
    except Exception:                                    # noqa: BLE001  no ROS here, or the package is not installed
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", BT_FILE).replace(os.sep, "/")


def explorer_blocks(cfg):
    """The block names that are ON for config/nav2_explorer.yaml: the controller, terrain / noterrain (terrain_layer_on), the sensors, cleanmap / rawmap."""
    depth, lidar = range_sensors(cfg)
    if not depth and not lidar:
        raise ValueError("explorer needs a range sensor: switch on depth.enabled or features.lidar")
    return {explorer_controller(cfg), "terrain" if terrain_layer_on(cfg) else "noterrain", "depth" if depth else "nodepth",
            "lidar" if lidar else "nolidar", "cleanmap" if clean_map(cfg) else "rawmap"}


def select_blocks(text, on):
    """Keeps the lines of the blocks named in `on` and drops the others, and drops the marker lines themselves. A block is "#@if NAME" on a line
    of its own up to "#@endif" ("#@if A B" = both must be on); blocks do not nest. An unknown name, a nested / unclosed block or a stray "#@endif" is an error (a typo must not
    silently drop a block). A text without markers comes back as it is."""
    on = set(on)
    unknown = on - set(BLOCK_NAMES)
    if unknown:
        raise ValueError(f"unknown block names {sorted(unknown)}; known: {BLOCK_NAMES}")
    out, name, keep = [], None, True
    for n, line in enumerate(text.split("\n"), 1):
        mark = line.strip()
        if mark.startswith(BLOCK_IF):
            if name is not None:
                raise ValueError(f"line {n}: '#@if {mark[len(BLOCK_IF):].strip()}' inside the block '{name}' (blocks do not nest)")
            name = mark[len(BLOCK_IF):].strip()
            names = name.split()
            if not names or any(k not in BLOCK_NAMES for k in names):
                raise ValueError(f"line {n}: unknown block '{name}'; known: {BLOCK_NAMES}")
            keep = all(k in on for k in names)
        elif mark == BLOCK_END:
            if name is None:
                raise ValueError(f"line {n}: '#@endif' without '#@if'")
            name, keep = None, True
        elif keep:
            out.append(line)
    if name is not None:
        raise ValueError(f"block '{name}' is never closed")
    return "\n".join(out)


def explorer_inflation_text(cfg):
    """The explorer's Nav2 inflation radius as written into the template: dwb = explorer_inflation_m, pursuit = explorer.pursuit_inflation_m."""
    if explorer_controller(cfg) == "pursuit":
        r = float(cfg["explorer"]["pursuit_inflation_m"])
        if r <= 0.0:
            raise ValueError(f"explorer.pursuit_inflation_m must be > 0, got {r}")
        return f"{r:.2f}"
    return f"{explorer_inflation_m(cfg):.2f}"


def box(x0, x1, y0, y1):
    """Rectangle as the pairs Nav2 Jazzy expects: [[x, y], ...] (written into the template as a quoted string)."""
    return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]


def collision_boxes(cfg):
    """(stop, slowdown) polygons in base_link, as flat point lists. Only the FRONT is covered (the rover reverses only on retrace)."""
    hl, hw = half_sizes(cfg)
    x0 = hl + STOP_MARGIN_M
    stop = box(x0, hl + STOP_REACH_M, -(hw + SIDE_EXTRA_M), hw + SIDE_EXTRA_M)
    slow = box(x0, hl + SLOW_REACH_M, -(hw + SLOW_SIDE_EXTRA_M), hw + SLOW_SIDE_EXTRA_M)
    return stop, slow


RTAB_KEYS = ("cell_m", "range_max_m", "max_ground_angle_deg", "max_ground_height_m", "max_obstacle_height_m", "detection_rate_hz")


def rtab_values(cfg):
    """RTAB-Map grid settings (explorer.rtabmap in robot.yaml) -> tokens of config/rtabmap_explorer.yaml. A missing key is a KeyError
    that names it."""
    block = (cfg.get("explorer") or {}).get("rtabmap")
    if not isinstance(block, dict):
        raise KeyError("robot.yaml has no explorer.rtabmap block (needed by config/rtabmap_explorer.yaml)")
    missing = [k for k in RTAB_KEYS if k not in block]
    if missing:
        raise KeyError(f"robot.yaml explorer.rtabmap is missing {missing}")
    return {
        "__RTAB_CELL__": f"{float(block['cell_m']):.3f}",
        "__RTAB_RANGE__": f"{float(block['range_max_m']):.2f}",
        "__RTAB_GROUND_ANGLE__": f"{float(block['max_ground_angle_deg']):.1f}",
        "__RTAB_GROUND_H__": f"{float(block['max_ground_height_m']):.3f}",
        "__RTAB_OBST_H__": f"{float(block['max_obstacle_height_m']):.2f}",
        "__RTAB_RATE__": f"{float(block['detection_rate_hz']):.2f}",
    }


RTAB_DB_ENV = "CATERPILLAR_RTAB_DB"          # set by terrain_eval (one database per run); unset = RTAB-Map's default folder
RTAB_DB_DEFAULT = "~/.ros/rtabmap.db"        # RTAB-Map's own default database


def rtab_database_path(environ=None):
    """Where RTAB-Map keeps its database (the 3-D map is exported from it after the run). The environment value wins (a WSL path),
    else RTAB-Map's default, with ~ expanded in this process (the launch runs inside WSL)."""
    env = os.environ if environ is None else environ
    given = (env.get(RTAB_DB_ENV) or "").strip()
    return given if given else os.path.expanduser(RTAB_DB_DEFAULT)


def pursuit_slow_m(cfg):
    """Metres before the goal where Regulated Pure Pursuit starts to slow down: explorer.pursuit_slow_m, but never so short that it would have to brake
    harder than approach.decel_mps2. Its law is v = v_max * d / slow_m, so the hardest braking is v_max^2 / slow_m, at the start."""
    v, want = float(cfg["robot"]["v_max_mps"]), float((cfg.get("explorer") or {}).get("pursuit_slow_m", 1.0))
    decel = float((cfg.get("approach") or {}).get("decel_mps2", 0.25))
    return max(want, v * v / decel)


def values(cfg, use_sim_time):
    """Token -> replacement text for every template in config/."""
    hl, hw = half_sizes(cfg)
    stop, slow = collision_boxes(cfg)
    world = cfg["_world"]
    v_max = float(cfg["robot"]["v_max_mps"])
    w_max = float(cfg["robot"]["w_max_rad_s"])
    safety = cfg["safety"]
    out = {
        "__USE_SIM_TIME__": "true" if use_sim_time else "false",
        "__FOOTPRINT__": json.dumps(footprint_points(cfg), separators=(",", ":")),
        "__FOOTPRINT_EXPLORER__": json.dumps(padded_footprint_points(cfg), separators=(",", ":")),
        "__V_MAX__": f"{v_max:.3f}",
        "__W_MAX__": f"{w_max:.3f}",
        "__W_NEG__": f"{-w_max:.3f}",
        "__ACCEL__": f"{float(safety['accel_mps2']):.3f}",
        "__DECEL__": f"{-float(safety['decel_mps2']):.3f}",
        "__ALPHA__": f"{float(safety['alpha_rad_s2']):.3f}",
        "__ALPHA_DECEL__": f"{-float(safety['alpha_decel_rad_s2']):.3f}",
        # Nav2 Jazzy declares the costmap width / height as INTEGERS (metres): a fractional value aborts the planner at start
        "__ARENA_W__": str(int(math.ceil(float(world.W)))),
        "__ARENA_H__": str(int(math.ceil(float(world.H)))),
        # explorer's rolling global costmap (centred on the rover): 2 x the arena diagonal reaches every arena goal from anywhere inside
        "__ROLL_M__": str(int(math.ceil(2.0 * math.hypot(float(world.W), float(world.H))))),
        # explorer: see explorer_inflation_m (veto radius + margin, floored at the padded inscribed radius)
        "__INFLATION__": f"{explorer_inflation_m(cfg):.2f}",
        # nav2_explorer.yaml: dwb keeps that radius, pursuit uses explorer.pursuit_inflation_m (the trial's 0.55)
        "__EXPLORER_INFLATION__": explorer_inflation_text(cfg),
        "__SLOW_M__": f"{pursuit_slow_m(cfg):.3f}",
        "__PLAN_FRAME__": plan_frame(cfg) if "controller" in (cfg.get("explorer") or {}) else "map",
        "__BT_XML__": bt_xml_path(),
        "__STOP_POINTS__": json.dumps(stop, separators=(",", ":")),
        "__SLOW_POINTS__": json.dumps(slow, separators=(",", ":")),
    }
    out.update(rtab_values(cfg))
    out["__RTAB_DB__"] = rtab_database_path()
    return out


def fill(text, vals):
    """Replace every token. A token with no value, or any token left after filling, raises ValueError."""
    missing = sorted(set(TOKEN.findall(text)) - set(vals))
    if missing:
        raise ValueError(f"template tokens without a value: {missing}")
    out = TOKEN.sub(lambda m: vals[m.group(0)], text)
    left = TOKEN.findall(out)
    if left:
        raise ValueError(f"template tokens left after filling: {sorted(set(left))}")
    return out


def at_speed(text, factor, out_dir=None):
    """The filled nav2_explorer.yaml for Webots at `factor` x real time. Nav2 1.3 paces these loops with the WALL clock even with use_sim_time:
    controller_server, velocity_smoother, both costmaps and the replanning of the behaviour tree. Their rates go up by the factor, so that they stay the
    same per simulated second. Controller and smoother take 1 / rate as their time step: their accelerations go up with it. 1.0 = `text` as it is."""
    if factor == 1.0:
        return text
    import yaml
    d = yaml.safe_load(text)
    p = {k: d[k]["ros__parameters"] for k in ("bt_navigator", "controller_server", "velocity_smoother")}
    if "RegulatedPurePursuit" not in p["controller_server"]["FollowPath"]["plugin"]:
        raise ValueError("webots.speed_factor other than 1.0 needs explorer.controller pursuit")
    p["controller_server"]["controller_frequency"] *= factor
    p["controller_server"]["FollowPath"]["max_angular_accel"] *= factor
    p["velocity_smoother"]["smoothing_frequency"] *= factor
    for k in ("max_accel", "max_decel"):
        p["velocity_smoother"][k] = [float(v) * factor for v in p["velocity_smoother"][k]]
    for k in ("local_costmap", "global_costmap"):
        c = d[k][k]["ros__parameters"]
        c.update({f: float(c[f]) * factor for f in ("update_frequency", "publish_frequency") if f in c})
    with open(p["bt_navigator"]["default_nav_to_pose_bt_xml"], encoding="utf-8") as f:
        xml = f.read()
    fast = re.sub(r'(<RateController hz=")([\d.]+)"', lambda m: f'{m.group(1)}{float(m.group(2)) * factor:g}"', xml)
    path = os.path.join(out_dir or tempfile.mkdtemp(prefix="caterpillar_nav2_"), "bt_explorer.xml")
    with open(path, "w", encoding="utf-8") as f:
        f.write(fast)
    p["bt_navigator"]["default_nav_to_pose_bt_xml"] = path
    return yaml.safe_dump(d, sort_keys=False)


def fill_file(template_path, vals, out_dir=None, name=None, blocks=None, speed=1.0):
    """Fill a template file and write the result. Returns the written path. The default folder is the system temp dir (per run).
    blocks = names of the "#@if" blocks to keep (select_blocks), None = the template has none. speed: see at_speed."""
    with open(template_path, "r", encoding="utf-8") as f:
        text = f.read()
    if blocks is not None:
        text = select_blocks(text, blocks)
    text = fill(text, vals)
    out_dir = out_dir or tempfile.mkdtemp(prefix="caterpillar_nav2_")
    os.makedirs(out_dir, exist_ok=True)
    text = at_speed(text, speed, out_dir)
    path = os.path.join(out_dir, name or os.path.basename(template_path))
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    return path
