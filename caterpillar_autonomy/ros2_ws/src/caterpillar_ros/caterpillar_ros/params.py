"""Fills the Nav2 / collision monitor / costmap templates (config/*.yaml) from the stack config at launch time.

A template is plain YAML with tokens such as __FOOTPRINT__ inside quotes. Every token must be filled: a token left over is an error,
so a template can never reach Nav2 half-written. The values come from robot.yaml (robot.length_m / width_m / v_max_mps / w_max_rad_s)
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
        # explorer: inflate by OUR pivot-veto radius (SafetySupervisor: half diagonal + margin_m / 2) + explorer.inflation_margin_m, so Nav2
        # keeps routes where our own vetoes ("pivot blocked") do not fire
        "__INFLATION__": f"{math.hypot(hl, hw) + 0.5 * float(safety['margin_m']) + float((cfg.get('explorer') or {})['inflation_margin_m']):.2f}",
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


def fill_file(template_path, vals, out_dir=None, name=None):
    """Fill a template file and write the result. Returns the written path. The default folder is the system temp dir (per run)."""
    with open(template_path, "r", encoding="utf-8") as f:
        text = fill(f.read(), vals)
    out_dir = out_dir or tempfile.mkdtemp(prefix="caterpillar_nav2_")
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, name or os.path.basename(template_path))
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    return path
