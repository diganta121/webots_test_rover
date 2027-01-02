"""The excavation and dump points of the zone mission, as the dashboard shows and sets them: metres from the top-left corner of the start zone (x right,
y down, the way the rules are drawn). They are saved as mission.zones.dig_point / dump_point, or, with the berm on, as mission.zones.berm.x_m / y_m (the
berm target, where the sand goes). Setting a point never moves the rover and is refused while the mission runs."""
import copy
import math

from .mathutil import Pose2D
from .mission import zone_waypoints
from .zone_run import berm_rect, corner_xy, dig_xy


def _corner(w, x, y):
    """Internal frame -> metres from the start corner (the inverse of zone_run.corner_xy)."""
    z = (w.L.get("zones") or {}).get("start") or {}
    lx, ly = w.d2l(*w.i2d(x, y))
    return lx - float(z.get("x", 0.0)), ly - float(z.get("y", 0.0))


def zone_points(cfg):
    """{"dig" | "dump": dict(x, y (internal frame), from_x, from_y (from the start corner))}; {} without a zone mission."""
    zc = cfg["mission"].get("zones") or {}
    w = cfg.get("_world")
    if not zc.get("enabled") or w is None:
        return {}
    if (zc.get("berm") or {}).get("enabled"):
        dump = berm_rect(cfg)[:2]
    elif zc.get("dump_point"):
        dump = corner_xy(cfg, zc["dump_point"]["x_m"], zc["dump_point"]["y_m"])
    else:
        sp = cfg["start_pose"]
        dump = float(sp["x"]) + float(zc["dump"]["x_m"]), float(sp["y"]) + float(zc["dump"]["y_m"])
    out = {}
    for name, (x, y) in (("dig", dig_xy(cfg)), ("dump", dump)):
        fx, fy = _corner(w, x, y)
        out[name] = dict(x=float(x), y=float(y), from_x=round(fx, 2), from_y=round(fy, 2))
    return out


def set_zone_point(app, a):
    """a = dict(which="dig"|"dump") with x, y in the display frame (map click), or from_x, from_y typed in the Setup tab (metres right and down of the
    start-zone corner), or here=True (where the rover is). True when saved."""
    from .app import set_path              # local import: app imports this module when the dashboard uses it
    cfg, c = app.cfg, app.core
    w, which = cfg["_world"], a.get("which")

    def refuse(why):
        c._event(f"set {which} point refused: {why}", "WARN", "config")
        return False

    mc = cfg["mission"]
    zc = mc.get("zones") or {}
    if which not in ("dig", "dump"):
        return refuse("unknown point")
    if c.mission.running:
        return refuse("the mission is running, press Stop first")
    if not zc.get("enabled"):
        return refuse("this mission has no zone points (mission.zones.enabled)")
    berm = which == "dump" and bool((zc.get("berm") or {}).get("enabled"))
    if a.get("here"):
        if not (c.ekf.initialised and c.pose_found):
            return refuse("the position is not known from the tags yet (look at the start tags first)")
        x, y, yaw = (float(v) for v in c.ekf.x[:3])
        if berm:                                  # the target is where the bucket opens, an arm's reach from the rover
            reach = cfg["arm"]["dump"]
            x, y = Pose2D(x, y, yaw).to_world((float(reach["x_m"]), float(reach["y_m"])))
        dx, dy = w.i2d(x, y)
    else:
        try:
            if "from_x" in a:
                dx, dy = w.i2d(*corner_xy(cfg, float(a["from_x"]), float(a["from_y"])))
            else:
                dx, dy = float(a["x"]), float(a["y"])
        except (KeyError, TypeError, ValueError):
            return refuse("no position given")
    if not (math.isfinite(dx) and math.isfinite(dy) and 0.0 <= dx <= w.W and 0.0 <= dy <= w.H):
        return refuse("outside the arena")
    fx, fy = _corner(w, *w.d2i(dx, dy))
    fx, fy = round(float(fx), 2), round(float(fy), 2)

    if berm:
        values = {"berm.x_m": fx, "berm.y_m": fy}
    else:
        values = {f"{which}_point": dict(x_m=fx, y_m=fy)}
    # a mission profile is laid over mission: when the mission is built and wins, so the point goes into its block as well
    prefixes = ["mission.zones."]
    use = (mc.get("profiles") or {}).get("use")
    if use:
        prefixes.append(f"mission.profiles.{use}.zones.")
    changes = {prefix + key: v for prefix in prefixes for key, v in values.items()}
    cycles = int(mc.get("cycles_total", 1))
    trial = dict(cfg, mission=copy.deepcopy(mc))       # tried on a copy first: a saved point with no plan would stop the next start
    for path, v in changes.items():
        set_path(trial, path, copy.deepcopy(v))
    try:
        waypoints = zone_waypoints(trial, cycles)
    except ValueError:                                  # berm_sides found no side to dump from
        return refuse("the rover cannot reach the berm target there from the start side")
    for path, v in changes.items():
        set_path(cfg, path, copy.deepcopy(v))
        app._persist(path, v)
    cfg.setdefault("waypoints", {}).update(waypoints)

    name = "berm target" if berm else f"{which} point"
    std = f", position +-{c.ekf.pos_std:.2f} m" if a.get("here") else ""
    c._event(f"{name} saved: {fx:.2f} m right, {fy:.2f} m down from the start corner{std}", "INFO", "config")
    return True
