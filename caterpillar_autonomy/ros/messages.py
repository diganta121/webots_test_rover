"""What crosses the wire between the Jetson wrapper and the laptop GUI. Pure Python: no ROS import, fully unit-testable.

Design decision (2026-12-07): no custom ROS message package. Every payload is a compact JSON string in a std_msgs/String
(telemetry, world, command, heartbeat, ack) plus one sensor_msgs/CompressedImage for the camera. Reason: no `colcon build` of
interfaces is needed on either machine, and the same JSON can be served later by a route-B stack. Cost: no type checking by DDS,
so every consumer goes through `parse_command` / `parse_json`, which never raise.

Topics (all under cfg ros.namespace, default /caterpillar):

    telemetry          String(JSON)   wrapper -> GUI   status summary, `telemetry_hz`
    world              String(JSON)   wrapper -> GUI   arena, obstacles, trail, scan, `world_hz`
    camera/compressed  CompressedImage wrapper -> GUI  JPEG, `camera_hz`
    ack                String(JSON)   wrapper -> GUI   one reply per command (accepted or rejected + why)
    command            String(JSON)   GUI -> wrapper   {"cmd": ..., "seq": n, ...}
    heartbeat          String(JSON)   GUI -> wrapper   {"seq": n, "t": s, "hands_free": bool}
"""
import json
import math
from numbers import Real

DEFAULT_NAMESPACE = "/caterpillar"

TOPIC_TELEMETRY = "telemetry"
TOPIC_WORLD = "world"
TOPIC_CAMERA = "camera/compressed"
TOPIC_ACK = "ack"
TOPIC_COMMAND = "command"
TOPIC_HEARTBEAT = "heartbeat"

# Commands the wrapper accepts. Nothing here can set a pose or orientation: during an autonomous period no such data may be sent
# to the robot (rules), so reset_pose / teleport / set_param are deliberately NOT in this list.
CMD_START = "start"
CMD_STOP = "stop"
CMD_ESTOP = "estop"
CMD_CLEAR_ESTOP = "clear_estop"
CMD_RETRY = "retry"
CMD_DRIVE = "drive"
CMD_ATTEMPT_START = "attempt_start"      # declare an autonomy attempt (hands-free lock on) and start the mission
CMD_ATTEMPT_END = "attempt_end"          # declare the attempt over (the lock is released; the mission is not touched)
CMD_RECORD = "record"
COMMANDS = (CMD_START, CMD_STOP, CMD_ESTOP, CMD_CLEAR_ESTOP, CMD_RETRY, CMD_DRIVE, CMD_ATTEMPT_START, CMD_ATTEMPT_END, CMD_RECORD)


def topic(namespace, name):
    """'/caterpillar' + 'telemetry' -> '/caterpillar/telemetry' (tolerates missing / doubled slashes)."""
    ns = "/" + str(namespace or "").strip("/")
    return (ns if ns != "/" else "") + "/" + str(name).strip("/")


def json_safe(obj, _depth=0):
    """Make a status structure JSON-valid: NaN / inf -> None, numpy scalars / arrays -> Python, tuples / sets -> lists,
    unknown objects -> repr. Depth-limited so a self-referencing structure cannot hang the publisher."""
    if _depth > 8:
        return None
    if obj is None or isinstance(obj, (bool, str)):
        return obj
    if isinstance(obj, Real):
        f = float(obj)
        if math.isnan(f) or math.isinf(f):
            return None
        return int(obj) if isinstance(obj, int) else round(f, 4)
    if isinstance(obj, dict):
        return {str(k): json_safe(v, _depth + 1) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, set, frozenset)):
        return [json_safe(v, _depth + 1) for v in obj]
    if hasattr(obj, "tolist"):                         # numpy array / scalar
        try:
            return json_safe(obj.tolist(), _depth + 1)
        except Exception:
            return None
    return repr(obj)


def encode(obj):
    """Compact JSON text of a structure (made JSON-valid first)."""
    return json.dumps(json_safe(obj), separators=(",", ":"), allow_nan=False)


def parse_json(text):
    """(ok, value-or-error-text). Never raises."""
    try:
        return True, json.loads(text)
    except (TypeError, ValueError) as e:
        return False, f"bad JSON: {e}"


def _num(v, default=None):
    """A finite float or `default` (NaN, inf, None, text all give the default)."""
    try:
        f = float(v)
    except (TypeError, ValueError):
        return default
    return f if math.isfinite(f) else default


def parse_command(text, drive_max_v=0.3, drive_max_w=1.0, drive_pulse_s=0.4):
    """Validate one command message. Returns (ok, command-dict or error text). The returned dict has `cmd`, `seq` and, for a drive
    command, clamped finite `v`, `w`, `sec`. A drive command with a NaN / missing number is refused, not zeroed: the sender
    learns it was malformed."""
    ok, d = parse_json(text)
    if not ok:
        return False, d
    if not isinstance(d, dict):
        return False, "command must be a JSON object"
    name = d.get("cmd")
    if name not in COMMANDS:
        return False, f"unknown command {name!r}"
    out = dict(cmd=name, seq=d.get("seq") if isinstance(d.get("seq"), int) else None)
    if name == CMD_DRIVE:
        v, w = _num(d.get("v")), _num(d.get("w"))
        if v is None or w is None:
            return False, "drive needs finite numbers v and w"
        sec = _num(d.get("sec"), drive_pulse_s)
        out.update(v=max(-drive_max_v, min(drive_max_v, v)), w=max(-drive_max_w, min(drive_max_w, w)),
                   sec=max(0.05, min(3.0, sec)))
    elif name == CMD_CLEAR_ESTOP:
        out["confirm"] = d.get("confirm") is True
    elif name == CMD_RECORD:
        out["on"] = bool(d.get("on"))
    return True, out


def build_ack(seq, cmd, accepted, reason=""):
    return dict(seq=seq, cmd=cmd, accepted=bool(accepted), reason=str(reason))


def build_heartbeat(seq, t, hands_free):
    return dict(seq=int(seq), t=float(t), hands_free=bool(hands_free))


def heartbeat_valid(d):
    """A heartbeat dict from the GUI: needs an integer seq. Anything else is ignored by the wrapper."""
    return isinstance(d, dict) and isinstance(d.get("seq"), int)


def _get(d, *path, default=None):
    for p in path:
        if not isinstance(d, dict) or p not in d:
            return default
        d = d[p]
    return d


def build_telemetry(status, health, guard_state, wall_t, seq, trail=None, trail_points=150, step_events=3):
    """The status summary the GUI shows. `status` is `App.snapshot()` / `core.status` (any field may be missing or None: a stage-1
    run has no LiDAR, no pose before the first fix), `health` the adapter health dict, `guard_state` `CommandGuard.state()`.
    The result is JSON-valid (see json_safe). Missing parts stay None; the GUI shows them as unknown, never as zero."""
    status = status or {}
    health = health or {}
    pose = status.get("pose")
    tags = [dict(id=t.get("id"), range=t.get("range"), bearing=t.get("bearing")) for t in (status.get("tags") or []) if isinstance(t, dict)]
    tr = [list(p)[:2] for p in (trail or [])]
    if len(tr) > trail_points > 0:                       # thin the trail evenly, keep the newest point
        stride = len(tr) / float(trail_points)
        tr = [tr[min(len(tr) - 1, int(i * stride))] for i in range(trail_points - 1)] + [tr[-1]]
    tel = dict(
        seq=int(seq), wall_t=float(wall_t), t=status.get("t"), stage=status.get("stage"), profile=status.get("profile"),
        mission=status.get("mission"), mission_mode=status.get("mission_mode"), step=status.get("step"), steps=status.get("steps"),
        nav=status.get("nav"), target=status.get("target"), reason=status.get("reason"), narrative=status.get("narrative"),
        pose=dict(x=pose.get("x"), y=pose.get("y"), yaw=pose.get("yaw"), std=pose.get("std"), trusted=pose.get("trusted"), err=pose.get("err")) if isinstance(pose, dict) else None,
        cmd=status.get("cmd"), tags=tags,
        safety=status.get("safety"), lidar=dict(age=_get(status, "lidar", "age"), front=_get(status, "lidar", "front"), pts=_get(status, "lidar", "pts")),
        imu=dict(ok=_get(status, "imu", "ok"), roll=_get(status, "imu", "roll"), pitch=_get(status, "imu", "pitch"),
                 slip=_get(status, "imu", "slip"), stalled=_get(status, "imu", "stalled"), tilt=_get(status, "imu", "tilt")),
        mech=status.get("mech"), manual=status.get("manual"), link=status.get("link"), estop=status.get("estop"),
        fps=status.get("fps"), cam_fps=status.get("cam_fps"), dist_total=status.get("dist_total"),
        problems=list(health.get("problems") or [])[:8],
        events=[str(e) for e in (status.get("events") or [])[-step_events:]],      # core.events is a list of message strings
        guard=guard_state, trail=tr)
    return json_safe(tel)


def build_world(world, max_points=400):
    """The map picture data from `App.world_json()` (display frame: x right, y DOWN, metres): everything the GUI map draws, with the
    point lists capped so one message stays small (bandwidth rule)."""
    keep = ("W", "H", "zones", "markers", "obstacles", "berm", "tasks", "start", "waypoints", "routes", "robot", "truth", "trail",
            "target", "route_active", "learned", "markers_learned", "search_goal")
    out = {k: world[k] for k in keep if isinstance(world, dict) and k in world}
    for key in ("scan", "grid", "blind", "crumbs", "slam_path", "search_spots"):
        pts = (world or {}).get(key)
        if isinstance(pts, list) and pts:
            stride = max(1, len(pts) // max_points)
            out[key] = pts[::stride]
    return json_safe(out)


def load_ros_config(path=None):
    """The `ros:` section of config/robot.yaml as a plain dict, for the GUI laptop (which does not need the whole stack's config
    loader). Raises a clear error if the file or section is missing: a GUI with guessed numbers would be worse than none."""
    import os

    import yaml
    path = path or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "robot.yaml")
    with open(path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    section = (raw or {}).get("ros")
    if not isinstance(section, dict):
        raise ValueError(f"{path} has no `ros:` section")
    return section


class RateGate:
    """`allow(now)` is true at most `hz` times a second (used by image_throttle.py; pure, so it is tested without ROS)."""

    def __init__(self, hz):
        if hz <= 0:
            raise ValueError("hz must be positive")
        self.period = 1.0 / float(hz)
        self.last = None

    def allow(self, now):
        if self.last is None or now - self.last >= self.period:
            self.last = now
            return True
        return False


def estimate_kbps(n_bytes, seconds):
    """Average link rate in kilobits per second for `n_bytes` sent in `seconds` (0 for a non-positive window)."""
    return 0.0 if seconds <= 0 else n_bytes * 8.0 / 1000.0 / seconds
