"""Shared helpers of the ROS nodes: where the stack is, how its config is loaded for a source, time and point-cloud conversions.

The stack (autonomy/, adapters/) is NOT inside the ROS workspace. The start script exports CATERPILLAR_STACK = the folder that holds
autonomy/ (caterpillar_autonomy/). Nothing here opens a socket or a port.
"""
import array
import json
import math
import os
import sys

import numpy as np

SOURCES = ("sim", "webots", "hw")
DEFAULT_STAGE = {"sim": 6, "webots": 6, "hw": None}     # hardware: the profile's own default stage
ENV_OVERRIDES = "CATERPILLAR_OVERRIDES"                  # the same variable the Webots controller reads (adapters/webots_env.py)


def stack_dir():
    """The folder that holds autonomy/. Put on sys.path once. Fails with the reason, never silently."""
    d = os.environ.get("CATERPILLAR_STACK", "")
    if not d or not os.path.isdir(os.path.join(d, "autonomy")):
        raise RuntimeError("CATERPILLAR_STACK must be set to the caterpillar_autonomy folder (the one that contains autonomy/); "
                           f"got {d!r}. The start script (scripts/rover.sh) exports it.")
    if d not in sys.path:
        sys.path.insert(0, d)
    return d


def resolve_stage(source, stage):
    """-1 or None = the default of that source (sim / webots: 6, hw: the profile's default)."""
    if stage is None or int(stage) < 0:
        return DEFAULT_STAGE[source]
    return int(stage)


def env_overrides(environ=None):
    """The JSON object in the environment variable CATERPILLAR_OVERRIDES, or {} when it is unset or empty. Only that extra part: the
    dashboard / telemetry switches of adapters/webots_env.overrides_from_env are NOT added (that function would switch the dashboard
    on, and the brain node switches its own dashboard on through ros_overrides). A value that is not a JSON object raises ValueError."""
    env = os.environ if environ is None else environ
    raw = (env.get(ENV_OVERRIDES) or "").strip()
    if not raw:
        return {}
    try:
        ov = json.loads(raw)
    except ValueError as e:
        raise ValueError(f"{ENV_OVERRIDES} is not valid JSON: {e}") from None
    if not isinstance(ov, dict):
        raise ValueError(f"{ENV_OVERRIDES} must be a JSON object, got {type(ov).__name__}")
    return ov


def load_for(source, stage=-1):
    """-> (cfg, overrides, link). sim and webots use the webots profile, hw the hardware profile. The overrides are the ROS run's own
    (no dashboard, own memory folder, see autonomy/ros_profile.py), deep-merged with the JSON in env CATERPILLAR_OVERRIDES when it is set
    (tools/terrain_eval.py sets it for an RX run). The Webots controller merges the same JSON the same way, so the brain and the host
    load the same config (ROS invariant b). Without the variable the result is the ros_profile overrides alone."""
    if source not in SOURCES:
        raise ValueError(f"source must be one of {SOURCES}, got {source!r}")
    stack_dir()
    from autonomy.config import deep_merge, load_config
    from autonomy.ros_profile import ros_overrides
    from autonomy.roslink import link_config
    profile = "hardware" if source == "hw" else "webots"
    ov = deep_merge(ros_overrides(source), env_overrides())
    cfg = load_config(profile=profile, stage=resolve_stage(source, stage), overrides=ov)
    return cfg, ov, link_config(cfg)


def read_source_params(node, default_port=-1):
    """Declares and reads the parameters every device node has: source, stage (-1 = default), port (-1 = config)."""
    node.declare_parameter("source", "sim")
    node.declare_parameter("stage", -1)
    node.declare_parameter("port", default_port)
    return (str(node.get_parameter("source").value), int(node.get_parameter("stage").value), int(node.get_parameter("port").value))


def stamp(t):
    """Seconds (float, ROS time) -> builtin_interfaces/Time."""
    from builtin_interfaces.msg import Time
    t = max(0.0, float(t))
    sec = int(math.floor(t))
    nsec = min(999999999, int(round((t - sec) * 1e9)))
    return Time(sec=sec, nanosec=nsec)


def seconds(t_msg):
    """builtin_interfaces/Time -> float seconds."""
    return float(t_msg.sec) + float(t_msg.nanosec) * 1e-9


def nan_or(v):
    """None -> NaN (message fields have no None)."""
    return float("nan") if v is None else float(v)


def is_finite(v):
    return v is not None and math.isfinite(float(v))


def make_cloud(header, names, arr):
    """sensor_msgs/PointCloud2 of float32 fields `names` from an (N, k) float32 array. Unordered, dense, little endian."""
    from sensor_msgs.msg import PointCloud2, PointField
    arr = np.ascontiguousarray(arr, np.float32).reshape(-1, len(names))
    msg = PointCloud2()
    msg.header = header
    msg.height = 1
    msg.width = int(arr.shape[0])
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(names)]
    msg.is_bigendian = False
    msg.point_step = 4 * len(names)
    msg.row_step = msg.point_step * msg.width
    msg.data = array.array("B", arr.tobytes())
    msg.is_dense = bool(np.isfinite(arr[:, :3]).all()) if arr.size else True
    return msg


def cloud_array(msg, names):
    """PointCloud2 (float32 fields `names`) -> (N, k) float32 array. Missing fields raise KeyError."""
    have = {f.name: f.offset for f in msg.fields}
    offs = [have[n] for n in names]
    n = int(msg.width)
    if n == 0:
        return np.empty((0, len(names)), np.float32)
    if len(msg.data) < msg.point_step * n:
        raise ValueError("point cloud is shorter than its width says")
    raw = np.frombuffer(bytes(msg.data), np.uint8).reshape(n, msg.point_step)
    cols = [np.ascontiguousarray(raw[:, off:off + 4]).view(np.float32).reshape(n) for off in offs]
    return np.stack(cols, axis=1)


def registered_image(depth_m, fx, fy, cx, cy, gray=None, range_m=4.0, equalize=True):
    """The mono image RTAB-Map gets next to the depth, and its intrinsics. RTAB-Map needs an RGB image of the SAME size ratio as the
    depth and aligned to it; the Webots colour camera is not (640x480 vs a 53x30 RangeFinder), so:

    * `gray` (the VIO gray image from the frame, (t, uint8 HxW, (w, h, fx, fy, cx, cy), name) or None) is used with its own intrinsics
      when its width / height ratio equals the depth's exactly (w_g * h_d == h_g * w_d);
    * otherwise the image is synthesised from the depth: clip(depth / range_m, 0, 1) * 255, invalid pixels (0, NaN, inf) = 0, with
      cv2.equalizeHist for texture when cv2 is importable (the invalid pixels are set back to 0 after it).

    Returns (uint8 HxW array, (fx, fy, cx, cy)). Pure numpy; no ROS import."""
    depth = np.asarray(depth_m, np.float64)
    if depth.ndim != 2 or depth.size == 0:
        raise ValueError(f"depth must be a non-empty 2-D array, got shape {depth.shape}")
    dh, dw = depth.shape
    if gray is not None:
        _t, img, gintr, _name = gray
        img = np.asarray(img)
        gh, gw = img.shape[0], img.shape[1]
        if gw * dh == gh * dw:
            return np.ascontiguousarray(img, np.uint8), (float(gintr[2]), float(gintr[3]), float(gintr[4]), float(gintr[5]))
    if not range_m > 0:
        raise ValueError(f"range_m must be > 0, got {range_m!r}")
    valid = np.isfinite(depth) & (depth > 0)
    ratio = np.where(valid, depth, 0.0) / float(range_m)
    img = np.rint(np.clip(ratio, 0.0, 1.0) * 255.0).astype(np.uint8)
    if equalize:
        try:
            import cv2
        except ImportError:
            cv2 = None
        if cv2 is not None:
            img = np.ascontiguousarray(cv2.equalizeHist(img), np.uint8)
            img[~valid] = 0                      # equalisation maps the 0 level to a non-zero value: invalid stays invalid
    return np.ascontiguousarray(img), (float(fx), float(fy), float(cx), float(cy))


def drive_dict(m, roslink_t=None):
    """caterpillar_interfaces/DriveCommand -> the dict roslink.dict_to_drive reads (same keys as roslink.drive_to_dict; 0 pwm, empty
    strings and empty arrays mean 'not set')."""
    arm = list(m.arm_servo) if len(m.arm_servo) else None
    return dict(cmd="drive", v=float(m.v), w=float(m.w), mech_action=m.mech_action or None, mech_seq=int(m.mech_seq), arm_servo=arm,
                arm_speed_dps=float(m.arm_speed_dps), reason=str(m.reason), pwm_override=int(m.pwm_override) or None,
                retrace=bool(m.retrace), pivot_clear=bool(m.pivot_clear), estop=bool(m.estop),
                t=0.0 if roslink_t is None else float(roslink_t))
