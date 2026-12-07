"""Telemetry messages -> ROS-shaped dicts. Pure Python + numpy: no rclpy, so it is testable on any machine.

Every function returns plain dicts with the field names of the ROS message (std_msgs/Header as {stamp: {sec, nanosec}, frame_id}),
so node.py only has to copy them into the real message classes. Frames: see ROS_BRIDGE.md "Frame mapping". In short the rover's
internal world frame (x right, y up, yaw CCW, metres) IS a REP-103 ENU frame and its robot frame (x forward, y left) IS base_link, so
positions and yaw pass through unchanged; only the layout / display frame (y down) is different and it never goes on the stream.
"""
import math
import struct
import time
import zlib

import numpy as np

# optical frame (x right, y down, z forward) expressed in the REP-103 camera_link (x forward, y left, z up): rpy = (-90, 0, -90) deg
OPTICAL_Q = (-0.5, 0.5, -0.5, 0.5)


# ---------------------------------------------------------------- small helpers
class Stamper:
    """Rover monotonic data time -> ROS time. The first message fixes the offset (clock() at that moment), later ones keep the
    rover's own spacing, so a late-arriving frame still carries the time it was measured."""

    def __init__(self, clock=time.time):
        self.clock = clock
        self.t0 = None
        self.w0 = None

    def __call__(self, t):
        t = float(t or 0.0)
        if self.t0 is None:
            self.t0, self.w0 = t, self.clock()
        s = max(self.w0 + (t - self.t0), 0.0)
        sec = int(math.floor(s))
        return dict(sec=sec, nanosec=int(round((s - sec) * 1e9)) % 1000000000)


def header(stamp, frame_id):
    return dict(stamp=stamp, frame_id=frame_id)


def quat_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def quat_from_rpy(roll, pitch, yaw):
    """ROS fixed-axis rpy (R = Rz(yaw) Ry(pitch) Rx(roll)). Pitch > 0 = nose DOWN, like camera.pitch_deg."""
    qx, qy, qz = (math.sin(roll / 2), 0.0, 0.0, math.cos(roll / 2)), (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2)), quat_from_yaw(yaw)
    return quat_mul(qz, quat_mul(qy, qx))


def quat_rotate(q, v):
    x, y, z, w = q
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return r @ np.asarray(v, float)


def transform(stamp, parent, child, xyz=(0.0, 0.0, 0.0), q=(0.0, 0.0, 0.0, 1.0)):
    """geometry_msgs/TransformStamped as a dict."""
    return dict(header=header(stamp, parent), child_frame_id=child,
                transform=dict(translation=dict(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])),
                               rotation=dict(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))))


def _rc(rc, key):
    from .defaults import RC_DEFAULTS
    return (rc or {}).get(key, RC_DEFAULTS[key])


def _cov36(diag):
    c = [0.0] * 36
    for i, v in enumerate(diag):
        c[i * 7] = float(v)
    return c


# ---------------------------------------------------------------- state -> odometry / tf / imu
def state_pose(st):
    p = (st or {}).get("pose")
    if not p or p.get("x") is None or p.get("yaw") is None:
        return None
    return p


def state_to_odometry(st, stamp, rc=None):
    """nav_msgs/Odometry from the EKF pose in the state channel. None while the rover has no pose yet.
    Twist (in base_link): linear x = the IMU speed estimate when there is one, else the commanded v; angular z likewise."""
    p = state_pose(st)
    if p is None:
        return None
    im = st.get("imu") or {}
    cmd = st.get("cmd") or {}
    vx = im.get("v") if im.get("v") is not None else cmd.get("v", 0.0)
    wz = im.get("wz") if im.get("wz") is not None else cmd.get("w", 0.0)
    floor = float(_rc(rc, "odom_var_floor"))
    var_pos = max(float(p.get("std") or 0.0) ** 2, floor)
    var_yaw = max(float(_rc(rc, "yaw_std_rad")) ** 2, floor)
    big = float(_rc(rc, "imu_var_unknown"))
    return dict(header=header(stamp, _rc(rc, "world_frame")), child_frame_id=_rc(rc, "base_frame"),
                pose=dict(pose=dict(position=dict(x=float(p["x"]), y=float(p["y"]), z=0.0),
                                    orientation=dict(zip("xyzw", quat_from_yaw(float(p["yaw"]))))),
                          covariance=_cov36([var_pos, var_pos, big, big, big, var_yaw])),
                twist=dict(twist=dict(linear=dict(x=float(vx or 0.0), y=0.0, z=0.0), angular=dict(x=0.0, y=0.0, z=float(wz or 0.0))),
                           covariance=_cov36([floor, big, big, big, big, floor])))


def odometry_to_tf(odom):
    """TF world_frame -> base_frame from the Odometry dict (same stamp, same numbers)."""
    ps = odom["pose"]["pose"]
    pos, o = ps["position"], ps["orientation"]
    return transform(odom["header"]["stamp"], odom["header"]["frame_id"], odom["child_frame_id"], (pos["x"], pos["y"], pos["z"]),
                     (o["x"], o["y"], o["z"], o["w"]))


def state_to_imu(st, stamp, rc=None):
    """sensor_msgs/Imu from the state's imu block, in base_link. The stream carries: roll / pitch (deg), the world yaw (rad),
    gyro z (wz, rad/s), forward / left acceleration (a_f, a_l, m/s^2). The other axes get a huge covariance (REP-145 style 'unknown')
    and zero value. None when the rover runs without IMU."""
    im = (st or {}).get("imu")
    if not im or im.get("world") is None:
        return None
    k, big = float(_rc(rc, "imu_var_known")), float(_rc(rc, "imu_var_unknown"))
    # rover: pitch > 0 = nose UP, roll > 0 = left side up (autonomy/imu.py attitude()). REP-103: a rotation about +y is positive nose DOWN,
    # about +x positive left side up. So roll passes through and pitch changes sign.
    q = quat_from_rpy(math.radians(im.get("roll") or 0.0), -math.radians(im.get("pitch") or 0.0), float(im["world"]))
    return dict(header=header(stamp, _rc(rc, "base_frame")), orientation=dict(zip("xyzw", q)), orientation_covariance=[k, 0, 0, 0, k, 0, 0, 0, k],
                angular_velocity=dict(x=0.0, y=0.0, z=float(im.get("wz") or 0.0)),
                angular_velocity_covariance=[big, 0, 0, 0, big, 0, 0, 0, k],
                linear_acceleration=dict(x=float(im.get("a_f") or 0.0), y=float(im.get("a_l") or 0.0), z=0.0),
                linear_acceleration_covariance=[k, 0, 0, 0, k, 0, 0, 0, big])


# ---------------------------------------------------------------- scan
def lidar_mount(hello):
    c = ((hello or {}).get("cfg") or {}).get("lidar") or {}
    return float(c.get("x_m", 0.0)), float(c.get("y_m", 0.0)), math.radians(float(c.get("yaw_deg", 0.0)))


def scan_to_laserscan(h, payload, stamp, hello=None, rc=None):
    """sensor_msgs/LaserScan from a `scan` message (float32 xy in the robot frame, internal = base_link).
    scan_frame base_link: angle = atan2(y, x), range = hypot(x, y). scan_frame laser: the points are moved into a frame at the
    lidar mount first (static TF base_link -> laser from static_transforms). Nearest return per bin; empty bins are inf."""
    xy = np.frombuffer(payload, np.float32).reshape(-1, 2).astype(np.float64) if payload else np.zeros((0, 2))
    frame = _rc(rc, "scan_frame")
    if frame == "laser":
        lx, ly, lyaw = lidar_mount(hello)
        c, s = math.cos(-lyaw), math.sin(-lyaw)
        d = xy - np.array([lx, ly])
        xy = np.stack([c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1]], axis=1) if len(d) else d
    else:
        frame = _rc(rc, "base_frame")
    n = max(int(_rc(rc, "scan_bins")), 8)
    inc = 2.0 * math.pi / n
    ranges = [math.inf] * n
    if len(xy):
        ang = np.arctan2(xy[:, 1], xy[:, 0])
        rng = np.hypot(xy[:, 0], xy[:, 1])
        idx = np.rint((ang + math.pi) / inc).astype(int) % n               # beam i points at angle_min + i * inc; +pi wraps to bin 0
        best = np.full(n, np.inf)
        np.minimum.at(best, idx, rng)
        ranges = [float(v) for v in best]
    lc = ((hello or {}).get("cfg") or {}).get("lidar") or {}
    return dict(header=header(stamp, frame), angle_min=-math.pi, angle_max=-math.pi + inc * (n - 1), angle_increment=inc,
                time_increment=0.0, scan_time=0.0, range_min=float(lc.get("min_range_m", 0.0)), range_max=float(lc.get("max_range_m", 12.0)),
                ranges=ranges, intensities=[])


# ---------------------------------------------------------------- grid
def grid_to_occupancy(h, payload, stamp, hello=None, rc=None):
    """nav_msgs/OccupancyGrid from a `grid` message. The payload is zlib( float16 log-odds | packed bits prior | blind | terrain ).
    Row j of the rover grid is y = oy + j * res (y up) = ROS row j, so the data copies straight across, no flip.
    100 = occupied (log-odds > lidar.occ_thresh, or prior / blind / terrain), 0 = free (log-odds < grid_free_below), -1 = unknown."""
    nx, ny = int(h["nx"]), int(h["ny"])
    n = nx * ny
    raw = zlib.decompress(payload)
    L = np.frombuffer(raw[:n * 2], np.float16).astype(np.float32).reshape(ny, nx)
    nb = (n + 7) // 8
    off = n * 2
    fixed = np.zeros((ny, nx), bool)
    for _ in range(3):                                           # prior, blind, terrain
        fixed |= np.unpackbits(np.frombuffer(raw[off:off + nb], np.uint8))[:n].astype(bool).reshape(ny, nx)
        off += nb
    thresh = float((((hello or {}).get("cfg") or {}).get("lidar") or {}).get("occ_thresh", 0.6))
    data = np.full((ny, nx), -1, np.int8)
    data[L < float(_rc(rc, "grid_free_below"))] = 0
    data[(L > thresh) | fixed] = 100
    return dict(header=header(stamp, _rc(rc, "world_frame")),
                info=dict(map_load_time=stamp, resolution=float(h["res"]), width=nx, height=ny,
                          origin=dict(position=dict(x=float(h["ox"]), y=float(h["oy"]), z=0.0), orientation=dict(x=0.0, y=0.0, z=0.0, w=1.0))),
                data=data.ravel().tolist())


# ---------------------------------------------------------------- camera / depth
def jpeg_size(data):
    """(width, height) from the JPEG's SOF marker, or None. The streamer shrinks the picture (telemetry.camera_max_w), so the
    CameraInfo must be scaled to the size actually inside the JPEG."""
    i, n = 2, len(data)
    if data[:2] != b"\xff\xd8":
        return None
    while i + 9 < n:
        if data[i] != 0xFF:
            i += 1
            continue
        m = data[i + 1]
        if m in (0xFF, 0x01) or 0xD0 <= m <= 0xD9:
            i += 2 if m != 0xFF else 1
            continue
        seg = struct.unpack(">H", data[i + 2:i + 4])[0]
        if m in (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF):
            h, w = struct.unpack(">HH", data[i + 5:i + 9])
            return w, h
        i += 2 + seg
    return None


def camera_info(cam, width, height, stamp, frame_id):
    """sensor_msgs/CameraInfo from the hello camera model {w, h, fx, fy, cx, cy, dist}, scaled to (width, height)."""
    sx, sy = width / float(cam["w"]), height / float(cam["h"])
    fx, fy, cx, cy = cam["fx"] * sx, cam["fy"] * sy, cam["cx"] * sx, cam["cy"] * sy
    return dict(header=header(stamp, frame_id), height=int(height), width=int(width), distortion_model="plumb_bob",
                d=[float(v) for v in (cam.get("dist") or [])], k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                r=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0], p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
                binning_x=0, binning_y=0, roi=dict(x_offset=0, y_offset=0, height=0, width=0, do_rectify=False))


def camera_to_compressed(h, payload, stamp, hello, rc=None):
    """(sensor_msgs/CompressedImage dict, CameraInfo dict) from a `camera` message. None when the stream has no camera model yet."""
    cam = (hello or {}).get("camera")
    if not cam or not payload:
        return None
    w, hh = jpeg_size(payload) or (int(h["w"]), int(h["h"]))
    frame = _rc(rc, "camera_optical_frame")
    return (dict(header=header(stamp, frame), format="jpeg", data=bytes(payload)), camera_info(cam, w, hh, stamp, frame))


def depth_to_image(h, payload, stamp, hello, rc=None):
    """(sensor_msgs/Image 16UC1 in millimetres, CameraInfo) from a `depth` message. The payload is already uint16 mm (0 = no depth),
    every depth_stride-th pixel. ASSUMPTION: the depth picture is registered to the colour camera (RealSense align), so the colour
    camera model scaled to the depth size is its CameraInfo; the stream carries no separate depth intrinsics."""
    raw = zlib.decompress(payload)
    w, hh = int(h["w"]), int(h["h"])
    if len(raw) != w * hh * 2:
        raise ValueError(f"depth payload {len(raw)} bytes != {w}x{hh}x2")
    if abs(float(h.get("scale", 0.001)) - 0.001) > 1e-9:
        mm = (np.frombuffer(raw, np.uint16).astype(np.float64) * float(h["scale"]) * 1000.0).clip(0, 65535).astype(np.uint16)
        raw = mm.tobytes()
    frame = _rc(rc, "depth_optical_frame")
    img = dict(header=header(stamp, frame), height=hh, width=w, encoding="16UC1", is_bigendian=0, step=w * 2, data=raw)
    cam = (hello or {}).get("camera")
    return img, (camera_info(cam, w, hh, stamp, frame) if cam else None)


# ---------------------------------------------------------------- static transforms
def static_transforms(hello, stamp, rc=None):
    """The mount TFs from the hello message: base_link -> laser / camera_link / depth_link, each optical child, and optionally
    an identity map -> odom. camera / depth pitch is positive DOWN (= +rotation about y); yaw CCW."""
    cfg = (hello or {}).get("cfg") or {}
    base, world = _rc(rc, "base_frame"), _rc(rc, "world_frame")
    out = []
    if _rc(rc, "publish_map_to_odom"):
        out.append(transform(stamp, "map", world))
    lx, ly, lyaw = lidar_mount(hello)
    out.append(transform(stamp, base, "laser", (lx, ly, float(_rc(rc, "lidar_z_m"))), quat_from_yaw(lyaw)))
    for name, sec in (("camera", "camera"), ("depth", "depth")):
        c = cfg.get(sec) or {}
        q = quat_from_rpy(0.0, math.radians(float(c.get("pitch_deg", 0.0))), math.radians(float(c.get("yaw_deg", 0.0))))
        out.append(transform(stamp, base, name + "_link", (float(c.get("x_m", 0.0)), float(c.get("y_m", 0.0)), float(c.get("z_m", 0.0))), q))
        out.append(transform(stamp, name + "_link", _rc(rc, name + "_optical_frame"), (0.0, 0.0, 0.0), OPTICAL_Q))
    return out
