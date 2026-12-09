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


# ---------------------------------------------------------------- map layers (v9 VIZ): stvl, terrain, obstacles, path, status
POINTFIELD_FLOAT32 = 7                    # sensor_msgs/PointField.FLOAT32
MARKER_CYLINDER, MARKER_TEXT_VIEW_FACING, MARKER_TRIANGLE_LIST = 3, 9, 11
MARKER_ADD, MARKER_DELETEALL = 0, 3
DIAG_OK, DIAG_WARN, DIAG_ERROR = 0, 1, 2   # diagnostic_msgs/DiagnosticStatus.level (a `byte`: node.coerce turns the int into bytes)


def rgba(r, g, b, a=1.0):
    return dict(r=float(r), g=float(g), b=float(b), a=float(a))


def _marker(stamp, frame, ns, mid, mtype, action=MARKER_ADD, xyz=(0.0, 0.0, 0.0), scale=(1.0, 1.0, 1.0), color=None, **extra):
    """visualization_msgs/Marker as a dict (identity orientation; lifetime 0 = until replaced)."""
    return dict(header=header(stamp, frame), ns=ns, id=int(mid), type=int(mtype), action=int(action),
                pose=dict(position=dict(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])), orientation=dict(x=0.0, y=0.0, z=0.0, w=1.0)),
                scale=dict(x=float(scale[0]), y=float(scale[1]), z=float(scale[2])), color=color or rgba(1.0, 1.0, 1.0),
                lifetime=dict(sec=0, nanosec=0), frame_locked=False, **extra)


def stvl_to_pointcloud2(h, payload, stamp, rc=None):
    """sensor_msgs/PointCloud2 from a `stvl` message: float32 x, y, z (world frame, metres) and `intensity` = the voxel's AGE in seconds
    (time since it was last marked; 0 = marked just now, stvl.decay_s = about to expire). Payload = zlib( float32 [x, y, z, age] x n )."""
    raw = zlib.decompress(payload) if payload else b""
    n = int(h["n"])
    if len(raw) != n * 16:
        raise ValueError(f"stvl payload {len(raw)} bytes != {n} points x 16")
    fields = [dict(name=name, offset=4 * i, datatype=POINTFIELD_FLOAT32, count=1) for i, name in enumerate(("x", "y", "z", "intensity"))]
    return dict(header=header(stamp, _rc(rc, "world_frame")), height=1, width=n, fields=fields, is_bigendian=False, point_step=16,
                row_step=16 * n, data=raw, is_dense=True)


_HEIGHT_STOPS = ((0.0, (0.10, 0.30, 0.90)), (0.5, (0.20, 0.80, 0.30)), (1.0, (0.95, 0.80, 0.20)))      # low blue -> mid green -> high yellow
LETHAL_RGB = (0.90, 0.10, 0.10)


def height_colours(z, z_min, z_max):
    """(N, 3) float colours for heights z (m): blue at z_min, green half way, yellow at z_max (clipped)."""
    t = np.clip((np.asarray(z, np.float64) - z_min) / max(z_max - z_min, 1e-6), 0.0, 1.0)
    out = np.zeros((len(t), 3))
    for (t0, c0), (t1, c1) in zip(_HEIGHT_STOPS[:-1], _HEIGHT_STOPS[1:]):
        m = (t >= t0) & (t <= t1)
        f = ((t[m] - t0) / (t1 - t0))[:, None]
        out[m] = np.array(c0) * (1 - f) + np.array(c1) * f
    return out


def terrain_to_marker(h, payload, stamp, rc=None):
    """visualization_msgs/Marker TRIANGLE_LIST of the elevation map: two triangles for each 2 x 2 block of measured cells, vertex z = the cell's
    height, per-vertex colour = height ramp (red where the traversability step called the cell lethal). Payload = zlib( float16 height, NaN =
    never measured | packed lethal bits ). The grid is thinned by `terrain_stride` and, if still over `terrain_max_triangles`, by more, so one
    message stays bounded. World frame, x / y of cell (i, j) = origin + (i + 0.5) res."""
    nx, ny = int(h["nx"]), int(h["ny"])
    raw = zlib.decompress(payload)
    n = nx * ny
    z = np.frombuffer(raw[:n * 2], np.float16).astype(np.float32).reshape(ny, nx)
    bits = raw[n * 2:]
    lethal = (np.unpackbits(np.frombuffer(bits, np.uint8))[:n].astype(bool).reshape(ny, nx) if len(bits) >= (n + 7) // 8 else np.zeros((ny, nx), bool))
    s = max(int(_rc(rc, "terrain_stride")), 1)
    cap = max(int(_rc(rc, "terrain_max_triangles")), 2)
    while 2 * max((ny // s) - 1, 0) * max((nx // s) - 1, 0) > cap:
        s += 1
    zs, ls = z[::s, ::s], lethal[::s, ::s]
    gy, gx = zs.shape
    ok = np.isfinite(zs)
    quad = ok[:-1, :-1] & ok[:-1, 1:] & ok[1:, :-1] & ok[1:, 1:] if gy > 1 and gx > 1 else np.zeros((0, 0), bool)
    pts, cols = [], []
    if quad.any():
        j, i = np.nonzero(quad)                                                 # j = row (y), i = column (x) of the block's lower-left cell
        order = ((0, 0), (0, 1), (1, 0), (0, 1), (1, 1), (1, 0))                # (row, column) offsets: two CCW triangles seen from +z
        jj = np.stack([j + dj for dj, _ in order], 1).ravel()
        ii = np.stack([i + di for _, di in order], 1).ravel()
        vz = zs[jj, ii]
        vx = float(h["ox"]) + (ii * s + 0.5) * float(h["res"])
        vy = float(h["oy"]) + (jj * s + 0.5) * float(h["res"])
        col = height_colours(vz, float(_rc(rc, "terrain_h_min_m")), float(_rc(rc, "terrain_h_max_m")))
        col[ls[jj, ii]] = LETHAL_RGB
        pts = [dict(x=float(a), y=float(b), z=float(c)) for a, b, c in zip(vx, vy, vz)]
        cols = [dict(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=1.0) for c in col]
    return _marker(stamp, _rc(rc, "world_frame"), "terrain", 0, MARKER_TRIANGLE_LIST, points=pts, colors=cols)


def obstacles_to_markers(h, stamp, rc=None):
    """visualization_msgs/MarkerArray of the confirmed obstacle landmarks: a cylinder of the landmark's radius (rocks and others orange,
    craters a flat blue disc, moving things red), a DELETEALL first so a landmark that disappeared leaves the display."""
    frame = _rc(rc, "world_frame")
    out = [_marker(stamp, frame, "obstacles", 0, MARKER_CYLINDER, action=MARKER_DELETEALL)]
    for i, o in enumerate(h.get("obstacles") or []):
        r = max(float(o.get("r", 0.1)), 0.02)
        if o.get("dyn"):
            height, color = float(_rc(rc, "obstacle_height_m")) * 3.0, rgba(0.9, 0.15, 0.15, 0.8)
        elif o.get("kind") == "crater":
            height, color = float(_rc(rc, "crater_height_m")), rgba(0.15, 0.25, 0.85, 0.7)
        else:
            height, color = float(_rc(rc, "obstacle_height_m")), rgba(0.95, 0.5, 0.1, 0.85)
        out.append(_marker(stamp, frame, "obstacles", i + 1, MARKER_CYLINDER, xyz=(float(o["x"]), float(o["y"]), height / 2.0),
                           scale=(2 * r, 2 * r, height), color=color))
    return dict(markers=out)


def path_to_nav_path(h, stamp, rc=None):
    """nav_msgs/Path from a `path` message ([[x, y], ...] world metres): each pose faces the next point (the last keeps the previous heading)."""
    pts = [(float(p[0]), float(p[1])) for p in (h.get("path") or [])]
    frame = _rc(rc, "world_frame")
    poses = []
    yaw = 0.0
    for k, (x, y) in enumerate(pts):
        if k + 1 < len(pts):
            yaw = math.atan2(pts[k + 1][1] - y, pts[k + 1][0] - x)
        poses.append(dict(header=header(stamp, frame), pose=dict(position=dict(x=x, y=y, z=0.0), orientation=dict(zip("xyzw", quat_from_yaw(yaw))))))
    return dict(header=header(stamp, frame), poses=poses)


def state_to_diagnostics(st, stamp, rc=None):
    """diagnostic_msgs/DiagnosticArray from the state channel: `caterpillar/mission` (ERROR on FAULT or e-stop, WARN while an RC / link problem
    holds the rover), `caterpillar/safety` (WARN while the supervisor limits the speed) and, when present, `caterpillar/map_layers` (stvl voxels,
    terrain cells). Levels are ints; node.coerce makes the `byte` field."""
    st = st or {}
    sf = st.get("safety") or {}
    mission = st.get("mission") or "?"
    lvl, msg = DIAG_OK, f"{mission}"
    if st.get("estop"):
        lvl, msg = DIAG_ERROR, "E-STOP latched"
    elif mission == "FAULT":
        lvl, msg = DIAG_ERROR, f"FAULT: {st.get('reason') or ''}".strip()
    elif st.get("manual"):
        lvl, msg = DIAG_WARN, "manual (RC) control"
    elif st.get("link") is False:
        lvl, msg = DIAG_WARN, "motor link down"

    def kv(**d):
        return [dict(key=k, value=str(v)) for k, v in d.items() if v is not None]

    status = [dict(level=lvl, name="caterpillar/mission", message=msg, hardware_id="caterpillar",
                   values=kv(mission=mission, reason=st.get("reason"), nav=st.get("nav"), step=st.get("step"), steps=st.get("steps"), stage=st.get("stage"),
                             estop=st.get("estop"), manual=st.get("manual"), link=st.get("link"), fps=st.get("fps"), control_dt_ms=st.get("control_dt_ms")))]
    limit = sf.get("limit") or ""
    status.append(dict(level=DIAG_WARN if limit else DIAG_OK, name="caterpillar/safety", message=limit or "no limit active", hardware_id="caterpillar",
                       values=kv(limit=limit, clearance=sf.get("clearance"), blocked=sf.get("blocked"), scale=sf.get("scale"))))
    sv, tr = st.get("stvl"), st.get("terrain")
    if sv or tr:
        status.append(dict(level=DIAG_OK, name="caterpillar/map_layers", message="stvl %s voxels, terrain %s cells" % ((sv or {}).get("voxels", "-"), (tr or {}).get("cells", "-")),
                           hardware_id="caterpillar", values=kv(stvl_voxels=(sv or {}).get("voxels"), stvl_decay_s=(sv or {}).get("decay_s"),
                                                                 stvl_ms=(sv or {}).get("ms_total"), terrain_cells=(tr or {}).get("cells"),
                                                                 terrain_lethal=(tr or {}).get("lethal"))))
    return dict(header=header(stamp, _rc(rc, "world_frame")), status=status)


def state_to_status_text(st, stamp, rc=None):
    """A TEXT_VIEW_FACING marker floating above the rover: mission state, navigator mode and the reason. None while there is no pose."""
    p = state_pose(st)
    if p is None:
        return None
    text = f"{st.get('mission', '?')} | {st.get('nav', '')}" + (f"\n{st['reason']}" if st.get("reason") else "") + ("\nE-STOP" if st.get("estop") else "")
    h = float(_rc(rc, "status_text_h_m"))
    return _marker(stamp, _rc(rc, "world_frame"), "status", 0, MARKER_TEXT_VIEW_FACING, xyz=(float(p["x"]), float(p["y"]), float(_rc(rc, "status_text_z_m"))),
                   scale=(h, h, h), color=rgba(1.0, 1.0, 1.0, 1.0), text=text)
