"""Camera mount (extrinsics) from a PATTERN of AprilTags at known positions: one PnP over all their corners.

Why: camera.pitch_deg / z_m / yaw_deg are typed in by hand and were never measured on the rover; object distances depend on the
pitch (3 deg off = 20-330 % error, CLAUDE.md) and a skewed camera drives the rover off to one side. A single tag at a known spot gives
the pose too, but its orientation is noisy (planar ambiguity); 4-9 tags spread over the image fix it to a fraction of a degree.

Frames: the pattern is written in the ROBOT frame (x forward from the robot origin, y left, z up, metres) for the rover standing
still, or in the WORLD frame together with the robot's true pose (the Webots lab). The camera frame is OpenCV's (x right, y down,
z forward). Results use the config conventions: camera.pitch_deg + = DOWN, camera.yaw_deg + = CCW (left).

A tag in the pattern: dict(id, x, y, z, normal_yaw [rad, direction the printed face looks], tilt_deg [0 = upright on a wall, 90 =
lying on the floor face up], size_m [black square edge]).
"""
import math

import numpy as np

# camera axes in the robot frame for a level camera looking forward: x_c -> -y_r, y_c -> -z_r, z_c -> +x_r
R0 = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def tag_corners(tag):
    """The 4 corners of the black square, in the order OpenCV ArUco / pupil_apriltags report them for an upright tag seen from the
    front: top-left, top-right, bottom-right, bottom-left (as the viewer sees them). (4, 3) array."""
    a, t = float(tag.get("normal_yaw", 0.0)), math.radians(float(tag.get("tilt_deg", 0.0)))
    h = float(tag["size_m"]) / 2.0
    nh = np.array([math.cos(a), math.sin(a), 0.0])
    up = -math.sin(t) * nh + math.cos(t) * np.array([0.0, 0.0, 1.0])       # the tag's "up" on its face
    right = np.array([-math.sin(a), math.cos(a), 0.0])                     # viewer's right when facing the tag (looking along -n)
    c = np.array([float(tag["x"]), float(tag["y"]), float(tag["z"])])
    return np.array([c - right * h + up * h, c + right * h + up * h, c + right * h - up * h, c - right * h - up * h])


def ypr_from_R(R_rc):
    """camera -> robot rotation -> (yaw, pitch + down, roll) radians, with R_rc = Rz(yaw) Ry(pitch) Rx(roll) R0."""
    M = R_rc @ R0.T
    yaw = math.atan2(M[1, 0], M[0, 0])
    pitch = math.asin(max(-1.0, min(1.0, -M[2, 0])))
    roll = math.atan2(M[2, 1], M[2, 2])
    return yaw, pitch, roll


def R_from_ypr(yaw, pitch, roll=0.0):
    cz, sz, cy, sy, cx, sx = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1.0]])
    Ry = np.array([[cy, 0, sy], [0, 1.0, 0], [-sy, 0, cy]])
    Rx = np.array([[1.0, 0, 0], [0, cx, -sx], [0, sx, cx]])
    return Rz @ Ry @ Rx @ R0


def project(pts_robot, mount, cam):
    """Robot-frame points -> pixels for a camera mount dict(x_m, y_m, z_m, pitch_deg, yaw_deg, roll_deg) (tests, synthetic data)."""
    import cv2
    R_rc = R_from_ypr(math.radians(mount.get("yaw_deg", 0.0)), math.radians(mount.get("pitch_deg", 0.0)), math.radians(mount.get("roll_deg", 0.0)))
    t_rc = np.array([mount["x_m"], mount["y_m"], mount["z_m"]])
    R_cr = R_rc.T
    rvec, _ = cv2.Rodrigues(R_cr)
    tvec = -R_cr @ t_rc
    px, _ = cv2.projectPoints(np.asarray(pts_robot, np.float64), rvec, tvec, cam.K, cam.dist if cam.distorted else None)
    return px.reshape(-1, 2)


def to_robot_frame(tags_world, robot_pose):
    """Pattern written in the world frame + the robot's pose (x, y, yaw) -> the same tags in the robot frame."""
    x0, y0, th = robot_pose
    c, s = math.cos(th), math.sin(th)
    out = []
    for t in tags_world:
        dx, dy = t["x"] - x0, t["y"] - y0
        out.append(dict(t, x=c * dx + s * dy, y=-s * dx + c * dy, normal_yaw=float(t.get("normal_yaw", 0.0)) - th))
    return out


def solve_mount(detections, pattern, cam, min_tags=2):
    """detections: {tag id: (4, 2) corner pixels, ArUco order}; pattern: [tag dicts] in the ROBOT frame; cam: vision.CameraModel.
    Returns dict(x_m, y_m, z_m, pitch_deg, yaw_deg, roll_deg, rms_px, tags, corner_order) or None. The corner order of the
    detector against the pattern (a texture can be mapped rotated) is found by trying the 4 cyclic shifts and keeping the best."""
    import cv2
    pat = {int(t["id"]): t for t in pattern}
    ids = [i for i in detections if i in pat]
    if len(ids) < min_tags:
        return None
    img = np.concatenate([np.asarray(detections[i], np.float64).reshape(4, 2) for i in ids])
    best = None
    dist = cam.dist if cam.distorted else None
    for shift in range(4):
        obj = np.concatenate([np.roll(tag_corners(pat[i]), -shift, axis=0) for i in ids])
        try:
            ok, rvec, tvec = cv2.solvePnP(obj, img, cam.K, dist, flags=cv2.SOLVEPNP_SQPNP)
            if not ok:
                continue
            rvec, tvec = cv2.solvePnPRefineLM(obj, img, cam.K, dist, rvec, tvec)
        except cv2.error:
            continue
        proj, _ = cv2.projectPoints(obj, rvec, tvec, cam.K, dist)
        rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
        if best is None or rms < best[0]:
            best = (rms, rvec, tvec, shift)
    if best is None:
        return None
    rms, rvec, tvec, shift = best
    R_cr, _ = cv2.Rodrigues(rvec)                 # robot -> camera
    R_rc = R_cr.T
    pos = -R_rc @ tvec.reshape(3)
    yaw, pitch, roll = ypr_from_R(R_rc)
    return dict(x_m=float(pos[0]), y_m=float(pos[1]), z_m=float(pos[2]), pitch_deg=math.degrees(pitch), yaw_deg=math.degrees(yaw),
                roll_deg=math.degrees(roll), rms_px=rms, tags=len(ids), corner_order=shift)


def solve_mount_multi(frames, pattern_fn, cam):
    """Average over several frames / robot poses: frames = [(detections, robot_pose)], pattern_fn(robot_pose) -> pattern in the robot
    frame. Returns the per-frame solutions and their median (robust to one bad frame)."""
    sols = [s for s in (solve_mount(d, pattern_fn(p), cam) for d, p in frames) if s is not None]
    if not sols:
        return None, []
    med = {k: float(np.median([s[k] for s in sols])) for k in ("x_m", "y_m", "z_m", "pitch_deg", "yaw_deg", "roll_deg", "rms_px")}
    med["frames"] = len(sols)
    med["spread_deg"] = float(np.ptp([s["pitch_deg"] for s in sols])) if len(sols) > 1 else 0.0
    return med, sols


def pattern_tags(spec):
    """calib_pattern (robot.yaml) -> [tag dicts] in the robot frame. Two forms:
      tags: [{id, x, y, z, normal_yaw_deg (default 180 = facing the rover), tilt_deg, size_m}]           every tag measured on its own
      board: {distance_m, lateral_m (left +), size_m, tilt_deg, tags: [[id, right_m, height_m], ...]}     a flat board square to the rover:
             right_m = to the RIGHT on the board as the rover sees it (from the rover's centre line + lateral), height_m = tag centre above floor
    """
    out = []
    size = float(spec.get("size_m", 0.16))
    for t in spec.get("tags") or []:
        out.append(dict(id=int(t["id"]), x=float(t["x"]), y=float(t["y"]), z=float(t["z"]), size_m=float(t.get("size_m", size)),
                        normal_yaw=math.radians(float(t.get("normal_yaw_deg", 180.0))), tilt_deg=float(t.get("tilt_deg", 0.0))))
    b = spec.get("board")
    if b:
        bs = float(b.get("size_m", size))
        for tid, right, h in b["tags"]:
            out.append(dict(id=int(tid), x=float(b["distance_m"]), y=float(b.get("lateral_m", 0.0)) - float(right), z=float(h), size_m=bs,
                            normal_yaw=math.pi, tilt_deg=float(b.get("tilt_deg", 0.0))))
    return out
