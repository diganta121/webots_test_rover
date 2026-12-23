"""Automatic check, the decision part: what the rover was TOLD against what its sensors SAW while it stood still, turned a little left and right
and drove 0.3 m forward. Pure functions (no app, no hardware); the driving, asking and repeating is autocheck_run.py.

Reason (2026-12-22): left and right were mixed up on the real rover, the IMU was silent, two encoders were dead, and nothing said so.

The judge of all motion is an AprilTag that does not move: a mirrored picture cannot decode one, an upside-down one is noticed, so "the tag moved to
the right" needs no setting that could itself be wrong. The rest of the picture must agree. A cause that the data cannot tell from another one gets
the state "unknown" with both causes named, and no proposal."""
import math

import numpy as np

from .mathutil import wrap

OK, WRONG, WARNING, UNKNOWN, OFF = "ok", "wrong", "warning", "unknown", "off"
WORDS = {OK: "right", WRONG: "WRONG", WARNING: "CHECK", UNKNOWN: "not measured", OFF: "off"}
WHEELS = ("front-left", "front-right", "rear-left", "rear-right")
LEFT = (0, 2)

# every key can be overridden in an `autocheck:` section of the config
DEFAULTS = dict(
    still_s=3.0, rest_s=0.7, settle_s=0.45,
    turn_deg=10.0, turn_rate=0.3, turn_max_s=3.5, turn_lead_deg=2.5,
    forward_m=0.30, forward_mps=0.10, forward_max_s=7.0, forward_lead_m=0.03, keep_from_tag_m=0.9,
    wrong_turn_deg=4.0, wrong_move_m=0.04, tag_lost_s=0.5,             # a motion that goes the wrong way is stopped here
    tag_min_m=1.2, tag_max_m=4.0, tag_max_bearing_deg=12.0,
    min_turn_deg=3.0, min_move_m=0.03,                                 # less than this is "did not move"
    min_ruler_m=0.15,                                                  # a distance shorter than this measures no scale
    far_pitch_deg=6.0, far_height_m=0.12,                              # the floor alone may correct the camera only this far
    pitch_tol_deg=2.0, height_tol_m=0.045, pitch_range=(-35.0, 60.0), height_range=(0.08, 1.5), floor_rms_m=0.02, floor_spread_deg=1.0,
    yaw_tol_deg=4.0, tag_size_tol=0.08, scale_tol=0.15, vo_tol=0.25, focal_tol=0.15, hfov_range_deg=(35.0, 110.0),
    lidar_yaw_tol_deg=5.0, gyro_bias_rad_s=0.02, cpr_range=(50.0, 200000.0), arena_tol_m=0.08, arena_tol_rel=0.04,
    max_rounds=2)


def limits(cfg):
    return dict(DEFAULTS, **(cfg.get("autocheck") or {}))


# ============================================================================= measuring
class PictureMotion:
    """Adds up the motion between pictures: deg = rotation of the rover (+ = left), zoom = log growth of the scene (+ = forward)."""

    def __init__(self, hfov_rad):
        self.hfov, self.prev = float(hfov_rad), None
        self.deg = self.zoom = 0.0
        self.pairs = self.lost = 0

    def add(self, img):
        import cv2
        if img is None:
            return
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        g = cv2.resize(g, (320, max(60, int(round(320.0 * g.shape[0] / g.shape[1])))), interpolation=cv2.INTER_AREA)
        prev, self.prev = self.prev, g
        if prev is None or prev.shape != g.shape:
            return
        M = self._pair(cv2, prev, g)
        if M is None:
            self.lost += 1
            return
        f = 160.0 / math.tan(self.hfov / 2.0)
        self.deg += math.degrees(math.atan2(float(M[0, 2]), f))
        self.zoom += math.log(max(1e-3, math.hypot(M[0, 0], M[1, 0])))
        self.pairs += 1

    @staticmethod
    def _pair(cv2, prev, g):
        p0 = cv2.goodFeaturesToTrack(prev, 150, 0.01, 8)
        if p0 is None or len(p0) < 12:
            return None
        p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, winSize=(25, 25), maxLevel=4)
        k = st[:, 0] == 1
        if k.sum() < 12:
            return None
        mid = np.array([g.shape[1] / 2.0, g.shape[0] / 2.0], np.float32)
        M, inl = cv2.estimateAffinePartial2D(p0[k].reshape(-1, 2) - mid, p1[k].reshape(-1, 2) - mid, ransacReprojThreshold=1.5)
        return None if M is None or inl.mean() < 0.4 else M


def scan_motion(a, b, turn_deg=0.0, iters=40):
    """Motion of the rover between two LiDAR scans (robot frame, (N, 2) m): (forward, left, deg), or None. turn_deg = first guess."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    if len(a) < 30 or len(b) < 30:
        return None
    a, b = a[:: max(1, len(a) // 400)], b[:: max(1, len(b) // 400)]
    th, t = math.radians(turn_deg), np.zeros(2)
    err = math.inf
    for _ in range(iters):
        c, s = math.cos(th), math.sin(th)
        q = b @ np.array([[c, s], [-s, c]]) + t                      # points of b in the frame of a
        D = np.hypot(q[:, None, 0] - a[None, :, 0], q[:, None, 1] - a[None, :, 1])
        j, d = D.argmin(1), D.min(1)
        keep = d <= max(0.03, np.percentile(d, 75))
        P, Q = b[keep], a[j[keep]]
        pm, qm = P.mean(0), Q.mean(0)
        H = (P - pm).T @ (Q - qm)
        th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        c, s = math.cos(th), math.sin(th)
        t = qm - pm @ np.array([[c, s], [-s, c]])
        e = float(d[keep].mean())
        if abs(err - e) < 1e-6:
            break
        err = e
    return (float(t[0]), float(t[1]), math.degrees(th)) if err < 0.04 else None


def tag_xy(cam_xyz, cc):
    """Tag in the robot frame (forward, left) from its place in the camera frame, with the camera settings cc."""
    x, y, z = cam_xyz
    th, yo = math.radians(float(cc.get("pitch_deg", 0.0))), math.radians(float(cc.get("yaw_deg", 0.0)))
    f, l_ = z * math.cos(th) - y * math.sin(th), -x
    return (math.cos(yo) * f - math.sin(yo) * l_ + float(cc["x_m"]), math.sin(yo) * f + math.cos(yo) * l_ + float(cc["y_m"]))


def upright(corners):
    """True when the tag stands upright in the picture (corner order top-left, top-right, bottom-right, bottom-left)."""
    c = np.asarray(corners, float).reshape(4, 2)
    return bool((c[2:, 1].mean() - c[:2, 1].mean()) > abs(c[2:, 0].mean() - c[:2, 0].mean()))


def on_its_head(corners):
    """True when it is turned by half a turn. That alone says nothing about the camera: OpenCV's own pictures of tag36h11 and the ones of this project
    (aprilTags/) are half a turn apart, so a tag may hang either way (Webots 2026-12-23: every healthy rover was refused)."""
    return upright(np.asarray(corners, float).reshape(4, 2)[[2, 3, 0, 1]])


def camera_axis(p0, p1, turn_deg, x_m):
    """Angle of the camera against the straight line the rover drove, from the same tag before (p0) and after (p1), camera frame, m.
    -> (pitch deg, + = down; yaw deg, + = left). The tag size cancels out. turn_deg = how far the rover turned on the way (+ = left)."""
    a = math.radians(turn_deg)
    c, s = math.cos(a), math.sin(a)
    x1, y1, z1 = p1
    q = np.array([c * x1 - s * z1, y1, s * x1 + c * z1])              # p1 seen from the first heading (camera x = right)
    m = np.asarray(p0, float) - q
    m[0] += x_m * s                                                    # the camera sits x_m ahead of the turning centre
    if m[2] < 0:
        m = -m                                                         # it drove backwards: the axis is the same
    return math.degrees(math.atan2(-m[1], m[2])), math.degrees(math.atan2(m[0], m[2]))


# ============================================================================= the wiring of two sides
_BODY = {"F": (1, 1), "B": (-1, -1), "L": (-1, 1), "R": (1, -1)}        # what (left side, right side) do in each motion


def _mixer(h):
    """Slots (left, right) = M @ (left, right) wanted, for the settings h (autonomy/mixer.py without the speeds)."""
    M = np.eye(2)
    if h.get("invert_forward"):
        M = np.array([[0, -1], [-1, 0]]) @ M
    if h.get("invert_turn"):
        M = np.array([[0, 1], [1, 0]]) @ M
    return M


def _slots(swap, il, ir):
    P = np.array([[0, 1], [1, 0]]) if swap else np.eye(2)
    return np.diag([-1 if il else 1, -1 if ir else 1]) @ P


def solve_wiring(turn_left, forward, h):
    """The rover was told 'turn left' and did `turn_left`, told 'forward' and did `forward` (F B L R). -> (settings to change, in words), or
    None when no wiring of two sides explains it. The two answers tell all eight wirings apart."""
    E = np.array([_BODY[turn_left], _BODY[forward]], float).T @ np.linalg.inv(np.array([[-1, 1], [1, 1]], float))
    if not np.allclose(np.abs(E).sum(0), 1) or not np.allclose(np.abs(E).sum(1), 1):
        return None
    if np.allclose(E, np.eye(2)):
        return {}, ""
    simple = {("R", "F"): (("invert_turn",), "left and right are mixed up"),
              ("L", "B"): (("invert_forward",), "forward and backward are mixed up"),
              ("R", "B"): (("invert_turn", "invert_forward"), "both sides run backwards")}.get((turn_left, forward))
    if simple:
        return {f"hardware.{k}": not bool(h.get(k, False)) for k in simple[0]}, simple[1]
    M = _mixer(h)
    now = _slots(h.get("swap_sides"), h.get("invert_left"), h.get("invert_right")) @ M
    want = now @ np.linalg.inv(E) @ np.linalg.inv(M)                    # the slot matrix that gives the wanted motion with invert_turn / _forward as they are
    for swap in (False, True):
        for il in (False, True):
            for ir in (False, True):
                if np.allclose(_slots(swap, il, ir), want):
                    new = dict(swap_sides=swap, invert_left=il, invert_right=ir)
                    side = "left" if min(E[0], key=lambda x: -abs(x)) < 0 else "right"
                    txt = f"the {side} side runs backwards" + (" and the sides are mixed up" if abs(E[0, 1]) > 0.5 else "")
                    return {f"hardware.{k}": v for k, v in new.items() if v != bool(h.get(k, False))}, txt
    return None


# ============================================================================= verdicts
def _v(name, state, text, fixes=None):
    return dict(name=name, state=state, text=text, fixes=dict(fixes or {}))


def veers(mv):
    """True = it drives, only not straight: both sides run the same way, the weaker one at least 0.4 x the stronger (sides 0.3 m from the middle).
    With wrong wiring or a dead side the weaker one stands still or runs backwards."""
    return abs(math.radians(mv["turn"])) * 0.3 <= 0.43 * abs(mv["move"])


def response(mv, lim):
    """What the rover really did in this motion: F B L R, '0' = nothing, '' = not clear (mv['unclear'] says why)."""
    if not mv or mv.get("turn") is None or mv.get("move") is None:
        return ""
    a, d = abs(mv["turn"]) / lim["min_turn_deg"], abs(mv["move"]) / lim["min_move_m"]
    if a < 1.0 and d < 1.0:
        return "0"
    if d >= 1.0 and veers(mv):
        return "F" if mv["move"] > 0 else "B"
    if max(a, d) < 1.7 * min(a, d):
        return ""
    return ("L" if mv["turn"] > 0 else "R") if a > d else ("F" if mv["move"] > 0 else "B")


def _picture_agrees(mv, lim):
    """The whole picture must have moved like the tag did; someone who carries the tag, or walks by, breaks that."""
    if mv.get("pic_pairs", 0) < 3:
        return True, "tag only"
    t, p = mv["turn"], mv["pic_deg"]
    if abs(t) >= lim["min_turn_deg"] and (t * p < 0 or abs(t - p) > 2.5 + 0.5 * abs(t)):
        return False, f"the tag says {t:+.0f} deg, the rest of the picture {p:+.0f} deg"
    if abs(mv["move"]) >= 0.1 and mv["move"] * mv.get("pic_zoom", 0.0) < 0 and abs(mv["pic_zoom"]) > 0.03:
        return False, "the tag and the rest of the picture disagree about forward and backward"
    return True, ""


def judge(m, cur, lim=None):
    """m: dict(rest=..., left=move|None, right=move|None, forward=move|None, arena=...), see autocheck_run.Measure. cur: the settings now.
    -> list of verdicts dict(name, state, text, fixes)."""
    lim = lim or DEFAULTS
    out = []
    rest = m["rest"]
    out += _links(rest, cur)
    L, R, F = m.get("left"), m.get("right"), m.get("forward")
    good, motor = _motors(m, cur, lim)
    out += motor
    trust = [mv for mv in (L, R, F) if mv and mv.get("turn") is not None and _picture_agrees(mv, lim)[0]]
    turns = [mv for mv in trust if abs(mv["turn"]) >= lim["min_turn_deg"] and response(mv, lim) in ("L", "R")]
    drive = F if (F in trust and response(F, lim) in ("F", "B")) else None
    ang, floor_ok = _camera_mount(rest, drive, cur, lim)
    out += ang
    size, size_ok = _tag_size(rest, cur, lim)
    rulers = _rulers(drive, size_ok, floor_ok, lim)
    imu, imu_ok = _imu(rest, turns, cur, lim)
    out += imu
    why = "" if good else "first correct the motors: the motion was stopped too early to measure this"
    out += _encoders(turns, drive, rulers, cur, lim, why)
    out += _camera_yaw(drive, imu_ok, cur, lim)
    out += _focal(turns, imu_ok, cur, lim)
    out += size
    out += _vo(turns, drive, rulers, cur, lim, floor_ok, why)
    out += _lidar(turns, drive, rulers, cur, lim, why)
    out += _speed(drive, rulers, cur, lim)
    if drive and abs(drive["turn"]) > 25.0 * abs(drive["move"]) + 3.0:
        out.append(_v("Straight line", WARNING, f"told to drive straight it turned {drive['turn']:+.0f} deg in {drive['move']:.2f} m: one side is stronger, or slips. The auto-tuner ('straight') measures hardware.trim_right"))
    arena = _arena(m.get("arena"), cur, lim)
    if size_ok is False and arena[0]["state"] == WRONG:                  # a wrong tag size stretches every distance between tags
        arena = [_v("Tag positions", UNKNOWN, "first settle the tag size: it changes every distance between tags")]
    out += arena
    return out


def _links(rest, cur):
    bad = []
    for name, on, hz, low, todo in (("camera", True, rest.get("cam_hz"), 5.0, "camera cable / USB port"),
                                    ("depth camera", cur["depth_on"], rest.get("depth_hz"), 2.0, "camera cable, USB 3 port"),
                                    ("LiDAR", cur["lidar_on"], rest.get("lidar_hz"), 3.0, "LiDAR cable and power")):
        if on and (hz or 0.0) < low:
            bad.append(f"{name} {'sends nothing' if not hz else f'only {hz:.0f} per second'} ({todo})")
    if bad:
        return [_v("Connections", WRONG, "; ".join(bad))]
    return [_v("Connections", OK, "data arrives from every sensor that is switched on (the IMU and the encoders have their own lines)")]


def _motors(m, cur, lim):
    """-> (good enough to judge the other sensors, verdicts)."""
    L, R, F = m.get("left"), m.get("right"), m.get("forward")
    name = "Motor directions"
    if m.get("no_motion"):
        return False, [_v(name, UNKNOWN, m["no_motion"])]
    if not (L and R and F):
        return False, [_v(name, UNKNOWN, "the motion was not finished")]
    for mv, what in ((L, "turn left"), (R, "turn right"), (F, "forward")):
        if mv.get("turn") is None:
            return False, [_v(name, UNKNOWN, f"'{what}': the tag was lost ({mv.get('stop') or 'not in view'}): put it 1.5-3 m straight ahead and repeat")]
        ok, why = _picture_agrees(mv, lim)
        if not ok:
            return False, [_v(name, UNKNOWN, f"'{what}': {why}. The tag or something in the picture was moved: nobody in view, then repeat")]
    r = [response(mv, lim) for mv in (L, R, F)]
    nums = (f"told left: {L['turn']:+.0f} deg, {100 * L['move']:+.0f} cm; told right: {R['turn']:+.0f} deg, {100 * R['move']:+.0f} cm; "
            f"told forward: {F['turn']:+.0f} deg, {100 * F['move']:+.0f} cm")
    held = next((mv["blocked"] for mv in (L, R, F) if mv.get("blocked")), "")
    if "0" in r:
        if held:
            return False, [_v(name, UNKNOWN, f"the safety system held the rover ({held}): 1 m of free floor all round, then repeat ({nums})")]
        turned = any(mv.get("enc") is not None and np.max(np.abs(mv["enc"])) > cur["enc_min"] for mv in (L, R, F))
        txt = ("the wheels turned but the rover did not: wheels raised, slipping or stuck" if turned else
               "told to move and it did not: motor power, E-stop chain, a stuck wheel, or the PWM is too low (hardware.pwm_min, search.turn_pwm). The data cannot tell these apart")
        return False, [_v(name, WRONG, f"{txt} ({nums})")]
    if "" in r:
        return False, [_v(name, UNKNOWN, f"it turned and drove at the same time, so the directions are not clear: one side weak or blocked? ({nums})")]
    if r[1] != {"L": "R", "R": "L", "F": "B", "B": "F"}[r[0]]:
        return False, [_v(name, UNKNOWN, f"left and right gave the same motion: a side does not follow its command ({nums})")]
    sol = solve_wiring(r[0], r[2], cur["hw"])
    if sol is None:
        return False, [_v(name, UNKNOWN, f"no wiring of two sides explains this: a side does not follow its command ({nums})")]
    fixes, txt = sol
    if fixes:
        return r[2] in "FB", [_v(name, WRONG, f"{txt} ({nums})", fixes)]
    return True, [_v(name, OK, f"left is left, right is right, forward is forward ({nums})")]


def _camera_mount(rest, drive, cur, lim):
    """Angle and height of the camera(s): the floor in the depth picture; the way the tag came nearer must not contradict it."""
    fits = rest.get("floor") or []
    axis = drive.get("axis") if drive and abs(drive["move"]) >= lim["min_ruler_m"] else None      # (pitch, yaw, sigma)
    good = [f for f in fits if f["rms"] <= lim["floor_rms_m"] and lim["pitch_range"][0] <= f["pitch_deg"] <= lim["pitch_range"][1]
            and lim["height_range"][0] <= f["z_m"] <= lim["height_range"][1]]
    out = []
    floor = None
    if cur["depth_on"]:
        if len(good) < 3:
            out.append(_v("Depth camera", UNKNOWN, f"no floor in the depth picture ({len(good)} of {len(fits)} pictures usable): it must see free flat floor 0.5-3 m ahead"))
        else:
            z, p = float(np.median([f["z_m"] for f in good])), float(np.median([f["pitch_deg"] for f in good]))
            spread = float(np.std([f["pitch_deg"] for f in good]))
            if spread > lim["floor_spread_deg"] or np.std([f["z_m"] for f in good]) > 0.03:
                out.append(_v("Depth camera", UNKNOWN, f"the floor angle scatters by {spread:.1f} deg: uneven floor, or something stands on it"))
            else:
                floor = (z, p)
    if floor:
        z, p = floor
        if axis and axis[2] <= 1.5 and abs(axis[0] - p) > max(4.0, 3.0 * axis[2]) and cur["one_camera"]:
            out.append(_v("Depth camera", UNKNOWN, f"the floor says the camera points {p:+.1f} deg, the way the tag came nearer says {axis[0]:+.1f} deg: a ramp, a table top or a tag that "
                                                   "moved. The data cannot tell which: free flat floor, then repeat"))
            return out, False
        if (abs(p - cur["depth_pitch"]) > lim["far_pitch_deg"] or abs(z - cur["depth_z"]) > lim["far_height_m"]) and not (axis and axis[2] <= 1.5):
            # Webots, 2026-12-23: a rock in front was fitted as a floor at 39 deg / 0.52 m (true 12 / 0.60), and the second run "proved" it with the same rock
            out.append(_v("Depth camera", UNKNOWN, f"the floor says {z:.2f} m high, {p:+.1f} deg, the setting {cur['depth_z']:.2f} m, {cur['depth_pitch']:+.1f} deg: that far apart, a second proof is "
                                                   "needed (the drive towards the tag). Is something in front of the rover? Free flat floor and a tag 1.5-3 m ahead, then repeat; or measure it with a ruler"))
            return out, False
        fx = {}
        if abs(p - cur["depth_pitch"]) > lim["pitch_tol_deg"]:
            fx["depth.pitch_deg"] = round(p, 1)
        if abs(z - cur["depth_z"]) > lim["height_tol_m"]:
            fx["depth.z_m"] = round(z, 3)
        out.append(_v("Depth camera", WRONG if fx else OK, f"the floor says {z:.2f} m high, {p:+.1f} deg (+ = down); set: {cur['depth_z']:.2f} m, {cur['depth_pitch']:+.1f} deg", fx))
    if floor and cur["one_camera"]:                                      # colour and depth are one device
        z, p = floor
        fx = {}
        if abs(p - cur["cam_pitch"]) > lim["pitch_tol_deg"]:
            fx["camera.pitch_deg"] = round(p, 1)
        if abs(z - cur["cam_z"]) > lim["height_tol_m"]:
            fx["camera.z_m"] = round(z, 3)
        also = f"; the drive says {axis[0]:+.1f} deg" if axis else ""
        out.append(_v("Camera angle", WRONG if fx else OK, f"same device as the depth camera: {z:.2f} m, {p:+.1f} deg{also}; set: {cur['cam_z']:.2f} m, {cur['cam_pitch']:+.1f} deg", fx))
        return out, not fx
    if axis and axis[2] <= 1.5:
        p = axis[0]
        tol = max(4.0, 3.0 * axis[2])
        fx = {"camera.pitch_deg": round(p, 1)} if abs(p - cur["cam_pitch"]) > tol else {}
        if cur["depth_on"] and cur["one_camera"] and abs(p - cur["depth_pitch"]) > tol:       # one device: the depth camera points the same way
            fx["depth.pitch_deg"] = round(p, 1)
        bad = bool(fx)
        plausible = lim["pitch_range"][0] <= p <= lim["pitch_range"][1]
        out.append(_v("Camera angle", (WRONG if plausible else UNKNOWN) if bad else OK, f"the way the tag came nearer says {p:+.1f} deg (+ = down, +-{max(1.0, axis[2]):.0f}); set: {cur['cam_pitch']:+.1f} deg",
                      fx if plausible else {}))
        return out, not bad
    out.append(_v("Camera angle", UNKNOWN, "needs the floor in the depth picture, or 0.15 m driven towards the tag"))
    return out, False


def _tag_size(rest, cur, lim):
    """-> (verdicts, True = the tag is a good ruler | False = not | None = nobody checked). Never proposes: the real tag is measured with a ruler."""
    r = rest.get("tag_ratio")
    if not cur["depth_on"]:
        return [_v("Tag size", UNKNOWN, "needs the depth camera")], None
    if r is None:
        return [_v("Tag size", UNKNOWN, "no depth on the tag surface")], None
    k = f"the tag looks {100 * (r - 1):+.0f} % farther away than the depth camera measures"
    if abs(r - 1.0) <= lim["tag_size_tol"]:
        return [_v("Tag size", OK, f"{cur['tag_size']:.3f} m set; {k}")], True
    return [_v("Tag size", WARNING, f"{k}. The printed size (set: {cur['tag_size']:.3f} m), the focal length or the depth scale: the data cannot tell which. Measure the black square "
                                    "with a ruler; nothing is changed by itself")], False


def _rulers(drive, size_ok, floor_ok, lim):
    """Independent measurements of the distance driven forward: {name: m}."""
    out = {}
    if not drive:
        return out
    if size_ok is not False:
        out["tag"] = abs(drive["move"])
    if drive.get("move_depth") is not None:
        out["depth camera"] = abs(drive["move_depth"])
    if drive.get("lidar"):
        out["LiDAR"] = math.hypot(*drive["lidar"][:2])
    if floor_ok and drive.get("vo"):
        out["visual odometry"] = abs(drive["vo"][0])
    return {k: v for k, v in out.items() if v >= lim["min_ruler_m"]}


def _agreed(rulers, skip=()):
    """(distance, 'who says so') when two rulers agree within 12 %, else None."""
    r = [(v, k) for k, v in rulers.items() if k not in skip]
    best = None
    for i in range(len(r)):
        for j in range(i + 1, len(r)):
            if abs(r[i][0] - r[j][0]) <= 0.12 * max(r[i][0], r[j][0]):
                d = abs(r[i][0] - r[j][0])
                if best is None or d < best[0]:
                    best = (d, 0.5 * (r[i][0] + r[j][0]), f"{r[i][1]} and {r[j][1]}")
    return None if best is None else best[1:]


def _imu(rest, turns, cur, lim):
    if not cur["imu_on"]:
        return [_v("IMU", OFF, "switched off")], False
    if not rest.get("imu_hz"):
        return [_v("IMU", WRONG, "no data at all. RealSense: udev rule / USB 3 port; BNO board: cable. A zone mission will not start without it")], False
    head = f"{rest['imu_hz']:.0f} samples/s"
    up = rest.get("imu_up")                                             # share of gravity along the robot's up axis, 1 = level
    if up is not None and up < 0.94:
        return [_v("IMU", WRONG, f"{head}, but gravity is {math.degrees(math.acos(max(-1.0, min(1.0, up)))):.0f} deg away from 'up': the IMU is mounted differently from imu.mount_matrix "
                                 "(or the rover stands on a slope). Run the step 'IMU mounting' on flat floor")], False
    bias = rest.get("gyro_bias")
    h = [(mv["imu"], mv["turn"]) for mv in turns if mv.get("imu") is not None]
    g = [(mv["gyro"], mv["turn"]) for mv in turns if mv.get("gyro") is not None]
    if not h:
        txt = "sends data but no valid heading (calibration flags too low?)" if turns else "data arrives; the direction needs the turns"
        return [_v("IMU", WRONG if turns else UNKNOWN, f"{head}: {txt}")], False
    k = sum(a * (1 if b > 0 else -1) for a, b in h) / sum(abs(b) for _, b in h)
    kg = sum(a * (1 if b > 0 else -1) for a, b in g) / sum(abs(b) for _, b in g) if g else None
    gt = "" if kg is None else f", gyro {kg:.2f} x"
    if abs(k) < 0.2:
        return [_v("IMU", WRONG, f"{head}: the rover turned and the heading did not (heading {k:.2f} x the real turn{gt}): frozen, or mounted on its side")], False
    if len(h) >= 2 and all(a * b < 0 for a, b in h):
        if kg is not None and kg < -0.2:
            return [_v("IMU", WRONG, f"heading and gyro both run the wrong way round ({k:.2f} x{gt}) although gravity is right: the driver or firmware mirrors the data; no setting repairs "
                                     "that")], False
        if not 0.6 < abs(k) < 1.6:
            return [_v("IMU", WRONG, f"the heading runs the wrong way round and has the wrong size ({k:.2f} x{gt}): two faults at once, run 'Turn direction and size'")], False
        return [_v("IMU", WRONG, f"the heading runs the wrong way round ({k:.2f} x the real turn{gt})", {"imu.yaw_sign": -float(cur["yaw_sign"])})], False
    if any(a * b < 0 for a, b in h):
        return [_v("IMU", UNKNOWN, f"the heading followed one turn and ran against the other ({k:.2f} x): repeat")], False
    if not 0.8 < k < 1.25:
        return [_v("IMU", WARNING, f"the heading turns the right way but {k:.2f} x as far as the tag shows{gt}: imu.yaw_scale or the camera focal length. The data cannot tell which; run "
                                   "'Turn direction and size'")], False
    if kg is not None and not 0.7 < kg < 1.4:
        for unit, f in (("deg/s", math.pi / 180.0), ("a gyro scale that is not needed", 180.0 / math.pi)):
            if 0.8 < kg * f < 1.25:
                return [_v("IMU", WRONG, f"the heading is right, the gyro reads {kg:.3g} x the real turn: {unit}", {"imu.gyro_scale": round(cur["gyro_scale"] * f, 6)})], False
        return [_v("IMU", WRONG, f"the heading is right, the gyro reads {kg:.2f} x the real turn: run 'Gyro units'")], False
    if kg is not None and abs(kg / k - 1.0) > 0.12:                      # against the heading, not the tag: free of the focal length
        return [_v("IMU", WARNING, f"the heading is right ({k:.2f} x the real turn), the gyro reads {kg / k:.2f} x the heading: run 'Gyro units'")], True
    if bias is not None and abs(bias) > lim["gyro_bias_rad_s"]:
        return [_v("IMU", WARNING, f"the gyro reads {math.degrees(bias):+.1f} deg/s while the rover stands still: let it warm up, do not touch it, run 'IMU drift'")], False
    return [_v("IMU", OK, f"{head}, heading {k:.2f} x the real turn{gt}, right way round"
                          + ("" if bias is None else f", {math.degrees(bias):+.2f} deg/s at rest"))], True


def _encoders(turns, drive, rulers, cur, lim, why):
    if not cur["enc_on"]:
        return [_v("Encoders", OFF, "switched off")]
    moves = [mv for mv in turns + ([drive] if drive else []) if mv.get("enc") is not None]
    if not moves:
        return [_v("Encoders", UNKNOWN if (why or not (turns or drive)) else WRONG,
                   why or ("needs the motion" if not (turns or drive) else "no encoder data from the motor board: firmware v2, cable"))]
    if not drive or not turns:
        return [_v("Encoders", UNKNOWN, why or "needs a turn and the forward drive")]
    way = 1.0 if drive["move"] > 0 else -1.0
    sgn = np.array([-1.0 if (cur["enc_raw"] and i) else 1.0 for i in cur["enc_invert"]])
    f = np.asarray(drive["enc"], float) * way                          # counts as they come, for REAL forward motion
    most = np.max([np.abs(mv["enc"]) for mv in moves], axis=0)
    live = most >= max(cur["enc_min"], 0.15 * float(np.max(most)))
    if not live.any():
        return [_v("Encoders", WRONG, "the rover moved and all four wheels read 0: power or ground of the encoders")]
    out, fixes = [], {}
    dead = [WHEELS[i] for i in range(4) if not live[i]]
    # side: in a REAL left turn the left wheels run backwards against the forward direction
    side = []
    for i in range(4):
        s = sum(math.copysign(1.0, mv["turn"]) * float(mv["enc"][i]) * (1.0 if f[i] >= 0 else -1.0) for mv in turns)
        side.append(None if not live[i] or abs(f[i]) < cur["enc_min"] else ("left" if s < 0 else "right"))
    crossed = [i for i in range(4) if side[i] and side[i] != ("left" if i in LEFT else "right")]
    known = [i for i in range(4) if side[i]]
    want = list(cur["enc_invert"])
    src = list(range(4))
    txt = []
    if dead:
        txt.append(f"no counts from {', '.join(dead)}: plug, wire or power")
    if crossed and len(crossed) == len(known) and len(known) >= 2:
        txt.append("left and right encoders are mixed up")
        fixes["encoders.swap_sides"] = not cur["enc_swap"]
        src = [1, 0, 3, 2]
    elif crossed:
        txt.append(f"{', '.join(WHEELS[i] for i in crossed)} counts like a wheel of the other side: a crossed plug; no setting repairs that")
    back = []
    for i in range(4):
        j = src[i]
        if live[j] and abs(f[j]) >= cur["enc_min"]:
            inv = bool(f[j] < 0) if cur["enc_raw"] else bool(cur["enc_invert"][i]) != bool(f[j] < 0)
            if inv != bool(want[i]):
                back.append(WHEELS[i])
                want[i] = inv
    if back:
        txt.append(f"counts the wrong way: {', '.join(back)}")
        fixes["encoders.invert"] = [bool(x) for x in want]
    fwd = f * sgn
    counts = ", ".join(f"{x:.0f}" if cur["enc_raw"] else f"{x:.1f}" for x in fwd)
    out.append(_v("Encoders", WRONG if txt else OK, ("; ".join(txt) or "all four count, on the right side, in the right direction") + f" (forward: {counts})", fixes))
    # ---- scale
    n = float(np.median(np.abs(f[live])))
    if not cur["enc_raw"]:
        cpr = None
    else:
        cpr = cur["cpr"]
    ref = _agreed(rulers)
    if ref is None:
        d = next(iter(rulers.values()), None)
        rough = "" if d is None or not cur["enc_raw"] else f" (about {n / d * 2 * math.pi * cur['wheel_r']:.0f} counts per turn by the tag alone)"
        out.append(_v("Encoder scale", UNKNOWN, ("fewer than two rulers agree on the distance" if d else "too little distance") + f"{rough}; turn one wheel by hand (step 'Wheel encoders')"))
        return out
    d, who = ref
    if cur["enc_raw"] and not cpr:
        new = n / d * 2 * math.pi * cur["wheel_r"]
        ok = lim["cpr_range"][0] <= new <= lim["cpr_range"][1]
        out.append(_v("Encoder scale", WRONG, f"encoders.counts_per_rev is not set; {who} say {d:.2f} m, that is about {new:.0f} counts per wheel turn (+-10 %, slip included)",
                      {"encoders.counts_per_rev": round(new)} if ok and not dead and not crossed else {}))
        return out
    e = (n / cpr * 2 * math.pi if cur["enc_raw"] else n) * cur["wheel_r"]
    k = e / d
    if abs(k - 1.0) <= lim["scale_tol"]:
        out.append(_v("Encoder scale", OK, f"wheels {e:.2f} m, {who} {d:.2f} m"))
        return out
    new = (cpr or 0.0) * k
    fx = {"encoders.counts_per_rev": round(new, 1)} if cpr and lim["cpr_range"][0] <= new <= lim["cpr_range"][1] else {}
    out.append(_v("Encoder scale", WRONG, f"wheels {e:.2f} m, {who} {d:.2f} m: counts per turn {k:.2f} x wrong (a wrong wheel radius looks the same and is repaired the same way; "
                                          "if the wheels slipped, choose 'Keep')", fx))
    return out


def _camera_yaw(drive, imu_ok, cur, lim):
    ax = drive.get("axis") if drive and abs(drive["move"]) >= lim["min_ruler_m"] else None
    if ax is None or not imu_ok or drive.get("imu") is None:
        return [_v("Camera direction", UNKNOWN, "needs the drive towards the tag and a good IMU (without it a slightly curved drive looks the same)")]
    if abs(drive["turn"]) > 10.0:
        return [_v("Camera direction", UNKNOWN, "the rover did not drive straight")]
    y = ax[1]
    bad = abs(y - cur["cam_yaw"]) > lim["yaw_tol_deg"]
    return [_v("Camera direction", WARNING if bad else OK, f"driving straight ahead looks like {y:+.1f} deg (+ = camera points left), set: {cur['cam_yaw']:+.1f} deg"
               + (": the camera is turned, or the rover slid sideways. The data cannot tell which; run 'Camera yaw offset'" if bad else ""))]


def _focal(turns, imu_ok, cur, lim):
    f = cur["hfov_deg"]
    if not lim["hfov_range_deg"][0] <= f <= lim["hfov_range_deg"][1]:
        return [_v("Focal length", WRONG, f"a field of view of {f:.0f} deg is impossible for this kind of camera: run 'Camera focal length'")]
    h = [(abs(mv["imu"]), abs(mv["turn"])) for mv in turns if mv.get("imu") is not None]
    if not imu_ok or sum(b for _, b in h) < 12.0:
        return [_v("Focal length", UNKNOWN, f"field of view {f:.0f} deg is plausible; checking it needs a good IMU")]
    k = sum(b for _, b in h) / sum(a for a, _ in h)
    if abs(k - 1.0) <= lim["focal_tol"]:
        return [_v("Focal length", OK, f"field of view {f:.0f} deg: the tag moved {k:.2f} x the IMU angle")]
    return [_v("Focal length", WARNING, f"the tag moved {k:.2f} x the IMU angle: focal length (now {f:.0f} deg field of view) or IMU scale. The data cannot tell which")]


def _vo(turns, drive, rulers, cur, lim, floor_ok, why):
    if not cur["vo_on"]:
        return [_v("Visual odometry", OFF, "switched off")]
    if not drive or drive.get("vo") is None:
        return [_v("Visual odometry", UNKNOWN, why or "needs the forward drive")]
    d, n_ok, n = drive["vo"][0], drive["vo"][2], drive["vo"][3]
    others = {k: v for k, v in rulers.items() if k != "visual odometry"}
    ref = _agreed(others) or (next(((v, k) for k, v in others.items()), None))
    if n and n_ok < 0.5 * n:
        return [_v("Visual odometry", WRONG, f"worked in only {n_ok} of {n} pictures while driving: floor without texture, too dark, or the camera sees too little floor")]
    if ref is None:
        return [_v("Visual odometry", UNKNOWN, f"{d:+.2f} m forward; no ruler to compare")]
    way = 1.0 if drive["move"] > 0 else -1.0
    k = d * way / ref[0]
    txt = f"{d:+.2f} m, {ref[1]} {way * ref[0]:+.2f} m"
    if abs(k - 1.0) <= lim["vo_tol"]:
        return [_v("Visual odometry", OK, txt)]
    if not floor_ok:
        return [_v("Visual odometry", UNKNOWN, f"{txt}: correct the camera angle and height first, it depends on them")]
    if k < -0.3:
        return [_v("Visual odometry", WRONG, f"{txt}: it runs backwards; camera angle or a flipped picture. Run 'Camera mount'")]
    return [_v("Visual odometry", WRONG, f"{txt}: {k:.2f} x the real distance although the camera angle is right. Run 'Visual odometry scale'")]


def _lidar(turns, drive, rulers, cur, lim, why):
    if not cur["lidar_on"]:
        return [_v("LiDAR", OFF, "switched off")]
    t = [(mv["lidar"][2], mv["turn"]) for mv in turns if mv.get("lidar")]
    if t and all(a * b < 0 and abs(a) > 0.4 * abs(b) for a, b in t) and len(t) >= 2:
        return [_v("LiDAR", WRONG, "the scan turns the wrong way round: mirrored", {"lidar.mirror": not cur["lidar_mirror"]})]
    ld = drive.get("lidar") if drive else None
    if not ld or math.hypot(*ld[:2]) < lim["min_ruler_m"]:
        return [_v("LiDAR", UNKNOWN, why or "the scans do not fit together: walls or boxes within 5 m are needed")]
    s = math.hypot(*ld[:2])
    way = 1.0 if drive["move"] > 0 else -1.0
    a = math.degrees(wrap(math.atan2(way * ld[1], way * ld[0]) - math.radians(ld[2] / 2.0)))
    if abs(s - abs(drive["move"])) > 0.25 * abs(drive["move"]):
        return [_v("LiDAR", UNKNOWN, f"the scans moved {s:.2f} m, the tag {abs(drive['move']):.2f} m: something else moved, or too few walls in range")]
    if abs(a) <= lim["lidar_yaw_tol_deg"]:
        return [_v("LiDAR", OK, f"driving straight ahead looks like {a:+.0f} deg in the scan, {s:.2f} m")]
    new = (cur["lidar_yaw"] - a + 180.0) % 360.0 - 180.0
    return [_v("LiDAR", WRONG, f"driving straight ahead looks like {a:+.0f} deg in the scan: the LiDAR is mounted turned", {"lidar.yaw_deg": round(new, 1)})]


def _speed(drive, rulers, cur, lim):
    if not drive or not drive.get("cmd_m") or drive["cmd_m"] < 0.08 or drive["move"] <= 0:
        return []
    ref = _agreed(rulers) or (next(((v, k) for k, v in rulers.items()), None))
    if ref is None:
        return []
    k = ref[0] / drive["cmd_m"]
    if 0.6 < k < 1.5:
        return [_v("Speed", OK, f"drove {k:.1f} x as far as commanded")]
    return [_v("Speed", WARNING, f"drove {k:.1f} x as far as commanded ({ref[0]:.2f} m instead of {drive['cmd_m']:.2f} m): the auto-tuner measures hardware.full_pwm_speed_mps")]


def _arena(ar, cur, lim):
    """ar: {tag id: (x, y, range)} in one common frame (where the rover stood). Distances between tags need no position of the rover."""
    name = "Tag positions"
    mk = cur["markers"]
    ids = sorted(i for i in (ar or {}) if i in mk)
    strange = sorted(i for i in (ar or {}) if i not in mk)
    extra = f"; tag {', '.join(map(str, strange))} is not in the arena file" if strange else ""
    if len(ids) < 2:
        return [_v(name, WARNING if strange else UNKNOWN, "needs two tags in view: with one tag a wrong tag position and a wrong rover position look the same" + extra)]
    bad, good = [], []
    for a in range(len(ids)):
        for b in range(a + 1, len(ids)):
            i, j = ids[a], ids[b]
            seen = math.hypot(ar[i][0] - ar[j][0], ar[i][1] - ar[j][1])
            file = math.hypot(mk[i]["x"] - mk[j]["x"], mk[i]["y"] - mk[j]["y"])
            tol = lim["arena_tol_m"] + lim["arena_tol_rel"] * max(ar[i][2], ar[j][2])
            (bad if abs(seen - file) > tol else good).append((i, j, seen, file))
    if not bad:
        return [_v(name, WARNING if strange else OK, "the distances between tags " + ", ".join(map(str, ids)) + " fit the arena file" + extra)]
    lst = ", ".join(f"{i}-{j}: {s:.2f} m seen, {f:.2f} m in the file" for i, j, s, f in bad)
    one = [i for i in ids if all(i in p[:2] for p in bad)]
    if len(one) == 1 and good:
        i = one[0]
        rest = [j for j in ids if j != i]
        P = np.array([ar[j][:2] for j in rest])
        Q = np.array([[mk[j]["x"], mk[j]["y"]] for j in rest])
        H = (P - P.mean(0)).T @ (Q - Q.mean(0))
        th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        c, s = math.cos(th), math.sin(th)
        x, y = np.array([[c, -s], [s, c]]) @ (np.array(ar[i][:2]) - P.mean(0)) + Q.mean(0)
        v = _v(name, WRONG, f"tag {i} is not where the arena file says ({lst}). By the camera it is at {{pos}} (+-0.1 m), the file says {{file}}: measure it and correct it in the Setup tab" + extra)
        v["tag"] = dict(id=i, x=float(x), y=float(y), file_x=float(mk[i]["x"]), file_y=float(mk[i]["y"]))
        return [v]
    return [_v(name, WRONG, f"{lst}. The data cannot tell which tag is wrong: measure them, then the Setup tab" + extra)]


# ============================================================================= before / after
def proposals(verdicts):
    """{path: value} of every verdict that is WRONG and has a cure."""
    out = {}
    for v in verdicts:
        if v["state"] == WRONG:
            out.update(v["fixes"])
    return out


def compare(before, after):
    """-> (names whose correction must be taken back, reasons). A correction stays only when its own line became right and nothing that was right got wrong."""
    b, a = {v["name"]: v for v in before}, {v["name"]: v for v in after}
    broke = [n for n, v in b.items() if v["state"] == OK and a.get(n, v)["state"] == WRONG]
    back, why = [], []
    for n, v in b.items():
        if v["state"] != WRONG or not v["fixes"]:
            continue
        now = a.get(n, dict(state=UNKNOWN, fixes={}))
        if broke:
            back.append(n)
            why.append(f"{n}: taken back, because {', '.join(broke)} got wrong")
        elif now["state"] == OK or (n == "Encoders" and now["state"] == WRONG and not now["fixes"]):      # what is left (a dead wheel) no setting repairs
            continue
        else:
            back.append(n)
            why.append(f"{n}: taken back, " + ("it did not help" if now["state"] == WRONG else "the second run could not confirm it"))
    return back, why


def summary(verdicts):
    """One line for the step list, the wrong ones first."""
    order = {WRONG: 0, WARNING: 1, UNKNOWN: 2}
    bad = sorted((v for v in verdicts if v["state"] in order), key=lambda v: order[v["state"]])
    if not bad:
        return "everything that was measured is right"
    w = [f"{v['name']}: {v['text']}" for v in bad if v["state"] != UNKNOWN]
    u = [v["name"] for v in bad if v["state"] == UNKNOWN]
    return ". ".join(w + ([f"Not measured: {', '.join(u)}"] if u else []))
