"""RGB-D visual(-inertial) odometry for the RealSense D435i: KLT optical flow + depth + PnP RANSAC with a gyro prior.

Loosely coupled and cheap (one gray image + its registered depth per frame, a few ms at 424x240):

 1. Keyframe: grid-bucketed corners (GFTT) in the gray image; each gets a 3D point from the depth of THAT frame (inverse depth
    fitted affinely over a small window: exact on planes, averages the noise, and the fit residual rejects depth edges).
 2. Every frame: pyramidal Lucas-Kanade from the previous frame (forward-backward checked; the gyro rotation predicts where the
    features went, so fast pivots still track).
 3. Zero-velocity: the median flow since the anchor frame below vio.zupt_px (and the gyro, when given, says "not turning") ->
    EXACTLY zero motion, and the anchor image is kept, so a parked camera never integrates noise and a slow creep is still
    measured in full once it is over the threshold.
 4. cv2.solvePnPRansac(keyframe 3D, current 2D) with the gyro rotation (+ constant-velocity translation) as the initial guess,
    refined with Levenberg-Marquardt on the inliers; rejected when inliers < vio.min_inliers, ratio < vio.min_ratio, or the
    frame-to-frame rotation disagrees with the gyro by more than vio.max_gyro_disagree_deg.
 5. A new keyframe when the tracks thin out or the camera moved / turned far enough since the last one (drift only grows at
    keyframe switches, not per frame).
 6. Fallback "flow" mode when depth is missing at the features: GroundVO-style planar motion of floor features, with the floor
    plane (camera height AND attitude) fitted to the current depth ("flow_plane"), the last fitted plane for vio.plane_max_age_s,
    else the configured mount ("flow_cfg", the old flat-floor assumption).

Conventions (PLAN_v7 section 2): camera optical frame x right, y down, z forward; robot x forward, y left, z up.
  T        4x4 pose of camera(t) in camera(t_prev): X_prev = T @ X_now  (the camera motion prev -> now)
  gyro_R   3x3, same convention: orientation of camera(t) in camera(t_prev) (integrate_gyro builds it from camera-frame rates)
  T_robot  the same motion of the ROBOT, M T M^-1 with M = camera pose on the robot from cfg["depth"] (x_m, y_m, z_m,
           pitch_deg + down, roll_deg, yaw_deg); dx, dy, dz, droll, dpitch, dyaw are read from it (ZYX: yaw about +z CCW,
           pitch about +y (+ = nose DOWN), roll about +x)
The D435i IMU axes are the depth (IR1) optical axes (librealsense), so its gyro samples are already camera-frame rates.
"""
from __future__ import annotations

import math
import time

import cv2
import numpy as np

DEFAULTS = dict(
    enabled=False,               # build the VIO (lead: core feature switch)
    use_for_odometry=False,      # feed ds / dth to the pose filter (else measure and log only)
    use_yaw=False,               # also take the VIO yaw (default: the yaw stays the IMU's)
    max_age_s=0.3,               # (core) a VIO step older than this does not drive the odometry
    max_width=424,               # gray wider than this is downscaled by an integer factor (848x480 -> 424x240)
    depth_scale=0.001,           # metres per unit when depth arrives as uint16
    max_features=160,            # corners per keyframe
    grid_cols=8,                 # bucketing grid (spreads the features over the image)
    grid_rows=5,
    min_distance_px=7,
    gftt_quality=0.002,
    klt_win=11,
    klt_levels=2,                # pyramid levels of the forward track (the gyro predicts fast pivots)
    klt_back_levels=0,
    track_from_kf=True,          # KLT from the keyframe image (initial guess = the previous position) instead of frame to frame           # the backward (check) track starts at the original position: no pyramid needed
    detector="fast",             # fast | gftt (keyframe corners; FAST + bucketing by response is ~4x cheaper than GFTT)
    fast_threshold=12,
    fb_max_px=0.5,               # forward-backward error limit of a track
    depth_min_m=0.3,
    depth_max_m=5.0,
    depth_win=1,                 # half window (in gray pixels) of the inverse-depth fit at a feature
    depth_edge_rel=0.04,         # relative rms residual of that fit above which the feature sits on a depth edge
    min_features=20,             # tracked features with 3D needed to try PnP
    min_inliers=15,
    min_ratio=0.4,
    ransac_px=1.0,
    ransac_iters=60,
    max_gyro_disagree_deg=2.0,   # frame-to-frame rotation PnP vs gyro
    gyro_fuse=True,              # fuse the keyframe-relative rotation of PnP with the gyro-integrated one (weights below)
    gyro_noise_dps_rt=0.02,      # gyro angle random walk [deg/s/sqrt(Hz) = deg/sqrt(s)] (D435i BMI055: ~0.014)
    gyro_bias_dps=0.05,          # residual gyro bias after the ZUPT bias estimate [deg/s]
    rot_sigma_floor_deg=0.05,    # PnP rotation is never trusted better than this (texture / KLT drift the covariance misses)
    kf_min_inliers=50,           # new keyframe below this many inliers ...
    kf_min_frac=0.5,             # ... or below this fraction of the keyframe's features
    kf_dist_m=0.30,              # ... or after this much translation / rotation since the keyframe
    kf_rot_deg=12.0,
    zupt_px=0.12,                # median flow since the anchor below this = standing still (exact zero motion)
    zupt_gyro_dps=0.5,           # ... and the gyro (when given) below this
    max_gap_s=0.5,               # a longer gap between frames starts over
    flow_fallback=True,          # planar floor-flow mode when depth is missing at the features
    flow_inlier_m=0.01,
    flow_min_inliers=12,
    flow_max_range_m=3.0,
    flow_refresh_frames=15,      # in flow mode, try a new (depth) keyframe this often
    plane_max_age_s=3.0,         # reuse the last fitted floor plane this long when the current depth has none
    noise_min=0.5,               # process-noise scale for the pose filter at the best / worst quality
    noise_max=3.0,
)


def vio_config(cfg):
    """cfg["vio"] merged over DEFAULTS (works before config/robot.yaml has a vio: block)."""
    c = dict(DEFAULTS)
    c.update((cfg or {}).get("vio", {}) or {})
    return c


# ---------------------------------------------------------------------------- small rotation helpers

def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def mount_matrix(dcfg):
    """4x4 pose of the camera OPTICAL frame in the robot frame from depth.{x_m, y_m, z_m, pitch_deg (+down), roll_deg, yaw_deg}."""
    dcfg = dcfg or {}
    R0 = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])   # level camera: optical z = robot x, x = -y, y = -z
    R = _rz(math.radians(dcfg.get("yaw_deg", 0.0) or 0.0)) @ _ry(math.radians(dcfg.get("pitch_deg", 0.0) or 0.0)) @ \
        _rx(math.radians(dcfg.get("roll_deg", 0.0) or 0.0)) @ R0
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = (dcfg.get("x_m", 0.0) or 0.0, dcfg.get("y_m", 0.0) or 0.0, dcfg.get("z_m", 0.0) or 0.0)
    return M


def inv_T(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def rot_angle_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))


def euler_zyx(R):
    """(roll, pitch, yaw) of R = Rz(yaw) Ry(pitch) Rx(roll)."""
    return (math.atan2(R[2, 1], R[2, 2]), math.asin(max(-1.0, min(1.0, -R[2, 0]))), math.atan2(R[1, 0], R[0, 0]))


def integrate_gyro(samples, t0, t1, bias=None):
    """Rotation of the sensor frame at t1 expressed in the frame at t0 (3x3), from gyro samples [(t, wx, wy, wz) rad/s, ...]
    in that frame (camera frame for the D435i). Rates are linearly interpolated between samples and held at the ends;
    bias (3,) rad/s is subtracted. Returns None when there is no sample."""
    if not samples or t1 <= t0:
        return None if not samples else np.eye(3)
    s = sorted(samples, key=lambda q: q[0])
    ts = np.array([q[0] for q in s], float)
    W = np.array([q[1:4] for q in s], float)
    if bias is not None:
        W = W - np.asarray(bias, float)
    inner = ts[(ts > t0) & (ts < t1)]
    knots = np.concatenate([[t0], inner, [t1]])

    def rate(t):
        return np.array([np.interp(t, ts, W[:, k]) for k in range(3)])

    R = np.eye(3)
    for a, b in zip(knots[:-1], knots[1:]):
        w = rate(0.5 * (a + b))                     # midpoint of the linear interpolation = the exact mean rate
        rv = w * (b - a)
        R = R @ cv2.Rodrigues(rv.reshape(3, 1))[0]
    return R


def fit_plane(depth, intr, stride=4, v_min_frac=0.4, rng=(0.3, 4.0), seed=0):
    """Floor plane from a depth image (camera frame): (n unit normal pointing UP (towards the camera side), h camera height
    above the plane, rms, inliers) or None. Plane points satisfy n.X = -h."""
    w, h, fx, fy, cx, cy = intr[:6]
    H, W = depth.shape
    sx, sy = W / float(w), H / float(h)
    v0 = int(H * v_min_frac)
    sub = depth[v0::stride, ::stride]
    vv, uu = np.mgrid[v0:H:stride, 0:W:stride]
    ok = np.isfinite(sub) & (sub > rng[0]) & (sub < rng[1])
    if ok.sum() < 60:
        return None
    z = sub[ok].astype(np.float64)
    u = (uu[ok] + 0.5) / sx - 0.5
    v = (vv[ok] + 0.5) / sy - 0.5
    P = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], 1)
    rs = np.random.default_rng(seed)
    best, best_n = None, 0
    for _ in range(40):
        i = rs.choice(len(P), 3, replace=False)
        nrm = np.cross(P[i[1]] - P[i[0]], P[i[2]] - P[i[0]])
        L = np.linalg.norm(nrm)
        if L < 1e-9:
            continue
        nrm /= L
        inl = np.abs((P - P[i[0]]) @ nrm) < 0.02
        k = int(inl.sum())
        if k > best_n:
            best, best_n = inl, k
    if best is None or best_n < 50:
        return None
    Q = P[best]
    cen = Q.mean(axis=0)
    nrm = np.linalg.svd(Q - cen, full_matrices=False)[2][-1]
    if nrm[1] > 0:
        nrm = -nrm                                        # camera y points down: the floor normal (up) has a negative y
    hh = float(-(nrm @ cen))
    if hh <= 0.02:
        return None
    rms = float(np.sqrt(np.mean((Q @ nrm + hh) ** 2)))
    return nrm, hh, rms, int(len(Q))


def _rigid2(P, Q):
    """R, t with Q ~ R P + t (2D Kabsch)."""
    pc, qc = P.mean(axis=0), Q.mean(axis=0)
    Hm = (P - pc).T @ (Q - qc)
    if np.abs(Hm).max() < 1e-12:
        return None, None
    U, _, Vt = np.linalg.svd(Hm)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1
        R = Vt.T @ U.T
    return R, qc - R @ pc


class RgbdVio:
    MODES = ("none", "rgbd", "zupt", "flow_plane", "flow_cfg")

    def __init__(self, cfg):
        self.cfg = cfg or {}
        self.c = vio_config(self.cfg)
        self.M = mount_matrix(self.cfg.get("depth", {}))
        self.Mi = inv_T(self.M)
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self):
        self.prev_gray = None              # anchor image (the previous frame, or the last moving frame while standing still)
        self.prev_t = None                 # time of the last frame that produced an output
        self.kf = None                     # dict(pts3 (N,3) kf camera frame (nan = no depth), n, t)
        self.pts = None                    # (N,2) current track positions in prev_gray
        self.alive = None                  # (N,) bool: track still alive
        self.T_kf_prev = np.eye(4)         # pose of the anchor frame in the keyframe
        self.last_step = np.eye(4)         # last camera motion (constant-velocity guess)
        self.last_dt = 1.0 / 30
        self.plane = None                  # (n, h, t) last fitted floor plane
        self.flow_frames = 0
        self.T_wc = np.eye(4)              # integrated camera pose (relative to the first frame)
        self.T_wr = np.eye(4)              # integrated robot pose (relative to the first frame)
        self.last = None
        self.stats = dict(frames=0, ok=0, kf=0, zupt=0, rgbd=0, flow=0, fail=0)

    # ------------------------------------------------------------------ input preparation
    def _prep(self, gray, depth, intr):
        c = self.c
        if gray.ndim == 3:
            gray = cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
        w0 = gray.shape[1]
        w, h, fx, fy, cx, cy = [float(x) for x in intr[:6]]
        dist = np.asarray(intr[6], float) if len(intr) > 6 and intr[6] is not None else None
        if w0 != int(w):                                    # intr given for another size: scale
            k = w0 / w
            fx, fy, cx, cy = fx * k, fy * k, (cx + 0.5) * k - 0.5, (cy + 0.5) * k - 0.5
        f = max(1, int(round(w0 / float(c["max_width"])))) if c["max_width"] else 1
        if f > 1:
            gray = cv2.resize(gray, (w0 // f, gray.shape[0] // f), interpolation=cv2.INTER_AREA)
            fx, fy, cx, cy = fx / f, fy / f, (cx + 0.5) / f - 0.5, (cy + 0.5) / f - 0.5
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
        if depth is not None:
            if depth.dtype == np.uint16:
                depth = depth.astype(np.float32) * float(c["depth_scale"])
            else:
                depth = np.asarray(depth, np.float32)
        return gray, depth, K, (gray.shape[1], gray.shape[0], fx, fy, cx, cy), dist

    def _undist(self, pts, K, dist):
        if dist is None or not np.any(dist) or len(pts) == 0:
            return pts
        return cv2.undistortPoints(pts.reshape(-1, 1, 2).astype(np.float64), K, dist, P=K).reshape(-1, 2)

    # ------------------------------------------------------------------ features / depth
    def _detect(self, gray, depth):
        c = self.c
        h, w = gray.shape
        mask = None
        if depth is not None:
            dm = ((depth > c["depth_min_m"]) & (depth < c["depth_max_m"])).astype(np.uint8)
            if dm.mean() > 0.2:
                mask = cv2.resize(dm, (w, h), interpolation=cv2.INTER_NEAREST) * 255
        if c["detector"] == "fast":
            kps = cv2.FastFeatureDetector_create(int(c["fast_threshold"]), True).detect(gray, mask)
            if not kps:
                return np.zeros((0, 2), np.float32)
            p = np.array([k.pt for k in kps], np.float32)
            resp = np.array([k.response for k in kps], np.float32)
            p = p[np.argsort(-resp, kind="stable")]
            b = int(c["klt_win"]) // 2 + 1                     # keep clear of the border (the KLT window must fit)
            p = p[(p[:, 0] >= b) & (p[:, 0] < w - b) & (p[:, 1] >= b) & (p[:, 1] < h - b)]
            p = self._min_dist(p, float(c["min_distance_px"]), w, h)
        else:
            p = cv2.goodFeaturesToTrack(gray, int(c["max_features"]) * 4, float(c["gftt_quality"]), float(c["min_distance_px"]),
                                        mask=mask, blockSize=5)
            if p is None:
                return np.zeros((0, 2), np.float32)
            p = p.reshape(-1, 2)
        gc, gr = int(c["grid_cols"]), int(c["grid_rows"])
        cell = (np.minimum((p[:, 0] * gc / w).astype(int), gc - 1) + gc * np.minimum((p[:, 1] * gr / h).astype(int), gr - 1))
        order = np.argsort(cell, kind="stable")              # GFTT order (strongest first) is kept inside each cell
        cs = cell[order]
        first = np.searchsorted(cs, cs, side="left")
        rank = np.arange(len(cs)) - first
        cap = max(2, int(math.ceil(c["max_features"] / float(gc * gr))))
        keep = order[rank < cap]
        keep = np.sort(keep)[: int(c["max_features"])]
        return p[keep].astype(np.float32)

    @staticmethod
    def _min_dist(p, dmin, w, h):
        """Greedy non-maximum suppression on a coarse grid (p sorted strongest first): no two kept corners closer than ~dmin."""
        if len(p) == 0 or dmin <= 1:
            return p
        cs = max(dmin / math.sqrt(2.0), 1.0)
        gx, gy = (p[:, 0] / cs).astype(np.int64), (p[:, 1] / cs).astype(np.int64)
        key = gy * (int(w / cs) + 2) + gx
        _, first = np.unique(key, return_index=True)          # strongest corner per cell
        return p[np.sort(first)]

    def _depth_at(self, depth, pts, intr):
        """3D points (N,3) in the camera frame of `depth` at gray pixels pts; nan rows where depth is missing / on an edge.
        Inverse depth is fitted as an affine function over the window (exact on planes); its residual flags depth edges."""
        c = self.c
        n = len(pts)
        out = np.full((n, 3), np.nan)
        if depth is None or n == 0:
            return out
        w, h, fx, fy, cx, cy = intr
        H, W = depth.shape
        rx, ry = W / float(w), H / float(h)
        ud, vd = (pts[:, 0] + 0.5) * rx - 0.5, (pts[:, 1] + 0.5) * ry - 0.5
        R = max(1, int(round(c["depth_win"] * max(rx, 1.0))))
        off = np.arange(-R, R + 1)
        ox, oy = np.meshgrid(off, off)
        ox, oy = ox.ravel(), oy.ravel()
        iu = np.clip(np.round(ud).astype(int)[:, None] + ox[None, :], 0, W - 1)
        iv = np.clip(np.round(vd).astype(int)[:, None] + oy[None, :], 0, H - 1)
        z = depth[iv, iu].astype(np.float64)
        valid = np.isfinite(z) & (z > c["depth_min_m"]) & (z < c["depth_max_m"])
        q = np.where(valid, 1.0 / np.where(valid, z, 1.0), 0.0)
        du, dv = iu - ud[:, None], iv - vd[:, None]
        wv = valid.astype(np.float64)
        A = np.stack([np.ones_like(du), du, dv], -1) * wv[..., None]          # (N, m, 3)
        AtA = np.einsum("nmi,nmj->nij", A, A) + np.eye(3) * 1e-9
        Atb = np.einsum("nmi,nm->ni", A, q)
        good = valid.sum(1) >= max(4, int(0.6 * len(ox)))
        coef = np.zeros((n, 3))
        if good.any():
            coef[good] = np.linalg.solve(AtA[good], Atb[good][..., None])[..., 0]
        inv0 = coef[:, 0]
        res = (q - np.einsum("nmi,ni->nm", np.stack([np.ones_like(du), du, dv], -1), coef)) * wv
        rms = np.sqrt((res ** 2).sum(1) / np.maximum(wv.sum(1), 1.0))
        good &= inv0 > 1.0 / c["depth_max_m"]
        good &= inv0 < 1.0 / c["depth_min_m"]
        good &= rms < c["depth_edge_rel"] * np.maximum(inv0, 1e-9)
        zc = np.where(good, 1.0 / np.where(good, inv0, 1.0), np.nan)
        out[:, 0] = (pts[:, 0] - cx) / fx * zc
        out[:, 1] = (pts[:, 1] - cy) / fy * zc
        out[:, 2] = zc
        return out

    def _new_keyframe(self, gray, depth, intr, K, dist, t):
        pts = self._detect(gray, depth)
        P3 = self._depth_at(depth, self._undist(pts, K, dist), intr)
        self.kf = dict(pts3=P3, n=int(np.isfinite(P3[:, 2]).sum()), n_all=len(pts), t=t, gray=gray, p0=pts.copy())
        self.pts, self.alive = pts, np.ones(len(pts), bool)
        self.prev_gray = gray
        self.T_kf_prev = np.eye(4)
        self.R_gk, self.gk_span, self._gk_new = np.eye(3), 0.0, None    # gyro rotation keyframe -> anchor (None = a frame had no gyro)
        self.stats["kf"] += 1

    def _track(self, gray, guess_R, intr):
        """KLT prev_gray -> gray for the alive tracks; returns (new positions, mask of tracks that survived)."""
        c = self.c
        idx = np.flatnonzero(self.alive)
        p0 = self.pts[idx].reshape(-1, 1, 2)
        src = self.prev_gray
        if c["track_from_kf"] and self.kf is not None and self.kf.get("gray") is not None and self.kf["gray"].shape == gray.shape:
            # match against the KEYFRAME patch (initial guess: where the track was in the previous frame): frame-to-frame
            # chaining lets the patch slide under perspective deformation (a drift that grows with the keyframe span)
            src = self.kf["gray"]
        lk = dict(winSize=(int(c["klt_win"]), int(c["klt_win"])), maxLevel=int(c["klt_levels"]),
                  criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03))
        flags = 0
        p1g = None
        if guess_R is not None:                              # predict with the gyro rotation (pure-rotation homography)
            w, h, fx, fy, cx, cy = intr
            Kc = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
            Hm = Kc @ guess_R.T @ np.linalg.inv(Kc)
            p1g = cv2.perspectiveTransform(p0.astype(np.float64), Hm).astype(np.float32)
            flags = cv2.OPTFLOW_USE_INITIAL_FLOW
        ps = p0
        if src is not self.prev_gray:
            ps = self.kf["p0"][idx].reshape(-1, 1, 2)
            if p1g is None:
                p1g = p0.copy()
            flags = cv2.OPTFLOW_USE_INITIAL_FLOW
        p1, st, _ = cv2.calcOpticalFlowPyrLK(src, gray, ps, p1g, flags=flags, **lk)
        lk["maxLevel"] = int(c["klt_back_levels"])
        p0b, st2, _ = cv2.calcOpticalFlowPyrLK(gray, src, p1, ps.copy(), flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **lk)
        h_, w_ = gray.shape
        fb = np.hypot(*(ps - p0b).reshape(-1, 2).T)
        p1 = p1.reshape(-1, 2)
        ok = (st.ravel() == 1) & (st2.ravel() == 1) & (fb < c["fb_max_px"])
        ok &= (p1[:, 0] >= 0) & (p1[:, 0] <= w_ - 1) & (p1[:, 1] >= 0) & (p1[:, 1] <= h_ - 1)
        return idx, p1, ok

    # ------------------------------------------------------------------ output
    def _result(self, out, T, t, t_prev, mode):
        Tr = self.M @ T @ self.Mi
        roll, pitch, yaw = euler_zyx(Tr[:3, :3])
        out.update(ok=True, T=T, T_robot=Tr, dx=float(Tr[0, 3]), dy=float(Tr[1, 3]), dz=float(Tr[2, 3]),
                   droll=roll, dpitch=pitch, dyaw=yaw, mode=mode, t_prev=t_prev)
        dt = max(t - (t_prev if t_prev is not None else t), 1e-3)
        out["speed"] = out["dx"] / dt
        self.T_wc = self.T_wc @ T
        self.T_wr = self.T_wr @ Tr
        return out

    def _quality(self, out):
        c = self.c
        q = min(1.0, out["inliers"] / (3.0 * c["min_inliers"])) * min(1.0, out["ratio"] / 0.8)
        q *= 1.0 / (1.0 + max(out["rms_px"] - 0.5, 0.0))
        out["quality"] = round(q, 3)
        out["noise"] = c["noise_min"] + (c["noise_max"] - c["noise_min"]) * (1.0 - q)

    def update(self, gray, depth, intr, t, gyro_R=None):
        """One frame. gray (H,W) uint8 (or BGR), depth (H',W') metres float or uint16 (registered to gray; same size or an
        integer stride), intr = (w, h, fx, fy, cx, cy[, dist]) of gray, t = capture time [s], gyro_R = 3x3 orientation of
        camera(t) in camera(t_prev) from the IMU, or None. Returns the result dict (see the module doc)."""
        t0 = time.perf_counter()
        c = self.c
        out = dict(ok=False, t=t, t_prev=self.prev_t, T=np.eye(4), T_robot=np.eye(4), dx=0.0, dy=0.0, dz=0.0, droll=0.0,
                   dpitch=0.0, dyaw=0.0, speed=0.0, n=0, inliers=0, ratio=0.0, rms_px=0.0, reason="", cov=None, ms=0.0,
                   mode="none", kf=False, quality=0.0, noise=c["noise_max"], flow_px=0.0, gyro_err_deg=None)
        self.stats["frames"] += 1
        try:
            self._update(gray, depth, intr, t, gyro_R, out)
        except cv2.error as e:                                # never let OpenCV take the caller down: start over
            out.update(ok=False, reason=f"opencv error: {str(e).splitlines()[0][:120]}")
            self.prev_gray = None
        if out["ok"]:
            self.stats["ok"] += 1
            self.stats[out["mode"] if out["mode"] in ("zupt", "rgbd") else "flow"] += 1
        elif out["reason"] != "first frame":
            self.stats["fail"] += 1
        out["ms"] = (time.perf_counter() - t0) * 1000.0
        self.last = out
        return out

    def _update(self, gray, depth, intr0, t, gyro_R, out):
        c = self.c
        gray, depth, K, intr, dist = self._prep(gray, depth, intr0)
        if (self.prev_gray is None or self.prev_gray.shape != gray.shape or self.prev_t is None or t - self.prev_t > c["max_gap_s"]
                or t <= self.prev_t):
            self._new_keyframe(gray, depth, intr, K, dist, t)
            self.prev_t = t
            self.last_step = np.eye(4)
            out.update(reason="first frame", kf=True)
            return
        dt = t - self.prev_t
        t_prev = self.prev_t
        if self.alive is None or self.alive.sum() < c["min_inliers"]:
            self._new_keyframe(self.prev_gray, None, intr, K, dist, t_prev)   # no tracks: corners in the anchor (no depth: flow)
        idx, p1, okt = self._track(gray, gyro_R, intr)
        out["n"] = int(okt.sum())
        if okt.sum() < min(c["min_inliers"], c["flow_min_inliers"]):
            out["reason"] = f"tracking lost ({int(okt.sum())} tracks)"
            self._new_keyframe(gray, depth, intr, K, dist, t)
            self.prev_t = t
            out["kf"] = True
            return
        flow = np.hypot(*(p1[okt] - self.pts[idx[okt]]).T)
        out["flow_px"] = float(np.median(flow))
        gyro_still = gyro_R is None or rot_angle_deg(gyro_R) < c["zupt_gyro_dps"] * dt
        if out["flow_px"] < c["zupt_px"] and gyro_still:
            # standing still: exact zero motion; the anchor image and the track positions stay (slow creep adds up there)
            out["inliers"], out["ratio"] = int(okt.sum()), 1.0
            self._result(out, np.eye(4), t, t_prev, "zupt")
            out.update(reason="stationary", quality=1.0, noise=c["noise_min"])
            self.prev_t = t
            self.last_step = np.eye(4)
            return
        P3 = self.kf["pts3"][idx[okt]]
        has3 = np.isfinite(P3[:, 2])
        res = None
        if has3.sum() >= c["min_features"]:
            res = self._pnp(P3[has3], self._undist(p1[okt][has3], K, dist), K, gyro_R, dt, out)
        if res is None and c["flow_fallback"] and (has3.sum() < c["min_features"] or out["reason"].startswith("pnp")):
            res = self._flow(self._undist(self.pts[idx[okt]], K, dist), self._undist(p1[okt], K, dist), depth, intr, t, gyro_R, out)
            if res is not None:
                self.flow_frames += 1
        if res is None:
            # failed: the motion of this frame is unknown; start a clean chain at this frame
            self._new_keyframe(gray, depth, intr, K, dist, t)
            self.prev_t = t
            self.last_step = np.eye(4)
            out["kf"] = True
            return
        T, mode, inl_mask = res
        if mode == "rgbd":                                    # the PnP mask covers the tracks WITH depth only
            full = np.zeros(len(has3), bool)
            full[np.flatnonzero(has3)] = inl_mask
            inl_mask = full
        self._result(out, T, t, t_prev, mode)
        self._quality(out)
        self.last_step, self.last_dt = T, dt
        # keep the tracks that survived (PnP outliers are dropped), advance the anchor
        alive = np.zeros(len(self.alive), bool)
        sel = idx[okt]
        if inl_mask is not None:
            alive[sel] = inl_mask
        else:
            alive[sel] = True
        self.alive = alive
        self.pts = self.pts.copy()
        self.pts[sel] = p1[okt]
        self.prev_gray = gray
        self.prev_t = t
        if mode == "rgbd":
            self.T_kf_prev = self.T_kf_prev @ T
            self.R_gk, self.gk_span = self._gk_new if self._gk_new is not None else (None, 0.0)
            moved = np.linalg.norm(self.T_kf_prev[:3, 3])
            turned = rot_angle_deg(self.T_kf_prev[:3, :3])
            if (out["inliers"] < c["kf_min_inliers"] or out["inliers"] < c["kf_min_frac"] * self.kf["n"]
                    or moved > c["kf_dist_m"] or turned > c["kf_rot_deg"]):
                self._new_keyframe(gray, depth, intr, K, dist, t)
                out["kf"] = True
        else:
            if self.alive.sum() < c["kf_min_inliers"] or self.flow_frames >= c["flow_refresh_frames"]:
                self.flow_frames = 0
                self._new_keyframe(gray, depth, intr, K, dist, t)
                out["kf"] = True

    # ------------------------------------------------------------------ PnP (rgbd mode)
    def _pnp(self, P3, p2, K, gyro_R, dt, out):
        c = self.c
        # initial guess: keyframe -> current = (kf -> prev) then (prev -> now: gyro rotation, constant-velocity translation)
        step = self.last_step.copy()
        if self.last_dt > 1e-6:
            rv = cv2.Rodrigues(step[:3, :3])[0] * (dt / self.last_dt)
            step[:3, :3] = cv2.Rodrigues(rv)[0]
            step[:3, 3] *= dt / self.last_dt
        if gyro_R is not None:
            step[:3, :3] = gyro_R
        T_cur_kf = inv_T(self.T_kf_prev @ step)
        rvec0 = cv2.Rodrigues(T_cur_kf[:3, :3])[0]
        tvec0 = T_cur_kf[:3, 3].reshape(3, 1).copy()
        obj = P3.astype(np.float64).reshape(-1, 1, 3)
        img = p2.astype(np.float64).reshape(-1, 1, 2)
        ok, rvec, tvec, inl = cv2.solvePnPRansac(obj, img, K, None, rvec0.copy(), tvec0.copy(), useExtrinsicGuess=True,
                                                 iterationsCount=int(c["ransac_iters"]), reprojectionError=float(c["ransac_px"]),
                                                 confidence=0.99, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or inl is None or len(inl) < c["min_inliers"]:
            out["reason"] = f"pnp failed ({0 if inl is None else len(inl)} inliers of {len(P3)})"
            return None
        inl = inl.ravel()
        rvec, tvec = cv2.solvePnPRefineLM(obj[inl], img[inl], K, None, rvec, tvec)
        Rm = cv2.Rodrigues(rvec)[0]
        Xc = P3 @ Rm.T + tvec.ravel()                       # keyframe points in the current camera frame
        err = np.hypot(*(self._proj(Xc, K) - p2).T)
        mask = err < c["ransac_px"]
        n_in = int(mask.sum())
        out.update(inliers=n_in, ratio=n_in / float(len(P3)), rms_px=float(np.sqrt(np.mean(err[mask] ** 2))) if n_in else 0.0)
        if n_in < c["min_inliers"] or out["ratio"] < c["min_ratio"]:
            out["reason"] = f"pnp rejected: {n_in} inliers, ratio {out['ratio']:.2f}"
            return None
        if n_in > len(inl):                                   # refine once more on the final inlier set
            rvec, tvec = cv2.solvePnPRefineLM(obj[mask], img[mask], K, None, rvec, tvec)
            Rm = cv2.Rodrigues(rvec)[0]
            Xc = P3 @ Rm.T + tvec.ravel()
        T_cur_kf = np.eye(4)
        T_cur_kf[:3, :3] = Rm
        T_cur_kf[:3, 3] = tvec.ravel()
        T_kf_cur = inv_T(T_cur_kf)
        T = inv_T(self.T_kf_prev) @ T_kf_cur
        if gyro_R is not None:
            d = rot_angle_deg(T[:3, :3].T @ gyro_R)
            out["gyro_err_deg"] = round(d, 3)
            if d > c["max_gyro_disagree_deg"]:
                out["reason"] = f"pnp rotation disagrees with the gyro by {d:.1f} deg"
                return None
        sp = max(out["rms_px"], 0.3)
        Cc = self._cam_cov(Xc[mask], K, sp)
        self._gk_new = None
        if gyro_R is not None and self.R_gk is not None:
            Rg = self.R_gk @ gyro_R                           # keyframe -> now from the gyro alone
            span = self.gk_span + dt
            self._gk_new = (Rg, span)
            if c["gyro_fuse"] and Cc is not None:
                # keyframe-relative rotation: PnP (no bias, error per keyframe) and gyro (random walk + bias x time), weighted
                sg = math.radians(c["gyro_noise_dps_rt"]) * math.sqrt(span) + math.radians(c["gyro_bias_dps"]) * span
                sv = max(math.sqrt(max(np.trace(Cc[:3, :3]) / 3.0, 0.0)), math.radians(c["rot_sigma_floor_deg"]))
                w = sv * sv / (sv * sv + sg * sg)
                Rv = T_kf_cur[:3, :3]
                dv = cv2.Rodrigues(Rv.T @ Rg)[0]
                Rf = Rv @ cv2.Rodrigues(dv * w)[0]
                tf = self._t_given_R(P3[mask], p2[mask], K, Rf.T, tvec.ravel())
                if tf is not None:
                    T_cur_kf[:3, :3], T_cur_kf[:3, 3] = Rf.T, tf
                    T_kf_cur = inv_T(T_cur_kf)
                    T = inv_T(self.T_kf_prev) @ T_kf_cur
                    Xc = P3 @ Rf + tf
                    out["gyro_w"] = round(w, 3)
        out["cov"] = self._cov_from(Cc)
        out["reason"] = "ok"
        return T, "rgbd", mask

    @staticmethod
    def _proj(Xc, K):
        z = np.maximum(Xc[:, 2], 1e-6)
        return np.stack([K[0, 0] * Xc[:, 0] / z + K[0, 2], K[1, 1] * Xc[:, 1] / z + K[1, 2]], 1)

    @staticmethod
    def _t_given_R(P3, p2, K, Rck, t0):
        """Translation of camera <- keyframe for a FIXED rotation Rck: linear least squares on the normalised image points
        (each row divided by the point depth at t0, so the residual is ~ the reprojection error)."""
        if len(P3) < 3:
            return None
        x = (p2[:, 0] - K[0, 2]) / K[0, 0]
        y = (p2[:, 1] - K[1, 2]) / K[1, 1]
        Q = P3 @ Rck.T
        z = np.maximum(Q[:, 2] + t0[2], 0.05)
        A = np.zeros((2 * len(Q), 3))
        b = np.zeros(2 * len(Q))
        A[0::2, 0], A[0::2, 2], b[0::2] = -1.0, x, Q[:, 0] - x * Q[:, 2]
        A[1::2, 1], A[1::2, 2], b[1::2] = -1.0, y, Q[:, 1] - y * Q[:, 2]
        wz = np.repeat(1.0 / z, 2)
        try:
            return np.linalg.lstsq(A * wz[:, None], b * wz, rcond=None)[0]
        except np.linalg.LinAlgError:
            return None

    def _cov(self, Xc, K, sigma_px):
        return self._cov_from(self._cam_cov(Xc, K, sigma_px))

    def _cam_cov(self, Xc, K, sigma_px):
        """6x6 covariance of (dx, dy, dz, droll, dpitch, dyaw) of the robot step (Gauss-Newton: (J^T J)^-1 sigma^2).
        J = d(pixels) / d(xi), xi = (w, v) a small motion of the current camera (left perturbation of camera <- keyframe);
        mapped into the robot frame with the mount adjoint. It is the uncertainty of the pose relative to the KEYFRAME,
        so it is an upper bound for one frame step (consecutive steps of one keyframe are correlated)."""
        n = len(Xc)
        if n < 6:
            return None
        x, y, z = Xc[:, 0], Xc[:, 1], np.maximum(Xc[:, 2], 1e-6)
        fx, fy = K[0, 0], K[1, 1]
        Jp = np.zeros((n, 2, 3))
        Jp[:, 0, 0], Jp[:, 0, 2] = fx / z, -fx * x / z ** 2
        Jp[:, 1, 1], Jp[:, 1, 2] = fy / z, -fy * y / z ** 2
        S = np.zeros((n, 3, 3))                               # dXc/dw = -[Xc]x
        S[:, 0, 1], S[:, 0, 2], S[:, 1, 0], S[:, 1, 2], S[:, 2, 0], S[:, 2, 1] = z, -y, -z, x, y, -x
        J = np.concatenate([Jp @ S, Jp], 2).reshape(-1, 6)
        try:
            return np.linalg.inv(J.T @ J) * sigma_px ** 2
        except np.linalg.LinAlgError:
            return None

    def _cov_from(self, C):
        if C is None:
            return None
        R, p = self.M[:3, :3], self.M[:3, 3]
        px = np.array([[0, -p[2], p[1]], [p[2], 0, -p[0]], [-p[1], p[0], 0]])
        Ad = np.zeros((6, 6))
        Ad[:3, :3], Ad[3:, 3:], Ad[3:, :3] = R, R, px @ R
        Cr = Ad @ C @ Ad.T                                     # robot tangent (w, v)
        return np.block([[Cr[3:, 3:], Cr[3:, :3]], [Cr[:3, 3:], Cr[:3, :3]]])

    # ------------------------------------------------------------------ floor flow (fallback)
    def _flow(self, a, b, depth, intr, t, gyro_R, out):
        """Planar motion of floor features a (anchor) -> b (now), the floor plane from the current depth."""
        c = self.c
        w, h, fx, fy, cx, cy = intr
        mode = "flow_plane"
        pl = fit_plane(depth, intr) if depth is not None else None
        if pl is not None:
            self.plane = (pl[0], pl[1], t)
            n, hh = pl[0], pl[1]
        elif self.plane is not None and t - self.plane[2] <= c["plane_max_age_s"]:
            n, hh = self.plane[0], self.plane[1]
        else:
            mode = "flow_cfg"                                  # the configured mount: robot floor z = 0
            n = self.Mi[:3, :3] @ np.array([0.0, 0.0, 1.0])
            hh = float(self.M[2, 3])
        out["plane"] = (round(float(hh), 4), [round(float(x), 4) for x in n], mode)

        def on_floor(p):
            r = np.stack([(p[:, 0] - cx) / fx, (p[:, 1] - cy) / fy, np.ones(len(p))], 1)
            nd = r @ n
            ok = nd < -1e-3
            s = np.where(ok, -hh / np.where(ok, nd, -1.0), 0.0)
            X = r * s[:, None]
            ok &= np.linalg.norm(X, axis=1) < c["flow_max_range_m"]
            return X, ok

        A, oka = on_floor(a)
        B, okb = on_floor(b)
        ok = oka & okb
        if ok.sum() < c["flow_min_inliers"]:
            out["reason"] = f"flow: {int(ok.sum())} floor features"
            return None
        e1 = np.array([0.0, 0.0, 1.0]) - n[2] * n
        if np.linalg.norm(e1) < 1e-6:
            e1 = np.array([1.0, 0.0, 0.0]) - n[0] * n
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(n, e1)
        Pa = np.stack([A[ok] @ e1, A[ok] @ e2], 1)            # anchor (previous) frame, plane coordinates
        Pb = np.stack([B[ok] @ e1, B[ok] @ e2], 1)            # now
        rs = np.random.default_rng(int(t * 1000) & 0xFFFF)
        best = None
        for _ in range(40):
            i = rs.choice(len(Pa), 2, replace=False)
            R2, t2 = _rigid2(Pb[i], Pa[i])
            if R2 is None:
                continue
            inl = np.linalg.norm(Pa - (Pb @ R2.T + t2), axis=1) < c["flow_inlier_m"]
            if best is None or inl.sum() > best.sum():
                best = inl
        if best is None or best.sum() < c["flow_min_inliers"]:
            out["reason"] = "flow: RANSAC failed"
            return None
        R2, t2 = _rigid2(Pb[best], Pa[best])                  # anchor = R2 now + t2
        res = np.linalg.norm(Pa[best] - (Pb[best] @ R2.T + t2), axis=1)
        th = math.atan2(R2[1, 0], R2[0, 0])
        R3 = cv2.Rodrigues((n * th).reshape(3, 1))[0]
        T = np.eye(4)
        T[:3, :3] = R3
        T[:3, 3] = t2[0] * e1 + t2[1] * e2
        n_in = int(best.sum())
        out.update(inliers=n_in, ratio=n_in / float(len(Pa)), rms_px=float(np.sqrt(np.mean(res ** 2))) * fx / max(hh * 3, 0.3))
        if out["ratio"] < c["min_ratio"]:
            out["reason"] = f"flow: inlier ratio {out['ratio']:.2f}"
            return None
        if gyro_R is not None:
            d = rot_angle_deg(R3.T @ gyro_R)
            out["gyro_err_deg"] = round(d, 3)
            if d > c["max_gyro_disagree_deg"]:
                out["reason"] = f"flow rotation disagrees with the gyro by {d:.1f} deg"
                return None
        out["reason"] = "ok (floor flow, " + ("plane from depth)" if mode == "flow_plane" else "configured mount)")
        mask = np.zeros(len(a), bool)
        mask[np.flatnonzero(ok)[best]] = True
        return T, mode, mask

    # ------------------------------------------------------------------ status
    def status(self):
        L = self.last or {}
        return dict(ok=bool(L.get("ok")), mode=L.get("mode"), reason=L.get("reason"), inliers=L.get("inliers"), n=L.get("n"),
                    ms=round(L.get("ms", 0.0), 2), quality=L.get("quality"), stats=dict(self.stats),
                    pose=[round(float(self.T_wr[0, 3]), 3), round(float(self.T_wr[1, 3]), 3), round(float(self.T_wr[2, 3]), 3),
                          round(math.degrees(euler_zyx(self.T_wr[:3, :3])[2]), 2)])


class VioRunner:
    """Runs an RgbdVio off the control thread (hardware: its own daemon thread) or inline (simulators / tests: deterministic).

    submit(gray, depth, intr, t, gyro=[(t, wx, wy, wz) camera-frame rad/s, ...]) never blocks and never raises: the frame
    goes into a one-slot mailbox (a newer frame replaces one that is still WAITING, never the one in work: the VIO then
    pairs the next frame with the last processed one, which is correct, only a longer step). The gyro samples go into a
    buffer; the worker integrates them between the previous PROCESSED frame and this one (so a dropped frame costs nothing).
    poll() returns the finished results, oldest first. Each result carries t / t_prev = capture times (move it to now with
    core.hist like every other delayed measurement)."""

    def __init__(self, vio, threaded=True, gyro_keep_s=2.0):
        import collections
        import threading
        self.vio, self.threaded, self.keep = vio, bool(threaded), float(gyro_keep_s)
        self.gyro = collections.deque()
        self.lock = threading.Lock()
        self.job = None
        self.done = collections.deque(maxlen=64)
        self.busy = False
        self.dropped = 0
        self.beat = time.monotonic()
        self.error = None
        self._stop = False
        self._ev = threading.Event()
        self.thread = None
        if self.threaded:
            self.thread = threading.Thread(target=self._loop, name="vio", daemon=True)
            self.thread.start()

    def add_gyro(self, samples):
        """Camera-frame gyro samples [(t, wx, wy, wz) rad/s] (every control step, also between depth frames)."""
        try:
            with self.lock:
                for s in samples or ():
                    if not self.gyro or s[0] > self.gyro[-1][0]:
                        self.gyro.append(tuple(float(x) for x in s[:4]))
                while self.gyro and self.gyro[0][0] < self.gyro[-1][0] - self.keep:
                    self.gyro.popleft()
        except Exception as e:                                # never take the caller down
            self.error = f"add_gyro: {e}"

    def submit(self, gray, depth, intr, t, gyro=None):
        try:
            self.add_gyro(gyro)
            with self.lock:
                if self.job is not None:
                    self.dropped += 1
                self.job = (gray, depth, intr, float(t))
            if self.threaded:
                self._ev.set()
            else:
                self._run_one()
        except Exception as e:                                # never take the caller down
            self.error = f"submit: {e}"

    def _gyro_R(self, t):
        t0 = self.vio.prev_t
        if t0 is None:
            return None
        with self.lock:
            sel = [s for s in self.gyro if t0 - 0.02 <= s[0] <= t + 0.02]
        return integrate_gyro(sel, t0, t) if len(sel) >= 2 else None

    def _run_one(self):
        with self.lock:
            job, self.job = self.job, None
        if job is None:
            return
        self.busy = True
        try:
            gray, depth, intr, t = job
            r = self.vio.update(gray, depth, intr, t, self._gyro_R(t))
            self.done.append(r)
        except Exception as e:                                # a bug in the VIO stops the VIO, not the rover
            self.error = f"{type(e).__name__}: {e}"
            self.vio.reset()
        finally:
            self.busy = False
            self.beat = time.monotonic()

    def _loop(self):
        while not self._stop:
            self._ev.wait(0.5)
            self._ev.clear()
            self.beat = time.monotonic()
            self._run_one()

    def poll(self):
        out = []
        while self.done:
            out.append(self.done.popleft())
        return out

    def close(self):
        self._stop = True
        self._ev.set()
        if self.thread is not None:
            self.thread.join(timeout=1.0)
