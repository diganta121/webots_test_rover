"""Optional ground-plane visual odometry.

Floor features are tracked between frames (Lucas-Kanade, forward-backward checked), back-projected onto the floor using
the camera height and pitch (this is where metric scale comes from, so calibrate camera.z_m / pitch_deg!) and the planar
rigid motion is fitted with RANSAC.  Needs a textured floor (sand is fine) and a camera that sees it (tilt it down a bit).
Output per frame: (dx, dy, dyaw) of the robot in its previous frame + quality.  vo.use_for_odometry feeds the pose filter.

With an aligned depth image and the attitude (update(..., depth, att)) every feature has its own 3D point: turned level with the IMU attitude of its picture,
the motion is right on slopes and over crests. The floor model is not: with the lens 0.6 m up, 1 deg of pitch between two pictures looks like 1 cm of driving,
and a slope ahead stretches every distance (Webots medium 2026-12-25: 0.9 m off). It is used only while the rover stands level (level=True).
"""
import math

import cv2
import numpy as np

from .mathutil import wrap
from .vision import to_gray


class GroundVO:
    def __init__(self, cfg, camera):
        self.cfg, self.c, self.cam = cfg, cfg["vo"], camera
        self.cam_full = camera
        self.mount = None                # (height m, pitch deg) measured by the depth camera's floor fit; None = camera.z_m / pitch_deg
        self.k = 1.0 / max(int(cfg["vo"].get("downscale", 1)), 1)   # work on a smaller image (720p webcam: 2 = 640x360)
        self._rev = None
        self._sync()
        self.prev = None
        self.prev_t = None
        self.prev_d = self.prev_att = None        # depth frame and attitude (roll, pitch) of the previous picture
        self.last = dict(ok=False, dx=0.0, dy=0.0, dth=0.0, inliers=0, n=0, ratio=0.0, speed=0.0, reason="no frame yet")
        self.anchor = None               # (time, picture, features, their distance): the picture the standstill check compares with
        self._turned = 0.0               # rad (+ = left): how far the view has turned from the start of this standstill to the anchor picture
        self.pose = np.zeros(3)          # integrated VO pose (pattern test / graphs)
        self.total = 0.0
        self.fail = 0

    def _sync(self):
        """Follow the one camera model (hfov slider / calibration / image size): re-derive the scaled copy when it changed."""
        if self._rev != self.cam_full.rev:
            self._rev = self.cam_full.rev
            self.cam = self.cam_full.scaled(self.k) if self.k < 1.0 else self.cam_full
            self.prev = None                      # the camera model changed: the next frame starts a new pair

    def _mount(self):
        return self.mount or (self.cfg["camera"]["z_m"], self.cfg["camera"]["pitch_deg"])

    def _ground(self, u, v):
        cc = self.cfg["camera"]
        z_m, pitch = self._mount()
        th = math.radians(pitch)
        xc, yc = self.cam.normalize(u, v)
        fwd = math.cos(th) - yc * math.sin(th)
        down = math.sin(th) + yc * math.cos(th)
        ok = down > 1e-3
        t = np.where(ok, z_m / np.where(ok, down, 1.0), 0.0)
        X, Y = fwd * t, -xc * t
        self._reach = X + abs(cc["x_m"])                       # distance ahead of the lens (max_range_m), whatever way the camera looks
        yaw = math.radians(float(cc.get("yaw_deg") or 0.0))    # points in the ROBOT frame: a camera that looks back sees the floor come the other way
        if yaw:
            c, s = math.cos(yaw), math.sin(yaw)
            X, Y = c * X - s * Y, s * X + c * Y
        return np.stack([X + cc["x_m"], Y + cc["y_m"]], 1), ok

    def reset_pose(self, pose=(0, 0, 0)):
        self.pose = np.array(pose, float)

    def _points(self, uv, d, att):
        """Pixels of the tracking image -> LEVEL robot frame (N, 3) from the depth image d (same lens, any size), and which are valid."""
        from .terrain.cloud import level_rotation
        xn, yn = self.cam.normalize(uv[:, 0], uv[:, 1])
        D = np.asarray(d.depth, np.float32)
        u, v = xn * d.fx + d.cx, yn * d.fy + d.cy
        h, w = D.shape
        i, j = np.floor(v).astype(int), np.floor(u).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < h - 1) & (j < w - 1)
        i, j = np.clip(i, 0, h - 2), np.clip(j, 0, w - 2)
        q = np.stack([D[i, j], D[i, j + 1], D[i + 1, j], D[i + 1, j + 1]], 1).astype(float)
        ok &= (q > 0.25).all(1) & (q < float(self.c.get("depth_max_m", 4.0))).all(1)
        q = 1.0 / np.maximum(q, 1e-3)                                   # inverse depth is linear on a plane
        ok &= (q.max(1) - q.min(1)) < 0.12 * q.mean(1)                  # an edge: the point belongs to neither side
        a, b = u - j, v - i
        z = 1.0 / ((1 - a) * (1 - b) * q[:, 0] + a * (1 - b) * q[:, 1] + (1 - a) * b * q[:, 2] + a * b * q[:, 3])
        cc = self.cfg["camera"]
        z_m, pitch = self._mount()
        th, yaw = math.radians(pitch), math.radians(float(cc.get("yaw_deg") or 0.0))
        X, Y, Z = z * (math.cos(th) - yn * math.sin(th)), -xn * z, z_m - z * (math.sin(th) + yn * math.cos(th))
        if yaw:
            X, Y = math.cos(yaw) * X - math.sin(yaw) * Y, math.sin(yaw) * X + math.cos(yaw) * Y
        P = np.stack([X + cc["x_m"], Y + cc["y_m"], Z], 1)
        return P @ level_rotation(*att).T, ok, z

    def _motion3d(self, a, b, depth, att, out):
        """Planar motion in the level frame from the 3D points of the features in both pictures."""
        A, oka, za = self._points(a, self.prev_d, self.prev_att)
        B, okb, zb = self._points(b, depth, att)
        ok = oka & okb
        out["n"] = int(ok.sum())
        if out["n"] < self.c["min_inliers"]:
            out["reason"] = f"only {out['n']} features with depth"
            return
        px = a[ok]
        A, B, tol = A[ok], B[ok], 0.015 + 0.008 * np.maximum(za, zb)[ok] ** 2
        dz = A[:, 2] - B[:, 2]
        dz0 = float(np.median(dz))
        flat = np.abs(dz - dz0) < tol                                   # height changes alike for everything that stands still
        rs, best = np.random.default_rng(0), None
        idx = np.nonzero(flat)[0]
        if len(idx) < self.c["min_inliers"]:
            out["reason"] = "the heights do not fit together"
            return
        pick = rs.integers(0, len(idx), (60, 2))
        for i0, i1 in pick:
            if i0 == i1:
                continue
            i = idx[[i0, i1]]
            R, tr = self._rigid(B[i, :2], A[i, :2])
            if R is None or abs(math.atan2(R[1, 0], R[0, 0])) > 0.6:
                continue
            inl = flat & (np.linalg.norm(A[:, :2] - (B[:, :2] @ R.T + tr), axis=1) < tol)
            if best is None or inl.sum() > best.sum():
                best = inl
        if best is None or best.sum() < self.c["min_inliers"]:
            out["reason"] = "RANSAC failed"
            return
        R, tr = self._rigid(B[best, :2], A[best, :2])
        mid = B[best, :2].mean(axis=0)
        dt = max(out["t"] - self.prev_t, 1e-3)
        res = np.linalg.norm(A[best, :2] - (B[best, :2] @ R.T + tr), axis=1)
        out.update(ok=True, dx=float(tr[0]), dy=float(tr[1]), dth=math.atan2(R[1, 0], R[0, 0]), inliers=int(best.sum()), ratio=float(best.mean()), reason="ok",
                   cx=float(mid[0]), cy=float(mid[1]), rms=float(np.sqrt((res ** 2).mean())), speed=float(math.hypot(tr[0], tr[1]) / dt * (1 if tr[0] >= 0 else -1)))
        # how well this picture can answer at all: parts of the picture with features (8 x 6), and how wide the points lie ACROSS their main direction
        # (all of them along one smooth wall: the motion along it is hardly seen)
        h, w = self.prev.shape
        cells = np.unique((px[best, 0] * 8 / w).astype(int) * 10 + (px[best, 1] * 6 / h).astype(int))
        out.update(cells=int(len(cells)), spread=float(math.sqrt(max(np.linalg.eigvalsh(np.cov(B[best, :2].T))[0], 0.0))))
        if out["ratio"] < self.c["min_ratio"]:
            out.update(ok=False, reason=f"inlier ratio {out['ratio']:.2f} (moving objects?)")
        if abs(out["speed"]) > float(self.c.get("max_speed_mps", 1.0)):
            out.update(ok=False, reason=f"{abs(out['speed']):.1f} m/s: faster than the rover can drive")

    def update(self, image, t, depth=None, att=None, level=True):
        """depth: DepthFrame of the same moment and lens, att: (roll, pitch) rad (ImuMount convention). Without them the floor model, and only when level."""
        c = self.c
        self._sync()
        use3d = depth is not None and att is not None and self.prev_d is not None and self.prev_att is not None
        self._now = (depth, att)
        g = to_gray(image)
        if self.k < 1.0:
            g = cv2.resize(g, (self.cam.width, self.cam.height), interpolation=cv2.INTER_AREA)
        out = dict(ok=False, dx=0.0, dy=0.0, dth=0.0, inliers=0, n=0, ratio=0.0, speed=0.0, reason="", t=float(t),
                   t_prev=None if self.prev_t is None else float(self.prev_t), cx=None, cy=None, mode="depth" if use3d else "floor")
        if self.prev is None or self.prev.shape != g.shape or t - self.prev_t > 1.0:
            self.prev_d, self.prev_att = self._now
        if self.prev is None or self.prev.shape != g.shape or t - self.prev_t > 1.0:
            self.prev, self.prev_t = g, t
            out["reason"] = "first frame"
            self.last = out
            return out
        if not use3d and not level:
            out["reason"] = "the ground is not level and there is no depth picture"
            self._finish(g, t, out)
            return out
        h, w = g.shape
        th = math.radians(self._mount()[1])
        v_top = int(self.cam.cy + self.cam.fy * math.tan(math.radians(c["min_depression_deg"]) - th))
        mask = np.zeros_like(g)
        mask[(0 if use3d else min(max(v_top, 0), h - 1)):, :] = 255
        roi = self.prev[min(max(v_top, 0), h - 1):, :]
        tex = float(cv2.GaussianBlur(roi, (0, 0), 2.0).std()) if roi.size else 0.0
        if tex < c.get("min_texture", 3.0):                  # sensor noise alone gives 'features' that track as zero motion
            out["reason"] = f"floor too uniform for visual odometry (texture {tex:.1f})"
            self._finish(g, t, out)
            return out
        p0 = cv2.goodFeaturesToTrack(self.prev, c["max_features"], 0.01, 8, mask=mask)
        if p0 is None or len(p0) < c["min_inliers"]:
            out["reason"] = "no floor features (camera must see the floor)"
            self._finish(g, t, out)
            return out
        p1, st, _ = cv2.calcOpticalFlowPyrLK(self.prev, g, p0, None, winSize=(21, 21), maxLevel=3)
        back, st2, _ = cv2.calcOpticalFlowPyrLK(g, self.prev, p1, None, winSize=(21, 21), maxLevel=3)
        good = (st.ravel() == 1) & (st2.ravel() == 1) & (np.hypot(*(p0 - back).reshape(-1, 2).T) < 0.8)
        a, b = p0.reshape(-1, 2)[good], p1.reshape(-1, 2)[good]
        out["n"] = int(len(a))
        if len(a) < c["min_inliers"]:
            out["reason"] = f"only {len(a)} tracked features"
            self._finish(g, t, out)
            return out
        if use3d:
            self._motion3d(a, b, depth, att, out)
            self._finish(g, t, out)
            return out
        A, oka = self._ground(a[:, 0], a[:, 1])
        ra = self._reach
        B, okb = self._ground(b[:, 0], b[:, 1])
        ok = oka & okb & (ra < c["max_range_m"]) & (self._reach < c["max_range_m"])
        A, B = A[ok], B[ok]
        if len(A) < c["min_inliers"]:
            out["reason"] = "too few ground points"
            self._finish(g, t, out)
            return out
        rs = np.random.default_rng(0)
        best_in = None
        for _ in range(40):
            i = rs.choice(len(A), 2, replace=False)
            R, tr = self._rigid(B[i], A[i])
            if R is None:
                continue
            inl = np.linalg.norm(A - (B @ R.T + tr), axis=1) < c["inlier_m"]
            if best_in is None or inl.sum() > best_in.sum():
                best_in = inl
        if best_in is None or best_in.sum() < c["min_inliers"]:
            out["reason"] = "RANSAC failed"
            self._finish(g, t, out)
            return out
        R, tr = self._rigid(B[best_in], A[best_in])      # previous-frame coordinates of the new robot pose
        tr = tr * float(c.get("scale", 1.0))             # vo.scale: last-resort correction of the metric scale (the camera model should be right first)
        dth = math.atan2(R[1, 0], R[0, 0])
        dt = max(t - self.prev_t, 1e-3)
        mid = B[best_in].mean(axis=0) * float(c.get("scale", 1.0))      # centre of the features, new robot frame (odomfuse keeps the IMU turn)
        out.update(cx=float(mid[0]), cy=float(mid[1]))
        out.update(ok=True, dx=float(tr[0]), dy=float(tr[1]), dth=dth, inliers=int(best_in.sum()), ratio=float(best_in.mean()),
                   speed=float(math.hypot(tr[0], tr[1]) / dt * (1 if tr[0] >= 0 else -1)), reason="ok")
        if out["ratio"] < c["min_ratio"]:
            out.update(ok=False, reason=f"inlier ratio {out['ratio']:.2f} (moving objects / bad calibration?)")
        if abs(out["speed"]) > float(c.get("max_speed_mps", 1.0)):      # 2026-12-22: 4.2 m/s while the rover was lifted
            out.update(ok=False, reason=f"{abs(out['speed']):.1f} m/s: faster than the rover can drive (moved by hand, or a bad match)")
        self._finish(g, t, out)
        return out

    @staticmethod
    def _rigid(P, Q):
        """R, t with Q ~ R P + t (2D Kabsch)."""
        pc, qc = P.mean(axis=0), Q.mean(axis=0)
        H = (P - pc).T @ (Q - qc)
        if np.abs(H).max() < 1e-9:
            return None, None
        U, _, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[-1] *= -1
            R = Vt.T @ U.T
        return R, qc - R @ pc

    def _new_anchor(self, g, t):
        """Strong corners only (sensor noise on a dark or plain picture has none), each with its distance; unknown distance counts as still_far_m."""
        c, self.anchor, self._turned = self.c, None, 0.0
        e = cv2.cornerMinEigenVal(cv2.GaussianBlur(g, (0, 0), 1.0), 5)
        p = cv2.goodFeaturesToTrack(g, 120, 0.01, 12, mask=(e > float(c["still_corner"])).astype(np.uint8) * 255)
        if p is None or len(p) < int(c["still_min"]):
            return
        z, uv, d = np.full(len(p), float(c["still_far_m"])), p.reshape(-1, 2), self._now[0]
        if d is not None:
            xn, yn = self.cam.normalize(uv[:, 0], uv[:, 1])
            D = np.asarray(d.depth, np.float32)
            j, i = np.round(xn * d.fx + d.cx).astype(int), np.round(yn * d.fy + d.cy).astype(int)
            k = (i >= 0) & (j >= 0) & (i < D.shape[0]) & (j < D.shape[1])
            q = np.nan_to_num(D[i[k], j[k]])
            z[k] = np.where(q > 0.1, q, z[k])
        self.anchor = (t, g, p, z)

    def _standing(self, g, t):
        """Has the rover moved since the anchor picture? Needs no depth: a rover wedged in a crater sees too little of it for an answer in metres, and the wheels counted 11 m of driving
        on the spot (Webots medium, realistic, 2026-12-25). None = cannot say or it moves; else dict(t0, t, need_m, turn): nothing in the picture has moved, and driving need_m would have
        shown; turn = how far the view has turned since the standstill began (rad, + = left). The shift all features share (the body rocks) is taken out; driving spreads them. An unchanged picture is a frozen camera, not a standing rover."""
        c, a = self.c, self.anchor
        if a is None or a[1].shape != g.shape or not 0.0 < t - a[0] <= float(c["still_max_s"]) + 1.0:
            self._new_anchor(g, t)
            return None
        if self.prev is not None and self.prev.shape == g.shape and not cv2.absdiff(self.prev, g).any():
            return None
        p1, st, _ = cv2.calcOpticalFlowPyrLK(a[1], g, a[2], None, winSize=(21, 21), maxLevel=2)
        k = st.ravel() == 1
        u, f = a[2].reshape(-1, 2), None
        if k.sum() >= max(int(c["still_min"]), 0.8 * len(u)):
            f = (p1.reshape(-1, 2) - u)[k]
            m = np.median(f, axis=0)
            quiet = np.hypot(*(f - m).T) < float(c["still_px"])
        if f is None or np.hypot(*m) > 10.0 or quiet.mean() < 0.8:
            self._new_anchor(g, t)
            return None
        w = (u[k] - (self.cam.cx, self.cam.cy)) / a[3][k, None]                 # pixels each feature would move per metre driven forward
        need = np.sort(3.0 * float(c["still_px"]) / np.maximum(np.hypot(*(w - np.median(w, axis=0)).T), 1e-6)[quiet])
        cells = len(np.unique((u[k][quiet][:, 0] * 8 / g.shape[1]).astype(int) * 10 + (u[k][quiet][:, 1] * 6 / g.shape[0]).astype(int)))
        turn = self._turned + math.atan(float(m[0]) / (self.cam.fx * math.cos(math.radians(self._mount()[1]))))
        if t - a[0] > float(c["still_max_s"]):                  # the light changes slowly: compare with a new picture from here on
            self._new_anchor(g, t)
            self._turned = turn
        v = u[k][quiet]
        quarters = len(np.unique((v[:, 0] > 0.5 * g.shape[1]) * 2 + (v[:, 1] > 0.5 * g.shape[0])))
        if len(need) < int(c["still_min"]) or cells < int(c["still_cells"]) or quarters < 3:         # an arm along one side fills two quarters of the picture
            return None
        return dict(t0=float(a[0]), t=float(t), need_m=float(need[len(need) // 2]), turn=turn)

    def _finish(self, g, t, out):
        try:
            drives = out["ok"] and out["mode"] == "depth" and abs(out["speed"]) > 0.08               # seen to drive: nothing to check (saves the time)
            self.anchor = None if drives else self.anchor
            out["still"] = self._standing(g, t) if self.c.get("still_check") and not drives else None
        except cv2.error:
            out["still"] = None
        if out["ok"]:
            d = np.array([out["dx"], out["dy"], out["dth"]])
            c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
            self.pose = np.array([self.pose[0] + c * d[0] - s * d[1], self.pose[1] + s * d[0] + c * d[1], wrap(self.pose[2] + d[2])])
            self.total += math.hypot(d[0], d[1])
            self.fail = 0
        else:
            self.fail += 1
        self.prev, self.prev_t = g, t
        self.prev_d, self.prev_att = self._now
        self.last = out


class VisualGyro:
    """Yaw rate from the camera alone (no IMU at stage 1): the median horizontal bearing change of features tracked
    anywhere in the image. A pure rotation moves every feature by the same bearing; forward motion spreads them
    symmetrically, so the median is robust. Lower priority than the IMU; used to count search turns and as the
    heading source of the command-model odometry when there is no IMU."""

    def __init__(self, cfg, camera, width=320):
        self.cfg = cfg
        self.cam_full, self.width = camera, width
        self._rev = None
        self.prev = None
        self._sync()
        self.prev_t = None
        self.last = dict(ok=False, dth=0.0, rate=0.0, n=0, reason="no frame yet")

    def _sync(self):
        if self._rev != self.cam_full.rev:
            self._rev = self.cam_full.rev
            self.cam = self.cam_full.scaled(min(1.0, self.width / float(self.cam_full.width)))
            self.prev = None                      # new camera model / size: start a new frame pair

    def update(self, image, t):
        self._sync()
        g = to_gray(image)
        if g.shape[1] != self.cam.width:
            g = cv2.resize(g, (self.cam.width, self.cam.height), interpolation=cv2.INTER_AREA)
        out = dict(ok=False, dth=0.0, rate=0.0, n=0, reason="")
        if self.prev is None or self.prev.shape != g.shape or t - self.prev_t > 0.6:
            self.prev, self.prev_t = g, t
            out["reason"] = "first frame"
            self.last = out
            return out
        p0 = cv2.goodFeaturesToTrack(self.prev, 90, 0.02, 7)
        if p0 is None or len(p0) < 12:
            out["reason"] = "too few features"
            self.prev, self.prev_t, self.last = g, t, out
            return out
        # minEigThreshold drops points on straight edges (a horizon line cannot show sideways motion: aperture problem);
        # the backward track drops points that do not come back to where they started
        lk = dict(winSize=(15, 15), maxLevel=3, minEigThreshold=2e-3)
        p1, st, _ = cv2.calcOpticalFlowPyrLK(self.prev, g, p0, None, **lk)
        p0b, st2, _ = cv2.calcOpticalFlowPyrLK(g, self.prev, p1, None, **lk)
        ok = (st.ravel() == 1) & (st2.ravel() == 1) & (np.hypot(*(p0 - p0b).reshape(-1, 2).T) < 0.7)
        a, b = p0.reshape(-1, 2)[ok], p1.reshape(-1, 2)[ok]
        if len(a) < 12:
            out["reason"] = "tracking lost (too few corner-like features)"
            self.prev, self.prev_t, self.last = g, t, out
            return out
        if float(np.std(a[:, 0])) < 0.08 * g.shape[1]:
            out["reason"] = "features bunched in one spot"
            self.prev, self.prev_t, self.last = g, t, out
            return out
        d = np.arctan(self.cam.normalize(b[:, 0], b[:, 1])[0]) - np.arctan(self.cam.normalize(a[:, 0], a[:, 1])[0])
        med = float(np.median(d))
        agree = float(np.mean(np.abs(d - med) < math.radians(0.6)))
        dt = max(t - self.prev_t, 1e-3)
        out.update(n=int(len(a)), agree=round(agree, 2))
        if agree >= 0.45:
            out.update(ok=True, dth=med, rate=med / dt, reason="ok")
        else:
            out["reason"] = f"features disagree ({agree:.2f}): moving objects or strong parallax"
        self.prev, self.prev_t, self.last = g, t, out
        return out
