"""Depth-based marker and field-of-view check (v8 CAL).

The depth camera measures the distance to the flat tag board directly. The tag's own range comes from the pose solution and depends
on `vision.tag_size_m` and the colour camera's focal length: z_tag ~ fx * tag_size / side_px. So

    ratio = z_tag / z_depth      (both are z along the camera axis, tag centre)

is 1 when tag size and focal length agree with the depth camera. A ratio away from 1 says "one of tag size / focal length / depth scale
is wrong"; WHICH one follows from what is trusted (a factory / calibrated camera model -> the tag size, a tape-measured tag -> the focal
length) and from an independent field-of-view check that needs neither the tag size nor the depth: the tag's bearing change over a
pivot measured by the gyro (`fov_from_rotation`). Several distances separate a scale error (ratio constant) from an offset (depth or
camera-position error: ratio varies with range).

Pure functions + `TagDepthWatch` (the live check in the core, off the control path: a median over a few hundred pixels per tag fix).
"""
import collections
import math

import cv2
import numpy as np


def quad_depth(depth, corners_px, cam, dfr, shrink=0.6):
    """Median depth (m) of the (shrunk) tag quad in the depth image.

    corners_px: the four detected corners in COLOUR pixels. The depth image is registered to the colour image (RealSense aligned stream
    / Webots / the simulator) but may have another size: pixels are carried over through the normalised ray with the depth intrinsics
    (dfr.fx, fy, cx, cy). Returns (median_m, valid_frac, spread) or None. spread = MAD / median (a flat board is far below 0.05)."""
    c = np.asarray(corners_px, float).reshape(-1, 2)
    if len(c) != 4 or depth is None:
        return None
    h, w = depth.shape
    if dfr is not None and dfr.fx > 0:
        xn, yn = cam.normalize(c[:, 0], c[:, 1])
        q = np.stack([np.asarray(xn, float) * dfr.fx + dfr.cx, np.asarray(yn, float) * dfr.fy + dfr.cy], 1)
    else:
        q = c * np.array([w / float(cam.width), h / float(cam.height)])
    ctr = q.mean(axis=0)
    q = ctr + (q - ctr) * float(shrink)
    mask = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(mask, np.round(q).astype(np.int32), 1)
    n = int(mask.sum())
    if n < 6:
        return None
    v = depth[mask > 0].astype(float)
    ok = np.isfinite(v) & (v > 0)
    if ok.sum() < 6:
        return 0.0, ok.sum() / float(n), 1.0
    v = v[ok]
    med = float(np.median(v))
    return med, ok.sum() / float(n), float(np.median(np.abs(v - med)) / max(med, 1e-6))


def sample_from_obs(o, depth_frame, cam, c, depth_scale=1.0):
    """One comparison of tag `o` (TagObs) with the depth frame. Returns a dict or None when the tag cannot be used (the reason is in
    `why` of the second value)."""
    if not o.cam_xyz or len(o.cam_xyz) < 3:
        return None, "no camera-frame pose"
    zt = float(o.cam_xyz[2])
    if not (float(c["min_range_m"]) <= zt <= float(c["max_range_m"])):
        return None, f"tag range {zt:.2f} m outside {c['min_range_m']:g}-{c['max_range_m']:g} m"
    if not o.corners_px or len(o.corners_px) != 4:
        return None, "no corners"
    q = quad_depth(depth_frame.depth, o.corners_px, cam, depth_frame, float(c["quad_shrink"]))
    if q is None:
        return None, "tag outside the depth image"
    zd, frac, spread = q
    if frac < float(c["min_valid_frac"]) or zd <= 0:
        return None, f"only {frac * 100:.0f} % of the tag has depth"
    if spread > float(c["max_spread"]):
        return None, f"depth inside the tag is not flat (spread {spread * 100:.1f} %)"
    zd *= float(depth_scale)
    return dict(id=o.id, z_tag=zt, z_depth=zd, ratio=zt / zd, size_px=float(o.size_px), spread=spread, valid=frac,
                u=float(o.center_px[0]), v=float(o.center_px[1]), view=float(o.view_angle)), ""


def fov_from_rotation(u1, u2, dyaw_rad, cam):
    """Focal length (px) from a tag seen at pixel columns u1 and u2 before / after a pivot of dyaw_rad (gyro). Needs neither the tag size
    nor the depth. Bisection on atan(a / fx) - atan(b / fx) = dyaw with a, b the (undistorted) column offsets in pixels. None if the two
    columns are too close or on the same side so that the equation is ambiguous."""
    xn1, _ = cam.normalize(u1, cam.cy)
    xn2, _ = cam.normalize(u2, cam.cy)
    a, b = float(xn1) * cam.fx, float(xn2) * cam.fx          # offsets in pixels at the CURRENT focal length
    d = abs(dyaw_rad)
    if d < math.radians(8.0) or abs(a - b) < 20.0:
        return None
    if dyaw_rad < 0:
        a, b = b, a
    # tag bearing = atan(x / fx) moves by dyaw (rotation CCW moves a left-bearing tag to the right of the image: sign handled by the caller)
    g = lambda fx: abs(math.atan(a / fx) - math.atan(b / fx)) - d                   # noqa: E731
    lo, hi = (50.0, 20000.0) if a * b <= 0 else (math.sqrt(abs(a * b)) * 1.0001, 20000.0)
    if g(lo) * g(hi) > 0:
        return None
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if g(lo) * g(mid) <= 0:
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)


def solve(samples, cam, tag_size_m, trust="auto", fx_rot=None, tape=None, c=None):
    """Combine the samples taken at one or more positions into a verdict.

    samples: list of sample dicts (`sample_from_obs`); trust: "focal" (colour model is factory / calibrated -> blame the tag size),
    "tag" (the printed tag was measured with a tape -> blame the focal length), or "auto" (decided by fx_rot: the independent
    pivot-based focal length; without it the tag size is blamed because the placeholder 0.2683 / 0.40 is the likelier culprit).
    tape: optional tape-measured distance to the tag at the LAST position (checks the depth scale itself).
    Returns dict(status, ratio, spread_pct, n, offset_m, blame, fix{path: value}, text, ...)."""
    c = c or {}
    warn_r, fail_r = float(c.get("warn_ratio", 0.06)), 2.0 * float(c.get("warn_ratio", 0.06))
    out = dict(n=len(samples), fix={}, blame=None, text="", status="fail", ratio=None, spread_pct=None, offset_m=None, depth_scale=None, fx_ratio=None)
    if len(samples) < 3:
        out["text"] = f"only {len(samples)} usable comparison(s): hold the tag 1-3 m in front of the camera, facing it, and keep the rover still"
        return out
    r = np.array([s["ratio"] for s in samples])
    ratio = float(np.median(r))
    spread = float(np.median(np.abs(r - ratio)))
    out.update(ratio=round(ratio, 4), spread_pct=round(spread * 100, 2))
    zd = np.array([s["z_depth"] for s in samples])
    zt = np.array([s["z_tag"] for s in samples])
    if np.ptp(zd) > 0.4 and len(samples) >= 6:               # several distances: z_tag = a * z_depth + b separates a scale from an offset
        a, b = np.polyfit(zd, zt, 1)
        out["offset_m"] = round(float(b), 3)
        out["scale_a"] = round(float(a), 4)
    if tape:
        out["depth_scale"] = round(float(tape) / float(np.median(zd[-max(3, len(zd) // 3):])), 4)
    err = abs(ratio - 1.0)
    if spread > 0.5 * warn_r + 0.01:
        out["status"] = "warn"
        out["text"] = (f"the comparison is noisy (scatter {spread * 100:.1f} %): hold still, keep the tag flat to the camera and well lit, then repeat. "
                       f"Median tag range / depth = {ratio:.3f}")
        return out
    if err <= warn_r:
        out["status"] = "pass"
        out["text"] = f"tag range agrees with the depth camera within {err * 100:.1f} % (scatter {spread * 100:.1f} %, {len(samples)} samples)"
        if out["offset_m"] is not None and abs(out["offset_m"]) > 0.05:
            out["status"] = "warn"
            out["text"] += f"; but the range-dependent part is {out['offset_m'] * 100:+.0f} cm: camera.x_m / depth.x_m of the two cameras differ from the real mount"
        return out
    out["status"] = "warn" if err <= fail_r else "fail"
    fx_ratio = None
    if fx_rot:
        fx_ratio = fx_rot / cam.fx                            # focal length from the pivot test / the config one
        out["fx_ratio"] = round(float(fx_ratio), 4)
    blame = trust
    if trust == "auto":
        if fx_ratio is not None and abs(fx_ratio * ratio - 1.0) < 0.5 * err + 0.02 and abs(fx_ratio - 1.0) > 0.5 * err:
            blame = "tag"                                     # the pivot test independently says the focal length is off by what explains the ratio
        else:
            blame = "focal"
    out["blame"] = "focal length (camera.hfov_rad)" if blame == "tag" else "tag size (vision.tag_size_m)"
    if blame == "tag":
        fx_new = cam.fx / ratio
        hfov = 2.0 * math.atan2(cam.width / 2.0, fx_new)
        out["fix"]["camera.hfov_rad"] = round(hfov, 4)
        out["text"] = (f"tag range / depth = {ratio:.3f}: the printed tag is trusted, so the focal length is {abs(1 - 1 / ratio) * 100:.0f} % off. "
                       f"Set camera.hfov_rad {hfov:.4f} (was {cam.hfov:.4f}). A factory / calibration-file camera model ignores that key: then the tag size is the cause")
    else:
        s_new = float(tag_size_m) / ratio
        out["fix"]["vision.tag_size_m"] = round(s_new, 4)
        out["text"] = (f"tag range / depth = {ratio:.3f}: the camera model is trusted, so vision.tag_size_m is {abs(1 - 1 / ratio) * 100:.0f} % off. "
                       f"Set vision.tag_size_m {s_new:.4f} (was {tag_size_m:.4f}); measure the printed black square with a ruler to confirm")
    if out["depth_scale"] is not None and abs(out["depth_scale"] - 1.0) > 0.03:
        out["text"] += (f". The tape says the depth camera reads {abs(out['depth_scale'] - 1) * 100:.0f} % {'short' if out['depth_scale'] > 1 else 'long'}: "
                        f"tagdepth.depth_scale {out['depth_scale']:.3f} (apply it first, then repeat this check)")
    return out


class TagDepthWatch:
    """Live check in the core: every tag fix with the rover (nearly) still is compared with the depth image. `observe` is cheap (a median
    over the shrunk quad). `problem()` is the text for the problems list or ''."""

    def __init__(self, cfg, cam, log):
        self.c = cfg["tagdepth"]
        self.cam = cam
        self.log = log
        self.cfg = cfg
        self.ratios = collections.deque(maxlen=60)
        self.times = collections.deque(maxlen=60)
        self.skipped = collections.Counter()
        self.last = None

    def observe(self, obs, t_img, depth_frame, speed, depth_scale=1.0):
        c = self.c
        if not c.get("aligned", True) or depth_frame is None or not obs:
            return
        if speed > float(c["max_speed_mps"]) or abs(float(depth_frame.t) - float(t_img)) > float(c["max_depth_dt_s"]):
            self.skipped["moving / out of sync"] += 1
            return
        for o in obs:
            smp, why = sample_from_obs(o, depth_frame, self.cam, c, depth_scale)
            if smp is None:
                self.skipped[why.split(" ")[0] + " ..."] += 1
                continue
            self.ratios.append(smp["ratio"])
            self.times.append(float(t_img))
            self.last = smp

    def stats(self):
        n = len(self.ratios)
        if n == 0:
            return dict(n=0)
        r = np.array(self.ratios)
        return dict(n=n, ratio=round(float(np.median(r)), 3), scatter_pct=round(float(np.median(np.abs(r - np.median(r))) * 100), 2))

    def now(self, t, window_s=3.0):
        """stats() + now, now_n: median ratio of the last seconds only (the depth may have gone wrong after the older samples)."""
        r = [q for q, ti in zip(self.ratios, self.times) if 0.0 <= t - ti <= window_s]
        return dict(self.stats(), now_n=len(r), now=float(np.median(r)) if r else None)

    def problem(self):
        st = self.stats()
        if st["n"] < int(self.c["min_samples"]):
            return ""
        err = abs(st["ratio"] - 1.0)
        if err <= float(self.c["warn_ratio"]) or st["scatter_pct"] > 100 * float(self.c["warn_ratio"]):
            return ""
        return (f"tag range disagrees with the depth camera by {err * 100:.0f} % (tag range / depth {st['ratio']:.2f}, {st['n']} samples): "
                "vision.tag_size_m, the camera field of view or the depth scale is wrong. Run the self-test step 'Depth marker and field of view'")
