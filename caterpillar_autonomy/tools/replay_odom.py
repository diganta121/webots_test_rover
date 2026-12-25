#!/usr/bin/env python3
"""Camera odometry, odometry fusion and IMU statistics on a REAL recording, offline (docs/REAL_DATA_ODOMETRY.md).

    python tools/replay_odom.py extract recordings/20261216_175558_hardware_stage6 --out rec.npz   # slow, once: reads the pictures
    python tools/replay_odom.py report rec.npz                                                     # the numbers of the document
    python tools/replay_odom.py extract REC --out part.npz --start 0 --secs 60                     # a part

extract reads ticks.pkl as a stream (one tick in memory at a time) and never writes to the recording. For every picture the core would use (at most vo.max_hz, with a
depth picture within 35 ms) it runs GroundVO: `depth` (3D points + attitude), `floor` (flat floor, camera mount MEASURED from the depth picture), `floorcfg` (flat
floor, camera mount as configured on the rover), and `long`: depth mode against the picture about --long seconds earlier. The long one crosses the same way in ONE
step, so errors that add up picture by picture show as a difference. It also searches the tags: a fixed tag gives the true motion between two sightings.
report: usability, standing drift, scale, fusion (autonomy/odomfuse.py) and IMU numbers. The recordings of 2026-12 have no wheel counts: wheels in the fusion part
are SYNTHETIC (the reference motion with a chosen error); everything else in it is measured.
"""
import argparse
import collections
import copy
import json
import math
import os
import pickle
import sys
import tempfile

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="rodom_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="rodom_data_"))
sys.path.insert(0, ROOT)

from autonomy.config import load_config  # noqa: E402
from autonomy.imu import ImuMount  # noqa: E402
from autonomy.odomfuse import OdomFuse, vo_measurement  # noqa: E402

MODES = ("depth", "floor", "floorcfg", "long")
VO_KEYS = ("ok", "dx", "dy", "dth", "inliers", "n", "ratio", "rms", "cells", "spread", "cx", "cy", "t_prev", "reason")
NAN = float("nan")
DEPTH_MATCH_S = 0.035                       # as AutonomyCore._front_vo


def records(path):
    """The dicts of ticks.pkl one by one (our own recorder's file); stops at a half-written last tick."""
    with open(os.path.join(path, "ticks.pkl"), "rb") as f:
        while True:
            try:
                yield pickle.load(f)
            except (EOFError, pickle.UnpicklingError):
                return


def config_for(meta):
    """Today's hardware settings with the camera and IMU mount the rover had when it was recorded."""
    c = meta["cfg"]
    keep = dict(camera=("width", "height", "hfov_rad", "x_m", "y_m", "z_m", "pitch_deg", "yaw_deg"), imu=("mount_matrix", "yaw_sign", "gyro_scale"),
                vision=("tag_size_m",))
    ov = {k: {q: c[k][q] for q in keys if q in c[k]} for k, keys in keep.items() if k in c}
    ov["vo"] = {"enabled": True}
    return load_config(profile="hardware", stage=6, overrides=ov)


def fit_floor(d, z0=0.65):
    """Plane through the lower half of a depth picture: dict(z_m, pitch_deg (+ = camera looks down), roll_deg (+ = left side up), rms) or None."""
    D = np.asarray(d.depth, float)
    h, w = D.shape
    v, u = np.mgrid[int(0.55 * h):h:2, 0:w:2]
    z = D[v, u]
    ok = (z > 0.4) & (z < 3.0)
    if ok.sum() < 200:
        return None
    z = z[ok]
    P = np.stack([z, -(u[ok] - d.cx) / d.fx * z, -(v[ok] - d.cy) / d.fy * z], 1)      # forward, left, up of the lens
    slopes = np.tan(np.radians(np.arange(-16, 17, 4)))                                # which tilt puts most points at the expected height
    keep = np.abs(P[:, 2] - max(slopes, key=lambda q: (np.abs(P[:, 2] - q * P[:, 0] + z0) < 0.08).sum()) * P[:, 0] + z0) < 0.15
    e = a = b = c = None
    for tol in (0.05, 0.025, 0.02):
        if keep.sum() < 200:
            return None
        A = np.column_stack([P[keep, 0], P[keep, 1], np.ones(keep.sum())])
        a, b, c = np.linalg.lstsq(A, P[keep, 2], rcond=None)[0]
        e = P[:, 2] - (a * P[:, 0] + b * P[:, 1] + c)
        keep = np.abs(e) < tol
    if keep.mean() < 0.4:
        return None
    # floor in the camera frame: up = a * forward + b * left + c. It falls away ahead when the camera looks up, comes up when it looks down
    n = math.sqrt(1 + a * a + b * b)
    return dict(z_m=-c / n, pitch_deg=math.degrees(math.atan(a)), roll_deg=math.degrees(math.atan(-b)), rms=float(np.sqrt((e[keep] ** 2).mean())))


class _Mount:
    attitude = ImuMount.attitude

    def __init__(self, R):
        self.R_rs = np.asarray(R, float).reshape(3, 3)


class Attitude:
    """(roll, pitch, unwrapped yaw) of the robot at any time from every IMU sample."""

    def __init__(self, imu, mount, sign=1.0):
        o = np.argsort(imu[:, 0], kind="stable")
        self.t = imu[o, 0]
        a = np.array([mount.attitude(q) for q in imu[o, 1:5]]) if len(o) else np.zeros((0, 3))
        self.roll, self.pitch, self.yaw = a[:, 0], a[:, 1], sign * np.unwrap(a[:, 2])

    def at(self, t):
        return tuple(np.interp(t, self.t, q) for q in (self.roll, self.pitch, self.yaw))


# -------------------------------------------------------------------------------------------------------------------- extract
def extract(path, out, start=0.0, secs=None, long_s=1.0, tags=True, quiet=False, att_age=0.0):
    """att_age: level every picture with the attitude of this many seconds earlier (what the rover has when its IMU data come late)."""
    import cv2

    from autonomy.vision import CameraModel, TagDetector, to_gray
    from autonomy.vo import GroundVO
    with open(os.path.join(path, "meta.json"), encoding="utf-8") as f:
        meta = json.load(f)
    cfg = config_for(meta)
    mount, sign = ImuMount(cfg), float(cfg["imu"].get("yaw_sign", 1.0))
    k_small = 1.0 / max(int(cfg["vo"].get("downscale", 1)), 1)
    vcfg = copy.deepcopy({k: v for k, v in cfg.items() if k in ("vo", "camera")})
    vcfg["vo"]["downscale"] = 1                                  # the picture is shrunk once here for all modes
    max_gap = 1.0 / float(cfg["vo"].get("max_hz", 10.0)) - 0.01
    ticks, imu, rows, tagrows, floors = [], [], [], [], []
    wait, depths, past = collections.deque(), collections.deque(maxlen=12), collections.deque()
    recent = collections.deque(maxlen=400)                       # (t, roll, pitch) of the last IMU samples
    st = dict(cam=None, small=None, det=None, fitted=None, ran=-math.inf)
    vo = {}

    def attitude(t):
        if not recent or t > recent[-1][0] + 0.05:
            return None
        a = np.array(recent)
        return float(np.interp(t, a[:, 0], a[:, 1])), float(np.interp(t, a[:, 0], a[:, 2]))

    def picture(t_img, t_tick, jpg):
        d = min(depths, key=lambda q: abs(q.t - t_img)) if depths else None
        if t_img - st["ran"] < max_gap or d is None or abs(d.t - t_img) > DEPTH_MATCH_S:
            return
        st["ran"] = t_img
        full = to_gray(cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR))
        g = cv2.resize(full, (st["small"].width, st["small"].height), interpolation=cv2.INTER_AREA) if k_small < 1.0 else full
        att, fl = attitude(t_img - att_age), fit_floor(d, st["fitted"][0])
        for m in MODES:
            if m not in vo:
                vo[m] = GroundVO(vcfg, st["small"])
            vo[m].mount = None if m == "floorcfg" else st["fitted"]
        row = dict(t=t_img, t_tick=t_tick, sharp=float(cv2.Laplacian(g, cv2.CV_32F).var()), bright=float(g.mean()),
                   tex=float(cv2.GaussianBlur(g[int(0.55 * g.shape[0]):], (0, 0), 2.0).std()),
                   valid=float((np.nan_to_num(d.depth) > 0.25).mean()), dt_depth=d.t - t_img, att=att is not None,
                   fit=[fl[q] for q in ("z_m", "pitch_deg", "roll_deg", "rms")] if fl else [NAN] * 4)
        for m in ("depth", "floor", "floorcfg"):
            q = vo[m].update(g, t_img, d if m == "depth" else None, att if m == "depth" else None)
            if m == "depth" and q["mode"] != "depth" and q["reason"] != "first frame":
                q = dict(q, ok=False, reason="no attitude for this picture")
            row[m] = q
        while len(past) > 1 and t_img - past[1][1] >= long_s:
            past.popleft()
        if past and att is not None and 0.6 * long_s < t_img - past[0][1] < 3.0 * long_s:
            v = vo["long"]
            v._sync()
            v.prev, _, v.prev_d, v.prev_att = past[0]
            v.prev_t = t_img - 0.9                               # update() starts anew after 1 s; the true time goes in below
            row["long"] = dict(v.update(g, t_img, d, att), t_prev=past[0][1])
        if att is not None:
            past.append((g, t_img, d, att))
        rows.append(row)
        if tags:
            st["det"] = st["det"] or TagDetector(cfg, st["cam"])
            for o in st["det"].observe(full, t_img):
                tagrows.append([t_img, o.id, *o.cam_xyz, o.size_px, o.quality, o.err, depth_at(d, st["cam"], o), o.normal_heading])

    t0 = None
    for n, x in enumerate(records(path)):
        f = x["f"]
        t0 = f["t"] if t0 is None else t0
        if f["t"] - t0 < start:
            continue
        if secs is not None and f["t"] - t0 > start + secs:
            break
        c, d = x["cmd"], f["depth"] if f["depth_new"] else None
        g = f["aux"].get("cam_gravity") or (NAN,) * 4
        ticks.append([f["t"], f["image_t"] or NAN, d.t if d is not None else NAN, c["v"], c["w"], c["pwm_override"] or 0, *(x["pose"] or (NAN,) * 3),
                      bool(f["link_ok"]), bool(f["manual"]), *g[1:4]])
        for s in f["imu_batch"] or ([f["imu"]] if f["imu"] else []):
            imu.append([s.t, *s.q, *(s.gyro or (NAN,) * 3), *(s.acc or (NAN,) * 3), f["t"]])
            r, p, _ = mount.attitude(s.q)
            recent.append((s.t, r, p))
        if d is not None:
            depths.append(d)
            q = fit_floor(d) if len(floors) < 60 else None
            if q:
                floors.append((q["z_m"], q["pitch_deg"]))
                st["fitted"] = tuple(float(v) for v in np.median(np.array(floors), 0))
        if st["cam"] is None and f["aux"].get("cam_intr"):
            w, h, *k = f["aux"]["cam_intr"]
            st["cam"] = CameraModel(int(w), int(h), *k)
            st["small"] = st["cam"].scaled(k_small)
        if f["image"] is not None and st["cam"] is not None:
            wait.append((f["image_t"] or f["t"], f["t"], f["image"]))
        # a picture waits until the attitude and the depth of its moment have come in (the IMU data arrived 0.3 s late on the rover)
        while wait and st["fitted"] and (f["t"] - wait[0][0] > 1.2 or (recent and recent[-1][0] >= wait[0][0] and depths and depths[-1].t >= wait[0][0] + DEPTH_MATCH_S)):
            picture(*wait.popleft())
        if not quiet and n % 1000 == 0:
            print(f"{f['t'] - t0:7.1f} s  {len(rows)} pictures  {len(tagrows)} tag sightings", flush=True)
    a = dict(name=np.array(os.path.basename(os.path.normpath(path))), ticks=np.array(ticks, float), imu=np.array(imu, float).reshape(-1, 12),
             tags=np.array(tagrows, float).reshape(-1, 10), mount_rs=mount.R_rs, yaw_sign=np.array(sign), camera_x=np.array(float(cfg["camera"]["x_m"])),
             fitted=np.array(st["fitted"] or (NAN, NAN)))
    for k in ("t", "t_tick", "sharp", "bright", "tex", "valid", "dt_depth", "att", "fit"):
        a["pic_" + k] = np.array([r[k] for r in rows])
    for m in MODES:
        for k in VO_KEYS:
            v = [(r.get(m) or {}).get(k) for r in rows]
            if k == "reason":
                a[f"{m}_{k}"] = np.array([str(q or "") if m in r else "not run" for q, r in zip(v, rows)])
            else:
                a[f"{m}_{k}"] = np.array([NAN if q is None else float(q) for q in v])
    np.savez_compressed(out, **a)
    return a


def depth_at(d, cam, o):
    """Median depth (m) in the middle of a tag."""
    u, v = (o.center_px[0] - cam.cx) / cam.fx * d.fx + d.cx, (o.center_px[1] - cam.cy) / cam.fy * d.fy + d.cy
    r = max(1, int(0.25 * o.size_px / cam.fx * d.fx))
    q = np.asarray(d.depth)[max(int(v) - r, 0):int(v) + r + 1, max(int(u) - r, 0):int(u) + r + 1]
    q = q[np.isfinite(q) & (q > 0.2)] if q.size else q
    return float(np.median(q)) if q.size else NAN


# -------------------------------------------------------------------------------------------------------------------- the maths of the report
def pct(a, q=(5, 50, 95), nd=3):
    a = np.asarray(a, float)
    a = a[np.isfinite(a)]
    return [round(float(v), nd) for v in np.percentile(a, q)] if len(a) else []


def still_spans(a, min_s=8.0, rate=0.02, acc=0.15):
    """[(t0, t1)] in which gyro and accelerometer say the rover does not move (0.5 s windows)."""
    o = np.argsort(a["imu"][:, 0], kind="stable")
    I = a["imu"][o]
    t, w, f = I[:, 0], np.linalg.norm(I[:, 5:8], axis=1), np.linalg.norm(I[:, 8:11], axis=1)
    i = np.unique(((t - t[0]) / 0.5).astype(int), return_index=True)[1]
    spans, cur = [], None
    for j, (s, e) in enumerate(zip(i, list(i[1:]) + [len(t)])):
        quiet = e - s >= 10 and np.percentile(w[s:e], 90) < rate and f[s:e].std() < acc
        joins = cur is not None and quiet and t[s] - cur[1] < 0.6
        if cur is not None and not joins:
            if cur[1] - cur[0] >= min_s:
                spans.append((cur[0] + 0.5, cur[1] - 0.5))
            cur = None
        if quiet:
            cur = [cur[0], t[e - 1]] if joins else [t[s], t[e - 1]]
        if j == len(i) - 1 and cur is not None and cur[1] - cur[0] >= min_s:
            spans.append((cur[0] + 0.5, cur[1] - 0.5))
    return spans


def reasons(a, m):
    c = collections.Counter()
    for ok, r in zip(a[m + "_ok"], a[m + "_reason"]):
        words = " ".join("#" if any(q.isdigit() for q in w) else w for w in str(r).split(" (")[0].split())
        c["ok" if ok == 1 else words] += 1
    return c


def solve_with_yaw(a, m, i, dth):
    """(forward, sideways) of answer i with the IMU's turn instead of the picture's, as OdomFuse does."""
    th, cx, cy = a[m + "_dth"][i], a[m + "_cx"][i], a[m + "_cy"][i]
    dx = a[m + "_dx"][i] + (math.cos(th) - math.cos(dth)) * cx - (math.sin(th) - math.sin(dth)) * cy
    dy = a[m + "_dy"][i] + (math.sin(th) - math.sin(dth)) * cx + (math.cos(th) - math.cos(dth)) * cy
    return dx, dy


def tag_points(a, scale=1.0):
    """{id: (t, forward, left) of every sighting} in the level robot frame, from the pose solution."""
    p = math.radians(float(a["fitted"][1]))
    out = {}
    for i in np.unique(a["tags"][:, 1]) if len(a["tags"]) else []:
        r = a["tags"][a["tags"][:, 1] == i]
        out[int(i)] = np.column_stack([r[:, 0], scale * (r[:, 4] * math.cos(p) - r[:, 3] * math.sin(p)) + float(a["camera_x"]), -scale * r[:, 2]])
    return out


def track(a, m, att, shift=0.0):
    """Dead reckoning of mode m with the IMU's turn: times, (x, y, chain number) and the yaw. A failed picture starts a new chain (its way is unknown)."""
    t, ok = a["pic_t"], a[m + "_ok"] == 1
    yaw = att.at(t + shift)[2]
    x = y = 0.0
    out = np.full((len(t), 3), NAN)
    seg = 0
    for i in range(len(t)):
        if ok[i]:
            j = int(np.searchsorted(t, a[m + "_t_prev"][i] - 1e-6))
            dx, dy = solve_with_yaw(a, m, i, yaw[i] - yaw[j])
            c, s = math.cos(yaw[j]), math.sin(yaw[j])
            x, y = x + c * dx - s * dy, y + s * dx + c * dy
        else:
            seg += 1
        out[i] = x, y, seg
    return t, out, yaw


def against_tags(a, m, att, min_move=0.25, max_s=15.0, shift=0.0, max_range=5.0):
    """Pieces of driving with the same tag in view at both ends: rows (seconds, tag motion forward, sideways, camera odometry forward, sideways, turn, tag, start).
    The motion that keeps the tag where it is: d = p0 - R(turn) p1, in the robot frame at the start. A piece ends when the TAG says min_move was driven, never the
    odometry under test (that would pick pieces in which it reads too much)."""
    t, tr, yaw = track(a, m, att, shift)
    rows = []
    for tid, P in tag_points(a).items():
        P = P[np.hypot(P[:, 1], P[:, 2]) < max_range]
        k = np.searchsorted(t, P[:, 0] - 1e-6)
        i = 0
        while i < len(P) - 1:
            hit = None
            for j in range(i + 1, len(P)):
                if P[j, 0] - P[i, 0] > max_s or tr[k[j], 2] != tr[k[i], 2]:
                    break
                th = yaw[k[j]] - yaw[k[i]]
                c, s = math.cos(th), math.sin(th)
                d = P[i, 1:] - np.array([c * P[j, 1] - s * P[j, 2], s * P[j, 1] + c * P[j, 2]])
                if np.hypot(*d) >= min_move:
                    w = tr[k[j], :2] - tr[k[i], :2]
                    c, s = math.cos(yaw[k[i]]), math.sin(yaw[k[i]])
                    hit = (j, [P[j, 0] - P[i, 0], *d, c * w[0] + s * w[1], -s * w[0] + c * w[1], th, tid, P[i, 0]])
                    break
            if hit:
                rows.append(hit[1])
                i = hit[0]
            else:
                i += 1
    return np.array(rows, float).reshape(-1, 8)


def lag(a, att, m="depth", span=0.6):
    """(s, correlation, picture turn / IMU turn, scatter rad): the IMU sample that belongs to a picture carries the stamp picture + s."""
    i = np.nonzero((a[m + "_ok"] == 1) & (np.abs(a[m + "_dth"]) < 0.5))[0]
    best = None
    for s in np.arange(-span, span + 1e-9, 0.005) if len(i) >= 30 else []:
        d = att.at(a["pic_t"][i] + s)[2] - att.at(a[m + "_t_prev"][i] + s)[2]
        if (np.abs(d) > 0.01).sum() < 20:
            continue
        e = a[m + "_dth"][i]
        r = float(np.corrcoef(d, e)[0, 1])
        if best is None or r > best[1]:
            k = float((d * e).sum() / (d * d).sum())
            best = (float(s), r, k, float(np.median(np.abs(e - k * d)) * 1.483))
    return best


def camera_offset(a, att, m="depth", shift=0.0, delay=0.4):
    """Where the lens really sits, from the pivots: while the rover turns on the spot a lens y to the left of the centre of rotation moves forward by -turn * y, and a lens
    x too far ahead of the configured place moves sideways by turn * x. (y (m, to add to the configured camera.y_m), x, scatter m/s, pictures) or None."""
    T, i = a["ticks"], np.nonzero(a[m + "_ok"] == 1)[0]
    if not len(i):
        return None
    t1, t0 = a["pic_t"][i], a[m + "_t_prev"][i]
    d, dt = att.at(t1 + shift)[2] - att.at(t0 + shift)[2], t1 - t0
    w, mid = d / dt, (t0 + t1) / 2 - delay
    q = (np.abs(np.interp(mid, T[:, 0], T[:, 3])) < 0.005) & (np.abs(w) > 0.12) & (np.abs(w) < 0.6)
    if q.sum() < 30 or min((w[q] > 0).sum(), (w[q] < 0).sum()) < 10:
        return None
    v = np.array([solve_with_yaw(a, m, k, e) for k, e in zip(i[q], d[q])]) / dt[q, None]
    A, out = np.column_stack([w[q], np.ones(q.sum())]), []
    for k in (0, 1):
        keep = np.ones(q.sum(), bool)
        for _ in range(6):
            c = np.linalg.lstsq(A[keep], v[keep, k], rcond=None)[0]
            e = np.abs(v[:, k] - A @ c)
            s = 1.483 * np.median(e[keep])
            keep = e <= 3 * s + 1e-9
        out.append((c[0], s))
    return -float(out[0][0]), float(out[1][0]), float(out[0][1]), int(q.sum())


def move_camera(a, dy):
    """The same answers for a lens dy metres farther left than configured."""
    a = dict(a)
    for m in MODES:
        if m + "_dth" in a:
            th = a[m + "_dth"]
            a[m + "_dx"], a[m + "_dy"], a[m + "_cy"] = a[m + "_dx"] + np.sin(th) * dy, a[m + "_dy"] + (1 - np.cos(th)) * dy, a[m + "_cy"] + dy
    return a


def base_steps(a, att, yaw="live"):
    """Per control step (t, dt, turn). live = as on the rover: the newest IMU sample that had arrived; aligned = the IMU at the step's own time."""
    T = a["ticks"][:, 0]
    if yaw == "live":
        k = np.searchsorted(np.maximum.accumulate(a["imu"][:, 11]), T, side="right") - 1
        y = att.at(a["imu"][np.maximum(k, 0), 0])[2]
    else:
        y = att.at(T)[2]
    return T, np.diff(T, prepend=T[0]), np.diff(y, prepend=y[0])


def run_fusion(a, att, cfg, ds, base, m="depth", yaw="live", delay=0.08):
    """OdomFuse over the recording. ds: distance per control step of the base source. delay: picture work in the vision worker.
    Returns (t, per step (fused forward, fused sideways, base forward), fuser, log lines, what became of the answers)."""
    T, dt, dth = base_steps(a, att, yaw)
    k = np.searchsorted(np.maximum.accumulate(a["imu"][:, 11]), T, side="right") - 1
    yaw_t = np.maximum.accumulate(a["imu"][np.maximum(k, 0), 0]) if yaw == "live" else T
    late = cfg["odometry"]["fuse"].get("late_imu")
    logs, used = [], collections.Counter()
    fz = OdomFuse(cfg, lambda msg, *q, **k: logs.append(msg))
    c = cfg["odometry"]["fuse"]
    order = np.argsort(a["pic_t_tick"], kind="stable")
    q, F = 0, np.zeros((len(T), 3))
    for i, t in enumerate(T):
        meas = []
        while q < len(order) and a["pic_t_tick"][order[q]] + delay <= t:
            j = order[q]
            q += 1
            v = {k: a[f"{m}_{k}"][j] for k in VO_KEYS}
            v = {k: (None if isinstance(u, float) and not math.isfinite(u) else u) for k, u in v.items()}
            v.update(ok=v["ok"] == 1, t=float(a["pic_t"][j]), mode="floor" if m.startswith("floor") else "depth", inliers=int(v["inliers"] or 0))
            if v["t_prev"] is None:
                continue
            r, p, _ = att.at(np.array([v["t_prev"], v["t"]]))
            meas.append(("front", vo_measurement(v, c, math.degrees(float(np.hypot(r, p).max())), math.degrees(float(max(abs(r[1] - r[0]), abs(p[1] - p[0])))))))
        o = fz.step(t, max(min(dt[i], 0.5), 1e-3), float(ds[i]), float(dth[i]), base, meas, True, yaw_t=float(yaw_t[i]) if late else None)
        if meas:
            s = fz.src["front"]
            used["used" if s.t_used == s.t else s.reason if s.reason not in ("", "ok") else "dropped" if s.dropped else "gated"] += len(meas)
        F[i] = o["ds"], o["dl"], ds[i]
    return T, F, fz, logs, used


def reference(a, att, m="depth", hold=1.0, shift=0.0):
    """Forward speed per control step from the measured camera motion, smoothed over `hold` seconds, 0 while the IMU says the rover stands."""
    t, tr, yaw = track(a, m, att, shift)
    T = a["ticks"][:, 0]
    d = np.diff(tr[:, :2], axis=0, prepend=tr[:1, :2])
    f = np.cumsum(d[:, 0] * np.cos(yaw) + d[:, 1] * np.sin(yaw))
    v = (np.interp(T + hold / 2, t, f) - np.interp(T - hold / 2, t, f)) / hold
    for s0, s1 in still_spans(a, 3.0):
        v[(T >= s0) & (T <= s1)] = 0.0
    return v


def long_pairs(a):
    """Rows (one-step forward, sideways, turn, summed steps forward, sideways, turn, seconds, index) for every long answer with an unbroken chain of short ones."""
    t, ok, L = a["pic_t"], a["depth_ok"] == 1, []
    bad = np.r_[0, np.cumsum(~ok)]
    for i in np.nonzero(a["long_ok"] == 1)[0]:
        j = int(np.searchsorted(t, a["long_t_prev"][i] - 1e-6))
        if bad[i + 1] - bad[j + 1]:
            continue
        p, th = np.zeros(2), 0.0
        for k in range(j + 1, i + 1):
            c, s = math.cos(th), math.sin(th)
            p += [c * a["depth_dx"][k] - s * a["depth_dy"][k], s * a["depth_dx"][k] + c * a["depth_dy"][k]]
            th += a["depth_dth"][k]
        L.append([a["long_dx"][i], a["long_dy"][i], a["long_dth"][i], *p, th, t[i] - t[j], i])
    return np.array(L, float).reshape(-1, 8)


def allan(x, dt, taus):
    """Allan deviation of a rate signal x at the averaging times taus (s)."""
    out = []
    for tau in taus:
        n = max(int(round(tau / dt)), 1)
        k = len(x) // n
        m = x[:n * k].reshape(k, n).mean(1) if k >= 4 else None
        out.append(NAN if m is None else float(np.sqrt(0.5 * (np.diff(m) ** 2).mean())))
    return out


# -------------------------------------------------------------------------------------------------------------------- report
def report(a, pr=print):
    T, I, tm = a["ticks"], a["imu"], a["pic_t"]
    att = Attitude(I, _Mount(a["mount_rs"]), float(a["yaw_sign"]))
    pr(f"== {a['name']}: {T[-1, 0] - T[0, 0]:.0f} s, {len(T)} control steps, {len(tm)} pictures used, {len(I)} IMU samples, {len(a['tags'])} tag sightings")
    vo_report(a, att, tm, pr)
    sp = still_spans(a)
    standing_report(a, sp, tm, pr)
    L = lag(a, att)
    if L:
        pr(f"\n-- time and turn: the IMU sample of a picture carries the picture's stamp {1000 * L[0]:+.0f} ms (correlation {L[1]:.4f}); picture turn = {L[2]:.4f} x IMU turn, "
           f"scatter {math.degrees(L[3]):.3f} deg per picture")
    sh = L[0] if L else 0.0
    tag_report(a, att, sh, pr)
    long_report(a, pr)
    imu_report(a, att, sp, pr)
    timing_report(a, pr)
    command_report(a, att, sh, pr)
    fusion_report(a, att, sh, pr)


def vo_report(a, att, tm, pr):
    pr(f"camera height / pitch measured from the depth picture: {np.round(a['fitted'], 3)}; per picture height {pct(a['pic_fit'][:, 0])} m, pitch {pct(a['pic_fit'][:, 1], nd=2)} deg, "
       f"roll {pct(a['pic_fit'][:, 2], nd=2)} deg, floor rms {pct(1000 * a['pic_fit'][:, 3], nd=1)} mm")
    pr("\n-- camera odometry")
    for m in MODES:
        c = reasons(a, m)
        tot = sum(v for k, v in c.items() if k != "not run")
        pr(f"{m:9s} usable {100 * c['ok'] / max(tot, 1):5.1f} % of {tot}; " + "; ".join(f"{k}: {v}" for k, v in c.most_common(8) if k not in ("ok", "not run")))
    w = np.abs(np.gradient(att.at(tm)[2], tm)) if len(tm) > 2 else np.zeros(len(tm))
    for lo, hi in ((0, 0.02), (0.02, 0.1), (0.1, 0.3), (0.3, 0.6), (0.6, 9)):
        q = (w >= lo) & (w < hi)
        if q.sum() > 5:
            pr(f"  turning {lo}-{hi} rad/s: {q.sum()} pictures, usable depth {100 * (a['depth_ok'][q] == 1).mean():.0f} % floor {100 * (a['floor_ok'][q] == 1).mean():.0f} %, features depth "
               f"{pct(a['depth_inliers'][q], nd=0)} floor {pct(a['floor_inliers'][q], nd=0)}, sharpness {pct(a['pic_sharp'][q], nd=0)}, cells {pct(a['depth_cells'][q], nd=0)}, spread {pct(a['depth_spread'][q], nd=2)}")


def standing_report(a, sp, tm, pr):
    pr(f"\n-- standing: {len(sp)} spans, {sum(e - s for s, e in sp):.0f} s")
    for m in ("depth", "floor"):
        r = []
        for s0, s1 in sp:
            q = (tm >= s0) & (tm <= s1) & (a[m + "_ok"] == 1) & (a[m + "_t_prev"] >= s0)
            if q.sum() > 20:
                r.append([s1 - s0, *(a[f"{m}_{k}"][q].sum() for k in ("dx", "dy", "dth")), *(a[f"{m}_{k}"][q].std() for k in ("dx", "dy", "dth")), q.sum()])
        if r:
            r = np.array(r)
            mins = r[:, 0].sum() / 60
            pr(f"{m:6s} per picture sd forward {1000 * np.median(r[:, 4]):.2f} mm, sideways {1000 * np.median(r[:, 5]):.2f} mm, turn {np.degrees(np.median(r[:, 6])):.3f} deg; "
               f"drift per minute forward {1000 * r[:, 1].sum() / mins:+.1f} mm, sideways {1000 * r[:, 2].sum() / mins:+.1f} mm, turn {np.degrees(r[:, 3].sum()) / mins:+.3f} deg; "
               f"worst span {1000 * np.abs(r[:, 1] / r[:, 0] * 60).max():.0f} mm/min forward")


def tag_report(a, att, sh, pr):
    pr("\n-- distance against a fixed tag (pieces of >= 0.25 m by the tag, the tag at both ends)")
    for m in ("depth", "floor", "floorcfg"):
        R = against_tags(a, m, att, shift=sh)
        if not len(R):
            pr(f"{m:9s} no such piece")
            continue
        d = np.hypot(R[:, 1], R[:, 2])
        along = (R[:, 1] * R[:, 3] + R[:, 2] * R[:, 4]) / d
        straight = np.abs(R[:, 5]) < 0.1
        pr(f"{m:9s} {len(R)} pieces, {d.sum():.1f} m; camera / tag {along.sum() / d.sum():.3f}, per piece {pct(along / d)}; difference per piece "
           f"{pct(np.hypot(R[:, 1] - R[:, 3], R[:, 2] - R[:, 4]))} m; pieces turning under 0.1 rad: {straight.sum()}, {d[straight].sum():.1f} m, camera / tag "
           f"{along[straight].sum() / max(d[straight].sum(), 1e-9):.3f}")
    G = a["tags"]
    if len(G):
        for lo, hi in ((0, 1.5), (1.5, 2.5), (2.5, 4.0)):
            q = np.isfinite(G[:, 8]) & (G[:, 4] >= lo) & (G[:, 4] < hi)
            if q.sum() > 5:
                pr(f"tag range by the picture / by the depth picture, {lo}-{hi} m: {pct(G[q, 4] / G[q, 8])} (n {q.sum()})")


def long_report(a, pr):
    pr("\n-- steps added up against one step over about 1 s (depth mode, turning under 0.15 rad)")
    L = long_pairs(a)
    v = np.abs(L[:, 0]) / L[:, 6] if len(L) else np.zeros(0)
    for lo, hi in ((0.0, 0.01), (0.01, 0.05), (0.05, 0.10), (0.10, 0.15), (0.15, 0.6)):
        q = (v >= lo) & (v < hi) & (np.abs(L[:, 2]) < 0.15) if len(L) else np.zeros(0, bool)
        if q.sum() > 5:
            e = L[q, 3] - L[q, 0]
            k = f"{L[q, 3].sum() / L[q, 0].sum():.3f}" if lo > 0 else "-"
            pr(f"  {lo:.2f}-{hi:.2f} m/s: {q.sum()} pairs, steps / one step {k}, difference forward mean {1000 * e.mean():+.1f} sd {1000 * e.std():.1f} mm, turn sd {np.degrees((L[q, 5] - L[q, 2]).std()):.2f} deg")


def imu_report(a, att, sp, pr):
    I = a["imu"][np.argsort(a["imu"][:, 0], kind="stable")]
    t, R, t0 = I[:, 0], a["mount_rs"], a["ticks"][0, 0]
    gyro, acc = I[:, 5:8] @ R.T, I[:, 8:11] @ R.T
    d = np.diff(t)
    pr("\n-- IMU (robot frame: x forward, y left, z up)")
    pr(f"rate: median step {1000 * np.median(d):.1f} ms, gaps over 20 ms {100 * (d > 0.0201).mean():.1f} % of the steps, over 0.1 s {(d > 0.1).sum()}, longest {d.max():.2f} s")
    rows = []
    for s0, s1 in sp:
        q = (t >= s0) & (t <= s1)
        r, p, y = (np.degrees(v) for v in att.at(t[q]))
        m = (s1 - s0) / 60
        rows.append([s0 - t0, s1 - s0, *np.degrees(gyro[q].std(0)), *np.degrees(gyro[q].mean(0)), *acc[q].std(0), np.linalg.norm(acc[q].mean(0)), r.std(), p.std(), r.mean(), p.mean(),
                     (y[-1] - y[0]) / m, (r[-1] - r[0]) / m, (p[-1] - p[0]) / m])
    if rows:
        r = np.array(rows)
        pr("still spans: start s, length s | gyro sd x y z deg/s | gyro mean x y z deg/s | acc sd x y z | |acc| | sd roll pitch deg | mean roll pitch deg | drift yaw roll pitch deg/min")
        for q in r:
            pr("  " + " ".join(f"{v:7.3f}" for v in q))
        wt = r[:, 1] / r[:, 1].sum()
        pr(f"weighted: gyro sd {np.round((r[:, 2:5] * wt[:, None]).sum(0), 4)} deg/s, acc sd {np.round((r[:, 8:11] * wt[:, None]).sum(0), 4)} m/s2, |yaw drift| {(np.abs(r[:, 16]) * wt).sum():.3f} deg/min, "
           f"yaw drift {pct(r[:, 16])} deg/min")
        s0, s1 = max(sp, key=lambda q: q[1] - q[0])
        g, taus = np.arange(s0, s1, 0.005), (0.01, 0.1, 1.0, 3.0, 10.0)
        for k, name in enumerate(("x", "y", "z")):
            v = allan(np.interp(g, t, gyro[:, k]), 0.005, taus)
            pr(f"longest still span ({s1 - s0:.0f} s), gyro {name}: Allan deviation at {taus} s: {[round(math.degrees(q), 4) if math.isfinite(q) else None for q in v]} deg/s")
    wz = gyro[:, 2] * float(a["yaw_sign"])
    c, y = np.cumsum(wz * np.clip(np.diff(t, prepend=t[0]), 0, 0.1)), att.at(t)[2]
    k = np.unique(((t - t[0]) / 1.0).astype(int), return_index=True)[1]
    dc, dy = np.diff(c[k]), np.diff(y[k])
    whole = np.maximum.reduceat(np.diff(t, append=t[-1]), k)[:-1] < 0.0201            # seconds without a hole in the samples
    q = (np.abs(dy) > 0.1) & whole
    if q.sum() > 5:
        pr(f"gyro z added up / change of the attitude's yaw over {q.sum()} s of turning without a gap: {(dc[q] * dy[q]).sum() / (dy[q] ** 2).sum():.4f} (1 = the gyro is in rad/s)")
    T = a["ticks"]
    v = np.interp(t, T[:, 0], np.abs(T[:, 3]))
    turn = np.abs(np.interp(t, (t[k][1:] + t[k][:-1]) / 2, dy / np.maximum(np.diff(t[k]), 0.5))) if len(k) > 2 else np.zeros(len(t))
    still = np.zeros(len(t), bool)
    for s0, s1 in sp:
        still |= (t >= s0) & (t <= s1)
    for name, q in (("standing", still), ("driving", (v > 0.02) & (turn < 0.1) & ~still), ("turning", (turn > 0.25) & ~still)):
        if q.sum() > 500:
            r, p, _ = att.at(t[q])
            pr(f"{name:9s} {q.sum()} samples: acc sd {np.round(acc[q].std(0), 3)} m/s2, gyro sd {np.round(np.degrees(gyro[q].std(0)), 3)} deg/s, sd roll {np.degrees(r.std()):.2f} pitch {np.degrees(p.std()):.2f} deg")


def timing_report(a, pr):
    T, I = a["ticks"], a["imu"]
    k = np.r_[np.nonzero(np.diff(I[:, 11]))[0], len(I) - 1]
    im = np.isfinite(T[:, 1])
    newest = np.interp(T[im, 0], I[k, 11], I[k, 0])
    pr("\n-- timing (5 / 50 / 95 %)")
    pr(f"control step {pct(np.diff(T[:, 0]))} s; age on arrival: picture {pct(T[im, 0] - T[im, 1])} s, depth {pct(T[:, 0] - T[:, 2])} s, newest IMU sample {pct(I[k, 11] - I[k, 0])} s")
    pr(f"pictures more than 0.1 s newer than the newest IMU sample (the core then has no attitude and falls back to the floor model): {100 * (T[im, 1] - newest > 0.1).mean():.0f} %")
    d = np.sort(T[np.isfinite(T[:, 2]), 2])
    if len(d) > 2:
        j = np.searchsorted(d, T[im, 1]).clip(1, len(d) - 1)
        e = np.minimum(np.abs(d[j] - T[im, 1]), np.abs(d[j - 1] - T[im, 1]))
        pr(f"pictures with a depth picture within 35 ms: {100 * (e <= DEPTH_MATCH_S).mean():.0f} %")


def response(cmd, got, dt=0.05, longest=1.5):
    """(delay s, correlation, gain) of a measured signal behind a command, both on a grid of dt. Negative = it does the opposite."""
    best = (0.0, 0.0, NAN)
    for n in range(int(longest / dt) + 1):
        x, y = cmd[:len(cmd) - n], got[n:]
        if x.std() < 1e-6 or y.std() < 1e-6:
            return best
        r = float(np.corrcoef(x, y)[0, 1])
        if abs(r) > abs(best[1]):
            best = (n * dt, r, float((x * y).sum() / (x * x).sum()))
    return best


def command_report(a, att, shift, pr):
    """What the rover did with the commanded speed and turn rate (the command after the safety supervisor)."""
    T, v = a["ticks"], reference(a, att, hold=0.4, shift=shift)
    g = np.arange(T[0, 0], T[-1, 0], 0.05)
    c = [np.interp(g, T[:, 0], T[:, k]) for k in (3, 4)]
    m = [np.interp(g, T[:, 0], v), (att.at(g + shift + 0.1)[2] - att.at(g + shift - 0.1)[2]) / 0.2]
    pr("\n-- commanded against measured motion")
    for name, x, y, lo, unit in (("speed", c[0], m[0], 0.02, "m/s"), ("turn rate", c[1], m[1], 0.05, "rad/s")):
        d, r, k = response(x, y)
        pr(f"{name}: measured = {k:.2f} x commanded, {d:.2f} s later (correlation {r:.2f}, commanded for {0.05 * (np.abs(x) > lo).sum():.0f} s)")
        n = int(d / 0.05)
        x, y = x[:len(x) - n], y[n:]
        for sign, word in ((1, "+"), (-1, "-")):
            q = sign * x > lo
            if q.sum() > 40:
                pr(f"  {word}: commanded {pct(np.abs(x[q]))}, measured {pct(sign * y[q])} {unit}")


def fusion_cases(a, ref, dt):
    """(name, distance per step, base). The wheels are synthetic: the reference with an error."""
    T = a["ticks"][:, 0]
    odd = (np.floor((T - T[0]) / 20.0) % 2) == 1
    return [("commanded speed", a["ticks"][:, 3] * dt, "cmd"), ("wheels exact", ref, "enc"), ("wheels +5 %", 1.05 * ref, "enc"),
            ("wheels spin x1.67 every other 20 s", np.where(odd, 1.67, 1.0) * ref, "enc"),
            ("wheels turn 0.10 m/s on top every other 20 s", ref + np.where(odd, 0.10 * dt, 0.0), "enc")]


def fusion_report(a, att, shift, pr):
    cfg = load_config(profile="hardware", stage=6)
    off, raw = camera_offset(a, att, shift=shift), a
    if off:
        pr(f"\n-- lens place from {off[3]} pictures of turning on the spot: {off[0]:+.3f} m to the left and {off[1]:+.3f} m ahead of the configured place, seen from the centre of rotation (scatter {off[2]:.3f} m/s)")
        a = move_camera(a, off[0])
    T, dt, _ = base_steps(a, att)
    v = reference(a, att, shift=shift)
    ref = v * dt
    if np.abs(ref).sum() < 1.0:
        pr(f"\n-- fusion: the rover drove only {np.abs(ref).sum():.2f} m: nothing to compare")
        return
    moving, creep = np.abs(v) > 0.02, float(cfg["odometry"]["fuse"]["creep_mps"])
    pr(f"\n-- fusion (reference = measured camera way, {np.abs(ref).sum():.1f} m; speed while moving {pct(np.abs(v[moving]))} m/s, below creep_mps {creep}: {100 * (np.abs(v[moving]) < creep).mean():.0f} %)")
    pr("base | camera mode, IMU turn data | error of the way per 20 s piece, mean / 95 % m: base -> fused | total | sideways per piece | answers")
    k = ((T - T[0]) / 20.0).astype(int)
    runs = [(name, ds, base, m, yaw, a) for name, ds, base in fusion_cases(a, ref, dt) for m in ("depth", "floor") for yaw in ("live", "aligned")]
    if off:
        runs += [("wheels exact, lens place as configured", ref, "enc", "depth", yaw, raw) for yaw in ("live", "aligned")]
    for name, ds, base, m, yaw, src in runs:
        _, F, _, _, used = run_fusion(src, att, cfg, ds, base, m, yaw)
        e0, e1, side = (np.abs(np.bincount(k, q)) for q in (ds - ref, F[:, 0] - ref, F[:, 1]))
        pr(f"{name:44s} | {m:5s} {yaw:7s} | {e0.mean():.3f} {np.percentile(e0, 95):.3f} -> {e1.mean():.3f} {np.percentile(e1, 95):.3f} | {(ds - ref).sum():+.2f} -> {(F[:, 0] - ref).sum():+.2f} | "
           f"{side.mean():.3f} | " + ", ".join(f"{q} {c}" for q, c in used.most_common(5)))


def load(path):
    with np.load(path, allow_pickle=False) as z:
        return {k: z[k] for k in z.files}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(dest="cmd", required=True)
    e = s.add_parser("extract")
    e.add_argument("recording")
    e.add_argument("--out", required=True)
    e.add_argument("--start", type=float, default=0.0)
    e.add_argument("--secs", type=float)
    e.add_argument("--long", type=float, default=1.0)
    e.add_argument("--no-tags", action="store_true")
    e.add_argument("--att-age", type=float, default=0.0, help="use attitudes this many seconds too old, as with late IMU data")
    r = s.add_parser("report")
    r.add_argument("npz")
    o = p.parse_args()
    if o.cmd == "extract":
        extract(o.recording, o.out, o.start, o.secs, o.long, not o.no_tags, att_age=o.att_age)
    else:
        report(load(o.npz))


if __name__ == "__main__":
    main()
