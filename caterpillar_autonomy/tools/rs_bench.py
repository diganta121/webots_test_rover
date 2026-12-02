"""RealSense measurements on THIS machine (HW-01 / HW-02 / HW-03 / VIO image choice). Read-only, every run time-limited, the device is
always released (try/finally pipe.stop()). Nothing here moves the rover; no serial port is opened.

    python tools/rs_bench.py rates   [--secs 10]       delivered rates: depth 848x480 + colour 1280x720 + IR1 (video pipeline) and the IMU
                                                         on its own callback pipeline (accel/gyro 100/200 and 200/400), latency per stream
    python tools/rs_bench.py filters [--secs 12]       each post-processing chain: ms per filter, valid fraction, plane RMS, temporal noise
    python tools/rs_bench.py presets                    visual presets and laser power: valid fraction, plane RMS, temporal noise
    python tools/rs_bench.py noise   [--secs 10]       temporal depth noise vs distance (raw 848x480)
    python tools/rs_bench.py imu     [--secs 60]       static IMU: attitude std, bias after ZUPT, yaw drift, gravity vs the depth plane normal
    python tools/rs_bench.py vio                        VIO image options: features, dot contamination, cost
    python tools/rs_bench.py floor                      depth mount from the floor plane (DepthProcessor.fit_floor) if a floor is seen

Results: JSON in --out (default C:/Users/dutta/projects/v7data/hw/<cmd>.json) and printed.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from adapters.realsense import (DEFAULTS, ImuFusion, build_filters, frame_intrinsics, merged, run_filters,  # noqa: E402
                                up_in_sensor, PRESETS)

OUT_DIR = "C:/Users/dutta/projects/v7data/hw"


def _rs():
    import pyrealsense2 as rs
    return rs


def video_conf(rs, depth=True, color=True, ir=False, w=848, h=480, fps=30, cw=1280, ch=720):
    conf = rs.config()
    if depth:
        conf.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
    if color:
        conf.enable_stream(rs.stream.color, cw, ch, rs.format.bgr8, 30)
    if ir:
        conf.enable_stream(rs.stream.infrared, 1, w, h, rs.format.y8, fps)
    return conf


def pts_from_depth(d, intr, mask=None):
    """(N, 3) optical-frame points from a metres image (nan / 0 invalid)."""
    w, h, fx, fy, cx, cy = intr
    hh, ww = d.shape
    v, u = np.mgrid[0:hh, 0:ww]
    ok = np.isfinite(d) & (d > 0)
    if mask is not None:
        ok &= mask
    z = d[ok]
    return np.stack([(u[ok] - cx) / fx * z, (v[ok] - cy) / fy * z, z], 1), ok


def ransac_plane(P, thr, iters=200, seed=0):
    if len(P) < 300:
        return None
    rng = np.random.default_rng(seed)
    best, bn = None, 0
    for _ in range(iters):
        i = rng.choice(len(P), 3, replace=False)
        n = np.cross(P[i[1]] - P[i[0]], P[i[2]] - P[i[0]])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((P - P[i[0]]) @ n) < thr
        if inl.sum() > bn:
            best, bn = inl, int(inl.sum())
    return best


def lsq_plane_rms(P):
    """Least-squares plane, one 3-sigma trim; (rms_m, normal, centroid, n)."""
    if len(P) < 50:
        return None
    for _ in range(2):
        c = P.mean(0)
        n = np.linalg.svd(P - c, full_matrices=False)[2][-1]
        r = (P - c) @ n
        s = r.std()
        keep = np.abs(r) < 3 * s + 1e-6
        if keep.all():
            break
        P = P[keep]
    c = P.mean(0)
    n = np.linalg.svd(P - c, full_matrices=False)[2][-1]
    r = (P - c) @ n
    return float(np.sqrt(np.mean(r ** 2))), n, c, len(P)


def plane_regions(dmed, intr):
    """Pixel masks of the dominant planes in a (temporal median) depth image: one near (< 1.2 m), one far (> 1.5 m)."""
    out = {}
    for name, lo, hi in (("near", 0.3, 1.2), ("far", 1.5, 4.5)):
        band = np.isfinite(dmed) & (dmed > lo) & (dmed < hi)
        P, ok = pts_from_depth(dmed, intr, band)
        if len(P) < 2000:
            continue
        zm = float(np.median(P[:, 2]))
        inl = ransac_plane(P[:: max(1, len(P) // 20000)], thr=max(0.004, 0.004 * zm))
        if inl is None:
            continue
        sub = P[:: max(1, len(P) // 20000)][inl]
        c = sub.mean(0)
        n = np.linalg.svd(sub - c, full_matrices=False)[2][-1]
        thr = max(0.006, 0.006 * zm)
        res = np.abs((P - c) @ n)
        m = np.zeros_like(band)
        m[ok] = res < thr
        # keep the biggest 4-connected blob only (a plane = one surface)
        import cv2
        n_lab, lab, stats, _ = cv2.connectedComponentsWithStats(m.astype(np.uint8), connectivity=4)
        if n_lab > 1:
            k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            m = lab == k
        if m.sum() > 1500:
            out[name] = m
    return out


def resize_mask(m, shape):
    import cv2
    return cv2.resize(m.astype(np.uint8), (shape[1], shape[0]), interpolation=cv2.INTER_NEAREST).astype(bool)


def to_m(frame, scale):
    d = np.asanyarray(frame.get_data()).astype(np.float32) * scale
    d[~(d > 0)] = np.nan
    return d


def save(name, out, path=None):
    path = path or os.path.join(OUT_DIR, f"{name}.json")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as fh:
        json.dump(out, fh, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    print(json.dumps(out, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
    print("->", path)


# ----------------------------------------------------------------------------- rates
class ImuCounter:
    def __init__(self, rs):
        self.rs = rs
        self.acc, self.gyr, self.lat = [], [], []

    def __call__(self, fr):
        now = time.time() * 1000.0
        fs = list(fr.as_frameset()) if fr.is_frameset() else [fr]
        for f in fs:
            if not f.is_motion_frame():
                continue
            d = f.as_motion_frame().get_motion_data()
            st = f.get_profile().stream_type()
            ts = f.get_timestamp()
            (self.acc if st == self.rs.stream.accel else self.gyr).append((ts, d.x, d.y, d.z))
            self.lat.append(now - ts)


def cmd_rates(a):
    rs = _rs()
    out = {"t": time.strftime("%Y-%m-%d %H:%M:%S")}
    for ah, gh in ((100, 200), (200, 400)):
        pipe, ipipe = rs.pipeline(), rs.pipeline()
        n = dict(depth=0, color=0, ir=0)
        lat = dict(depth=[], color=[])
        dts = []
        last = None
        cnt = ImuCounter(rs)
        t0 = time.monotonic()
        try:
            pipe.start(video_conf(rs, ir=True))
            ic = rs.config()
            ic.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, ah)
            ic.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, gh)
            ipipe.start(ic, cnt)
            for _ in range(15):
                pipe.wait_for_frames(3000)
            cnt.acc.clear(), cnt.gyr.clear(), cnt.lat.clear()
            t1 = time.monotonic()
            while time.monotonic() - t1 < a.secs:
                fs = pipe.wait_for_frames(3000)
                now = time.time() * 1000.0
                d = fs.get_depth_frame()
                if d:
                    n["depth"] += 1
                    lat["depth"].append(now - d.get_timestamp())
                    if last is not None:
                        dts.append(d.get_timestamp() - last)
                    last = d.get_timestamp()
                c = fs.get_color_frame()
                if c:
                    n["color"] += 1
                    lat["color"].append(now - c.get_timestamp())
                if fs.get_infrared_frame(1):
                    n["ir"] += 1
            T = time.monotonic() - t1
        finally:
            for p in (ipipe, pipe):
                try:
                    p.stop()
                except Exception:
                    pass
        r = {k: round(v / T, 2) for k, v in n.items()}
        A, Gy = np.array(cnt.acc), np.array(cnt.gyr)
        r["accel_hz"] = round(len(A) / T, 1)
        r["gyro_hz"] = round(len(Gy) / T, 1)
        if len(A) > 2:
            dd = np.diff(A[:, 0])
            r["accel_gap_ms"] = dict(median=round(float(np.median(dd)), 2), max=round(float(dd.max()), 1))
        if len(Gy) > 2:
            dd = np.diff(Gy[:, 0])
            r["gyro_gap_ms"] = dict(median=round(float(np.median(dd)), 2), max=round(float(dd.max()), 1))
        for k, v in lat.items():
            if v:
                r[f"{k}_latency_ms"] = dict(median=round(float(np.median(v)), 1), p95=round(float(np.percentile(v, 95)), 1))
        if cnt.lat:
            r["imu_latency_ms"] = dict(median=round(float(np.median(cnt.lat)), 1), p95=round(float(np.percentile(cnt.lat, 95)), 1))
        if dts:
            dts = np.array(dts)
            r["depth_drops"] = int((dts > 1.5 * np.median(dts)).sum())
        if len(A):
            r["accel_std"] = [round(float(x), 4) for x in A[:, 1:].std(0)]
            r["accel_mean"] = [round(float(x), 3) for x in A[:, 1:].mean(0)]
        if len(Gy):
            r["gyro_std_dps"] = [round(math.degrees(float(x)), 3) for x in Gy[:, 1:].std(0)]
            r["gyro_mean_dps"] = [round(math.degrees(float(x)), 3) for x in Gy[:, 1:].mean(0)]
        r["wall_s"] = round(time.monotonic() - t0, 1)
        out[f"imu_{ah}_{gh}"] = r
    save("rates", out, a.out)


# ----------------------------------------------------------------------------- filters
CHAINS = {
    "raw": {},
    "dec2": {"decimation": 2},
    "dec2_thr": {"decimation": 2, "threshold": [0.2, 6.0]},
    "dec2_thr_spatial": {"decimation": 2, "threshold": [0.2, 6.0], "disparity": True, "spatial": {"alpha": 0.5, "delta": 20, "magnitude": 2, "holes": 0}},
    "dec2_thr_temporal": {"decimation": 2, "threshold": [0.2, 6.0], "disparity": True, "temporal": {"alpha": 0.4, "delta": 20, "persistence": 0}},
    "dec2_thr_sp_tmp": {"decimation": 2, "threshold": [0.2, 6.0], "disparity": True, "spatial": {"alpha": 0.5, "delta": 20, "magnitude": 2, "holes": 0},
                        "temporal": {"alpha": 0.4, "delta": 20, "persistence": 0}},
    "dec2_thr_sp_tmp_persist3": {"decimation": 2, "threshold": [0.2, 6.0], "disparity": True,
                                 "spatial": {"alpha": 0.5, "delta": 20, "magnitude": 2, "holes": 0},
                                 "temporal": {"alpha": 0.4, "delta": 20, "persistence": 3}},
    "dec2_thr_sp_holefill": {"decimation": 2, "threshold": [0.2, 6.0], "disparity": True, "spatial": {"alpha": 0.5, "delta": 20, "magnitude": 2, "holes": 0},
                             "hole_filling": 1},
    "full_thr_spatial": {"threshold": [0.2, 6.0], "disparity": True, "spatial": {"alpha": 0.5, "delta": 20, "magnitude": 2, "holes": 0}},
    "dec4_thr_spatial": {"decimation": 4, "threshold": [0.2, 6.0], "disparity": True, "spatial": {"alpha": 0.5, "delta": 20, "magnitude": 2, "holes": 0}},
}


def depth_stats(stack, intr, regions_raw, bins=((0.3, 0.6), (0.6, 1.0), (1.0, 1.5), (1.5, 2.5), (2.5, 4.0))):
    """stack (N, H, W) metres -> valid fraction, plane RMS in the regions, temporal std by distance."""
    S = np.asarray(stack)
    valid = float(np.mean(np.isfinite(S)))
    med = np.nanmedian(S, axis=0)
    out = dict(valid=round(valid, 4), shape=list(S.shape[1:]))
    for name, m in regions_raw.items():
        mm = resize_mask(m, S.shape[1:])
        rms, cnt, z = [], [], []
        for d in S[-20:]:
            P, _ = pts_from_depth(d, intr, mm)
            r = lsq_plane_rms(P)
            if r:
                rms.append(r[0])
                cnt.append(len(P) / max(1, mm.sum()))
                z.append(float(np.median(P[:, 2])))
        if rms:
            out[f"plane_{name}"] = dict(dist_m=round(float(np.median(z)), 3), rms_mm=round(float(np.median(rms)) * 1000, 2),
                                        fill=round(float(np.median(cnt)), 3))
    sd = np.nanstd(S, axis=0)
    full = np.sum(np.isfinite(S), axis=0) >= 0.8 * len(S)
    tn = {}
    for lo, hi in bins:
        m = full & (med > lo) & (med <= hi)
        if m.sum() > 200:
            tn[f"{lo}-{hi}"] = dict(n=int(m.sum()), std_mm=round(float(np.median(sd[m])) * 1000, 2),
                                   std_pct=round(float(np.median(sd[m] / med[m])) * 100, 3))
    out["temporal"] = tn
    return out


def cmd_filters(a):
    rs = _rs()
    chains = {k: build_filters(rs, merged({"decimation": 0, "threshold": None, "disparity": False, "spatial": None, "temporal": None,
                                           "hole_filling": None}, v)) for k, v in CHAINS.items()}
    ms = {k: {} for k in CHAINS}
    tot = {k: [] for k in CHAINS}
    stacks = {k: [] for k in CHAINS}
    intr = {}
    pipe = rs.pipeline()
    t0 = time.monotonic()
    try:
        prof = pipe.start(video_conf(rs, color=False))
        scale = prof.get_device().first_depth_sensor().get_depth_scale()
        for _ in range(20):
            pipe.wait_for_frames(3000)
        while time.monotonic() - t0 < a.secs + 2:
            fs = pipe.wait_for_frames(3000)
            df = fs.get_depth_frame()
            for k, ch in chains.items():
                per = {}
                t1 = time.perf_counter()
                o = run_filters(ch, df, per)
                tot[k].append((time.perf_counter() - t1) * 1000.0)
                for n_, v in per.items():
                    ms[k].setdefault(n_, []).append(v)
                stacks[k].append(to_m(o, scale))
                if k not in intr:
                    intr[k] = frame_intrinsics(o)
                if len(stacks[k]) > 90:
                    stacks[k].pop(0)
    finally:
        pipe.stop()
    raw_med = np.nanmedian(np.asarray(stacks["raw"]), axis=0)
    regions = plane_regions(raw_med, intr["raw"])
    out = {"t": time.strftime("%Y-%m-%d %H:%M:%S"), "frames": len(tot["raw"]), "regions": {k: int(v.sum()) for k, v in regions.items()}}
    for k in CHAINS:
        r = depth_stats(stacks[k], intr[k], regions)
        r["ms_total"] = dict(mean=round(float(np.mean(tot[k])), 2), p95=round(float(np.percentile(tot[k], 95)), 2))
        r["ms"] = {n_: round(float(np.mean(v)), 2) for n_, v in ms[k].items()}
        out[k] = r
    np.save(os.path.join(OUT_DIR, "filters_raw_median.npy"), raw_med)
    for k, m in regions.items():
        np.save(os.path.join(OUT_DIR, f"region_{k}.npy"), m)
    save("filters", out, a.out)


def cmd_presets(a):
    rs = _rs()
    out = {"t": time.strftime("%Y-%m-%d %H:%M:%S")}
    pipe = rs.pipeline()
    try:
        prof = pipe.start(video_conf(rs, color=False))
        ds = prof.get_device().first_depth_sensor()
        scale = ds.get_depth_scale()
        di = frame_intrinsics(pipe.wait_for_frames(3000).get_depth_frame())
        regions = None
        for name, preset, lp in (("default", "default", 150), ("high_accuracy", "high_accuracy", 150), ("high_density", "high_density", 150),
                                 ("medium_density", "medium_density", 150), ("default_lp360", "default", 360), ("default_lp60", "default", 60)):
            ds.set_option(rs.option.visual_preset, float(PRESETS[preset]))
            ds.set_option(rs.option.laser_power, float(lp))
            t1 = time.monotonic()
            while time.monotonic() - t1 < 1.0:
                pipe.wait_for_frames(3000)
            st = []
            t1 = time.monotonic()
            while time.monotonic() - t1 < a.secs:
                f = pipe.wait_for_frames(3000).get_depth_frame()
                if len(st) < 45:
                    st.append(to_m(f, scale))
            if regions is None:
                regions = plane_regions(np.nanmedian(np.asarray(st), axis=0), di)
            out[name] = depth_stats(st, di, regions)
            out[name]["laser_power"] = lp
        ds.set_option(rs.option.visual_preset, float(PRESETS["default"]))
        ds.set_option(rs.option.laser_power, 150.0)
    finally:
        pipe.stop()
    save("presets", out, a.out)


def cmd_noise(a):
    rs = _rs()
    pipe = rs.pipeline()
    st = []
    try:
        prof = pipe.start(video_conf(rs, color=False))
        scale = prof.get_device().first_depth_sensor().get_depth_scale()
        for _ in range(20):
            pipe.wait_for_frames(3000)
        t0 = time.monotonic()
        k = 0
        while time.monotonic() - t0 < a.secs:
            f = pipe.wait_for_frames(3000).get_depth_frame()
            k += 1
            if k % 4 == 0 and len(st) < 60:                       # every 4th frame, at most 60 (nanmedian of 240 x 848x480 takes a minute)
                st.append(to_m(f, scale))
        di = frame_intrinsics(f)
    finally:
        pipe.stop()
    bins = tuple((round(x, 2), round(x + 0.25, 2)) for x in np.arange(0.25, 4.0, 0.25))
    S = np.asarray(st)
    out = {"t": time.strftime("%Y-%m-%d %H:%M:%S"), "frames": len(S), "intr": di}
    r = depth_stats(S, di, plane_regions(np.nanmedian(S, axis=0), di), bins=bins)
    out.update(r)
    # expected RMS from the stereo model: sigma_z = z^2 * sigma_d / (f * b), sigma_d = subpixel 0.08 px, b = 0.050 m
    out["model_0.08px_mm"] = {k: round(((float(k.split('-')[0]) + float(k.split('-')[1])) / 2) ** 2 * 0.08 / (di[2] * 0.0500) * 1000, 2)
                              for k in r["temporal"]}
    save("noise", out, a.out)


# ----------------------------------------------------------------------------- IMU
def cmd_imu(a):
    rs = _rs()
    fus = ImuFusion(DEFAULTS["fusion"], maxlen=200000)
    raw = {"acc": [], "gyr": []}
    clk = time.time() - time.monotonic()

    def cb(fr):
        fs = list(fr.as_frameset()) if fr.is_frameset() else [fr]
        for f in fs:
            if not f.is_motion_frame():
                continue
            d = f.as_motion_frame().get_motion_data()
            t = f.get_timestamp() / 1000.0 - clk
            if f.get_profile().stream_type() == rs.stream.accel:
                fus.add_accel(t, (d.x, d.y, d.z))
                raw["acc"].append((t, d.x, d.y, d.z))
            else:
                fus.add_gyro(t, (d.x, d.y, d.z))
                raw["gyr"].append((t, d.x, d.y, d.z))

    pipe, ipipe = rs.pipeline(), rs.pipeline()
    out = {"t": time.strftime("%Y-%m-%d %H:%M:%S"), "secs": a.secs, "rates": [a.accel_hz, a.gyro_hz]}
    plane = None
    try:
        prof = pipe.start(video_conf(rs, color=False))
        ic = rs.config()
        ic.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, a.accel_hz)
        ic.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, a.gyro_hz)
        iprof = ipipe.start(ic, cb)
        try:
            e = iprof.get_stream(rs.stream.accel).get_extrinsics_to(prof.get_stream(rs.stream.depth))
            out["extrinsics_accel_to_depth"] = dict(rotation=[round(x, 5) for x in e.rotation], translation=[round(x, 5) for x in e.translation])
            e = iprof.get_stream(rs.stream.gyro).get_extrinsics_to(prof.get_stream(rs.stream.depth))
            out["extrinsics_gyro_to_depth"] = dict(rotation=[round(x, 5) for x in e.rotation], translation=[round(x, 5) for x in e.translation])
        except Exception as ex:
            out["extrinsics_error"] = repr(ex)
        scale = prof.get_device().first_depth_sensor().get_depth_scale()
        st = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < a.secs:
            f = pipe.wait_for_frames(3000).get_depth_frame()
            if len(st) < 30:
                st.append(to_m(f, scale))
        di = frame_intrinsics(f)
    finally:
        for p in (ipipe, pipe):
            try:
                p.stop()
            except Exception:
                pass
    S = list(fus.out)
    out["n"] = dict(accel=len(raw["acc"]), gyro=len(raw["gyr"]), fused=len(S))
    T = np.array([s.t for s in S])
    t_rel = T - T[0]
    Q = np.array([s.q for s in S])
    up = np.array([up_in_sensor(q) for q in Q])                       # world up in the camera frame
    # camera attitude: pitch (+ = looking down) and roll, from the up vector (camera: x right, y down, z forward)
    pitch = np.degrees(np.arctan2(up[:, 2], -up[:, 1]))
    roll = np.degrees(np.arctan2(-up[:, 0], -up[:, 1]))
    tilt_from_up = np.degrees(np.arccos(np.clip(-up[:, 1], -1, 1)))
    yaw = []
    for q in Q:                                                       # heading of the camera forward axis (z) in the world
        w, x, y, z = q
        fz = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
        yaw.append(math.degrees(math.atan2(fz[1], fz[0])) if abs(fz[2]) < 0.95 else float("nan"))
    yaw = np.unwrap(np.radians(np.array(yaw))) if np.all(np.isfinite(yaw)) else None
    m = t_rel > 2.0                                                   # after init
    out["attitude"] = dict(pitch_mean=round(float(pitch[m].mean()), 3), roll_mean=round(float(roll[m].mean()), 3),
                           pitch_std=round(float(pitch[m].std()), 4), roll_std=round(float(roll[m].std()), 4),
                           tilt_std=round(float(tilt_from_up[m].std()), 4), gate_std_deg=0.3)
    G_ = np.array([s.gyro for s in S])
    out["bias"] = fus.status()
    last = t_rel > t_rel[-1] - min(20.0, a.secs / 2)
    out["residual_gyro_dps"] = dict(mean=[round(math.degrees(float(x)), 4) for x in G_[last].mean(0)],
                                    norm=round(math.degrees(float(np.linalg.norm(G_[last].mean(0)))), 4), gate=0.05)
    raw_g = np.array(raw["gyr"])[:, 1:]
    out["raw_gyro_mean_dps"] = [round(math.degrees(float(x)), 4) for x in raw_g.mean(0)]
    out["still_fraction"] = None
    if yaw is not None:
        yy = np.degrees(yaw[m])
        out["yaw_drift_deg_per_min"] = round(float((yy[-1] - yy[0]) / max(1e-6, (t_rel[m][-1] - t_rel[m][0])) * 60.0), 4)
    else:
        out["yaw_drift_deg_per_min"] = "camera points (nearly) vertical: heading of z undefined"
    # integrated bias-corrected gyro magnitude after init (independent of the attitude representation)
    ang = np.cumsum(G_[m] * np.diff(np.concatenate([[T[m][0]], T[m]]))[:, None], axis=0)
    out["integrated_rotation_deg"] = [round(math.degrees(float(x)), 4) for x in ang[-1]]
    A = np.array(raw["acc"])[:, 1:]
    out["accel"] = dict(mean=[round(float(x), 4) for x in A.mean(0)], norm=round(float(np.linalg.norm(A.mean(0))), 4),
                        std=[round(float(x), 4) for x in A.std(0)])
    # gravity vs the dominant depth plane normal
    if st:
        med = np.nanmedian(np.asarray(st), axis=0)
        regs = plane_regions(med, di)
        gdown = -up[m].mean(0)
        gdown /= np.linalg.norm(gdown)
        for name, mm in regs.items():
            P, _ = pts_from_depth(med, di, mm)
            r = lsq_plane_rms(P)
            if r:
                n = r[1] / np.linalg.norm(r[1])
                ang_ = math.degrees(math.acos(min(1.0, abs(float(n @ gdown)))))
                out[f"plane_{name}"] = dict(normal=[round(float(x), 4) for x in n], dist_m=round(float(np.median(P[:, 2])), 3),
                                            angle_to_gravity_deg=round(ang_, 2), rms_mm=round(r[0] * 1000, 2), pixels=int(mm.sum()))
    out["gravity_down_cam"] = [round(float(x), 4) for x in (-up[m].mean(0))]
    # plot
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
        ax[0].plot(t_rel, pitch - pitch[m].mean(), lw=0.6, label="pitch - mean")
        ax[0].plot(t_rel, roll - roll[m].mean(), lw=0.6, label="roll - mean")
        ax[0].set_ylabel("deg")
        ax[0].set_ylim(-0.5, 0.5)
        ax[0].legend()
        ax[0].set_title("D435i static: fused attitude (Mahony, no magnetometer)")
        ax[1].plot(t_rel, np.degrees(G_), lw=0.3)
        ax[1].set_ylabel("gyro - bias (deg/s)")
        ax[2].plot(t_rel[m], np.degrees(ang), lw=0.8)
        ax[2].set_ylabel("integrated (deg)")
        ax[2].set_xlabel("s")
        fig.tight_layout()
        p = os.path.join(OUT_DIR, "imu_static.png")
        fig.savefig(p, dpi=90)
        out["png"] = p
    except Exception as ex:
        out["png_error"] = repr(ex)
    save("imu", out, a.out)


# ----------------------------------------------------------------------------- VIO image
def dot_mask(ir):
    """Bright small blobs (the emitter dots): white top-hat over a 7x7 opening, thresholded."""
    import cv2
    th = cv2.morphologyEx(ir, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
    return th > max(12, np.percentile(th, 90))


def features(g, n=400):
    import cv2
    c = cv2.goodFeaturesToTrack(g, n, 0.01, 8)
    return np.zeros((0, 2)) if c is None else c.reshape(-1, 2)


def cmd_vio(a):
    import cv2
    rs = _rs()
    out = {"t": time.strftime("%Y-%m-%d %H:%M:%S")}
    pipe = rs.pipeline()
    imgs = {}
    try:
        prof = pipe.start(video_conf(rs, ir=True))
        ds = prof.get_device().first_depth_sensor()
        al = rs.align(rs.stream.depth)
        for _ in range(30):
            fs = pipe.wait_for_frames(3000)
        ir_on = [np.asanyarray(pipe.wait_for_frames(3000).get_infrared_frame(1).get_data()).copy() for _ in range(5)]
        fs = pipe.wait_for_frames(3000)
        ms = []
        for _ in range(20):
            fs = pipe.wait_for_frames(3000)
            t1 = time.perf_counter()
            c = al.process(fs).get_color_frame()
            g = cv2.cvtColor(np.asanyarray(c.get_data()), cv2.COLOR_BGR2GRAY)
            ms.append((time.perf_counter() - t1) * 1000)
        imgs["color_aligned"] = g
        out["color_align_ms"] = dict(mean=round(float(np.mean(ms)), 2), p95=round(float(np.percentile(ms, 95)), 2))
        out["color_mean_level"] = round(float(g.mean()), 1)
        ds.set_option(rs.option.emitter_enabled, 0.0)
        for _ in range(15):
            fs = pipe.wait_for_frames(3000)
        ir_off_auto = np.asanyarray(pipe.wait_for_frames(3000).get_infrared_frame(1).get_data()).copy()
        out["ir_off_valid_depth"] = round(float((np.asanyarray(fs.get_depth_frame().get_data()) > 0).mean()), 4)
        # long manual exposure for a dot-free reference of the same scene (the frame rate drops meanwhile)
        ds.set_option(rs.option.enable_auto_exposure, 0.0)
        ds.set_option(rs.option.exposure, 100000.0)
        ds.set_option(rs.option.gain, 128.0)
        refs = []
        t1 = time.monotonic()
        while time.monotonic() - t1 < 4.0:
            refs.append(np.asanyarray(pipe.wait_for_frames(5000).get_infrared_frame(1).get_data()).astype(np.float32))
        ir_ref = np.clip(np.mean(refs[-4:], axis=0), 0, 255).astype(np.uint8)
        # interleave check: emitter_on_off alternates emitter per frame
        ds.set_option(rs.option.enable_auto_exposure, 1.0)
        ds.set_option(rs.option.emitter_enabled, 1.0)
        il = []
        try:
            ds.set_option(rs.option.emitter_on_off, 1.0)
            for _ in range(20):
                fs = pipe.wait_for_frames(3000)
            for _ in range(12):
                fs = pipe.wait_for_frames(3000)
                d = fs.get_depth_frame()
                mode = d.get_frame_metadata(rs.frame_metadata_value.frame_laser_power_mode) if d.supports_frame_metadata(
                    rs.frame_metadata_value.frame_laser_power_mode) else None
                il.append(dict(mode=mode, valid=round(float((np.asanyarray(d.get_data()) > 0).mean()), 3),
                               ir_mean=round(float(np.asanyarray(fs.get_infrared_frame(1).get_data()).mean()), 1)))
        except Exception as ex:
            il.append(repr(ex))
        finally:
            try:
                ds.set_option(rs.option.emitter_on_off, 0.0)
            except Exception:
                pass
        out["interleave_frames"] = il
    finally:
        pipe.stop()
    on = ir_on[-1]
    dm = dot_mask(on)
    out["dot_pixel_fraction"] = round(float(dm.mean()), 4)
    fon = features(on)
    near_dot = cv2.dilate(dm.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
    on_dot = near_dot[fon[:, 1].astype(int), fon[:, 0].astype(int)] if len(fon) else np.zeros(0, bool)
    fref = features(ir_ref)

    def match(f1, f2, r=3.0):
        if not len(f1) or not len(f2):
            return 0.0
        d = np.linalg.norm(f1[:, None, :] - f2[None, :, :], axis=2).min(1)
        return float((d < r).mean())

    opened = cv2.morphologyEx(on, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    med = cv2.medianBlur(on, 5)
    fop, fmed = features(opened), features(med)
    t1 = time.perf_counter()
    for _ in range(20):
        cv2.morphologyEx(on, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    open_ms = (time.perf_counter() - t1) / 20 * 1000
    out["ir1_emitter_on"] = dict(mean=round(float(on.mean()), 1), features=len(fon), on_dots=round(float(on_dot.mean()), 3) if len(fon) else None,
                                 also_in_reference=round(match(fon, fref), 3))
    out["ir1_reference_emitter_off_long_exposure"] = dict(mean=round(float(ir_ref.mean()), 1), features=len(fref))
    out["ir1_emitter_off_auto_exposure"] = dict(mean=round(float(ir_off_auto.mean()), 1), features=len(features(ir_off_auto)))
    out["ir1_on_opened5"] = dict(features=len(fop), also_in_reference=round(match(fop, fref), 3), ms=round(open_ms, 2),
                                 on_dots=round(float(near_dot[fop[:, 1].astype(int), fop[:, 0].astype(int)].mean()), 3) if len(fop) else None)
    out["ir1_on_median5"] = dict(features=len(fmed), also_in_reference=round(match(fmed, fref), 3))
    out["color_aligned"] = dict(features=len(features(imgs["color_aligned"])))
    for k, im in (("vio_ir_on.png", on), ("vio_ir_ref.png", ir_ref), ("vio_ir_opened.png", opened), ("vio_color_aligned.png", imgs["color_aligned"]),
                  ("vio_ir_off_auto.png", ir_off_auto)):
        vis = cv2.cvtColor(im, cv2.COLOR_GRAY2BGR)
        f = {"vio_ir_on.png": fon, "vio_ir_ref.png": fref, "vio_ir_opened.png": fop}.get(k)
        if f is not None:
            for x, y in f:
                cv2.circle(vis, (int(x), int(y)), 3, (0, 0, 255), 1)
        cv2.imwrite(os.path.join(OUT_DIR, k), vis)
    save("vio", out, a.out)


# ----------------------------------------------------------------------------- floor (V6-06)
def cmd_floor(a):
    rs = _rs()
    from autonomy.depth import DepthProcessor
    from autonomy.types import DepthFrame
    pipe = rs.pipeline()
    fits = []
    try:
        prof = pipe.start(video_conf(rs, color=False))
        scale = prof.get_device().first_depth_sensor().get_depth_scale()
        for _ in range(15):
            pipe.wait_for_frames(3000)
        for _ in range(30):
            f = pipe.wait_for_frames(3000).get_depth_frame()
            w, h, fx, fy, cx, cy = frame_intrinsics(f)
            fr = DepthFrame(t=0.0, depth=to_m(f, scale), fx=fx, fy=fy, cx=cx, cy=cy)
            fits.append(DepthProcessor.fit_floor(None, fr))
    finally:
        pipe.stop()
    ok = [x for x in fits if x]
    out = {"t": time.strftime("%Y-%m-%d %H:%M:%S"), "fits": len(ok), "of": len(fits)}
    if ok:
        out.update({k: dict(median=float(np.median([x[k] for x in ok])), std=float(np.std([x[k] for x in ok]))) for k in ("z_m", "pitch_deg", "rms")})
        out["n_median"] = float(np.median([x["n"] for x in ok]))
    save("floor", out, a.out)


# ----------------------------------------------------------------------------- the adapter end to end
def cmd_adapter(a):
    """HardwareIO.connect_camera() only (no serial port is opened) with the RealSense defaults, read_frame at 50 Hz."""
    from adapters.hardware import HardwareIO
    from autonomy.config import load_config
    out = {"t": time.strftime("%Y-%m-%d %H:%M:%S")}
    sp = {"decimation_mode": "median", "spatial": {"alpha": 0.5, "delta": 20, "magnitude": 2, "holes": 0}}
    for name, rs_over, vio in (("emitter_on_default", {"emitter": 1}, False),
                               ("interleave_default", {"emitter": "auto"}, True),
                               ("emitter_on_median_spatial", {"emitter": 1, "filters": sp}, False)):
        ov = {"camera": {"source": "realsense", "width": 1280, "height": 720}, "depth": {"enabled": True, "realsense": dict(width=848, height=480, **rs_over)},
              "imu": {"source": "realsense"}, "vio": {"enabled": vio}}
        cfg = load_config(profile="hardware", stage=1, overrides=ov)
        io = HardwareIO(cfg, log=lambda *x: None)
        n = dict(frames=0, images=0, depth=0, imu=0, gray={})
        tick = []
        try:
            if not io.connect_camera():
                out[name] = dict(error=io.problems)
                continue
            t0 = time.monotonic()
            while time.monotonic() - t0 < 2.0:
                io.read_frame()
                time.sleep(0.02)
            t0 = time.monotonic()
            while time.monotonic() - t0 < a.secs:
                t1 = time.perf_counter()
                f = io.read_frame()
                tick.append((time.perf_counter() - t1) * 1000)
                n["frames"] += 1
                n["images"] += f.image_new
                n["depth"] += bool(f.depth_new)
                n["imu"] += len(f.imu_batch or [])
                if f.depth_new and "rs_gray" in f.aux:
                    k = f.aux["rs_gray"][3]
                    n["gray"][k] = n["gray"].get(k, 0) + 1
                time.sleep(0.02)
            T = time.monotonic() - t0
            st = io.cam.status()
            out[name] = dict(chain=st["filters"], depth_fps=st["depth_fps"], dropped=st["depth_dropped"], image_hz=round(n["images"] / T, 1), depth_hz=round(n["depth"] / T, 1), imu_hz=round(n["imu"] / T, 1), gray=n["gray"],
                             depth_shape=st["depth_shape"], depth_ms=st["depth_ms"], filter_ms=st["filter_ms"], latency_ms=st["latency_ms"],
                             read_frame_ms=dict(median=round(float(np.median(tick)), 2), p95=round(float(np.percentile(tick, 95)), 2)),
                             imu=st["imu"], problems=io.health()["problems"], imu_src=f.aux.get("imu_src"), cam_gravity=f.aux.get("cam_gravity"))
        finally:
            io.close()
    save("adapter", out, a.out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["rates", "filters", "presets", "noise", "imu", "vio", "floor", "adapter"])
    ap.add_argument("--secs", type=float, default=None)
    ap.add_argument("--accel-hz", type=int, default=100)
    ap.add_argument("--gyro-hz", type=int, default=200)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    a.secs = a.secs or dict(rates=10, filters=12, presets=3, noise=10, imu=60, adapter=15).get(a.cmd, 10)
    a.secs = min(a.secs, 180.0)                                         # hard cap: never hold the device long
    os.makedirs(OUT_DIR, exist_ok=True)
    globals()["cmd_" + a.cmd](a)


if __name__ == "__main__":
    main()
