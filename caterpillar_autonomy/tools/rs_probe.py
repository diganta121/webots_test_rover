"""RealSense probe (HW-01): what the device delivers on THIS laptop. Read-only, time-limited, always releases the device.

    python tools/rs_probe.py [--secs 6] [--out data_v7/hw/probe.json]

Reports: device (name, serial, firmware, USB type), depth / colour / accel / gyro stream profiles, delivered rates with depth 848x480 + colour
1280x720 + IMU together, frame drops, timestamp domain, host latency, valid-pixel fraction, and a plane fit of the lower depth rows (floor or
desk: the RMS is the sensor noise there). Nothing here moves the rover.
"""
import argparse
import json
import os
import sys
import time

import numpy as np


def plane_fit(P):
    """(rms, normal, d) of a least-squares plane through P (N, 3), RANSAC-robust."""
    if len(P) < 200:
        return None
    rs = np.random.default_rng(0)
    best, best_n = None, 0
    for _ in range(80):
        i = rs.choice(len(P), 3, replace=False)
        n = np.cross(P[i[1]] - P[i[0]], P[i[2]] - P[i[0]])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((P - P[i[0]]) @ n) < 0.01
        if inl.sum() > best_n:
            best, best_n = inl, int(inl.sum())
    Q = P[best]
    c = Q.mean(0)
    n = np.linalg.svd(Q - c)[2][-1]
    res = (Q - c) @ n
    return dict(rms_mm=round(float(np.sqrt(np.mean(res ** 2))) * 1000, 2), inliers=round(best_n / len(P), 3), dist_m=round(float(np.median(np.linalg.norm(Q, axis=1))), 3))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--secs", type=float, default=6.0)
    ap.add_argument("--out", default="data_v7/hw/probe.json")
    a = ap.parse_args()
    import pyrealsense2 as rs
    out = {"t": time.strftime("%Y-%m-%d %H:%M:%S")}
    ctx = rs.context()
    devs = list(ctx.query_devices())
    if not devs:
        print("no RealSense found")
        return 1
    d = devs[0]
    info = lambda k: d.get_info(k) if d.supports(k) else None      # noqa: E731
    out["device"] = dict(name=info(rs.camera_info.name), serial=info(rs.camera_info.serial_number), fw=info(rs.camera_info.firmware_version),
                         usb=info(rs.camera_info.usb_type_descriptor))
    prof = {}
    for s in d.query_sensors():
        name = s.get_info(rs.camera_info.name)
        ps = set()
        for p in s.get_stream_profiles():
            try:
                v = p.as_video_stream_profile()
                ps.add(f"{p.stream_name()} {v.width()}x{v.height()}@{p.fps()} {p.format()}".replace("format.", ""))
            except RuntimeError:
                ps.add(f"{p.stream_name()}@{p.fps()} {p.format()}".replace("format.", ""))
        prof[name] = sorted(x for x in ps if ("Depth 848x480" in x or "Color 1280x720" in x or "Accel" in x or "Gyro" in x))
    out["profiles"] = prof
    pipe = rs.pipeline()
    conf = rs.config()
    conf.enable_device(out["device"]["serial"])
    conf.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 30)
    conf.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
    imu_ok = True
    try:
        conf.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, 100)
        conf.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, 200)
    except RuntimeError:
        imu_ok = False
    n = dict(depth=0, color=0, accel=0, gyro=0)
    acc, gyr, lat, dts, last_depth_ts = [], [], [], [], None
    domain = None
    last = None
    t0 = time.monotonic()
    try:
        p = pipe.start(conf)
        ds = p.get_device().first_depth_sensor()
        scale = ds.get_depth_scale()
        di = p.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
        out["depth_intrinsics"] = dict(w=di.width, h=di.height, fx=round(di.fx, 2), fy=round(di.fy, 2), cx=round(di.ppx, 2), cy=round(di.ppy, 2),
                                       model=str(di.model), coeffs=[round(c, 4) for c in di.coeffs])
        out["depth_scale"] = scale
        while time.monotonic() - t0 < a.secs:
            fs = pipe.wait_for_frames(2000)
            now = time.time() * 1000.0
            for f in fs:
                st = f.get_profile().stream_type()
                if st == rs.stream.depth:
                    n["depth"] += 1
                    domain = str(f.get_frame_timestamp_domain())
                    ts = f.get_timestamp()
                    if "global" in domain.lower() or "system" in domain.lower():
                        lat.append(now - ts)
                    if last_depth_ts is not None:
                        dts.append(ts - last_depth_ts)
                    last_depth_ts = ts
                    last = np.asanyarray(f.get_data()).astype(np.float32) * scale
                elif st == rs.stream.color:
                    n["color"] += 1
                elif st == rs.stream.accel:
                    n["accel"] += 1
                    m = f.as_motion_frame().get_motion_data()
                    acc.append((m.x, m.y, m.z))
                elif st == rs.stream.gyro:
                    n["gyro"] += 1
                    m = f.as_motion_frame().get_motion_data()
                    gyr.append((m.x, m.y, m.z))
            # motion frames arrive inside the frameset only when synced; the pipeline also returns them in framesets
    except RuntimeError as e:
        out["error"] = repr(e)
    finally:
        try:
            pipe.stop()
        except Exception:
            pass
    T = time.monotonic() - t0
    out["imu_enabled"] = imu_ok
    out["rates_hz"] = {k: round(v / T, 1) for k, v in n.items()}
    if dts:
        dts = np.array(dts)
        out["depth_interval_ms"] = dict(median=round(float(np.median(dts)), 1), p95=round(float(np.percentile(dts, 95)), 1),
                                        drops=int((dts > 1.5 * np.median(dts)).sum()))
    out["timestamp_domain"] = domain
    if lat:
        out["host_latency_ms"] = dict(median=round(float(np.median(lat)), 1), p95=round(float(np.percentile(lat, 95)), 1))
    if acc:
        A = np.array(acc)
        g = A.mean(0)
        out["accel"] = dict(mean=[round(float(v), 3) for v in g], norm=round(float(np.linalg.norm(g)), 3), std=[round(float(v), 4) for v in A.std(0)])
        # camera frame: x right, y down, z forward. Pitch (+ = looking down) and roll from gravity
        out["camera_pitch_deg_from_accel"] = round(float(np.degrees(np.arctan2(-g[2], -g[1]))), 2) if abs(g[1]) > 1e-6 else None
        out["camera_roll_deg_from_accel"] = round(float(np.degrees(np.arctan2(g[0], -g[1]))), 2) if abs(g[1]) > 1e-6 else None
    if gyr:
        G = np.array(gyr)
        out["gyro"] = dict(mean_dps=[round(float(np.degrees(v)), 3) for v in G.mean(0)], std_dps=[round(float(np.degrees(v)), 3) for v in G.std(0)])
    if last is not None:
        d = last
        out["valid_frac"] = round(float((d > 0).mean()), 3)
        h, w = d.shape
        fx, fy, cx, cy = out["depth_intrinsics"]["fx"], out["depth_intrinsics"]["fy"], out["depth_intrinsics"]["cx"], out["depth_intrinsics"]["cy"]
        v0 = int(h * 0.6)
        sub = d[v0::2, ::2]
        u = np.arange(0, w, 2)[None, :].repeat(sub.shape[0], 0)
        v = np.arange(v0, h, 2)[:, None].repeat(sub.shape[1], 1)
        ok = (sub > 0.2) & (sub < 4.0)
        z = sub[ok]
        P = np.stack([(u[ok] - cx) / fx * z, (v[ok] - cy) / fy * z, z], 1)
        out["lower_rows_plane"] = plane_fit(P)
        out["depth_pctl_m"] = [round(float(x), 2) for x in np.percentile(d[d > 0], [5, 50, 95])] if (d > 0).any() else None
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    with open(a.out, "w") as fh:
        json.dump(out, fh, indent=1)
    print(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
