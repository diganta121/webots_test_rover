#!/usr/bin/env python3
"""Vision benchmark: how long does one camera frame take on THIS computer, part by part, and can it keep up with 30 fps?

    python tools/bench_vision.py                      # 300 synthetic 1280x720 frames with 1-3 AprilTags, hardware profile
    python tools/bench_vision.py --label after --json bench_after.json
    python tools/bench_vision.py --set vision.quad_decimate=1 --set vision.nthreads=2     # try other settings
    python tools/bench_vision.py --webcam             # also open a real webcam (DirectShow and MSMF) and measure the delivered fps
    python tools/bench_vision.py --pass-mode all      # EVERY tag preprocessing pass on every search, in parallel threads (vs fallback)
    python tools/bench_vision.py --pass-mode all --yolo   # ... with the YOLO models running on their own threads at the same time
    python tools/bench_vision.py --webcam-run         # the whole vision job on frames from the real webcam (end to end), with the settings above

What is timed (milliseconds per frame, p50 / p95 / max over the run, and the Hz the median / p95 allow):
  decode      JPEG decode of a 720p frame (what the MJPG camera thread does for every frame)
  orient      rotate / flip (normally nothing)
  gray        BGR -> gray conversion
  track       crop-only detection of tags seen in the previous frame (replaces the full pass on most frames)
  full        full-frame AprilTag detection pass
  roi         full-resolution pass in a crop around a tracked tag
  fallback    extra preprocessing passes (CLAHE / sharpen / bright) after a miss
  tags        everything the detector spends on a frame (gray .. fallback)
  vo / gyro   ground visual odometry / camera gyro
  multi       (pass mode all) the slowest of the parallel passes of one search, summed over the searches of a frame
  job         the whole vision job of the core (_vision_job): this is what must fit in 33 ms for 30 Hz

The scene: tags rendered with cv2.warpPerspective from the tag bitmaps at 1.5-6 m, one drifting, one fixed, one near the edge;
some frames blurred (turning); a few frames without any tag (so the fallback passes run); a textured floor that moves (VO).
It never touches your config/user_overrides.yaml or data/ (temporary folders are used).
"""
import argparse
import json
import math
import os
import statistics
import sys
import tempfile
import time

os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="bench_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="bench_data_"))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from autonomy.config import deep_merge, load_config  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from autonomy.vision import CameraModel, render_tag_image  # noqa: E402


def pct(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p / 100.0 * len(v)))] if v else float("nan")


class Scene:
    """Synthetic frames: tags (warpPerspective from the tag bitmaps) over a moving textured floor."""

    def __init__(self, cam, tag_size, seed=0):
        self.cam, self.size = cam, tag_size
        rs = np.random.default_rng(seed)
        W, H = cam.width, cam.height
        tex = np.zeros((H * 2, W * 2), np.float32)
        for sc, amp in ((4, 45), (12, 35), (40, 25)):
            tex += amp * cv2.resize(rs.normal(0, 1, (H * 2 // sc + 2, W * 2 // sc + 2)).astype(np.float32), (W * 2, H * 2), interpolation=cv2.INTER_CUBIC)
        self.tex = np.clip(135 + tex, 20, 235).astype(np.uint8)
        self.bmp = {i: render_tag_image(i, 200) for i in range(3)}
        self.rs = rs

    def project(self, X, Y, Z, yaw_deg):
        S = self.size
        a = math.radians(yaw_deg)
        c, s = math.cos(a), math.sin(a)
        pts = []
        for (u, v) in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
            x, y = u * S / 2, v * S / 2
            P = np.array([X + c * x, Y + y, Z + s * x])
            pts.append([self.cam.fx * P[0] / P[2] + self.cam.cx, self.cam.fy * P[1] / P[2] + self.cam.cy])
        return np.array(pts, np.float32)

    def frame(self, i, tags, blur=0.0):
        cam = self.cam
        W, H = cam.width, cam.height
        ox, oy = int(40 + 12 * math.sin(i / 25.0) + i * 0.8) % (W // 2), int(60 + 20 * math.cos(i / 31.0) + i * 0.5) % (H // 2)
        img = np.ascontiguousarray(self.tex[oy:oy + H, ox:ox + W])
        for tid, X, Y, Z, yaw in tags:
            bmp, b = self.bmp[tid]
            N = bmp.shape[0]
            inner = N - 2 * b
            S = self.size
            self.size = S * N / inner
            dst = self.project(X, Y, Z, yaw)
            self.size = S
            if dst[:, 0].max() < 0 or dst[:, 0].min() > W or dst[:, 1].max() < 0 or dst[:, 1].min() > H:
                continue
            Hm = cv2.getPerspectiveTransform(np.array([[0, 0], [N, 0], [N, N], [0, N]], np.float32), dst)
            warped = cv2.warpPerspective(bmp, Hm, (W, H), flags=cv2.INTER_AREA)
            mask = cv2.warpPerspective(np.full_like(bmp, 255), Hm, (W, H), flags=cv2.INTER_NEAREST)
            img = np.where(mask > 0, warped, img)
        if blur > 0:
            img = cv2.GaussianBlur(img, (0, 0), blur)
        noise = self.rs.normal(0, 2.5, img.shape)
        img = np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def run_synthetic(args):
    ov = {"vo": {"enabled": not args.no_vo}, "memory": {"dir": os.environ["CATERPILLAR_DATA_DIR"], "load_map": False, "autosave": False},
          "dashboard": {"enabled": False}, "features": {"imu": False}, "vision": {"fallback_passes": ["clahe", "sharpen", "bright"]}}
    for kv in args.set or []:
        k, v = kv.split("=", 1)
        d = ov
        ks = k.split(".")
        for p in ks[:-1]:
            d = d.setdefault(p, {})
        d[ks[-1]] = json.loads(v) if v[:1] in "0123456789-[{tf" else v
    if args.pass_mode:
        ov["vision"]["pass_mode"] = args.pass_mode
    cfg = load_config(profile=args.profile, stage=1, overrides=ov)
    cfg["runtime"]["vision_worker"] = "inline"
    core = AutonomyCore(cfg)
    cam = core.cam
    print(f"profile {args.profile}: camera {cam.width}x{cam.height} hfov {math.degrees(cam.hfov):.1f} deg, tag {cfg['vision']['tag_size_m']} m, "
          f"detector {core.detector.backend} threads {core.detector.nthreads} decimate {core.detector.decimate}, "
          f"VO {'on' if core.vo else 'off'}, gyro {'on' if core.vgyro else 'off'}, roi_tracking {cfg['vision'].get('roi_tracking')}, "
          f"full_every_n {cfg['vision'].get('full_every_n', '-')}, budget_ms {cfg['vision'].get('budget_ms', '-')}")
    sc = Scene(cam, cfg["vision"]["tag_size_m"])
    n = args.frames
    rows = {k: [] for k in ("decode", "orient", "gray", "track", "full", "roi", "fallback", "multi", "tags", "vo", "gyro", "job")}
    ym = None
    if args.yolo:
        from autonomy.yolo import YoloManager
        cfg["yolo"]["backend"] = "ultralytics"
        ym = YoloManager(cfg, cam, lambda m, lv="INFO", c="", **k: print("  yolo:", m))
    found_n = 0
    wanted_n = 0
    for i in range(n):
        phase = i / n
        blur = 1.6 if (i // 20) % 4 == 3 else 0.0                         # a turning burst every 80 frames
        tags = []
        miss = 0.50 <= phase < 0.58                                       # a stretch with no tag at all (fallback passes run)
        if not miss:
            tags.append((0, 0.25 * math.sin(i / 40.0), 0.05, 5.5 - 4.0 * phase, 10 * math.sin(i / 50.0)))       # approaching, swaying
            tags.append((1, -0.6, 0.0, 3.3, 25.0))                                                               # fixed, off axis
            if phase > 0.3:
                tags.append((2, 1.3, 0.0, 2.2, -30.0))                                                           # near the right edge
        img = sc.frame(i, tags, blur)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        t0 = time.perf_counter()
        dec = cv2.imdecode(jpg, cv2.IMREAD_COLOR)
        rows["decode"].append((time.perf_counter() - t0) * 1000.0)
        t0 = time.perf_counter()
        det = core.detector
        det.prof = {}
        core.w_prev = 0.6 if blur else 0.0                              # the rover is turning during the blurred bursts
        r = core._vision_job(dict(img=dec, t=i / 30.0, want=0, t_now=i / 30.0, aux=None))
        rows["job"].append((time.perf_counter() - t0) * 1000.0)
        parts = r.get("parts", {})
        rows["orient"].append(parts.get("orient", 0.0))
        rows["tags"].append(parts.get("tags", 0.0))
        for k in ("vo", "gyro"):
            if k in parts:
                rows[k].append(parts[k])
        if ym is not None:                                              # the models run on their own threads, at their own rates
            ym.submit(dec, time.monotonic(), (0.0, 0.0, 0.0))
            while ym.poll():
                pass
        for k in ("gray", "track", "full", "roi", "fallback", "multi"):
            if k in getattr(det, "prof", {}):
                rows[k].append(det.prof[k])
        wanted_n += 0 if miss else 1
        found_n += 1 if any(o.id == 0 for o in r["obs"]) else 0
    out = {}
    print(f"\n{'part':10s} {'n':>4s} {'p50':>8s} {'p95':>8s} {'max':>8s} {'mean':>8s}   Hz@p50  Hz@p95")
    for k, v in rows.items():
        if not v:
            continue
        p50, p95 = pct(v, 50), pct(v, 95)
        out[k] = dict(n=len(v), p50=round(p50, 2), p95=round(p95, 2), max=round(max(v), 2), mean=round(statistics.mean(v), 2),
                      hz_p50=round(1000.0 / p50, 1) if p50 > 0 else None, hz_p95=round(1000.0 / p95, 1) if p95 > 0 else None)
        print(f"{k:10s} {len(v):4d} {p50:8.2f} {p95:8.2f} {max(v):8.2f} {statistics.mean(v):8.2f}   {out[k]['hz_p50'] or 0:6.0f}  {out[k]['hz_p95'] or 0:6.0f}")
    out["_detected_wanted_tag"] = f"{found_n}/{wanted_n} frames"
    out["_pass_mode"] = core.detector.pass_report()
    if core.detector.multi:
        print("\nper-pass (hits = detections found / searches; best = times it gave the winning measurement; ms = EMA per search):")
        for pp in out["_pass_mode"]["passes"]:
            print(f"  {pp['name']:8s} hits {pp.get('hits', 0):5d} / {pp.get('frames', 0):5d}  best {pp.get('wins', 0):5d}  {pp.get('ms', 0):6.2f} ms")
    if ym is not None:
        out["_yolo"] = ym.models_status()
        print("\nYOLO models (own threads, running during the run):")
        for m in out["_yolo"]:
            print(f"  {m['name']:8s} {m['state']:8s} {m['device'] or '-':8s} size {m['imgsz']:4d}  {m['ms']:7.1f} ms per image  {m['frames']} images  {m['error']}")
        ym.close()
    core.close()
    out["_cpu_count"] = os.cpu_count()
    print(f"\nwanted tag (id 0) detected in {found_n} of {wanted_n} frames where it was in view; achievable vision rate "
          f"{out['job']['hz_p50']} Hz (median) / {out['job']['hz_p95']} Hz (p95)")
    return out


def try_webcam(secs=10.0, size=(1280, 720), fps=30):
    """Open webcam indices 0-2 with DirectShow and MSMF, ask for MJPG 1280x720 30 fps, measure the delivered rate for `secs`."""
    res = []
    backends = [("DSHOW", getattr(cv2, "CAP_DSHOW", None)), ("MSMF", getattr(cv2, "CAP_MSMF", None)), ("default", 0)]
    for idx in range(3):
        for name, be in backends:
            if be is None:
                continue
            t0 = time.perf_counter()
            cap = cv2.VideoCapture(idx, be) if be else cv2.VideoCapture(idx)
            open_s = time.perf_counter() - t0
            if not cap.isOpened():
                cap.release()
                continue
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
            cap.set(cv2.CAP_PROP_FPS, fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            fc = int(cap.get(cv2.CAP_PROP_FOURCC))
            info = dict(index=idx, backend=name, open_s=round(open_s, 2), reported=dict(w=int(cap.get(3)), h=int(cap.get(4)), fps=cap.get(cv2.CAP_PROP_FPS),
                                                                                  fourcc="".join(chr((fc >> 8 * i) & 0xFF) for i in range(4)) if fc > 0 else ""))
            n, shape, t_start, gaps, last = 0, None, time.perf_counter(), [], None
            while time.perf_counter() - t_start < secs:
                ok, f = cap.read()
                now = time.perf_counter()
                if not ok:
                    time.sleep(0.01)
                    continue
                if last is not None:
                    gaps.append((now - last) * 1000.0)
                last = now
                n += 1
                shape = f.shape
            cap.release()
            el = time.perf_counter() - t_start
            info.update(delivered_fps=round(n / el, 1), frames=n, shape=list(shape[1::-1]) if shape else None,
                        gap_p50_ms=round(pct(gaps, 50), 1) if gaps else None, gap_p95_ms=round(pct(gaps, 95), 1) if gaps else None)
            res.append(info)
            print("  webcam:", info)
    if not res:
        print("  no webcam could be opened (cv2.VideoCapture failed for indices 0-2 with DSHOW, MSMF and the default backend)")
    return res


def run_webcam_job(args):
    """The vision job (tags with the configured pass mode, VO, camera gyro) on LIVE frames of the first webcam that opens: end to end."""
    ov = {"vo": {"enabled": not args.no_vo}, "memory": {"dir": os.environ["CATERPILLAR_DATA_DIR"], "load_map": False, "autosave": False},
          "dashboard": {"enabled": False}, "features": {"imu": False}}
    if args.pass_mode:
        ov["vision"] = {"pass_mode": args.pass_mode}
    cfg = load_config(profile=args.profile, stage=1, overrides=ov)
    cfg["runtime"]["vision_worker"] = "inline"
    cap, name = None, ""
    for idx in range(3):
        for nm, be in (("DSHOW", getattr(cv2, "CAP_DSHOW", None)), ("MSMF", getattr(cv2, "CAP_MSMF", None))):
            if be is None:
                continue
            c = cv2.VideoCapture(idx, be)
            if c.isOpened():
                c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                c.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
                c.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
                c.set(cv2.CAP_PROP_FPS, 30)
                ok, f = c.read()
                if ok:
                    cap, name = c, f"index {idx} {nm}"
                    break
            c.release()
        if cap is not None:
            break
    if cap is None:
        print("  no webcam could be opened")
        return None
    core = AutonomyCore(cfg)
    ok, f = cap.read()
    core._check_image_size(f)
    print(f"  webcam {name}: {f.shape[1]}x{f.shape[0]}, pass mode {core.detector.pass_report()['mode']}")
    job, per, n_tag, t_start, last, gaps = [], [], 0, time.perf_counter(), None, []
    while time.perf_counter() - t_start < args.webcam_run_secs:
        t0 = time.perf_counter()
        ok, f = cap.read()
        if not ok:
            continue
        now = time.perf_counter()
        if last is not None:
            gaps.append((now - last) * 1000.0)
        last = now
        t1 = time.perf_counter()
        r = core._vision_job(dict(img=f, t=now, want=None, t_now=now, aux=None))
        job.append((time.perf_counter() - t1) * 1000.0)
        n_tag += 1 if r["obs"] else 0
    cap.release()
    el = time.perf_counter() - t_start
    out = dict(webcam=name, frames=len(job), fps_delivered_and_processed=round(len(job) / el, 1), job_p50=round(pct(job, 50), 2), job_p95=round(pct(job, 95), 2),
               frame_gap_p50=round(pct(gaps, 50), 1) if gaps else None, frames_with_a_tag=n_tag, passes=core.detector.pass_report())
    print("  ", {k: v for k, v in out.items() if k != "passes"})
    core.close()
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--frames", type=int, default=300)
    ap.add_argument("--profile", default="hardware")
    ap.add_argument("--no-vo", action="store_true", help="leave visual odometry out")
    ap.add_argument("--set", action="append", help="config override, e.g. --set vision.quad_decimate=1")
    ap.add_argument("--label", default="")
    ap.add_argument("--json", default=None)
    ap.add_argument("--webcam", action="store_true")
    ap.add_argument("--webcam-secs", type=float, default=10.0)
    ap.add_argument("--pass-mode", choices=("all", "fallback"), default=None, help="tag detector: every preprocessing pass in parallel, or fallback only (default: the profile's)")
    ap.add_argument("--yolo", action="store_true", help="also run the YOLO models (ultralytics + weights in models/) on their own threads during the run")
    ap.add_argument("--webcam-run", action="store_true", help="run the vision job on live frames of the first webcam that opens (end to end)")
    ap.add_argument("--webcam-run-secs", type=float, default=15.0)
    a = ap.parse_args()
    res = dict(label=a.label, synthetic=run_synthetic(a))
    if a.webcam_run:
        print("\nreal webcam, whole vision job:")
        res["webcam_run"] = run_webcam_job(a)
    if a.webcam:
        print("\nreal webcam:")
        res["webcam"] = try_webcam(a.webcam_secs)
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(res, fh, indent=1)
        print("written", a.json)


if __name__ == "__main__":
    main()
