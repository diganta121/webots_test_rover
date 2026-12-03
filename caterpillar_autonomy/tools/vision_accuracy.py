"""Vision accuracy check on rendered images with KNOWN distances (no rover needed).

    python tools/vision_accuracy.py                 # tags + YOLO objects, hardware camera (1280x720)
    python tools/vision_accuracy.py --part tags     # only the AprilTag range / detection-rate table
    python tools/vision_accuracy.py --part yolo     # only the YOLO box -> floor distance table
    python tools/vision_accuracy.py --photo pic.jpg --dist 2.40 [--lat 0.0] [--model objects]
                                                    # REAL photo from the rover camera, object standing at a tape-measured
                                                    # distance: prints the distance the code gets and the camera.pitch_deg
                                                    # that makes it right (paste it into the dashboard / user overrides)

Tags: rendered at 0.8-7 m under clean / blur / dark / low contrast / noise, `fallback` vs `all` pass mode.
YOLO: a real person cut-out (ultralytics' sample photo) pasted standing on a rendered sand floor at a known distance;
the COCO model detects it and the box bottom is projected onto the floor (GroundProjector, the code the core uses).
A second run renders the floor with the camera tilted 3 deg down while the config says 0: the error it causes and the
pitch the calibration recovers from one sample.
Writes nothing into config/ or data/.
"""
import argparse
import math
import os
import sys
import tempfile

os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="vacc_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="vacc_data_"))
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from autonomy.config import load_config  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from autonomy.yolo import GroundProjector  # noqa: E402
from bench_vision import Scene  # noqa: E402


def make_cfg(args, pass_mode="fallback"):
    ov = {"memory": {"dir": os.environ["CATERPILLAR_DATA_DIR"], "load_map": False, "autosave": False},
          "dashboard": {"enabled": False}, "features": {"imu": False}, "vo": {"enabled": False},
          "camera": {k: v for k, v in (("z_m", args.z), ("pitch_deg", args.pitch)) if v is not None},
          "vision": {"pass_mode": pass_mode, "fallback_passes": ["clahe", "sharpen", "bright"]}}
    cfg = load_config(profile="hardware", stage=1, overrides=ov)
    cfg["runtime"]["vision_worker"] = "inline"
    return cfg


# ------------------------------------------------------------------------------------------------ tags
CONDS = {
    "clean": lambda im, rs: im,
    "blur1.5": lambda im, rs: cv2.GaussianBlur(im, (0, 0), 1.5),
    "dark": lambda im, rs: (im.astype(np.float32) * 0.25).astype(np.uint8),
    "lowcon": lambda im, rs: (110 + (im.astype(np.float32) - 128) * 0.25).clip(0, 255).astype(np.uint8),
    "noise12": lambda im, rs: (im.astype(np.float32) + rs.normal(0, 12, im.shape)).clip(0, 255).astype(np.uint8),
}


def part_tags(args):
    dists = [0.8, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0]
    print("\n=== AprilTag range accuracy (rendered, true range known) ===")
    for mode in ("fallback", "all"):
        cfg = make_cfg(args, mode)
        cfg["camera"]["pitch_deg"] = 0.0          # the tag renderer draws a level camera
        core = AutonomyCore(cfg)
        det, cam = core.detector, core.cam
        sc = Scene(cam, cfg["vision"]["tag_size_m"], seed=1)
        rs = np.random.default_rng(2)
        print(f"\npass_mode {mode}: camera {cam.width}x{cam.height}, tag {cfg['vision']['tag_size_m']} m. "
              "cell = detected/tries, mean range error % (signed)")
        print(f"{'cond':8s}" + "".join(f"{d:>11.1f}m" for d in dists))
        for cn, fn in CONDS.items():
            row = f"{cn:8s}"
            for d in dists:
                hit, errs = 0, []
                for k in range(args.reps):
                    x, yaw = 0.35 * math.sin(k * 1.7) * d / 3, 20 * math.sin(k * 2.3)
                    img = sc.frame(k * 7, [(0, x, 0.0, d, yaw)])
                    img = fn(img, rs)
                    det._track = {} if hasattr(det, "_track") else None
                    obs = [o for o in det.observe(img, 100.0 * k + d, want_id=0) if o.id == 0]
                    if obs:
                        hit += 1
                        tr = math.hypot(d + cfg["camera"]["x_m"], x - cfg["camera"]["y_m"])   # truth from the ROBOT origin (camera sits x_m ahead)
                        errs.append((obs[0].range_m - tr) / tr * 100)
                cell = f"{hit}/{args.reps} {np.mean(errs):+.1f}" if errs else f"{hit}/{args.reps}   -"
                row += f"{cell:>12s}"
            print(row)
        core.close()


# ------------------------------------------------------------------------------------------------ yolo
class Rig:
    """Renders what a camera at height z, pitch th (+ down) sees: a sand floor + objects standing on it."""

    def __init__(self, cam, x, y, z, pitch_deg, seed=0):
        self.cam, self.c, self.th = cam, (x, y, z), math.radians(pitch_deg)
        rs = np.random.default_rng(seed)
        n = 1024
        tex = np.zeros((n, n), np.float32)
        for scl, amp in ((2, 18), (8, 22), (32, 18)):
            tex += amp * cv2.resize(rs.normal(0, 1, (n // scl, n // scl)).astype(np.float32), (n, n), interpolation=cv2.INTER_CUBIC)
        self.tex = cv2.cvtColor(np.clip(150 + tex, 40, 240).astype(np.uint8), cv2.COLOR_GRAY2BGR)
        self.tex = (self.tex * np.array([0.75, 0.9, 1.0])).astype(np.uint8)       # sandy tint (BGR)

    def project(self, X, Y, Z):
        cx_, cy_, cz_ = self.c
        th = self.th
        d = np.array([X - cx_, Y - cy_, Z - cz_])
        zc = d @ np.array([math.cos(th), 0, -math.sin(th)])
        xc = d @ np.array([0, -1.0, 0])
        yc = d @ np.array([-math.sin(th), 0, -math.cos(th)])
        return self.cam.fx * xc / zc + self.cam.cx, self.cam.fy * yc / zc + self.cam.cy

    def floor(self):
        cam = self.cam
        W, H = cam.width, cam.height
        u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
        xc, yc = (u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy
        th = self.th
        fwd, down = math.cos(th) - yc * math.sin(th), math.sin(th) + yc * math.cos(th)
        ok = down > 1e-3
        t = np.where(ok, self.c[2] / np.where(ok, down, 1), 0)
        gx, gy = fwd * t, -xc * t
        ppm = 160.0                                                     # texture pixels per metre (tiled)
        mx, my = (gx * ppm) % 1024, (gy * ppm) % 1024
        img = cv2.remap(self.tex, mx.astype(np.float32), my.astype(np.float32), cv2.INTER_LINEAR)
        far = np.clip((t - 6) / 10, 0, 1)[..., None]
        img = (img * (1 - 0.5 * far) + 180 * 0.5 * far).astype(np.uint8)
        sky = np.zeros_like(img)
        sky[:] = (200, 190, 175)
        return np.where((ok & (t < 40))[..., None], img, sky)

    def paste(self, img, crop, X, Y, height_m):
        u0, v0 = self.project(X, Y, 0.0)
        _, v1 = self.project(X, Y, height_m)
        hp = v0 - v1
        if hp < 8:
            return None
        s = hp / crop.shape[0]
        wpx = max(2, int(round(crop.shape[1] * s)))
        hpx = max(2, int(round(hp)))
        c = cv2.resize(crop, (wpx, hpx), interpolation=cv2.INTER_AREA)
        x0, y0 = int(round(u0 - wpx / 2)), int(round(v0 - hpx))
        H, W = img.shape[:2]
        xa, ya, xb, yb = max(x0, 0), max(y0, 0), min(x0 + wpx, W), min(y0 + hpx, H)
        if xb <= xa or yb <= ya:
            return None
        img[ya:yb, xa:xb] = c[ya - y0:yb - y0, xa - x0:xb - x0]
        return (x0, y0, x0 + wpx, y0 + hpx)


def person_crop(model):
    import ultralytics
    src = cv2.imread(os.path.join(os.path.dirname(ultralytics.__file__), "assets", "bus.jpg"))
    res = model.predict(src, conf=0.5, verbose=False)[0]
    best = None
    for b in res.boxes:
        if model.names[int(b.cls)] == "person":
            x1, y1, x2, y2 = (int(v) for v in b.xyxy[0].tolist())
            if best is None or (y2 - y1) > best[3] - best[1]:
                best = (x1, y1, x2, y2)
    x1, y1, x2, y2 = best
    return src[y1:y2, x1:x2].copy()


def load_model(cfg, name):
    from ultralytics import YOLO
    m = cfg["yolo"]["models"][name]["model"] if name != "rocks" else cfg["yolo"]["model"]
    return YOLO(os.path.join(ROOT, m) if not os.path.isabs(m) else m)


def detect_best(model, img, want="person", conf=0.25, imgsz=640):
    res = model.predict(img, conf=conf, imgsz=imgsz, verbose=False)[0]
    best = None
    for b in res.boxes:
        if want is None or model.names[int(b.cls)] == want:
            if best is None or float(b.conf) > best[0]:
                best = (float(b.conf), tuple(float(v) for v in b.xyxy[0].tolist()))
    return best


def run_yolo_table(cfg, model, crop, true_pitch, label, imgsz):
    cam = cfg_cam(cfg)
    c = cfg["camera"]
    rig = Rig(cam, c["x_m"], c["y_m"], c["z_m"], true_pitch)
    proj = GroundProjector(cfg, cam)
    base = rig.floor()
    rows = []
    print(f"\n{label}  (config pitch {c['pitch_deg']} deg, true pitch {true_pitch} deg, camera z {c['z_m']} m, YOLO input {imgsz})")
    print(f"{'true fwd':>8s} {'lat':>5s} {'det':>4s} {'conf':>5s} {'est fwd':>8s} {'est lat':>8s} {'err m':>7s} {'err %':>6s} {'box-bottom px err':>18s}")
    for d in (1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0):
        for lat in (0.0, 0.6):
            img = base.copy()
            box = rig.paste(img, crop, d, lat, 1.70)
            if box is None:
                continue
            hit = detect_best(model, img, imgsz=imgsz)
            if hit is None:
                print(f"{d:8.1f} {lat:5.1f}   no")
                rows.append(dict(d=d, lat=lat, ok=False))
                continue
            conf, (x1, y1, x2, y2) = hit
            from autonomy.yolo import Detection
            dd = Detection("obstacle", conf, (x1, y1, x2, y2))
            g = proj.project_disc(dd, cfg["yolo"]["nominal_r"])          # what the core does (incl. cut-off boxes)
            if g is not None and not dd.cut:
                g = proj.ground_point((x1 + x2) / 2, y2)                  # floor contact itself (no radius added)
            if g is None:
                print(f"{d:8.1f} {lat:5.1f}  yes {conf:5.2f}   above horizon")
                continue
            e = math.hypot(g[0] - d, g[1] - lat)
            rows.append(dict(d=d, lat=lat, ok=True, est=g, err=e, v=y2))
            print(f"{d:8.1f} {lat:5.1f}  yes {conf:5.2f} {g[0]:8.2f} {g[1]:8.2f} {e:7.2f} {100 * (g[0] - d) / d:+6.1f} {y2 - box[3]:+18.1f} y2={y2:.0f}{'  cut off' if dd.cut else ''}")
    return rows, proj


def cfg_cam(cfg):
    core = AutonomyCore(cfg)
    cam = core.cam
    core.close()
    return cam


def part_yolo(args):
    print("\n=== YOLO object distance (person cut-out standing on a rendered floor at a known distance) ===")
    cfg = make_cfg(args)
    model = load_model(cfg, "objects")
    crop = person_crop(model)
    for imgsz in (416, 640):
        rows, _ = run_yolo_table(cfg, model, crop, cfg["camera"]["pitch_deg"], f"[A] geometry right, input {imgsz}", imgsz)
        ok = [r for r in rows if r["ok"]]
        if ok:
            print(f"   detected {len(ok)}/{len(rows)}; median error {np.median([r['err'] for r in ok]):.2f} m, "
                  f"max {max(r['err'] for r in ok):.2f} m")
    p0 = cfg["camera"]["pitch_deg"]
    rows, proj = run_yolo_table(cfg, model, crop, p0 + 3.0, "[B] camera really tilted 3 deg down, config not told", 640)
    ok = [r for r in rows if r["ok"] and r["lat"] == 0.0]
    if ok:
        one = min(ok, key=lambda r: abs(r["d"] - 2.5))
        fit = proj.calibrate_pitch(one["v"], one["d"])
        fits = [proj.calibrate_pitch(r["v"], r["d"]) for r in ok if r["d"] <= 5]
        print(f"   calibration from ONE sample at {one['d']} m: pitch {fit:.2f} deg (true {p0 + 3.0}); "
              f"from all samples <= 5 m: median {np.median(fits):.2f} deg")
        cfg["camera"]["pitch_deg"] = float(np.median(fits))
        rows2, _ = run_yolo_table(cfg, model, crop, p0 + 3.0, "[C] after the pitch calibration", 640)
        ok2 = [r for r in rows2 if r["ok"]]
        if ok2:
            print(f"   median error {np.median([r['err'] for r in ok2]):.2f} m, max {max(r['err'] for r in ok2):.2f} m")
        cfg["camera"]["pitch_deg"] = p0

    print("\n=== pothole model on rendered sand pits (trained on road photos: this is a smoke test) ===")
    pm = load_model(cfg, "pothole")
    cam = cfg_cam(cfg)
    rig = Rig(cam, cfg["camera"]["x_m"], cfg["camera"]["y_m"], cfg["camera"]["z_m"], cfg["camera"]["pitch_deg"], seed=3)
    base = rig.floor()
    proj = GroundProjector(cfg, cam)
    for d in (1.5, 2.5, 3.5, 5.0):
        img = base.copy()
        pts = []
        rs = np.random.default_rng(int(d * 10))
        for a in np.linspace(0, 2 * math.pi, 40, endpoint=False):
            r = 0.35 * (1 + 0.15 * rs.normal())
            u, v = rig.project(d + r * math.cos(a), r * 1.3 * math.sin(a), 0.0)
            pts.append((u, v))
        poly = np.array(pts, np.int32)
        mask = np.zeros(img.shape[:2], np.uint8)
        cv2.fillPoly(mask, [poly], 255)
        mask = cv2.GaussianBlur(mask, (0, 0), 3) / 255.0
        img = (img * (1 - 0.65 * mask[..., None])).astype(np.uint8)
        hit = detect_best(pm, img, want=None, conf=0.15)
        if hit:
            conf, (x1, y1, x2, y2) = hit
            g = proj.ground_point((x1 + x2) / 2, y1 + 0.65 * (y2 - y1))
            print(f"  pit at {d:.1f} m: detected conf {conf:.2f}, estimated {g[0]:.2f} m" if g else f"  pit at {d:.1f} m: above horizon")
        else:
            print(f"  pit at {d:.1f} m: not detected (conf >= 0.15)")


def part_photo(args):
    cfg = make_cfg(args)
    model = load_model(cfg, args.model)
    img = cv2.imread(args.photo)
    if img is None:
        sys.exit(f"cannot read {args.photo}")
    cam = cfg_cam(cfg)
    if (img.shape[1], img.shape[0]) != (cam.width, cam.height):
        print(f"note: photo {img.shape[1]}x{img.shape[0]} resized to the camera model {cam.width}x{cam.height}")
        img = cv2.resize(img, (cam.width, cam.height))
    hit = detect_best(model, img, want=None if args.model != "objects" else args.cls, conf=0.2)
    if hit is None:
        sys.exit("nothing detected")
    conf, (x1, y1, x2, y2) = hit
    proj = GroundProjector(cfg, cam)
    g = proj.ground_point((x1 + x2) / 2, y2)
    print(f"box {x1:.0f},{y1:.0f},{x2:.0f},{y2:.0f} conf {conf:.2f}")
    print(f"code says: {g[0]:.2f} m ahead, {g[1]:+.2f} m left (true {args.dist} m)" if g else "box bottom is above the horizon with this pitch")
    p = proj.calibrate_pitch(y2, math.hypot(args.dist, args.lat))
    print(f"camera.pitch_deg that makes it right: {p:.2f}  (now {cfg['camera']['pitch_deg']}; camera z_m {cfg['camera']['z_m']} must be right first)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--part", choices=["tags", "yolo", "all"], default="all")
    ap.add_argument("--reps", type=int, default=6)
    ap.add_argument("--z", type=float, default=0.366, help="camera height (m); default = your hardware override")
    ap.add_argument("--pitch", type=float, default=None, help="camera pitch (deg, + down); default = the hardware profile")
    ap.add_argument("--photo")
    ap.add_argument("--dist", type=float)
    ap.add_argument("--lat", type=float, default=0.0)
    ap.add_argument("--model", default="objects")
    ap.add_argument("--cls", default="person")
    a = ap.parse_args()
    if a.photo:
        return part_photo(a)
    if a.part in ("tags", "all"):
        part_tags(a)
    if a.part in ("yolo", "all"):
        part_yolo(a)


if __name__ == "__main__":
    main()
