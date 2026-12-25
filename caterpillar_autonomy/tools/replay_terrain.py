"""Replay a recording through the floor map, offline: real depth pictures -> TerrainRuntime (elevation map, traversability, ground classes, safety
points) -> how many cells of a floor that IS flat came out as obstacle / crater / too steep, and how many were never filled.

  python tools/replay_terrain.py REC --fit-only                              # camera height / pitch / roll from the floor in every depth picture
  python tools/replay_terrain.py REC --mount config --att live               # what the code does today with this recording
  python tools/replay_terrain.py REC --mount fitted --att corrected          # fitted mount, gravity corrected by its constant error against the floor
  python tools/replay_terrain.py REC --t0 380 --t1 400 --pics 395 --out docs/img/real_floor_a.png

REC = a folder made by autonomy/recorder.py. It is read as a stream, one tick at a time (a recording is larger than the memory), and never written.

--mount   config (depth.* of robot.yaml, profile hardware) | camera (camera.* of the same profile) | fitted (median floor fit of the replayed part)
          | "z=0.66,pitch=1.0,roll=0.0"
--att     where the rover's roll / pitch comes from:
          code      the recorded sensor samples go through terrain/attitude.py: what the rover does (gate, floor offset, time of the picture)
          (the others switch that off and hand over one attitude)
          live      the newest gravity sample at the moment the control loop ran (the ROS path until 2026-12-25)
          gravity   the gravity sample of the moment the depth picture was taken
          corrected gravity + the constant offset between gravity and the floor in this recording (what a one-time floor calibration would store)
          body      like gravity, but read as a body IMU that knows nothing of the camera mount: a wrong mount pitch is not cancelled
          floor     the floor plane of each picture itself (the best any attitude source could do)
--pose    odo (yaw from the gyro, position steps of the recorded pose with the jumps taken out) | recorded (as the pose filter said) | still (0, 0, 0)

Truth: a pixel is floor when it lies on the plane fitted to its OWN picture (within 3 cm, or 2.8 cm per metre of range). A map cell is true floor when at
least three pictures saw floor in it and none saw a thing in it or in its neighbours. No attitude, no mount and no height matching goes into that. Pictures
without a usable floor (something fills the view) have no truth: they are left out of the map too, else what only they show would count as a false
obstacle. --all-pictures puts them in.
"""
import argparse
import json
import math
import os
import sys
import time
from types import SimpleNamespace

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from autonomy.channels import PoseHistory  # noqa: E402
import cv2  # noqa: E402  (after autonomy: it picks the OpenCV that works on Ubuntu)
from autonomy.config import deep_merge  # noqa: E402
from autonomy.recorder import RecordingReader  # noqa: E402
from autonomy.terrain import classes as K  # noqa: E402
from autonomy.terrain.attitude import angles_of_up, fit_floor, good_floor as good, rays, up_in_camera  # noqa: E402
from autonomy.terrain.cloud import attitude_from_up, mount_rotation  # noqa: E402
from autonomy.imu import ImuMount  # noqa: E402
from autonomy.terrain.runtime import TerrainRuntime  # noqa: E402

FLOOR_TOL_M, FLOOR_TOL_PER_M = 0.03, 0.028      # 3 sigma of the height noise measured on the real floor (docs/REAL_DATA_FLOOR_MAP.md)
CORRIDOR = (0.25, 1.2, 0.30)                    # x from, x to, half width (m): where a stop point stops the rover


# ----------------------------------------------------------------------------- the light streams of a recording
class Streams:
    """First pass: everything but the pictures. Times in seconds since the first tick; gravity is moved to the clock of the ticks (on the ROS path it
    still carries the monotonic clock of the rover's computer)."""

    def __init__(self, path, t0=0.0, t1=math.inf, fit=True, every=1):
        self.path, rows, imu, self.fits, self.n_depth = path, [], [], {}, 0
        start = None
        for i, rec in enumerate(RecordingReader(path)._raw()):
            f = rec["f"]
            start = f["t"] if start is None else start
            g = (f.get("aux") or {}).get("cam_gravity") or (np.nan,) * 4
            p = rec["pose"] or (np.nan,) * 3
            rows.append((f["t"] - start, *g, *p))
            imu += [(s.t - start, s.gyro[2]) for s in (f.get("imu_batch") or []) if s.gyro is not None]
            d = f.get("depth")
            if d is not None and f.get("depth_new"):
                self.n_depth += 1
                if fit and t0 <= f["t"] - start <= t1 and self.n_depth % every == 0:
                    self.fits[i] = (d.t - start, fit_floor(d))
        self.start = start
        R = np.array(rows, float).reshape(-1, 8)
        self.t, self.pose = R[:, 0], R[:, 5:8]
        self.clock = float(np.nanmin(R[:, 0] - R[:, 1])) if np.isfinite(R[:, 1]).any() else 0.0      # the newest sample is never from the future
        self.clock_split = np.isfinite(R[:, 1]).any() and abs(self.clock + start) > 1.0
        self.g_t, self.g_tick = R[:, 1], R[:, 2:5]
        gt, k = np.unique(R[:, 1] + self.clock, return_index=True)
        ok = np.isfinite(gt)
        self.gt, self.g = gt[ok], R[k[ok], 2:5]
        w = np.array(sorted(imu), float).reshape(-1, 2)
        self.wt = w[:, 0]
        self.yaw = np.r_[0.0, np.cumsum(w[1:, 1] * np.minimum(np.diff(w[:, 0]), 0.5))] if len(w) else np.zeros(0)
        self._odometry()

    def _odometry(self):
        """Gyro yaw + the recorded position steps, without the jumps of the pose corrections (a step faster than 0.6 m/s is none)."""
        t, p = self.t, np.where(np.isfinite(self.pose), self.pose, 0.0)
        yaw = np.interp(t, self.wt, self.yaw) if len(self.wt) else np.unwrap(p[:, 2])
        d, dt = np.diff(p[:, :2], axis=0), np.maximum(np.diff(t), 1e-3)
        fwd = d[:, 0] * np.cos(p[:-1, 2]) + d[:, 1] * np.sin(p[:-1, 2])
        fwd = np.where(np.abs(fwd) / dt > 0.6, 0.0, fwd)
        ym = 0.5 * (yaw[1:] + yaw[:-1])
        self.odo = np.stack([np.r_[0, np.cumsum(fwd * np.cos(ym))], np.r_[0, np.cumsum(fwd * np.sin(ym))], yaw], 1)

    def gravity(self, t):
        """(pitch, roll) of the camera against gravity at time t (deg), or None."""
        if not len(self.gt):
            return None
        return angles_of_up(-np.array([np.interp(t, self.gt, self.g[:, k]) for k in range(3)]))

    def mount(self):
        """Median floor fit: dict(z, pitch, roll, spread..., d_pitch, d_roll = floor minus gravity)."""
        ok = [(t, f) for t, f in self.fits.values() if good(f)]
        if not ok:
            return None
        A = np.array([(f["z"], f["pitch"], f["roll"]) for _, f in ok])
        out = dict(n=len(A), of=len(self.fits))
        for k, name in enumerate(("z", "pitch", "roll")):
            lo, med, hi = np.percentile(A[:, k], (5, 50, 95))
            out[name], out[name + "_p5_p95"] = float(med), (float(lo), float(hi))
        G = [self.gravity(t) for t, _ in ok]
        if G[0] is not None:
            D = A[:, 1:] - np.array(G)
            out["d_pitch"], out["d_roll"] = (float(v) for v in np.median(D, axis=0))
            out["d_p5_p95"] = np.percentile(D, (5, 95), axis=0).round(3).tolist()
        return out


# ----------------------------------------------------------------------------- truth
class Truth:
    """How often each cell was seen as floor / as a thing standing on it / below it, on the grid of an elevation map."""

    def __init__(self, emap):
        self.m = emap
        self.floor, self.thing, self.low = (np.zeros((emap.ny, emap.nx), np.int32) for _ in range(3))

    def add(self, d, f, pose, mount):
        """d: DepthFrame, f: its floor fit, pose of the rover at capture time. Levelled with the floor itself, so nothing under test goes in."""
        xn, yn = rays(d)
        z = d.depth
        ok = (z > 0.3) & (z < 4.0)
        z = z[ok].astype(np.float64)
        P = np.stack([xn[ok] * z, yn[ok] * z, z], 0)
        Q = mount_rotation(dict(pitch_deg=f["pitch"], roll_deg=f["roll"])) @ P
        x, y, h = Q[0] + float(mount.get("x_m", 0.0)), Q[1] + float(mount.get("y_m", 0.0)), Q[2] + f["z"]
        tol = np.maximum(FLOOR_TOL_M, FLOOR_TOL_PER_M * z)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        ix, iy = self.m.world_to_cell(pose[0] + c * x - s * y, pose[1] + s * x + c * y)
        inb = (ix >= 0) & (iy >= 0) & (ix < self.m.nx) & (iy < self.m.ny)
        for layer, pick in ((self.floor, np.abs(h) <= tol), (self.thing, h > tol + 0.03), (self.low, h < -tol - 0.03)):
            k = np.unique(iy[inb & pick] * self.m.nx + ix[inb & pick])
            layer.ravel()[k] += 1

    def flat(self):
        near = cv2.dilate((self.thing > 0).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        return (self.floor >= 3) & ~near

    def things(self):
        return (self.thing >= 3) & (self.thing > self.floor)


# ----------------------------------------------------------------------------- replay
def hardware_config(steer=True):
    """robot.yaml + profile hardware, WITHOUT the personal user_overrides.yaml. steer: the switches of `rover.sh up hw --floor-map steer`."""
    import yaml
    with open(os.path.join(ROOT, "config", "robot.yaml"), encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    cfg = deep_merge(raw, raw["profiles"]["hardware"])
    cfg.pop("profiles", None)
    if steer:
        cfg["terrain"] = deep_merge(cfg["terrain"], {"use": {"planner": True, "safety": True, "speed": True}, "route": {"enabled": True}})
    return cfg


def mount_of(cfg, spec, fitted):
    d = {k: float(cfg["depth"].get(k, 0.0) or 0.0) for k in ("x_m", "y_m", "z_m", "pitch_deg", "roll_deg", "yaw_deg")}
    if spec == "camera":
        d.update({k: float(cfg["camera"].get(k, 0.0) or 0.0) for k in ("z_m", "pitch_deg")})
    elif spec == "fitted":
        if fitted is None:
            raise SystemExit("no picture with a usable floor in this part of the recording: --mount fitted is not possible")
        d.update(z_m=fitted["z"], pitch_deg=fitted["pitch"], roll_deg=fitted["roll"])
    elif spec != "config":
        names = dict(z="z_m", pitch="pitch_deg", roll="roll_deg", x="x_m", y="y_m")
        d.update({names[k.strip()]: float(v) for k, v in (kv.split("=") for kv in spec.split(","))})
    return d


class Replay:
    def __init__(self, path, streams, cfg, mount, att="live", pose="odo", t0=0.0, t1=math.inf, fitted=None, log=None, all_pictures=False):
        self.all_pictures, self.no_floor = all_pictures, 0
        self.s, self.mount, self.att, self.pose_kind, self.t0, self.t1 = streams, mount, att, pose, t0, t1
        self.path, self.fitted = path, fitted
        k = (streams.t >= t0) & (streams.t <= t1)
        self.track = {"odo": streams.odo, "recorded": np.where(np.isfinite(streams.pose), streams.pose, 0.0), "still": np.zeros_like(streams.odo)}[pose]
        lo, hi = self.track[k, :2].min(0) - 4.6, self.track[k, :2].max(0) + 4.6
        self.cfg = dict(cfg, depth=dict(cfg["depth"], **mount))
        self.cfg["terrain"] = deep_merge(cfg["terrain"], {"attitude": {"tracker": att == "code"}})
        self.cfg["lidar"] = dict(cfg["lidar"], grid_origin=[float(v) for v in lo], grid_size_m=[float(v) for v in hi - lo])
        self.rt = TerrainRuntime(self.cfg, log or self._ev)
        self.truth = Truth(self.rt.emap)
        self.hist = PoseHistory()
        self.core = SimpleNamespace(hist=self.hist, imu=None, pose_found=True, mission=SimpleNamespace(zone=SimpleNamespace(active=False)),
                                    ekf=SimpleNamespace(initialised=True, pos_std=0.05, x=np.zeros(3)), _event=self._ev, _event_once=self._once)
        self.events, self.frames, self.ms = [], 0, []
        self.no_attitude, self.imu_mount, self.att_src = 0, ImuMount(self.cfg), {}
        self.core.live_warn = {}
        if self.cfg["terrain"]["attitude"].pop("level_test", False):
            self.core.zonemap = SimpleNamespace(probs=lambda *_: {"start": 1.0})
        self.stop_frames = self.stop_checked = 0
        self.att_used, self.att_err = {}, []

    def _ev(self, *a, **k):
        self.events.append(str(a[0] if len(a) == 1 or " " in str(a[0]) else a[1]))

    def _once(self, key, msg, *a, **k):
        if msg not in self.events:
            self.events.append(msg)

    def _observe(self, f, i):
        """The attitude samples of one tick, as the core hands them over; their times moved to the clock of the ticks."""
        s, st = self.s, self.s.start
        batch = [SimpleNamespace(t=m.t - st, q=m.q, gyro=m.gyro, acc=m.acc) for m in (f.get("imu_batch") or [])]
        self.core.imu = None if not batch else SimpleNamespace(sample=batch[-1], mount=self.imu_mount, fresh=lambda _t: True)
        aux = {} if not np.isfinite(s.g_tick[i]).all() else {"cam_gravity": (s.g_t[i] + s.clock, *s.g_tick[i])}
        if (f.get("aux") or {}).get("cam_acc") is not None:
            aux["cam_acc"] = f["aux"]["cam_acc"]
        self.rt.att.observe(SimpleNamespace(t=s.t[i], aux=aux, imu_batch=batch), self.core)

    def _attitude(self, i, td, fit):
        """(roll, pitch) of the rover in rad for the chosen source; None = no source."""
        s = self.s
        if self.att == "floor":
            if not good(fit):
                return None
            up = up_in_camera(fit["pitch"], fit["roll"])
        else:
            if self.att == "live":
                if not np.isfinite(s.g_tick[i]).all():
                    return None
                a = angles_of_up(-s.g_tick[i])
            else:
                a = s.gravity(td)
                if a is None:
                    return None
            if self.att == "corrected":
                a = (a[0] + self.fitted["d_pitch"], a[1] + self.fitted["d_roll"])
            up = up_in_camera(*a)
        mount = dict(pitch_deg=self.fitted["pitch"], roll_deg=self.fitted["roll"]) if self.att == "body" else self.mount
        return attitude_from_up(mount_rotation(mount) @ up)

    def run(self, pics=(), progress=None):
        s, gap, t_map, out = self.s, 0.9 / float(self.cfg["terrain"].get("max_hz", 8.0)), -1e9, []
        pics, img = sorted(pics), None
        for i, rec in enumerate(RecordingReader(self.path)._raw()):
            t = s.t[i]
            x = self.track[i]
            self.hist.t.append(t)
            self.hist.p.append(tuple(x))
            if t < self.t0:
                continue
            if t > self.t1:
                break
            f = rec["f"]
            if self.att == "code":
                self._observe(f, i)
            if f.get("image") is not None:
                img = f["image"]
            d = f.get("depth")
            if d is None or not f.get("depth_new") or t - t_map < gap:
                continue
            t_map = t
            td = d.t - s.start
            fit = s.fits[i][1] if i in s.fits else fit_floor(d)
            if not good(fit):
                self.no_floor += 1
                if not self.all_pictures:
                    continue
            d = type(d)(td, d.depth, d.fx, d.fy, d.cx, d.cy)
            if self.att == "code":
                self.core.imu = None                              # observe() has had the samples
            else:
                att = self._attitude(i, td, fit)
                if att is None:
                    continue
                self.core.imu = SimpleNamespace(roll=att[0], pitch=att[1], sample=True, fresh=lambda _t: True)
            self.core.ekf.x = np.array(x, float)
            pts = self.rt.step(d, SimpleNamespace(t=t, aux={}), self.core, t)
            src = self.rt.last["att"]
            self.att_src[src] = self.att_src.get(src, 0) + 1
            self.no_attitude += src == "none"
            self.frames += 1
            self.ms.append(self.rt.last["ms"])
            cap = self.hist.pose_at(td)
            if good(fit):
                self.truth.add(d, fit, cap, self.mount)
            self._stops(pts, x)
            if pics and t >= pics[0]:
                pics.pop(0)
                out.append(self.picture(img, d, x, t))
            if progress and self.frames % 500 == 0:
                progress(f"  t {t:.0f} s, {self.frames} pictures")
        self.rt._trav_t = -1e9                                       # judge the final map
        self.rt.trav.update(self.rt.emap.despeckled(), None, self.rt.risk)
        self.rt.lethal_world = self.rt.trav.lethal
        self.rt._update_classes()
        return out

    def _stops(self, pts, x):
        """Safety points in the way of the rover on ground that every picture so far called flat floor."""
        self.stop_checked += 1
        if not len(pts):
            return
        a, b, hw = CORRIDOR
        p = pts[(pts[:, 0] > a) & (pts[:, 0] < b) & (np.abs(pts[:, 1]) < hw)]
        if not len(p):
            return
        c, s = math.cos(x[2]), math.sin(x[2])
        ix, iy = self.rt.emap.world_to_cell(x[0] + c * p[:, 0] - s * p[:, 1], x[1] + s * p[:, 0] + c * p[:, 1])
        ok = (ix >= 0) & (iy >= 0) & (ix < self.rt.emap.nx) & (iy < self.rt.emap.ny)
        if self.truth.flat()[iy[ok], ix[ok]].any():
            self.stop_frames += 1

    # ------------------------------------------------------------------ numbers
    def result(self):
        e, T, cls = self.rt.emap, self.truth, self.rt.classes
        flat, res2 = T.flat(), e.res ** 2
        area = float(flat.sum()) * res2
        out = dict(pictures=self.frames, pictures_without_floor=self.no_floor, floor_m2=round(area, 2), map_ms=round(float(np.median(self.ms)), 1) if self.ms else None,
                   skipped=int(e.stats.get("skipped", 0)), attitude=self.att_src, forgotten=self.rt.forgotten,
                   offset_deg=self.rt.att.status()["offset_deg"], messages=self.events[:8])
        if area == 0 or cls is None:
            return out
        k = flat & e.seen
        h = e.h[k]
        if len(h):
            lo, med, hi = np.percentile(h, (5, 50, 95))
            out.update(height_med_m=round(float(med), 4), height_std_m=round(float(h.std()), 4), height_p5_p95_m=[round(float(lo), 4), round(float(hi), 4)])
        out["not_filled"] = round(1.0 - k.sum() / flat.sum(), 4)
        hull = cv2.morphologyEx(np.pad((T.floor + T.thing > 0).astype(np.uint8), 12), cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11)))
        hull = hull[12:-12, 12:-12].astype(bool)
        out["gaps_in_viewed_area"] = round(float((hull & ~e.seen).sum() / max(hull.sum(), 1)), 4)
        n = max(int(k.sum()), 1)
        near = k & e.close
        for c in range(1, len(K.NAMES)):
            out[K.NAMES[c]] = dict(share=round(float((cls[k] == c).sum()) / n, 5), per_m2=round(float((cls[k] == c).sum()) / area, 3))
        bad = np.isin(cls, K.IMPASSABLE)
        out["false_impassable_per_m2"] = round(float((bad & k).sum()) / area, 3)
        out["false_closing_per_m2"] = round(float((bad & near).sum()) / max(float(near.sum()) * res2, 1e-9), 3)      # measured from < 2 m: closes a way
        # whole things (blobs of cells seen as "not floor" in at least three pictures, 4 cells or more): was any cell of it marked?
        n_b, lab, st, _ = cv2.connectedComponentsWithStats((T.thing >= 3).astype(np.uint8), connectivity=8)
        big = [j for j in range(1, n_b) if st[j, cv2.CC_STAT_AREA] >= 4]
        hit = set(np.unique(lab[bad]).tolist())
        out["things"] = dict(n=len(big), marked=sum(j in hit for j in big))
        out["false_stop_frames"] = round(self.stop_frames / max(self.stop_checked, 1), 4)
        return out

    # ------------------------------------------------------------------ picture
    def picture(self, jpg, d, x, t, h=360):
        """Colour frame | depth | class map round the rover | what is really there. BGR."""
        img = np.zeros((h, h * 16 // 9, 3), np.uint8)
        if jpg is not None:
            im = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            img = cv2.resize(im, (h * im.shape[1] // im.shape[0], h), interpolation=cv2.INTER_AREA)
        z = d.depth
        dep = cv2.applyColorMap((255 - np.clip(z / 5.0, 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
        dep[~(z > 0)] = 0
        dep = cv2.resize(dep, (h * z.shape[1] // z.shape[0], h), interpolation=cv2.INTER_NEAREST)
        e, half = self.rt.emap, 4.0
        g = np.linspace(half, -half, h, endpoint=False)
        X, Y = np.meshgrid(-g, g)                                   # world axes: x right, y up, the rover in the middle
        ix, iy = e.world_to_cell(x[0] + X, x[1] + Y)
        ok = (ix >= 0) & (iy >= 0) & (ix < e.nx) & (iy < e.ny)
        ix, iy = np.clip(ix, 0, e.nx - 1), np.clip(iy, 0, e.ny - 1)
        cls = self.rt.classes if self.rt.classes is not None else np.zeros((e.ny, e.nx), np.uint8)
        a = K.COLORS[np.where(ok, cls[iy, ix], 0)][:, :, ::-1].copy()
        T = self.truth
        tr = np.zeros((e.ny, e.nx, 3), np.uint8) + np.array([106, 98, 92], np.uint8)
        tr[T.floor > 0] = (150, 190, 150)
        tr[T.flat()] = (92, 160, 84)
        tr[T.thing > 0] = (120, 120, 235)
        tr[T.things()] = (52, 40, 200)
        b = np.where(ok[:, :, None], tr[iy, ix], np.uint8(90)).astype(np.uint8)
        px = h / (2 * half)
        for im in (a, b):
            c, tip = (h // 2, h // 2), (int(h / 2 + 0.6 * px * math.cos(x[2])), int(h / 2 - 0.6 * px * math.sin(x[2])))
            cv2.arrowedLine(im, c, tip, (255, 255, 255), 2, tipLength=0.4)
        row = [img, dep, a, b]
        for im, s in zip(row, (f"colour t={t:.0f}s", "depth 0-5 m (black = none)", "floor map classes, 8x8 m", "truth: green floor, red thing")):
            cv2.rectangle(im, (0, 0), (im.shape[1], 24), (0, 0, 0), -1)
            cv2.putText(im, s, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        for j, name in enumerate(K.NAMES):
            cv2.rectangle(a, (6, h - 14 * (7 - j) - 8), (16, h - 14 * (7 - j) + 2), tuple(int(v) for v in K.COLORS[j][::-1]), -1)
            cv2.putText(a, name, (20, h - 14 * (7 - j) + 2), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (255, 255, 255), 1, cv2.LINE_AA)
        return np.hstack(row)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rec")
    ap.add_argument("--t0", type=float, default=0.0, help="start (s since the first tick)")
    ap.add_argument("--t1", type=float, default=math.inf)
    ap.add_argument("--mount", default="config")
    ap.add_argument("--att", default="code", choices=("code", "live", "gravity", "corrected", "body", "floor"))
    ap.add_argument("--pose", default="odo", choices=("odo", "recorded", "still"))
    ap.add_argument("--set", action="append", default=[], metavar="terrain.KEY=VALUE", help="change a terrain setting for this replay, e.g. terrain.stride=1")
    ap.add_argument("--all-pictures", action="store_true", help="map also the pictures without a usable floor (no truth for them)")
    ap.add_argument("--level", action="store_true", help="--att code: the ground is known to be level (as if the tags said: start zone), so the floor offset may be learned")
    ap.add_argument("--fit-only", action="store_true", help="only the camera mount from the floor")
    ap.add_argument("--pics", default="", help="times (s) of the pictures, comma separated")
    ap.add_argument("--out", default="", help="picture file (rows = --pics)")
    a = ap.parse_args(argv)
    t = time.time()
    s = Streams(a.rec, a.t0, a.t1)
    m = s.mount()
    print(json.dumps(dict(ticks=len(s.t), duration_s=round(float(s.t[-1]), 1), depth_pictures=s.n_depth, gravity_on_another_clock=bool(s.clock_split), mount=m)))
    if a.fit_only:
        return m
    cfg = hardware_config()
    for kv in a.set:
        import yaml
        k, v = kv.split("=", 1)
        node = cfg
        for q in k.split(".")[:-1]:
            node = node.setdefault(q, {})
        node[k.split(".")[-1]] = yaml.safe_load(v)
    if a.level:
        cfg["terrain"]["attitude"]["level_test"] = True
    r = Replay(a.rec, s, cfg, mount_of(cfg, a.mount, m), a.att, a.pose, a.t0, a.t1, m, all_pictures=a.all_pictures)
    pics = [float(v) for v in a.pics.split(",") if v]
    rows = r.run(pics)
    if rows and a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        cv2.imwrite(a.out, np.vstack(rows))
    res = dict(mount=a.mount, att=a.att, pose=a.pose, **r.result(), secs=round(time.time() - t, 1))
    print(json.dumps(res))
    return res


if __name__ == "__main__":
    main()
