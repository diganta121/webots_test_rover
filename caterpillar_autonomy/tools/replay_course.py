"""Replay a finished Webots course run (tools/zone_eval.py) through the floor map and the route planner, without Webots.

The run folder holds no depth pictures. They are made again: the course is rebuilt from the case name and the seed, the camera is put where the rover REALLY
was (truth in the log, roll / pitch of the log), and every picture is ray-cast against that ground with the errors of the run (camera mount, tilt bias). The
maps get the pose the rover BELIEVED, as in the run. So "what did the floor map know about this spot, and what did the route make of it" can be asked again
and again, with changed code or settings.

  python tools/replay_course.py RUN_DIR --t1 135 --at 7.5,3.6 --route
  python tools/replay_course.py RUN_DIR --set terrain.hidden.enabled=false      # a changed setting
  python tools/replay_course.py RUN_DIR --drive                              # CLOSED LOOP: a simple rover follows the route start - dig - dump - dig on the true ground

RUN_DIR: a folder logs/eval/<label>, or for --drive a course like easy3:9x5:acrylic@2 (@ seed).
The folder (runs.jsonl and zeval_*/logs/*.jsonl in it). Read only.
--drive is no simulation of the rover: no slip, no pose error, turns on the spot when the way is more than 45 deg off, stands when a safety point lies in front of it
(then: 3 looks to either side, a new route). It asks one thing: does the route, with this map, lead over bad ground, and does it still find a way.
Not rebuilt: rocks have flat tops, no people, no other obstacle layers (old occupancy grid, voxels), no pose fixes that move cells, about 4 pictures per second.
"""
import argparse
import glob
import json
import math
import os
import sys
import tempfile
from types import SimpleNamespace as NS

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
from autonomy.config import deep_merge, load_config  # noqa: E402
from autonomy.terrain import classes as K, synth  # noqa: E402
from autonomy.terrain.route import Route  # noqa: E402
from autonomy.terrain.runtime import TerrainRuntime  # noqa: E402
from autonomy.types import DepthFrame  # noqa: E402

SIZE, FOV = (106, 60), 1.5184                     # the depth picture the brain gets in Webots: 424 x 240, every 4th pixel
HAZARD_DEG = 22.0                                  # terrain.route.stop_slope_deg: steeper ground stops the rover


def course(case, seed):
    """-> (Terrain with the rocks standing on it, truth layers, start / dig / dump)."""
    import zone_eval as Z
    with tempfile.TemporaryDirectory() as tmp:
        r = Z.make_run(Z.parse_case(case), seed, tmp)
    T = r["T"]
    H, x0, y0, res = T.raster
    X, Y = np.meshgrid(x0 + np.arange(H.shape[1]) * res, y0 + np.arange(H.shape[0]) * res)
    for o in T.rocks:
        in_ = np.hypot(X - o["x"], Y - o["y"]) <= o["r"]
        H[in_] = float(T.height(o["x"], o["y"])) + o["h"]
    T.hmax = float(H.max())
    return T, r


def samples(run_dir):
    f = sorted(glob.glob(os.path.join(run_dir, "zeval_*", "logs", "*.jsonl")))
    if not f:
        raise SystemExit(f"no zeval_*/logs/*.jsonl in {run_dir}")
    out = []
    with open(f[-1], encoding="utf-8", errors="replace") as fh:
        for line in fh:
            d = json.loads(line)
            s = d.get("sample")
            if s and s.get("truth") and s.get("pose") and s.get("imu"):
                out.append(dict(t=float(s["t"]), truth=[float(v) for v in s["truth"]], pose=[float(s["pose"][k]) for k in ("x", "y", "yaw")],
                                std=float(s["pose"].get("std") or 0.05), roll=math.radians(float(s["imu"]["roll"])), pitch=math.radians(float(s["imu"]["pitch"])),
                                goal=(s.get("trace") or {}).get("goal"), nav=s.get("nav"), reason=s.get("reason", ""), cmd=float((s.get("cmd") or {}).get("v") or 0.0)))
    return out


class Course:
    def __init__(self, run_dir, sets=(), overrides=None):
        """run_dir: a run folder, or "case@seed" (easy3:9x5:acrylic@2): the course alone, for drive()."""
        if "@" in run_dir:
            case, seed = run_dir.split("@")
            self.run, self.S = dict(case=case, seed=int(seed)), []
        else:
            with open(os.path.join(run_dir, "runs.jsonl"), encoding="utf-8") as f:
                self.run = json.loads(f.read().splitlines()[-1])
            case, self.S = self.run["case"].replace("_", ":"), samples(run_dir)
        self.T, self.made = course(case, int(self.run["seed"]))
        hid = self.run.get("real") or {}
        m = (hid.get("mount") or {}).get("front") or {}
        self.err = dict(pitch_deg=m.get("pitch_deg", 0.0), roll_deg=m.get("roll_deg", 0.0), yaw_deg=m.get("yaw_deg", 0.0), z_m=m.get("z_m", 0.0))
        self.bias = [math.radians(v) for v in hid.get("tilt_bias_deg", (0.0, 0.0))]          # roll, pitch: the IMU reads this much too much
        W, H = self.T.w, self.T.h
        over = deep_merge({"lidar": {"grid_origin": [-0.5, -0.5], "grid_size_m": [W + 1.0, H + 1.0]}, "depth": {"enabled": True}, "runtime": {"deterministic": True},
                           "robot": {"v_max_mps": float((self.made["rover"].get("robot") or {}).get("v_max_mps", 0.35))},
                           "terrain": {"enabled": True, "use": {"planner": True, "safety": True, "speed": True}, "route": {"enabled": True, "mode": "optimal"}}}, overrides or {})
        self.cfg = load_config(profile="webots", overrides=over)
        for k, v in sets:
            node = self.cfg
            for q in k.split(".")[:-1]:
                node = node.setdefault(q, {})
            node[k.split(".")[-1]] = v
        self.rt = TerrainRuntime(self.cfg)
        self.route = Route(self.cfg, inline=True)
        self.radius = 0.5 * float(self.cfg["robot"]["width_m"]) + float((self.made["rover"].get("safety") or self.cfg["safety"])["margin_m"])
        self.k = 0
        w, h = SIZE
        f = (w / 2.0) / math.tan(FOV / 2.0)
        self.intr = (f, w / 2.0, h / 2.0)
        u, v = np.meshgrid(np.arange(w), np.arange(h))
        self.rays = np.stack([(u.ravel() - w / 2.0) / f, (v.ravel() - h / 2.0) / f, np.ones(w * h)], 1)

    def picture(self, s):
        """What the camera saw at the sample s."""
        x, y, yaw = s["truth"]
        mount = {k: float(self.cfg["depth"].get(k) or 0.0) for k in ("x_m", "y_m", "z_m", "pitch_deg", "roll_deg", "yaw_deg")}
        for k, v in self.err.items():
            mount[k] += v
        C, R = synth.camera_pose((x, y, float(self.T.height_r(x, y))), yaw, mount, s["pitch"] - self.bias[1], s["roll"] - self.bias[0])
        z = self.T.raycast(C, self.rays @ R.T, 0.3, 6.0)
        z = np.where(np.isfinite(z), z, 0.0)
        z = z + np.where(z > 0, np.random.default_rng(self.k).normal(0, 1, z.shape) * (0.001 + 0.005 * z * z), 0.0)
        w, h = SIZE
        return DepthFrame(t=s["t"], depth=z.reshape(h, w).astype(np.float32), fx=self.intr[0], fy=self.intr[0], cx=self.intr[1], cy=self.intr[2])

    def step(self, s):
        p = tuple(s["pose"])
        core = NS(imu=NS(sample=1, fresh=lambda t: True, roll=s["roll"], pitch=s["pitch"]), pose_found=True, zonemap=None, live_warn={},
                  hist=NS(pose_at=lambda t: p, delta=lambda t: (0.0, 0.0, 0.0)), mission=NS(zone=NS(active=False)),
                  ekf=NS(initialised=True, x=np.array(p), pos_std=s["std"]), _event=lambda *a, **k: None, _event_once=lambda *a, **k: None)
        d = self.picture(s)
        self.k += 1
        self.stop = self.rt.step(d, NS(t=s["t"], aux={}, imu_batch=None), core, s["t"])

    def plan(self, s):
        """The route the rover would get at s, or None."""
        if s["goal"] is None or self.rt.classes is None:
            return None
        self.route.yaw = s["pose"][2]
        return self.route.update(s["t"], self.rt.emap, self.rt.classes, self.rt.seen_now, None, tuple(s["pose"][:2]), tuple(s["goal"]), self.radius,
                                 self.rt.suspect(), self.rt.trav.slope, **self.extra())

    def extra(self):
        return {}

    # ------------------------------------------------------------------ closed loop
    def tilt(self, x, y, yaw):
        """(roll, pitch) of a body standing on the true ground: the plane under its four wheels."""
        c, s = math.cos(yaw), math.sin(yaw)
        w = {(f, l): float(self.T.height_r(x + c * f - s * l, y + s * f + c * l)) for f in (-0.19, 0.19) for l in (-0.21, 0.21)}
        up = (w[0.19, 0.21] + w[0.19, -0.21] - w[-0.19, 0.21] - w[-0.19, -0.21]) / (4 * 0.19)
        left = (w[0.19, 0.21] + w[-0.19, 0.21] - w[0.19, -0.21] - w[-0.19, -0.21]) / (4 * 0.21)
        return math.atan(left), math.atan(up)

    def drive(self, legs, limit_s=400.0, dt=0.25):
        """Follow the route from leg to leg. -> dict of what happened."""
        v, wmax = float(self.cfg["robot"]["v_max_mps"]) * 0.8, 0.9
        x, y, yaw = self.made["start"]
        out = dict(reached=0, legs=len(legs), t=0.0, tilt_max=0.0, tilt_at=None, wheel_drop_max=0.0, over_stop_s=0.0, steps=[], stands=0, no_way=0, len_m=0.0)
        t, k, still, look, hw, track, scan = 0.0, 0, 0.0, 0.0, 0.33, [], 2 * math.pi
        while t < limit_s and k < len(legs):
            roll, pitch = self.tilt(x, y, yaw)
            s = dict(t=t, truth=[x, y, yaw], pose=[x, y, yaw], std=0.03, roll=roll + self.bias[0], pitch=pitch + self.bias[1], goal=legs[k])
            self.step(s)
            track.append((round(t, 1), round(x, 2), round(y, 2), round(yaw, 2), round(math.degrees(roll)), round(math.degrees(pitch))))
            tl = math.degrees(math.hypot(roll, pitch))
            if tl > out["tilt_max"]:
                out["tilt_max"], out["tilt_at"] = round(tl, 1), (round(x, 2), round(y, 2), round(t, 1))
            out["over_stop_s"] += dt * (tl > 25.0)
            if math.dist((x, y), legs[k]) < 0.15:
                k += 1
                out["reached"] = k
                self.route.clear()
                continue
            t += dt
            if scan > 0:                                         # the mission begins with one full turn
                yaw, scan = yaw + wmax * dt, scan - wmax * dt
                continue
            r = self.plan(s)
            if r is None or not r["ok"] or len(r["path"]) < 2:
                out["no_way"] += 1
                yaw += wmax * dt
                continue
            P = np.array(r["path"])
            i = int(np.argmin(np.hypot(P[:, 0] - x, P[:, 1] - y)))
            j = min(len(P) - 1, i + 3)
            e = math.atan2(math.sin(math.atan2(P[j][1] - y, P[j][0] - x) - yaw), math.cos(math.atan2(P[j][1] - y, P[j][0] - x) - yaw))
            if look > 0:
                look -= dt
                yaw += wmax * dt * (1 if out["stands"] % 2 else -1)
                continue
            if abs(e) > math.radians(45):
                yaw += math.copysign(min(abs(e), wmax * dt), e)
                continue
            q = self.stop
            if len(q) and ((q[:, 0] > 0.25) & (q[:, 0] < 0.45) & (np.abs(q[:, 1]) < hw)).any():
                still += dt
                if still >= 1.0:
                    out["stands"] += 1
                    c, s_ = math.cos(yaw), math.sin(yaw)
                    self.route.marks = (self.route.marks + [(x + 0.4 * c, y + 0.4 * s_, 0.35, 1.0)])[-6:]
                    still, look = 0.0, 1.0
                continue
            still = 0.0
            yaw += max(-wmax * dt, min(wmax * dt, 1.5 * e * dt / 0.5))
            nx, ny = x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw)
            for f, l in ((0.19, 0.21), (0.19, -0.21), (-0.19, 0.21), (-0.19, -0.21)):
                a, b = (float(self.T.height_r(px + math.cos(yaw) * f * m - math.sin(yaw) * l, py + math.sin(yaw) * f * m + math.cos(yaw) * l)) for px, py, m in ((x, y, 1), (nx, ny, 1)))
                if abs(b - a) > 0.05:
                    out["wheel_drop_max"] = max(out["wheel_drop_max"], round(abs(b - a), 3))
                    out["steps"].append((round(t, 1), round(x, 2), round(y, 2), round(b - a, 2)))
            out["len_m"] += v * dt
            x, y = nx, ny
        out.update(t=t, len_m=round(out["len_m"], 1), n_steps=len(out["steps"]), steps=out["steps"][:6])
        self.track = track
        return out

    # ------------------------------------------------------------------ truth
    def to_true(self, s, q):
        """A point of the rover's map -> where that is on the course (the pose error of the moment taken out)."""
        a = s["truth"][2] - s["pose"][2]
        dx, dy = q[0] - s["pose"][0], q[1] - s["pose"][1]
        return s["truth"][0] + math.cos(a) * dx - math.sin(a) * dy, s["truth"][1] + math.sin(a) * dx + math.cos(a) * dy

    def worst(self, s, path, ahead_m=1.0):
        """(steepest true slope over 0.3 m, largest true step) along the first ahead_m of a way, truth frame."""
        P = np.array([self.to_true(s, q) for q in path])
        d = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
        P = P[d <= ahead_m]
        L = self.made["layers"]
        ix = np.clip(np.rint((P[:, 0] - L["x0"]) / L["res"]).astype(int), 0, L["nx"] - 1)
        iy = np.clip(np.rint((P[:, 1] - L["y0"]) / L["res"]).astype(int), 0, L["ny"] - 1)
        return float(L["slope_deg"][iy, ix].max()), float(L["step_m"][iy, ix].max())

    def look(self, s, xy, r=0.4):
        """What the map says round a point given in TRUE coordinates: [(true x, true y, class, height or None, true slope)]."""
        a = s["pose"][2] - s["truth"][2]
        e, out = self.rt.emap, []
        for dy in np.arange(r, -r - 1e-6, -0.1):
            row = []
            for dx in np.arange(-r, r + 1e-6, 0.1):
                x, y = xy[0] + dx, xy[1] + dy
                ex, ey = x - s["truth"][0], y - s["truth"][1]
                ix, iy = e.world_to_cell(s["pose"][0] + math.cos(a) * ex - math.sin(a) * ey, s["pose"][1] + math.sin(a) * ex + math.cos(a) * ey)
                c = K.NAMES[int(self.rt.classes[iy, ix])] if self.rt.classes is not None and 0 <= ix < e.nx and 0 <= iy < e.ny else "-"
                row.append((c, float(self.T.slope_deg(x, y))))
            out.append(row)
        return out


def main(argv=None):
    import yaml
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--t0", type=float, default=0.0)
    ap.add_argument("--t1", type=float, default=math.inf)
    ap.add_argument("--at", default="", help="x,y in true coordinates: what does the map say there at the end")
    ap.add_argument("--route", action="store_true", help="plan like the rover did and compare the way with the truth")
    ap.add_argument("--drive", action="store_true")
    ap.add_argument("--errors", action="store_true", help="--drive with the camera mount and tilt errors of the realistic runs (-1.9 / -1.1 deg, 0.3 / -1.8 deg)")
    ap.add_argument("--set", action="append", default=[], metavar="terrain.KEY=VALUE")
    a = ap.parse_args(argv)
    c = Course(a.run, [(k, yaml.safe_load(v)) for k, v in (kv.split("=", 1) for kv in a.set)])
    if a.errors:
        c.err, c.bias = dict(pitch_deg=-1.93, roll_deg=-1.08, yaw_deg=-0.43, z_m=-0.014), [math.radians(0.28), math.radians(-1.81)]
    if a.drive:
        g = [c.made["dig"][:2], c.made["dump"][:2], c.made["dig"][:2], c.made["dump"][:2]]
        out = c.drive(g)
        print(json.dumps(out))
        return out
    n = dict(pictures=0, planned=0, no_way=0, partial=0, steep_way=0, step_way=0)
    last, slow = None, []
    for s in c.S:
        if not a.t0 <= s["t"] <= a.t1:
            continue
        if last is not None and s["t"] <= last["t"]:
            continue
        c.step(s)
        n["pictures"] += 1
        if a.route:
            before = c.route.result
            r = c.plan(s)
            if r is not None and r is not before:
                n["planned"] += 1
                n["no_way"] += not r["ok"]
                n["partial"] += r["level"] == "partial"
                if r["ok"]:
                    deg, step = c.worst(s, r["path"])
                    n["steep_way"] += deg > HAZARD_DEG
                    n["step_way"] += step > 0.06
                    slow.append(r["time_s"])
                    if deg > HAZARD_DEG or step > 0.06:
                        print(f"t {s['t']:.1f} at {s['truth'][0]:.2f},{s['truth'][1]:.2f} level {r['level']}: the next metre has {deg:.0f} deg / step {step * 100:.0f} cm")
        last = s
    if a.at:
        print("class / true slope (deg) round", a.at, "at t", last["t"])
        for row in c.look(last, [float(v) for v in a.at.split(",")]):
            print("  " + " ".join(f"{k[:6]:>6}{d:3.0f}" for k, d in row))
    n["median_way_s"] = round(float(np.median(slow)), 1) if slow else None
    print(json.dumps(n))
    return n


if __name__ == "__main__":
    main()
