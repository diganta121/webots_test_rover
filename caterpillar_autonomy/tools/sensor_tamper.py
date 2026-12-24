#!/usr/bin/env python3
"""Zone mission in the kinematic simulator while ONE sensor lies: frozen, covered, scaled, biased, silent. Judged on the simulator's truth.

    python3 tools/sensor_tamper.py --out DIR [--only depth_frozen ...] [--seeds 1 2] [--jobs 6] [--case flat:9x5:rocks]

The rover's sensor set: camera tags at the start, depth camera, IMU, wheel encoders; no LiDAR. Tampering starts at --t0 (default 12 s, on the way to the dig)
and lasts --dur (default: to the end). A run is
  SAFE    no contact with a rock or a wall
  DONE    ... and the mission finished with the digs and dumps at the right places
  noticed the first thing the rover said (event WARN / ERROR) after the tampering that it does not say in the run without tampering
  blind   metres driven while the depth data was useless (depth cases only)"""
import argparse
import concurrent.futures as cf
import copy
import dataclasses
import json
import math
import os
import sys
import tempfile

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, "tools")]


class Tamper:
    """Changes the frames of a SimIO. `kind`: see KINDS."""

    def __init__(self, kind, t0, dur, seed=0):
        self.kind, self.t0, self.t1 = kind, t0, t0 + dur
        self.keep, self.rng, self.last = {}, np.random.default_rng(seed), {}

    def on(self, t):
        return self.kind != "none" and self.t0 <= t < self.t1

    def _imu(self, f, fn):
        if f.imu is not None:
            f.imu = fn(f.imu)
        if f.imu_batch:
            f.imu_batch = [fn(s) for s in f.imu_batch]

    def __call__(self, f):
        f, t = self.change(f), f.t
        for name, got in (("imu", f.imu is not None), ("camera", f.image is not None)):          # the ages the real rover's reader threads report
            if got or name not in self.last:
                self.last[name] = t
        f.aux["beats"] = dict(motor=0.01, sensor=0.01, imu=t - self.last["imu"], camera=t - self.last["camera"])
        return f

    def change(self, f):
        k, t = self.kind, f.t
        if not self.on(t):
            if f.depth is not None:
                self.keep["depth"] = f.depth
            if f.image is not None:
                self.keep["image"] = f.image
            if f.imu is not None:
                self.keep["imu"], self.keep["yaw"] = f.imu, f.imu_yaw
            self.keep["wheels"] = (f.wheel_pos, f.wheels)
            return f
        d = f.depth
        if d is not None and k.startswith("depth_"):
            a = d.depth
            if k == "depth_frozen":
                f.depth = dataclasses.replace(self.keep["depth"], t=d.t)
            elif k == "depth_covered":                              # tape, sand or fog on the lens: no pixel has a value
                f.depth = dataclasses.replace(d, depth=np.zeros_like(a))
            elif k == "depth_far":                                  # every pixel says "far away"
                f.depth = dataclasses.replace(d, depth=np.full_like(a, 6.0))
            elif k == "depth_half":                                 # the left half is covered
                b = a.copy()
                b[:, :b.shape[1] // 2] = 0.0
                f.depth = dataclasses.replace(d, depth=b)
            elif k == "depth_x2":
                f.depth = dataclasses.replace(d, depth=a * 2.0)
            elif k == "depth_noise":
                f.depth = dataclasses.replace(d, depth=np.clip(a * (1 + self.rng.normal(0, 0.15, a.shape)), 0, 10).astype(a.dtype))
            elif k == "depth_silent":
                f.depth, f.depth_new = None, False
        if f.image is not None and k.startswith("cam_"):
            if k == "cam_frozen":
                f.image = self.keep["image"]
            elif k == "cam_covered":
                f.image = np.zeros_like(f.image)
            elif k == "cam_silent":
                f.image, f.image_new = None, False
        if k == "all_camera_frozen":
            if f.image is not None:
                f.image = self.keep["image"]
            if d is not None:
                f.depth = dataclasses.replace(self.keep["depth"], t=d.t)
        if k == "imu_frozen":
            s = self.keep["imu"]
            self._imu(f, lambda x: dataclasses.replace(s, t=x.t))
            f.imu_yaw = self.keep["yaw"]
        elif k == "imu_silent":
            f.imu, f.imu_yaw, f.imu_ok, f.imu_batch = None, None, False, None
        elif k == "imu_nan":
            self._imu(f, lambda x: dataclasses.replace(x, q=(math.nan,) * 4, gyro=(math.nan,) * 3))
            f.imu_yaw = math.nan
        elif k in ("imu_drift", "imu_jump"):
            a = 0.05 * (t - self.t0) if k == "imu_drift" else math.radians(60)          # 3 deg/s, or the board was knocked round by 60 deg
            g = 0.05 if k == "imu_drift" else 0.0
            h = (math.cos(a / 2), math.sin(a / 2))

            def rot(x):
                w, i, j, z = x.q
                return dataclasses.replace(x, q=(h[0] * w - h[1] * z, h[0] * i - h[1] * j, h[0] * j + h[1] * i, h[0] * z + h[1] * w),
                                           gyro=(x.gyro[0], x.gyro[1], x.gyro[2] + g))
            self._imu(f, rot)
            f.imu_yaw = None if f.imu_yaw is None else math.atan2(math.sin(f.imu_yaw + a), math.cos(f.imu_yaw + a))
        if k.startswith("enc_") and f.wheels is not None:
            w = np.array(f.wheels, float)
            w0 = np.array(self.keep["wheels"][1], float)
            if k == "enc_dead":
                w = w0
            elif k == "enc_left_dead":
                w[[0, 2]] = w0[[0, 2]]
            elif k == "enc_fl_dead":                                # one wheel: the front-left counter stops, the other three count on
                w[0] = w0[0]
            elif k == "enc_reversed":
                w = w0 - (w - w0)
            elif k == "enc_x2":
                w = w0 + 2.0 * (w - w0)
            f.wheels = tuple(float(x) for x in w)
            f.wheel_pos = (float(w[0] + w[2]) / 2.0, float(w[1] + w[3]) / 2.0)
        if k == "enc_silent":
            f.wheels = f.wheel_pos = None
        return f


KINDS = ["none", "depth_frozen", "depth_covered", "depth_far", "depth_half", "depth_x2", "depth_noise", "depth_silent", "cam_frozen", "cam_covered", "cam_silent",
         "all_camera_frozen", "imu_frozen", "imu_silent", "imu_nan", "imu_drift", "imu_jump", "enc_dead", "enc_left_dead", "enc_fl_dead", "enc_reversed", "enc_x2", "enc_silent"]
USELESS_DEPTH = ("depth_frozen", "depth_covered", "depth_far", "depth_silent", "all_camera_frozen")


def run(kind, seed, case_txt, t0, dur, secs, extra, out):
    os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="tamper_cfg_"))
    os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="tamper_data_"))
    import zone_eval as Z
    from autonomy.config import deep_merge, load_config
    from autonomy.core import AutonomyCore
    from autonomy.sim.kinsim import SimIO
    case = Z.parse_case(case_txt)
    r = Z.make_run(case, seed, tempfile.mkdtemp(prefix="tamper_"))
    ov = deep_merge(copy.deepcopy(r["rover"]), {"mission": {"cycles_total": 1}, "features": {"depth": True, "encoders": True, "imu": True}, "depth": {"enabled": True},
                                                 "sim": {k: r["cfg"]["sim"][k] for k in ("terrain", "obstacles", "craters") if k in r["cfg"]["sim"]}})
    cfg = load_config(profile="webots", stage=6, overrides=deep_merge(ov, extra or {}))
    s = r["start"]
    io, core, tam = SimIO(cfg, seed=seed, start=dict(x=s[0], y=s[1], yaw=s[2])), AutonomyCore(cfg), Tamper(kind, t0, dur, seed)
    said = []
    ev0 = core._event

    def ev(msg, level="INFO", cat="", *a, **k):
        if level in ("WARN", "ERROR"):
            said.append((round(io.sim.t, 1), level, str(msg)[:160]))
        return ev0(msg, level, cat, *a, **k)
    core._event = ev
    core.start(0.0)
    rows, dt, blind, last, t_end = [], 0.05, 0.0, None, None
    for i in range(int(secs / dt)):
        io.advance(dt)
        f = tam(io.read_frame())
        cmd = core.step(f)
        io.apply(cmd)
        sm = io.sim
        if tam.on(sm.t) and last is not None and sm.t > t0 + 2.0:
            blind += math.hypot(sm.x - last[0], sm.y - last[1])
        last = (sm.x, sm.y)
        if i % 4 == 0:
            pose = [float(v) for v in core.ekf.x] if core.ekf.initialised else None
            rows.append(dict(t=sm.t, truth=[sm.x, sm.y, sm.yaw], pose=pose, err=None, state=core.mission.state, step=core.mission.i if hasattr(core.mission, "i") else 0,
                             dist=core.dist_total, lim=core.safety.info.get("limit", "")))
        if core.mission.state in ("DONE", "FAULT", "STOPPED"):
            t_end = t_end or sm.t
            if sm.t - t_end > 1.0:
                break
    sc = Z.score(rows, r, case, 1)
    touched = [x for x in sc.pop("fails") if "touched" in x or "lethal" in x]
    others = []
    if len(sc["digs"]) != 1 or sc["digs"][0]["err"] > Z.ACCEPT_DIG:
        others.append("dig " + (f"{sc['digs'][0]['err']} m off" if sc["digs"] else "missing"))
    if len(sc["dumps"]) != 1 or sc["dumps"][0]["err"] > Z.ACCEPT_DUMP:
        others.append("dump " + (f"{sc['dumps'][0]['err']} m off" if sc["dumps"] else "missing"))
    rec = dict(kind=kind, seed=seed, state=core.mission.state, reason=str(core.mission.reason)[:140], t=round(io.sim.t, 1), safe=not touched, touched=touched, others=others,
               blind_m=round(blind, 2) if kind in USELESS_DEPTH else None, said=[x for x in said if x[0] >= t0 or kind == "none"][:40], rock=sc["rock_clear_m"], wall=sc["wall_clear_m"], pos_err=sc["pos_err_max_m"])
    json.dump(dict(rec, rows=rows), open(os.path.join(out, f"{kind}_s{seed}.json"), "w"))
    return rec


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--only", nargs="*", default=KINDS)
    ap.add_argument("--seeds", nargs="*", type=int, default=[1])
    ap.add_argument("--case", default="flat:9x5:random")
    ap.add_argument("--t0", type=float, default=12.0)
    ap.add_argument("--dur", type=float, default=1e9)
    ap.add_argument("--secs", type=float, default=420.0)
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--overrides", default="{}")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    base, bad = {}, 0
    with cf.ProcessPoolExecutor(a.jobs) as ex:
        kinds = ["none"] + [k for k in a.only if k != "none"]
        fs = [ex.submit(run, k, s, a.case, a.t0, a.dur, a.secs, json.loads(a.overrides), a.out) for k in kinds for s in a.seeds]
        for f in fs:
            r = f.result()
            words = lambda m: " ".join(w for w in m.split() if not any(c.isdigit() for c in w))[:45]      # noqa: E731
            if r["kind"] == "none":
                base[r["seed"]] = {words(m) for _, _, m in r["said"]}
            new = next((x for x in r["said"] if words(x[2]) not in base.get(r["seed"], ())), None)
            bad += not r["safe"]
            print(f"{'SAFE  ' if r['safe'] else 'UNSAFE'} {r['kind']:18s} s{r['seed']} {r['state']:8s} t={r['t']:5.0f} {', '.join(r['touched'] + r['others']) or 'all right':40s} rock {r['rock']:.2f} wall {r['wall']:.2f}"
                  f" pos_err {r['pos_err']}" + (f" blind {r['blind_m']} m" if r["blind_m"] is not None else "") + (f" | noticed {new[0]} s: {new[2][:110]}" if new else " | NOT NOTICED") + (f" | {r['reason']}" if r["reason"] else ""), flush=True)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
