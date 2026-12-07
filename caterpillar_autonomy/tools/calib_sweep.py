#!/usr/bin/env python3
"""Calibration sweep: put KNOWN errors into the camera settings (height, forward offset, pitch, yaw, focal length, printed tag size, principal point),
one at a time and combined, run the calibration steps that should find them, and report how well they did.

    python tools/calib_sweep.py --list                                  # the cases the YAML defines
    python tools/calib_sweep.py --groups single --out sweep_single      # one group (single | combined | truth | vo)
    python tools/calib_sweep.py --cases focal_pct+15 pitch_deg-8        # named cases
    python tools/calib_sweep.py --groups all --no-tour --out sweep      # everything, without the mission runs

What a case is: the simulator RENDERS the true camera (`truth` in the YAML); the stack's config is set to `truth + error`. The self-test steps
cam_focal -> cam_mount -> cam_yaw -> depth_floor (and, in the `vo` group, vo_scale) run with scripted answers (tape distances = the simulator's truth);
the settings they write are compared with the truth. Before and after, three downstream measures:
  * tag position in the ROBOT frame (what the pose filter is fed) against the simulator's truth,
  * floor points projected through the YOLO ground projector (rocks / craters / people) against the truth,
  * a short mission (drive to a tag stand-off): pose estimate error and the stand-off error, with the wrong and with the recovered camera.
Levels, tolerances and geometry: tools/calib_sweep.yaml (no values in this file). Results: <out>.json (every number) and <out>.md (the table).
What the kinematic simulator cannot express (lens distortion, a rolled camera, rolling shutter, sunlight, real depth noise) is listed in the report.

PORTABILITY: this file is meant to move to another repository together with tools/calib_sweep.yaml. Everything it needs from the stack is in the one
marked import block below (the "coupling"); the stack is found through --stack-root / env CALIB_STACK_ROOT (default: the parent of this file's folder).
It never touches config/user_overrides.yaml or data/ (temp folders through CATERPILLAR_CONFIG_DIR / CATERPILLAR_DATA_DIR).
"""
import argparse
import json
import math
import os
import re
import sys
import tempfile
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))


def _stack_root(argv):
    for i, a in enumerate(argv):
        if a == "--stack-root" and i + 1 < len(argv):
            return os.path.abspath(argv[i + 1])
        if a.startswith("--stack-root="):
            return os.path.abspath(a.split("=", 1)[1])
    return os.path.abspath(os.environ.get("CALIB_STACK_ROOT") or os.path.dirname(HERE))


STACK_ROOT = _stack_root(sys.argv)
os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="sweep_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="sweep_data_"))
sys.path.insert(0, STACK_ROOT)

# ======================================================================================================================================
# COUPLING: everything this tool takes from the stack. A different repository must provide (or vendor) exactly these.
#   tests.apprun.SimApp(stage, overrides, start, speed)   the kinematic simulator + App + control loop thread; .app .core .sim .cfg .wait_sim() .wait_thread() .stop()
#   tests.harness.front_of_cfg(tag_id, dist, off)          a start pose in front of an arena tag;  .run_mission(...)  a synchronous mission run
#   autonomy.extrinsics.pattern_tags(spec)                 calib_pattern (robot.yaml) -> tags in the robot frame
#   autonomy.vision.ground_to_pixel(cam, mount, f, l)      floor point -> pixel (the truth side of the floor check)
#   autonomy.yolo.GroundProjector(cfg, cam).ground_point() pixel -> floor point (the stack's own back-projection, the consumer under test)
#   autonomy.mathutil.wrap, autonomy.config.load_config(profile='webots')
#   app.selftest (autonomy/selftest.py): .run(step_id) .step(id) .fixes .auto_answer(text, options) .worker  and the step ids used in STEPS below
#   config keys READ: camera.*, depth.*, vision.tag_size_m, markers.*, calib_pattern, sim.* (camera_true, depth_true, marker_noise_*)
#   config keys WRITTEN (through the steps' fix()): camera.hfov_rad, camera.pitch_deg, camera.yaw_deg, camera.z_m, vision.tag_size_m, depth.z_m, depth.pitch_deg
from autonomy.config import load_config  # noqa: E402
from autonomy.extrinsics import pattern_tags  # noqa: E402
from autonomy.mathutil import wrap  # noqa: E402
from autonomy.vision import ground_to_pixel  # noqa: E402
from autonomy.yolo import GroundProjector  # noqa: E402
from tests.apprun import SimApp  # noqa: E402
from tests.harness import front_of_cfg, run_mission  # noqa: E402
# ======================================================================================================================================

N0 = {"marker_noise_m": 0.0, "marker_noise_deg": 0.0}
STEPS = ("cam_focal", "cam_mount", "cam_yaw", "depth_floor")
MOUNT_KEYS = ("x_m", "y_m", "z_m", "pitch_deg", "yaw_deg")


# ---------------------------------------------------------------------------------------------------------------- cases
def fx_of(hfov, width):
    return (width / 2.0) / math.tan(hfov / 2.0)


def hfov_of(fx, width):
    return 2.0 * math.atan2(width / 2.0, fx)


def single_cases(Y):
    out = []
    for key, levels in Y["single"].items():
        for lv in levels:
            sign = "+" if lv >= 0 else "-"
            out.append(dict(name=f"{key}{sign}{abs(lv):g}", group="single", err={key: lv}, truth={}))
    return out


def combined_cases(Y):
    return [dict(name=c["name"], group="combined", err={k: v for k, v in c.items() if k != "name"}, truth={}) for c in Y["combined"]]


def truth_cases(Y):
    return [dict(name=c["name"], group="truth", err={}, truth=dict(c["truth"])) for c in Y.get("truth_cases") or []]


def vo_cases(Y):
    out = [dict(name="vo_baseline", group="vo", err={}, truth={})]
    for key in ("z_m", "pitch_deg"):
        for lv in Y["vo"][key]:
            out.append(dict(name=f"vo_{key}{'+' if lv >= 0 else '-'}{abs(lv):g}", group="vo", err={key: lv}, truth={}))
    return out


def all_cases(Y):
    return single_cases(Y) + combined_cases(Y) + truth_cases(Y) + vo_cases(Y)


def believed(Y, case, width):
    """(truth, config): the camera the simulator renders and the camera the config is TOLD (= base + error). A `truth` case keeps the config at the
    base values and renders a different camera (a real yaw / pitch nobody has calibrated yet)."""
    base = dict(Y["truth"])
    t = dict(base)
    t.update(case["truth"])
    if case["group"] == "vo":
        base.update(Y["vo"]["truth"])
        t.update(Y["vo"]["truth"])
    e = case["err"]
    b = {k: base[k] + e.get(k, 0.0) for k in MOUNT_KEYS}
    fx = fx_of(base["hfov_rad"], width) * (1.0 + e.get("focal_pct", 0.0) / 100.0)
    b["hfov_rad"] = hfov_of(fx, width)
    return t, b


def injected(t, b, e, width):
    """What the config is off by (config minus truth), per parameter, in the units of the tolerances."""
    d = {k: b[k] - t[k] for k in MOUNT_KEYS}
    d["focal_pct"] = 100.0 * (fx_of(b["hfov_rad"], width) / fx_of(t["hfov_rad"], width) - 1.0)
    d["tag_size_pct"] = e.get("tag_size_pct", 0.0)
    return d


def profile_info():
    """Image width and the printed size of the arena tags in the profile (read only)."""
    cfg = load_config(profile="webots")
    return int(cfg["camera"]["width"]), cfg


# ---------------------------------------------------------------------------------------------------------------- sim plumbing
def make_app(Y, case, start, stage=None, extra=None, floor_texture=False, vo=False, speed=None, seed=0):
    W, cfg0 = profile_info()
    t, b = believed(Y, case, W)
    e = case["err"]
    marker_size = float(cfg0["markers"][Y["downstream"]["tag_id"]].get("size_m", cfg0["vision"]["tag_size_m"]))
    tag_cfg = marker_size * (1.0 + e.get("tag_size_pct", 0.0) / 100.0)
    ct = dict(hfov_rad=t["hfov_rad"], x_m=t["x_m"], y_m=t["y_m"], z_m=t["z_m"], pitch_deg=t["pitch_deg"], yaw_deg=t["yaw_deg"])
    ct["cx_shift_px"] = e.get("principal_point_px", 0.0)
    ct["cy_shift_px"] = e.get("principal_point_y_px", 0.0)
    ov = {"camera": dict(hfov_rad=b["hfov_rad"], x_m=b["x_m"], y_m=b["y_m"], z_m=b["z_m"], pitch_deg=b["pitch_deg"], yaw_deg=b["yaw_deg"]),
          "vision": {"tag_size_m": tag_cfg},
          "depth": {"enabled": True, "min_range_m": Y["sim"]["depth_min_range_m"], "z_m": b["z_m"], "pitch_deg": b["pitch_deg"], "x_m": b["x_m"], "y_m": b["y_m"]},
          "sim": dict(N0, camera_true=ct, depth_true=dict(z_m=t["z_m"], pitch_deg=t["pitch_deg"], x_m=t["x_m"], y_m=t["y_m"]), floor_texture=floor_texture)}
    if vo:
        ov["vo"] = {"enabled": True}
    for k, v in (extra or {}).items():
        ov.setdefault(k, {}).update(v)
    sa = SimApp(stage=stage or Y["sim"]["stage"], speed=speed or Y["sim"]["speed"], start=start, overrides=ov, seed=seed).start()
    return sa, t, b


def place(sa, pose):
    sa.sim.x, sa.sim.y, sa.sim.yaw = pose["x"], pose["y"], pose["yaw"]


def add_pattern(sa, Y):
    """The calib_pattern board (robot.yaml) in front of the pattern pose, as simulator markers (ids 10-15). Returns the pose."""
    pp = Y["placement"]["pattern_pose"]
    px, py, pyaw = pp["x"], pp["y"], math.radians(pp["yaw_deg"])
    c, s = math.cos(pyaw), math.sin(pyaw)
    markers = dict(sa.sim.truth_markers)                  # a NEW dict assigned in one step: the simulator thread iterates the old one while it renders
    for tg in pattern_tags(sa.cfg["calib_pattern"]):
        markers[tg["id"]] = dict(x=px + c * tg["x"] - s * tg["y"], y=py + s * tg["x"] + c * tg["y"], normal_yaw=tg["normal_yaw"] + pyaw,
                                              center_z=tg["z"], size_m=tg["size_m"])
    sa.sim.truth_markers = markers
    return dict(x=px, y=py, yaw=pyaw)


def run_step(sa, sid, answers, secs):
    stt = sa.app.selftest
    stt.auto_answer = answers
    stt.run(sid)
    sa.wait_thread(lambda: stt.worker, secs)
    return stt.step(sid), stt


def focal_answers(sa, Y):
    pl = Y["placement"]
    dist = pl["focal_distances_m"]

    def ans(text, opts):
        m = re.search(r"Distance (\d) of 3", text)
        if m:
            d = dist[int(m.group(1)) - 1]
            place(sa, front_of_cfg(pl["focal_tag"], d))
            sa.wait_sim(Y["sim"]["teleport_settle_s"])
            return str(d)
        return "Skip" if ("PRINTED" in text or "Optional 4th" in text) else opts[0]
    return ans


# ---------------------------------------------------------------------------------------------------------------- downstream measures
def to_robot(sa, mx, my):
    dx, dy = mx - sa.sim.x, my - sa.sim.y
    c, s = math.cos(sa.sim.yaw), math.sin(sa.sim.yaw)
    return c * dx + s * dy, -s * dx + c * dy


def tag_position_errors(sa, Y):
    """For each (distance, sideways) view: the tag centre in the robot frame as the stack computes it, against the simulator's truth."""
    D = Y["downstream"]
    tid = D["tag_id"]
    out = []
    for dist, off in D["tag_views"]:
        place(sa, front_of_cfg(tid, dist, off))
        sa.wait_sim(Y["sim"]["teleport_settle_s"])
        rows, last = [], None
        t_end = time.time() + 30.0
        while len(rows) < D["frames"] and time.time() < t_end:
            img = sa.core.last_image
            if img is not last:
                last = img
                o = next((o for o in sa.core.obs_all if o.id == tid), None)
                if o is not None:
                    rows.append(o.p_robot)
            time.sleep(0.02)
        if len(rows) < 3:
            out.append(dict(dist=dist, off=off, found=False))
            continue
        m = sa.sim.truth_markers[tid]
        tf, tl = to_robot(sa, m["x"], m["y"])
        ef, el = float(np.median([r[0] for r in rows])) - tf, float(np.median([r[1] for r in rows])) - tl
        rng_true = math.hypot(tf, tl)
        out.append(dict(dist=dist, off=off, found=True, err_fwd_cm=round(ef * 100, 1), err_left_cm=round(el * 100, 1), err_cm=round(math.hypot(ef, el) * 100, 1),
                        range_err_pct=round(100.0 * (math.hypot(tf + ef, tl + el) / rng_true - 1.0), 1)))
    return out


def floor_errors(sa, Y, truth_mount, mount_from_depth=False):
    """Floor points seen by the TRUE camera (pixel), back-projected with the stack's current camera model and mount (what YOLO does).
    mount_from_depth: the same, but with camera.z_m / pitch_deg replaced by what depth_floor found (depth.z_m / depth.pitch_deg)."""
    cfg = sa.app.cfg
    if mount_from_depth:
        cfg = {**cfg, "camera": {**cfg["camera"], "z_m": cfg["depth"]["z_m"], "pitch_deg": cfg["depth"]["pitch_deg"]}}
    gp = GroundProjector(cfg, sa.core.cam)
    out = []
    for f, l in Y["downstream"]["floor_points"]:
        px = ground_to_pixel(sa.sim.cam, truth_mount, f, l)
        if px is None or not (0 <= px[0] < sa.sim.cam.width and 0 <= px[1] < sa.sim.cam.height):
            out.append(dict(f=f, l=l, visible=False))
            continue
        g = gp.ground_point(px[0], px[1])
        if g is None:
            out.append(dict(f=f, l=l, visible=True, projected=False))
            continue
        out.append(dict(f=f, l=l, visible=True, err_fwd_cm=round((g[0] - f) * 100, 1), err_left_cm=round((g[1] - l) * 100, 1),
                        range_err_pct=round(100.0 * (math.hypot(*g) / math.hypot(f, l) - 1.0), 1)))
    return out


def downstream(sa, Y, truth_mount):
    return dict(tags=tag_position_errors(sa, Y), floor=floor_errors(sa, Y, truth_mount))


def tour(Y, case, cam_cfg):
    """A short mission to the stand-offs of D['tags'] with the given camera config (the simulator renders the true camera), over D['seeds'].
    Returns the mean over the seeds: pose-estimate error (position, m) and the stand-off error of every arrival (true position vs the true stand-off)."""
    D = Y["downstream"]["tour"]
    t, _ = believed(Y, case, 640)
    ct = dict(hfov_rad=t["hfov_rad"], x_m=t["x_m"], y_m=t["y_m"], z_m=t["z_m"], pitch_deg=t["pitch_deg"], yaw_deg=t["yaw_deg"])
    start = front_of_cfg(D["tags"][0], D["start_distance_m"])
    runs = []
    for seed in D["seeds"]:
        errs = []

        def hook(i, tt, cfg, io, core, cmd):
            if tt >= D["warmup_s"] and core.ekf.initialised:
                e = core.ekf.x
                errs.append(math.hypot(e[0] - io.sim.x, e[1] - io.sim.y))
        ov = {"camera": cam_cfg, "mission": {"tour": list(D["tags"])}, "sim": dict(N0, camera_true=ct)}
        r = run_mission(stage=D["stage"], seed=seed, secs=D["secs"], start=start, overrides=ov, hook=hook,
                        stop_when=lambda core, io: core.mission.state in ("DONE", "FAULT"))
        pe = np.array(errs) if errs else np.zeros(1)
        runs.append(dict(seed=seed, state=r["state"], arrived=len(r["arrivals"]), standoff_err_m=[a["pos_err"] for a in r["arrivals"]],
                         pose_err_mean_m=float(pe.mean()), pose_err_max_m=float(pe.max()), collided=bool(r["collided"])))
    so = [e for x in runs for e in x["standoff_err_m"]]
    return dict(runs=runs, tags=len(D["tags"]), completed=sum(1 for x in runs if x["state"] == "DONE" and x["arrived"] == len(D["tags"])), seeds=len(runs),
                pose_err_mean_m=round(float(np.mean([x["pose_err_mean_m"] for x in runs])), 3), pose_err_max_m=round(float(np.max([x["pose_err_max_m"] for x in runs])), 3),
                standoff_err_mean_m=round(float(np.mean(so)), 3) if so else None, collided=any(x["collided"] for x in runs))


_IDEAL = {}


def tour_ideal(Y, case):
    """The same mission with the config equal to the truth: the floor of what pose error / stand-off error this simulator gives (cached per truth)."""
    t, _ = believed(Y, case, 640)
    key = json.dumps(t, sort_keys=True)
    if key not in _IDEAL:
        _IDEAL[key] = tour(Y, case, {k: t[k] for k in ("hfov_rad", "x_m", "y_m", "z_m", "pitch_deg", "yaw_deg")})
    return _IDEAL[key]


# ---------------------------------------------------------------------------------------------------------------- one case
def recovered_values(sa, W):
    c = sa.app.cfg["camera"]
    return dict(hfov_rad=float(c["hfov_rad"]), fx=fx_of(float(c["hfov_rad"]), W), x_m=float(c["x_m"]), y_m=float(c["y_m"]), z_m=float(c["z_m"]),
                pitch_deg=float(c["pitch_deg"]), yaw_deg=float(c["yaw_deg"]), tag_size_m=float(sa.app.cfg["vision"]["tag_size_m"]),
                depth_z_m=float(sa.app.cfg["depth"]["z_m"]), depth_pitch_deg=float(sa.app.cfg["depth"]["pitch_deg"]))


def verdict(resid_before, resid_after, tol):
    """per-parameter verdict: recovered | partly | not recovered | no estimate."""
    if resid_after is None:
        return "no estimate"
    if abs(resid_after) <= tol:
        return "recovered"
    if abs(resid_before) > 1e-9 and 1.0 - abs(resid_after) / abs(resid_before) >= 0:
        return "partly" if 1.0 - abs(resid_after) / abs(resid_before) >= 0.5 else "not recovered"
    return "not recovered"


def run_case(Y, case, with_tour=True):
    if case["group"] == "vo":
        return run_vo_case(Y, case)
    D = Y["downstream"]
    W = 640
    start = front_of_cfg(Y["placement"]["focal_tag"], Y["placement"]["focal_distances_m"][0])
    sa, t, b = make_app(Y, case, start)
    inj = injected(t, b, case["err"], W)
    row = dict(case=case["name"], group=case["group"], injected={k: round(v, 4) for k, v in inj.items()}, truth=t, believed=b)
    try:
        W = sa.core.cam.width
        sa.wait_sim(1.0)
        tm = dict(t)
        row["downstream_before"] = downstream(sa, Y, tm)
        row["config_before"] = recovered_values(sa, W)
        timeout = Y["sim"]["step_timeout_s"]
        steps = {}
        s, stt = run_step(sa, "cam_focal", focal_answers(sa, Y), timeout)
        steps["cam_focal"] = dict(status=s["status"], msg=s["msg"][:260], data={k: s.get("data", {}).get(k) for k in ("fx_px", "offset_cm", "residual_pct")})
        pat_pose = add_pattern(sa, Y)
        place(sa, pat_pose)
        sa.wait_sim(Y["sim"]["teleport_settle_s"])
        s, stt = run_step(sa, "cam_mount", lambda text, opts: opts[0], timeout)
        d = s.get("data") or {}
        steps["cam_mount"] = dict(status=s["status"], msg=s["msg"][:260], data={k: (round(d[k], 4) if k in d else None) for k in ("x_m", "y_m", "z_m", "pitch_deg", "yaw_deg", "roll_deg", "rms_px")})
        mount_fit = steps["cam_mount"]["data"]
        place(sa, front_of_cfg(Y["placement"]["yaw_tag"], Y["placement"]["yaw_distance_m"]))
        sa.wait_sim(Y["sim"]["teleport_settle_s"])
        s, stt = run_step(sa, "cam_yaw", lambda text, opts: str(Y["placement"]["yaw_tag"]) if "tag id" in text else opts[0], timeout)
        steps["cam_yaw"] = dict(status=s["status"], msg=s["msg"][:200], data=s.get("data"))
        place(sa, pat_pose)
        sa.wait_sim(Y["sim"]["teleport_settle_s"])
        s, stt = run_step(sa, "depth_floor", lambda text, opts: opts[0], timeout)
        d = s.get("data") or {}
        steps["depth_floor"] = dict(status=s["status"], msg=s["msg"][:200], data=dict(rms_m=d.get("rms_m")))
        rec = recovered_values(sa, W)
        row["steps"] = steps
        row["config_after"] = rec
        row["fixes"] = {k: v for k, v in stt.fixes.items()}
        # recovered vs truth; the camera mount that cam_mount only REPORTS (x, y) is read from its fit
        r = {}
        tfx = fx_of(t["hfov_rad"], W)
        true_size = row["config_before"]["tag_size_m"] / (1.0 + case["err"].get("tag_size_pct", 0.0) / 100.0)
        r["focal_pct"] = dict(injected=inj["focal_pct"], recovered_err=round(100.0 * (rec["fx"] / tfx - 1.0), 2))
        r["tag_size_pct"] = dict(injected=inj["tag_size_pct"], recovered_err=round(100.0 * (rec["tag_size_m"] / true_size - 1.0), 2))
        for k in ("z_m", "pitch_deg", "yaw_deg"):
            r[k] = dict(injected=inj[k], recovered_err=round(rec[k] - t[k], 4))
        xr = None if mount_fit.get("x_m") is None else mount_fit["x_m"] - t["x_m"]
        r["x_m"] = dict(injected=inj["x_m"], recovered_err=None if xr is None else round(xr, 4),
                        note="x is only REPORTED by cam_mount (never written): the value is the fit minus the truth")
        r["depth_z_m"] = dict(injected=inj["z_m"], recovered_err=round(rec["depth_z_m"] - t["z_m"], 4))
        r["depth_pitch_deg"] = dict(injected=inj["pitch_deg"], recovered_err=round(rec["depth_pitch_deg"] - t["pitch_deg"], 3))
        tol = Y["tolerance"]
        for k, v in r.items():
            tk = {"depth_z_m": "z_m", "depth_pitch_deg": "pitch_deg"}.get(k, k)
            v["verdict"] = verdict(v["injected"], v["recovered_err"], tol[tk])
        row["recovered"] = r
        row["downstream_after"] = downstream(sa, Y, tm)
        row["floor_after_depth_mount"] = floor_errors(sa, Y, tm, mount_from_depth=True)
    finally:
        sa.stop()
    if with_tour and D["tour"]["enabled"]:
        cam_before = {k: row["believed"][k] for k in ("hfov_rad", "x_m", "y_m", "z_m", "pitch_deg", "yaw_deg")}
        ca = row["config_after"]
        cam_after = {k: ca[k] for k in ("hfov_rad", "x_m", "y_m", "z_m", "pitch_deg", "yaw_deg")}
        cam_after["x_m"], cam_after["y_m"] = row["believed"]["x_m"], row["believed"]["y_m"]      # the steps do not write x / y
        row["tour"] = dict(ideal=tour_ideal(Y, case), before=tour(Y, case, cam_before), after=tour(Y, case, cam_after))
    return row


def run_vo_case(Y, case, seed=0):
    """vo_scale in the kinematic simulator with a textured floor: does the step notice a wrong camera height / pitch and what does it propose?"""
    V = Y["vo"]
    start = front_of_cfg(Y["placement"]["focal_tag"], V["start_distance_m"])
    sa, t, b = make_app(Y, case, start, stage=3, floor_texture=True, vo=True, seed=seed)
    inj = injected(t, b, case["err"], 640)
    row = dict(case=case["name"], group="vo", injected={k: round(v, 4) for k, v in inj.items()}, truth=t, believed=b)
    try:
        sa.wait_sim(2.0)
        s, stt = run_step(sa, "vo_scale", lambda text, opts: "Skip" if "Skip" in opts else opts[0], Y["sim"]["step_timeout_s"])
        d = s.get("data") or {}
        z = stt.fixes.get("camera.z_m")
        row["steps"] = dict(vo_scale=dict(status=s["status"], msg=s["msg"][:300], data=dict(ratio=d.get("ratio"), vo_m=d.get("vo_m"), tag_m=d.get("tag_range_change_m"))))
        row["recovered"] = dict(z_m=dict(injected=inj["z_m"], recovered_err=None if z is None else round(z - t["z_m"], 4)),
                                pitch_deg=dict(injected=inj["pitch_deg"], recovered_err=None, note="vo_scale never changes the pitch", verdict="no estimate"))
        row["recovered"]["z_m"]["verdict"] = verdict(inj["z_m"], row["recovered"]["z_m"]["recovered_err"], Y["tolerance"]["z_m"]) if z is not None else "no estimate (step passed or kept)"
    finally:
        sa.stop()
    return row


# ---------------------------------------------------------------------------------------------------------------- report
def short(v, nd=2):
    return "-" if v is None else (f"{v:+.{nd}f}" if isinstance(v, (int, float)) else str(v))


def render_md(rows, Y):
    L = ["# Calibration sweep (tools/calib_sweep.py)", "",
         "Injected = config minus truth. Residual = recovered setting minus truth (0 = found). Verdict tolerances: " + ", ".join(f"{k} {v}" for k, v in Y["tolerance"].items()), "",
         "## Recovery", "", "| case | parameter | injected | residual after steps | verdict | steps (status) |", "|---|---|---|---|---|---|"]
    for r in rows:
        if "recovered" not in r:
            L.append(f"| {r['case']} | ERROR | | | {r.get('error', '')} | |")
            continue
        st = ", ".join(f"{k} {v['status']}" for k, v in r["steps"].items())
        for k, v in r["recovered"].items():
            tk = {"depth_z_m": "z_m", "depth_pitch_deg": "pitch_deg"}.get(k, k)
            if abs(v["injected"] or 0.0) < 1e-9 and abs(v.get("recovered_err") or 0.0) <= Y["tolerance"][tk]:
                continue                                           # nothing injected and nothing spurious: not worth a row
            L.append(f"| {r['case']} | {k} | {short(v['injected'], 3)} | {short(v['recovered_err'], 3)} | {v['verdict']} | {st} |")
    L += ["", "## Downstream: tag position in the robot frame (cm, worst of the views) and floor projection (worst range error %), before -> after", "",
          "| case | tag err before | tag err after | floor range err before | floor range err after | floor err with the depth_floor mount | mission pose err (mean m) before -> after | stand-off err (mean m) before -> after |", "|---|---|---|---|---|---|---|---|"]
    for r in rows:
        if "downstream_before" not in r:
            continue

        def w(ds, key, f):
            v = [x[f] for x in ds[key] if x.get(f) is not None and not isinstance(x.get(f), bool)]
            return max(v, key=abs) if v else None
        b, a = r["downstream_before"], r["downstream_after"]
        tr = r.get("tour")
        L.append(f"| {r['case']} | {short(w(b, 'tags', 'err_cm'), 1)} | {short(w(a, 'tags', 'err_cm'), 1)} | {short(w(b, 'floor', 'range_err_pct'), 1)} | {short(w(a, 'floor', 'range_err_pct'), 1)} | {short(w({'floor': r.get('floor_after_depth_mount', [])}, 'floor', 'range_err_pct'), 1)} | "
                 + (f"{tr['before']['pose_err_mean_m']} -> {tr['after']['pose_err_mean_m']} (ideal {tr['ideal']['pose_err_mean_m']}) | {tr['before']['standoff_err_mean_m']} -> {tr['after']['standoff_err_mean_m']} (ideal {tr['ideal']['standoff_err_mean_m']}) |" if tr else "- | - |"))
    vo = [r for r in rows if r["group"] == "vo" and "steps" in r]
    if vo:
        L += ["", "## vo_scale (textured floor)", "", "| case | status | VO / tag range ratio | proposed camera.z_m residual | message |", "|---|---|---|---|---|"]
        for r in vo:
            s = r["steps"]["vo_scale"]
            L.append(f"| {r['case']} | {s['status']} | {s['data'].get('ratio')} | {short(r['recovered']['z_m']['recovered_err'], 3)} | {s['msg'][:140]} |")
    L += ["", "## What the kinematic simulator cannot express", "",
          "Lens distortion (calib_lab.py in Webots covers it), a rolled camera (roll is not modelled by the stack either), rolling shutter, motion blur, sunlight on the depth sensor, real depth noise and the RealSense colour / depth baseline."]
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "calib_sweep.yaml"), help="levels / tolerances / geometry (default: calib_sweep.yaml beside this file)")
    ap.add_argument("--stack-root", default=None, help="the folder that holds autonomy/, tests/, config/ (default: env CALIB_STACK_ROOT or the parent of tools/)")
    ap.add_argument("--groups", nargs="*", default=None, help="single combined truth vo all")
    ap.add_argument("--cases", nargs="*", default=None, help="case names (see --list)")
    ap.add_argument("--slice", default=None, help="a:b = only cases a..b-1 of the selected list (split a long sweep into runs under the tool time limit)")
    ap.add_argument("--no-tour", action="store_true", help="skip the mission runs (downstream tag / floor measures only)")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--out", default=os.path.join(tempfile.gettempdir(), "calib_sweep"))
    a = ap.parse_args()
    with open(a.config, encoding="utf-8") as fh:
        Y = yaml.safe_load(fh)
    cases = all_cases(Y)
    if a.list:
        for c in cases:
            print(f"{c['group']:9s} {c['name']:36s} error {c['err']} truth {c['truth']}")
        return
    if a.cases:
        cases = [c for c in cases if c["name"] in a.cases]
    elif a.groups and "all" not in a.groups:
        cases = [c for c in cases if c["group"] in a.groups]
    if a.slice:
        lo, hi = (int(x) if x else None for x in a.slice.split(":"))
        cases = cases[lo:hi]
    rows = []
    for c in cases:
        t0 = time.time()
        try:
            r = run_case(Y, c, with_tour=not a.no_tour)
        except Exception as e:           # noqa: BLE001  a failed case is reported, the sweep goes on
            r = dict(case=c["name"], group=c["group"], injected=c["err"], error=repr(e))
        r["wall_s"] = round(time.time() - t0, 1)
        rows.append(r)
        brief = "; ".join(f"{k} {v['injected']:+.3g}->{v['recovered_err']} ({v['verdict']})" for k, v in (r.get("recovered") or {}).items() if abs(v.get("injected") or 0.0) > 1e-9)
        print(f"{c['name']:34s} {r['wall_s']:6.1f}s  {brief or r.get('error', '')}", flush=True)
    with open(a.out + ".json", "w", encoding="utf-8") as fh:
        json.dump(rows, fh, indent=1, default=float)
    with open(a.out + ".md", "w", encoding="utf-8") as fh:
        fh.write(render_md(rows, Y))
    print("written", a.out + ".json", a.out + ".md")


if __name__ == "__main__":
    main()
