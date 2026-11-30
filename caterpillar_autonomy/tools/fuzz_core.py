#!/usr/bin/env python3
"""Break-it harness: the real AutonomyCore on the kinematic simulator, attacked with faults, and checked EVERY tick.

    python tools/fuzz_core.py --cases 200 --jobs 6 --out fuzz_out      # random cases (seeded, reproducible)
    python tools/fuzz_core.py --replay 17 --out fuzz_out                  # one case again, with its full event log

A case = stage (1-6) + start pose + tour + a wrong calibration (the core's config differs from the simulated truth) + a schedule
of faults injected into the SensorFrame stream:
  sensor values : NaN / inf IMU, NaN / inf / huge wheel angles, LiDAR scans with NaN / inf / empty / 50k points, black / noise /
                  wrong-size / grayscale / frozen camera images, IMU or LiDAR dropouts, a stale LiDAR
  time          : a jump forward, a step backwards, the same timestamp twice
  control       : manual (CH5), e-stop, dead motor link, kidnapping (teleport), a corrupted live parameter
Invariants checked every tick (a violation = a finding):
  I1 core.step never raises                      I2 commands are finite numbers
  I3 manual / e-stop / dead link -> zero command  I4 no corner of the footprint through an arena wall
  I5 at most search.spin_cap_deg (+45) of pivoting at one spot (Invariant 9)
  I6 a core exception that the core caught (mission FAULT "exception ...") is reported too (the rover stopped, but it is a bug)
  I7 one core.step taking > 250 ms (a stall on the rover)
Generators (--gen): 1 = the first version (every case drives the same tag tour from the layout start: the owner noticed the motions
repeat), 2 = random motion (default): random start pose and heading, random goal points (some close to the walls), RC bursts
(manual mode while the harness drives randomly, like a person with the transmitter, then autonomy takes over from wherever that
left the rover), random extra rocks, and the 2026 arena edge (acrylic walls the LiDAR sees through, a raised platform, spectators
outside; sometimes the core is configured for solid walls while they are acrylic). I4 during / after an RC burst only counts when
autonomy makes the wall overlap WORSE than the RC driver left it.
Findings are grouped by signature in <out>/summary.md; every case is one line of <out>/cases.jsonl.
Writes nothing into config/ or data/ (temp dirs, like the tests).
"""
import argparse
import collections
import json
import math
import os
import random
import sys
import tempfile
import time
import traceback

os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="fuzz_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="fuzz_data_"))
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import numpy as np  # noqa: E402

FAULTS = ["nan_imu", "inf_imu", "nan_wheels", "huge_wheels", "lidar_nan", "lidar_empty", "lidar_huge", "lidar_stale", "imu_drop",
          "cam_black", "cam_noise", "cam_size", "cam_gray", "cam_freeze", "cam_drop", "time_back", "time_jump", "time_dup",
          "manual", "estop", "link_dead", "kidnap", "param_garbage", "wheel_slip_stuck"]
MISCAL = {"none": {}, "wheel_r+20": {"robot": {"wheel_radius_scale": 1.2}}, "wheel_r-20": {"robot": {"wheel_radius_scale": 0.8}},
          "hfov+15%": {"camera": {"hfov_scale": 1.15}}, "track+30": {"robot": {"track_scale": 1.3}},
          "imu_yaw_sign": {"imu": {"yaw_sign_flip": True}}, "lidar_yaw+8": {"lidar": {"yaw_add": 8.0}},
          "start_off": {"start": {"dx": 0.5, "dy": -0.4, "dyaw": 0.35}}}


def make_case(i, gen=2):
    if gen >= 2:
        return make_case2(i)
    r = random.Random(1000 + i)
    stage = r.choice([1, 2, 3, 4, 5, 5, 6])
    nf = r.choice([0, 1, 1, 2, 3])
    faults = []
    for _ in range(nf):
        f = r.choice(FAULTS)
        t0 = round(r.uniform(2.0, 40.0), 1)
        faults.append(dict(kind=f, t0=t0, dur=round(r.choice([0.1, 0.5, 2.0, 6.0]), 1)))
    tour = r.choice([[1], [2], [0, 1, 2], [2, "p:excavate"], ["p:dump", 0]])
    return dict(i=i, stage=stage, seed=r.randrange(1000), miscal=r.choice(list(MISCAL)), faults=faults, tour=tour,
                clutter=r.random() < 0.6, secs=r.choice([60, 90, 120]))


FAULTS2 = [f for f in FAULTS if f != "manual"]                       # manual is now an RC burst with real motion


def make_case2(i):
    """Random motion. Positions are fractions (u, v) of the arena box, turned into metres by _place()."""
    r = random.Random(50000 + i)
    stage = r.choice([1, 3, 4, 5, 5, 6, 6])
    faults = []
    for _ in range(r.choice([0, 0, 1, 1, 2])):
        faults.append(dict(kind=r.choice(FAULTS2), t0=round(r.uniform(2.0, 60.0), 1), dur=round(r.choice([0.1, 0.5, 2.0, 6.0]), 1)))
    teleop = []
    t = r.uniform(3.0, 20.0)
    for _ in range(r.choice([0, 1, 1, 2, 3])):
        d = round(r.uniform(1.0, 6.0), 1)
        teleop.append(dict(t0=round(t, 1), dur=d, v=round(r.uniform(-0.25, 0.35), 2), w=round(r.uniform(-0.8, 0.8), 2),
                           wiggle=r.random() < 0.4))
        t += d + r.uniform(4.0, 25.0)
    walls = r.choice(["solid", "acrylic", "acrylic"])
    return dict(i=i, gen=2, stage=stage, seed=r.randrange(1000), miscal=r.choice(list(MISCAL) + ["none"] * 3), faults=faults,
                start=dict(u=r.random(), v=r.random(), yaw=round(r.uniform(-math.pi, math.pi), 3)),
                goals=[dict(u=r.random(), v=r.random(), near_wall=r.random() < 0.35, side=r.randrange(4), yaw=round(r.uniform(-math.pi, math.pi), 3))
                       for _ in range(r.choice([1, 2, 3, 4]))],
                tags_in_tour=r.random() < 0.4, teleop=teleop, rocks=r.choice([0, 0, 2, 4, 6]), clutter=r.random() < 0.4,
                walls=walls, belief=walls if r.random() < 0.8 else ("solid" if walls == "acrylic" else "acrylic"),
                platform_h=r.choice([0.0, 0.3, 0.6]), spectators=r.choice([0, 0, 3, 8]), depth=r.random() < 0.5,
                yolo=r.random() < 0.4, secs=r.choice([60, 90, 120]), tour=None)


def _place(case, A):
    """Gen 2: start pose, goal points (internal frame, with yaw) and extra rocks in the arena box A."""
    r = random.Random(case["seed"] * 7 + 3)
    x0, x1, y0, y1 = A["cx"] - A["w"] / 2, A["cx"] + A["w"] / 2, A["cy"] - A["h"] / 2, A["cy"] + A["h"] / 2
    m = 1.0                                                                       # start: the whole footprint inside, with room
    s = case["start"]
    start = dict(x=x0 + m + s["u"] * (x1 - x0 - 2 * m), y=y0 + m + s["v"] * (y1 - y0 - 2 * m), yaw=s["yaw"])
    goals = {}
    for k, g in enumerate(case["goals"]):
        if g["near_wall"]:                                                        # centre 0.55-0.9 m from one wall: tight
            d = 0.55 + 0.35 * g["u"]
            gx, gy = [(x0 + 0.8 + g["v"] * (x1 - x0 - 1.6), y0 + d), (x1 - d, y0 + 0.8 + g["v"] * (y1 - y0 - 1.6)),
                      (x0 + 0.8 + g["v"] * (x1 - x0 - 1.6), y1 - d), (x0 + d, y0 + 0.8 + g["v"] * (y1 - y0 - 1.6))][g["side"]]
        else:
            gx, gy = x0 + 1.0 + g["u"] * (x1 - x0 - 2.0), y0 + 1.0 + g["v"] * (y1 - y0 - 2.0)
        goals[f"g{k}"] = dict(x=round(gx, 3), y=round(gy, 3), yaw=g["yaw"])
    rocks = []
    for _ in range(case["rocks"]):
        for _try in range(30):
            rx, ry = r.uniform(x0 + 0.6, x1 - 0.6), r.uniform(y0 + 0.6, y1 - 0.6)
            if math.hypot(rx - start["x"], ry - start["y"]) > 1.4 and all(math.hypot(rx - q["x"], ry - q["y"]) > 1.0 for q in goals.values()):
                rocks.append(dict(x=round(rx, 3), y=round(ry, 3), r=round(r.uniform(0.1, 0.25), 2), h=0.2))
                break
    return start, goals, rocks


def _cfgs2(case):
    from autonomy.config import load_config
    from tests.harness import test_overrides
    ov = test_overrides(None, case["clutter"])
    base = load_config(profile="webots", stage=case["stage"], overrides=ov)
    A = base["sim"]["arena"]
    start, goals, rocks = _place(case, A)
    tour = [f"p:{k}" for k in goals]
    if case["stage"] < 4:                                  # map points need the pose filter (stage >= 4): tags only, random order
        rt = random.Random(case["seed"] + 2)
        tour = rt.sample([0, 1, 2], rt.randint(1, 3))
    elif case["tags_in_tour"]:
        tour.insert(random.Random(case["seed"]).randrange(len(tour) + 1), random.Random(case["seed"] + 1).choice([0, 1, 2]))
    case["tour"] = tour
    ov["tasks"] = goals
    ov["mission"] = {"tour": tour, "mode": "tour"}
    ov["start_pose"] = dict(x=start["x"], y=start["y"], yaw=start["yaw"], sigma_m=0.15, sigma_yaw=0.1)
    sim = dict(ov.get("sim", {}), walls=case["walls"], platform_h_m=case["platform_h"], spectators=case["spectators"])
    if rocks:
        sim["obstacles"] = list(base["sim"]["obstacles"]) + rocks
    ov["sim"] = sim
    ov["arena_edge"] = {"walls": case["belief"]}
    ov["depth"] = {"enabled": bool(case["depth"])}
    ov["yolo"] = {"enabled": bool(case["yolo"])}
    io_cfg = load_config(profile="webots", stage=case["stage"], overrides=ov)
    core_cfg = load_config(profile="webots", stage=case["stage"], overrides=ov)
    m = MISCAL[case["miscal"]]
    rb = core_cfg["robot"]
    if "wheel_radius_scale" in m.get("robot", {}):
        rb["wheel_radius_m"] *= m["robot"]["wheel_radius_scale"]
    if "track_scale" in m.get("robot", {}):
        rb["track_width_m"] *= m["robot"]["track_scale"]
    if "camera" in m:
        core_cfg["camera"]["hfov_rad"] *= m["camera"]["hfov_scale"]
    if "imu" in m:
        core_cfg["imu"]["yaw_sign"] = -float(core_cfg["imu"].get("yaw_sign", 1.0))
    if "lidar" in m:
        core_cfg["lidar"]["yaw_deg"] = float(core_cfg["lidar"].get("yaw_deg", 0.0)) + m["lidar"]["yaw_add"]
    true_start = dict(start)
    if "start" in m:
        s = m["start"]
        true_start = dict(x=start["x"] + s["dx"], y=start["y"] + s["dy"], yaw=start["yaw"] + s["dyaw"])
        true_start["x"] = min(max(true_start["x"], A["cx"] - A["w"] / 2 + 0.9), A["cx"] + A["w"] / 2 - 0.9)
        true_start["y"] = min(max(true_start["y"], A["cy"] - A["h"] / 2 + 0.9), A["cy"] + A["h"] / 2 - 0.9)
    return io_cfg, core_cfg, true_start


def _cfgs(case):
    if case.get("gen", 1) >= 2:
        return _cfgs2(case)
    from autonomy.config import load_config
    from tests.harness import test_overrides
    ov = test_overrides(None, case["clutter"])
    ov["mission"] = {"tour": case["tour"], "mode": "tour"}
    io_cfg = load_config(profile="webots", stage=case["stage"], overrides=ov)
    core_cfg = load_config(profile="webots", stage=case["stage"], overrides=ov)
    m = MISCAL[case["miscal"]]
    rb = core_cfg["robot"]
    if "robot" in m:
        if "wheel_radius_scale" in m["robot"]:
            rb["wheel_radius_m"] *= m["robot"]["wheel_radius_scale"]
        if "track_scale" in m["robot"]:
            rb["track_width_m"] *= m["robot"]["track_scale"]
    if "camera" in m:
        core_cfg["camera"]["hfov_rad"] *= m["camera"]["hfov_scale"]
    if "imu" in m:
        core_cfg["imu"]["yaw_sign"] = -float(core_cfg["imu"].get("yaw_sign", 1.0))
    if "lidar" in m:
        core_cfg["lidar"]["yaw_deg"] = float(core_cfg["lidar"].get("yaw_deg", 0.0)) + m["lidar"]["yaw_add"]
    start = None
    if "start" in m:
        sp = io_cfg["start_pose"]
        start = dict(x=sp["x"], y=sp["y"], yaw=sp["yaw"])                 # the TRUE start; the core believes the layout pose
        s = m["start"]
        start = dict(x=sp["x"] + s["dx"], y=sp["y"] + s["dy"], yaw=sp["yaw"] + s["dyaw"])
    return io_cfg, core_cfg, start


def wall_clear(cfg, x, y, yaw):
    A = cfg["sim"]["arena"]
    x0, x1, y0, y1 = A["cx"] - A["w"] / 2, A["cx"] + A["w"] / 2, A["cy"] - A["h"] / 2, A["cy"] + A["h"] / 2
    L, W = cfg["robot"]["length_m"] / 2, cfg["robot"]["width_m"] / 2
    c, s = math.cos(yaw), math.sin(yaw)
    return min(min(px - x0, x1 - px, py - y0, y1 - py) for px, py in
               ((x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in ((L, W), (L, -W), (-L, W), (-L, -W))))


def inject(f, frame, io, core, st, rng):
    """Apply the active faults to this frame. Returns the (possibly replaced) frame and flags for the invariant checks."""
    from autonomy.types import ImuSample, LidarScan
    flags = set()
    k = f["kind"]
    if k == "nan_imu":
        frame.imu_yaw = float("nan")
        if frame.imu is not None:
            frame.imu = ImuSample(**{**frame.imu.__dict__, "gyro": (float("nan"),) * 3, "q": (float("nan"),) * 4})
    elif k == "inf_imu":
        frame.imu_yaw = float("inf")
        if frame.imu is not None:
            frame.imu = ImuSample(**{**frame.imu.__dict__, "acc": (float("inf"), 0.0, 9.8), "lin": (float("inf"), 0.0, 0.0)})
    elif k == "nan_wheels":
        frame.wheel_pos = (float("nan"), float("nan"))
        frame.wheels = (float("nan"),) * 4
    elif k == "huge_wheels":
        frame.wheel_pos = (1e12, -1e12)
        frame.wheels = (1e12, -1e12, 1e12, -1e12)
    elif k == "lidar_nan" and frame.lidar is not None:
        xy = frame.lidar.xy.copy()
        xy[::3] = np.nan
        xy[1::7] = np.inf
        frame.lidar = LidarScan(t=frame.lidar.t, xy=xy, n_raw=len(xy))
    elif k == "lidar_empty" and frame.lidar is not None:
        frame.lidar = LidarScan(t=frame.lidar.t, xy=np.zeros((0, 2)), n_raw=0)
    elif k == "lidar_huge" and frame.lidar is not None:
        frame.lidar = LidarScan(t=frame.lidar.t, xy=rng.uniform(-12, 12, (50000, 2)), n_raw=50000)
    elif k in ("lidar_stale",):
        frame.lidar, frame.lidar_new = None, False
    elif k == "imu_drop":
        frame.imu, frame.imu_yaw, frame.imu_ok = None, None, False
    elif k == "cam_black" and frame.image is not None:
        frame.image = np.zeros_like(frame.image)
    elif k == "cam_noise" and frame.image is not None:
        frame.image = rng.integers(0, 255, frame.image.shape, dtype=np.uint8)
    elif k == "cam_size" and frame.image is not None:
        frame.image = np.zeros((123, 77, 3), np.uint8) + 128
    elif k == "cam_gray" and frame.image is not None and frame.image.ndim == 3:
        frame.image = frame.image[:, :, 0].copy()
    elif k == "cam_freeze" and frame.image is not None:
        if "frozen" not in st:
            st["frozen"] = frame.image
        frame.image = st["frozen"]
    elif k == "cam_drop":
        frame.image, frame.image_new = None, False
    elif k == "time_back":
        frame.t = frame.t - 0.5
    elif k == "time_jump":
        if not st.get("jumped"):
            st["jumped"] = True
            frame.t = frame.t + 10.0
    elif k == "time_dup":
        frame.t = st.get("last_t", frame.t)
    elif k == "manual":
        frame.manual = True
        flags.add("must_stop")
    elif k == "estop":
        frame.estop = True
        flags.add("must_stop")
    elif k == "link_dead":
        frame.link_ok = False
        flags.add("must_stop")
    elif k == "kidnap" and not st.get("kidnapped"):
        st["kidnapped"] = True
        s = io.sim
        A = io.cfg["sim"]["arena"]                                    # land INSIDE the arena (first version teleported through a wall)
        m = 0.95                                                      # > half the footprint diagonal (0.6 still put a corner through)
        nx = min(max(s.x + 1.2 * math.cos(s.yaw + 1.0), A["cx"] - A["w"] / 2 + m), A["cx"] + A["w"] / 2 - m)
        ny = min(max(s.y + 1.2 * math.sin(s.yaw + 1.0), A["cy"] - A["h"] / 2 + m), A["cy"] + A["h"] / 2 - m)
        io.teleport(nx, ny, s.yaw + 1.3)
    elif k == "param_garbage" and not st.get("garbaged"):
        st["garbaged"] = True
        core.cfg["robot"]["v_max_mps"] = "fast"                              # a live edit that went wrong (string instead of a number)
    elif k == "wheel_slip_stuck":
        io.sim.x, io.sim.y = st.setdefault("stuck_at", (io.sim.x, io.sim.y))
    return frame, flags


def run_case(case, verbose=False):
    from autonomy.core import AutonomyCore
    from autonomy.sim.kinsim import SimIO
    io_cfg, core_cfg, start = _cfgs(case)
    io = SimIO(io_cfg, seed=case["seed"], start=start)
    findings = []
    seen = set()

    def find(code, msg, t):
        key = (code, msg[:80])
        if key not in seen:
            seen.add(key)
            findings.append(dict(code=code, msg=msg, t=round(t, 2)))

    try:
        core = AutonomyCore(core_cfg)
        core.start(0.0)
    except Exception as e:
        return dict(case, findings=[dict(code="I0", msg="core did not build: " + repr(e), t=0.0)], state="-", t=0.0)
    rng = np.random.default_rng(case["seed"])
    st = {}
    dt, n = 0.05, int(case["secs"] / 0.05)
    cap = float(core_cfg["search"]["spin_cap_deg"])
    spin = dict(anchor=None, acc=0.0, last=None)
    step_ms_max = 0.0
    state = "-"
    tele_end, tele_w = -1e9, 0.0                    # when the last RC burst ended, and the wall overlap it left behind
    from autonomy.types import DriveCommand
    for i in range(n):
        io.advance(dt)
        fr = io.read_frame()
        t = io.sim.t
        must_stop = False
        tele = next((b for b in case.get("teleop") or [] if b["t0"] <= t < b["t0"] + b["dur"]), None)
        if tele is not None:
            fr.manual = True
            must_stop = True
        for f in case["faults"]:
            if f["t0"] <= t < f["t0"] + f["dur"]:
                fr, fl = inject(f, fr, io, core, st, rng)
                must_stop |= "must_stop" in fl
        st["last_t"] = fr.t
        t0 = time.perf_counter()
        try:
            cmd = core.step(fr)
        except Exception as e:
            find("I1", f"core.step raised {type(e).__name__}: {e} @ {traceback.format_exc().strip().splitlines()[-3].strip()}", t)
            break
        ms = (time.perf_counter() - t0) * 1000
        step_ms_max = max(step_ms_max, ms)
        if ms > 250 and i > 5:
            find("I7", f"core.step took {ms:.0f} ms", t)
        vals = [cmd.v, cmd.w] + ([cmd.pwm_override] if cmd.pwm_override is not None else [])
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in vals):
            find("I2", f"non-finite command v={cmd.v} w={cmd.w} pwm={cmd.pwm_override} reason={cmd.reason}", t)
            cmd.v, cmd.w, cmd.pwm_override = 0.0, 0.0, None
        if must_stop and (abs(cmd.v) > 1e-9 or abs(cmd.w) > 1e-9 or cmd.pwm_override):
            find("I3", f"command v={cmd.v:.3f} w={cmd.w:.3f} while manual / e-stop / dead link (reason {cmd.reason})", t)
        if tele is not None:                          # the person drives: the core must output zero, the rover moves anyway
            wv = tele["w"] * (math.sin(2.0 * t) if tele["wiggle"] else 1.0)
            io.apply(DriveCommand(v=tele["v"], w=wv, reason="RC"))
        else:
            io.apply(cmd)
        s = io.sim
        w = wall_clear(io_cfg, s.x, s.y, s.yaw)
        if tele is not None:
            tele_end, tele_w = t, w
        elif w < 0.0 and (t - tele_end > 30.0 or w < min(tele_w, 0.0) - 0.02):
            find("I4", f"footprint {-w:.2f} m through a wall at ({s.x:.2f}, {s.y:.2f}) [{core.nav.node()}]", t)
        if spin["anchor"] is None or math.hypot(s.x - spin["anchor"][0], s.y - spin["anchor"][1]) > 0.5:
            spin.update(anchor=(s.x, s.y), acc=0.0, last=s.yaw)
        else:
            d = math.atan2(math.sin(s.yaw - spin["last"]), math.cos(s.yaw - spin["last"]))
            spin["acc"] += abs(d)
            spin["last"] = s.yaw
            if math.degrees(spin["acc"]) > cap + 45 and not st.get("kidnapped") and tele is None and t - tele_end > 1.0:
                find("I5", f"pivoted {math.degrees(spin['acc']):.0f} deg within 0.5 m (cap {cap:.0f}) [{core.nav.node()}]", t)
                spin["acc"] = 0.0
        state = core.mission.state
        if state == "FAULT":
            rs = core.mission.reason or ""
            if "xception" in rs or "Error" in rs or "Traceback" in rs:
                find("I6", "core caught an exception: " + rs[:300], t)
            break
        if state == "DONE":
            break
    for e in list(getattr(core, "events", []) or [])[-400:]:
        msg = e.get("msg", "") if isinstance(e, dict) else str(e)
        if ("xception" in msg or "Traceback" in msg) and "I6" not in {f["code"] for f in findings}:
            find("I6", "exception in the event log: " + msg[:300], 0.0)
    try:
        core.close()
    except Exception:
        pass
    return dict(case, findings=findings, state=state, reason=(core.mission.reason or "")[:200], t=round(io.sim.t, 1),
                step_ms_max=round(step_ms_max, 1))


GEN = 2


def _set_gen(g):
    global GEN
    GEN = int(g)


def _worker(i):
    try:
        return run_case(make_case(i, GEN))
    except Exception as e:
        return dict(make_case(i, GEN), findings=[dict(code="H", msg="harness error " + repr(e) + " " + traceback.format_exc()[-400:], t=0.0)])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cases", type=int, default=100)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument("--replay", type=int, default=None)
    ap.add_argument("--out", default="fuzz_out")
    ap.add_argument("--gen", type=int, default=2, help="1 = the first generator (same tag tour), 2 = random motion (default)")
    a = ap.parse_args()
    _set_gen(a.gen)
    os.makedirs(a.out, exist_ok=True)
    if a.replay is not None:
        c = make_case(a.replay, a.gen)
        print(json.dumps(c))
        r = run_case(c, verbose=True)
        print(json.dumps({k: v for k, v in r.items()}, indent=1, default=str))
        return
    ids = list(range(a.start, a.start + a.cases))
    rows = []
    t0 = time.time()
    with open(os.path.join(a.out, "cases.jsonl"), "w") as fh:
        if a.jobs > 1:
            from multiprocessing import Pool
            with Pool(a.jobs, initializer=_set_gen, initargs=(a.gen,)) as p:
                for r in p.imap_unordered(_worker, ids):
                    rows.append(r)
                    fh.write(json.dumps(r, default=str) + "\n")
                    fh.flush()
                    print(f"[{len(rows)}/{len(ids)} {time.time() - t0:.0f}s] case {r['i']}: {r.get('state')} "
                          f"{[f['code'] for f in r['findings']]}", flush=True)
        else:
            for i in ids:
                r = _worker(i)
                rows.append(r)
                fh.write(json.dumps(r, default=str) + "\n")
                print(f"case {i}: {r.get('state')} {[f['code'] for f in r['findings']]}", flush=True)
    groups = collections.defaultdict(list)
    for r in rows:
        for f in r["findings"]:
            import re
            sig = f["code"] + " " + re.sub(r"-?\d+(\.\d+)?", "#", " ".join(f["msg"].split()[:9]))
            if all(e[0] != r["i"] for e in groups[sig]):                 # count CASES, not ticks
                groups[sig].append((r["i"], r["stage"], r["miscal"], [x["kind"] for x in r["faults"]]))
    lines = [f"# fuzz_core: {len(rows)} cases, {sum(bool(r['findings']) for r in rows)} with findings, {time.time() - t0:.0f} s", "",
             "| signature | cases | example (case, stage, miscal, faults) |", "|---|---|---|"]
    for sig, lst in sorted(groups.items(), key=lambda kv: -len(kv[1])):
        lines.append(f"| {sig.replace('|', '/')} | {len(lst)} | {lst[0]} |")
    states = collections.Counter(r.get("state") for r in rows)
    lines += ["", "end states: " + ", ".join(f"{k} {v}" for k, v in states.most_common())]
    open(os.path.join(a.out, "summary.md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
