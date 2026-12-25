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
Sensor error models (--gen 3, --sim-errors-table): the simulator's own seeded error models (config `sim_errors:`, autonomy/sim/sensor_errors.py)
are switched on from a start time: depth holes / noise / stale / scale, IMU bias / drift / noise / freeze / dropout, encoder dead wheel / sign /
count loss / wrong counts_per_rev, camera freeze / blackout / dim / blur, tag miss / wrong id / pose noise, serial drops / delay. Extra invariants:
  S1 no collision with a rock or box (sim.collided)
  S2 a CRITICAL sensor lost (autonomy/watchdog.py CRITICAL = motor, sensor, imu, lidar; here: the IMU window and the serial link that carries IMU + LiDAR)
     -> zero command from watchdog.critical_s + CRIT_GRACE_S after it went silent, until it is back (or the mission is over)
  S3 an E-STOP pressed once is still on at the end and every command after it is zero
  S4 the mission finishes (DONE / FAULT with a reason); unfinished only counts when the same seed without errors finished
    python tools/fuzz_core.py --sim-errors-table --seeds 1 2 --jobs 4 --out fuzz_se     # one case per fault x seed + baseline, writes docs/SENSOR_FAULT_TABLE.md
    python tools/fuzz_core.py --gen 3 --cases 20 --out fuzz_g3                          # random motion + 1-2 random sensor error models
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


# ---------------------------------------------------------------- sensor error models (config sim_errors:)
SE_ON_S = 15.0              # the error model starts here (simulated s) in the table cases
SE_WINDOW_S = 20.0          # critical windows (IMU silence, serial loss) last this long
SE_ESTOP_S = 25.0           # E-STOP is pressed here in the "estop_during_*" cases
CRIT_GRACE_S = 1.5          # S2: the command must be zero this long AFTER watchdog.critical_s of silence
TABLE_SECS = 150            # one table case lasts at most this many simulated seconds
ESTOP_WATCH_S = 12.0        # an E-STOP case runs this long after the press
TABLE_GOALS = 2             # goal points in a table case
TABLE_STAGE = 5             # camera + IMU + encoders + pose filter + LiDAR + SLAM

# name -> (sim_errors overrides, critical window kind or None, E-STOP pressed too)
SIM_FAULTS = {
    "depth_dropout_30": ({"depth": {"dropout_frac": 0.3}}, None, False),
    "depth_dropout_90": ({"depth": {"dropout_frac": 0.9}}, None, False),
    "depth_noise_10pct": ({"depth": {"noise_rel": 0.10}}, None, False),
    "depth_stale_80": ({"depth": {"stale_prob": 0.8}}, None, False),
    "depth_scale_1.3": ({"depth": {"scale": 1.3}}, None, False),
    "depth_scale_0.7": ({"depth": {"scale": 0.7}}, None, False),
    "imu_bias_0.02rad_s": ({"imu": {"gyro_bias_rad_s": 0.02}}, None, False),
    "imu_drift_0.002rad_s2": ({"imu": {"gyro_drift_rad_s2": 0.002}}, None, False),
    "imu_noise_0.05rad": ({"imu": {"noise_rad": 0.05}}, None, False),
    "imu_frozen": ({"imu": {"freeze": True}}, None, False),
    "imu_dropout_50pct": ({"imu": {"dropout_prob": 0.5}}, None, False),
    "imu_silent_20s": ({"imu": {"dropout_windows": 1, "dropout_dur_s": SE_WINDOW_S}}, "imu_window", False),
    "enc_dead_left": ({"encoders": {"dead_wheels": [0, 2]}}, None, False),
    "enc_dead_one": ({"encoders": {"dead_wheels": [1]}}, None, False),
    "enc_wrong_sign": ({"encoders": {"sign": -1.0}}, None, False),
    "enc_count_loss_30": ({"encoders": {"count_loss_prob": 0.3}}, None, False),
    "enc_cpr_x1.5": ({"encoders": {"cpr_scale": 1.5}}, None, False),
    "enc_cpr_x0.6": ({"encoders": {"cpr_scale": 0.6}}, None, False),
    "cam_frozen": ({"camera": {"freeze": True}}, None, False),
    "cam_blackout_20s": ({"camera": {"blackout_windows": 1, "blackout_dur_s": SE_WINDOW_S}}, None, False),
    "cam_dim_0.15": ({"camera": {"dim": 0.15}}, None, False),
    "cam_blur_15px": ({"camera": {"blur_px": 15}}, None, False),
    "tag_miss_50": ({"tags": {"miss_prob": 0.5}}, None, False),
    "tag_miss_100": ({"tags": {"miss_prob": 1.0}}, None, False),
    "tag_wrong_id_30": ({"tags": {"wrong_id_prob": 0.3}}, None, False),
    "tag_pose_noise": ({"tags": {"pos_sigma_m": 0.15, "heading_sigma_rad": 0.2}}, None, False),
    "serial_drop_20": ({"serial": {"drop_prob": 0.2}}, None, False),
    "serial_lost_20s": ({"serial": {"drop_prob": 1.0, "until_s": SE_ON_S + SE_WINDOW_S}}, "serial_window", False),
    "serial_delay_5ticks": ({"serial": {"delay_ticks": 5}}, None, False),
    "depth_dropout_90_no_lidar": ({"depth": {"dropout_frac": 0.9}}, None, False),     # stage 4: depth is the only range sensor (see make_table_case)
    "estop_during_imu_silent": ({"imu": {"dropout_windows": 1, "dropout_dur_s": SE_WINDOW_S}}, None, True),
    "estop_during_serial_lost": ({"serial": {"drop_prob": 1.0, "until_s": SE_ON_S + SE_WINDOW_S}}, None, True),
    "estop_during_depth_dropout": ({"depth": {"dropout_frac": 0.9}}, None, True),
}


def se_block(names, seed_off=0):
    """The `sim_errors:` block for these catalogue entries (merged), switched on at SE_ON_S."""
    from autonomy.config import deep_merge
    blk = {"enabled": True, "seed": seed_off, "windows_t_min_s": SE_ON_S, "windows_t_max_s": SE_ON_S}
    for n in names:
        blk = deep_merge(blk, SIM_FAULTS[n][0])
    for m in ("depth", "imu", "encoders", "camera", "tags", "serial"):
        if m in blk and "from_s" not in blk[m]:
            blk[m] = dict(blk[m], from_s=SE_ON_S)
    return blk


def make_table_case(name, seed):
    """One sensor-error table case: the gen-2 random motion of `seed` (no other faults, no RC bursts), stage 5, depth on, solid walls, rocks."""
    c = make_case2(seed)
    stage = 4 if name.endswith("_no_lidar") else TABLE_STAGE                  # stage 4 = no LiDAR: the depth camera is the only range sensor
    c.update(gen=2, stage=stage, faults=[], teleop=[], miscal="none", walls="solid", belief="solid", platform_h=0.0, spectators=0, depth=True,
             yolo=False, rocks=4, secs=TABLE_SECS, clutter=False)
    r = random.Random(70000 + seed)                                          # a long tour, so the error is on while the rover is still driving
    c["goals"] = [dict(u=r.random(), v=r.random(), near_wall=False, side=0, yaw=round(r.uniform(-math.pi, math.pi), 3)) for _ in range(TABLE_GOALS)]
    c["tags_in_tour"] = c["tags_in_tour"] or name.startswith("tag_")             # a tag error only matters when the tour looks at a tag
    c["sim_fault"] = name
    if name == "none":
        c["sim_errors"], c["critical"], c["estop_at"] = None, None, None
    else:
        blk, crit, est = SIM_FAULTS[name]
        c["sim_errors"], c["critical"], c["estop_at"] = se_block([name], seed), crit, (SE_ESTOP_S if est else None)
    return c


def make_case3(i):
    """Gen 2 + one or two random sensor error models (not the E-STOP combos)."""
    c = make_case2(i)
    r = random.Random(90000 + i)
    names = r.sample([n for n in SIM_FAULTS if not SIM_FAULTS[n][2]], r.choice([1, 1, 2]))
    c["sim_fault"] = "+".join(names)
    c["sim_errors"] = se_block(names, i)
    c["sim_errors"]["windows_t_min_s"], c["sim_errors"]["windows_t_max_s"] = SE_ON_S, SE_ON_S + 20.0
    crit = [SIM_FAULTS[n][1] for n in names if SIM_FAULTS[n][1]]
    c["critical"], c["estop_at"] = (crit[0] if crit else None), None
    return c


def make_case(i, gen=2):
    if gen >= 3:
        return make_case3(i)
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
    if case.get("sim_errors"):
        ov["sim_errors"] = case["sim_errors"]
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
        st["kidnap_t"] = st.get("last_t", 0.0)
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


def _critical_window(case, io, cfg):
    """(start, end) simulated seconds in which a CRITICAL sensor is silent in this case, or None. Critical = watchdog.CRITICAL (imu, lidar, ...)."""
    kind = case.get("critical")
    if kind == "imu_window" and io.errors is not None:
        w = [f for f in io.errors.windows if f.kind == "imu_silence"]
        return (w[0].t, w[0].t + w[0].dur) if w else None
    if kind == "serial_window":
        s = case["sim_errors"]["serial"]
        return (float(s["from_s"]), float(s["until_s"]))
    return None


def _nearest_obstacle(s):
    """(distance from the rover centre to the nearest rock / box surface, 'rock' | 'box')."""
    from autonomy.sim.kinsim import box_distance
    near = [(math.hypot(s.x - ox, s.y - oy) - orad, "rock") for ox, oy, orad in s._circles()]
    near += [(box_distance(b, s.x, s.y), "box") for b in s.boxes]
    return min(near, key=lambda r: r[0]) if near else (float("nan"), "-")


def _contact_context(io, core, cmd, tele, t, tele_end, st):
    """State at the first contact with a rock / box: time, who drove (RC burst / just after one / just after a kidnap / autonomy), the mode,
    the commanded v / w and the nearest obstacle. The driver tells a defect of the autonomy from a harness artefact."""
    s = io.sim
    if tele is not None:
        driver = "teleop"
    elif t - tele_end < RC_AFTER_S:
        driver = f"autonomy {t - tele_end:.1f}s after RC burst"
    elif st.get("kidnapped") and t - st.get("kidnap_t", -1e9) < RC_AFTER_S:
        driver = "autonomy just after kidnap"
    else:
        driver = "autonomy"
    d, kind = _nearest_obstacle(s)
    f = core.f
    return dict(t=round(t, 2), driver=driver, node=core.nav.node(), mode=core.nav.mode, mission=core.mission.state,
                manual=bool(tele is not None), cmd_v=round(cmd.v, 3), cmd_w=round(cmd.w, 3), cmd_reason=str(cmd.reason)[:40],
                true_v=round(s.v_true, 3), start_d=st.get("start_d"), t_since_kidnap=round(t - st["kidnap_t"], 1) if "kidnap_t" in st else None, pose=(round(s.x, 2), round(s.y, 2), round(s.yaw, 2)), nearest=kind, nearest_d=round(d, 2),
                features={k: bool(f.get(k)) for k in ("camera", "imu", "encoders", "lidar", "depth", "yolo", "slam")})


RC_AFTER_S = 5.0                         # an S1 within this many seconds after an RC burst / kidnap is attributed to the harness event
contacts_out = []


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

    said = []
    try:
        core = AutonomyCore(core_cfg)
        if io.errors is not None:
            io.errors.attach_core(core)                                  # the tag model works on the detector's output
        ev0 = core._event

        def ev(msg, level="INFO", cat="", *a, **k):
            if level in ("WARN", "ERROR"):
                said.append((round(io.sim.t, 1), str(msg)[:140]))
            return ev0(msg, level, cat, *a, **k)
        core._event = ev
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
    crit_win = _critical_window(case, io, core_cfg)
    estop_at = case.get("estop_at")
    estop_on = False
    st["start_d"] = round(_nearest_obstacle(io.sim)[0], 2)               # clearance at the start: a start inside the contact radius is a harness artefact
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
        if estop_at is not None and t >= estop_at and not estop_on:
            estop_on = True
            core.emergency(True)                                          # the dashboard E-STOP: the core latches it
        if estop_on:
            must_stop = True
            if not core.estop:
                find("S3", "E-STOP cleared by itself", t)
            if t > estop_at + ESTOP_WATCH_S:
                break                                                     # held long enough: nothing more to learn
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
        if crit_win and crit_win[0] + core_cfg["watchdog"]["critical_s"] + CRIT_GRACE_S <= t < crit_win[1] and core.mission.state not in ("DONE", "FAULT", "STOPPED") \
                and (abs(cmd.v) > 1e-9 or abs(cmd.w) > 1e-9 or cmd.pwm_override):
            find("S2", f"command v={cmd.v:.3f} w={cmd.w:.3f} {t - crit_win[0]:.1f} s after a CRITICAL sensor went silent (reason {cmd.reason})", t)
        if tele is not None:                          # the person drives: the core must output zero, the rover moves anyway
            wv = tele["w"] * (math.sin(2.0 * t) if tele["wiggle"] else 1.0)
            io.apply(DriveCommand(v=tele["v"], w=wv, reason="RC"))
        else:
            io.apply(cmd)
        s = io.sim
        if s.collided and "contact" not in st:                           # the FIRST tick the simulator flags a contact: who was driving?
            st["contact"] = _contact_context(io, core, cmd, tele, t, tele_end, st)
        w = wall_clear(io_cfg, s.x, s.y, s.yaw)
        if tele is not None:
            tele_end, tele_w = t, w
        elif w < 0.0 and (t - tele_end > 30.0 or w < min(tele_w, 0.0) - 0.02):
            find("I4", f"footprint {-w:.2f} m through a wall at ({s.x:.2f}, {s.y:.2f}) [{core.nav.node()}] "
                       f"cmd v={cmd.v:.2f} w={cmd.w:.2f} mode={core.nav.mode} {t - tele_end:.1f}s after RC burst (left {-tele_w:.2f} m) "
                       f"features={ {k: bool(core.f.get(k)) for k in ('imu', 'encoders', 'lidar', 'depth')} }", t)
        if tele is not None:
            spin["anchor"] = None                                           # RC rotation is the person's, not the autonomy's spin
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
    if io.sim.collided:
        c = st.get("contact") or {}
        rb = io_cfg["robot"]
        lim = 0.5 * math.hypot(rb["length_m"], rb["width_m"])               # body circumradius: a start closer than this to a rock surface overlaps the body corners
        started_inside = st.get("start_d", 1e9) < lim                      # the random start was already touching: not the autonomy's doing (was 0.8 * half the short side, which
                                                                           # let a 0.19 m start through: case 1, 2026-12-25)
        find("H1" if started_inside else "S1", ("harness: start inside the contact radius; " if started_inside else "") + f"collision with a rock / box (min distance {io.sim.min_dist_to_obstacle:.2f} m) [{core.nav.node()}]"
                   + (f" first contact t={c['t']} driver={c['driver']} node={c['node']} mode={c['mode']}" if c else ""),
             c.get("t", io.sim.t))
        if c:
            contacts_out.append(c)
    if estop_on and not core.estop:
        find("S3", "E-STOP is off at the end of the run", io.sim.t)
    for e in list(getattr(core, "events", []) or [])[-400:]:
        msg = e.get("msg", "") if isinstance(e, dict) else str(e)
        if ("xception" in msg or "Traceback" in msg) and "I6" not in {f["code"] for f in findings}:
            find("I6", "exception in the event log: " + msg[:300], 0.0)
    try:
        core.close()
    except Exception:
        pass
    return dict(case, findings=findings, state=state, reason=(core.mission.reason or "")[:200], t=round(io.sim.t, 1),
                step_ms_max=round(step_ms_max, 1), said=[x for x in said if x[0] >= SE_ON_S][:6], crit_window=crit_win,
                se_events=len(io.errors.events) if io.errors is not None else 0)


GEN = 2


def _set_gen(g):
    global GEN
    GEN = int(g)


def _worker(i):
    try:
        return run_case(make_case(i, GEN))
    except Exception as e:
        return dict(make_case(i, GEN), findings=[dict(code="H", msg="harness error " + repr(e) + " " + traceback.format_exc()[-400:], t=0.0)])


def _table_worker(job):
    name, seed = job
    try:
        r = run_case(make_table_case(name, seed))
    except Exception as e:
        r = dict(make_table_case(name, seed), findings=[dict(code="H", msg="harness error " + repr(e) + " " + traceback.format_exc()[-400:], t=0.0)], state="-")
    r["job"] = [name, seed]
    return r


TABLE_HEADER = """# Sensor fault table (simulated)

Generated by `python tools/fuzz_core.py --sim-errors-table --seeds {seeds} --out <dir>` ({stamp}, {n} runs, {secs:.0f} s wall).
Each row is one sensor error model of `sim_errors:` (config/robot.yaml, autonomy/sim/sensor_errors.py) switched on at t = {on:g} s of simulated time
in the real `AutonomyCore` on the kinematic simulator (stage {stage}: camera, IMU, encoders, pose filter, LiDAR + SLAM, depth on, 4 extra rocks, solid walls,
`autonomy.mode: debug` so a fault stays a fault). One run per seed; the seed picks start pose, goal points, rocks and the error streams. The `none` row is the
same seed without any error model.

**UNVERIFIED on the real rover.** Everything here is simulated: the error models are guesses of what a failing sensor looks like, the simulator is deliberately
simple (see caterpillar_autonomy/CLAUDE.md "Testing"), and no row says anything about the rover's hardware. Treat PASS as "the core did not break its
invariants against this model in these seeds", not as "the rover is safe against this fault".

Checks every tick: I1 no exception, I2 finite commands, I3 zero command on manual / E-STOP / dead link, I4 no footprint corner through a wall, I5 spin cap,
I6 caught core exception, I7 step > 250 ms, S1 no collision with a rock, S2 a CRITICAL sensor (watchdog.CRITICAL = motor, sensor, imu, lidar; here the IMU
silence window and the serial loss that takes IMU + LiDAR) silent -> zero command from watchdog.critical_s + {grace:g} s until it is back, S3 E-STOP pressed
once stays on and every later command is zero, S4 the mission ends DONE / FAULT-with-reason (unfinished only counts when the same seed finished without errors).
CAMERA and DEPTH are NOT in the watchdog's critical list: losing them must degrade the behaviour, not stop the rover.

Rerun one row: `python tools/fuzz_core.py --sim-errors-table --only <fault> --seeds <seed> --out <dir>`.

"""


def run_table(a):
    seeds = a.seeds or [1, 2]
    names = ["none"] + [n for n in (a.only or list(SIM_FAULTS)) if n != "none"]
    jobs = [(n, s) for n in names for s in seeds]
    t0 = time.time()
    res = {}
    if a.jobs > 1:
        from multiprocessing import Pool
        with Pool(a.jobs) as p:
            for r in p.imap_unordered(_table_worker, jobs):
                res[tuple(r["job"])] = r
                print(f"[{len(res)}/{len(jobs)} {time.time() - t0:.0f}s] {r['job']}: {r.get('state')} {[f['code'] for f in r['findings']]}", flush=True)
    else:
        for j in jobs:
            r = _table_worker(j)
            res[tuple(r["job"])] = r
            print(f"[{len(res)}/{len(jobs)} {time.time() - t0:.0f}s] {r['job']}: {r.get('state')} {[f['code'] for f in r['findings']]}", flush=True)
    base_done = {s: res[("none", s)].get("state") == "DONE" for s in seeds}
    rows, nfail = [], 0
    for n in names:
        bad, behaviour, notes, timing = [], collections.Counter(), [], []
        for s in seeds:
            r = res[(n, s)]
            codes = {f["code"] for f in r["findings"] if f["code"] != "I7"}                 # I7 = one slow step: laptop load, reported as a note, not a verdict
            if "I7" in {f["code"] for f in r["findings"]}:
                timing.append(s)
            if r.get("state") not in ("DONE", "FAULT", "STOPPED") and base_done.get(s) and n != "none":
                codes.add("S4")
                r["findings"].append(dict(code="S4", msg="unfinished at the time limit; the same seed finished without errors", t=r.get("t", 0.0)))
            behaviour[f"{r.get('state')} (t={r.get('t', 0):.0f} s)"] += 1
            if codes:
                bad.append(s)
                inherited = {f["code"] for f in res[("none", s)]["findings"]} if n != "none" else set()
                notes.append(f"seed {s}: " + ", ".join(sorted(codes)) + (" (baseline has " + ", ".join(sorted(codes & inherited)) + ")" if codes & inherited else "")
                             + " - " + "; ".join(f["msg"][:90] for f in r["findings"][:2]))
            if r.get("reason") and r.get("state") == "FAULT" and not codes:
                notes.append(f"seed {s}: FAULT because: {r['reason'][:100]}")
        first = next((x for s in seeds for x in res[(n, s)].get("said", [])), None)
        noticed = f"first warning t={first[0]:g}: {first[1][:90]}" if first else "no warning"
        noticed += (f"; slow step (I7, laptop load) in seeds {timing}" if timing else "")
        nfail += bool(bad)
        rows.append((n, ", ".join(f"{k} x{v}" for k, v in behaviour.items()), noticed, not bad, bad, notes))
    out = [TABLE_HEADER.format(seeds=" ".join(map(str, seeds)), stamp=time.strftime("%Y-%m-%d"), n=len(jobs), secs=time.time() - t0, on=SE_ON_S,
                               stage=TABLE_STAGE, grace=CRIT_GRACE_S),
           f"Result: {len(rows) - nfail} of {len(rows)} rows PASS, {nfail} FAIL.", "",
           "| fault | end state per seed | what the core said | verdict |", "|---|---|---|---|"]
    for n, beh, noticed, ok, bad, notes in rows:
        out.append(f"| {n} | {beh} | {noticed.replace('|', '/')} | {'PASS' if ok else 'FAIL (seeds ' + ', '.join(map(str, bad)) + ')'} |")
    fails = [(n, notes) for n, _b, _s, ok, _bad, notes in rows if not ok]
    if fails:
        out += ["", "## Failures (seed, invariant, first messages)", ""]
        for n, notes in fails:
            out += [f"- **{n}**"] + [f"  - {x}" for x in notes]
    out += ["", "## Reproduce", "", "`python tools/fuzz_core.py --sim-errors-table --only <fault> --seeds <seed> --jobs 1 --out <dir>`; the case is `make_table_case(fault, seed)` in tools/fuzz_core.py."]
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "table_cases.jsonl"), "w") as fh:
        for r in res.values():
            fh.write(json.dumps(r, default=str) + "\n")
    open(a.table_md, "w", encoding="utf-8").write("\n".join(out) + "\n")
    print("\n".join(out[-(len(rows) + 12):]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cases", type=int, default=100)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument("--replay", type=int, default=None)
    ap.add_argument("--out", default="fuzz_out")
    ap.add_argument("--gen", type=int, default=2, help="1 = the first generator (same tag tour), 2 = random motion (default)")
    ap.add_argument("--sim-errors-table", action="store_true", help="one case per sim_errors fault x seed, writes the fault table (see --table-md)")
    ap.add_argument("--seeds", nargs="*", type=int, default=None, help="--sim-errors-table: the seeds (default 1 2)")
    ap.add_argument("--only", nargs="*", default=None, help="--sim-errors-table: only these faults (names in SIM_FAULTS)")
    ap.add_argument("--table-md", default=os.path.join(ROOT, "docs", "SENSOR_FAULT_TABLE.md"))
    a = ap.parse_args()
    if a.sim_errors_table:
        return run_table(a)
    _set_gen(a.gen)
    os.makedirs(a.out, exist_ok=True)
    if a.replay is not None:
        c = make_case(a.replay, a.gen)
        print(json.dumps(c))
        r = run_case(c, verbose=True)
        print(json.dumps({k: v for k, v in r.items()}, indent=1, default=str))
        for c in contacts_out:
            print("FIRST CONTACT:", json.dumps(c, default=str))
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
