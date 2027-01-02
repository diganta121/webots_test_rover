"""App: owns config, IO adapter, core, logger, self-test, pattern test, auto-tuner and dashboard.
The same object runs the Webots controller, the real rover (main_real.py) and the kinematic simulator (main_sim.py)."""
import collections
import copy
import math
import os
import sys
import threading
import time

import numpy as np
import yaml

from .config import ROOT, deep_merge, load_config, user_config_dir
from .core import AutonomyCore
from .tagcal import tagcal_cfg, write_arena
from .world import WorldMap
from .ai import control as aictl
from .linetap import LineTap
from .logger import RunLogger, SeriesBuffer
from .mathutil import Pose2D, clamp, wrap
from .types import DriveCommand
from .mixer import mix as mix_pwm, sim_hw
from .mission import default_plan, normalize_plan, validate_plan
from .navigator import RECOVERY_OPTIONS

CONTROL_HZ_CHOICES = [20, 50, 100, 200]
CMD_HZ_CHOICES = [20, 50]


class RateBoost:
    """Windows: 1 ms timer resolution and a high process priority for the control loop (guarded: every failure is ignored).
    Elsewhere it does nothing."""

    def __init__(self, enabled=True):
        self.on, self.notes = False, []
        if not (enabled and sys.platform.startswith("win")):
            return
        try:
            import ctypes
            ctypes.windll.winmm.timeBeginPeriod(1)
            self.on = True
            self.notes.append("timer 1 ms")
        except Exception as e:
            self.notes.append(f"timer: {e!r}")
        try:
            import psutil
            psutil.Process().nice(psutil.HIGH_PRIORITY_CLASS)
            self.notes.append("priority HIGH (psutil)")
        except Exception:
            try:
                import ctypes
                k = ctypes.windll.kernel32
                if k.SetPriorityClass(k.GetCurrentProcess(), 0x00000080):
                    self.notes.append("priority HIGH (ctypes)")
            except Exception as e:
                self.notes.append(f"priority: {e!r}")

    def release(self):
        if self.on:
            try:
                import ctypes
                ctypes.windll.winmm.timeEndPeriod(1)
            except Exception:
                pass
            self.on = False

# Live sliders: (path, label, group, min, max, step, hint, profiles)
PARAMS = [
    ("robot.v_max_mps", "Speed limit (m/s)", "Driving", 0.02, 0.3, 0.01, "Top speed the safety layer lets through. Below the motors' smallest PWM, use the pulse pause to go slower.", "hardware"),
    ("search.turn_pwm", "Search turn PWM (0 = auto)", "Turning", 0, 255, 5, "Raw PWM for pivot turns while searching. Raise until the rover reliably turns. The auto-tuner can find it.", "hardware"),
    ("hardware.pwm_min", "Minimum PWM that moves the rover", "Turning", 0, 200, 5, "Any non-zero command is lifted to at least this.", "hardware"),
    ("hardware.pulse_on_s", "Motor pulse on time (s)", "Turning", 0.0, 0.5, 0.02, "Motors on this long, then off. 0 = continuous.", "hardware"),
    ("hardware.pulse_off_s", "Motor pulse pause (s)", "Turning", 0.0, 0.5, 0.02, "Pause between two pulses. Longer = slower.", "hardware"),
    ("hardware.turn_tune.target_rad_s", "Turn rate to hold (rad/s)", "Turning", 0.1, 0.8, 0.05, "Pulse length, then PWM, are adjusted until the IMU measures this.", "hardware"),
    ("hardware.turn_tune.duty_min", "Shortest pulse share", "Turning", 0.1, 1.0, 0.05, "On time / period when turning too fast.", "hardware"),
    ("hardware.turn_tune.duty_max", "Longest pulse share (1 = continuous)", "Turning", 0.2, 1.0, 0.05, "On time / period when turning too slowly.", "hardware"),
    ("hardware.turn_tune.duty_step", "Pulse share step", "Turning", 0.02, 0.3, 0.02, "Change per adjustment.", "hardware"),
    ("hardware.turn_tune.pwm_step", "PWM step", "Turning", 2, 30, 1, "Used once the pulse share is at its limit.", "hardware"),
    ("hardware.turn_tune.window_s", "Turn rate measured over (s)", "Turning", 0.4, 3.0, 0.1, "One adjustment per window.", "hardware"),
    ("search.turn_stall_timeout_s", "Turn given up after no rotation for (s)", "Turning", 0.0, 15.0, 0.5, "0 = give up on the clock.", "both"),
    ("mission.zones.limits.start_survey.turn_deg", "Survey turn at the start (deg)", "Start", 180, 540, 10, "Tags and scans are collected over this turn.", "both"),
    ("mission.zones.limits.start_survey.room_m", "Room needed to turn (m)", "Start", 0.2, 0.8, 0.05, "Nearer than this: move straight forward or back first.", "both"),
    ("mission.zones.limits.start_survey.spots", "Spots to try for a position", "Start", 1, 5, 1, "", "both"),
    ("mission.zones.limits.start_survey.move_m", "Move to the next spot (m)", "Start", 0.2, 1.5, 0.1, "", "both"),
    ("mission.zones.limits.start_survey.reverse_start_m", "Reverse towards a target behind (m)", "Start", 0.0, 0.5, 0.05, "The safety reverse limit still applies.", "both"),
    ("approach.w_min_rad_s", "Smallest steering rate (rad/s)", "Turning", 0.05, 0.6, 0.01, "Floor for steering while approaching.", "both"),
    ("search.sweep_rate_rad_s", "Search sweep speed (rad/s)", "Search", 0.1, 1.5, 0.05, "Continuous one-direction sweep. Also capped by the camera frame rate.", "both"),
    ("search.aim_rate_rad_s", "Turn-to-hint speed (rad/s)", "Search", 0.1, 1.5, 0.05, "Turn toward where the map says the tag is.", "both"),
    ("search.min_frames_in_view", "Frames the tag must stay in view", "Search", 1, 10, 1, "Higher = slower but safer sweep (motion blur, low fps).", "both"),
    ("search.look_s", "Look pause (s)", "Search", 0.0, 2.0, 0.05, "Pause after aiming / retracing before sweeping.", "both"),
    ("search.recover_step_m", "Recovery move (m)", "Search", 0.1, 2.0, 0.1, "Move this far before looking again when a full look-around fails.", "both"),
    ("search.max_recoveries", "Give up after N recoveries (0 = never)", "Search", 0, 40, 1, "", "both"),
    ("approach.v_max_mps", "Max approach speed (m/s)", "Driving", 0.05, 0.5, 0.01, "", "both"),
    ("approach.decel_mps2", "Planned slow-down (m/s^2)", "Driving", 0.05, 1.0, 0.05, "Trapezoid braking curve into the standoff point.", "both"),
    ("approach.k_w", "Steering P", "Driving", 0.3, 3.0, 0.1, "", "both"),
    ("approach.kd_w", "Steering D (yaw-rate damping)", "Driving", 0.0, 1.0, 0.05, "Needs the IMU. The auto-tuner can set it.", "both"),
    ("approach.ki_w", "Steering I", "Driving", 0.0, 0.5, 0.01, "Removes a steady sideways bias. Keep small.", "both"),
    ("approach.turn_only_deg", "Turn on the spot above (deg)", "Driving", 10, 90, 5, "", "both"),
    ("safety.accel_mps2", "Ramp up (m/s^2)", "Ramps", 0.1, 3.0, 0.1, "Steep trapezoid: higher = snappier.", "both"),
    ("safety.decel_ramp_mps2", "Ramp down (m/s^2)", "Ramps", 0.1, 4.0, 0.1, "", "both"),
    ("safety.alpha_rad_s2", "Turn ramp up (rad/s^2)", "Ramps", 0.2, 8.0, 0.2, "", "both"),
    ("hardware.ramp_up_pwm_s", "Wheel PWM ramp up (PWM/s)", "Ramps", 100, 3000, 50, "Wheel-level trapezoid inside the motor sender.", "hardware"),
    ("hardware.ramp_down_pwm_s", "Wheel PWM ramp down (PWM/s)", "Ramps", 100, 5000, 50, "", "hardware"),
    ("imu.slip_ratio_low", "Slip alarm below ratio", "IMU / slip", 0.2, 0.95, 0.05, "Measured / expected speed gain under this = slipping.", "both"),
    ("imu.slip_slowdown_per_s", "Slow-down while slipping (/s)", "IMU / slip", 0.0, 0.5, 0.01, "How fast the speed scale drops while slipping.", "both"),
    ("imu.min_speed_scale", "Lowest speed scale", "IMU / slip", 0.3, 1.0, 0.05, "Never slow down below this fraction.", "both"),
    ("imu.yaw_drift_deg_per_min", "IMU yaw drift (deg/min)", "IMU / slip", 0.0, 10.0, 0.1, "No magnetometer: how fast the filter distrusts the IMU heading.", "both"),
    ("slam.min_score", "Scan-match acceptance score", "SLAM", 0.2, 0.9, 0.01, "", "both"),
    ("slam.range_w0_m", "Range weighting (m)", "SLAM", 0.5, 8.0, 0.1, "Points beyond this count much less.", "both"),
    ("hardware.full_pwm_speed_mps", "Speed at PWM 255 (m/s)", "Calibration", 0.05, 1.0, 0.01, "Measure with a tape and stopwatch.", "hardware"),
    ("robot.track_width_m", "Track width (m)", "Calibration", 0.1, 1.0, 0.01, "Effective, on sand: affects turning.", "both"),
    ("mission.arrival_tol_m", "Arrival tolerance (m)", "Mission", 0.03, 0.5, 0.01, "", "both"),
    ("mission.heading_tol_deg", "Heading tolerance (deg)", "Mission", 1, 20, 1, "", "both"),
    ("search.spin_cap_deg", "Max turning on one spot (deg, hard limit)", "Search", 180, 720, 30, "Pivots dig the tracks into sand: above this the rover only arcs and then moves to a new spot.", "both"),
    ("approach.turn_exit_frac", "Stop pivoting below (x turn-on-spot angle)", "Driving", 0.3, 0.95, 0.05, "Hysteresis: pivot starts above the turn-on-the-spot angle and stops below this fraction of it.", "both"),
    ("camera.yaw_deg", "Camera yaw on the robot (deg)", "Calibration", -15, 15, 0.1, "Set by the 'Camera yaw offset' self-test.", "both"),
    ("camera.hfov_rad", "Camera horizontal field of view (rad)", "Calibration", 0.5, 2.0, 0.005, "For quick tries: tag distances and visual odometry follow at once (not with a calibration file). The 'Camera focal length' self-test measures it.", "both"),
    ("camera.z_m", "Camera height above the floor (m)", "Calibration", 0.05, 0.8, 0.005, "Sets the scale of visual odometry and of the ground grid in the camera overlay.", "both"),
    ("camera.pitch_deg", "Camera pitch, + = down (deg)", "Calibration", -30, 40, 0.5, "Match the ground grid in the camera overlay to tape marks on the floor.", "both"),
    ("vision.tag_size_m", "Printed tag size, black square (m)", "Calibration", 0.05, 0.6, 0.001, "MEASURE it with a ruler. Do not use it to correct distances (that is the field of view).", "both"),
    ("camera.latency_s", "Camera latency (s)", "Calibration", 0.0, 0.4, 0.005, "Set by the auto-tuner 'latency' run.", "both"),
    ("camera.exposure", "Camera exposure (0 = automatic; -4 long ... -9 short)", "Speed", -9, 0, 1, "A fixed short exposure keeps a webcam at 30 fps in dim light and stops motion blur (darker image: add light). Live.", "hardware"),
    ("hardware.trim_right", "Right side PWM trim", "Calibration", 0.7, 1.3, 0.01, "Set by the auto-tuner 'straight' run so straight is straight.", "hardware"),
    ("cmd_model.v_gain", "Command model speed gain", "Calibration", 0.2, 1.5, 0.01, "Real / commanded speed. Auto-tuner 'cmd_model'.", "both"),
    ("cmd_model.w_gain", "Command model turn gain", "Calibration", 0.2, 1.5, 0.01, "Real / commanded turn rate. Auto-tuner 'cmd_model'.", "both"),
    ("lidar.occ_thresh", "Map: evidence for an obstacle cell", "SLAM", 0.3, 4.0, 0.1, "Higher = more hits needed (fewer ghost walls from drift).", "both"),
    ("lidar.map_max_std_m", "Map only while pose std below (m)", "SLAM", 0.1, 2.0, 0.05, "", "both"),
    ("vision.quad_decimate", "Tag detector decimation", "Speed", 1.0, 4.0, 0.5, "2 at 720p: about 3x faster; the wanted tag is re-checked at full resolution near where it was seen.", "both"),
    ("vision.full_every_n", "Full-frame tag search every N frames (tracking)", "Speed", 1, 15, 1, "While a tag is being tracked only a crop around it is searched; the whole frame is searched every N-th frame.", "both"),
    ("vision.budget_ms", "Vision time budget per frame (ms, 0 = off)", "Speed", 0, 100, 1, "Above it the worker skips visual odometry on every 2nd frame until it fits (logged).", "both"),
    ("search.pivot_stall_s", "Pivot stall abort (s, 0 = off)", "Search", 0, 10, 0.5, "A pivot without rotation for this long counts the spot's turn budget as used and the rover moves on.", "both"),
    ("search.max_time_s", "Search time budget (s, 0 = unlimited)", "Search", 0, 600, 5, "Total search time before 'not found'.", "both"),
    ("yolo.every_s", "Rock / crater model: one image per (s)", "Vision models", 0.05, 3.0, 0.05, "Rate limit of the first model (yolo.model). Each model has its own.", "both"),
    ("yolo.models.pothole.conf", "Pothole model confidence", "Vision models", 0.1, 0.95, 0.05, "A pothole above this becomes a crater on the map and in the safety corridor.", "both"),
    ("yolo.models.pothole.every_s", "Pothole model: one image per (s)", "Vision models", 0.05, 3.0, 0.05, "Rate limit (own thread). The CPU needs ~30-50 ms per image.", "both"),
    ("yolo.models.objects.conf", "Object model (COCO) confidence", "Vision models", 0.1, 0.95, 0.05, "People and unknown things in the path become obstacles; everything gets a label.", "both"),
    ("yolo.models.objects.every_s", "Object model: one image per (s)", "Vision models", 0.05, 3.0, 0.05, "Rate limit (own thread).", "both"),
    ("yolo.dynamic_ttl_s", "Forget people / moving things after (s)", "Vision models", 1, 30, 1, "How long a person stays on the obstacle map after the last sighting.", "both"),
    ("lidar.field.cost_gain", "Potential field: path clearance cost", "Planner", 0.0, 20.0, 0.5, "A* step cost = 1 + this * normalised repulsive potential: larger = paths keep more distance from obstacles (0 = shortest path).", "both"),
    ("lidar.field.rho0_m", "Potential field: influence distance (m)", "Planner", 0.1, 1.5, 0.05, "How far beyond the forbidden zone an obstacle still repels.", "both"),
    ("lidar.field.eta", "Potential field: repulsive gain", "Planner", 0.1, 10.0, 0.1, "Shape of the field (the A* cost is normalised, the dashboard colours are too).", "both"),
    ("lidar.field.apf_gain", "Potential field: steering repulsion", "Planner", 0.0, 3.0, 0.1, "Weight of the push away from the nearest obstacle in the path follower's heading. 0 = pure pursuit (default: above 0 it slowed the cluttered-arena test).", "both"),
    ("lidar.field.apf_max_deg", "Potential field: max heading change (deg)", "Planner", 0, 90, 5, "The repulsion never turns the heading by more than this.", "both"),
    ("ekf.noise_scale.ukf", "UKF process-noise scale", "Pose filter", 0.2, 4.0, 0.05, "Multiplier of the process noise of this filter. The tag calibration (Vision tab > Pose filters) suggests it.", "both"),
    ("ekf.noise_scale.ekf", "EKF process-noise scale", "Pose filter", 0.2, 4.0, 0.05, "", "both"),
    ("vision.pass_nthreads", "Tag multi-pass: threads inside each pass", "Speed", 1, 4, 1, "Used when the passes run in parallel (tag detector: all passes). Applies at the next detector rebuild.", "both"),
]
TOGGLES = [
    ("hardware.swap_sides", "Swap left/right", "hardware"),
    ("hardware.invert_left", "Invert left side", "hardware"),
    ("hardware.invert_right", "Invert right side", "hardware"),
    ("hardware.invert_turn", "Invert steering only", "hardware"),
    ("hardware.invert_forward", "Invert forward/backward only", "hardware"),
    ("hardware.turn_tune.enabled", "Adjust motor pulses and PWM to the measured turn rate", "hardware"),
    ("camera.rotate_180", "Camera upside down (rotate 180)", "both"),
    ("camera.flip_h", "Camera mirror left/right", "both"),
    ("camera.flip_v", "Camera flip top/bottom", "both"),
    ("lidar.mirror", "LiDAR angles run clockwise", "both"),
    ("ekf.tag_guard.enabled", "Tags correct the position but never throw it (edge tags count less; UNVERIFIED)", "both"),
    ("vo.use_for_odometry", "Use visual odometry for driving", "both"),
    ("slam.loop_closure", "SLAM loop closure", "both"),
    ("yolo.avoid_craters", "Avoid craters", "both"),
    ("search.retrace", "Retrace path when the tag is lost", "both"),
    ("search.explore", "Search: vantage point / open space / explore after a failed look-around", "both"),
    ("search.vantage_from_layout", "Search: also trust LAYOUT tag positions for vantage points", "both"),
    ("vision.roi_tracking", "Tag detector: full-resolution re-check near the last sighting", "both"),
    ("vo.visual_gyro", "Camera gyro (turn rate from the camera when there is no IMU)", "both"),
    ("vision.pass_mode", "Tag detector: ALL preprocessing passes on every frame, in parallel (off = extra passes only after a miss)", "both"),
    ("yolo.rocks_enabled", "YOLO model: rocks / craters (your weights)", "both"),
    ("yolo.models.pothole.enabled", "YOLO model: potholes -> craters", "both"),
    ("yolo.models.objects.enabled", "YOLO model: objects (COCO): people / unknown in the path = obstacles, labels", "both"),
    ("autonomy.mode", "COMPETITION mode: recover and carry on, never stop for a human (off = DEBUG: fault and wait)", "both"),
    ("lidar.map_mode", "Map for planning: POTENTIAL FIELD (off = the old binary inflated map)", "both"),
    ("plausibility.lidar_walls", "Pose check: compare LiDAR with the arena walls", "both"),
]
# settings of a block only some bots have: no slider where the block is absent (moving one would half switch the thing on)
ONLY_WHERE_SET = ("hardware.turn_tune.", "mission.zones.limits.start_survey.")
FEATURES = ["camera", "imu", "encoders", "ekf", "lidar", "mechanism", "slam", "depth", "yolo", "vo", "stvl"]
FEATURE_PATH = {"slam": "slam.enabled", "depth": "depth.enabled", "yolo": "yolo.enabled", "vo": "vo.enabled", "stvl": "stvl.enabled"}
STAGE_NAMES = ["0 bench only (no motion)", "1 camera", "2 + IMU", "3 + encoders", "4 + pose filter", "5 + LiDAR + SLAM", "6 + mechanism & cycles"]


def get_path(cfg, path, default=None):
    cur = cfg
    for k in path.split("."):
        if not isinstance(cur, dict) or k not in cur:
            return default
        cur = cur[k]
    return cur


def set_path(cfg, path, value):
    cur = cfg
    ks = path.split(".")
    for k in ks[:-1]:
        cur = cur.setdefault(k, {})
    cur[ks[-1]] = value


FLEX_TYPE = ("mission.roles.", "camera.source", "hardware.camera_index", "hardware.motor_port", "hardware.lidar_port",
             "hardware.mechanism_port", "mission.tour")      # may hold a number OR a text (tag id / "p:point", camera index / path, port)
NULL_LIST_OK = ("imu.mount_matrix", "world.learned.box")     # default null, a list once set (IMU mount calibration; learned-map extent)


def check_value(cfg, path, value):
    """Reject a setting that would break the core (found by tools/fuzz_api.py: a list in camera.z_m crashed App.tick outside the core;
    a text in approach.ki_w faulted every tick, persisted, so the NEXT start faulted too). Returns the value (numbers made float/int)
    or raises ValueError with the reason (the dashboard answers it as an error)."""
    import math as _m
    if not isinstance(path, str) or not path or any(not k for k in path.split(".")):
        raise ValueError(f"bad setting path {path!r}")
    ppath = path.rsplit(".", 1)[0] if "." in path else ""
    parent = get_path(cfg, ppath) if ppath else cfg
    if not isinstance(parent, dict):
        # a section that only one profile has (hardware.* in the simulator: the turn check proposes hardware.invert_turn) is fine;
        # a made-up one is not (the first version refused both: tests/test_turns caught it)
        if not any(isinstance(get_path(prof, ppath), dict) for prof in (cfg.get("_profile_overlays") or {}).values() if isinstance(prof, dict)):
            raise ValueError(f"{path}: no such config section")
    old = get_path(cfg, path)
    flex = path.startswith(FLEX_TYPE)
    if isinstance(value, float) and not _m.isfinite(value):
        raise ValueError(f"{path}: {value} is not a finite number")
    if isinstance(old, dict):
        raise ValueError(f"{path} is a whole section: set its entries one by one")
    if isinstance(value, dict):
        raise ValueError(f"{path}: a mapping is not a valid value")
    if isinstance(old, list) != isinstance(value, list) and not (old is None and (not isinstance(value, list) or path in NULL_LIST_OK)):
        if not flex:
            raise ValueError(f"{path}: expected {'a list' if isinstance(old, list) else 'a single value'}, got {value!r}")
    if isinstance(value, list) and not all(isinstance(x, (int, float, str, bool, list)) for x in value):
        raise ValueError(f"{path}: list items must be plain values")
    if isinstance(old, (int, float)) and not isinstance(old, bool) and not flex:
        if isinstance(value, str):
            try:
                value = float(value)
            except ValueError:
                raise ValueError(f"{path}: {value!r} is not a number") from None
            if not _m.isfinite(value):
                raise ValueError(f"{path}: {value} is not a finite number")
        elif value is not None and not isinstance(value, (int, float)):
            raise ValueError(f"{path}: {value!r} is not a number")
    if isinstance(old, str) and isinstance(value, (list, dict)):
        raise ValueError(f"{path}: expected a text")
    return value


def flatten_status(st, health):
    """Numeric signals for the graphs (name -> float)."""
    o = {}

    def put(k, v):
        if isinstance(v, bool):
            v = float(v)
        if isinstance(v, (int, float)) and v == v and abs(v) < 1e12:
            o[k] = float(v)
    c = st.get("cmd") or {}
    for k in ("v", "w", "want_v", "want_w"):
        put("cmd." + k, c.get(k))
    p = st.get("pose") or {}
    put("pose.x", p.get("x"))
    put("pose.y", p.get("y"))
    put("pose.std", p.get("std"))
    if p.get("yaw") is not None:
        put("pose.yaw_deg", math.degrees(p["yaw"]))
    im = st.get("imu") or {}
    for k in ("roll", "pitch", "a_f", "a_l", "v", "vib", "slip_ratio", "turn_ratio", "scale"):
        put("imu." + k, im.get(k))
    if im.get("world") is not None:
        put("imu.yaw_deg", math.degrees(im["world"]))
    if im.get("wz") is not None:
        put("imu.wz_deg", math.degrees(im["wz"]))
    if im.get("drift_sigma") is not None:
        put("imu.yaw_sigma_deg", math.degrees(im["drift_sigma"]))
    for k, v in (st.get("wheels") or {}).items():
        if k.startswith(("v_", "slip_")) or k in ("skid_left", "skid_right", "yaw_err_pct", "yaw_rate_enc"):
            put("wheel." + k, v)
    for k, v in (st.get("odom_pct") or {}).items():
        put("odom_err_pct." + k, v)
    for k, v in (st.get("odom_dist") or {}).items():
        put("odom_dist." + k, v)
    li = st.get("lidar") or {}
    put("lidar.front", li.get("front"))
    put("lidar.pts", li.get("pts"))
    sl = st.get("slam") or {}
    for k in ("score", "nodes", "loops", "n_accepted", "n_rejected", "landmarks", "jump"):
        put("slam." + k, sl.get(k))
    d = st.get("depth") or {}
    for k in ("min_range", "craters", "obstacles", "valid", "floor"):
        put("depth." + k, d.get(k))
    y = st.get("yolo") or {}
    for k in ("n", "fps", "ms", "landmarks"):
        put("yolo." + k, y.get(k))
    for m in y.get("models") or []:
        put(f"yolo.{m['name']}_ms", m.get("ms") if m.get("state") == "ok" else None)
        put(f"yolo.{m['name']}_n", m.get("n") if m.get("state") == "ok" else None)
    zn = st.get("zone") or {}
    put("zone.conf", zn.get("conf"))
    pl = st.get("plausibility") or {}
    put("pose.doubtful", pl.get("doubtful") if pl else None)
    put("pose.wall_match", pl.get("lidar"))
    for pp in (st.get("tag_passes") or {}).get("passes", []):
        put(f"tagpass.{pp['name']}_ms", pp.get("ms"))
    vo = st.get("vo") or {}
    put("vo.speed", vo.get("speed"))
    put("vo.inliers", vo.get("inl"))
    put("vo.total", vo.get("total"))
    ni = st.get("nav_info") or {}
    put("nav.dist", ni.get("d"))
    put("nav.bearing", ni.get("beta"))
    tg = st.get("tags") or []
    if tg:
        put("tag.range", tg[0]["range"])
        put("tag.bearing", tg[0]["bearing"])
    put("tag.count", len(tg))
    sf = st.get("safety") or {}
    put("safety.clearance", sf.get("clearance"))
    put("safety.scale", sf.get("scale"))
    put("loop.hz", st.get("fps"))
    for k, v in (st.get("timing") or {}).items():
        put(f"time.{k}_ms", v)
    lp = st.get("loop") or {}
    put("time.tick_ms", lp.get("tick_ms"))
    put("time.loop_hz", lp.get("hz"))
    put("time.overruns", lp.get("overruns"))
    lat = st.get("latency") or {}
    put("latency.camera_ms", lat.get("camera_ms"))
    put("latency.lidar_ms", lat.get("lidar_ms"))
    put("camera.age_ms", lat.get("camera_ms"))
    vw = st.get("vworker") or {}
    put("vision.ms", vw.get("ms"))
    put("vision.worker_ms", vw.get("ms"))
    put("vision.worker_hz", vw.get("hz"))
    put("vision.dropped", vw.get("dropped"))
    for k, v in (vw.get("parts") or {}).items():
        put(f"vision.{k}_ms", v)
    wd = st.get("watchdog") or {}
    put("watchdog.critical", len(wd.get("critical") or []))
    put("watchdog.vision_stalled", wd.get("vision_stalled"))
    se = st.get("search") or {}
    put("search.spin_deg", se.get("spin_deg"))
    put("search.seen", se.get("seen"))
    cg = st.get("camera_gyro") or {}
    put("camera_gyro.rate_deg", math.degrees(cg["rate"]) if cg.get("rate") is not None else None)
    put("filter.nis", (st.get("filter") or {}).get("nis"))
    put("camera.fps", st.get("cam_fps"))
    put("camera.fps_actual", ((health or {}).get("camera") or {}).get("fps") or st.get("cam_fps"))
    put("dist.total", st.get("dist_total"))
    co = st.get("collect") or {}
    put("collect.index", co.get("index"))
    put("collect.est_kg", co.get("est_kg"))
    mo = (health or {}).get("motor") or {}
    if mo.get("sent_pwm"):
        put("hw.pwm_left", mo["sent_pwm"][0])
        put("hw.pwm_right", mo["sent_pwm"][1])
    lh = (health or {}).get("lidar") or {}
    for k in ("link_load", "scan_hz", "imu_hz", "bytes_per_s"):
        put("hw." + k, lh.get(k))
    put("imu.rate_hz", lh.get("imu_hz"))
    put("lidar.scan_hz", lh.get("scan_hz"))
    tr = st.get("truth")
    if tr and p:
        put("truth.pos_err", math.hypot(tr[0] - p.get("x", 0), tr[1] - p.get("y", 0)))
        put("truth.yaw_err_deg", abs(math.degrees(wrap(tr[2] - p.get("yaw", 0)))))
    return o


class App:
    def __init__(self, cfg, io, profile=None, stage=None, log_dir=None, overrides=None):
        self.cfg, self.io = cfg, io
        self.overrides = overrides or {}          # command-line / test overrides, re-applied on every rebuild
        self.profile = profile or cfg["profile"]
        self.session_layouts = set()              # layout.json files written by Setup edits of this session: a rebuild loads them again
        self.lock = threading.RLock()
        self.log_dir = log_dir or os.environ.get("CATERPILLAR_LOG_DIR") or os.path.join(ROOT, "logs")
        self.logger = self._new_logger()
        self.core = AutonomyCore(cfg, logger=self.logger)
        self.dashboard = None
        self.telemetry = None                         # autonomy/telemetry.py TelemetryServer (telemetry.enabled / --telemetry)
        self.raw_pwm = None
        self.health = {}
        self._health_t = 0.0
        self.last_frame = None
        self.loop_hz = 0.0
        self.overruns = 0
        self.cam_overlay = False                      # camera check overlay (tag outline + range, ground grid) on the dashboard video
        self.control_hz = float(cfg.get("runtime", {}).get("control_hz", 20.0))
        self.sim_tap = LineTap("motor (simulated)", 200, simulated=True)
        self.recorder = None                          # autonomy/recorder.py: record every tick for replay (dashboard / --record)
        from .hostinfo import info as host_info
        self.host = host_info()
        self.core._event("computer: " + ", ".join(f"{k} {v}" for k, v in self.host.items() if v not in ("", None, False)), "INFO", "core")
        self.rec_dir = os.environ.get("CATERPILLAR_REC_DIR") or os.path.join(ROOT, (cfg.get("record") or {}).get("dir", "recordings"))
        self._sim_tx_t, self._sim_seq = -1e9, 0
        self._run = False
        self.notes = []
        self.series = SeriesBuffer(int(cfg["log"]["series_len"]))
        self._series_t = -1e9
        self._series_on = bool(cfg["log"].get("series_on_rover", True))
        self.connect_state = dict(busy=False, msg="")
        self._last_save = time.time()
        from .autotune import AutoTuner
        from .pattern import PatternRunner
        from .selftest import SelfTest
        self.selftest = SelfTest(self)
        self.pattern = PatternRunner(self)
        self.tuner = AutoTuner(self)

    def _new_logger(self):
        lc = self.cfg["log"]
        return RunLogger(self.log_dir, self.cfg["stage"], self.profile, int(lc["max_events"]), bool(lc["write_debug"]))

    # ------------------------------------------------------------------ loop
    def tick(self):
        t_wall0 = time.perf_counter()
        with self.lock:
            frame = self.io.read_frame()
            self.last_frame = frame
            cmd = self.core.step(frame)
            self._arm_watch(frame)
            raw_active = bool(self.raw_pwm and time.time() < self.raw_pwm[2] and not frame.manual and getattr(self.io, "motor", None))
            if raw_active:
                self.io.motor.set_pwm(self.raw_pwm[0], self.raw_pwm[1])           # self-test / tuner: slot-level PWM, bypasses mixer
                cmd.mech_action = None
                cmd.arm_servo = None
            else:
                self.io.apply(cmd)
            if not self.core.mission.running:             # fault, stop, end: nothing asks the arm any more, a host-played motion would play on
                self.halt_arm(self.core.mission.reason or "the mission is not running")
            if self.recorder is not None:
                c = self.core
                self.recorder.add(frame, cmd, c.ekf.x if c.ekf.initialised else None, c.nav.node(), c.mission.state)
            self._chain_tail(frame, cmd, raw_active)
            if self._series_on and frame.t - self._series_t >= 0.1:
                self._series_t = frame.t
                try:
                    self.series.add(frame.t, flatten_status(self.core.status, self.health))
                except Exception:
                    pass
            mem = self.cfg["memory"]
            if mem["autosave"] and time.time() - self._last_save > mem["autosave_s"]:
                self._last_save = time.time()
                self._save_memory(quiet=True)
            if time.time() - self._health_t > 0.5:
                self._health_t = time.time()
                try:
                    self.health = self.io.health()
                except Exception as e:
                    self.health = {"problems": [repr(e)]}
                rp = list(self.core.role_warnings) + self.core.live_problems()
                if rp:
                    self.health = dict(self.health, problems=list(self.health.get("problems") or []) + rp)
                if self.core.yolo is not None:                                  # missing ultralytics / torch / weights: said on the health panel
                    ym = self.core.yolo.problems()
                    if ym:
                        self.health = dict(self.health, problems=list(self.health.get("problems") or []) + ym)
            ms = (time.perf_counter() - t_wall0) * 1000.0
            self.core.tm.add(frame.t, "tick", ms)
            self.core.status["loop"] = dict(hz=round(self.loop_hz, 1), tick_ms=round(ms, 3), overruns=self.overruns, target_hz=self.control_hz)
            self.core.status["record"] = self.recorder.status() if self.recorder is not None else None
            self.core.status["host"] = self.host
            if self.selftest.worker is not None and self.selftest.worker.is_alive():
                self.selftest.notify()                                  # event-driven waits of the self-test
            if isinstance(self.core.status.get("filters"), dict):
                self.core.status["filters"].update(presets=[dict(name=n, label=l) for n, (l, _) in self.FILTER_PRESETS.items()],
                                                   preset=self.filter_preset_name())
        return cmd

    # ------------------------------------------------------------------ command chain / traffic (dashboard)
    def _chain_tail(self, frame, cmd, raw_active):
        """Mixer and last line of the command chain (nav -> safety -> ramps are filled by the core). On Webots / the simulator the
        mixer output and the DRIVE line are the EQUIVALENT of what the hardware adapter would send (marked simulated)."""
        ch = self.core.chain
        io = self.io
        hw = hasattr(io, "connect_motor")
        try:
            pivot = bool(cmd.pwm_override and abs(cmd.v) < 1e-3 and abs(cmd.w) > 1e-3)
            if raw_active:
                l, r = self.raw_pwm[0], self.raw_pwm[1]
                pivot = False
            elif hw:
                l, r = io.mix(cmd)
            else:
                l, r = mix_pwm(cmd, sim_hw(self.cfg), self.cfg["robot"])
            ch["mixer"] = dict(left=int(round(l)), right=int(round(r)), pivot=pivot, raw=bool(raw_active))
            if hw:
                m = getattr(io, "motor", None)
                ch["wheels"] = list(m.sent) if m is not None else None
                ch["line"] = io.last_line() if hasattr(io, "last_line") else ""
            else:
                ch["line"] = self._sim_line(frame, l, r)
                ch["wheels"] = [int(round(l)), int(round(r))]
            ch["simulated"] = not hw
        except Exception as e:                                   # the chain panel must never disturb the control loop
            ch["error"] = repr(e)

    def _sim_line(self, frame, l, r):
        """The DRIVE / STOP line the motor sender would write at hardware.cmd_hz, tapped for the traffic panel (simulated)."""
        h = sim_hw(self.cfg)
        if frame.t - self._sim_tx_t >= 1.0 / max(float(h.get("cmd_hz", 20)), 1.0) or frame.t < self._sim_tx_t:
            self._sim_tx_t = frame.t
            self._sim_seq += 1
            li, ri = int(round(l)), int(round(r))
            stop = li == 0 and ri == 0
            self.sim_tap.tx(f"STOP,{self._sim_seq}" if stop else f"DRIVE,{self._sim_seq},{li},{ri}")
            self.sim_tap.rx(f"ACK,STOP,{self._sim_seq}" if stop else f"ACK,DRIVE,{self._sim_seq},{li},{ri}")
            if self._sim_seq % 10 == 1:
                self.sim_tap.rx("RC,0,0,0")
        return self.sim_tap.last["TX"]

    def traffic(self, since_motor=0, since_sensor=0):
        """Lines to / from the motor and sensor boards for the dashboard (hardware: the real serial lines; else the simulated ones)."""
        if hasattr(self.io, "traffic"):
            try:
                out = self.io.traffic(since_motor, since_sensor)
            except Exception as e:
                out = dict(simulated=False, motor=None, sensor=None, error=repr(e))
        else:
            out = dict(simulated=True, motor=self.sim_tap.snapshot(since_motor), sensor=None)
        out["chain"] = self.core.chain
        out["health"] = (self.health or {}).get("motor")
        return out

    # ------------------------------------------------------------------ rates
    def set_control_hz(self, hz, persist=True):
        """Control loop rate, live (20 / 50 / 100 / 200 in the dashboard; anything 5-250 works). The loop reads it every cycle."""
        hz = float(clamp(float(hz), 5.0, 250.0))
        self.control_hz = hz
        self.cfg.setdefault("runtime", {})["control_hz"] = hz
        self.core.control_hz = hz
        if persist:
            self._persist("runtime.control_hz", hz)
        self.core._event(f"control loop rate set to {hz:g} Hz", "INFO", "core")
        return hz

    def run_forever(self, hz=None):
        """Fixed-rate control loop. Deadline scheduling: the next tick is planned from the previous deadline, not from 'now', so the
        rate stays steady; if a tick overruns, the schedule restarts instead of bursting to catch up. The period is read every
        cycle (live rate change). The last runtime.spin_last_ms of each wait is a busy-wait, because sleep() alone is only
        accurate to ~1 ms on Windows. Cameras, serial readers and the tag detector run on their own threads at their own rates."""
        self._run = True
        rt = self.cfg.get("runtime", {})
        if hz:
            self.set_control_hz(hz, persist=False)
        boost = RateBoost(bool(rt.get("windows_timer", True)))
        if boost.notes:
            self.core._event("loop boost: " + ", ".join(boost.notes), "INFO", "core")
        spin = float(rt.get("spin_last_ms", 2.0)) / 1000.0
        pc = time.perf_counter
        n, t0 = 0, pc()
        nxt = pc()
        self.overruns = 0
        try:
            while self._run:
                try:
                    self.tick()
                except Exception as e:                         # outside the core's own try (App plumbing, status, overlay):
                    self._tick_fail(e)                         # stop the motors, log, KEEP the loop alive (it used to end here)
                n += 1
                now = pc()
                if now - t0 > 2:
                    self.loop_hz, n, t0 = n / (now - t0), 0, now
                nxt += 1.0 / self.control_hz
                if nxt < now:
                    self.overruns += 1
                    nxt = now
                else:
                    slack = nxt - now - spin
                    if slack > 0:
                        time.sleep(slack)
                    while pc() < nxt:
                        time.sleep(0)                      # yield the GIL to the camera / serial / vision threads
        finally:
            boost.release()

    def _tick_fail(self, e):
        import traceback
        self.tick_errors = getattr(self, "tick_errors", 0) + 1
        try:
            self.io.apply(DriveCommand(reason="tick error"))
        except Exception:
            try:
                self.io.emergency_stop()
            except Exception:
                pass
        try:
            self.halt_arm("control tick failed")
        except Exception:
            pass
        try:
            self.core._event_once("tickfail", f"control tick failed ({self.tick_errors}x): {e!r} "
                                  f"at {traceback.format_exc().strip().splitlines()[-3].strip()[:160]}; motors zeroed", "ERROR", "core", 2.0)
        except Exception:
            pass

    def halt_arm(self, why):
        """Freeze an arm motion the host is playing (MechanismEsp32.halt_motion). Nothing when none is playing or io has no such arm."""
        halt = getattr(getattr(self.io, "mech", None), "halt_motion", None)
        if halt is not None:
            halt(why)

    def _save_memory(self, quiet=False, wait=False):
        """wait=True (shutdown, rebuild): the 3D map file is complete before this returns; in the control tick it is written on a thread."""
        try:
            if self.core.ekf.initialised:
                r = self.core.memory.save(self.core, wait=wait)
                if not quiet:
                    self.core._event("memory saved: " + ", ".join(r), "INFO", "memory")
        except Exception as e:
            self.core._event(f"memory save failed: {e!r}", "WARN", "memory")

    def record(self, on, note=""):
        """Start / stop recording every control tick (autonomy/recorder.py). Returns the recorder status."""
        from .recorder import Recorder
        if on and self.recorder is None:
            self.recorder = Recorder(self.rec_dir, self.cfg, self.profile, note)
            self.core._event(f"recording to {self.recorder.path}", "INFO", "core")
        elif not on and self.recorder is not None:
            r, self.recorder = self.recorder, None
            r.close()
            st = r.status()
            self.core._event(f"recording stopped: {st['ticks']} ticks, {st['images']} images, {st['mb']} MB, {st['dropped']} dropped"
                             + (f" ({st['error']})" if st["error"] else ""), "WARN" if st["dropped"] or st["error"] else "INFO", "core")
            return st
        return self.recorder.status() if self.recorder else dict(active=False)

    def shutdown(self):
        self._run = False
        if self.recorder is not None:
            self.record(False)
        if self.cfg["memory"]["autosave"]:
            self._save_memory(wait=True)
        try:
            self.core.close()
        except Exception:
            pass
        try:
            self.io.emergency_stop()
            self.io.close()
        except Exception:
            pass
        self.logger.close()
        if self.dashboard:
            self.dashboard.stop()
        if self.telemetry:
            self.telemetry.stop()
        if self.core.vworker is not None:                   # last: the motors are stopped and nothing waits for this any more
            self.core.vworker.join()

    def start_telemetry(self):
        """Listen for ground stations (config telemetry.*). Off by default; costs nothing while no ground station is connected."""
        if not self.cfg["telemetry"]["enabled"] or self.telemetry is not None:
            return
        from .telemetry import TelemetryServer
        try:
            self.telemetry = TelemetryServer(self).start()
        except OSError as e:
            self.telemetry = None
            self.core._event(f"telemetry: cannot listen on {self.cfg['telemetry']['host']}:{self.cfg['telemetry']['port']}: {e}", "WARN", "telemetry")
            return
        tc = self.cfg["telemetry"]
        print(f"[telemetry] ground stations connect to {tc['host']}:{self.telemetry.port}", flush=True)

    def start_dashboard(self):
        from .dashboard import Dashboard
        dc = self.cfg["dashboard"]
        if not dc["enabled"]:
            return
        self.dashboard = Dashboard(self, dc["host"], dc["port"])
        self.dashboard.start()
        shown = "127.0.0.1" if dc["host"] in ("0.0.0.0", "") else dc["host"]
        print(f"[dashboard] open  http://{shown}:{dc['port']}  in a browser", flush=True)

    # ------------------------------------------------------------------ operator commands
    def command(self, name, arg=None):
        with self.lock:
            c = self.core
            if name == "start" and c.estop:              # before 2026-12-26 Start released the E-stop without a word
                c._event("start refused: E-stop is on, release it first", "WARN", "safety")
                return False
            if name == "start":
                c.start(c.t_prev or 0.0)
            elif name == "stop":
                c.stop()
                c.override = None
                self.halt_arm("stopped by the operator")
            elif name == "estop":
                c.emergency(True)
                self.io.emergency_stop()
            elif name == "clear_estop":
                c.emergency(False)
            elif name == "retry":
                c.retry()
            elif name == "moved":
                return c.moved_by_hand()
            elif name == "tagcal":
                return self.tag_calibration(str(arg))
            elif name == "drive" and c.estop:
                c._event("drive command ignored: E-stop is on", "WARN", "safety")
            elif name == "drive":
                v, w, sec = (float(arg.get(k, 0)) for k in ("v", "w", "sec"))
                c.override = (clamp(v, -0.3, 0.3), clamp(w, -1.0, 1.0), (c.t_prev or 0.0) + clamp(sec, 0.05, 3.0))
            elif name == "set_stage":
                self.rebuild(stage=int(arg))
            elif name == "set_tour":
                items = [x for x in str(arg).replace(" ", "").split(",") if x != ""]
                self.set_param("mission.tour", [x if x.startswith("p:") else int(x) for x in items])
                self.rebuild()
            elif name == "set_role":
                v = str(arg["value"])
                self.set_param(f"mission.roles.{arg['role']}", v if v.startswith("p:") else int(v))
                self.rebuild()
            elif name == "set_mode":
                self.set_param("mission.mode", str(arg))
                self.rebuild()
            elif name == "feature":
                n = arg["name"]
                self.set_param(FEATURE_PATH.get(n, f"features.{n}"), bool(arg["on"]))
                self.rebuild()
            elif name == "reset_pose":
                self._reset_pose()
            elif name == "arena_reset":
                return self.arena_reset(arg)
            elif name == "record":
                return self.record(bool(arg.get("on") if isinstance(arg, dict) else arg))
            elif name == "world":
                return self.world_edit(arg)
            elif name == "memory":
                return self.memory_action(arg)
            elif name == "connect":
                return self.connect_async(arg)
            elif name == "sensor":
                ok = hasattr(self.io, "sensor_cmd") and self.io.sensor_cmd(str(arg))
                c._event(f"sensor board command {arg}: {'sent' if ok else 'no sensor board connected'}", "INFO", "hw")
                return ok
            elif name == "camera_setup":
                for k in ("backend", "width", "height", "fps", "exposure"):
                    if arg.get(k) is not None:
                        self.set_param(f"camera.{k}", arg[k])
                return self.connect_async({"kind": "camera"})
            elif name == "drive_route":
                return self.drive_route(str(arg))
            elif name == "teleport":
                ok = hasattr(self.io, "teleport") and self.io.teleport(float(arg["x"]), float(arg["y"]), float(arg["yaw"]))
                c._event(f"teleport to ({arg['x']}, {arg['y']}) {'done' if ok else 'not available here'}", "INFO", "config")
                return bool(ok)
            elif name == "overlay":
                self.cam_overlay = bool(arg)
            elif name == "set_hz":
                self.set_control_hz(float(arg))
            elif name == "set_cmd_hz":
                self.set_param("hardware.cmd_hz", float(arg))
            elif name == "collect_kg":
                k = c.collect.calibrate(float(arg))
                c._event(f"collection metric calibrated with {arg} kg: k = {k}", "INFO", "mission")
            else:
                return False
            return True

    @staticmethod
    def arena_files():
        """The arena layouts the Setup tab offers: config/arena*.yaml (relative paths, as world.arena_file takes them)."""
        d = os.path.join(ROOT, "config")
        try:
            return sorted("config/" + n for n in os.listdir(d) if n.startswith("arena") and n.endswith(".yaml"))
        except OSError:
            return ["config/arena.yaml"]

    def set_param(self, path, value, persist=True):
        with self.lock:
            value = check_value(self.cfg, path, value)
            old = get_path(self.cfg, path)
            if path in ("vision.pass_mode", "lidar.map_mode", "autonomy.mode"):
                old = None
            if isinstance(old, bool) or isinstance(value, bool):
                value = bool(value)
            elif isinstance(old, int) and not isinstance(old, bool) and isinstance(value, (int, float)):
                value = int(round(value))
            elif isinstance(old, float) and isinstance(value, (int, float)):
                value = float(value)
            elif old is None and isinstance(value, (int, float)):
                value = int(value) if float(value).is_integer() else float(value)
            if path == "vision.pass_mode":                                # toggle (bool) <-> "all" | "fallback"
                value = "all" if value in (True, "all", 1) else "fallback"
            elif path == "autonomy.mode":                                 # toggle (bool) <-> "competition" | "debug"
                value = "competition" if value in (True, "competition", 1) else "debug"
            elif path == "lidar.map_mode":                                # toggle (bool) <-> "potential" | "binary"
                value = "potential" if value in (True, "potential", 1) else "binary"
            if path in ("search.turn_pwm", "camera.exposure") and value == 0:
                value = None
            if path == "search.spin_cap_deg":
                value = min(float(value), 720.0)                         # HARD limit
            set_path(self.cfg, path, value)
            if persist:
                self._persist(path, value)
            self._after_param(path, value)
            return value

    def _after_param(self, path, value):
        """Things that must follow a changed setting at once (not at the next rebuild)."""
        try:
            if path in ("camera.hfov_rad", "camera.width", "camera.height", "camera.calibration_file"):
                self.core.refresh_camera()
                if path == "camera.hfov_rad" and self.cfg["camera"].get("calibration_file"):
                    self.core._event("camera.hfov_rad changed, but a calibration file is in use: it takes precedence (clear camera.calibration_file to use hfov)",
                                     "WARN", "config")
            elif path == "camera.exposure":
                cam = getattr(self.io, "cam", None)
                if cam is not None and hasattr(cam, "set_exposure"):
                    cam.set_exposure(value)
            elif path == "runtime.control_hz":
                self.control_hz = float(value)
                self.core.control_hz = float(value)
            elif path.startswith(("ekf.noise_scale", "ekf.kind", "ekf.mode", "ekf.bank", "ekf.chain", "ekf.pf_particles")):
                self.core.apply_filter_config()
            elif path in ("vision.quad_decimate", "vision.nthreads", "vision.pass_nthreads") and self.core.detector is not None:
                self.core.detector.reconfigure()
        except Exception as e:
            self.core._event(f"applying {path} live failed: {e!r}", "WARN", "config")

    def clear_override(self, path):
        """Remove `path` from user_overrides.yaml (this profile) and put the robot.yaml / profile default back live."""
        f = os.path.join(user_config_dir(), "user_overrides.yaml")
        if os.path.exists(f):
            with open(f, "r", encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
            cur = data.get(self.cfg.get("bot") or self.profile, {})
            ks = path.split(".")
            node = cur
            for k in ks[:-1]:
                node = node.get(k, {}) if isinstance(node, dict) else {}
            if isinstance(node, dict) and ks[-1] in node:
                del node[ks[-1]]
                with open(f, "w", encoding="utf-8") as fh:
                    fh.write("# written by the dashboard; one block per profile. Delete a line to go back to robot.yaml defaults.\n")
                    yaml.safe_dump(data, fh, sort_keys=True)
        base = load_config(profile=self.profile, stage=self.cfg["stage"], overrides=self.overrides)
        v = get_path(base, path)
        set_path(self.cfg, path, copy.deepcopy(v))
        self._after_param(path, v)
        return v

    def _persist(self, path, value):
        d = user_config_dir()
        os.makedirs(d, exist_ok=True)
        f = os.path.join(d, "user_overrides.yaml")
        data = {}
        if os.path.exists(f):
            with open(f, "r", encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
        if hasattr(value, "tolist"):
            value = value.tolist()
        set_path(data.setdefault(self.cfg.get("bot") or self.profile, {}), path, copy.deepcopy(value))
        with open(f, "w", encoding="utf-8") as fh:
            fh.write("# written by the dashboard; one block per profile. Delete a line to go back to robot.yaml defaults.\n")
            yaml.safe_dump(data, fh, sort_keys=True)

    def rebuild(self, stage=None):
        """Re-create the core (new stage / features / tour / flips) while keeping the IO connections and the map."""
        with self.lock:
            self.halt_arm("settings changed: the mission was rebuilt")   # the new mission never asked for the motion in progress
            if self.cfg["memory"]["autosave"]:
                self._save_memory(quiet=True, wait=True)
            if stage is not None:
                self.cfg["stage"] = int(stage)
                self._persist("stage", int(stage))
            new = load_config(profile=self.profile, stage=self.cfg["stage"],
                              overrides=deep_merge(self.overrides or {}, {"memory": {"session_layouts": sorted(self.session_layouts)}}))
            self.cfg.clear()
            self.cfg.update(new)
            if hasattr(self.io, "rebind"):
                self.io.rebind(self.cfg)
            self.logger.close()
            old_events = list(self.logger.events)
            self.logger = self._new_logger()
            self.logger.events.extend(old_events)                 # keep the on-screen history across rebuilds
            self.logger.next_id = (old_events[-1]["id"] + 1) if old_events else 1
            old_core = self.core
            old_core.close()
            self.core = AutonomyCore(self.cfg, logger=self.logger)
            self.core.estop = old_core.estop                      # changing a setting must not release an E-stop
            self.core.mission.seq = old_core.mission.seq          # a used number is ignored by the board
            if old_core.mission.mech_on or not self.core.mission.hw:      # (mechanism just switched on, real arm: its position is unknown)
                self.core.mission.arm_out = old_core.mission.arm_out
            self.core.narr_hist.extend(old_core.narr_hist)
            self.core.control_hz = self.control_hz

    # ------------------------------------------------------------------ 'Calibrate tags' (autonomy/tagcal.py)
    def tag_calibration(self, op):
        """start | cancel | save. Nothing is written before save, and save only with a finished measurement. Never moves the rover."""
        c = self.core
        if not tagcal_cfg(self.cfg)["enabled"]:
            c._event("tag calibration is not enabled for this robot (tag_calibration.enabled)", "WARN", "config")
        elif op == "start" and c.mission.running:
            c._event("tag calibration refused: stop the mission first", "WARN", "config")
        elif op == "start":
            c.override = None
            c.tagcal.start()
            c._event("tag calibration: measuring. Keep the rover still where it sees the reference tag and another one", "INFO", "config")
            return True
        elif op == "cancel":
            c.tagcal.stop()
            c.tagcal.seen = {}
            return True
        elif op == "save":
            r = c.tagcal.result()
            if not (c.tagcal.active and r["ok"]):
                c._event("tag calibration: nothing to save: " + (r["why"] or "press Calibrate tags first"), "WARN", "config")
                return False
            path = write_arena(self.cfg, r["tags"])
            c.tagcal.stop()
            c.tagcal.seen = {}
            if r["flip_v"] != bool(self.cfg["world"]["flip_v"]):
                self.set_param("world.flip_v", r["flip_v"])
            self.cfg["_world"] = WorldMap.load(self.cfg)
            self.refresh_world()
            c.pose_found = False                        # the old fix was made with the old places
            c._event(f"tag calibration saved to {path}: tags {', '.join(str(t['id']) for t in r['tags'])}, flip_v {r['flip_v']}", "INFO", "config")
            return True
        return False

    # ------------------------------------------------------------------ world editing (Setup tab)
    def refresh_world(self):
        """Re-derive tags / start / tasks / obstacles from the layout after an edit, without rebuilding the core."""
        w = self.cfg["_world"]
        self.cfg["markers"].clear()
        self.cfg["markers"].update(w.markers_internal())
        self.cfg["start_pose"].update(w.start_internal())
        self.cfg["tasks"].clear()
        self.cfg["tasks"].update(w.tasks_internal())
        sp = self.cfg["start_pose"]
        self.cfg["tasks"]["start"] = dict(x=sp["x"], y=sp["y"], yaw=sp["yaw"])
        self.cfg["waypoints"] = w.waypoints_internal()
        self.cfg["routes"] = w.routes_internal()
        if not get_path(self.overrides, "sim.obstacles"):
            self.cfg["sim"]["obstacles"] = w.obstacles_internal("rock")
            self.cfg["sim"]["craters"] = w.obstacles_internal("crater")
        c = self.core
        c._load_obstacle_prior()
        if c.grid is not None:
            if self.cfg["slam"]["use_prior_map"]:
                c.grid.set_prior(self.cfg)
            c._refresh_blind()
        if hasattr(self.io, "world_changed"):
            self.io.world_changed(self.cfg)
        c.log_world()

    def _save_layout(self, w):
        w.save(self.cfg)
        self.session_layouts.add(os.path.abspath(os.path.join(w.data_dir(self.cfg), "layout.json")))

    def world_edit(self, a):
        """a = dict(op=..., ...) with positions in the DISPLAY frame (what the Setup map shows)."""
        w = self.cfg["_world"]
        op = a["op"]
        c = self.core
        if op == "set_zone_point":                # dig / dump point of the zone mission: a setting, not a layout edit
            from .zone_points import set_zone_point
            return set_zone_point(self, a)
        if op == "set_marker":
            w.set_marker(a["id"], a.get("x"), a.get("y"), a.get("facing_deg"), sigma_m=a.get("sigma_m"), center_z=a.get("center_z"), size_m=a.get("size_m"))
        elif op == "del_marker":
            w.del_marker(a["id"])
        elif op == "set_start":
            w.set_start(a.get("x"), a.get("y"), a.get("heading_deg"), a.get("sigma_m"), a.get("sigma_deg"))
        elif op == "set_task":
            w.set_task(a["name"], a.get("x"), a.get("y"), a.get("heading_deg"))
        elif op == "add_waypoint":
            a = dict(a, name=w.add_waypoint(a["x"], a["y"]))
        elif op == "set_waypoint":
            w.set_waypoint(a["name"], a.get("x"), a.get("y"), a.get("heading_deg", "keep"), a.get("tol_m"), a.get("pass_through"), a.get("new_name"))
        elif op == "del_waypoint":
            w.del_waypoint(a["name"])
        elif op == "set_route":
            w.set_route(a["name"], a.get("wps", []))
        elif op == "del_route":
            w.del_route(a["name"])
        elif op == "add_obstacle":
            w.add_obstacle(a["kind"], a["x"], a["y"], a.get("r"))
        elif op == "move_obstacle":
            w.move_obstacle(int(a["uid"]), a.get("x"), a.get("y"), a.get("r"))
        elif op == "del_obstacle":
            w.del_obstacle(int(a["uid"]))
        elif op == "flip":
            self.set_param("world.flip_h", bool(a.get("h", self.cfg["world"]["flip_h"])))
            self.set_param("world.flip_v", bool(a.get("v", self.cfg["world"]["flip_v"])))
            self.rebuild()
            self.core._event(f"layout flips: horizontal={self.cfg['world']['flip_h']} vertical={self.cfg['world']['flip_v']}", "INFO", "config")
            return True
        elif op == "reset_layout":
            self.core.memory.clear("layout")
            self.rebuild()
            self.core._event(f"layout reset to {self.cfg['world'].get('arena_file', 'config/arena.yaml')}", "INFO", "config")
            return True
        elif op == "arena":                       # which arena file (2026 rules: config/arena_2026.yaml); only files from the list
            f = str(a.get("file", ""))
            if f not in self.arena_files():
                raise ValueError(f"unknown arena file {f!r} (choose one of {self.arena_files()})")
            self.set_param("world.arena_file", f)
            self.rebuild()                         # own data folder per arena (memory.per_arena), its mission defaults
            self.core._event(f"arena file: {f} (saved layout / learned tags / map from {self.cfg['memory']['dir']})", "INFO", "config")
            for w_ in self.core.role_warnings:
                self.core._event(w_, "WARN", "mission")
            return True
        elif op == "apply_start":
            return self.command("reset_pose")
        elif op == "capture_marker":
            return self.capture_marker(int(a["id"]), a.get("use", "start"))
        else:
            return False
        self._save_layout(w)
        self.refresh_world()
        c._event(f"layout edit: {op} " + ", ".join(f"{k}={round(v, 3) if isinstance(v, float) else v}" for k, v in a.items() if k != "op" and v is not None),
                 "INFO", "config")
        return True

    def capture_marker(self, mid, use="start"):
        """Measure tag `mid` from the current camera view and store it in the layout.
        use=start: the rover stands at the layout start pose (the usual setup procedure); use=ekf: trust the current estimate."""
        c, w = self.core, self.cfg["_world"]
        obs = next((o for o in c.obs_all if o.id == mid), None)
        if obs is None:
            c._event(f"capture tag {mid}: it is not visible right now", "WARN", "config")
            return False
        sp = self.cfg["start_pose"]
        pose = (sp["x"], sp["y"], sp["yaw"]) if use == "start" else tuple(c.ekf.x)
        wx, wy = Pose2D(*pose).to_world(obs.p_robot)
        nyaw = wrap(pose[2] + obs.normal_heading)
        dx, dy = w.i2d(wx, wy)
        w.set_marker(mid, dx, dy, w.display_heading_from_yaw(nyaw))
        self._save_layout(w)
        self.refresh_world()
        c._event(f"tag {mid} captured at ({dx:.2f}, {dy:.2f}) facing {w.display_heading_from_yaw(nyaw):.0f} deg "
                 f"(seen at {obs.range_m:.2f} m; rover assumed at {use})", "INFO", "config")
        return True

    def drive_route(self, name):
        """'Drive route now': run ONE follow_route step. Refused in manual / e-stop / without a trusted setup; safety stays last."""
        c = self.core
        fr = self.last_frame
        if c.estop or (fr is not None and fr.manual):
            c._event(f"drive route {name}: refused (manual control or e-stop is active)", "WARN", "mission")
            return False
        plan = [dict(kind="follow_route", target=f"r:{name}")]
        errs = validate_plan(self.cfg, plan)
        if errs:
            c._event(f"drive route {name}: refused: " + "; ".join(e["msg"] for e in errs), "WARN", "mission")
            return False
        c.mission.stop()
        c.mission.plan_once = plan
        c.start(c.t_prev or 0.0)
        return True

    def _reset_pose(self):
        """Pose filter back to the layout start pose (the Setup / Vision 'Reset pose' button and the Arena reset)."""
        c = self.core
        sp = self.cfg["start_pose"]
        c.ekf.init_pose(sp["x"], sp["y"], sp["yaw"], sp["sigma_m"], sp["sigma_yaw"], c.t_prev or 0.0)
        c.imu.offset = None
        c.pose_found = False
        c._event("pose filter reset to the layout start pose", "INFO", "ekf")

    def arena_reset(self, arg):
        """Arena card on the Dashboard. arg = {"level": "map" | "all"}.
        Refused, with nothing changed, while the mission runs (the operator presses Stop first) or the self-test is running (it can
        move the rover). "map": clears the learned map (AutonomyCore.clear_arena_memory) and the saved map / obstacle / trail files.
        "all": also forgets the remembered tags and the saved pose, and puts the pose filter back to the layout start pose.
        Never moves the rover, never touches the config files, user_overrides.yaml or the layout (setup edits)."""
        level = arg.get("level") if isinstance(arg, dict) else arg
        if level not in ("map", "all"):
            return dict(ok=False, level=level, msg=f"unknown level {level!r}: use 'map' or 'all'")
        c = self.core
        if c.mission.running:
            msg = "refused: the mission is running. Press Stop first, then clear."
            c._event(msg, "WARN", "memory")
            return dict(ok=False, level=level, msg=msg)
        if self.selftest.worker is not None and self.selftest.worker.is_alive():
            msg = "refused: the self-test is running (it can move the rover). Wait for it to finish or cancel it."
            c._event(msg, "WARN", "memory")
            return dict(ok=False, level=level, msg=msg)
        cleared = c.clear_arena_memory(level)
        if getattr(c, "map3d", None) is not None:                 # the persistent 3D map is cleared here, by the operator, and nowhere else
            cleared["voxels3d"] = c.map3d.status()["voxels"]
            c.map3d.clear()
        files = c.memory.clear("map") + c.memory.clear("obstacles")       # (the saved 3D map is renamed to map3d.prev.npz: one backup)
        if level == "all":
            files += c.memory.clear("markers") + c.memory.clear("pose")
            self._reset_pose()
        what = ", ".join(f"{k} {v}" if isinstance(v, int) and not isinstance(v, bool) else k for k, v in cleared.items() if v)
        msg = f"arena cleared ({level}): {what or 'nothing learned yet'}; files removed: {', '.join(files) or 'none'}"
        c._event(msg, "INFO", "memory", **cleared)
        return dict(ok=True, level=level, cleared=cleared, files=files, msg=msg)

    def memory_action(self, a):
        m = self.core.memory
        act = a if isinstance(a, str) else a["action"]
        if act == "save":
            self._save_memory()
        elif act == "load":
            for line in m.load(self.core):
                self.core._event(line, "INFO", "memory")
            if self.core.grid is not None:
                self.core._refresh_blind()
        elif act == "apply_markers":
            return self.apply_learned_markers()
        elif act.startswith("clear_"):
            what = act[6:]
            if what in ("map", "map3d", "all") and getattr(self.core, "map3d", None) is not None:
                self.core.map3d.clear()                             # first: waits for a write in progress, so it cannot bring the file back
            if what in ("map", "terrain", "all") and getattr(self.core, "terrain", None) is not None:
                self.core.terrain.clear()                           # the floor map too (same reason)
            gone = m.clear(what)
            if what in ("markers", "all"):
                self.core.markers_mem.clear()
            if what in ("map", "all") and self.core.grid is not None:
                self.core.grid = self.core._fresh_grid()
                self.core._refresh_blind()
            if what in ("obstacles", "all"):
                self.core.obstacles.items = [i for i in self.core.obstacles.items if i["src"] == "layout"]
                if self.core.grid is not None:
                    self.core._refresh_blind()
            self.core._event(f"memory cleared ({what}): {gone or 'nothing saved'}", "INFO", "memory")
            if what in ("layout", "all"):
                self.rebuild()
        elif act == "resume_pose":
            d = m.load_pose()
            if d:
                self.core.ekf.init_pose(d["x"], d["y"], d["yaw"], max(d["std"], 0.2), 0.15, self.core.t_prev or 0.0)
                self.core._event("last pose restored", "INFO", "memory")
            else:
                self.core._event("no recent saved pose", "WARN", "memory")
        else:
            return False
        return True

    def apply_learned_markers(self):
        """Copy CONFIRMED learned tag positions (marker memory) into the layout, which the pose filter uses.
        Only do this after checking them: a learned position is only as good as the poses it was measured from."""
        c, w = self.core, self.cfg["_world"]
        n = 0
        for m in c.markers_mem.as_list():
            if not m["confirmed"]:
                continue
            dx, dy = w.i2d(m["x"], m["y"])
            w.set_marker(m["id"], dx, dy, w.display_heading_from_yaw(m["normal_yaw"]))
            n += 1
        if n:
            self._save_layout(w)
            self.refresh_world()
        c._event(f"layout: {n} tag position(s) taken from the marker memory" if n else "no confirmed remembered tags to apply",
                 "INFO" if n else "WARN", "config")
        return n > 0

    # ------------------------------------------------------------------ pose filter bank (EKF / UKF / PF)
    FILTER_MODES = ("single", "shadow", "fuse", "chain")
    FILTER_KINDS = ("ukf", "ekf")     # supported. The particle filter (filters.PosePF, ekf.kind: pf) was dropped from the choices after
                                      # tools/filter_eval.py: never better than the UKF / EKF, worse in 2 of 8 runs, no faster recovery from
                                      # a wrong start pose (it has no scan-likelihood model). PLAN_v6.md "Status".
    # One-click choices (dashboard Vision tab "preset", POST /api/filters {action: preset, name}). All verified in tools/filter_eval.py
    # (normal, clutter, wrong start pose, wheel slip); numbers in PLAN_v6.md.
    FILTER_PRESETS = {
        "ukf":            ("UKF alone (default)",                       dict(kind="ukf", mode="single", bank=[], chain=["ukf"])),
        "ekf":            ("EKF alone (cheapest)",                      dict(kind="ekf", mode="single", bank=[], chain=["ekf"])),
        "ukf+ekf shadow": ("UKF drives, EKF runs for comparison",       dict(kind="ukf", mode="shadow", bank=["ekf"], chain=["ukf"])),
        "fuse ukf+ekf":   ("UKF and EKF fused (covariance intersection)", dict(kind="ukf", mode="fuse", bank=["ukf", "ekf"], chain=["ukf"])),
        "chain ukf>ekf":  ("UKF drives; EKF takes over when it is lost", dict(kind="ukf", mode="chain", bank=["ekf"], chain=["ukf", "ekf"])),
    }

    def filter_preset_name(self):
        c = self.cfg["ekf"]
        cur = dict(kind=c.get("kind", "ukf"), mode=c.get("mode", "single"), bank=sorted(c.get("bank") or []), chain=list(c.get("chain") or []))
        for name, (_, p) in self.FILTER_PRESETS.items():
            if p["kind"] == cur["kind"] and p["mode"] == cur["mode"] and (p["mode"] == "single" or sorted(p["bank"]) == cur["bank"])                     and (p["mode"] != "chain" or p["chain"] == cur["chain"]):
                return name
        return "custom"

    def filters_state(self):
        """Members, roles, errors against the tags, calibration verdicts + the settings (dashboard card, GET /api/filters)."""
        from .filters import KINDS
        c = self.cfg["ekf"]
        st = dict(self.core.filters_status())
        st.update(config=dict(kind=c.get("kind", "ukf"), mode=c.get("mode", "single"), bank=list(c.get("bank") or []), chain=list(c.get("chain") or []),
                              noise_scale=dict(c.get("noise_scale") or {}), pf_particles=int(c.get("pf_particles", 300))),
                  kinds=list(self.FILTER_KINDS), modes=list(self.FILTER_MODES),
                  presets=[dict(name=n, label=l) for n, (l, _) in self.FILTER_PRESETS.items()], preset=self.filter_preset_name())
        return st

    def filters_action(self, body):
        """POST /api/filters: {action: set, kind?, mode?, bank?, chain?, noise_scale?, pf_particles?} | apply_calibration | reset_calibration."""
        from .filters import KINDS
        body = body or {}
        act = body.get("action", "set")
        with self.lock:
            if act == "preset" and body.get("name") in self.FILTER_PRESETS:
                body = dict(self.FILTER_PRESETS[body["name"]][1])
                act = "set"
            if act == "set":
                if body.get("kind") in self.FILTER_KINDS:
                    self.set_param("ekf.kind", body["kind"])
                if body.get("mode") in self.FILTER_MODES:
                    self.set_param("ekf.mode", body["mode"])
                for key in ("bank", "chain"):
                    if isinstance(body.get(key), list):
                        names = [n for n in body[key] if n in self.FILTER_KINDS]
                        if key == "chain" and not names:
                            continue
                        self.set_param("ekf." + key, list(dict.fromkeys(names)))
                for n, v in (body.get("noise_scale") or {}).items():
                    if n in KINDS:
                        self.set_param("ekf.noise_scale." + n, float(min(max(float(v), 0.1), 10.0)))
                if "pf_particles" in body:
                    self.set_param("ekf.pf_particles", int(min(max(int(body["pf_particles"]), 50), 2000)))
                self.core.apply_filter_config()
            elif act == "apply_calibration":
                if hasattr(self.core.ekf, "apply_calibration"):
                    for n, v in self.core.ekf.apply_calibration().items():
                        self._persist("ekf.noise_scale." + n, v)
                        self.core._event("pose filter noise scale of " + n + " set to " + str(v) + " from the tag statistics", "INFO", "ekf")
            elif act == "reset_calibration":
                if hasattr(self.core.ekf, "reset_calibration"):
                    self.core.ekf.reset_calibration()
        return self.filters_state()

    def ai_state(self):
        """The AI panel (GET /api/ai): the settings, what is running, the counters and the history (newest first, no image bytes; the
        thumbnails are /api/ai/image?id=). The token is never part of it (it is an environment variable)."""
        c = self.cfg.get("ai") or {}
        sc = c.get("server") or {}
        spec = str(c.get("backend", ""))
        kind, _, model = spec.partition(":")
        dash_host = str(self.cfg["dashboard"].get("host", "127.0.0.1"))
        with self.lock:
            adv = self.core.ai
            st = dict(enabled=bool(c.get("enabled")), camera=bool(self.core.f["camera"]), backend=spec, kind=kind,
                      model=model if kind == "ollama" else "", kinds=list(aictl.KINDS),
                      ollama=dict(url=c.get("url"), timeout_s=c.get("timeout_s")),
                      remote=dict(url=sc.get("url"), timeout_s=sc.get("timeout_s")),
                      running=adv is not None, dashboard_host=dash_host,
                      dashboard_local_only=dash_host in ("127.0.0.1", "localhost", "::1"),
                      server_bind=sc.get("host"), history_max=int(c.get("history", 16)))
            if not st["camera"]:
                st["note"] = "AI needs the camera: it is switched off in this stage (stage 1 or later)."
            elif not st["enabled"]:
                st["note"] = "AI is off. Choose a backend and switch it on below; nothing is sent to any computer while it is off."
            if adv is not None:
                st["advisor"] = adv.status()
                st["history"] = adv.view(limit=st["history_max"])
        return st

    def ai_image(self, rid):
        """JPEG of one question's thumbnail (GET /api/ai/image?id=), or None."""
        adv = self.core.ai
        return None if adv is None else adv.image(int(rid))

    def ai_action(self, body):
        """POST /api/ai. {action: "set", kind, url, model, timeout_s, enabled} applies live (only the advisor is rebuilt, the core keeps
        running) and persists per profile; {action: "test", kind, url, model, timeout_s} asks the server once and changes nothing.
        Answers {ok, error} for a refused value (with the reason in plain words) and never raises."""
        body = body or {}
        act = body.get("action", "set")
        c = self.cfg.get("ai") or {}
        kind = str(body.get("kind") or c.get("backend", "").partition(":")[0])
        model = str(body.get("model") if body.get("model") is not None else c.get("backend", "").partition(":")[2])
        try:
            if act == "test":
                url = body.get("url") or ((c.get("server") or {}).get("url") if kind == "remote" else c.get("url"))
                timeout = aictl.check_timeout(body.get("timeout_s") or (c.get("server") or {}).get("timeout_s", 20.0))
                cap = min(timeout, float(c.get("test_timeout_s", 5.0)))
                return dict(ok=True, test=aictl.probe(kind, url, model, c, timeout_s=cap))
            if act == "set":
                enabled = body.get("enabled")
                url = body.get("url") or ""
                timeout = body.get("timeout_s")
                settings = aictl.plan_settings(kind, url, model, timeout_s=timeout, enabled=None if enabled is None else bool(enabled))
                with self.lock:
                    for path, value in settings.items():
                        self.set_param(path, value, persist=True)
                    self.core.apply_ai_config()
                return dict(ok=True, settings=settings, state=self.ai_state())
            return dict(ok=False, error=f"unknown action {act!r} (set | test)")
        except ValueError as e:
            return dict(ok=False, error=str(e))

    def world_json(self):
        """Everything the map views draw, in the DISPLAY frame (x right, y down, metres). Built by autonomy/worldview.py, the same code the
        ground station runs on the `world` telemetry channel."""
        from .worldview import world_extras, world_view
        return world_view(self.cfg["_world"], self.core, world_extras(self.core))

    # ------------------------------------------------------------------ Behaviour tab: state machines, thresholds, mission plan
    def fsm_state(self, since=0, epoch=0):
        """Everything the Behaviour tab draws: the diagrams (static spec), the live state and the live values of the sub-diagrams, the
        current threshold values, the recovery order, the mission plan and the transition timeline.

        Timeline: the entries after the cursor `since` (the `seq` of the last entry the page has); a cursor from another `epoch` (the
        core was rebuilt) starts again from the beginning. Every entry carries `edges`: the spec edges that explain it ([] = a jump)."""
        from .fsm_spec import NAV_PARAMS, RECOVERY_LABELS, label_paths, mission_spec, nav_spec, resolve
        with self.lock:
            c, cfg = self.core, self.cfg
            tl = c.timeline
            now = c.t_prev or 0.0
            g = c.nav.guard
            order = [o for o in (cfg["search"].get("recovery_order") or []) if o in RECOVERY_OPTIONS]
            if int(epoch or 0) != tl.epoch:
                since = 0
            entries, lost = tl.since(since)
            entries = [dict(e, edges=resolve(e["which"], e["frm"], e["to"])) for e in entries]
            nav_live = c.nav.live()
            nav_live["planner"] = c.planner.last
            live = dict(mission_state=c.mission.state, step=c.mission.idx, running=c.mission.running, reason=c.mission.reason,
                        nav_mode=c.nav.mode, nav_node=nav_live["node"], nav_info=c.nav.info, target=c.nav.target, spin_deg=round(math.degrees(g.turned)),
                        spin_cap_deg=round(math.degrees(g.cap)), spin_moved_m=round(g.moved, 2), recoveries=c.nav.recoveries,
                        search_time=round(c.nav.search_time, 1), pivot_stall=round(c.nav.pivot_stall_t, 1), nav=nav_live, now=now)
            paths = list(NAV_PARAMS) + [p for p in label_paths() if p not in NAV_PARAMS]
            return dict(nav=nav_spec(), mission=mission_spec(c.mission), live=live,
                        timeline=dict(epoch=tl.epoch, seq=tl.seq, entries=entries, lost=lost, max=tl.ring.maxlen),
                        values={p: get_path(cfg, p) for p in paths},
                        recovery=dict(order=order or list(RECOVERY_OPTIONS), options=list(RECOVERY_OPTIONS), labels=RECOVERY_LABELS),
                        plan=dict(waypoints=sorted(cfg.get("waypoints", {})), routes=sorted(cfg.get("routes", {})), steps=copy.deepcopy(c.mission.plan), custom=bool(cfg["mission"].get("plan")), generated=default_plan(dict(cfg, waypoints={}), c.mission.mode, c.mission.mech_on),   # own waypoints: it writes them
                                  error=c.mission.plan_error, running=c.mission.running, markers=sorted(cfg["markers"]), tasks=sorted(cfg["tasks"])))

    # ------------------------------------------------------------ arm tab (logic in autonomy/arm/tool.py; the page only draws)
    def _arm_watch(self, frame):
        """Keep the arm's last angles and a short current history for the Arm tab (cheap; nothing when the arm is off)."""
        arm = frame.mech.arm
        if arm is None:
            return
        from collections import deque
        from .arm.current import CurrentMonitor
        if getattr(self, "arm_mon", None) is None:
            self.arm_mon, self.arm_hist = CurrentMonitor(self.cfg["arm"]["current"]), deque(maxlen=600)
        for smp in arm.cur:
            self.arm_mon.feed(smp, smp.t or frame.t)
        if arm.cur:
            m = self.arm_mon
            self.arm_hist.append([round(frame.t, 2), round(m.arm_mA), round(m.left), round(m.right), round(m.total), round(m.mV)])
        self.arm_seen = (list(arm.servo_deg) if arm.servo_deg else None, arm.state, arm.limits_ok, arm.nack, arm.ovl, arm.block)

    def arm_state(self):
        from .arm import tool
        d = tool.describe(self.cfg)
        seen = getattr(self, "arm_seen", None)
        d.update(actual=seen[0] if seen else None, board_state=seen[1] if seen else "", limits_ok=seen[2] if seen else False,
                 nack=seen[3] if seen else "", ovl=seen[4] if seen else "", block=seen[5] if seen else "", hist=list(getattr(self, "arm_hist", [])),
                 hardware=not hasattr(self.io, "sim"))
        ex = getattr(self.core.mission, "arm", None)
        if ex is not None:
            d["task"] = dict(task=ex.task, state=ex.state, retries=ex.retries, depth_scale=round(ex.depth_scale, 3), events=ex.events[-8:], mode=ex.mode)
        return d

    def arm_action(self, b):
        from .arm import tool
        a = b.get("action")
        with self.lock:
            if a == "fk":
                return tool.fk(self.cfg, b["servo"])
            if a == "ik":
                return tool.ik(self.cfg, b["target"], b.get("pitch"), b.get("seed"))
            if a == "jog":
                hw = not hasattr(self.io, "sim")
                mech = getattr(self.io, "mech", None)
                seen = getattr(self, "arm_seen", None)
                ok, why = tool.jog_allowed(self.cfg, self.core.mission.running, hw, mech is not None, bool(seen and seen[2]))
                if not ok:
                    return dict(ok=False, reason=why)
                from .arm.kinematics import ArmChain
                ch = ArmChain.from_cfg(self.cfg)
                servo = [float(x) for x in b["servo"]]
                bad = ch.check_limits(servo)
                if bad:
                    return dict(ok=False, reason="; ".join(bad))
                full = list(seen[0]) if seen and seen[0] else [90.0] * 5
                for j, v in zip(ch.joints, servo):
                    full[j.channel] = v
                speed = float(self.cfg["arm"]["speed"]["joint_dps"])
                if hw:
                    g = getattr(mech, "guard", None)
                    why = (g.block() or g.bad_target(full, speed)) if g is not None else ""
                    if why or (not mech.send_joints(full, speed) and g is not None and g.block()):
                        return dict(ok=False, reason=why or g.block())
                else:
                    mech.arm_command(full, speed)
                return dict(ok=True, sent=full)
            if a in ("confirm_home", "clear_stop"):                      # the operator's word for the real 4-DOF arm (autonomy/arm/guard.py)
                mech = getattr(self.io, "mech", None)
                if not hasattr(mech, "operator"):
                    return dict(ok=False, reason="no 4-DOF arm board is connected to this program")
                if self.core.mission.running:
                    return dict(ok=False, reason="a mission is running: stop it first")
                why = mech.operator(a)
                self.core._event(f"arm {a}: " + (why or "accepted"), "WARN" if why else "INFO", "arm")
                return dict(ok=not why, reason=why)
        return dict(ok=False, reason=f"unknown action {a!r}")

    def fsm_action(self, a):
        """POST /api/fsm. Returns a dict with ok (+ errors / value). Thresholds are range-checked; the transitions themselves are not editable."""
        from .fsm_spec import NAV_PARAMS
        act = a.get("action")
        with self.lock:
            cfg = self.cfg
            if act == "param":
                path = a["path"]
                if path not in NAV_PARAMS:
                    return dict(ok=False, error=f"{path} is not an editable threshold")
                _, lo, hi, _, unit = NAV_PARAMS[path]
                v = a["value"]
                if unit == "switch":
                    v = bool(v)
                else:
                    try:
                        v = float(v)
                    except (TypeError, ValueError):
                        return dict(ok=False, error="not a number")
                    if not (lo <= v <= hi):
                        return dict(ok=False, error=f"{path} must be between {lo} and {hi}")
                return dict(ok=True, value=self.set_param(path, v, persist=bool(a.get("persist", False))))
            if act == "recovery_order":
                order = list(a.get("order") or [])
                if not order or any(o not in RECOVERY_OPTIONS for o in order) or len(set(order)) != len(order):
                    return dict(ok=False, error="the recovery order needs at least one of: " + ", ".join(RECOVERY_OPTIONS) + " (no repeats)")
                self.set_param("search.recovery_order", order, persist=bool(a.get("persist", False)))
                return dict(ok=True, value=order)
            if act == "save_params":
                n = 0
                for p in a.get("paths", []):
                    if p in NAV_PARAMS or p == "search.recovery_order":
                        self._persist(p, get_path(cfg, p))
                        n += 1
                return dict(ok=True, saved=n)
            if act == "revert_params":
                for p in a.get("paths", []):
                    if p in NAV_PARAMS or p == "search.recovery_order":
                        self.clear_override(p)
                return dict(ok=True)
            if act in ("plan_validate", "plan_save", "plan_apply"):
                plan = a.get("plan")
                errs = validate_plan(cfg, plan)
                if errs or act == "plan_validate":
                    return dict(ok=not errs, errors=errs)
                plan = normalize_plan(plan)
                if act == "plan_save":
                    set_path(cfg, "mission.plan", plan)
                    self._persist("mission.plan", plan)
                    ok = self.core.mission.reload_plan()
                    self.core._event(f"mission plan saved ({len(plan)} steps)" + ("" if ok else "; it takes effect when the mission is stopped"), "INFO", "config")
                    return dict(ok=True, applied=ok)
                if self.core.mission.running:
                    return dict(ok=False, errors=[dict(index=-1, field="", msg="the mission is running: press Stop first, then Apply")])
                set_path(cfg, "mission.plan", plan)
                self.core.mission.reload_plan()
                self.core._event(f"mission plan applied ({len(plan)} steps, not saved)", "INFO", "config")
                return dict(ok=True, applied=True)
            if act == "plan_revert":
                self.clear_override("mission.plan")
                set_path(cfg, "mission.plan", None)
                ok = self.core.mission.reload_plan()
                self.core._event("mission plan reverted to the generated one (tour / roles / cycles)", "INFO", "config")
                return dict(ok=True, applied=ok)
        return dict(ok=False, error=f"unknown action {act!r}")

    # ------------------------------------------------------------------ connections (hardware)
    def connect_async(self, a):
        if not hasattr(self.io, "connect_motor"):
            self.connect_state = dict(busy=False, msg="not available here (simulator / Webots have no serial devices)")
            return False
        if self.connect_state["busy"]:
            return False
        kind, spec = a["kind"], a.get("spec")
        if kind == "camera":
            if a.get("source"):
                self.set_param("camera.source", a["source"])
            if a.get("index") is not None:
                self.set_param("hardware.camera_index", int(a["index"]))
        elif kind == "rear" and spec:
            self.set_param("camera_rear.device", spec)
        elif kind in ("motor", "sensor", "mechanism") and spec is not None:
            key = {"motor": "motor_port", "sensor": "lidar_port", "mechanism": "mechanism_port"}[kind]
            self.set_param(f"hardware.{key}", spec or "auto")
        self.connect_state = dict(busy=True, msg=f"connecting {kind} ...")
        h = self.cfg["hardware"]

        def work():
            try:
                if kind == "motor":
                    ok = self.io.connect_motor(h["motor_port"])
                elif kind == "sensor":
                    ok = self.io.connect_sensor(h["lidar_port"])
                elif kind == "mechanism":
                    ok = self.io.connect_mechanism(h["mechanism_port"])
                elif kind == "camera":
                    ok = self.io.connect_camera()
                elif kind == "rear":
                    ok = self.io.connect_rear()
                elif kind == "disconnect":
                    self.io.disconnect(spec)
                    ok = True
                else:
                    ok = False
                self.connect_state = dict(busy=False, msg=f"{kind} {spec or ''}: {'ok' if ok else 'failed (see the problems list)'}")
                self.core._event(f"connection: {self.connect_state['msg']}", "INFO" if ok else "WARN", "hw")
            except Exception as e:
                self.connect_state = dict(busy=False, msg=f"{kind}: {e!r}")
        threading.Thread(target=work, daemon=True, name="connect").start()
        return True

    # ------------------------------------------------------------------ snapshot for the dashboard
    def params(self):
        out = []
        for path, label, group, lo, hi, step, hint, prof in PARAMS:
            if prof != "both" and prof != self.profile:
                continue
            v = get_path(self.cfg, path)
            if v is None and path.startswith(ONLY_WHERE_SET):
                continue
            out.append(dict(path=path, label=label, group=group, min=lo, max=hi, step=step, hint=hint, value=0 if v is None else v))
        tg = [dict(path=p, label=lab, value=(get_path(self.cfg, p) == "all") if p == "vision.pass_mode" else (get_path(self.cfg, p) == "potential") if p == "lidar.map_mode" else (get_path(self.cfg, p) == "competition") if p == "autonomy.mode"
                   else bool(get_path(self.cfg, p)))
              for p, lab, prof in TOGGLES if prof in ("both", self.profile)
              and not (p.startswith(ONLY_WHERE_SET) and get_path(self.cfg, p) is None)]
        return out, tg

    def app_snapshot(self):
        """The App-level part of the dashboard state (settings, self-test, tuner, connections, ...): everything /api/state adds to
        core.status. The telemetry stream sends it on its own slow channel, only the parts that changed."""
        p, tg = self.params()
        hc = self.cfg.get("hardware", {})
        return dict(health=self.health, params=p, toggles=tg, selftest=self.selftest.snapshot(), loop_hz=round(self.loop_hz, 1),
                    tour=self.cfg["mission"]["tour"], roles=self.cfg["mission"]["roles"], stage_names=STAGE_NAMES, feature_names=FEATURES,
                    notes=self.notes[-5:], mission_cfg_mode=self.cfg["mission"]["mode"], profile=self.profile,
                    pattern=self.pattern.snapshot(), tuner=self.tuner.snapshot(), connect=self.connect_state,
                    memory=self.core.memory.info(), flips=dict(h=self.cfg["world"]["flip_h"], v=self.cfg["world"]["flip_v"]),
                    arena=dict(file=self.cfg["world"].get("arena_file", "config/arena.yaml"), files=self.arena_files(),
                               data_dir=str(self.cfg["memory"]["dir"])),
                    hw_cfg={k: hc.get(k) for k in ("motor_port", "lidar_port", "mechanism_port", "camera_index", "motor_baud", "lidar_baud")},
                    camera_source=self.cfg["camera"].get("source"), tasks=sorted(self.cfg["tasks"].keys()), yolo_model=self.cfg["yolo"]["model"],
                    yolo_conf=self.cfg["yolo"]["conf"], control_hz=self.control_hz, hz_choices=CONTROL_HZ_CHOICES, cmd_hz=get_path(self.cfg, "hardware.cmd_hz"),
                    cmd_hz_choices=CMD_HZ_CHOICES, camera_size=[self.core.cam.width, self.core.cam.height], camera_note=self.core.cam.note,
                    camera_hfov_deg=round(math.degrees(self.core.cam.hfov), 2), overlay=self.cam_overlay)

    def calib_narrative(self, st):
        """While a calibration step / experiment is announcing or doing a motion, the narrative says exactly that (changes `st` in place)."""
        try:
            stt, tn = self.selftest, self.tuner
            if stt.prompt:
                st["narrative"], st["narrative_key"] = "Self-test asks: " + str(stt.prompt["text"]), "calib:prompt"
            elif tn.prompt:
                st["narrative"], st["narrative_key"] = "Auto-tune asks: " + str(tn.prompt["text"]), "calib:prompt"
            elif stt.current:
                step = stt.step(stt.current)
                st["narrative"], st["narrative_key"] = f"Self-test running: {step['title']}. {step.get('msg') or ''}", "calib:run"
            elif tn.current:
                b = tn.budget
                st["narrative"], st["narrative_key"] = (f"Auto-tune running: {tn.current}" + (f" (it {b['text']}; used {math.degrees(b['rot_used']):.0f} deg of turning)" if b else "")), "calib:run"
        except Exception:
            pass
        return st

    def snapshot(self):
        st = dict(self.core.status)
        if "features" not in st:      # no tick yet (under ROS: until the hardware host sends the first state): the page needs these to draw
            st = dict(dict(stage=self.cfg["stage"], features=dict(self.core.f), mission_mode=self.core.mission.mode, step=0,
                           steps=len(self.core.mission.plan), waiting=True, narrative="Waiting for the first data from the rover",
                           narrative_key="link:wait"), **st)
        st.update(self.app_snapshot())
        return self.calib_narrative(st)
