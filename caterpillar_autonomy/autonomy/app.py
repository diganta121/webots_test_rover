"""App: owns config, IO adapter, core, logger, self-test, pattern test, auto-tuner and dashboard.
The same object runs the Webots controller, the real rover (main_real.py) and the kinematic simulator (main_sim.py)."""
import copy
import math
import os
import threading
import time

import numpy as np
import yaml

from .config import ROOT, load_config, user_config_dir
from .core import AutonomyCore
from .logger import RunLogger, SeriesBuffer
from .mathutil import Pose2D, clamp, wrap

# Live sliders: (path, label, group, min, max, step, hint, profiles)
PARAMS = [
    ("search.turn_pwm", "Search turn PWM (0 = auto)", "Turning", 0, 255, 5, "Raw PWM for pivot turns while searching. Raise until the rover reliably turns. The auto-tuner can find it.", "hardware"),
    ("hardware.pwm_min", "Minimum PWM that moves the rover", "Turning", 0, 200, 5, "Any non-zero command is lifted to at least this.", "hardware"),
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
    ("camera.latency_s", "Camera latency (s)", "Calibration", 0.0, 0.4, 0.005, "Set by the auto-tuner 'latency' run.", "both"),
    ("hardware.trim_right", "Right side PWM trim", "Calibration", 0.7, 1.3, 0.01, "Set by the auto-tuner 'straight' run so straight is straight.", "hardware"),
    ("cmd_model.v_gain", "Command model speed gain", "Calibration", 0.2, 1.5, 0.01, "Real / commanded speed. Auto-tuner 'cmd_model'.", "both"),
    ("cmd_model.w_gain", "Command model turn gain", "Calibration", 0.2, 1.5, 0.01, "Real / commanded turn rate. Auto-tuner 'cmd_model'.", "both"),
    ("lidar.occ_thresh", "Map: evidence for an obstacle cell", "SLAM", 0.3, 4.0, 0.1, "Higher = more hits needed (fewer ghost walls from drift).", "both"),
    ("lidar.map_max_std_m", "Map only while pose std below (m)", "SLAM", 0.1, 2.0, 0.05, "", "both"),
    ("vision.quad_decimate", "Tag detector decimation", "Speed", 1.0, 4.0, 0.5, "2 at 720p: about 3x faster; the wanted tag is re-checked at full resolution near where it was seen.", "both"),
]
TOGGLES = [
    ("hardware.swap_sides", "Swap left/right", "hardware"),
    ("hardware.invert_left", "Invert left side", "hardware"),
    ("hardware.invert_right", "Invert right side", "hardware"),
    ("hardware.invert_turn", "Invert steering only", "hardware"),
    ("hardware.invert_forward", "Invert forward/backward only", "hardware"),
    ("camera.rotate_180", "Camera upside down (rotate 180)", "both"),
    ("camera.flip_h", "Camera mirror left/right", "both"),
    ("camera.flip_v", "Camera flip top/bottom", "both"),
    ("lidar.mirror", "LiDAR angles run clockwise", "both"),
    ("vo.use_for_odometry", "Use visual odometry for driving", "both"),
    ("slam.loop_closure", "SLAM loop closure", "both"),
    ("yolo.avoid_craters", "Avoid craters", "both"),
    ("search.retrace", "Retrace path when the tag is lost", "both"),
    ("search.explore", "Search: vantage point / open space / explore after a failed look-around", "both"),
    ("search.vantage_from_layout", "Search: also trust LAYOUT tag positions for vantage points", "both"),
    ("vision.roi_tracking", "Tag detector: full-resolution re-check near the last sighting", "both"),
    ("vo.visual_gyro", "Camera gyro (turn rate from the camera when there is no IMU)", "both"),
]
FEATURES = ["camera", "imu", "encoders", "ekf", "lidar", "mechanism", "slam", "depth", "yolo", "vo"]
FEATURE_PATH = {"slam": "slam.enabled", "depth": "depth.enabled", "yolo": "yolo.enabled", "vo": "vo.enabled"}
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
        put("ms." + k, v)
    lat = st.get("latency") or {}
    put("latency.camera_ms", lat.get("camera_ms"))
    put("latency.lidar_ms", lat.get("lidar_ms"))
    vw = st.get("vworker") or {}
    put("vision.ms", vw.get("ms"))
    se = st.get("search") or {}
    put("search.spin_deg", se.get("spin_deg"))
    put("search.seen", se.get("seen"))
    cg = st.get("camera_gyro") or {}
    put("camera_gyro.rate_deg", math.degrees(cg["rate"]) if cg.get("rate") is not None else None)
    put("filter.nis", (st.get("filter") or {}).get("nis"))
    put("camera.fps", st.get("cam_fps"))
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
        self.lock = threading.RLock()
        self.log_dir = log_dir or os.path.join(ROOT, "logs")
        self.logger = self._new_logger()
        self.core = AutonomyCore(cfg, logger=self.logger)
        self.dashboard = None
        self.raw_pwm = None
        self.health = {}
        self._health_t = 0.0
        self.last_frame = None
        self.loop_hz = 0.0
        self._run = False
        self.notes = []
        self.series = SeriesBuffer(int(cfg["log"]["series_len"]))
        self._series_t = -1e9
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
        with self.lock:
            frame = self.io.read_frame()
            self.last_frame = frame
            cmd = self.core.step(frame)
            if self.raw_pwm and time.time() < self.raw_pwm[2] and not frame.manual and getattr(self.io, "motor", None):
                self.io.motor.set_pwm(self.raw_pwm[0], self.raw_pwm[1])           # self-test / tuner: slot-level PWM, bypasses mixer
                cmd.mech_action = None
            else:
                self.io.apply(cmd)
            if frame.t - self._series_t >= 0.1:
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
        return cmd

    def run_forever(self, hz=None):
        """Fixed-rate control loop (runtime.control_hz). Deadline scheduling: the next tick is planned from the previous
        deadline, not from 'now', so the rate stays steady; if a tick overruns, the schedule restarts instead of
        bursting to catch up. Cameras, serial readers and the tag detector run on their own threads at their own rates."""
        self._run = True
        hz = float(hz or self.cfg.get("runtime", {}).get("control_hz", 20.0))
        period = 1.0 / hz
        n, t0 = 0, time.monotonic()
        nxt = time.monotonic()
        self.overruns = 0
        while self._run:
            self.tick()
            n += 1
            now = time.monotonic()
            if now - t0 > 2:
                self.loop_hz, n, t0 = n / (now - t0), 0, now
            nxt += period
            if nxt < now:
                self.overruns += 1
                nxt = now
            else:
                time.sleep(nxt - now)

    def _save_memory(self, quiet=False):
        try:
            if self.core.ekf.initialised:
                r = self.core.memory.save(self.core)
                if not quiet:
                    self.core._event("memory saved: " + ", ".join(r), "INFO", "memory")
        except Exception as e:
            self.core._event(f"memory save failed: {e!r}", "WARN", "memory")

    def shutdown(self):
        self._run = False
        if self.cfg["memory"]["autosave"]:
            self._save_memory()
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
            if name == "start":
                c.start(c.t_prev or 0.0)
            elif name == "stop":
                c.stop()
                c.override = None
            elif name == "estop":
                c.emergency(True)
                self.io.emergency_stop()
            elif name == "clear_estop":
                c.emergency(False)
            elif name == "retry":
                c.retry()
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
                sp = self.cfg["start_pose"]
                c.ekf.init_pose(sp["x"], sp["y"], sp["yaw"], sp["sigma_m"], sp["sigma_yaw"], c.t_prev or 0.0)
                c.imu.offset = None
                c._event("pose filter reset to the layout start pose", "INFO", "ekf")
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
            elif name == "collect_kg":
                k = c.collect.calibrate(float(arg))
                c._event(f"collection metric calibrated with {arg} kg: k = {k}", "INFO", "mission")
            else:
                return False
            return True

    def set_param(self, path, value, persist=True):
        with self.lock:
            old = get_path(self.cfg, path)
            if isinstance(old, bool) or isinstance(value, bool):
                value = bool(value)
            elif isinstance(old, int) and not isinstance(old, bool) and isinstance(value, (int, float)):
                value = int(round(value))
            elif isinstance(old, float) and isinstance(value, (int, float)):
                value = float(value)
            elif old is None and isinstance(value, (int, float)):
                value = int(value) if float(value).is_integer() else float(value)
            if path == "search.turn_pwm" and value == 0:
                value = None
            set_path(self.cfg, path, value)
            if persist:
                self._persist(path, value)
            return value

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
        set_path(data.setdefault(self.profile, {}), path, copy.deepcopy(value))
        with open(f, "w", encoding="utf-8") as fh:
            fh.write("# written by the dashboard; one block per profile. Delete a line to go back to robot.yaml defaults.\n")
            yaml.safe_dump(data, fh, sort_keys=True)

    def rebuild(self, stage=None):
        """Re-create the core (new stage / features / tour / flips) while keeping the IO connections and the map."""
        with self.lock:
            if self.cfg["memory"]["autosave"]:
                self._save_memory(quiet=True)
            if stage is not None:
                self.cfg["stage"] = int(stage)
                self._persist("stage", int(stage))
            new = load_config(profile=self.profile, stage=self.cfg["stage"], overrides=self.overrides)
            self.cfg.clear()
            self.cfg.update(new)
            if hasattr(self.io, "rebind"):
                self.io.rebind(self.cfg)
            self.logger.close()
            old_events = list(self.logger.events)
            self.logger = self._new_logger()
            self.logger.events.extend(old_events)                 # keep the on-screen history across rebuilds
            self.logger.next_id = (old_events[-1]["id"] + 1) if old_events else 1
            self.core.close()
            self.core = AutonomyCore(self.cfg, logger=self.logger)
            self.core.estop = False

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

    def world_edit(self, a):
        """a = dict(op=..., ...) with positions in the DISPLAY frame (what the Setup map shows)."""
        w = self.cfg["_world"]
        op = a["op"]
        c = self.core
        if op == "set_marker":
            w.set_marker(a["id"], a.get("x"), a.get("y"), a.get("facing_deg"), sigma_m=a.get("sigma_m"), center_z=a.get("center_z"), size_m=a.get("size_m"))
        elif op == "del_marker":
            w.del_marker(a["id"])
        elif op == "set_start":
            w.set_start(a.get("x"), a.get("y"), a.get("heading_deg"), a.get("sigma_m"), a.get("sigma_deg"))
        elif op == "set_task":
            w.set_task(a["name"], a.get("x"), a.get("y"), a.get("heading_deg"))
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
            self.core._event("layout reset to config/arena.yaml", "INFO", "config")
            return True
        elif op == "apply_start":
            return self.command("reset_pose")
        elif op == "capture_marker":
            return self.capture_marker(int(a["id"]), a.get("use", "start"))
        else:
            return False
        w.save(self.cfg)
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
        w.save(self.cfg)
        self.refresh_world()
        c._event(f"tag {mid} captured at ({dx:.2f}, {dy:.2f}) facing {w.display_heading_from_yaw(nyaw):.0f} deg "
                 f"(seen at {obs.range_m:.2f} m; rover assumed at {use})", "INFO", "config")
        return True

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
            w.save(self.cfg)
            self.refresh_world()
        c._event(f"layout: {n} tag position(s) taken from the marker memory" if n else "no confirmed remembered tags to apply",
                 "INFO" if n else "WARN", "config")
        return n > 0

    def world_json(self):
        """Everything the map views draw, in the DISPLAY frame (x right, y down, metres)."""
        c, w = self.core, self.cfg["_world"]
        d = w.display_json()
        H = w.H
        if c.ekf.initialised:
            x, y = w.i2d(c.ekf.x[0], c.ekf.x[1])
            d["robot"] = dict(x=x, y=y, heading_deg=w.display_heading_from_yaw(c.ekf.x[2]), std=c.ekf.pos_std)
        tr = c.status.get("truth")
        if tr:
            x, y = w.i2d(tr[0], tr[1])
            d["truth"] = dict(x=x, y=y, heading_deg=w.display_heading_from_yaw(tr[2]))
        d["trail"] = [list(w.i2d(*p)) for p in c.trail[-300:]]
        if c.last_scan is not None and c.ekf.initialised and len(c.last_scan.xy):
            pts = c.last_scan.xy[:: max(1, len(c.last_scan.xy) // 300)]
            cs, sn = math.cos(c.ekf.x[2]), math.sin(c.ekf.x[2])
            d["scan"] = [[round(c.ekf.x[0] + cs * p[0] - sn * p[1], 3), round(H - (c.ekf.x[1] + sn * p[0] + cs * p[1]), 3)] for p in pts]
        g = c.grid
        if g is not None:
            for key, mask, cap in (("grid", g.L > g.thresh, 2500), ("blind", g.blind, 1500)):
                iy, ix = np.nonzero(mask)
                if len(ix) > cap:
                    sel = np.linspace(0, len(ix) - 1, cap).astype(int)
                    iy, ix = iy[sel], ix[sel]
                d[key] = [[round(g.ox + (a + 0.5) * g.res, 3), round(H - (g.oy + (b + 0.5) * g.res), 3)] for a, b in zip(ix, iy)]
        d["learned"] = [dict(kind=o["kind"], x=o["x"], y=H - o["y"], r=o["r"], hits=o["hits"], src=o["src"]) for o in c.obstacles.confirmed() if o["src"] != "layout"]
        if c.nav.tr.valid and c.ekf.initialised and c.mission.running:
            sx, sy = Pose2D(*c.ekf.x).to_world(c.nav.tr.S)
            d["target"] = dict(x=sx, y=H - sy)
        if c.slam:
            d["slam_path"] = [[round(p[0], 3), round(H - p[1], 3)] for p in c.slam.trajectory()[-200:]]
        d["crumbs"] = [[round(p[0], 3), round(H - p[1], 3)] for p in c.crumbs[-150:]]
        d["markers_learned"] = [dict(id=m["id"], x=m["x"], y=H - m["y"], facing_deg=w.display_heading_from_yaw(m["normal_yaw"]),
                                     n=m["n"], sigma_m=m["sigma_m"], confirmed=m["confirmed"],
                                     views=[[v["x"], H - v["y"]] for v in m["views"]]) for m in c.markers_mem.as_list()]
        d["search_spots"] = [[round(p[0], 3), round(H - p[1], 3)] for p in c.nav.spots]
        pl = c.planner.last
        if pl and "x" in pl and c.nav.mode == "RECOVER_MOVE":
            d["search_goal"] = dict(x=pl["x"], y=H - pl["y"], kind=pl.get("kind"))
        cov = c.coverage
        iy, ix = np.nonzero(cov.seen[::2, ::2])
        d["seen"] = dict(res=cov.res * 2, cells=[[round(cov.x0 + (a + 0.5) * cov.res * 2, 2), round(H - (cov.y0 + (b + 0.5) * cov.res * 2), 2)]
                                                 for a, b in zip(ix, iy)])
        return d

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
            out.append(dict(path=path, label=label, group=group, min=lo, max=hi, step=step, hint=hint, value=0 if v is None else v))
        tg = [dict(path=p, label=lab, value=bool(get_path(self.cfg, p))) for p, lab, prof in TOGGLES if prof in ("both", self.profile)]
        return out, tg

    def snapshot(self):
        st = dict(self.core.status)
        p, tg = self.params()
        hc = self.cfg.get("hardware", {})
        st.update(health=self.health, params=p, toggles=tg, selftest=self.selftest.snapshot(), loop_hz=round(self.loop_hz, 1),
                  tour=self.cfg["mission"]["tour"], roles=self.cfg["mission"]["roles"], stage_names=STAGE_NAMES, feature_names=FEATURES,
                  notes=self.notes[-5:], mission_cfg_mode=self.cfg["mission"]["mode"], profile=self.profile,
                  pattern=self.pattern.snapshot(), tuner=self.tuner.snapshot(), connect=self.connect_state,
                  memory=self.core.memory.info(), flips=dict(h=self.cfg["world"]["flip_h"], v=self.cfg["world"]["flip_v"]),
                  hw_cfg={k: hc.get(k) for k in ("motor_port", "lidar_port", "mechanism_port", "camera_index", "motor_baud", "lidar_baud")},
                  camera_source=self.cfg["camera"].get("source"), tasks=sorted(self.cfg["tasks"].keys()), yolo_model=self.cfg["yolo"]["model"],
                  yolo_conf=self.cfg["yolo"]["conf"])
        return st
