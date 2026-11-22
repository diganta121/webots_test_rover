"""App: owns config, IO adapter, core, logger, self-test and dashboard. Same object for Webots, real rover and sim."""
import copy
import os
import threading
import time

import yaml

from .config import ROOT, load_config
from .core import AutonomyCore
from .logger import RunLogger
from .mathutil import clamp

# (path, label, group, min, max, step, hint, profiles)
PARAMS = [
    ("search.turn_pwm", "Search turn PWM (0 = auto)", "Turning", 0, 255, 5, "Raw PWM for pivot turns while searching. Raise until the rover reliably turns.", "hardware"),
    ("hardware.pwm_min", "Minimum PWM that moves the rover", "Turning", 0, 200, 5, "Any non-zero command is lifted to at least this. Used by driving, not by the raw search PWM.", "hardware"),
    ("search.turn_rate_rad_s", "Search turn rate (rad/s)", "Turning", 0.1, 1.2, 0.05, "Used for step timing when there is no IMU; run the turn calibration in Self-test to measure it.", "both"),
    ("approach.w_min_rad_s", "Smallest steering rate (rad/s)", "Turning", 0.05, 0.6, 0.01, "Floor for steering while approaching.", "both"),
    ("search.dwell_s", "Pause at each look (s)", "Search", 0.0, 3.0, 0.1, "Stand still this long before checking for the tag.", "both"),
    ("search.step_fov_fraction", "Look step (fraction of camera FOV)", "Search", 0.2, 0.95, 0.05, "0.55 = turn about half a field of view between looks.", "both"),
    ("search.recover_step_m", "Recovery move (m)", "Search", 0.1, 2.0, 0.1, "How far to move before looking again when a look-around fails.", "both"),
    ("search.max_recoveries", "Give up after N recoveries (0 = never)", "Search", 0, 40, 1, "", "both"),
    ("approach.v_max_mps", "Max approach speed (m/s)", "Driving", 0.05, 0.5, 0.01, "", "both"),
    ("approach.decel_mps2", "Planned slow-down (m/s^2)", "Driving", 0.05, 1.0, 0.05, "Trapezoid braking curve into the standoff point.", "both"),
    ("approach.k_w", "Steering gain", "Driving", 0.3, 3.0, 0.1, "", "both"),
    ("approach.turn_only_deg", "Turn on the spot above (deg)", "Driving", 10, 90, 5, "", "both"),
    ("safety.accel_mps2", "Ramp up (m/s^2)", "Ramps", 0.1, 3.0, 0.1, "Steep trapezoid: higher = snappier.", "both"),
    ("safety.decel_ramp_mps2", "Ramp down (m/s^2)", "Ramps", 0.1, 4.0, 0.1, "", "both"),
    ("safety.alpha_rad_s2", "Turn ramp up (rad/s^2)", "Ramps", 0.2, 8.0, 0.2, "", "both"),
    ("hardware.ramp_up_pwm_s", "Wheel PWM ramp up (PWM/s)", "Ramps", 100, 3000, 50, "Wheel-level trapezoid inside the motor sender.", "hardware"),
    ("hardware.ramp_down_pwm_s", "Wheel PWM ramp down (PWM/s)", "Ramps", 100, 5000, 50, "", "hardware"),
    ("hardware.full_pwm_speed_mps", "Speed at PWM 255 (m/s)", "Calibration", 0.05, 1.0, 0.01, "Measure with a tape and stopwatch.", "hardware"),
    ("robot.track_width_m", "Track width (m)", "Calibration", 0.1, 1.0, 0.01, "Effective, on sand: affects turning.", "both"),
    ("mission.arrival_tol_m", "Arrival tolerance (m)", "Mission", 0.03, 0.5, 0.01, "", "both"),
    ("mission.heading_tol_deg", "Heading tolerance (deg)", "Mission", 1, 20, 1, "", "both"),
]
TOGGLES = [
    ("hardware.swap_sides", "Swap left/right", "hardware"),
    ("hardware.invert_left", "Invert left side", "hardware"),
    ("hardware.invert_right", "Invert right side", "hardware"),
    ("hardware.invert_turn", "Invert steering only", "hardware"),
    ("camera.rotate_180", "Camera mounted upside down", "both"),
    ("lidar.mirror", "LiDAR angles run clockwise", "both"),
]
FEATURES = ["camera", "imu", "encoders", "ekf", "lidar", "mechanism"]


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


class App:
    def __init__(self, cfg, io, profile=None, stage=None, log_dir=None):
        self.cfg, self.io = cfg, io
        self.profile = profile or cfg["profile"]
        self.lock = threading.RLock()
        self.log_dir = log_dir or os.path.join(ROOT, "logs")
        self.logger = RunLogger(self.log_dir, cfg["stage"], self.profile)
        self.core = AutonomyCore(cfg, logger=self.logger)
        self.dashboard = None
        self.selftest = None
        self.raw_pwm = None
        self.health = {}
        self._health_t = 0.0
        self.last_frame = None
        self.loop_hz = 0.0
        self._run = False
        self.notes = []
        from .selftest import SelfTest
        self.selftest = SelfTest(self)

    # ------------------------------------------------------------------ loop
    def tick(self):
        with self.lock:
            frame = self.io.read_frame()
            self.last_frame = frame
            cmd = self.core.step(frame)
            if self.raw_pwm and time.time() < self.raw_pwm[2] and not frame.manual and hasattr(self.io, "motor") and self.io.motor:
                self.io.motor.set_pwm(self.raw_pwm[0], self.raw_pwm[1])           # self-test: slot-level PWM, bypasses mixer
                cmd.mech_action = None
            else:
                self.io.apply(cmd)
            if time.time() - self._health_t > 0.5:
                self._health_t = time.time()
                try:
                    self.health = self.io.health()
                except Exception as e:
                    self.health = {"problems": [repr(e)]}
        return cmd

    def run_forever(self, hz=20.0):
        self._run = True
        period = 1.0 / hz
        n, t0 = 0, time.time()
        while self._run:
            t = time.time()
            self.tick()
            n += 1
            if time.time() - t0 > 2:
                self.loop_hz, n, t0 = n / (time.time() - t0), 0, time.time()
            time.sleep(max(0.0, period - (time.time() - t)))

    def shutdown(self):
        self._run = False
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
                ids = [int(x) for x in str(arg).replace(" ", "").split(",") if x != ""]
                self.set_param("mission.tour", ids)
                self.rebuild()
            elif name == "set_mode":
                self.set_param("mission.mode", str(arg))
                self.rebuild()
            elif name == "feature":
                self.set_param(f"features.{arg['name']}", bool(arg["on"]))
                self.rebuild()
            elif name == "reset_pose":
                c.ekf.__init__(self.cfg)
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
            if path == "search.turn_pwm" and value == 0:
                set_path(self.cfg, path, None)
                value = None
            if persist:
                self._persist(path, value)
            return value

    def _persist(self, path, value):
        f = os.path.join(ROOT, "config", "user_overrides.yaml")
        data = {}
        if os.path.exists(f):
            with open(f, "r", encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
        set_path(data.setdefault(self.profile, {}), path, copy.deepcopy(value))
        with open(f, "w", encoding="utf-8") as fh:
            fh.write("# written by the dashboard; one block per profile. Delete a line to go back to robot.yaml defaults.\n")
            yaml.safe_dump(data, fh, sort_keys=True)

    def rebuild(self, stage=None):
        """Re-create the core (new stage / feature set / tour) while keeping the IO connection."""
        with self.lock:
            if stage is not None:
                self.cfg["stage"] = int(stage)
                self._persist("stage", int(stage))
            new = load_config(profile=self.profile, stage=self.cfg["stage"])
            self.cfg.clear()
            self.cfg.update(new)
            if hasattr(self.io, "rebind"):
                self.io.rebind(self.cfg)
            self.logger.close()
            self.logger = RunLogger(self.log_dir, self.cfg["stage"], self.profile)
            self.core = AutonomyCore(self.cfg, logger=self.logger)
            self.core.estop = False
            self.core._event(f"core rebuilt: stage {self.cfg['stage']} features {self.cfg['features']}")

    # ------------------------------------------------------------------ snapshot for the dashboard
    def params(self):
        out = []
        for path, label, group, lo, hi, step, hint, prof in PARAMS:
            if prof != "both" and prof != self.profile:
                continue
            v = get_path(self.cfg, path)
            out.append(dict(path=path, label=label, group=group, min=lo, max=hi, step=step, hint=hint, value=0 if v is None else v))
        tg = [dict(path=p, label=l, value=bool(get_path(self.cfg, p))) for p, l, prof in TOGGLES if prof in ("both", self.profile)]
        return out, tg

    def snapshot(self):
        st = dict(self.core.status)
        p, tg = self.params()
        st.update(health=self.health, params=p, toggles=tg, selftest=self.selftest.snapshot(), loop_hz=round(self.loop_hz, 1),
                  tour=self.cfg["mission"]["tour"], roles=self.cfg["mission"]["roles"], stage_names=STAGE_NAMES, feature_names=FEATURES,
                  log=self.logger.recent[-15:], notes=self.notes[-5:], mission_cfg_mode=self.cfg["mission"]["mode"],
                  profile=self.profile)
        return st


STAGE_NAMES = ["0 bench only (no motion)", "1 camera", "2 + IMU", "3 + encoders", "4 + pose filter", "5 + LiDAR", "6 + mechanism & cycles"]
