"""AutonomyCore: one shared core used by the Webots controller, the real rover and the kinematic simulator.
Call step(frame) at your control rate; it returns a DriveCommand (m/s, rad/s + optional mechanism action)."""
import math
import time

import numpy as np

from . import navigator as nv
from .config import ROOT
from .ekf import PoseEKF, tag_fix
from .encoders import FAULT, EncoderHealth, EncoderOdometry
from .imu import ImuHeading
from .lidar_proc import OccupancyGrid, corridor_clearance, filter_scan
from .mathutil import Pose2D, clamp, wrap
from .mission import Mission
from .safety import SafetySupervisor
from .types import DriveCommand, SensorFrame
from .vision import CameraModel, TagDetector


class AutonomyCore:
    def __init__(self, cfg, camera=None, logger=None):
        self.cfg = cfg
        self.f = cfg["features"]
        self.logger = logger
        self.cam = camera or CameraModel.from_config(cfg, ROOT)
        self.detector = TagDetector(cfg, self.cam) if self.f["camera"] else None
        self.imu = ImuHeading(cfg)
        self.odo = EncoderOdometry(cfg)
        self.health = EncoderHealth(cfg)
        self.ekf = PoseEKF(cfg)
        self.grid = OccupancyGrid(cfg) if self.f["lidar"] else None
        self.safety = SafetySupervisor(cfg)
        self.nav = nv.Navigator(cfg)
        self.mission = Mission(cfg, self.nav)
        self.t_prev = None
        self.v_prev = self.w_prev = 0.0
        self.stall_t = 0.0
        self.obs_all = []
        self.last_image = None
        self.last_scan = None
        self.last_pose_world = None
        self.dist_total = 0.0
        self.status = {}
        self.fps_t, self.fps_n, self.fps = time.time(), 0, 0.0
        self.override = None          # dashboard "manual drive" (v, w, expires_t)
        self.estop = False
        self._prev_state = None
        self.events = []
        self.trail = []

    # ------------------------------------------------------------------ operator API
    def start(self, t=None):
        self.estop = False
        self.mission.start(self.t_prev or 0.0 if t is None else t)
        self._event("mission start")

    def stop(self):
        self.mission.stop()
        self._event("mission stop")

    def retry(self):
        self.mission.retry(self.t_prev or 0.0)
        self._event("retry")

    def emergency(self, on=True):
        self.estop = on
        if on:
            self.mission.stop()
        self._event("EMERGENCY STOP" if on else "emergency cleared")

    def _event(self, msg):
        self.events.append(msg)
        self.events = self.events[-60:]
        if self.logger:
            self.logger.event(self.t_prev or 0.0, msg)

    # ------------------------------------------------------------------ odometry
    def _odometry(self, frame, dt):
        T = self.cfg["robot"]["track_width_m"]
        cvl, cvr = self.v_prev - self.w_prev * T / 2, self.v_prev + self.w_prev * T / 2
        enc_ok = False
        if self.f["encoders"] and frame.wheel_pos is not None:
            enc_ok = self.odo.update(frame.wheel_pos, dt)
        cm = self.cfg["cmd_model"]
        if enc_ok:
            dyaw_imu = self.imu.delta if self.f["imu"] and self.imu.fresh(frame.t) else None
            self.health.update(frame.t, dt, cvl, cvr, self.odo, dyaw_imu)
        if enc_ok and self.health.state != FAULT:
            ds, dth_enc, src, scale = self.odo.ds, self.odo.dth, "enc", 1.0 / max(self.health.trust, 0.2)
        else:
            ds, dth_enc, src, scale = self.v_prev * cm["v_gain"] * dt, self.w_prev * cm["w_gain"] * dt, "cmd", 3.0
        if self.f["imu"] and self.imu.fresh(frame.t):
            dth = self.imu.delta
        else:
            dth = dth_enc
        return ds, dth, src, scale

    # ------------------------------------------------------------------ vision / localisation
    def _vision(self, frame, want):
        t = frame.t
        self.last_image = frame.image
        obs = self.detector.observe(frame.image, t, want_id=want)
        self.obs_all = obs
        ec = self.cfg["ekf"]
        for o in obs:
            m = self.cfg["markers"].get(o.id)
            if m is None:
                continue
            if o.range_m > ec["tag_max_range_m"] or o.view_angle > math.radians(ec["tag_max_view_angle_deg"]):
                continue
            fx, fy, fyaw = tag_fix(o, m)
            if self.f["imu"] and self.imu.raw is not None and o.range_m <= self.cfg["imu"]["offset_max_range_m"]:
                self.imu.zero_world(fyaw, weight=1.0 if self.imu.offset is None else None)
            self.ekf.update_tag((fx, fy, fyaw), o.range_m, t)

    # ------------------------------------------------------------------ main step
    def step(self, frame: SensorFrame) -> DriveCommand:
        t = frame.t
        dt = clamp(t - self.t_prev, 1e-3, 0.5) if self.t_prev is not None else 0.05
        self.t_prev = t
        self.fps_n += 1
        if time.time() - self.fps_t > 2.0:
            self.fps, self.fps_n, self.fps_t = self.fps_n / (time.time() - self.fps_t), 0, time.time()
        try:
            cmd = self._step(frame, t, dt)
        except Exception as e:                       # any bug must stop the rover, not freeze it moving
            self._event(f"core exception: {e!r}")
            self.mission.fault(f"core exception: {e!r}", t)
            self.v_prev = self.w_prev = 0.0
            self.safety.v_prev = self.safety.w_prev = 0.0
            cmd = DriveCommand(reason="exception")
            self.status["error"] = repr(e)
        return cmd

    def _step(self, frame, t, dt):
        f = self.f
        # ---- sensors
        if f["imu"]:
            self.imu.update(frame.imu_yaw, frame.imu_ok, t)
        ds, dth, osrc, noise = self._odometry(frame, dt)
        self.dist_total += abs(ds)
        if self.ekf.initialised:
            self.ekf.predict(ds, dth, noise)
            if f["imu"] and self.imu.fresh(t) and self.imu.world_yaw is not None:
                self.ekf.update_yaw(self.imu.world_yaw)
        want = self.nav.target if (self.mission.running and self.mission.state == "GOTO") else None
        active_obs = None
        if f["camera"] and frame.image is not None and frame.image_new:
            self._vision(frame, want)
            active_obs = next((o for o in self.obs_all if o.id == want), None) if want is not None else None
        if frame.lidar is not None and frame.lidar_new and f["lidar"]:
            scan = filter_scan(frame.lidar, self.cfg)
            self.last_scan = scan
            self.safety.set_scan(scan)
            if self.ekf.initialised and self.grid is not None:
                self.grid.integrate(Pose2D(*self.ekf.x), scan.xy)
        elif frame.lidar is not None and frame.lidar_new:
            self.last_scan = filter_scan(frame.lidar, self.cfg)      # still shown on the dashboard, not used for control

        # ---- planning context
        pose_trusted = Pose2D(*self.ekf.x) if (f["ekf"] and self.ekf.trusted) else None
        hint = None
        if self.ekf.initialised and (t - self.ekf.last_tag_t) < self.cfg["search"]["hint_max_age_s"] and self.ekf.pos_std < self.cfg["search"]["hint_max_std_m"]:
            hint = Pose2D(*self.ekf.x)
        marker = self.cfg["markers"].get(self.nav.target) if self.nav.target is not None else None
        c = nv.make_ctx(t=t, dt=dt, obs=active_obs, ds=ds, dth=dth, pose=pose_trusted, hint_pose=hint, marker=marker,
                        blocked=self.safety.info.get("blocked", False), grid=self.grid,
                        map_ok=bool(f["ekf"] and pose_trusted is not None and marker is not None and self.cfg["mission"].get("use_map", True)),
                        avoid_ok=bool(f["lidar"] and pose_trusted is not None and self.grid is not None),
                        fov=self.cam.hfov, imu=bool(f["imu"]))
        # ---- mission
        if self.estop:
            raw = DriveCommand(reason="estop")
        elif self.override is not None and t < self.override[2]:
            raw = DriveCommand(self.override[0], self.override[1], reason="manual drive (dashboard)")
        elif not f["motion"]:
            raw = DriveCommand(reason="stage 0: motion disabled")
        else:
            raw = self.mission.step(c, frame.mech, frame.manual, t)
        # stall watchdog (stage 3+): wheel commanded but not turning
        if f["encoders"] and self.health.state == FAULT and abs(self.v_prev) + abs(self.w_prev) > 0.02:
            self.stall_t += dt
            if self.stall_t > 3.0 and self.mission.running:
                self.mission.fault(f"wheel stalled ({self.health.stalled})", t)
        else:
            self.stall_t = 0.0
        # ---- safety (outranks everything) and trapezoidal ramps
        if self.estop:
            frame = SensorFrame(**{**frame.__dict__, "estop": True})
        out = self.safety.filter(t, dt, raw, frame)
        self.v_prev, self.w_prev = out.v, out.w
        self._publish(frame, t, out, raw, osrc)
        return out

    # ------------------------------------------------------------------ telemetry
    def _publish(self, frame, t, out, raw, osrc):
        ms = self.mission.state
        if ms != self._prev_state:
            self._event(f"mission {self._prev_state} -> {ms}" + (f" ({self.mission.reason})" if self.mission.reason else ""))
            self._prev_state = ms
        e = self.ekf
        if e.initialised and (not self.trail or math.hypot(e.x[0] - self.trail[-1][0], e.x[1] - self.trail[-1][1]) > 0.08):
            self.trail = (self.trail + [(float(e.x[0]), float(e.x[1]))])[-600:]
        scan_age = (t - self.last_scan.t) if self.last_scan is not None else None
        fwd = None
        if self.last_scan is not None:
            fwd = corridor_clearance(self.last_scan.xy, 1, self.cfg["robot"]["width_m"] / 2 + 0.05, 6.0, 2, start=self.cfg["robot"]["length_m"] / 2)
        self.status = dict(
            t=round(t, 2), stage=self.cfg["stage"], profile=self.cfg["profile"], features=dict(self.f),
            mission=ms, mission_mode=self.mission.mode, step=self.mission.idx, steps=len(self.mission.plan),
            target=self.nav.target, nav=self.nav.mode, nav_info=self.nav.info, reason=self.mission.reason or out.reason,
            tags=[dict(id=o.id, range=round(o.range_m, 2), bearing=round(math.degrees(o.bearing), 1),
                       px=[round(o.center_px[0]), round(o.center_px[1])], q=round(o.quality, 1)) for o in self.obs_all],
            cmd=dict(v=round(out.v, 3), w=round(out.w, 3), want_v=round(raw.v, 3), want_w=round(raw.w, 3), pwm=raw.pwm_override),
            odo=osrc, dist_total=round(self.dist_total, 2),
            pose=dict(x=round(e.x[0], 3), y=round(e.x[1], 3), yaw=round(e.x[2], 3), std=round(e.pos_std, 3) if e.initialised else None,
                      trusted=bool(e.trusted), n_tag=e.accepted, rejected=e.rejected) if e.initialised else None,
            truth=frame.truth, imu=dict(ok=self.imu.fresh(t), raw=self.imu.raw, offset=self.imu.offset, world=self.imu.world_yaw),
            enc=dict(state=self.health.state, reason=self.health.reason, trust=round(self.health.trust, 2)) if self.f["encoders"] else None,
            lidar=dict(age=scan_age, front=fwd, pts=0 if self.last_scan is None else len(self.last_scan.xy)),
            safety=dict(limit=self.safety.info["limit"], clearance=self.safety.info["clearance"], blocked=self.safety.info["blocked"]),
            mech=dict(state=frame.mech.state, seq=frame.mech.seq, action=frame.mech.action, result=frame.mech.result),
            manual=frame.manual, link=frame.link_ok, estop=self.estop, fps=round(self.fps, 1),
            vision_backend=self.detector.backend if self.detector else None, vision_pass=self.detector.last_pass if self.detector else None,
            events=self.events[-12:])
        if self.logger:
            self.logger.sample(t, {k: v for k, v in self.status.items() if k not in ("events", "features")})
