"""Small kinematic simulator that drives the SAME core and vision code as Webots/hardware.

It exists so every stage can be regression-tested without Webots (python -m unittest) and so the
stage exit tests can be rehearsed quickly.  It is not a substitute for sand tests: slip is a crude
multiplicative model (review item 16).
"""
import math

import cv2
import numpy as np

from ..mathutil import wrap
from ..types import DriveCommand, LidarScan, MechStatus, SensorFrame
from ..vision import CameraModel, render_tag_image


class KinSim:
    def __init__(self, cfg, seed=0, start=None):
        self.cfg = cfg
        self.rng = np.random.default_rng(seed)
        s = cfg["sim"]
        p = start or cfg["start_pose"]
        self.x, self.y, self.yaw = p["x"], p["y"], p["yaw"]
        self.t = 0.0
        self.vl = self.vr = 0.0          # lagged nominal wheel rim speeds
        self.wl = self.wr = 0.0          # wheel angles (encoders)
        sg = s["wheel_gain_sigma"]
        self.gain_l, self.gain_r = 1 + sg * self.rng.standard_normal(), 1 + sg * self.rng.standard_normal()
        self.stall_left = self.stall_right = False
        self.obstacles = [dict(o) for o in s["obstacles"]]
        self.imu_offset = math.radians(cfg.get("webots", {}).get("imu_yaw_offset_deg", 37.0))
        self.cam = CameraModel.from_config(cfg)
        self._tags = {}
        self.min_dist_to_obstacle = 1e9
        self.hidden = set()                # marker ids not rendered (tests: tag hidden / occluded)
        self.collided = False

    # ------------------------------------------------------------ dynamics
    def step(self, dt, cmd):
        rb = self.cfg["robot"]
        s = self.cfg["sim"]
        T = rb["track_width_m"]
        vl_c = cmd.v - cmd.w * T / 2.0
        vr_c = cmd.v + cmd.w * T / 2.0
        a = min(1.0, dt / max(s["motor_lag_s"], 1e-3))
        self.vl += a * (vl_c - self.vl)
        self.vr += a * (vr_c - self.vr)
        r = rb["wheel_radius_m"]
        vl_eff = 0.0 if self.stall_left else self.vl
        vr_eff = 0.0 if self.stall_right else self.vr
        self.wl += vl_eff / r * dt
        self.wr += vr_eff / r * dt
        ml, mr = vl_eff * self.gain_l, vr_eff * self.gain_r
        v = (ml + mr) / 2.0
        w = (mr - ml) / T * s["turn_slip"]
        self.x += v * math.cos(self.yaw + w * dt / 2) * dt
        self.y += v * math.sin(self.yaw + w * dt / 2) * dt
        self.yaw = wrap(self.yaw + w * dt)
        self.t += dt
        # collision bookkeeping for tests
        for ox, oy, orad in self._circles():
            d = math.hypot(self.x - ox, self.y - oy) - orad
            self.min_dist_to_obstacle = min(self.min_dist_to_obstacle, d)
            if d < 0.5 * min(rb["length_m"], rb["width_m"]) * 0.8:
                self.collided = True

    def _circles(self):
        out = [(o["x"], o["y"], o["r"]) for o in self.obstacles]
        out += [(m["x"], m["y"], self.cfg["sim"]["pole_radius_m"]) for m in self.cfg["markers"].values()]
        return out

    # ------------------------------------------------------------ camera
    def _tag_bitmap(self, tag_id):
        if tag_id not in self._tags:
            self._tags[tag_id] = render_tag_image(tag_id, 160)
        return self._tags[tag_id]

    def render_camera(self):
        cam, cc = self.cam, self.cfg["camera"]
        img = np.full((cam.height, cam.width), 150, np.uint8)
        psi, th = self.yaw, math.radians(cc["pitch_deg"])
        C = np.array([self.x + math.cos(psi) * cc["x_m"] - math.sin(psi) * cc["y_m"],
                      self.y + math.sin(psi) * cc["x_m"] + math.cos(psi) * cc["y_m"], cc["z_m"]])
        fwd = np.array([math.cos(psi) * math.cos(th), math.sin(psi) * math.cos(th), -math.sin(th)])
        right = np.array([math.sin(psi), -math.cos(psi), 0.0])
        down = np.cross(fwd, right)
        for mid, m in self.cfg["markers"].items():
            if mid in self.hidden:
                continue
            bmp, b = self._tag_bitmap(mid)
            N = bmp.shape[0]
            size_px = N - 2 * b
            s = m.get("size_m", self.cfg["vision"]["tag_size_m"])
            nrm = np.array([math.cos(m["normal_yaw"]), math.sin(m["normal_yaw"]), 0.0])
            tx = np.array([-nrm[1], nrm[0], 0.0])
            ty = np.array([0.0, 0.0, -1.0])
            P0 = np.array([m["x"], m["y"], m["center_z"]])
            src, dst, ok = [], [], True
            for (u, v) in [(0, 0), (N, 0), (N, N), (0, N)]:
                pw = P0 + tx * ((u - N / 2) / size_px * s) + ty * ((v - N / 2) / size_px * s)
                d = pw - C
                zc = d @ fwd
                if zc < 0.15:
                    ok = False
                    break
                src.append([u, v])
                dst.append([cam.fx * (d @ right) / zc + cam.cx, cam.fy * (d @ down) / zc + cam.cy])
            if not ok or (nrm @ (C - P0)) <= 0:        # behind the camera or seen from behind
                continue
            dst = np.array(dst, np.float32)
            if dst[:, 0].max() < 0 or dst[:, 0].min() > cam.width or dst[:, 1].max() < 0 or dst[:, 1].min() > cam.height:
                continue
            H = cv2.getPerspectiveTransform(np.array(src, np.float32), dst)
            warped = cv2.warpPerspective(bmp, H, (cam.width, cam.height), flags=cv2.INTER_AREA)
            mask = cv2.warpPerspective(np.full_like(bmp, 255), H, (cam.width, cam.height), flags=cv2.INTER_NEAREST)
            img = np.where(mask > 0, warped, img)
        img = cv2.GaussianBlur(img, (0, 0), 0.8)
        noise = self.rng.normal(0, 3.0, img.shape)
        return np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)

    # ------------------------------------------------------------ lidar
    def lidar_scan(self):
        lc = self.cfg["lidar"]
        n = 400
        ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
        ox = self.x + math.cos(self.yaw) * lc["x_m"] - math.sin(self.yaw) * lc["y_m"]
        oy = self.y + math.sin(self.yaw) * lc["x_m"] + math.cos(self.yaw) * lc["y_m"]
        wa = self.yaw + ang
        dx, dy = np.cos(wa), np.sin(wa)
        a = self.cfg["sim"]["arena"]
        xmin, xmax = a["cx"] - a["w"] / 2, a["cx"] + a["w"] / 2
        ymin, ymax = a["cy"] - a["h"] / 2, a["cy"] + a["h"] / 2
        with np.errstate(divide="ignore", invalid="ignore"):
            tx = np.where(dx > 0, (xmax - ox) / dx, np.where(dx < 0, (xmin - ox) / dx, np.inf))
            ty = np.where(dy > 0, (ymax - oy) / dy, np.where(dy < 0, (ymin - oy) / dy, np.inf))
        rng = np.minimum(tx, ty)
        for cx, cy, r in self._circles():
            fx, fy = ox - cx, oy - cy
            b = fx * dx + fy * dy
            c = fx * fx + fy * fy - r * r
            disc = b * b - c
            hit = disc >= 0
            t0 = np.where(hit, -b - np.sqrt(np.where(hit, disc, 0)), np.inf)
            rng = np.where(hit & (t0 > 0.0), np.minimum(rng, t0), rng)
        rng = rng + self.rng.normal(0, 0.01, n)
        valid = (rng > lc["min_range_m"]) & (rng < lc["max_range_m"])
        pts = np.stack([rng * np.cos(ang), rng * np.sin(ang)], 1)[valid]
        # sensor frame -> robot frame
        yaw = math.radians(lc["yaw_deg"])
        c, s = math.cos(yaw), math.sin(yaw)
        pts = pts @ np.array([[c, s], [-s, c]]) + np.array([lc["x_m"], lc["y_m"]])
        return LidarScan(t=self.t, xy=pts, n_raw=n)


class SimMechanism:
    def __init__(self, cfg):
        self.cfg = cfg
        self.state, self.seq, self.action, self.result, self.t_end = "idle", 0, "", "", 0.0

    def request(self, action, seq, t):
        if self.state == "busy" and seq != self.seq:
            return
        if seq == self.seq and self.action == action:
            return                                   # duplicate request: ignore (no replay)
        d = self.cfg["mechanism"]["sim_dump_s"] if action == "DUMP" else self.cfg["mechanism"]["sim_arm_s"]
        self.state, self.seq, self.action, self.result, self.t_end = "busy", seq, action, "", t + d

    def status(self, t):
        if self.state == "busy" and t >= self.t_end:
            self.state, self.result = "idle", "DONE"
        return MechStatus(self.state, self.seq, self.action, self.result)


class SimIO:
    """Adapter with the same shape as the Webots and hardware adapters."""

    def __init__(self, cfg, seed=0, start=None, mechanism=True):
        self.cfg = cfg
        self.sim = KinSim(cfg, seed, start)
        self.mech = SimMechanism(cfg) if mechanism else None
        s = cfg["sim"]
        self._next_cam = 0.0
        self._next_lidar = 0.0
        self.cam_dt, self.lidar_dt = 1.0 / s["camera_hz"], 1.0 / s["lidar_hz"]
        self.manual = False
        self.last_cmd = DriveCommand()

    @property
    def t(self):
        return self.sim.t

    def apply(self, cmd):
        self.last_cmd = cmd
        if cmd.mech_action and self.mech:
            self.mech.request(cmd.mech_action, cmd.mech_seq, self.sim.t)

    def advance(self, dt):
        cmd = DriveCommand() if self.manual else self.last_cmd
        self.sim.step(dt, cmd)

    def read_frame(self):
        sm, cfg = self.sim, self.cfg
        f = SensorFrame(t=sm.t, manual=self.manual)
        if sm.t >= self._next_cam:
            self._next_cam = sm.t + self.cam_dt
            f.image, f.image_new = sm.render_camera(), True
        if sm.t >= self._next_lidar:
            self._next_lidar = sm.t + self.lidar_dt
            f.lidar, f.lidar_new = sm.lidar_scan(), True
        drift = cfg["sim"]["imu_drift_rad_s"] * sm.t
        f.imu_yaw = wrap(sm.yaw + sm.imu_offset + drift + sm.rng.normal(0, cfg["sim"]["imu_noise_rad"]))
        f.imu_ok = True
        f.wheel_pos = (sm.wl, sm.wr)
        f.mech = self.mech.status(sm.t) if self.mech else MechStatus()
        f.truth = (sm.x, sm.y, sm.yaw)
        return f


def _sim_health(self):
    return dict(motor=dict(connected=False, link_ok=True, ch5=None, rc_valid=False, manual=self.manual, sent_pwm=None, acks=0, errs=0, last_err=""),
                lidar=dict(connected=True, scan_hz=round(1 / self.lidar_dt, 1), imu_hz=20.0, bytes_per_s=0, pts_last=400, age_s=0.0, status=["kinematic sim"], net=[]),
                camera=dict(connected=True, ok=True), mechanism=dict(connected=self.mech is not None), problems=[])


SimIO.health = _sim_health
SimIO.raw_scan = lambda self: None
SimIO.raw_imu = lambda self: None
SimIO.emergency_stop = lambda self: setattr(self, "last_cmd", DriveCommand())
SimIO.close = lambda self: None


def _rebind(self, cfg):
    self.cfg = cfg
    if self.mech:
        self.mech.cfg = cfg


SimIO.rebind = _rebind


def run(core, io, seconds, dt=0.05, until=None):
    """Fixed-step loop. Returns the list of (t, status) samples taken once a second."""
    n = int(seconds / dt)
    log = []
    for i in range(n):
        io.advance(dt)
        frame = io.read_frame()
        cmd = core.step(frame)
        io.apply(cmd)
        if i % int(1 / dt) == 0:
            log.append((frame.t, dict(core.status)))
        if until and until(core, io):
            break
    return log
