"""Small kinematic simulator that drives the SAME core and vision code as Webots/hardware.

It exists so every stage can be regression-tested without Webots (python -m unittest) and so the
stage exit tests can be rehearsed quickly.  It is not a substitute for sand tests: slip is a crude
multiplicative model (review item 16).
"""
import copy
import math

import cv2
import numpy as np

from ..mathutil import wrap
from ..imu import G
from ..types import DepthFrame, DriveCommand, ImuSample, LidarScan, MechStatus, SensorFrame
from ..vision import CameraModel, render_tag_image
from .tag_errors import bend
from .pile import DumpWatch


class KinSim:
    def __init__(self, cfg, seed=0, start=None):
        self.cfg = cfg
        self.rng = np.random.default_rng(seed)
        s = cfg["sim"]
        p = start or cfg["start_pose"]
        self.x, self.y, self.yaw = p["x"], p["y"], p["yaw"]
        self.t = 0.0
        self.vl = self.vr = 0.0          # lagged nominal wheel rim speeds
        self.wl = self.wr = 0.0          # wheel angles (encoders), left/right means
        self.wheel = [0.0, 0.0, 0.0, 0.0]   # FL FR RL RR cumulative wheel angles
        self.traction = [1.0, 1.0, 1.0, 1.0]   # per-wheel grip (<1 = that wheel spins without pushing the chassis)
        self.slip_factor = 1.0           # global loss of forward speed (sand)
        self.v_true = 0.0
        self.w_true = 0.0
        self.a_f = 0.0
        self.a_l = 0.0
        self.pitch_extra = 0.0
        self.roll_extra = 0.0
        sg = s["wheel_gain_sigma"]
        self.gain_l, self.gain_r = 1 + sg * self.rng.standard_normal(), 1 + sg * self.rng.standard_normal()
        self.stall_left = self.stall_right = False
        self.shake = 0.0                   # fault switch: somebody carries the rover, its IMU shakes (RMS, m/s^2)
        self.motors_dead = False           # fault switch: commands are accepted, the motors do nothing (flat battery, dead link)
        self.acc_bias = (0.0, 0.0)         # fault switch: extra accelerometer bias, robot frame (x, y), m/s^2
        self.imu_yaw_acc = 0.0
        self.yaw_start = self.yaw
        self.terrain = None                # sim.terrain (autonomy/sim/terrain.py): built by sync_world; None = the flat world of old
        self.sync_world(cfg)
        self.crater_falls = 0
        self._in_crater = False
        self.imu_offset = math.radians(cfg.get("webots", {}).get("imu_yaw_offset_deg", 37.0))
        self.cam = self._true_cam(cfg)
        self._tags = {}
        self.min_dist_to_obstacle = 1e9
        self.hidden = set()                # marker ids not rendered (tests: tag hidden / occluded)
        self.collided = False
        self.nrng = np.random.default_rng(seed + 104729)    # sensor noise that did not exist before (encoders, LiDAR dropout, flat-world depth): own stream, the old seeded runs stay identical
        self.erng = np.random.default_rng(seed + 7919)      # arena-edge effects (own stream: the old seeded runs stay identical)
        self.spectators = self._make_spectators()
        if self.terrain is not None:
            _terrain_init(self)

    # ------------------------------------------------------------ arena edge: acrylic walls, raised platform, spectators
    def _rect(self):
        a = self.cfg["sim"]["arena"]
        return a["cx"] - a["w"] / 2, a["cx"] + a["w"] / 2, a["cy"] - a["h"] / 2, a["cy"] + a["h"] / 2

    @property
    def acrylic(self):
        return str(self.cfg["sim"].get("walls", "solid")).lower() == "acrylic"

    def _make_spectators(self):
        n = int(self.cfg["sim"].get("spectators", 0) or 0)
        x0, x1, y0, y1 = self._rect()
        out = []
        for _ in range(n):
            side = int(self.erng.integers(4))
            off = float(self.erng.uniform(0.35, 1.5))               # beyond the wall
            sp = float(self.erng.uniform(0.2, 0.8)) * (1 if self.erng.random() < 0.5 else -1)
            if side in (0, 1):                                      # south / north: walk along x
                y = y0 - off if side == 0 else y1 + off
                out.append(dict(x=float(self.erng.uniform(x0, x1)), y=y, r=0.22, h=1.7, vx=sp, vy=0.0))
            else:
                x = x0 - off if side == 2 else x1 + off
                out.append(dict(x=x, y=float(self.erng.uniform(y0, y1)), r=0.22, h=1.7, vx=0.0, vy=sp))
        return out

    def _move_spectators(self, dt):
        x0, x1, y0, y1 = self._rect()
        for p in self.spectators:
            p["x"] += p["vx"] * dt
            p["y"] += p["vy"] * dt
            if p["vx"] and not (x0 - 1.5 <= p["x"] <= x1 + 1.5):
                p["vx"] = -p["vx"]
            if p["vy"] and not (y0 - 1.5 <= p["y"] <= y1 + 1.5):
                p["vy"] = -p["vy"]

    @staticmethod
    def _true_cam(cfg):
        """The camera the simulator renders: the configured one unless sim.camera_true says the real lens / mount differ."""
        ct = cfg["sim"].get("camera_true") or {}
        c = cfg["camera"]
        cam = CameraModel.from_fov(c["width"], c["height"], float(ct["hfov_rad"])) if ct.get("hfov_rad") else CameraModel.from_config(cfg)
        cam.cx += float(ct.get("cx_shift_px", 0.0))          # a principal point that is not at the image centre (calibration sweep, tools/calib_sweep.py)
        cam.cy += float(ct.get("cy_shift_px", 0.0))
        return cam

    @property
    def cam_cfg(self):
        """camera.* as the simulator really has it (mount height / pitch / position may differ from the config: sim.camera_true)."""
        ct = self.cfg["sim"].get("camera_true") or {}
        cc = {**self.cfg["camera"], **{k: v for k, v in ct.items() if k in ("z_m", "pitch_deg", "x_m", "y_m")}}
        cc["yaw_deg"] = float(ct.get("yaw_deg", 0.0))        # the simulated camera points straight ahead unless sim.camera_true says otherwise (camera.yaw_deg is the CONFIG's belief)
        return cc

    # ------------------------------------------------------------ dynamics
    def step(self, dt, cmd):
        rb = self.cfg["robot"]
        s = self.cfg["sim"]
        T = rb["track_width_m"]
        vl_c = cmd.v - cmd.w * T / 2.0
        vr_c = cmd.v + cmd.w * T / 2.0
        if s.get("turn_sign", 1) < 0:                      # test: the sides are wired the other way round (turns opposite to the command)
            vl_c, vr_c = vr_c, vl_c
        if self.motors_dead:
            vl_c = vr_c = 0.0
        a = min(1.0, dt / max(s["motor_lag_s"], 1e-3))
        self.vl += a * (vl_c - self.vl)
        self.vr += a * (vr_c - self.vr)
        r = rb["wheel_radius_m"]
        vl_eff = 0.0 if self.stall_left else self.vl
        vr_eff = 0.0 if self.stall_right else self.vr
        spin = [vl_eff, vr_eff, vl_eff, vr_eff]
        for i in range(4):
            self.wheel[i] += spin[i] / r * dt
        self.wl = (self.wheel[0] + self.wheel[2]) / 2
        self.wr = (self.wheel[1] + self.wheel[3]) / 2
        tr = self.traction
        ml = (spin[0] * tr[0] + spin[2] * tr[2]) / 2 * self.gain_l
        mr = (spin[1] * tr[1] + spin[3] * tr[3]) / 2 * self.gain_r
        v = (ml + mr) / 2.0 * self.slip_factor
        w = (mr - ml) / T * s["turn_slip"]
        if self.terrain is not None:
            v, w = _terrain_grip(self, v, w)
            prev = (self.x, self.y, self.yaw)
        self.a_f = (v - self.v_true) / max(dt, 1e-3)
        self.a_l = v * w
        self.v_true, self.w_true = v, w
        self.imu_yaw_acc += s.get("imu_yaw_scale", 1.0) * w * dt          # what a mis-scaled IMU heading would have integrated
        self.x += v * math.cos(self.yaw + w * dt / 2) * dt
        self.y += v * math.sin(self.yaw + w * dt / 2) * dt
        self.yaw = wrap(self.yaw + w * dt)
        self.t += dt
        if self.terrain is not None:
            _terrain_contact(self, dt, prev)
        if self.spectators:
            self._move_spectators(dt)
        # collision bookkeeping for tests
        for ox, oy, orad in self._circles():
            d = math.hypot(self.x - ox, self.y - oy) - orad
            self.min_dist_to_obstacle = min(self.min_dist_to_obstacle, d)
            if d < 0.5 * min(rb["length_m"], rb["width_m"]) * 0.8:
                self.collided = True
        lim = 0.5 * min(rb["length_m"], rb["width_m"]) * 0.8
        for b in self.boxes:
            d = box_distance(b, self.x, self.y)
            self.min_dist_to_obstacle = min(self.min_dist_to_obstacle, d)
            if d < lim:
                self.collided = True
        if s.get("collide_walls"):        # the room's own walls count as a collision too (garage runs)
            x0, x1, y0, y1 = self._rect()
            dw = min(self.x - x0, x1 - self.x, self.y - y0, y1 - self.y)
            self.min_dist_to_obstacle = min(self.min_dist_to_obstacle, dw)
            if dw < lim:
                self.collided = True
        inside = any(math.hypot(self.x - c["x"], self.y - c["y"]) < c["r"] * 0.9 for c in self.craters)
        if inside and not self._in_crater:
            self.crater_falls += 1
        self._in_crater = inside

    def sync_world(self, cfg):
        """(Re)load rocks, craters and the TRUE tag poses from the config. The true tags differ slightly from the map
        the rover believes in (setup variance, sim.marker_noise_*)."""
        s = cfg["sim"]
        self.obstacles = [dict(o) for o in s["obstacles"]]
        self.craters = [dict(o) for o in s.get("craters", [])]
        self.boxes = [dict(b) for b in (s.get("boxes") or [])]      # garage furniture: axis-aligned boxes (x, y = centre, w, h = size, height)
        if (s.get("terrain") or {}).get("enabled"):
            from .terrain import Terrain
            self.terrain = Terrain.from_config(cfg)
            self.obstacles += [dict(o) for o in self.terrain.rocks]           # rocks of the terrain preset stand on the ground
        else:
            self.terrain = None
        self.truth_markers = copy.deepcopy(dict(cfg["markers"]))
        rs = np.random.default_rng(int(self.rng.integers(0, 1 << 30)))
        for m in self.truth_markers.values():
            m["x"] += rs.normal(0, s.get("marker_noise_m", 0.02))
            m["y"] += rs.normal(0, s.get("marker_noise_m", 0.02))
            m["normal_yaw"] += math.radians(rs.normal(0, s.get("marker_noise_deg", 1.0)))

    def self_parts_world(self, lidar=False):
        """sim.self_parts (robot frame) -> [(x, y, r, z0, z1)] in the world. Only drawn into the sensors, they never collide."""
        out = []
        c, s_ = math.cos(self.yaw), math.sin(self.yaw)
        for p in self.cfg["sim"].get("self_parts") or []:
            if lidar and not p.get("lidar", True):
                continue
            out.append((self.x + c * p["x"] - s_ * p["y"], self.y + s_ * p["x"] + c * p["y"], float(p.get("r", 0.05)),
                        float(p.get("z0", 0.0)), float(p.get("z1", 0.5))))
        return out

    def _circles(self):
        out = [(o["x"], o["y"], o["r"]) for o in self.obstacles]
        out += [(m["x"], m["y"], self.cfg["sim"]["pole_radius_m"]) for m in self.truth_markers.values()]
        return out

    # ------------------------------------------------------------ camera
    def _tag_bitmap(self, tag_id):
        if tag_id not in self._tags:
            self._tags[tag_id] = render_tag_image(tag_id, 160)
        return self._tags[tag_id]

    def render_rear(self):
        """The picture of the camera that looks backwards (sim.rear_camera), with the mount and lens it REALLY has: camera_rear, changed by sim.camera_rear_true."""
        cc = {**self.cfg["camera_rear"], **(self.cfg["sim"].get("camera_rear_true") or {})}
        return self.render_camera(CameraModel.from_fov(int(cc["width"]), int(cc["height"]), float(cc["hfov_rad"])), cc)

    def render_camera(self, cam=None, cc=None):
        rear = cam is not None
        cam, cc = (cam, cc) if rear else (self.cam, self.cam_cfg)
        img = np.full((cam.height, cam.width), 150, np.uint8)
        if self.cfg["sim"].get("floor_texture") and not rear:
            img = self.floor_texture(img) if self.terrain is None else _terrain_floor(self, img)
        psi, th = self.yaw, math.radians(cc["pitch_deg"])
        C = np.array([self.x + math.cos(psi) * cc["x_m"] - math.sin(psi) * cc["y_m"],
                      self.y + math.sin(psi) * cc["x_m"] + math.cos(psi) * cc["y_m"], cc["z_m"]])
        pc = psi + math.radians(cc.get("yaw_deg", 0.0))                      # the camera points this far off the rover's front (camera.yaw_deg)
        fwd = np.array([math.cos(pc) * math.cos(th), math.sin(pc) * math.cos(th), -math.sin(th)])
        right = np.array([math.sin(pc), -math.cos(pc), 0.0])
        down = np.cross(fwd, right)
        if self.terrain is not None:                                         # the camera rides on the tilted body
            C, right, down, fwd = _cam_world(self, cc)
        for mid, m in self.truth_markers.items():
            if mid in self.hidden:
                continue
            bmp, b = self._tag_bitmap(mid)
            N = bmp.shape[0]
            size_px = N - 2 * b
            s = (self.cfg["sim"].get("camera_true") or {}).get("tag_size_m") or m.get("size_m", self.cfg["vision"]["tag_size_m"])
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
        k = float(self.cfg["sim"].get("lens_error_k", 0.0) or 0.0)
        if k and not rear:                                                   # fault switch: lens curvature the camera model does not know
            img = bend(img, cam, k)
        img = cv2.GaussianBlur(img, (0, 0), 0.8)
        noise = (self.nrng if rear else self.rng).normal(0, self.noise("camera_px_sigma"), img.shape)
        return np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)

    # ------------------------------------------------------------ lidar
    def noise(self, key):
        """sim.noise.<key> (sensor noise of the simulated devices; every default is in config/robot.yaml)."""
        return float(self.cfg["sim"]["noise"][key])

    def lidar_scan(self):
        if self.terrain is not None:
            return _lidar_scan_terrain(self)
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
        if self.acrylic:                                   # clear acrylic: most beams pass through (a few reflect)
            refl = self.erng.random(n) < float(self.cfg["sim"].get("acrylic_reflect", 0.08))
            rng = np.where(refl, rng, np.inf)
        for cx, cy, r in self._circles() + [(p["x"], p["y"], p["r"]) for p in self.spectators] + [q[:3] for q in self.self_parts_world(True)]:
            fx, fy = ox - cx, oy - cy
            b = fx * dx + fy * dy
            c = fx * fx + fy * fy - r * r
            disc = b * b - c
            hit = disc >= 0
            t0 = np.where(hit, -b - np.sqrt(np.where(hit, disc, 0)), np.inf)
            rng = np.where(hit & (t0 > 0.0), np.minimum(rng, t0), rng)
        for b in self.boxes:
            rng = np.minimum(rng, ray_box_xy(ox, oy, dx, dy, b))
        rng = rng + self.rng.normal(0, self.noise("lidar_range_sigma_m"), n)
        drop = self.noise("lidar_dropout")
        if drop > 0.0:                                     # a few beams return nothing (dark / glancing surface)
            rng = np.where(self.nrng.random(n) < drop, np.inf, rng)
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
        self.arm = None                              # 4-DOF arm with soil and current sensors (autonomy/arm/sim.py), only with arm.enabled
        if (cfg.get("arm") or {}).get("enabled"):
            from ..arm.sim import SimArm
            self.arm = SimArm(cfg)

    def request(self, action, seq, t):
        if self.state == "busy" and seq != self.seq:
            return
        if seq == self.seq and self.action == action:
            return                                   # duplicate request: ignore (no replay)
        d = self.cfg["mechanism"]["sim_dump_s"] if action == "DUMP" else self.cfg["mechanism"]["sim_arm_s"]
        self.state, self.seq, self.action, self.result, self.t_end = "busy", seq, action, "", t + d

    def arm_command(self, servo_deg, speed_dps):
        if self.arm is not None:
            self.arm.command(servo_deg, speed_dps)

    def status(self, t, drive=(0.0, 0.0)):
        if self.state == "busy" and t >= self.t_end:
            self.state, self.result = "idle", "DONE"
        fb = None
        if self.arm is not None:
            self.arm.advance(t, drive)
            fb = self.arm.feedback()
        return MechStatus(self.state, self.seq, self.action, self.result, arm=fb)


def _dual_frame(self, f):
    """sim.dual_imu: frame.imu comes from the IMU imu.source names (bno055 | realsense | fused = the two fused); no sample = no IMU."""
    b = self.dual.take()
    src = str(self.cfg["imu"].get("source", "bno055")).lower()
    if src == "fused" and self.fuser is not None:
        batch = self.fuser.feed(b, now=self.sim.t)
        f.aux["imu_fusion"] = self.fuser.status()
        f.aux["imu_events"] = self.fuser.take_events()
    else:
        src = "realsense" if src == "realsense" else "bno055"
        batch = b[src]
        other = b["bno055" if src == "realsense" else "realsense"]
        if other:
            f.aux["imu_other"] = other[-1]
    f.aux["imu_src"] = src
    f.imu_batch = batch
    f.imu = batch[-1] if batch else None
    f.imu_yaw, f.imu_ok = None, f.imu is not None


class SimIO:
    """Adapter with the same shape as the Webots and hardware adapters."""

    def __init__(self, cfg, seed=0, start=None, mechanism=True):
        self.cfg = cfg
        self.sim = KinSim(cfg, seed, start)
        self.mech = SimMechanism(cfg) if mechanism else None
        self.dumps = DumpWatch(cfg)                                        # sim.pile: the sand every dump leaves behind (needs sim.terrain)
        s = cfg["sim"]
        self._next_cam = self._next_rear = 0.0
        self._rear_tags = self._rear_last = None                           # sim.rear_camera
        self._next_lidar = 0.0
        self._next_depth = 0.0
        self.cam_dt, self.lidar_dt = 1.0 / s["camera_hz"], 1.0 / s["lidar_hz"]
        self.manual = False
        self._cam_q = []
        self.last_cmd = DriveCommand()
        self.dual, self.fuser = None, None
        self.errors = None                                                 # sim_errors: seeded sensor error models (default OFF: nothing is touched)
        if (cfg.get("sim_errors") or {}).get("enabled"):
            from .sensor_errors import SensorErrors
            self.errors = SensorErrors(cfg, seed)
        if (s.get("dual_imu") or {}).get("enabled"):                       # V8 FUSE: a BNO055-like and a D435i-like IMU (imu.source picks / fuses them)
            from .dual_imu import DualImu
            from ..imu_fusion import YawFuser
            self.dual = DualImu(cfg, self.sim.rng)
            if str(cfg["imu"].get("source", "")).lower() == "fused":
                eye = np.eye(3)
                self.fuser = YawFuser({"bno055": eye, "realsense": eye}, cfg["imu"].get("fusion"))

    @property
    def t(self):
        return self.sim.t

    def apply(self, cmd):
        self.last_cmd = cmd
        if self.fuser is not None:
            self.fuser.note_command(self.sim.t, abs(cmd.v) > 1e-6 or abs(cmd.w) > 1e-6 or self.manual)
        if cmd.mech_action and self.mech:
            self.mech.request(cmd.mech_action, cmd.mech_seq, self.sim.t)
        if cmd.arm_servo is not None and self.mech:
            self.mech.arm_command(cmd.arm_servo, cmd.arm_speed_dps)

    def advance(self, dt):
        cmd = DriveCommand() if self.manual else self.last_cmd
        self.sim.step(dt, cmd)
        if self.dumps.update(self.mech, (self.sim.x, self.sim.y, self.sim.yaw)) and self.sim.terrain is not None:
            self.sim.terrain.set_piles(self.dumps.piles)
        if self.dual is not None:
            self.dual.step(self.sim, dt)

    def _noisy_wheels(self):
        """Wheel angles as the encoder board would report them: counts quantised to encoders.counts_per_rev (when set) plus a small
        independent read jitter (sim.noise.enc_sigma_rad). Measurement noise only: the true wheel angles stay exact."""
        sm = self.sim
        w = np.array(sm.wheel, dtype=float)
        sig = sm.noise("enc_sigma_rad")
        if sig > 0.0:
            w = w + sm.nrng.normal(0.0, sig, 4)
        cpr = float(sm.noise("enc_cpr") or self.cfg.get("encoders", {}).get("counts_per_rev") or 0.0)
        if cpr > 0.0:
            q = 2.0 * math.pi / cpr
            w = np.round(w / q) * q
        return ((float(w[0] + w[2]) / 2.0, float(w[1] + w[3]) / 2.0), tuple(float(x) for x in w))

    def read_frame(self):
        sm, cfg = self.sim, self.cfg
        f = SensorFrame(t=sm.t, manual=self.manual)
        if sm.t >= self._next_cam:
            self._next_cam = sm.t + self.cam_dt
            img = sm.render_camera()
            dly = float(cfg["sim"].get("camera_delay_s", 0.0) or 0.0)
            if dly > 0.0:
                self._cam_q.append((sm.t + dly, img))                         # the frame arrives later; it is stamped with its ARRIVAL time minus camera.latency_s
            else:
                f.image, f.image_new = img, True
        if self._cam_q and sm.t + 1e-9 >= self._cam_q[0][0]:
            _, img = self._cam_q.pop(0)
            f.image, f.image_new = img, True
            f.image_t = sm.t - float(cfg["camera"].get("latency_s", 0.0))
        if cfg["sim"].get("rear_camera") and (cfg.get("camera_rear") or {}).get("enabled"):
            if sm.t >= self._next_rear:
                self._next_rear = sm.t + 0.2
                if self._rear_tags is None:
                    from adapters.rear_camera import RearTags
                    self._rear_tags = RearTags(cfg)
                self._rear_last = self._rear_tags.find(sm.render_rear(), sm.t)
            f.aux["rear_tags"] = self._rear_last
        if sm.t >= self._next_lidar:
            self._next_lidar = sm.t + self.lidar_dt
            f.lidar, f.lidar_new = sm.lidar_scan(), True
        drift = cfg["sim"]["imu_drift_rad_s"] * sm.t
        f.imu_yaw = wrap(sm.yaw + sm.imu_offset + drift + sm.rng.normal(0, cfg["sim"]["imu_noise_rad"]))
        f.imu_ok = True
        if cfg["sim"].get("imu_full", True):
            f.imu = sm.imu_sample()
        if self.dual is not None:
            self._dual_frame(f)
        if sm.terrain is not None:
            _terrain_frame_aux(sm, f)
        f.wheel_pos, f.wheels = self._noisy_wheels()
        if cfg["depth"]["enabled"] and sm.t >= self._next_depth:
            self._next_depth = sm.t + 1.0 / cfg["sim"].get("depth_hz", 8.0)
            f.depth, f.depth_new = sm.render_depth(), True
            if sm.terrain is not None and getattr(sm, "last_gray", None) is not None:
                f.aux["rs_gray"] = sm.last_gray                                # (t, gray HxW, intr, "ir1"): registered to f.depth
        if cfg["yolo"]["enabled"] and cfg["yolo"]["backend"] == "sim":
            from .simdetect import sim_detections
            sd = cfg["yolo"]["sim"]
            f.aux["detect"] = lambda: sim_detections(sm, drop=sd["drop"], px_noise=sd["px_noise"], false_pos=sd["false_pos"])
        f.mech = self.mech.status(sm.t, (sm.vl, sm.vr)) if self.mech else MechStatus()
        f.truth = (sm.x, sm.y, sm.yaw)
        if self.errors is not None:
            f = self.errors.apply(f)
        return f


def _sim_health(self):
    return dict(motor=dict(connected=False, link_ok=True, ch5=None, rc_valid=False, manual=self.manual, sent_pwm=None, acks=0, errs=0, last_err=""),
                lidar=dict(connected=True, scan_hz=round(1 / self.lidar_dt, 1), imu_hz=20.0, bytes_per_s=0, pts_last=400, age_s=0.0, status=["kinematic sim"], net=[]),
                camera=dict(connected=True, ok=True, kind="sim", depth=bool(self.cfg["depth"]["enabled"])), mechanism=dict(connected=self.mech is not None), problems=[])


def _teleport(self, x, y, yaw):
    sm = self.sim
    sm.x, sm.y, sm.yaw = float(x), float(y), float(yaw)
    self.last_cmd = DriveCommand()
    sm.vl = sm.vr = 0.0
    if sm.terrain is not None:
        _terrain_init(sm)
    return True


SimIO.teleport = _teleport
SimIO.health = _sim_health
SimIO.raw_scan = lambda self: None
SimIO.raw_imu = lambda self: None
SimIO._dual_frame = _dual_frame
SimIO.emergency_stop = lambda self: setattr(self, "last_cmd", DriveCommand())
SimIO.close = lambda self: None


def _rebind(self, cfg):
    self.cfg = cfg
    self.sim.cfg = cfg
    self.sim.cam = KinSim._true_cam(cfg)
    self._rear_tags = None
    self.sim.sync_world(cfg)
    if self.mech:
        self.mech.cfg = cfg


def _world_changed(self, cfg):
    """Setup-tab edit in the simulator: the simulated world follows the layout."""
    self.sim.sync_world(cfg)


SimIO.rebind = _rebind
SimIO.world_changed = _world_changed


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


# ============================================================================= IMU / depth / floor texture
def _mat_to_quat(R):
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        S = math.sqrt(t + 1.0) * 2
        return (0.25 * S, (R[2, 1] - R[1, 2]) / S, (R[0, 2] - R[2, 0]) / S, (R[1, 0] - R[0, 1]) / S)
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    if i == 0:
        S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return ((R[2, 1] - R[1, 2]) / S, 0.25 * S, (R[0, 1] + R[1, 0]) / S, (R[0, 2] + R[2, 0]) / S)
    if i == 1:
        S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return ((R[0, 2] - R[2, 0]) / S, (R[0, 1] + R[1, 0]) / S, 0.25 * S, (R[1, 2] + R[2, 1]) / S)
    S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return ((R[1, 0] - R[0, 1]) / S, (R[0, 2] + R[2, 0]) / S, (R[1, 2] + R[2, 1]) / S, 0.25 * S)


def rot_zyx(rz, ry, rx):
    cz, sz, cy, sy, cx, sx = math.cos(rz), math.sin(rz), math.cos(ry), math.sin(ry), math.cos(rx), math.sin(rx)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    return Rz @ Ry @ Rx


def s_noise(sm, key):
    return sm.noise(key)


def imu_sample(self):
    """BNO055-like sample. The sensor may be mounted rotated (sim.imu_mount_deg = [rz, ry, rx], sensor -> robot)."""
    s = self.cfg["sim"]
    rz, ry, rx = (math.radians(a) for a in s.get("imu_mount_deg", [0, 0, 0]))
    R_rs = rot_zyx(rz, ry, rx)                                     # sensor -> robot
    ks = s.get("imu_yaw_scale", 1.0)
    yaw = (self.yaw if ks == 1.0 else self.yaw_start + self.imu_yaw_acc) + self.imu_offset + s["imu_drift_rad_s"] * self.t
    R_wr = rot_zyx(yaw, -self.pitch_extra, self.roll_extra)        # robot -> world
    R_ws = R_wr @ R_rs
    q = _mat_to_quat(R_ws)
    n = self.rng.normal
    vib = 0.05 + s.get("vib_gain", 1.2) * abs(self.v_true) + 0.4 * abs(self.w_true)
    if abs(self.vl) + abs(self.vr) > 0.01:                          # running motors shake the body, also when the rover is stuck
        vib += float(s.get("vib_motor", 0.0))
    vib += getattr(self, "shake", 0.0)
    lin_r = np.array([self.a_f + 0.03 + self.acc_bias[0], self.a_l - 0.02 + self.acc_bias[1], 0.0]) + n(0, s_noise(self, "imu_acc_sigma"), 3) + n(0, vib, 3)
    gyro_r = np.array([0.0, 0.0, ks * self.w_true]) + n(0, s_noise(self, "imu_gyro_sigma"), 3)
    if self.terrain is not None:                                       # tilted body: roll / pitch rates and the vertical acceleration
        lin_r[2] += self.a_u
        gyro_r = gyro_r + _body_rates(self, ks * self.w_true) - np.array([0.0, 0.0, ks * self.w_true])
    if s.get("gyro_units") == "deg":                                          # a firmware that sends deg/s: imu.gyro_scale must be 0.017453
        gyro_r = gyro_r * (180.0 / math.pi)
    lin_s = R_rs.T @ lin_r
    acc_s = lin_s + R_ws.T @ np.array([0.0, 0.0, G])
    gyro_s = R_rs.T @ gyro_r
    return ImuSample(t=self.t, q=tuple(float(x) for x in q), gyro=tuple(float(x) for x in gyro_s), acc=tuple(float(x) for x in acc_s),
                     lin=tuple(float(x) for x in lin_s), cal=(3, 3, 3, 0), ts_us=int(self.t * 1e6))


def box_distance(b, x, y):
    """Distance from the point (x, y) to the box footprint (0 inside)."""
    dx = max(abs(x - b["x"]) - b["w"] / 2.0, 0.0)
    dy = max(abs(y - b["y"]) - b["h"] / 2.0, 0.0)
    return math.hypot(dx, dy)


@np.errstate(all="ignore")
def ray_box_xy(ox, oy, dx, dy, b):
    """Nearest hit distance of horizontal rays (unit direction dx, dy) with the box footprint (any height). inf if none."""
    x0, x1, y0, y1 = b["x"] - b["w"] / 2, b["x"] + b["w"] / 2, b["y"] - b["h"] / 2, b["y"] + b["h"] / 2
    ta, tb = (x0 - ox) / dx, (x1 - ox) / dx
    tc, td = (y0 - oy) / dy, (y1 - oy) / dy
    tmin = np.maximum(np.minimum(ta, tb), np.minimum(tc, td))
    tmax = np.minimum(np.maximum(ta, tb), np.maximum(tc, td))
    tmin = np.where(np.isnan(tmin), -np.inf, tmin)
    return np.where((tmax >= tmin) & (tmax > 0) & (tmin > 0), tmin, np.inf)


@np.errstate(all="ignore")
def ray_box(O, D, b):
    """Nearest hit t of 3-D rays (D: (N,3)) with the box x/y footprint of `b`, z in [0, b["height"]]. inf if none (slab method)."""
    lo = np.array([b["x"] - b["w"] / 2, b["y"] - b["h"] / 2, 0.0])
    hi = np.array([b["x"] + b["w"] / 2, b["y"] + b["h"] / 2, float(b.get("height", 0.5))])
    t1, t2 = (lo[None, :] - O[None, :]) / D, (hi[None, :] - O[None, :]) / D
    t1 = np.where(np.isnan(t1), -np.inf, t1)
    t2 = np.where(np.isnan(t2), np.inf, t2)
    tmin = np.minimum(t1, t2).max(1)
    tmax = np.maximum(t1, t2).min(1)
    return np.where((tmax >= tmin) & (tmin > 0), tmin, np.inf)


@np.errstate(all="ignore")
def _ray_cyl(O, D, c, r, hmax, zmin=0.0):
    """Nearest hit t of rays (D: (N,3)) with a vertical cylinder at c (x,y), radius r, z in [zmin,hmax]. inf if none."""
    fx, fy = O[0] - c[0], O[1] - c[1]
    a = D[:, 0] ** 2 + D[:, 1] ** 2
    b = 2 * (fx * D[:, 0] + fy * D[:, 1])
    cc = fx * fx + fy * fy - r * r
    disc = b * b - 4 * a * cc
    t = np.full(len(D), np.inf)
    ok = (disc >= 0) & (a > 1e-12)
    sq = np.sqrt(np.where(ok, disc, 0))
    t1 = np.where(ok, (-b - sq) / (2 * np.where(a > 1e-12, a, 1)), np.inf)
    z1 = O[2] + t1 * D[:, 2]
    side = ok & (t1 > 0) & (z1 >= zmin) & (z1 <= hmax)
    t = np.where(side, t1, t)
    tt = np.where(D[:, 2] < 0, (hmax - O[2]) / D[:, 2], np.inf)             # top cap
    px, py = O[0] + tt * D[:, 0], O[1] + tt * D[:, 1]
    cap = (tt > 0) & ((px - c[0]) ** 2 + (py - c[1]) ** 2 <= r * r)
    return np.where(cap, np.minimum(t, tt), t)


def _ray_board(O, D, m, size):
    """t of rays (D: (N,3)) with the flat square tag board of marker m (centre x, y, center_z; faces normal_yaw; side `size`). inf if none."""
    nrm = np.array([math.cos(m["normal_yaw"]), math.sin(m["normal_yaw"]), 0.0])
    P0 = np.array([m["x"], m["y"], m["center_z"]])
    den = D @ nrm
    with np.errstate(all="ignore"):
        tt = np.where(den < -1e-9, ((P0 - O) @ nrm) / den, np.inf)
    P = O[None, :] + tt[:, None] * D - P0[None, :]
    u = P @ np.array([-nrm[1], nrm[0], 0.0])
    ok = (tt > 0) & (np.abs(u) <= size / 2) & (np.abs(P[:, 2]) <= size / 2)
    return np.where(ok, tt, np.inf)


@np.errstate(all="ignore")
def render_depth(self, w=None, h=None):
    """Depth image (z-depth, metres) like a RealSense / Webots RangeFinder: floor, craters (lower floor), rocks, poles, walls.
    With sim.terrain on: the D435 model over the heightfield (_render_depth_terrain)."""
    if self.terrain is not None:
        return _render_depth_terrain(self, w, h)
    w, h = (160 if w is None else w), (120 if h is None else h)
    cfg = self.cfg
    dc = {**cfg["depth"], **{k: v for k, v in (cfg["sim"].get("depth_true") or {}).items() if k in ("z_m", "pitch_deg", "x_m", "y_m")}}   # sim.depth_true: the real mount
    fx = (w / 2.0) / math.tan(self.cam.hfov / 2.0)
    cx, cy = w / 2.0, h / 2.0
    psi, th = self.yaw, math.radians(dc["pitch_deg"])
    C = np.array([self.x + math.cos(psi) * dc["x_m"] - math.sin(psi) * dc["y_m"],
                  self.y + math.sin(psi) * dc["x_m"] + math.cos(psi) * dc["y_m"], dc["z_m"]])
    fwd = np.array([math.cos(psi) * math.cos(th), math.sin(psi) * math.cos(th), -math.sin(th)])
    right = np.array([math.sin(psi), -math.cos(psi), 0.0])
    down = np.cross(fwd, right)
    uu, vv = np.meshgrid(np.arange(w), np.arange(h))
    xn, yn = ((uu - cx) / fx).ravel(), ((vv - cy) / fx).ravel()
    D = fwd[None, :] + right[None, :] * xn[:, None] + down[None, :] * yn[:, None]     # z-depth == t
    tf = np.where(D[:, 2] < -1e-6, -C[2] / D[:, 2], np.inf)
    H = float(cfg["sim"].get("platform_h_m", 0.0) or 0.0)
    if H > 0:                                                # raised platform: beyond its edge the ray goes on down to the hall floor
        x0, x1, y0, y1 = self._rect()
        P0 = C[None, :] + np.where(np.isfinite(tf), tf, 0.0)[:, None] * D
        off = (P0[:, 0] < x0) | (P0[:, 0] > x1) | (P0[:, 1] < y0) | (P0[:, 1] > y1)
        th_ = np.where(D[:, 2] < -1e-6, (-H - C[2]) / D[:, 2], np.inf)
        tf = np.where(off, th_, tf)
    t = np.where(tf > 0, tf, np.inf)
    for c in self.craters:                                   # a crater: lower floor inside a vertical-walled pit
        P = C[None, :] + tf[:, None] * D
        inside = (P[:, 0] - c["x"]) ** 2 + (P[:, 1] - c["y"]) ** 2 < c["r"] ** 2
        tc = np.where(D[:, 2] < -1e-6, (-c.get("depth", 0.10) - C[2]) / D[:, 2], np.inf)
        Q = C[None, :] + tc[:, None] * D
        floor_in = (Q[:, 0] - c["x"]) ** 2 + (Q[:, 1] - c["y"]) ** 2 < c["r"] ** 2
        fx_, fy_ = C[0] - c["x"], C[1] - c["y"]                 # far wall = exit point of the ray from the pit's cylinder
        a2 = D[:, 0] ** 2 + D[:, 1] ** 2
        b2 = 2 * (fx_ * D[:, 0] + fy_ * D[:, 1])
        disc = b2 * b2 - 4 * a2 * (fx_ * fx_ + fy_ * fy_ - c["r"] ** 2)
        tw = np.where(disc > 0, (-b2 + np.sqrt(np.maximum(disc, 0))) / (2 * np.maximum(a2, 1e-12)), np.inf)
        t = np.where(inside & (tc > 0), np.where(floor_in, tc, tw), t)
    for o in self.obstacles:
        t = np.minimum(t, _ray_cyl(C, D, (o["x"], o["y"]), o["r"], o.get("h", 0.18)))
    boards = bool(cfg["sim"].get("depth_tag_boards"))
    for mid, m in self.truth_markers.items():
        tp = _ray_cyl(C, D, (m["x"], m["y"]), self.cfg["sim"]["pole_radius_m"], 0.5)
        if boards and mid not in self.hidden:
            tb = _ray_board(C, D, m, (cfg["sim"].get("camera_true") or {}).get("tag_size_m") or m.get("size_m", cfg["vision"]["tag_size_m"]))
            tp = np.where(np.isfinite(tb), tb, tp)             # the board replaces the pole where the ray hits it
        t = np.minimum(t, tp)
    for b in self.boxes:
        t = np.minimum(t, ray_box(C, D, b))
    for p in self.spectators:
        t = np.minimum(t, _ray_cyl(C, D, (p["x"], p["y"]), p["r"], p["h"] - H, zmin=-H))
    for px, py, pr, pz0, pz1 in self.self_parts_world():            # parts of the rover itself (sim.self_parts): seen, never collided with
        t = np.minimum(t, _ray_cyl(C, D, (px, py), pr, pz1, zmin=pz0))
    a = cfg["sim"]["arena"]
    seen = (self.erng.random(len(D)) < float(cfg["sim"].get("acrylic_reflect", 0.08))) if self.acrylic else np.ones(len(D), bool)
    for axis, val in ((0, a["cx"] - a["w"] / 2), (0, a["cx"] + a["w"] / 2), (1, a["cy"] - a["h"] / 2), (1, a["cy"] + a["h"] / 2)):
        tw = np.where(np.abs(D[:, axis]) > 1e-9, (val - C[axis]) / D[:, axis], np.inf)
        z = C[2] + tw * D[:, 2]
        t = np.minimum(t, np.where(seen & (tw > 0) & (z >= 0) & (z <= 0.5), tw, np.inf))
    d = t.astype(np.float32)
    d = d + self.rng.normal(0, self.noise("depth_sigma_m"), d.shape).astype(np.float32) * (1 + d)
    d[(~np.isfinite(d)) | (d < dc["min_range_m"]) | (d > dc["max_range_m"])] = 0.0
    return DepthFrame(t=self.t, depth=d.reshape(h, w), fx=fx, fy=fx, cx=cx, cy=cy)


@np.errstate(all="ignore")
def floor_texture(self, img):
    """World-fixed procedural floor texture (needed by visual odometry). Replaces the flat background below the horizon."""
    cam, cc = self.cam, self.cam_cfg
    if not hasattr(self, "_tex"):
        rs = np.random.default_rng(1234)
        tex = np.zeros((560, 960), np.float32)
        for sc, amp in ((4, 60), (12, 40), (40, 25)):
            small = rs.normal(0, 1, (560 // sc + 2, 960 // sc + 2)).astype(np.float32)
            tex += amp * cv2.resize(small, (960, 560), interpolation=cv2.INTER_CUBIC)
        self._tex = np.clip(128 + tex, 20, 235)
    w2, h2 = cam.width // 2, cam.height // 2
    psi, th = self.yaw, math.radians(cc["pitch_deg"])
    C = np.array([self.x + math.cos(psi) * cc["x_m"] - math.sin(psi) * cc["y_m"],
                  self.y + math.sin(psi) * cc["x_m"] + math.cos(psi) * cc["y_m"], cc["z_m"]])
    pc = psi + math.radians(cc.get("yaw_deg", 0.0))
    fwd = np.array([math.cos(pc) * math.cos(th), math.sin(pc) * math.cos(th), -math.sin(th)])
    right = np.array([math.sin(pc), -math.cos(pc), 0.0])
    down = np.cross(fwd, right)
    uu, vv = np.meshgrid(np.arange(w2) * 2.0, np.arange(h2) * 2.0)
    xn, yn = (uu - cam.cx) / cam.fx, (vv - cam.cy) / cam.fy
    Dz = fwd[2] + right[2] * xn + down[2] * yn
    t = np.where(Dz < -1e-4, -C[2] / Dz, np.inf)
    gx = C[0] + t * (fwd[0] + right[0] * xn + down[0] * yn)
    gy = C[1] + t * (fwd[1] + right[1] * xn + down[1] * yn)
    ok = np.isfinite(t) & (t < 12.0)
    mx = np.where(ok, (gx + 0.2) * 100.0, 0).astype(np.float32)
    my = np.where(ok, (gy + 0.2) * 100.0, 0).astype(np.float32)
    tex = cv2.remap(self._tex, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    tex = cv2.resize(tex, (cam.width, cam.height), interpolation=cv2.INTER_LINEAR)
    okf = cv2.resize(ok.astype(np.uint8), (cam.width, cam.height), interpolation=cv2.INTER_NEAREST) > 0
    out = img.copy()
    out[okf] = tex[okf].astype(np.uint8)
    return out


KinSim.imu_sample = imu_sample
KinSim.render_depth = render_depth
KinSim.floor_texture = floor_texture


# ============================================================================= terrain (sim.terrain, autonomy/sim/terrain.py)
# Off by default: every function below runs only when KinSim.terrain is not None, so the flat world stays byte-identical.
def _phys(self):
    return self.terrain.cfg["physical"]


def _wheel_xy(self, x, y, yaw):
    """World (x, y) of the 4 wheel contacts FL FR RL RR (wheelbase x track of the config robot) and their robot-frame (x, y)."""
    rb, ph = self.cfg["robot"], _phys(self)
    wb = float(ph.get("wheelbase_m") or 0.75 * rb["length_m"]) / 2
    tr = float(rb["track_width_m"]) / 2
    loc = np.array([[wb, tr], [wb, -tr], [-wb, tr], [-wb, -tr]])
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * loc[:, 0] - s * loc[:, 1], y + s * loc[:, 0] + c * loc[:, 1]], 1), loc


def _plane(zc, loc):
    """Least-squares plane z = z0 + a x_r + b y_r through the 4 contacts (robot frame) -> z0, pitch (nose up +), roll (left up +)."""
    A = np.c_[np.ones(4), loc]
    z0, a, b = np.linalg.lstsq(A, zc, rcond=None)[0]
    return float(z0), math.atan(a), math.atan(b)


def _terrain_init(self):
    """(Re)seat the rover on the ground at its current x, y, yaw (start, teleport)."""
    T = self.terrain
    self.terrain_events = getattr(self, "terrain_events", [])
    pts, loc = _wheel_xy(self, self.x, self.y, self.yaw)
    self._zc = np.asarray(T.height(pts[:, 0], pts[:, 1]), float)
    self.z, self.pitch_extra, self.roll_extra = _plane(self._zc, loc)
    self.vz = self.a_u = 0.0
    self.pitch_rate = self.roll_rate = 0.0
    self.tipped = False
    self._blocked = None
    self._in_tcrater = set()
    for k in ("max_pitch", "max_roll", "tilt_warn_s"):
        setattr(self, k, getattr(self, k, 0.0))


FAIL_EVENTS = ("step_blocked", "fall", "tip_over", "high_centered")


def _terrain_event(self, kind, **data):
    ev = dict(t=round(self.t, 2), kind=kind, x=round(self.x, 3), y=round(self.y, 3), **data)
    self.terrain_events.append(ev)
    if kind in FAIL_EVENTS and _phys(self).get("as_collision", True):
        self.collided = True


def _terrain_grip(self, v, w):
    """Uphill grip on sand: full speed up to (max_climb - 5) deg of uphill pitch, none at max_climb; horizontal speed = v cos(pitch)."""
    if self.tipped:
        return 0.0, 0.0
    up = math.degrees(self.pitch_extra) * (1.0 if v >= 0 else -1.0)
    mc = float(_phys(self)["max_climb_deg"])
    g = min(1.0, max(0.0, (mc - up) / 5.0))
    return v * g * math.cos(self.pitch_extra), w


def _terrain_contact(self, dt, prev):
    """After the 2D move: wheel contacts on the heightfield -> z, roll, pitch; physical failure events (step_blocked, fall,
    high_centered, tip_over), crater entries and tilt statistics."""
    T, ph = self.terrain, _phys(self)
    px, py, pyaw = prev
    if self.tipped:
        self.x, self.y, self.yaw = px, py, pyaw
        self.v_true = self.w_true = 0.0
        return
    pts, loc = _wheel_xy(self, self.x, self.y, self.yaw)
    zc = np.asarray(T.height(pts[:, 0], pts[:, 1]), float)
    dz = zc - self._zc
    z0, pitch, roll = _plane(zc, loc)
    hc = float(T.height(self.x, self.y))
    why = None
    fell = dz.min() < -float(ph["max_drop_m"])
    if dz.max() > float(ph["max_step_up_m"]):
        why = ("step_blocked", dict(step_m=round(float(dz.max()), 3), wheel=int(np.argmax(dz))))
    elif hc - z0 > float(ph["clearance_m"]) and not fell:             # (a wheel going over an edge is a fall, not a belly landing)
        why = ("high_centered", dict(belly_m=round(hc - z0, 3)))
    if why is not None:                                   # cannot move there: stay (wheels spin), report once per contact episode
        if self._blocked != why[0]:
            _terrain_event(self, why[0], **why[1])
        self._blocked = why[0]
        self.x, self.y, self.yaw = px, py, pyaw
        self.v_true = self.w_true = 0.0
        self.a_f = 0.0
        return
    self._blocked = None
    if fell:
        _terrain_event(self, "fall", drop_m=round(float(-dz.min()), 3), wheel=int(np.argmin(dz)))
    self._zc = zc
    vz = (z0 - self.z) / max(dt, 1e-3)
    self.a_u = float(np.clip((vz - self.vz) / max(dt, 1e-3), -30.0, 30.0))
    self.vz = vz
    self.pitch_rate = (pitch - self.pitch_extra) / max(dt, 1e-3)
    self.roll_rate = (roll - self.roll_extra) / max(dt, 1e-3)
    self.z, self.pitch_extra, self.roll_extra = z0, pitch, roll
    pd, rd = abs(math.degrees(pitch)), abs(math.degrees(roll))
    self.max_pitch, self.max_roll = max(self.max_pitch, pd), max(self.max_roll, rd)
    if max(pd, rd) > float(self.cfg.get("imu", {}).get("tilt_warn_deg", 12.0)):
        self.tilt_warn_s += dt
    if pd > float(ph["tip_pitch_deg"]) or rd > float(ph["tip_roll_deg"]):
        _terrain_event(self, "tip_over", pitch_deg=round(math.degrees(pitch), 1), roll_deg=round(math.degrees(roll), 1))
        self.tipped = bool(ph.get("immobilise", True))
    inside = set()
    for i, f in enumerate(T.features):
        if f["type"] == "crater" and math.hypot(self.x - f["x"], self.y - f["y"]) < 0.6 * f["r"]:
            inside.add(i)
            if i not in self._in_tcrater:
                _terrain_event(self, "crater", depth_m=round(float(f["depth"]), 3))
    self._in_tcrater = inside


def _R_wr(self):
    """robot -> world rotation (the same convention as imu_sample: pitch_extra + = nose up, roll_extra + = left side up)."""
    return rot_zyx(self.yaw, -self.pitch_extra, self.roll_extra)


def _R_rc(mount):
    """Camera optical axes (columns right, down, forward) in the robot frame for a mount with pitch_deg (+ down), yaw_deg (CCW +),
    roll_deg (+ = rotation about the forward axis that lifts the camera's left side)."""
    B = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])        # right = -y_r, down = -z_r, fwd = +x_r
    return rot_zyx(math.radians(float(mount.get("yaw_deg", 0.0) or 0.0)), math.radians(float(mount.get("pitch_deg", 0.0) or 0.0)),
                   math.radians(float(mount.get("roll_deg", 0.0) or 0.0))) @ B


def _cam_world(self, mount):
    """Camera centre and optical axes (right, down, fwd) in the world, on the tilted body."""
    Rwr = _R_wr(self)
    C = np.array([self.x, self.y, self.z]) + Rwr @ np.array([float(mount["x_m"]), float(mount["y_m"]), float(mount["z_m"])])
    Rwc = Rwr @ _R_rc(mount)
    return C, Rwc[:, 0], Rwc[:, 1], Rwc[:, 2]


def _body_rates(self, wz):
    """Body angular velocity for ZYX Euler (yaw psi, ry = -pitch_extra, rx = roll_extra) with yaw rate wz."""
    th, ph = -self.pitch_extra, self.roll_extra
    thd, phd = -self.pitch_rate, self.roll_rate
    return np.array([phd - wz * math.sin(th),
                     thd * math.cos(ph) + wz * math.sin(ph) * math.cos(th),
                     -thd * math.sin(ph) + wz * math.cos(ph) * math.cos(th)])


def cam_imu_sample(self):
    """D435i-like IMU in the depth camera's optical frame (x right, y down, z forward): acc = +g UP expressed in that frame at rest
    (librealsense convention), gyro rad/s; q = camera -> world (heading zero arbitrary: imu_offset, like the body IMU)."""
    dc = self.cfg["depth"]
    Rwr = _R_wr(self)
    Rrc = _R_rc(dc)
    n = self.rng.normal
    a_r = np.array([self.a_f, self.a_l, self.a_u]) + n(0, 0.05, 3)
    w_r = _body_rates(self, self.w_true) + n(0, 0.003, 3)
    acc = Rrc.T @ (a_r + Rwr.T @ np.array([0.0, 0.0, G]))
    gyro = Rrc.T @ w_r
    Rw = rot_zyx(self.imu_offset, 0.0, 0.0) @ Rwr @ Rrc
    return ImuSample(t=self.t, q=tuple(float(v) for v in _mat_to_quat(Rw)), gyro=tuple(float(v) for v in gyro),
                     acc=tuple(float(v) for v in acc), lin=tuple(float(v) for v in Rrc.T @ a_r), cal=(3, 3, 3, 0), ts_us=int(self.t * 1e6))


def _terrain_frame_aux(self, f):
    """Per-frame terrain extras: camera gravity (unit DOWN in the depth optical frame), 3D truth, and the D435i IMU if selected."""
    Rwc = _R_wr(self) @ _R_rc(self.cfg["depth"])
    g = Rwc.T @ np.array([0.0, 0.0, -1.0])
    f.aux["cam_gravity"] = (self.t, float(g[0]), float(g[1]), float(g[2]))
    f.aux["truth3d"] = (self.x, self.y, self.z, self.roll_extra, self.pitch_extra, self.yaw)
    if str(self.terrain.cfg.get("imu", "body")) == "realsense":
        f.imu = cam_imu_sample(self)
        f.aux["imu_src"] = "realsense"


def _sand_tex(self):
    if not hasattr(self, "_stex"):
        rs = np.random.default_rng(4321)
        tex = np.zeros((560, 960), np.float32)
        for sc, amp in ((3, 45), (9, 35), (30, 25)):
            small = rs.normal(0, 1, (560 // sc + 2, 960 // sc + 2)).astype(np.float32)
            tex += amp * cv2.resize(small, (960, 560), interpolation=cv2.INTER_CUBIC)
        self._stex = np.clip(150 + tex, 30, 240).astype(np.float32)
    return self._stex


def _shade(self, P, t_ground, t):
    """Gray level of hit points: sand texture x Lambert shading on the ground, flat gray on rocks / poles / walls, bright sky."""
    tex = _sand_tex(self)
    ok = np.isfinite(t)
    out = np.full(len(t), 215.0, np.float32)
    g = ok & (t >= t_ground - 1e-6)
    if g.any():
        alb = cv2.remap(tex, ((P[g, 0] + 0.2) * 100.0).astype(np.float32)[None, :], ((P[g, 1] + 0.2) * 100.0).astype(np.float32)[None, :],
                        cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)[0]
        nrm = self.terrain.normal(P[g, 0], P[g, 1])
        L = np.array([0.35, 0.25, 0.9]) / np.linalg.norm([0.35, 0.25, 0.9])
        out[g] = alb * (0.45 + 0.55 * np.clip(nrm @ L, 0.0, 1.0))
    o = ok & ~g
    out[o] = 85.0 + 25.0 * np.sin(P[o, 2] * 40.0)
    return out


@np.errstate(all="ignore")
def _render_depth_terrain(self, w=None, h=None):
    """D435-like depth over the heightfield: 87 x 58 deg (sim.terrain.depth), z-depth, rocks standing on the ground, poles, walls,
    spectators; sigma(z) = a + b z^2; invalid (0) outside [min_range, max_range]. Also stores self.last_gray (registered gray)."""
    cfg, dc, td = self.cfg, self.cfg["depth"], self.terrain.cfg["depth"]
    w = int(td["width"] if w is None else w)
    h = int(td["height"] if h is None else h)
    fx = (w / 2.0) / math.tan(math.radians(float(td["hfov_deg"])) / 2.0)
    fy = (h / 2.0) / math.tan(math.radians(float(td["vfov_deg"])) / 2.0)
    cx, cy = w / 2.0, h / 2.0
    C, right, down, fwd = _cam_world(self, dc)
    uu, vv = np.meshgrid(np.arange(w), np.arange(h))
    xn, yn = ((uu - cx) / fx).ravel(), ((vv - cy) / fy).ravel()
    D = fwd[None, :] + right[None, :] * xn[:, None] + down[None, :] * yn[:, None]     # z-depth == t
    tg = self.terrain.raycast(C, D, 0.05, float(dc["max_range_m"]) + 1.0).astype(np.float64)
    t = tg.copy()
    T = self.terrain
    for o in self.obstacles:
        hg = float(T.height(o["x"], o["y"]))
        t = np.minimum(t, _ray_cyl(C, D, (o["x"], o["y"]), o["r"], hg + o.get("h", 0.18), zmin=hg - 0.05))
    for m in self.truth_markers.values():
        t = np.minimum(t, _ray_cyl(C, D, (m["x"], m["y"]), self.cfg["sim"]["pole_radius_m"], 0.5, zmin=-0.5))
    H = float(cfg["sim"].get("platform_h_m", 0.0) or 0.0)
    for p in self.spectators:
        t = np.minimum(t, _ray_cyl(C, D, (p["x"], p["y"]), p["r"], p["h"] - H, zmin=-H))
    a = cfg["sim"]["arena"]
    seen = (self.erng.random(len(D)) < float(cfg["sim"].get("acrylic_reflect", 0.08))) if self.acrylic else np.ones(len(D), bool)
    for axis, val in ((0, a["cx"] - a["w"] / 2), (0, a["cx"] + a["w"] / 2), (1, a["cy"] - a["h"] / 2), (1, a["cy"] + a["h"] / 2)):
        tw = np.where(np.abs(D[:, axis]) > 1e-9, (val - C[axis]) / D[:, axis], np.inf)
        z = C[2] + tw * D[:, 2]
        t = np.minimum(t, np.where(seen & (tw > 0) & (z >= min(0.0, -H) - 0.5) & (z <= 0.5), tw, np.inf))
    d = t.astype(np.float32)
    if td.get("noise", True):
        zz = np.where(np.isfinite(d), d, 0.0)
        d = d + self.rng.normal(0, 1, d.shape).astype(np.float32) * (float(td["noise_a"]) + float(td["noise_b"]) * zz * zz)
    d[(~np.isfinite(d)) | (d < dc["min_range_m"]) | (d > dc["max_range_m"])] = 0.0
    if td.get("gray", True):
        P = C[None, :] + np.where(np.isfinite(t), t, 0.0)[:, None] * D
        g = _shade(self, P, tg, t) + self.rng.normal(0, 2.0, len(t))
        self.last_gray = (self.t, np.clip(g, 0, 255).astype(np.uint8).reshape(h, w), (w, h, fx, fy, cx, cy), "ir1")
    else:
        self.last_gray = None
    return DepthFrame(t=self.t, depth=d.reshape(h, w), fx=fx, fy=fy, cx=cx, cy=cy)


@np.errstate(all="ignore")
def _terrain_floor(self, img):
    """floor_texture with terrain on: the sand gray image ray-cast at 1/8 of the camera resolution, upsampled (tags are drawn on top)."""
    cam, cc = self.cam, self.cam_cfg
    w8, h8 = max(cam.width // 8, 8), max(cam.height // 8, 8)
    C, right, down, fwd = _cam_world(self, cc)
    uu, vv = np.meshgrid((np.arange(w8) + 0.5) * cam.width / w8, (np.arange(h8) + 0.5) * cam.height / h8)
    xn, yn = ((uu - cam.cx) / cam.fx).ravel(), ((vv - cam.cy) / cam.fy).ravel()
    D = fwd[None, :] + right[None, :] * xn[:, None] + down[None, :] * yn[:, None]
    t = self.terrain.raycast(C, D, 0.05, 12.0).astype(np.float64)
    P = C[None, :] + np.where(np.isfinite(t), t, 0.0)[:, None] * D
    g = _shade(self, P, t, t).reshape(h8, w8)
    ok = np.isfinite(t).reshape(h8, w8)
    gi = cv2.resize(g, (cam.width, cam.height), interpolation=cv2.INTER_LINEAR)
    oki = cv2.resize(ok.astype(np.uint8), (cam.width, cam.height), interpolation=cv2.INTER_NEAREST) > 0
    out = img.copy()
    out[oki] = np.clip(gi[oki], 0, 255).astype(np.uint8)
    return out


@np.errstate(all="ignore")
def _lidar_scan_terrain(self):
    """2D LiDAR on the tilted body: beams in the robot's x-y plane at lidar.z_m (or sim.terrain.lidar_z_m) hit the ground where it
    rises above the scan plane (hills, the far side of a dip) and never see drops; rocks are hit only within their height."""
    lc = self.cfg["lidar"]
    n = 400
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    Rwr = _R_wr(self)
    lz = float(lc.get("z_m", self.terrain.cfg.get("lidar_z_m", 0.13)))
    O = np.array([self.x, self.y, self.z]) + Rwr @ np.array([lc["x_m"], lc["y_m"], lz])
    D = (Rwr @ np.stack([np.cos(ang), np.sin(ang), np.zeros(n)])).T
    rng = self.terrain.raycast(O, D, 0.05, float(lc["max_range_m"]) + 0.5).astype(np.float64)
    a = self.cfg["sim"]["arena"]
    seen = (self.erng.random(n) < float(self.cfg["sim"].get("acrylic_reflect", 0.08))) if self.acrylic else np.ones(n, bool)
    for axis, val in ((0, a["cx"] - a["w"] / 2), (0, a["cx"] + a["w"] / 2), (1, a["cy"] - a["h"] / 2), (1, a["cy"] + a["h"] / 2)):
        tw = np.where(np.abs(D[:, axis]) > 1e-9, (val - O[axis]) / D[:, axis], np.inf)
        z = O[2] + tw * D[:, 2]
        rng = np.minimum(rng, np.where(seen & (tw > 0) & (z <= 0.5), tw, np.inf))
    T = self.terrain
    for o in self.obstacles:
        hg = float(T.height(o["x"], o["y"]))
        rng = np.minimum(rng, _ray_cyl(O, D, (o["x"], o["y"]), o["r"], hg + o.get("h", 0.18), zmin=hg - 0.05))
    for m in self.truth_markers.values():
        rng = np.minimum(rng, _ray_cyl(O, D, (m["x"], m["y"]), self.cfg["sim"]["pole_radius_m"], 1.0, zmin=-0.5))
    for p in self.spectators:
        rng = np.minimum(rng, _ray_cyl(O, D, (p["x"], p["y"]), p["r"], p["h"], zmin=-2.0))
    rng = rng + self.rng.normal(0, 0.01, n)
    valid = (rng > lc["min_range_m"]) & (rng < lc["max_range_m"])
    pts = np.stack([rng * np.cos(ang), rng * np.sin(ang)], 1)[valid]
    yaw = math.radians(lc["yaw_deg"])
    c, s = math.cos(yaw), math.sin(yaw)
    pts = pts @ np.array([[c, s], [-s, c]]) + np.array([lc["x_m"], lc["y_m"]])
    return LidarScan(t=self.t, xy=pts, n_raw=n)


KinSim.cam_imu_sample = cam_imu_sample
