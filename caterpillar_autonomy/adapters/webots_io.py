"""Webots adapter. Enables every device the world offers: camera, IMU (inertial unit), 4 wheel encoders, LiDAR.
Device names come from catterpillar-rover.wbt."""
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.mathutil import quat_to_yaw, wrap
from autonomy.sim.kinsim import SimMechanism
from autonomy.sim.pile import DumpWatch, cone_node
from autonomy.sim.simdetect import TruthView, sim_detections
from autonomy.types import DepthFrame, ImuSample, LidarScan, MechStatus, SensorFrame
from autonomy.vision import CameraModel

MOTORS = ["fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint"]
ENCODERS = ["front left wheel motor sensor", "front right wheel motor sensor",
            "rear left wheel motor sensor", "rear right wheel motor sensor"]


class WebotsIO:
    def __init__(self, robot, cfg, log=print):
        self.robot, self.cfg, self.log = robot, cfg, log
        ts = int(robot.getBasicTimeStep())
        self.ts = ts
        period = max(int(cfg["webots"]["control_period_ms"]), ts)
        self.period = period
        self.motors = [robot.getDevice(n) for n in MOTORS]
        for m in self.motors:
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
        self.enc = []
        for n in ENCODERS:
            d = robot.getDevice(n)
            d.enable(ts)
            self.enc.append(d)
        self.cam = robot.getDevice("camera rgb")
        self.cam.enable(period)
        self.cam_w, self.cam_h = self.cam.getWidth(), self.cam.getHeight()
        self.imu = robot.getDevice("imu inertial_unit")
        self.imu.enable(ts)
        self.acc = self._opt(robot, "imu accelerometer", ts)        # optional devices: missing ones are simply not used
        self.gyro = self._opt(robot, "imu gyro", ts)
        self.depth_dev = self._opt(robot, "camera depth", period)
        self.rear = self._opt(robot, "camera rear", 2 * period) if (cfg.get("camera_rear") or {}).get("enabled") else None      # about 8 Hz; colour only
        self.rear_tags, self._rear_last, self._rear_next, self.rear_image = None, None, 0.0, None
        self._rear_vo, self._rear_n = None, 0
        self.view = TruthView(cfg, self._true_cam(cfg), np.random.default_rng(5))
        self.lidar = robot.getDevice("laser")
        self.lidar.enable(period)
        self.lidar.enablePointCloud()
        self.kb = robot.getKeyboard()
        self.kb.enable(ts)
        self.mech = SimMechanism(cfg)
        self.dumps = DumpWatch(cfg)            # sim.pile: the sand every dump leaves behind
        self.imu_off = math.radians(cfg["webots"]["imu_yaw_offset_deg"])
        self._next = 0.0
        self.truth = None
        self.estop = False
        self.last_key = 0
        self.keys = []
        self.me_error = ""
        self._pile_nodes = []
        try:
            self.me = robot.getSelf()          # only works if the Robot node has supervisor TRUE
        except Exception as e:
            self.me, self.me_error = None, repr(e)
        self.log(f"Webots devices: camera {self.cam_w}x{self.cam_h} fov={self.cam.getFov():.2f}, "
                 f"lidar {self.lidar.getHorizontalResolution()} pts / {self.lidar.getFov():.2f} rad / {self.lidar.getMaxRange():.1f} m, "
                 f"IMU, 4 encoders, 4 motors")

    def _true_cam(self, cfg):
        """The camera Webots really renders (its fieldOfView), which the simulated YOLO projects with: not the configured hfov."""
        return CameraModel.from_fov(self.cam_w, self.cam_h, self.cam.getFov())

    @staticmethod
    def _opt(robot, name, period):
        try:
            d = robot.getDevice(name)
            if d is not None:
                d.enable(period)
            return d
        except Exception:
            return None

    @property
    def t(self):
        return self.robot.getTime()

    def poll_keys(self):
        """Call every Webots step: returns the list of upper-case characters pressed."""
        out, k = [], self.kb.getKey()
        while k != -1:
            if 0 < (k & 0xFF) < 128:
                out.append(chr(k & 0xFF).upper())
            k = self.kb.getKey()
        return out

    def rebind(self, cfg):
        self.cfg = cfg
        self.mech.cfg = cfg
        self.view = TruthView(cfg, self._true_cam(cfg), np.random.default_rng(5))

    def world_changed(self, cfg):
        """Setup edits do not move objects inside Webots: regenerate the world with tools/make_world.py."""
        self.view = TruthView(cfg, self._true_cam(cfg), np.random.default_rng(5))

    def read_frame(self):
        t = self.robot.getTime()
        f = SensorFrame(t=t)
        if t + 1e-6 >= self._next:
            self._next = t + self.period / 1000.0
            img = np.frombuffer(self.cam.getImage(), np.uint8).reshape((self.cam_h, self.cam_w, 4))
            f.image, f.image_new = img, True
            cloud = self.lidar.getPointCloud()
            pts = np.array([(p.x, p.y) for p in cloud if math.isfinite(p.x) and math.isfinite(p.y)], float).reshape(-1, 2)
            lc = self.cfg["lidar"]
            yaw = math.radians(lc["yaw_deg"])
            c, s = math.cos(yaw), math.sin(yaw)
            pts = pts @ np.array([[c, s], [-s, c]]) + np.array([lc["x_m"], lc["y_m"]])
            f.lidar, f.lidar_new = LidarScan(t=t, xy=pts, n_raw=len(cloud)), True
        x, y, z, w = self.imu.getQuaternion()
        f.imu_yaw, f.imu_ok = wrap(quat_to_yaw(w, x, y, z) + self.imu_off), True
        # full sample with an arbitrary heading zero (like a real BNO055 after power-up): rotate by imu_off about z
        co, so = math.cos(self.imu_off / 2), math.sin(self.imu_off / 2)
        q = (co * w - so * z, co * x - so * y, co * y + so * x, co * z + so * w)
        gy = tuple(self.gyro.getValues()) if self.gyro is not None else None
        ac = tuple(self.acc.getValues()) if self.acc is not None else None
        if gy is not None and not all(math.isfinite(v) for v in gy):
            gy = None
        if ac is not None and not all(math.isfinite(v) for v in ac):
            ac = None
        f.imu = ImuSample(t=t, q=q, gyro=gy, acc=ac, lin=None, cal=(3, 3, 3, 0))
        p = [d.getValue() for d in self.enc]
        f.wheel_pos = ((p[0] + p[2]) / 2.0, (p[1] + p[3]) / 2.0)
        f.wheels = tuple(p)
        if self.cfg["depth"]["enabled"] and self.depth_dev is not None and f.image_new:
            dw, dh = self.depth_dev.getWidth(), self.depth_dev.getHeight()
            img = np.array(self.depth_dev.getRangeImage(), np.float32).reshape(dh, dw)
            st = max(1, int(self.cfg["depth"]["stride"]))
            small = img[::st, ::st].copy()
            small[~np.isfinite(small)] = 0.0
            fx = (dw / 2.0) / math.tan(self.depth_dev.getFov() / 2.0) / st
            f.depth, f.depth_new = DepthFrame(t=t, depth=small, fx=fx, fy=fx, cx=small.shape[1] / 2.0, cy=small.shape[0] / 2.0), True
        if self.rear is not None and t + 1e-6 >= self._rear_next:
            raw = self.rear.getImage()
            if raw:
                if self.rear_tags is None:
                    from adapters.rear_camera import RearTags
                    self.rear_tags = RearTags(self.cfg)
                self._rear_next = t + 2 * self.period / 1000.0
                self.rear_image = np.frombuffer(raw, np.uint8).reshape((self.rear.getHeight(), self.rear.getWidth(), 4))
                self._rear_vo = self.rear_tags.motion(self.rear_image, t)      # floor motion from every picture, tags from every 2nd, the dashboard every 4th
                if self._rear_n % 2 == 0:
                    self._rear_last = self.rear_tags.find(self.rear_image, t)
                if self._rear_n % 4 == 0:
                    from adapters.rear_camera import jpg_text
                    f.aux["rear_jpg"] = jpg_text(self.rear_image)
                self._rear_n += 1
        if self._rear_vo is not None:
            f.aux["rear_vo"] = self._rear_vo
        if self._rear_last is not None:
            f.aux["rear_tags"] = self._rear_last
        f.mech = self.mech.status(t)
        f.estop = self.estop
        if self.me is not None:
            try:
                pos, rot = self.me.getPosition(), self.me.getOrientation()
                f.truth = (pos[0], pos[1], math.atan2(rot[3], rot[0]))
            except Exception:
                pass
        if self.dumps.update(self.mech, f.truth):
            self._place_piles()
        if f.truth is not None and self.cfg["yolo"]["enabled"] and self.cfg["yolo"]["backend"] == "sim":
            self.view.set_pose(*f.truth)                               # simulated YOLO needs the supervisor's true pose
            sd = self.cfg["yolo"]["sim"]
            f.aux["detect"] = lambda: sim_detections(self.view, drop=sd["drop"], px_noise=sd["px_noise"], false_pos=sd["false_pos"])
        return f

    def _place_piles(self):
        """The sand cones of autonomy/sim/pile.py as Webots objects (supervisor): the old ones go, the new ones come."""
        try:
            while self._pile_nodes:
                node = self.robot.getFromDef(self._pile_nodes.pop())
                if node is not None:
                    node.remove()
            kids = self.robot.getRoot().getField("children")
            for i, p in enumerate(self.dumps.piles):
                kids.importMFNodeFromString(-1, cone_node(i, p))
                self._pile_nodes.append(f"SAND_PILE_{i}")
            self.log("sand on the ground: " + ", ".join(f"({p['x']:.2f}, {p['y']:.2f}) {p['h']:.2f} m high, {2 * p['r']:.2f} m wide" for p in self.dumps.piles))
        except Exception as e:                                     # no supervisor: the run goes on without sand, and says so
            self.log(f"could not place the sand pile: {e!r}")

    def apply(self, cmd):
        rb = self.cfg["robot"]
        vl = cmd.v - cmd.w * rb["track_width_m"] / 2.0
        vr = cmd.v + cmd.w * rb["track_width_m"] / 2.0
        lim = rb["max_wheel_rad_s"]
        wl, wr = max(-lim, min(lim, vl / rb["wheel_radius_m"])), max(-lim, min(lim, vr / rb["wheel_radius_m"]))
        self.motors[0].setVelocity(wl)
        self.motors[2].setVelocity(wl)
        self.motors[1].setVelocity(wr)
        self.motors[3].setVelocity(wr)
        if cmd.mech_action:
            self.mech.request(cmd.mech_action, cmd.mech_seq, self.robot.getTime())

    def _cam_world(self):
        """World position (x, y, z) of the camera lens (supervisor): lets calibration checks measure 'tape' distances from the lens."""
        try:
            tag = getattr(self.cam, "tag", None)
            n = self.robot.getFromDevice(self.cam if tag is None else tag)
            return [round(v, 4) for v in n.getPosition()]
        except Exception as e:
            self.cam_world_error = repr(e)
            return None

    def teleport(self, x, y, yaw):
        """Put the rover at a pose (supervisor): calibration checks place it at measured distances from a tag."""
        if self.me is None:
            return False
        self.me.getField("translation").setSFVec3f([float(x), float(y), self.me.getField("translation").getSFVec3f()[2]])
        self.me.getField("rotation").setSFRotation([0.0, 0.0, 1.0, float(yaw)])
        self.me.resetPhysics()
        for m in self.motors:
            m.setVelocity(0.0)
        return True

    def emergency_stop(self):
        for m in self.motors:
            m.setVelocity(0.0)

    def health(self):
        t = self.robot.getTime()
        return dict(motor=dict(connected=True, link_ok=True, ch5=None, rc_valid=False, manual=False, sent_pwm=None, acks=0, errs=0, last_err=""),
                    lidar=dict(connected=True, scan_hz=round(1000.0 / self.period, 1), imu_hz=round(1000.0 / self.ts, 1), bytes_per_s=0,
                               pts_last=self.lidar.getHorizontalResolution(), age_s=0.0, status=["webots"], net=[]),
                    camera=dict(connected=True, ok=True, kind="webots", depth=self.depth_dev is not None, world=self._cam_world(), world_error=getattr(self, "cam_world_error", "")),
                    mechanism=dict(connected=True), problems=[] if self.me is not None else [f"no ground truth: robot.getSelf() failed ({self.me_error}); the Robot node needs supervisor TRUE (tools/make_world.py)"])

    def raw_scan(self):
        return None

    def raw_imu(self):
        return None

    def close(self):
        self.emergency_stop()
