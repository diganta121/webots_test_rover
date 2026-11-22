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
from autonomy.types import LidarScan, MechStatus, SensorFrame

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
        self.lidar = robot.getDevice("laser")
        self.lidar.enable(period)
        self.lidar.enablePointCloud()
        self.kb = robot.getKeyboard()
        self.kb.enable(ts)
        self.mech = SimMechanism(cfg)
        self.imu_off = math.radians(cfg["webots"]["imu_yaw_offset_deg"])
        self._next = 0.0
        self.truth = None
        self.estop = False
        self.last_key = 0
        self.keys = []
        try:
            self.me = robot.getSelf()          # only works if the Robot node has supervisor TRUE
        except Exception:
            self.me = None
        self.log(f"Webots devices: camera {self.cam_w}x{self.cam_h} fov={self.cam.getFov():.2f}, "
                 f"lidar {self.lidar.getHorizontalResolution()} pts / {self.lidar.getFov():.2f} rad / {self.lidar.getMaxRange():.1f} m, "
                 f"IMU, 4 encoders, 4 motors")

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
        p = [d.getValue() for d in self.enc]
        f.wheel_pos = ((p[0] + p[2]) / 2.0, (p[1] + p[3]) / 2.0)
        f.mech = self.mech.status(t)
        f.estop = self.estop
        if self.me is not None:
            try:
                pos, rot = self.me.getPosition(), self.me.getOrientation()
                f.truth = (pos[0], pos[1], math.atan2(rot[3], rot[0]))
            except Exception:
                pass
        return f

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

    def emergency_stop(self):
        for m in self.motors:
            m.setVelocity(0.0)

    def health(self):
        t = self.robot.getTime()
        return dict(motor=dict(connected=True, link_ok=True, ch5=None, rc_valid=False, manual=False, sent_pwm=None, acks=0, errs=0, last_err=""),
                    lidar=dict(connected=True, scan_hz=round(1000.0 / self.period, 1), imu_hz=round(1000.0 / self.ts, 1), bytes_per_s=0,
                               pts_last=self.lidar.getHorizontalResolution(), age_s=0.0, status=["webots"], net=[]),
                    camera=dict(connected=True, ok=True), mechanism=dict(connected=True), problems=[])

    def raw_scan(self):
        return None

    def raw_imu(self):
        return None

    def close(self):
        self.emergency_stop()
