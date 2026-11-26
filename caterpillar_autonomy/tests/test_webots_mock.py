"""Runs the REAL Webots controller script against a fake `controller` module backed by the kinematic simulator.
It cannot prove Webots behaviour, but it catches wrong device names, attribute typos and adapter logic errors."""
import math
import os
import runpy
import sys
import types
import unittest

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.config import load_config
from autonomy.sim.kinsim import KinSim
from adapters.webots_io import ENCODERS, MOTORS

BASIC_STEP = 32


class Dev:
    def __init__(self, robot, name):
        self.r, self.name = robot, name

    def enable(self, *_): pass
    def setPosition(self, *_): pass
    def enablePointCloud(self): pass
    def setVelocity(self, v):
        self.r.vel[self.name] = v

    def getValue(self):
        return self.r.enc_value(self.name)

    def getWidth(self): return 160 if self.name == "camera depth" else self.r.sim.cam.width
    def getHeight(self): return 120 if self.name == "camera depth" else self.r.sim.cam.height
    def getFov(self): return self.r.sim.cam.hfov

    def getImage(self):
        g = self.r.sim.render_camera()
        return cv2.cvtColor(g, cv2.COLOR_GRAY2BGRA).tobytes()

    def getQuaternion(self):
        y = self.r.sim.yaw
        return (0.0, 0.0, math.sin(y / 2), math.cos(y / 2))

    def getValues(self):                       # accelerometer / gyro
        if "accelerometer" in self.name:
            return (self.r.sim.a_f, self.r.sim.a_l, 9.81)
        return (0.0, 0.0, self.r.sim.w_true)

    def getRangeImage(self):
        return self.r.sim.render_depth(160, 120).depth.ravel().tolist()

    def getHorizontalResolution(self): return 400
    def getMaxRange(self): return 12.0

    def getPointCloud(self):
        sc = self.r.sim.lidar_scan()
        lc = self.r.cfg["lidar"]
        P = types.SimpleNamespace
        return [P(x=float(x - lc["x_m"]), y=float(y - lc["y_m"]), z=0.0) for x, y in sc.xy]


class FakeKeyboard:
    def __init__(self): self.q = []
    def enable(self, *_): pass
    def getKey(self): return self.q.pop(0) if self.q else -1


class FakeRobot:
    cfg = None
    steps_left = 0

    def __init__(self):
        self.sim = FakeRobot.sim
        self.cfg = FakeRobot.cfg
        self.vel = {}
        self.t = 0.0
        self.kb = FakeKeyboard()
        FakeRobot.instance = self

    def getBasicTimeStep(self): return BASIC_STEP
    def getTime(self): return self.t
    def getKeyboard(self): return self.kb
    def getSelf(self): raise RuntimeError("not a supervisor")

    def getDevice(self, name):
        known = set(MOTORS) | set(ENCODERS) | {"camera rgb", "imu inertial_unit", "laser", "imu accelerometer", "imu gyro", "camera depth"}
        assert name in known, f"unknown Webots device {name!r}"
        return Dev(self, name)

    def enc_value(self, name):
        return self.sim.wl if "left" in name else self.sim.wr

    def step(self, ts):
        if FakeRobot.steps_left <= 0:
            return -1
        FakeRobot.steps_left -= 1
        from autonomy.types import DriveCommand
        r = self.cfg["robot"]
        wl = (self.vel.get("fl_wheel_joint", 0.0) + self.vel.get("rl_wheel_joint", 0.0)) / 2
        wr = (self.vel.get("fr_wheel_joint", 0.0) + self.vel.get("rr_wheel_joint", 0.0)) / 2
        v = (wl + wr) / 2 * r["wheel_radius_m"]
        w = (wr - wl) * r["wheel_radius_m"] / r["track_width_m"]
        self.sim.step(ts / 1000.0, DriveCommand(v=v, w=w))
        self.t += ts / 1000.0
        return 0


class WebotsMockTest(unittest.TestCase):
    def test_controller_runs_whole_stack_and_reaches_a_tag(self):
        cfg = load_config(profile="webots", stage=6, overrides={"vision": {"fallback_passes": []}, "mission": {"tour": [1], "mode": "tour"},
                                                               "sim": {"obstacles": [], "craters": []}})
        m = cfg["markers"][1]
        n = m["normal_yaw"]
        start = dict(x=m["x"] + 3.0 * math.cos(n), y=m["y"] + 3.0 * math.sin(n), yaw=n + math.pi)       # 3 m in front, facing it
        ov_start = {"x": start["x"], "y": start["y"], "yaw": start["yaw"], "sigma_m": 0.15, "sigma_yaw": 0.1}
        FakeRobot.sim = KinSim(cfg, start=start)
        FakeRobot.cfg = cfg
        FakeRobot.steps_left = int(120 / (BASIC_STEP / 1000.0))
        mod = types.ModuleType("controller")
        mod.Robot = FakeRobot
        sys.modules["controller"] = mod
        os.environ.update(CATERPILLAR_STAGE="5", CATERPILLAR_DASHBOARD="0", CATERPILLAR_AUTOSTART="1")
        # the controller builds its own config; keep this test deterministic by tour override through user_overrides-free env
        import autonomy.config as C
        orig = C.load_config

        def patched(*a, **k):
            k["overrides"] = {**(k.get("overrides") or {}), "vision": {"fallback_passes": []}, "mission": {"tour": [1], "mode": "tour"},
                              "start_pose": ov_start, "sim": {"obstacles": [], "craters": []}}
            return orig(*a, **k)
        C.load_config = patched
        try:
            import autonomy.app
            runpy.run_path(os.path.join(ROOT, "controllers", "caterpillar_controller", "caterpillar_controller.py"), run_name="__main__")
        finally:
            C.load_config = orig
        s = FakeRobot.sim
        tm = s.truth_markers[1]
        S = (tm["x"] + math.cos(tm["normal_yaw"]), tm["y"] + math.sin(tm["normal_yaw"]))
        self.assertLess(math.hypot(s.x - S[0], s.y - S[1]), 0.35, (s.x, s.y))


if __name__ == "__main__":
    unittest.main()
