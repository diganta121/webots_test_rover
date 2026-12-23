"""A simulated rover that is WIRED like the real one: commands go through the real mixer (hardware.swap_sides / invert_*) to two PWM slots, the slots
to two physical sides, and the motor board sends raw encoder counts. Every part can be wired wrongly, so a check can be proven to find it and its
correction to work (tests/test_autocheck.py, tools/autocheck_eval.py). The plain simulator ignores all of these settings."""
import copy
import math

import numpy as np

from ..mixer import mix, sim_hw
from ..types import DriveCommand
from .kinsim import SimIO

# name -> (what is wrong with the rover, settings that are wrong from the start)
FAULTS = {
    "healthy": ({}, {}),
    "mirrored turn": (dict(wiring=(True, 1, 1)), {}),
    "reversed forward": (dict(wiring=(True, -1, -1)), {}),
    "both sides reversed": (dict(wiring=(False, -1, -1)), {}),
    "left side reversed": (dict(wiring=(False, -1, 1)), {}),
    "right side reversed": (dict(wiring=(False, 1, -1)), {}),
    "dead encoder": (dict(enc_dead=(0,)), {}),
    "both front encoders dead": (dict(enc_dead=(0, 1)), {}),
    "encoder sign": (dict(enc_sign=(1, 1, -1, 1)), {}),
    "encoder sides swapped": (dict(enc_swap=True), {}),
    "encoder scale": ({}, {"encoders": {"counts_per_rev": 1600.0}}),
    "encoder scale not set": ({}, {"encoders": {"counts_per_rev": None}}),
    "IMU missing": (dict(imu="none"), {}),
    "IMU frozen": (dict(imu="frozen"), {}),
    "IMU sign": (dict(imu="mirrored"), {}),
    "camera pitch 9 deg": ({}, {"sim": {"camera_true": {"pitch_deg": -4.0}, "depth_true": {"pitch_deg": -4.0}}}),
    "tag size": ({}, {"sim": {"camera_true": {"tag_size_m": 0.21}}}),
    "tag position": (dict(tag_moved=(2, 0.0, 0.40)), {}),
    "LiDAR yaw 15 deg": (dict(lidar_yaw=15.0), {}),
    "motors dead": (dict(wiring=(False, 0, 0)), {}),
    "one side dead": (dict(wiring=(False, 0, 1)), {}),
    "mirrored turn + camera pitch + encoder sign": (dict(wiring=(True, 1, 1), enc_sign=(1, -1, 1, 1)), {"sim": {"camera_true": {"pitch_deg": -4.0}, "depth_true": {"pitch_deg": -4.0}}}),
}


class MiswiredIO(SimIO):
    TRUE_CPR = 1000.0

    def __init__(self, cfg, seed=0, start=None, fault=None):
        self.fault = dict(dict(wiring=(False, 1, 1), enc_dead=(), enc_sign=(1, 1, 1, 1), enc_swap=False, imu="", lidar_yaw=0.0, tag_moved=None), **(fault or {}))
        super().__init__(cfg, seed=seed, start=start)
        self._frozen = None
        self._move_tag()

    def _move_tag(self):
        if self.fault["tag_moved"]:
            i, dx, dy = self.fault["tag_moved"]
            self.sim.truth_markers[i]["x"] += dx
            self.sim.truth_markers[i]["y"] += dy

    def apply(self, cmd):
        h, T = sim_hw(self.cfg), self.cfg["robot"]["track_width_m"]
        slots = mix(cmd, h, self.cfg["robot"])
        swap, sl, sr = self.fault["wiring"]
        side = (slots[1], slots[0]) if swap else slots
        side = (sl * side[0], sr * side[1])

        def speed(p):
            return math.copysign(max(0.0, abs(p) - h["pwm_min"]) / (h["pwm_max"] - h["pwm_min"]) * h["full_pwm_speed_mps"], p) if p else 0.0
        vl, vr = speed(side[0]), speed(side[1])
        out = copy.copy(cmd)
        out.v, out.w, out.pwm_override = (vl + vr) / 2.0, (vr - vl) / T, None
        super().apply(out if isinstance(out, DriveCommand) else cmd)

    def _counts(self):
        f = self.fault
        c = [int(round(w / (2 * math.pi) * self.TRUE_CPR)) * f["enc_sign"][i] * (0 if i in f["enc_dead"] else 1) for i, w in enumerate(self.sim.wheel)]
        return tuple(c[j] for j in ((1, 0, 3, 2) if f["enc_swap"] else (0, 1, 2, 3)))

    def read_frame(self):
        f = super().read_frame()
        ec = self.cfg["encoders"]
        raw = self._counts()
        if ec.get("swap_sides"):                                        # as adapters/hardware.py does
            raw = (raw[1], raw[0], raw[3], raw[2])
        f.aux["enc"] = dict(state="ok" if ec.get("counts_per_rev") else "uncalibrated", src="motor", raw=raw, age_s=0.0, hz=50.0, note="")
        f.wheels = f.wheel_pos = None
        if ec.get("counts_per_rev"):
            k = 2 * math.pi / float(ec["counts_per_rev"])
            a = tuple(x * (-k if inv else k) for x, inv in zip(raw, ec["invert"]))
            f.wheels, f.wheel_pos = a, ((a[0] + a[2]) / 2, (a[1] + a[3]) / 2)
        kind = self.fault["imu"]
        if kind == "none":
            f.imu, f.imu_yaw, f.imu_ok, f.imu_batch = None, None, False, None
        elif kind == "mirrored" and f.imu is not None:                  # heading counts clockwise, the gyro is right
            w, x, y, z = f.imu.q
            f.imu.q = (w, x, y, -z)
            f.imu_yaw = -f.imu_yaw
        elif kind == "frozen" and f.imu is not None:
            self._frozen = self._frozen or f.imu
            f.imu = copy.copy(self._frozen)
            f.imu.t = f.t
        if f.lidar is not None:
            a = -math.radians(self.fault["lidar_yaw"])                 # the simulated sensor itself always points forward
            c, s = math.cos(a), math.sin(a)
            f.lidar.xy = f.lidar.xy @ np.array([[c, s], [-s, c]])
        return f
