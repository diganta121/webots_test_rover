"""Simulated arm with soil, for the kinematic simulator and the tests (no hardware).

Servos slew towards the commanded angles at the commanded speed (clamped to the joint limits) like the board's slew limiter. The
bucket tip (forward kinematics of the real chain) meets the soil: current grows with the penetration depth below z = 0 and with the
tip speed, plus a small cost per degree/s of joint motion. A rock is a sphere (arm.sim.rocks: x, y, z, r in the robot frame): a tip that
would enter it is blocked (the joints do not advance) and the current jumps to arm.sim.rock_stall_mA. The board's three current sensors
are simulated as the real ones report: left / right drive-driver currents from the wheel speeds, total = arm + left + right + noise.
CUR samples are produced at 50 Hz of simulated time. Faults for tests: jam_joint (a joint that does not move), supply_mV.
"""
import math

import numpy as np

from ..types import ArmFeedback
from .kinematics import ArmChain
from .protocol import CurSample

SUBSTEP_S = 0.02


class SimArm:
    def __init__(self, cfg, seed=0, chain=None):
        self.cfg = cfg
        self.chain = chain or ArmChain.from_cfg(cfg)
        a = cfg["arm"]
        self.s = a["sim"]
        self.n = 1 + max([j.channel for j in self.chain.joints] + [int(v.get("channel", 0)) for v in a.get("aux_servos", {}).values()])
        self.servo = [90.0] * self.n
        for k, v in a.get("aux_servos", {}).items():
            self.servo[int(v.get("channel", 0))] = float(v.get("home_deg", 90.0))
        for j, h in zip(self.chain.joints, self.chain.home_servo()):
            self.servo[j.channel] = h
        self.target = list(self.servo)
        self.speed = float(a["speed"]["joint_dps"])
        self.t = 0.0
        self.rng = np.random.default_rng(seed)
        self.rocks = [dict(r) for r in (self.s.get("rocks") or [])]
        self.jam_joint = None             # name of a joint that does not move (a stall test)
        self.supply_mV = float(self.s.get("supply_mV", 6000.0))
        self.limits_ok = True
        self.arm_mA = 0.0                 # the true arm current of the last substep
        self.blocked = False
        self.state = "IDLE"
        self._cur = []
        self._tip_prev = self.chain.tip(self._chain_servo())
        self._log_hits = 0
        self.drive = (0.0, 0.0)

    def _chain_servo(self):
        return [self.servo[j.channel] for j in self.chain.joints]

    def command(self, servo_deg, speed_dps):
        if len(servo_deg) != self.n:
            return
        self.target = [float(x) for x in servo_deg]
        if speed_dps > 0:
            self.speed = float(speed_dps)

    def _rock_hit(self, tip):
        for r in self.rocks:
            if math.dist((tip[0], tip[1], tip[2]), (r["x"], r.get("y", 0.0), r["z"])) < r["r"]:
                return True
        return False

    def _clamp(self):
        for j in self.chain.joints:
            self.servo[j.channel] = min(max(self.servo[j.channel], j.limit_lo_deg), j.limit_hi_deg)

    def _substep(self, dt):
        prev = list(self.servo)
        moved = 0.0
        step = self.speed * dt
        prop = list(self.servo)
        for i, tg in enumerate(self.target):
            jt = next((j for j in self.chain.joints if j.channel == i), None)
            if jt is not None and jt.name == self.jam_joint:
                continue
            d = tg - prop[i]
            prop[i] += max(-step, min(step, d))
        old = self.servo
        self.servo = prop
        self._clamp()
        tip = self.chain.tip(self._chain_servo())
        self.blocked = self._rock_hit(tip)
        if self.blocked:                                                   # the rock stops the bucket
            self.servo = old
            tip = self.chain.tip(self._chain_servo())
        moved = sum(abs(a - b) for a, b in zip(self.servo, prev)) / dt
        speed_tip = float(np.linalg.norm(tip - self._tip_prev)) / dt
        self._tip_prev = tip
        depth = max(0.0, -float(tip[2]))
        s = self.s
        arm = float(s["idle_mA"]) + float(s["move_mA_per_dps"]) * moved + float(s["soil_mA_per_m"]) * depth + float(s["soil_speed_mA_per_m_s"]) * depth * speed_tip
        if self.blocked:
            arm = float(s["rock_stall_mA"])
            self._log_hits += 1
        self.arm_mA = arm
        self.state = "MOVING" if moved > 1e-6 or any(abs(a - b) > 0.05 for a, b in zip(self.servo, self.target)) else "IDLE"
        left = float(s["drive_idle_mA"]) + float(s["drive_mA_per_mps"]) * abs(self.drive[0])
        right = float(s["drive_idle_mA"]) + float(s["drive_mA_per_mps"]) * abs(self.drive[1])
        nz = float(s["noise_mA"])
        total = arm + left + right + float(self.rng.normal(0, nz))
        self._cur.append(CurSample(int(self.t * 1000), left + float(self.rng.normal(0, nz)), right + float(self.rng.normal(0, nz)), total, self.supply_mV, self.t))

    def advance(self, t, drive=(0.0, 0.0)):
        """Run the arm up to simulated time t. drive = left / right wheel speed (m/s) for the drive-driver currents."""
        self.drive = drive
        while self.t + SUBSTEP_S <= t + 1e-9:
            self.t += SUBSTEP_S
            self._substep(SUBSTEP_S)

    def feedback(self):
        """ArmFeedback with the CUR samples since the last call."""
        cur, self._cur = self._cur, []
        return ArmFeedback(servo_deg=list(self.servo), cur=cur, state=self.state, limits_ok=self.limits_ok)
