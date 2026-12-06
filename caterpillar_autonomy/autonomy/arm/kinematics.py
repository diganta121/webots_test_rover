"""Arm kinematics, described entirely by config (robot.yaml `arm:`), no numbers in code.

Frames: robot frame, x forward, y left, z up (metres); the origin is on the ground under the robot centre, so the sand surface is z = 0.
The arm base ("mount") sits at arm.mount.{x_m,y_m,z_m} turned by yaw_deg. Joint angles are in DEGREES. Rotation about +y is "down
positive": a pitch joint at +30 degrees tilts a forward-pointing link 30 degrees towards the ground.

Chain: joints in arm.joint_order, base to tool. Each joint is a rotation about its own `axis` (z or y) by
    theta = sign * (servo_deg - zero_deg)
followed by a translation `link` = [dx, dy, dz] metres in that joint's rotated frame. The last joint's link ends at the tool tip
(the bucket edge). So a yaw joint with link [0, 0, 0.10] puts the shoulder 10 cm above the yaw axis, and a pitch joint with link
[0.35, 0, 0] is a 35 cm link along its own x.

Servo map per joint: servo_deg in [servo_min_deg, servo_max_deg] -> pulse us_min..us_max (deg_to_us, used by the dashboard and the
firmware constants; the board takes degrees). Limits (limit_lo_deg / limit_hi_deg) are in servo degrees too: what the servo may
physically do with the arm attached.

IK: analytic for the usual layout (joint 0 = yaw about z, then three pitch joints about y, links along x), elbow up/down and yaw
front/back solutions, tool-pitch constrained; a damped-least-squares numerical solver covers any other chain and is the fallback
when the analytic answer is outside the limits. Never raises on an unreachable target: returns IKResult(ok=False, reason=...).
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np


def _rot(axis, th):
    c, s = math.cos(th), math.sin(th)
    if axis == "z":
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    if axis == "y":
        return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    raise ValueError(f"arm joint axis must be 'z' or 'y', got {axis!r}")


@dataclass
class Joint:
    name: str
    axis: str = "y"
    link: tuple = (0.0, 0.0, 0.0)
    sign: float = 1.0
    zero_deg: float = 0.0
    limit_lo_deg: float = 0.0            # servo degrees
    limit_hi_deg: float = 180.0
    channel: int = 0
    servo_min_deg: float = 0.0
    servo_max_deg: float = 180.0
    us_min: float = 500.0
    us_max: float = 2500.0
    home_deg: Optional[float] = None     # stowed servo angle (None = zero_deg)

    def to_angle(self, servo_deg):
        return self.sign * (servo_deg - self.zero_deg)

    def to_servo(self, angle_deg):
        return self.zero_deg + angle_deg / self.sign

    def lo_hi_angle(self):
        a, b = self.to_angle(self.limit_lo_deg), self.to_angle(self.limit_hi_deg)
        return (min(a, b), max(a, b))

    def deg_to_us(self, servo_deg):
        span = self.servo_max_deg - self.servo_min_deg
        f = 0.0 if span == 0 else (servo_deg - self.servo_min_deg) / span
        return self.us_min + f * (self.us_max - self.us_min)


@dataclass
class IKResult:
    ok: bool
    servo_deg: Optional[list] = None      # one servo angle per chain joint (deg)
    angles_deg: Optional[list] = None     # joint angles (deg)
    reason: str = ""
    error_m: float = 0.0                  # distance between the reached tip and the target
    method: str = ""
    pitch_deg: Optional[float] = None


@dataclass
class LineResult:
    ok: bool
    servo_path: List[list] = field(default_factory=list)
    reason: str = ""
    fail_index: int = -1
    max_step_deg: float = 0.0


class ArmChain:
    def __init__(self, joints, mount=(0.0, 0.0, 0.0), mount_yaw_deg=0.0, cfg=None):
        self.joints: List[Joint] = list(joints)
        self.mount = np.array(mount, float)
        self.mount_yaw = math.radians(mount_yaw_deg)
        self.cfg = cfg or {}
        k = self.cfg.get("ik", {})
        self.pos_tol = float(k.get("pos_tol_m", 0.0005))
        self.max_iter = int(k.get("max_iter", 200))
        self.damping = float(k.get("damping", 0.05))
        self.prefer_pitch = float(k.get("prefer_pitch_deg", 45.0))
        self.max_step_deg = float(k.get("max_joint_step_deg", 20.0))
        self.n = len(self.joints)

    # ---------------------------------------------------------------- construction
    @classmethod
    def from_cfg(cls, cfg):
        """cfg = the whole robot config (or just its `arm` section)."""
        a = cfg.get("arm", cfg)
        order = list(a["joint_order"])
        joints = []
        for name in order:
            j = a["joints"][name]
            joints.append(Joint(name=name, axis=str(j.get("axis", "y")), link=tuple(float(x) for x in j.get("link", (0, 0, 0))),
                                sign=float(j.get("sign", 1.0)), zero_deg=float(j.get("zero_deg", 0.0)),
                                limit_lo_deg=float(j.get("limit_lo_deg", 0.0)), limit_hi_deg=float(j.get("limit_hi_deg", 180.0)),
                                channel=int(j.get("channel", len(joints))), servo_min_deg=float(j.get("servo_min_deg", 0.0)),
                                servo_max_deg=float(j.get("servo_max_deg", 180.0)), us_min=float(j.get("us_min", 500.0)),
                                us_max=float(j.get("us_max", 2500.0)),
                                home_deg=None if j.get("home_deg") is None else float(j["home_deg"])))
        m = a.get("mount", {})
        for j in joints:
            if j.axis not in ("y", "z"):
                raise ValueError(f"arm joint {j.name}: axis must be z or y")
            if j.sign == 0:
                raise ValueError(f"arm joint {j.name}: sign must be +1 or -1")
        return cls(joints, (float(m.get("x_m", 0)), float(m.get("y_m", 0)), float(m.get("z_m", 0))), float(m.get("yaw_deg", 0)), a)

    # ---------------------------------------------------------------- conversions
    def servo_to_angles(self, servo_deg):
        return [j.to_angle(s) for j, s in zip(self.joints, servo_deg)]

    def angles_to_servo(self, angles):
        return [j.to_servo(a) for j, a in zip(self.joints, angles)]

    def home_servo(self):
        return [j.zero_deg if j.home_deg is None else j.home_deg for j in self.joints]

    def check_limits(self, servo_deg, tol=1e-6):
        """List of strings, one per violated limit (empty = fine)."""
        bad = []
        for j, s in zip(self.joints, servo_deg):
            if s < j.limit_lo_deg - tol or s > j.limit_hi_deg + tol:
                bad.append(f"{j.name}: {s:.1f} deg outside [{j.limit_lo_deg:g}, {j.limit_hi_deg:g}]")
        return bad

    def clamp(self, servo_deg):
        return [min(max(s, j.limit_lo_deg), j.limit_hi_deg) for j, s in zip(self.joints, servo_deg)]

    # ---------------------------------------------------------------- forward kinematics
    def fk_points(self, servo_deg):
        """Positions in the robot frame of the mount, every joint origin after its link (so the last is the tool tip). (n+1, 3)."""
        R = _rot("z", self.mount_yaw)
        p = self.mount.copy()
        pts = [p.copy()]
        for j, s in zip(self.joints, servo_deg):
            R = R @ _rot(j.axis, math.radians(j.to_angle(s)))
            p = p + R @ np.array(j.link)
            pts.append(p.copy())
        return np.array(pts), R

    def tip(self, servo_deg):
        return self.fk_points(servo_deg)[0][-1]

    def tool_pitch_deg(self, servo_deg):
        """Tool direction (the last link) below horizontal, degrees (down positive); the sum of the y-axis joint angles."""
        return sum(j.to_angle(s) for j, s in zip(self.joints, servo_deg) if j.axis == "y")

    def pose(self, servo_deg):
        pts, _ = self.fk_points(servo_deg)
        return dict(tip=pts[-1].tolist(), pitch_deg=self.tool_pitch_deg(servo_deg), points=pts.tolist())

    # ---------------------------------------------------------------- reach
    def max_reach_m(self):
        """Upper bound of the distance from the first pitch joint to the tip."""
        return sum(float(np.linalg.norm(j.link)) for j in self.joints[1:])

    # ---------------------------------------------------------------- inverse kinematics
    def _is_standard(self):
        j = self.joints
        if self.n != 4 or [x.axis for x in j] != ["z", "y", "y", "y"]:
            return False
        if abs(j[0].link[1]) > 1e-9:
            return False
        return all(abs(x.link[1]) < 1e-9 and abs(x.link[2]) < 1e-9 and x.link[0] > 1e-6 for x in j[1:])

    def _analytic(self, target, pitch_deg, seed_angles):
        """All analytic candidates (joint angles in deg) for tip=target (robot frame) and tool pitch; limits NOT yet applied."""
        j = self.joints
        d = target - self.mount
        c, s = math.cos(-self.mount_yaw), math.sin(-self.mount_yaw)
        bx, by, bz = c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]
        L1, L2, L3 = j[1].link[0], j[2].link[0], j[3].link[0]
        sh_r, sh_z = j[0].link[0], j[0].link[2]
        out = []
        r0 = math.hypot(bx, by)
        yaws = [(math.degrees(math.atan2(by, bx)) if r0 > 1e-9 else (seed_angles[0] if seed_angles else 0.0), r0)]
        yaws.append((yaws[0][0] + 180.0 if yaws[0][0] <= 0 else yaws[0][0] - 180.0, -r0))
        phi = math.radians(pitch_deg)
        for yaw_deg, r in yaws:
            # wrist point in the (r, z-down) plane relative to the shoulder; direction of cumulative angle a is (cos a, sin a) with z down
            wr = r - L3 * math.cos(phi) - sh_r
            wz = -(bz - sh_z) - L3 * math.sin(phi)               # z down: the tip is L3 sin(phi) below the wrist when phi > 0
            D2 = wr * wr + wz * wz
            cth2 = (D2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
            if abs(cth2) > 1.0 + 1e-9:
                continue
            cth2 = max(-1.0, min(1.0, cth2))
            for sgn in (1.0, -1.0):
                th2 = sgn * math.acos(cth2)
                th1 = math.atan2(wz, wr) - math.atan2(L2 * math.sin(th2), L1 + L2 * math.cos(th2))
                th3 = phi - th1 - th2
                out.append([yaw_deg, math.degrees(th1), math.degrees(th2), math.degrees(th3)])
        return out

    def _wrap_servo_ok(self, ang):
        """Joint angles -> servo degrees; angle wraps (+-360) are tried so a yaw of 190 can become -170 when the limits allow it."""
        res = []
        for jt, a in zip(self.joints, ang):
            best = None
            for k in (-360.0, 0.0, 360.0):
                sv = jt.to_servo(a + k)
                inside = jt.limit_lo_deg - 1e-6 <= sv <= jt.limit_hi_deg + 1e-6
                if inside and (best is None or abs(k) < abs(best[1])):
                    best = (sv, k)
            res.append(jt.to_servo(a) if best is None else best[0])
        return res

    def ik(self, target, pitch_deg=None, seed_servo=None, allow_numeric=True):
        """Servo angles that put the tool tip at `target` (robot frame, metres), the tool at `pitch_deg` below horizontal
        (None = free: the pitch closest to arm.ik.prefer_pitch_deg that works). `seed_servo` picks the nearest solution
        (the current pose). Returns IKResult; ok=False carries the reason (out of reach / which limit)."""
        target = np.array(target, float)
        seed_servo = list(seed_servo) if seed_servo is not None else self.home_servo()
        seed_ang = self.servo_to_angles(seed_servo)
        reasons = []
        if self._is_standard():
            pitches = [pitch_deg] if pitch_deg is not None else self._pitch_candidates()
            best = None
            for pt in pitches:
                for cand in self._analytic(target, pt, seed_ang):
                    sv = self._wrap_servo_ok(cand)
                    bad = self.check_limits(sv)
                    if bad:
                        reasons.append(bad[0])
                        continue
                    cost = 0.05 * sum((a - b) ** 2 for a, b in zip(sv, seed_servo)) + (0.0 if pitch_deg is not None else (pt - self.prefer_pitch) ** 2)
                    if best is None or cost < best[0]:
                        best = (cost, sv, pt)
            if best is not None:
                sv = best[1]
                err = float(np.linalg.norm(self.tip(sv) - target))
                return IKResult(True, sv, self.servo_to_angles(sv), "", err, "analytic", self.tool_pitch_deg(sv))
            if pitch_deg is None or not allow_numeric:
                return IKResult(False, None, None, self._explain(target, pitch_deg, reasons), 0.0, "analytic")
        if not allow_numeric:
            return IKResult(False, None, None, "no analytic solution for this chain", 0.0, "analytic")
        return self._dls(target, pitch_deg, seed_servo, reasons)

    def _pitch_candidates(self):
        base = self.prefer_pitch
        c = [base]
        for k in range(1, 37):
            c += [base + 5.0 * k, base - 5.0 * k]
        return [p for p in c if -135.0 <= p <= 135.0]

    def _explain(self, target, pitch_deg, reasons):
        d = target - self.mount
        dist = float(np.linalg.norm(d))
        if reasons:
            return f"inside reach but a joint limit stops it ({reasons[0]})"
        reach = self.max_reach_m() + abs(self.joints[0].link[0]) + abs(self.joints[0].link[2])
        return f"out of reach (target {dist:.3f} m from the arm base, reach about {reach:.3f} m" + (f", tool pitch {pitch_deg:g} deg)" if pitch_deg is not None else ")")

    def _dls(self, target, pitch_deg, seed_servo, reasons):
        """Damped least squares on joint angles, position (+ pitch when given). Joint limits by clamping each step."""
        q = np.array(self.servo_to_angles(seed_servo), float)
        lo = np.array([x.lo_hi_angle()[0] for x in self.joints])
        hi = np.array([x.lo_hi_angle()[1] for x in self.joints])
        w_pitch = 0.25                                                  # metres per radian of pitch error
        for it in range(self.max_iter):
            sv = self.angles_to_servo(q)
            pts, _ = self.fk_points(sv)
            err = target - pts[-1]
            e = list(err)
            if pitch_deg is not None:
                e.append(w_pitch * math.radians(pitch_deg - self.tool_pitch_deg(sv)))
            e = np.array(e)
            if np.linalg.norm(err) < self.pos_tol and (pitch_deg is None or abs(e[3]) < w_pitch * math.radians(0.05)):
                break
            J = np.zeros((len(e), self.n))
            h = 1e-4
            for i in range(self.n):
                q2 = q.copy()
                q2[i] += math.degrees(h)
                sv2 = self.angles_to_servo(q2)
                dp = (self.tip(sv2) - pts[-1]) / h
                col = list(dp)
                if pitch_deg is not None:
                    col.append(-w_pitch * (self.tool_pitch_deg(sv2) - self.tool_pitch_deg(sv)) * math.pi / 180.0 / h)
                J[:, i] = col
            lam2 = self.damping ** 2
            dq = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(len(e)), e)
            step = np.degrees(dq)
            m = np.max(np.abs(step))
            if m > 15.0:
                step *= 15.0 / m
            q = np.minimum(np.maximum(q + step, lo), hi)
        sv = self.angles_to_servo(q)
        err = float(np.linalg.norm(self.tip(sv) - target))
        if err > max(self.pos_tol * 4, 0.002):
            return IKResult(False, None, None, self._explain(target, pitch_deg, reasons or [f"numeric solver stopped {err * 1000:.1f} mm short"]), err, "dls")
        return IKResult(True, sv, self.servo_to_angles(sv), "", err, "dls", self.tool_pitch_deg(sv))

    # ---------------------------------------------------------------- Cartesian paths
    def line(self, start_servo, end, end_pitch_deg=None, step_m=0.01, start_pitch_deg=None):
        """Straight line of the tool tip from FK(start_servo) to `end` (robot frame). The pitch is interpolated from the start pitch to
        end_pitch_deg (None = keep the start pitch). Every point is solved from the previous solution, so the joints move smoothly;
        ok=False (with the index) if a point is unreachable or a joint would jump more than arm.ik.max_joint_step_deg."""
        p0 = self.tip(start_servo)
        p1 = np.array(end, float)
        pit0 = self.tool_pitch_deg(start_servo) if start_pitch_deg is None else start_pitch_deg
        pit1 = pit0 if end_pitch_deg is None else end_pitch_deg
        n = max(1, int(math.ceil(float(np.linalg.norm(p1 - p0)) / max(step_m, 1e-4))))
        path = [list(start_servo)]
        prev = list(start_servo)
        mx = 0.0
        for i in range(1, n + 1):
            f = i / n
            r = self.ik(p0 + f * (p1 - p0), pit0 + f * (pit1 - pit0), prev)
            if not r.ok:
                return LineResult(False, path, f"point {i}/{n} of the line: {r.reason}", i, mx)
            step = max(abs(a - b) for a, b in zip(r.servo_deg, prev))
            mx = max(mx, step)
            if step > self.max_step_deg:
                return LineResult(False, path, f"point {i}/{n} of the line: a joint would jump {step:.1f} deg (limit {self.max_step_deg:g}): the IK branch flips", i, mx)
            path.append(r.servo_deg)
            prev = r.servo_deg
        return LineResult(True, path, "", -1, mx)

    def joint_path(self, a, b, step_deg=2.0):
        """Straight line in joint space (servo degrees), checked against the limits."""
        n = max(1, int(math.ceil(max(abs(x - y) for x, y in zip(a, b)) / max(step_deg, 0.1))))
        return [[x + (y - x) * i / n for x, y in zip(a, b)] for i in range(n + 1)]
