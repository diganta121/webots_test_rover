"""Mount and field of view of the rear camera from ONE tag that the front camera sees before a turn on the spot and the rear camera after half a lap.

Pure numbers, no rover: autonomy/selftest.py (t_rear_cal) turns, drives and collects the pictures, this module solves. Every view is the four corners of
the tag in one camera with the odometry pose (gyro + wheels) of that moment. One least-squares fit over all views of all distances finds the six values of
the rear camera TOGETHER with everything that is only known roughly: the front mount, the tag size, the scale of the gyro, the point the rover really turns
about, slip and the tilt of the ground at every stop. Those enter with the size of their usual error (SIGMA), so the uncertainty given for each value
includes them. A value the geometry cannot tell from another one shows up as a large uncertainty: solve() then wants the tape value (see `tape`)."""
import math

import numpy as np

from .extrinsics import R_from_ypr, tag_corners

KEYS = ("x_m", "y_m", "z_m", "pitch_deg", "yaw_deg", "hfov_rad")
NAMES = dict(x_m="forward offset", y_m="sideways offset", z_m="height", pitch_deg="tilt", yaw_deg="direction", hfov_rad="field of view")
LENGTHS = ("x_m", "y_m", "z_m")
# largest uncertainty (2 sigma) with which a value counts as measured; the field of view as a share
LIMIT = dict(x_m=0.08, y_m=0.08, z_m=0.04, pitch_deg=1.2, yaw_deg=1.2, hfov_rad=0.04)
# usual errors (1 sigma) of everything that is not solved for: metres, degrees, shares
SIGMA = dict(px=0.3, front_xy=0.01, front_z=0.01, front_pitch=0.4, front_yaw=0.3, front_roll=0.3, front_f=0.007, tag=0.004, gyro=0.01, centre_x=0.05, centre_y=0.03,
             slip_xy=0.006, slip_yaw=0.15, ground=0.2, tag_z=0.5, tag_lean=2.0, rear_roll=2.0)
_WIDE = (0.5, 0.5, 0.5, 20.0, 20.0, 0.3)                    # what is believed about the rear camera before: as good as nothing


def upright(c):
    """Four corners in any order -> top-left, top-right, bottom-right, bottom-left. The detectors count them differently; the tag stands upright."""
    c = np.asarray(c, float).reshape(4, 2)
    c = c[np.argsort(c[:, 0])]
    a, b = c[:2][np.argsort(c[:2, 1])], c[2:][np.argsort(c[2:, 1])]
    return np.array([a[0], b[0], b[1], a[1]])


def _look(P, x, y, z, yaw, pitch, roll):
    """Points (n, 3) of the robot frame -> picture plane (u, v) of a camera with this mount, focal length 1. Angles in degrees."""
    d = (P - np.array([x, y, z])) @ R_from_ypr(math.radians(yaw), math.radians(pitch), math.radians(roll))
    return d[:, :2] / np.maximum(d[:, 2:3], 0.05)


def _rot(yaw, pitch, roll):
    from .extrinsics import R0
    return R_from_ypr(yaw, pitch, roll) @ R0.T


class Problem:
    """views: [dict(station, cam 'front' | 'rear', pose (x, y, yaw) of the odometry, uv (4, 2) corners on the picture plane as the BELIEVED lens gives them, f px)]"""

    def __init__(self, views, front, rear, size, fixed=None, fit_fov=True, sigma=None):
        self.S = s = dict(SIGMA, **(sigma or {}))
        self.views, self.front, self.size = views, front, float(size)
        self.stations = sorted({v["station"] for v in views})
        self.first = {k: next(v for v in views if v["station"] == k) for k in self.stations}
        self.rear0 = np.array([rear["x_m"], rear["y_m"], rear["z_m"], rear["pitch_deg"], rear["yaw_deg"], 0.0], float)
        wide = np.array(_WIDE)
        for k, (v, sig) in (fixed or {}).items():              # a tape value and how well a tape measures it
            self.rear0[KEYS.index(k)], wide[KEYS.index(k)] = v, sig
        if not fit_fov:
            wide[5] = 1e-6                                     # the lens comes from a calibration file
        names = ("rear_roll", "front_xy", "front_xy", "front_z", "front_pitch", "front_yaw", "front_roll", "front_f", "tag", "gyro", "centre_x", "centre_y", "tag_lean", "tag_z")
        self.n0 = 6 + len(names)
        per = [s["slip_xy"], s["slip_xy"], s["slip_yaw"], s["ground"], s["ground"]]
        self.scale = np.concatenate([wide, [s[n] for n in names], np.tile([1.0, 1.0, 20.0], len(self.stations)), np.tile(per, len(views))])
        self.tag0 = {}
        f = front
        for k in self.stations:                                # first guess of the tag from a front view: distance from its height in the picture
            v = next((v for v in views if v["station"] == k and v["cam"] == "front"), None)
            if v is None:
                raise ValueError("a distance without a front view")
            up = R_from_ypr(math.radians(f["yaw_deg"]), math.radians(f["pitch_deg"]))
            h = 0.5 * (np.linalg.norm(v["uv"][3] - v["uv"][0]) + np.linalg.norm(v["uv"][2] - v["uv"][1]))
            p = up @ (np.append(v["uv"].mean(axis=0), 1.0) * self.size / h) + np.array([f["x_m"], f["y_m"], f["z_m"]])
            a = self._rel(v)[2]
            self.tag0[k] = (math.cos(a) * p[0] - math.sin(a) * p[1], math.sin(a) * p[0] + math.cos(a) * p[1], p[2])
        self.z0 = float(np.mean([t[2] for t in self.tag0.values()]))

    def _rel(self, v):
        """Odometry pose of a view from the first one of its distance."""
        a, b = self.first[v["station"]]["pose"], v["pose"]
        c, s = math.cos(a[2]), math.sin(a[2])
        dx, dy = b[0] - a[0], b[1] - a[1]
        return c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2])) + 2.0 * math.pi * round(
            (v.get("turned", b[2] - a[2]) - math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))) / (2.0 * math.pi))

    def residuals(self, q):
        p = q * self.scale
        rear, n = self.rear0 + p[:6], p[6:self.n0]
        f, out = self.front, []
        for i, v in enumerate(self.views):
            k = self.stations.index(v["station"])
            t = p[self.n0 + 3 * k:self.n0 + 3 * k + 3]
            tx, ty, _ = self.tag0[v["station"]]
            corners = tag_corners(dict(x=tx + t[0], y=ty + t[1], z=self.z0 + n[13], normal_yaw=math.atan2(-ty, -tx) + math.radians(t[2]), tilt_deg=n[12],
                                       size_m=self.size * (1.0 + n[8])))
            e = p[self.n0 + 3 * len(self.stations) + 5 * i:][:5]
            x, y, a = self._rel(v)
            a *= 1.0 + n[9]
            c, s = math.cos(a), math.sin(a)
            # the rover turns about (centre_x, centre_y), not about its own zero point
            x += n[10] - (c * n[10] - s * n[11]) + e[0]
            y += n[11] - (s * n[10] + c * n[11]) + e[1]
            P = (corners - np.array([x, y, 0.0])) @ _rot(a + math.radians(e[2]), math.radians(e[3]), math.radians(e[4]))
            if v["cam"] == "front":
                uv = _look(P, f["x_m"] + n[1], f["y_m"] + n[2], f["z_m"] + n[3], f["yaw_deg"] + n[5], f["pitch_deg"] + n[4], n[6]) * (1.0 + n[7])
            else:
                uv = _look(P, rear[0], rear[1], rear[2], rear[4], rear[3], n[0]) * math.exp(rear[5])
            out.append(((uv - v["uv"]) * v["f"] / self.S["px"]).ravel())
        return np.concatenate(out + [q])

    def solve(self, steps=25):
        q, lam = np.zeros(len(self.scale)), 1e-3
        r = self.residuals(q)
        for _ in range(steps):
            J = self._jac(q, r)
            A, g = J.T @ J, J.T @ r
            while lam < 1e8:
                dq = np.linalg.solve(A + lam * np.diag(np.diag(A)), -g)
                r2 = self.residuals(q + dq)
                if r2 @ r2 < r @ r:
                    break
                lam *= 10.0
            else:
                break
            done = r @ r - r2 @ r2 < 1e-6 * (r @ r) + 1e-9
            q, r, lam = q + dq, r2, max(lam / 10.0, 1e-9)
            if done:
                break
        J = self._jac(q, r)
        C = np.linalg.inv(J.T @ J)
        return q, r, C

    def _jac(self, q, r, h=1e-5):
        J = np.empty((len(r), len(q)))
        for i in range(len(q)):
            d = q.copy()
            d[i] += h
            J[:, i] = (self.residuals(d) - r) / h
        return J


def _once(views, front, rear, size, hfov, fixed, fit_fov, sigma):
    pr = Problem(views, front, rear, size, fixed, fit_fov, sigma)
    q, r, C = pr.solve()
    n = 8 * len(views)
    chi = math.sqrt(float(r @ r) / n)                            # data and priors against the n measured numbers: 1 = the errors are as large as assumed
    v = pr.rear0 + q[:6] * pr.scale[:6]
    sd = np.sqrt(np.diag(C)[:6]) * pr.scale[:6] * max(1.0, chi)
    corr = C[:6, :6] / np.sqrt(np.outer(np.diag(C)[:6], np.diag(C)[:6]))
    val = dict(zip(KEYS, (float(a) for a in v)))
    val["hfov_rad"] = 2.0 * math.atan(math.tan(hfov / 2.0) / math.exp(v[5]))
    unc = dict(zip(KEYS, (2.0 * float(a) for a in sd)))
    unc["hfov_rad"] *= math.sin(val["hfov_rad"])                  # share of the focal length -> radians of the field of view
    rms = float(np.sqrt(np.mean((r[:n] * pr.S["px"]) ** 2)) * math.sqrt(2.0))
    return dict(value=val, unc=unc, corr=corr, chi=chi, rms_px=rms, roll_deg=float(q[6] * pr.scale[6]), centre=tuple(float(a) for a in (q * pr.scale)[16:18]))


def _too_wide(res):
    return [k for k in KEYS if res["unc"][k] > LIMIT[k] * (res["value"][k] if k == "hfov_rad" else 1.0)]


def _partner(res, k):
    """The value `k` is mixed up with most."""
    c = np.abs(res["corr"][KEYS.index(k)]).copy()
    c[KEYS.index(k)] = 0.0
    return KEYS[int(np.argmax(c))], float(np.max(c))


def solve(views, front, rear, size, hfov, tape=None, fit_fov=True, sigma=None):
    """-> dict(value, unc (2 sigma), rms_px, chi, roll_deg, centre, taped [keys taken from the tape], mixed {key: key it cannot be told from}, open [keys still not known]).
    front / rear: the mounts as set now (x_m, y_m, z_m, pitch_deg, yaw_deg); hfov: the field of view `uv` was computed with.
    tape(key) -> (value, sigma m) or None: asked for a length the pictures cannot give."""
    fixed, mixed = {}, {}
    res = _once(views, front, rear, size, hfov, fixed, fit_fov, sigma)
    while True:
        wide = _too_wide(res)
        want = [k for k in wide if k in LENGTHS and k not in fixed]
        # a tilt or lens that is not known, although every length is: the length it is mixed up with would settle it
        want += [p for p in (_partner(res, k)[0] for k in wide if k not in LENGTHS) if p in LENGTHS and p not in fixed and p not in want]
        if not want or tape is None:
            break
        k = max(want, key=lambda q: res["unc"][q])
        mixed[k] = _partner(res, k)[0]
        t = tape(k)
        fixed[k] = t if t is not None else (rear[k], _WIDE[KEYS.index(k)])
        res = _once(views, front, rear, size, hfov, fixed, fit_fov, sigma)
    for k in _too_wide(res):
        mixed.setdefault(k, _partner(res, k)[0])
    return dict(res, taped=[k for k in fixed if k not in _too_wide(res)], mixed=mixed, open=_too_wide(res))


def disagreement(views, front, rear, size, hfov_was, hfov, centre=(0.0, 0.0)):
    """How far the tag seen by the rear camera (with this mount) is from where the front camera and the turn say it is: worst (direction deg, distance share)
    of the distances measured. Each picture is read alone, as the driving code does it, so this is the error the rover would really have.
    centre: the point the rover turns about, from solve()."""
    import cv2
    k, out, h = math.tan(hfov / 2.0) / math.tan(hfov_was / 2.0), [], size / 2.0
    pr = Problem(views, front, rear, size)
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])

    def place(v):
        """(tag, rover) on the floor, in the frame of the first view of this distance."""
        m, s = (front, 1.0) if v["cam"] == "front" else (rear, k)
        _, _, t = cv2.solvePnP(obj, np.asarray(v["uv"], float) * s, np.eye(3), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        p = R_from_ypr(math.radians(m["yaw_deg"]), math.radians(m["pitch_deg"])) @ t.ravel() + np.array([m["x_m"], m["y_m"], m["z_m"]])
        x, y, a = pr._rel(v)
        c, s = math.cos(a), math.sin(a)
        o = np.array([x + centre[0] - (c * centre[0] - s * centre[1]), y + centre[1] - (s * centre[0] + c * centre[1])])
        return o + np.array([c * p[0] - s * p[1], s * p[0] + c * p[1]]), o
    for st in pr.stations:
        F = [place(v)[0] for v in views if v["station"] == st and v["cam"] == "front"]
        B = [place(v) for v in views if v["station"] == st and v["cam"] == "rear"]
        if F and B:
            f, b, o = np.mean(F, axis=0), np.mean([q[0] for q in B], axis=0), np.mean([q[1] for q in B], axis=0)
            d = math.atan2(*(b - o)[::-1]) - math.atan2(*(f - o)[::-1])
            out.append((math.degrees(math.atan2(math.sin(d), math.cos(d))), float(np.linalg.norm(b - o) / np.linalg.norm(f - o) - 1.0)))
    return (max((a for a, _ in out), key=abs), max((b for _, b in out), key=abs)) if out else (0.0, 0.0)
