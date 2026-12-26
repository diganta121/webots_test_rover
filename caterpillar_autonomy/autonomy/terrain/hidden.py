"""Ground the camera cannot see because it falls away behind an edge: the far side of a hill, a ledge seen from above, the near wall of a hole.

No cell there is ever measured, so the floor map calls it "unknown", which the route crosses gladly (it must, to explore) and the safety judge skips
(Webots medium 2026-12-25: the rover drove nose-down onto a 30 deg side that it had looked over for 5 s from 1.2 - 1.7 m).
But the picture proves what it is: two neighbouring pixels of one picture column, the lower one on the edge A, the upper one on the ground B far below. The
ground between them falls from A to B, so somewhere it is at least as steep as the line A - B. That line is the line of sight: from h above the ground at the
distance d a side is hidden only when it is steeper than atan(h / d). From 1.8 m (camera 0.6 m high) that is 18 deg, the limit for driving. So:
  far away    the side is hidden, but may still be gentle: nothing is said (it stays unknown, the route may go nearer and look)
  near        gentle sides have come into view; what is still hidden is too steep = remembered as an edge
A thing standing on the ground (stone, wall) hides the ground behind it too: that says nothing about the ground, such lines are left out.
"""
import math

import cv2
import numpy as np

from .cloud import level_rotation, mount_rotation, mount_translation

DEFAULTS = {
    "enabled": True,
    "slack_deg": 2.0,     # a line this much steeper than the limit is an edge (errors of the attitude). Limit: terrain.limits.max_slope_deg for the route map,
                          # terrain.route.stop_slope_deg for the safety map (with one limit for both, safety stood 29 times on 17 - 20 deg the route may use)
    "drop_m": 0.06,       # ... that falls at least this much (terrain.limits.max_step_m + noise): a wheel rolls down less than that
    "range_m": 2.5,       # edges farther from the camera are not judged
    "mark_m": 0.20,       # this much of the hidden ground behind the edge is marked (enough to be in every way that crosses it)
    "looks": 2,           # pictures that must agree
    "keep_s": 60.0,       # the safety map (odometry frame) forgets an edge, and a crater it has measured, after this long (plain ground after local.keep_s);
                          # the map of the arena keeps an edge until the ground is measured
    "step_looks": 4,      # a measured step / stone that this many pictures (0.25 s apart) have shown is remembered for keep_s too (0 = only craters, as before 2026-12-26)
    "face_deg": 35.0,     # A is the top of a thing (stone, wall) when within 0.5 m in front of it faces steeper than this ...
    "face_m": 0.05,       # ... rise at least this much together,
    "thing_w_m": 0.50,    # ... or when its top is narrower than this: it falls that much on BOTH sides (close by, the face is below the picture: easy3 seed 3)
}


def find(fr, mount, att, c, limits_deg, min_z=0.3, max_z=6.0):
    """One depth picture (DepthFrame), the camera mount, the rover's (roll, pitch) and slope limits (deg) -> per limit (edge, open): two (N, 2) arrays of points
    in the level robot frame.
    edge: on hidden ground that is too steep. open: on ground between two pixels that is not, from near enough to tell (evidence against an older edge)."""
    none = np.zeros((0, 2))
    z = np.asarray(fr.depth, np.float64)
    h, w = z.shape
    ok = (z > min_z) & (z < max_z)
    if h < 2 or not ok.any():
        return [(none, none) for _ in limits_deg]
    L = level_rotation(att[0], att[1])
    R, o = L @ mount_rotation(mount), L @ mount_translation(mount)
    xn, yn = ((np.arange(w) - fr.cx) / fr.fx)[None, :], ((np.arange(h) - fr.cy) / fr.fy)[:, None]
    X, Y, Z = (np.where(ok, (R[k, 0] * xn + R[k, 1] * yn + R[k, 2]) * z, np.nan) for k in range(3))      # relative to the camera
    # A = this row, B = the next measured pixel above it in the same column (at most 3 rows up: a few missing pixels are no edge)
    bx, by, bz = (np.full((h, w), np.nan) for _ in range(3))
    for up in (3, 2, 1):
        k = np.zeros((h, w), bool)
        k[up:] = ok[:-up]
        for dst, src in ((bx, X), (by, Y), (bz, Z)):
            dst[k] = np.vstack([np.full((up, w), np.nan), src[:-up]])[k]
    run, drop, r = np.hypot(bx - X, by - Y), Z - bz, np.hypot(X, Y)
    with np.errstate(invalid="ignore"):
        near = ok & (r < float(c["range_m"])) & (run > 0.02) & (np.hypot(bx, by) > r)
    tans = [math.tan(math.radians(float(d) + float(c["slack_deg"]))) for d in limits_deg]
    with np.errstate(invalid="ignore"):
        falls = near & (drop > float(c["drop_m"])) & (drop > min(tans) * run)
    steep = falls.copy()
    if steep.any():
        v, u = np.nonzero(steep)
        tan_f, face = math.tan(math.radians(float(c["face_deg"]))), np.zeros(len(v))
        px, py, pz = X[v, u], Y[v, u], Z[v, u]                   # going down the column = nearer to the camera
        for down in range(1, 25):
            q = np.minimum(v + down, h - 1)
            nx, ny, nz = X[q, u], Y[q, u], Z[q, u]
            with np.errstate(invalid="ignore"):
                m = np.isfinite(nz) & (np.hypot(nx - X[v, u], ny - Y[v, u]) < 0.5)
                rise = pz - nz
                face += np.where(m & (rise > tan_f * np.hypot(nx - px, ny - py)), rise, 0.0)
            px, py, pz = np.where(m, nx, px), np.where(m, ny, py), np.where(m, nz, pz)
        thing = face > float(c["face_m"])
        # the point about 0.1 m nearer to the camera, still on the same top (or the nearest one of the column): on a crest that bends away it is well inside
        gv, r0 = v.copy(), r[v, u]
        for down in range(1, 13):
            q = np.minimum(v + down, h - 1)
            with np.errstate(invalid="ignore"):
                gv = np.where(ok[q, u] & (r0 - r[gv, u] < 0.1) & (np.abs(Z[q, u] - Z[v, u]) < float(c["face_m"])), q, gv)

        def low(sign, d):
            """(the surface d metres to one side is lower by face_m, that place is outside the picture)."""
            q = u + sign * np.ceil(d / z[gv, u] * fr.fx).astype(int)
            m, out = (q >= 0) & (q < w), np.zeros(len(v), bool)
            with np.errstate(invalid="ignore"):
                out[m] = Z[gv[m], q[m]] < Z[gv[m], u[m]] - float(c["face_m"])
            return out, ~m
        for share in (0.1, 0.3, 0.5, 0.7, 0.9):                  # wherever on the top this column is
            (a, a_out), (b, b_out) = low(-1, share * float(c["thing_w_m"])), low(1, (1.0 - share) * float(c["thing_w_m"]))
            thing |= (a & (b | b_out)) | (b & a_out)             # one side not in the picture: it may be a stone, nothing is claimed
        steep[v[thing], u[thing]] = False
        beside = np.ones((9, 7), np.uint8)                       # an edge goes on in the columns beside it (in a coarse picture not in every one); one
        beside[:, 3] = 0                                         # column alone is the rim of a stone or noise
        steep &= cv2.dilate(steep.astype(np.uint8), beside).astype(bool)

    def along(mask, reach):
        """Points every 4 cm on the lines A - B, from A on."""
        ax, ay, dx, dy, n = X[mask], Y[mask], (bx - X)[mask], (by - Y)[mask], run[mask]
        out = []
        for s in np.arange(0.02, reach + 1e-6, 0.04):
            k = s < n
            out.append(np.stack([ax[k] + dx[k] / n[k] * s + o[0], ay[k] + dy[k] / n[k] * s + o[1]], 1))
        return np.concatenate(out) if out else none
    out = []
    for tan in tans:
        with np.errstate(invalid="ignore"):
            edge = steep & (drop > tan * run)
            flat = near & (-Z > tan * r) & ~(falls & (drop > tan * run))       # the line of sight itself is steep enough to show such a side: there is none
        out.append((along(edge, float(c["mark_m"])), along(flat, 0.30)))
    return out
