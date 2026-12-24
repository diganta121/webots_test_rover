"""Rock memory in the corrected position frame (docs/PLAN_ROCKS.md Task 1).

Found 2026-12-24 (six Webots runs): the depth camera sees a small rock from 0.9 to 2 m, but the ground closer than about 0.7 m is out of its picture
and every memory lost the rock there: the odometry-frame safety memory (near_memory.py) drifts, the LiDAR grid erases it (beams pass over a low
rock to a far wall), RTAB-Map never has it. The rover then drove into it and jammed.

RockMap keeps the depth obstacle points as cells (jam / rockmap.cell_m) in the WORLD frame of the fused pose, and hands the confirmed ones back
in the robot frame as the safety extra `depth_rock` (a real stop source: Nav2 gets it through /hazards, the prefix `depth`).
  * input is the depth camera only: `update()` gets the depth obstacle points of one picture and the pose at its capture time. Never the layout,
    never sim.* truth;
  * a cell is confirmed after rockmap.confirm_frames pictures spread over rockmap.confirm_s (a one-picture glimpse never is);
  * FORGET ONLY BY LOOKING: a confirmed cell goes when the camera looked at its spot (spot inside the picture, floor visible there, nothing in
    front, within rockmap.look_range_m) for rockmap.forget_s without a hit. Never by age, never because a beam passed over it, and never when
    the spot is out of view (the blind strip in front of the nose);
  * a tag / wall fix that moves the pose moves the cells seen in the last rockmap.recent_s with it (`pose_jumped`), it does not clear them;
  * `held()`: a ghost must not block for ever: a cell nobody has seen for held_unseen_s that holds the rover for held_max_s is dropped.
    This removes only cells of this source, never a point of another one;
  * `bump()`: the jam detector says the rover stands against something: confirm the cells at the nose, or put a strip just in front of it.
Safety only: it adds stop points, it never drives.
"""
import math

import numpy as np

from .terrain.cloud import mount_rotation, mount_translation

S = 1 << 21                      # cell code = ix * S + iy (+ offset): neighbours are code +- S, +- 1
OFF = 1 << 20
UNCONFIRMED_TTL_S = 1.0          # a candidate cell that nobody hit again for this long was noise
TOL_M = 0.05                     # spot looked at: the depth there is at least (predicted floor depth - TOL_M - TOL_REL * depth) ...
TOL_REL = 0.02                   # ... (sensor noise grows with the range)
EDGE_DEG = 3.0                   # the spot must be this far inside the picture (a rocking body), as NearMemory._in_view
NOSE_AHEAD_M = 0.25              # bump(): cells this far ahead of the nose (and across the body width) are the ones the rover touches
STRIP_AT_M = 0.08                # bump() without any cell there: a strip this far in front of the nose
HELD_RADIUS_M = 1.5              # held(): only cells this close to the rover can be what holds it
JUMP_MIN_M = 0.02                # pose_jumped(): corrections smaller than this (and JUMP_MIN_RAD) are not applied to the cells
JUMP_MIN_RAD = math.radians(0.5)


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class RockMap:
    def __init__(self, cfg, log=None):
        self.cfg = cfg
        self.c = cfg["rockmap"]
        self.log = log
        self.mount = None                    # (height m, pitch deg) from the live floor fit; None = depth.z_m / pitch_deg
        self.cell = float(self.c["cell_m"])
        self.clear()

    # ------------------------------------------------------------------ state
    def clear(self):
        self.xy = np.zeros((0, 2))           # world frame, cell centre (mean of the hits)
        self.hits = np.zeros(0, int)         # pictures with a hit in this cell
        self.first = np.zeros(0)             # time of the first hit
        self.last = np.zeros(0)              # time of the last hit (= "seen")
        self.clr = np.zeros(0)               # seconds the spot was looked at without a hit
        self.sure = np.zeros(0, bool)
        self._t = None
        self._pose = None                    # last pose given to points(), for held()
        self._held_s = 0.0
        self.dropped = 0                     # cells removed by held() so far
        self.bumps = 0

    def _keys(self, xy):
        ij = np.floor(np.asarray(xy, float).reshape(-1, 2) / self.cell).astype(np.int64)
        return (ij[:, 0] + OFF) * S + (ij[:, 1] + OFF)

    def _keep(self, m):
        self.xy, self.hits, self.first, self.last, self.clr, self.sure = (a[m] for a in (self.xy, self.hits, self.first, self.last, self.clr, self.sure))

    @staticmethod
    def _to_world(p, pose):
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        return np.stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]], 1)

    @staticmethod
    def _to_robot(p, pose):
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        dx, dy = p[:, 0] - x, p[:, 1] - y
        return np.stack([c * dx + s * dy, -s * dx + c * dy], 1)

    # ------------------------------------------------------------------ the looking test
    def _looked(self, xy, fr, pose_cap):
        """Per cell: did this picture look at its spot (floor visible there, nothing in front of it)? Same geometry as NearMemory._in_view
        (inside the picture with a margin, past the minimum range, nearer than look_range_m), and in addition the depth pixel at the spot
        must be valid and not nearer than the floor should be: a rock there, or something in front of it, shows nearer."""
        dc = self.cfg["depth"]
        z_m, pitch = self.mount or (dc["z_m"], dc["pitch_deg"])
        m = dict(dc, z_m=float(z_m), pitch_deg=float(pitch))
        R, t = mount_rotation(m), mount_translation(m)
        r = self._to_robot(xy, pose_cap)
        rel = np.column_stack([r[:, 0], r[:, 1], np.zeros(len(r))]) - t
        cam = rel @ R                                                    # R^T (p - t) for every row
        zc = cam[:, 2]
        d = np.asarray(fr.depth)
        h, w = d.shape[:2]
        fy = fr.fy or fr.fx
        with np.errstate(divide="ignore", invalid="ignore"):
            u = fr.cx + fr.fx * cam[:, 0] / zc
            v = fr.cy + fy * cam[:, 1] / zc
        mu, mv = max(2.0, fr.fx * math.tan(math.radians(EDGE_DEG))), max(2.0, fy * math.tan(math.radians(EDGE_DEG)))
        ok = (zc > float(dc["min_range_m"]) + 0.1) & (np.hypot(r[:, 0] - dc["x_m"], r[:, 1] - dc["y_m"]) <= float(self.c["look_range_m"]))
        ok &= (u >= mu) & (u <= w - 1 - mu) & (v >= mv) & (v <= h - 1 - mv)
        out = np.zeros(len(xy), bool)
        if not ok.any():
            return out
        ui, vi = np.rint(u[ok]).astype(int), np.rint(v[ok]).astype(int)
        px = d[vi, ui].astype(float)
        valid = np.isfinite(px) & (px > 0.0)
        out[ok] = valid & (px >= zc[ok] - TOL_M - TOL_REL * zc[ok])
        return out

    # ------------------------------------------------------------------ input
    def update(self, obstacles, frame, pose_cap, t):
        """One depth picture. obstacles = robot-frame (fwd, left) points at capture time, frame = its DepthFrame, pose_cap = the FUSED pose
        (x, y, yaw) at capture time, t = now."""
        c = self.c
        dt = 0.0 if self._t is None else min(max(t - self._t, 0.0), 0.5)
        self._t = t
        pose_cap = tuple(float(v) for v in pose_cap[:3])
        dc = self.cfg["depth"]
        o = np.zeros((0, 2)) if obstacles is None else np.asarray(obstacles, float)
        o = o.reshape(len(o), -1)[:, :2] if len(o) else np.zeros((0, 2))
        if len(o):
            o = o[np.hypot(o[:, 0] - dc["x_m"], o[:, 1] - dc["y_m"]) <= float(c["max_range_m"])]
        back = float(dc.get("memory_behind_m", 0.0) or 0.0)
        if len(o) and back > 0.0:                          # only the front of a rock is seen: the unseen back counts as the rock, until the camera looks there
            ray = o - np.array([dc["x_m"], dc["y_m"]])
            ray /= np.maximum(np.hypot(ray[:, 0], ray[:, 1]), 1e-6)[:, None]
            o = np.vstack([o, o + 0.5 * back * ray, o + back * ray])
        hit_keys = np.zeros(0, np.int64)
        new_xy = np.zeros((0, 2))
        if len(o):
            w = self._to_world(o, pose_cap)
            keys = self._keys(w)
            hit_keys, inv = np.unique(keys, return_inverse=True)
            cnt = np.bincount(inv).astype(float)
            new_xy = np.stack([np.bincount(inv, w[:, 0]) / cnt, np.bincount(inv, w[:, 1]) / cnt], 1)
        # the cells that have a hit now or next to them are not "clear" (a rock edge moves by a cell between two pictures)
        near = np.unique(np.concatenate([hit_keys + a * S + b for a in (-1, 0, 1) for b in (-1, 0, 1)])) if len(hit_keys) else hit_keys
        have = self._keys(self.xy) if len(self.xy) else np.zeros(0, np.int64)
        # hits on existing cells
        if len(have):
            on = np.isin(have, hit_keys)
            self.hits[on] += 1
            self.last[on] = t
            self.clr[np.isin(have, near)] = 0.0
            # looking at the spot of the others
            idle = ~np.isin(have, near)
            if idle.any() and frame is not None:
                seen = np.zeros(len(have), bool)
                seen[idle] = self._looked(self.xy[idle], frame, pose_cap)
                self.clr[seen] += dt
        # new cells
        if len(hit_keys):
            fresh = ~np.isin(hit_keys, have)
            n = int(fresh.sum())
            if n:
                self.xy = np.vstack([self.xy, new_xy[fresh]])
                self.hits = np.concatenate([self.hits, np.ones(n, int)])
                self.first = np.concatenate([self.first, np.full(n, float(t))])
                self.last = np.concatenate([self.last, np.full(n, float(t))])
                self.clr = np.concatenate([self.clr, np.zeros(n)])
                self.sure = np.concatenate([self.sure, np.zeros(n, bool)])
        # confirm, forget
        self.sure |= (self.hits >= int(c["confirm_frames"])) & (self.last - self.first >= float(c["confirm_s"]))
        gone = (self.clr >= float(c["forget_s"])) | (~self.sure & (t - self.last > UNCONFIRMED_TTL_S))
        if gone.any():
            self._keep(~gone)
        self._cap()

    def _cap(self):
        n, cap = len(self.xy), int(self.c["max_cells"])
        if n > cap:                                                      # candidates first, then the confirmed cells nobody has seen for longest
            order = np.lexsort((self.last, self.sure))
            keep = np.zeros(n, bool)
            keep[order[n - cap:]] = True
            self._keep(keep)

    def pose_jumped(self, old, new, t):
        """The fused pose was corrected from `old` to `new` (x, y, yaw), e.g. by a tag or an arena wall: the cells seen in the last recent_s were
        placed with the old pose, so they move with the correction. Older cells stay (their pose error was another one)."""
        if not len(self.xy):
            return
        old, new = tuple(float(v) for v in old[:3]), tuple(float(v) for v in new[:3])
        dyaw = _wrap(new[2] - old[2])
        if math.hypot(new[0] - old[0], new[1] - old[1]) < JUMP_MIN_M and abs(dyaw) < JUMP_MIN_RAD:
            return
        recent = (t - self.last) <= float(self.c["recent_s"])
        if not recent.any():
            return
        self.xy[recent] = self._to_world(self._to_robot(self.xy[recent], old), new)
        keys = self._keys(self.xy)                                       # two cells may land in one: keep the one with more evidence
        order = np.lexsort((-self.hits, keys))
        first = np.concatenate([[True], keys[order][1:] != keys[order][:-1]])
        keep = np.zeros(len(keys), bool)
        keep[order[first]] = True
        for i in np.nonzero(~keep)[0]:                                   # merge what the dropped one knew into the kept one
            j = order[np.searchsorted(keys[order], keys[i])]
            self.hits[j] = max(self.hits[j], self.hits[i])
            self.first[j], self.last[j] = min(self.first[j], self.first[i]), max(self.last[j], self.last[i])
            self.sure[j] |= self.sure[i]
        self._keep(keep)

    def bump(self, pose, t):
        """A jam: the body stands against something. Confirm the cells at the nose; when there are none, put a strip just in front of it."""
        rb = self.cfg["robot"]
        x, y, th = (float(v) for v in pose[:3])
        c, s = math.cos(th), math.sin(th)
        half_l, half_w = 0.5 * float(rb["length_m"]), 0.5 * float(rb["width_m"])
        self.bumps += 1
        if len(self.xy):
            r = self._to_robot(self.xy, (x, y, th))
            at = (r[:, 0] > half_l - 0.05) & (r[:, 0] < half_l + NOSE_AHEAD_M) & (np.abs(r[:, 1]) < half_w)
            if at.any():
                self.sure[at] = True
                self.hits[at] = np.maximum(self.hits[at], int(self.c["confirm_frames"]))
                self.last[at] = t
                self.clr[at] = 0.0
                return int(at.sum())
        lat = np.arange(-half_w, half_w + 1e-9, self.cell)
        strip = np.stack([np.full(len(lat), half_l + STRIP_AT_M), lat], 1)
        w = self._to_world(strip, (x, y, th))
        have = set(self._keys(self.xy).tolist()) if len(self.xy) else set()
        keys = self._keys(w)
        add = np.array([k not in have for k in keys.tolist()], bool)
        n = int(add.sum())
        if n:
            self.xy = np.vstack([self.xy, w[add]])
            self.hits = np.concatenate([self.hits, np.full(n, int(self.c["confirm_frames"]))])
            self.first = np.concatenate([self.first, np.full(n, float(t))])
            self.last = np.concatenate([self.last, np.full(n, float(t))])
            self.clr = np.concatenate([self.clr, np.zeros(n)])
            self.sure = np.concatenate([self.sure, np.ones(n, bool)])
            self._cap()
        return n

    def held(self, dt, by_rocks):
        """Call every control cycle: by_rocks = the safety supervisor is blocked and the nearest stop point is a rock cell. When that lasts held_max_s,
        the cells near the rover that nobody has seen for held_unseen_s are dropped (a ghost cannot hold the rover for ever). Returns the number
        dropped. Only this source: nothing of another one is touched."""
        if not by_rocks or self._t is None:
            self._held_s = 0.0
            return 0
        self._held_s += max(float(dt), 0.0)
        if self._held_s < float(self.c["held_max_s"]) or not len(self.xy):
            return 0
        self._held_s = 0.0
        near = np.ones(len(self.xy), bool)
        if self._pose is not None:
            near = np.hypot(self.xy[:, 0] - self._pose[0], self.xy[:, 1] - self._pose[1]) <= HELD_RADIUS_M
        old = near & self.sure & ((self._t - self.last) >= float(self.c["held_unseen_s"]))
        n = int(old.sum())
        if n:
            self._keep(~old)
            self.dropped += n
            if self.log is not None:
                self.log(f"rock memory: {n} remembered rock cell(s), unseen for {self.c['held_unseen_s']:g} s, held the rover for "
                         f"{self.c['held_max_s']:g} s: dropped", "WARN", "safety")
        return n

    # ------------------------------------------------------------------ output
    def points(self, pose):
        """Confirmed cells within radius_m of `pose` (x, y, yaw), robot frame, (N, 2)."""
        pose = tuple(float(v) for v in pose[:3])
        self._pose = pose
        m = self.sure
        if not m.any():
            return np.zeros((0, 2))
        r = self._to_robot(self.xy[m], pose)
        return r[np.hypot(r[:, 0], r[:, 1]) <= float(self.c["radius_m"])]

    def world_points(self):
        """Confirmed cells, world frame (for tests and the replay)."""
        return self.xy[self.sure].copy()

    def status(self):
        return dict(cells=int(len(self.xy)), confirmed=int(self.sure.sum()), held_s=round(self._held_s, 1), dropped=int(self.dropped), bumps=int(self.bumps))
