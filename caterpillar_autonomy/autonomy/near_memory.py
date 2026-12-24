"""Short-term obstacle memory for the depth camera (safety only).

Found 2026-12-06 (simulator, LiDAR off, depth only): a rock right in front of the rover leaves the depth image at close range (below
the sensor's minimum range every pixel is invalid; at the image edge it is simply out of view), so the depth obstacles went empty
and the rover drove into the rock it had seen half a second earlier. The LiDAR does not have this blind zone; with the LiDAR off
nothing remembered the rock.

NearMemory keeps the depth obstacle points in the ODOMETRY frame (core.hist: never jumps, exact relative motion) and hands them back
in the robot frame of NOW, every control step, as a safety extra:
  * a remembered point the camera can see again (inside the horizontal view, between the minimum range and the maximum range) is
    dropped: the fresh frame decides there (a rock that moved or a false detection does not linger);
  * points out of view (too close, to the side, behind) stay for depth.memory_s, then expire; points further than
    depth.memory_radius_m from the rover are dropped.
  * "blind" check (depth.blind_stop): the lower centre of the image suddenly almost all invalid while the floor was visible a moment
    ago = something is closer than the minimum range: a short row of stop points right in front of the camera.
    The row is transient (it lives while the camera is blind), so after a back-off nothing remembered it and A* replanned across the
    unmapped corner (REGR-F, found 2026-12-07). With depth.blind_to_grid the FIRST blind frame of an episode also hands the row out
    (`blind_new`, robot frame) and the core writes it into the occupancy grid as hits. Kept as grid evidence, not as `pts`: the memory
    here is safety only (stop points) and would hold the rover at a spot A* still routes through.
Safety only: it adds stop points, it never removes any and never drives (the supervisor stays the last word).
"""
import math

import numpy as np


class NearMemory:
    def __init__(self, cfg):
        self.cfg = cfg
        self.mount = None                     # (height m, pitch deg) from the live floor fit; None = depth.z_m / pitch_deg
        self.pts = np.zeros((0, 2))           # odometry-frame (x, y)
        self.ts = np.zeros(0)                 # time each point was last seen
        self.first = np.zeros(0)              # ... the same, never moved on (limit for memory_still_s)
        self.old = np.zeros((0, 3))           # confirmed points that expired (x, y, first seen): no stop points any more, see old_ahead()
        self._seen = {}                       # odometry cell (0.2 m) -> seconds an obstacle was seen there (zone missions: see _confirm)
        self._sure = set()                    # ... the cells that reached depth.memory_confirm_s and have not faded since
        self._upd = None                      # time of the last update()
        self._at = None                       # (t, x, y) of the last points() call
        self.blind = False
        self.valid_ref = None                 # running valid fraction of the lower centre band (what "normal" looks like)
        self.blind_pts = np.zeros((0, 2))
        self.blind_new = np.zeros((0, 2))     # robot-frame stop row of the FIRST blind frame of an episode (depth.blind_to_grid), else empty

    @property
    def c(self):
        return self.cfg["depth"]

    @staticmethod
    def _to_odo(p_robot, odo):
        x, y, th = odo
        c, s = math.cos(th), math.sin(th)
        return np.stack([x + c * p_robot[:, 0] - s * p_robot[:, 1], y + s * p_robot[:, 0] + c * p_robot[:, 1]], 1)

    @staticmethod
    def _to_robot(p_odo, odo):
        x, y, th = odo
        c, s = math.cos(th), math.sin(th)
        dx, dy = p_odo[:, 0] - x, p_odo[:, 1] - y
        return np.stack([c * dx + s * dy, -s * dx + c * dy], 1)

    def _in_view(self, p_robot, fr):
        """Robot-frame points where the depth camera would see even a low rock in this frame (inside the horizontal view, past the minimum
        range, and not below the bottom of the picture). 2026-12-22: without the last test a 12-15 cm rock seen from a camera 0.366 m up was
        forgotten 0.3 m in front of it, and the rover drove into it at full speed."""
        c = self.c
        z_m, pitch = self.mount or (c["z_m"], c["pitch_deg"])       # 2026-12-22: 9 deg wrong, rocks below the picture counted as "in view and gone"
        w = fr.depth.shape[1]
        half = math.atan2(w / 2.0, fr.fx) - math.radians(3.0)
        fwd, left = p_robot[:, 0] - c["x_m"], p_robot[:, 1] - c["y_m"]
        rng = np.hypot(fwd, left)
        down = math.atan2(fr.depth.shape[0] - fr.cy, fr.fy or fr.fx) + math.radians(float(pitch) - 3.0)   # lowest ray; 3 deg for a rocking body
        low = float(z_m) - fwd * math.tan(max(down, 0.0)) <= 0.0        # it gets down to the floor there: a rock is seen whole, not just its top
        return low & (fwd > 0) & (np.abs(np.arctan2(left, fwd)) < half) & (rng > c["min_range_m"] + 0.1) & (rng < c["max_range_m"])

    def _blind_check(self, fr):
        """Lower centre band almost all invalid while it was mostly valid before -> something closer than the minimum range."""
        c = self.c
        d = fr.depth
        h, w = d.shape
        band = d[int(h * 0.55):, int(w * 0.3):int(w * 0.7)]
        ok = np.isfinite(band) & (band > 0)
        frac = float(ok.mean()) if ok.size else 0.0
        ref = self.valid_ref
        lim = float(c.get("blind_valid_frac", 0.15))
        blind = ref is not None and ref > 3.0 * lim and frac < lim
        if not blind:                                       # learn "normal" only from frames that are not blind
            self.valid_ref = frac if ref is None else ref + 0.1 * (frac - ref)
        return blind

    def _confirm(self, new, fr, odo_cap, t):
        """How long to remember each new point: 0 s off its normal life when something stood there for depth.memory_confirm_s, else a head start
        so that it expires after depth.memory_glimpse_s. On sloping sand the edge of the picture shows bare ground as an obstacle for a frame or
        two; remembered for 20-120 s, these blocked nearly every turn. A rock is in view for seconds while the rover drives up to it."""
        c = self.c
        need = float(c.get("memory_confirm_s", 0.0))
        if need <= 0.0 or not self.cfg["mission"]["zones"].get("enabled", False):
            return np.zeros(len(new))
        dt = 0.0 if self._upd is None else min(max(t - self._upd, 0.0), 0.2)
        self._upd = t
        hit = set()
        for ix, iy in {(int(a), int(b)) for a, b in np.floor(new / 0.2)}:
            hit.update((ix + i, iy + j) for i in (-1, 0, 1) for j in (-1, 0, 1))
        if self._seen:                                       # in view and empty now: it fades twice as fast as it built up
            keys = list(self._seen)
            view = self._in_view(self._to_robot((np.array(keys, float) + 0.5) * 0.2, odo_cap), fr)
            for k, v in zip(keys, view):
                if v and k not in hit:
                    self._seen[k] -= 2.0 * dt
                    if self._seen[k] <= 0.0:
                        del self._seen[k]
                        self._sure.discard(k)
        for k in hit:
            self._seen[k] = min(self._seen.get(k, 0.0) + dt, 2.0 * need)
            if self._seen[k] >= need:
                self._sure.add(k)
        if len(self._seen) > 4000:
            self._seen = {k: self._seen[k] for k in hit}
            self._sure &= hit
        ok = np.array([self._seen.get((int(a), int(b)), 0.0) >= need for a, b in np.floor(new / 0.2)], bool).reshape(-1)
        life, short = float(c.get("memory_s", 20.0)), float(c.get("memory_glimpse_s", 2.0))
        return np.where(ok, 0.0, max(life - short, 0.0))

    def update(self, obstacles, fr, odo_cap, t):
        """A new depth frame: obstacles = robot-frame (fwd, left) points at capture time, odo_cap = odometry pose at capture."""
        c = self.c
        back = float(c.get("memory_behind_m", 0.0))
        if back > 0.0 and self.cfg["mission"]["zones"].get("enabled", False) and obstacles is not None and len(obstacles):
            # only the front of a rock is seen. 2026-12-23: the rover went round it and touched the back, 7 cm nearer than anything remembered.
            # The strip behind counts as occupied until the camera has looked there.
            o = np.asarray(obstacles, float)[:, :2]
            ray = o - np.array([c["x_m"], c["y_m"]])
            ray /= np.maximum(np.hypot(ray[:, 0], ray[:, 1]), 1e-6)[:, None]
            obstacles = np.vstack([o, o + 0.5 * back * ray, o + back * ray])
        if len(self.old):
            self.old = self.old[~self._in_view(self._to_robot(self.old[:, :2], odo_cap), fr)]
        gone, gone_ts, gone_first = np.zeros((0, 2)), np.zeros(0), np.zeros(0)
        if len(self.pts):
            keep = ~self._in_view(self._to_robot(self.pts, odo_cap), fr)
            gone, gone_ts, gone_first = self.pts[~keep], self.ts[~keep], self.first[~keep]
            self.pts, self.ts, self.first = self.pts[keep], self.ts[keep], self.first[keep]
        new = self._to_odo(np.asarray(obstacles, float)[:, :2], odo_cap) if obstacles is not None and len(obstacles) else np.zeros((0, 2))
        head = self._confirm(new, fr, odo_cap, t)
        if len(gone) and self._seen:                          # a confirmed obstacle is not gone after one frame without it: it stays until _seen has faded
            hit = {(int(a) + i, int(b) + j) for a, b in np.floor(new / 0.2) for i in (-1, 0, 1) for j in (-1, 0, 1)}
            cell = [(int(a), int(b)) for a, b in np.floor(gone / 0.2)]
            stay = np.array([k in self._sure and k not in hit for k in cell], bool)
            self.pts, self.ts, self.first = np.vstack([self.pts, gone[stay]]), np.concatenate([self.ts, gone_ts[stay]]), np.concatenate([self.first, gone_first[stay]])
        if len(new):
            self.pts = np.vstack([self.pts, new])
            self.ts = np.concatenate([self.ts, float(t) - head])
            self.first = np.concatenate([self.first, np.full(len(obstacles), float(t))])
            self._merge()
        was_blind = self.blind
        self.blind = bool(c.get("blind_stop", True)) and self._blind_check(fr)
        self.blind_new = np.zeros((0, 2))
        if self.blind:
            # just past the pivot circle (safety vetoes pivots with points inside it): driving forward stops, turning on the spot and
            # backing out stay possible. Whatever blinds the camera can be anywhere closer than min_range_m.
            rb = self.cfg["robot"]
            d0 = 0.5 * math.hypot(rb["length_m"], rb["width_m"]) + 0.5 * self.cfg["safety"]["margin_m"] + 0.01
            ys = np.linspace(-0.15, 0.15, 7) + c["y_m"]
            row = np.stack([np.full(len(ys), d0), ys], 1)
            self.blind_pts = self._to_odo(row, odo_cap)
            if not was_blind and bool(c.get("blind_to_grid", True)):
                self.blind_new = row
        else:
            self.blind_pts = np.zeros((0, 2))

    def _merge(self, cell=0.05):
        """One point per 5 cm: the newest sighting, with the time of the first. Standing in front of something for a minute had piled up 10,000 points."""
        k = np.floor(self.pts / cell).astype(np.int64)
        key = k[:, 0] * 1000003 + k[:, 1]
        order = np.lexsort((self.ts, key))                       # per cell: the newest last
        last = np.r_[key[order][1:] != key[order][:-1], True]
        start = np.r_[True, last[:-1]]
        first = np.minimum.reduceat(self.first[order], np.nonzero(start)[0])
        i = order[last]
        self.pts, self.ts, self.first = self.pts[i], self.ts[i], first

    def forget_floor(self, pose, odo_now, floor):
        """Drop remembered points that lie on ground the floor map has measured: floor(world points) -> bool. Only the memory: what the camera sees now
        stops the rover as before. Without this a glimpse of a slope, by now in the blind zone, held it for 80 s in front of nothing (medium 2026-12-25)."""
        if not len(self.pts):
            return 0
        r = self._to_robot(self.pts, odo_now)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        ok = floor(np.stack([pose[0] + c * r[:, 0] - s * r[:, 1], pose[1] + s * r[:, 0] + c * r[:, 1]], 1))
        self.pts, self.ts, self.first = self.pts[~ok], self.ts[~ok], self.first[~ok]
        return int(ok.sum())

    def blind_points(self, odo_now):
        """The blind stop row alone, robot frame of NOW (empty when the camera is not blind). The core hands it to the safety corridor as its own
        source ('depth_blind') so a stop caused by it can be told from a stop for a real obstacle (navigator ESCAPE stop marks)."""
        if not len(self.blind_pts):
            return np.zeros((0, 2))
        return self._to_robot(self.blind_pts, odo_now)

    def points(self, odo_now, t, with_blind=True):
        """Remembered points (+ the blind stop row unless with_blind is False) in the robot frame of NOW."""
        c = self.c
        if self._at is not None:
            dt = t - self._at[0]
            still = math.hypot(odo_now[0] - self._at[1], odo_now[1] - self._at[2]) < 0.02 * dt
            beside = np.hypot(self.pts[:, 0] - odo_now[0], self.pts[:, 1] - odo_now[1]) < 0.7      # creeping back and forth next to it: the same
            if 0.0 < dt < 0.5 and (still or beside.any()):
                sure = (still | beside) & (t - self.ts <= float(c.get("memory_s", 20.0)) - float(c.get("memory_glimpse_s", 2.0)))
                self.ts = self.ts + np.where(sure, dt, 0.0)     # standing (or turning on the spot) next to a rock: it has not gone away
        self._at = (t, float(odo_now[0]), float(odo_now[1]))
        keep = ((t - self.ts) <= float(c.get("memory_s", 20.0))) & ((t - self.first) <= max(float(c.get("memory_still_s", 120.0)), float(c.get("memory_s", 20.0))))
        if not keep.all():
            sure = ~keep & np.array([(int(a), int(b)) in self._sure for a, b in np.floor(self.pts / 0.2)], bool)
            self.old = np.vstack([self.old, np.column_stack([self.pts[sure], self.first[sure]])])[-2000:]
        self.old = self.old[t - self.old[:, 2] <= float(c.get("memory_still_s", 120.0))]
        self.pts, self.ts, self.first = self.pts[keep], self.ts[keep], self.first[keep]
        p = self.pts if (not with_blind or not len(self.blind_pts)) else np.vstack([self.pts, self.blind_pts])
        if not len(p):
            return np.zeros((0, 2))
        r = self._to_robot(p, odo_now)
        far = np.hypot(r[:, 0], r[:, 1]) <= float(c.get("memory_radius_m", 2.5))
        if len(self.pts):
            f = far[:len(self.pts)]
            self.pts, self.ts, self.first = self.pts[f], self.ts[f], self.first[f]
        return r[far]

    def old_ahead(self, odo_now, dist):
        """True when a confirmed obstacle that was forgotten by age, and not looked at since, lies in the next `dist` m of a straight drive.
        For recovery moves that drive on without having looked. Webots 2026-12-23 (easy3): 60 s of turning beside a rock, then into it."""
        rb = self.cfg["robot"]
        r = self._to_robot(self.old[:, :2], odo_now)
        return bool(((r[:, 0] > 0) & (r[:, 0] < 0.5 * rb["length_m"] + dist + 0.05) & (np.abs(r[:, 1]) < 0.5 * rb["width_m"] + 0.05)).any())
