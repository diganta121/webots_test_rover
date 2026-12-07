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
        self.pts = np.zeros((0, 2))           # odometry-frame (x, y)
        self.ts = np.zeros(0)                 # time each point was last seen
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
        """Robot-frame points the depth camera would see in this frame (inside the horizontal view, past the minimum range)."""
        c = self.c
        w = fr.depth.shape[1]
        half = math.atan2(w / 2.0, fr.fx) - math.radians(3.0)
        fwd, left = p_robot[:, 0] - c["x_m"], p_robot[:, 1] - c["y_m"]
        rng = np.hypot(fwd, left)
        return (fwd > 0) & (np.abs(np.arctan2(left, fwd)) < half) & (rng > c["min_range_m"] + 0.1) & (rng < c["max_range_m"])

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

    def update(self, obstacles, fr, odo_cap, t):
        """A new depth frame: obstacles = robot-frame (fwd, left) points at capture time, odo_cap = odometry pose at capture."""
        c = self.c
        if len(self.pts):
            keep = ~self._in_view(self._to_robot(self.pts, odo_cap), fr)
            self.pts, self.ts = self.pts[keep], self.ts[keep]
        if obstacles is not None and len(obstacles):
            self.pts = np.vstack([self.pts, self._to_odo(np.asarray(obstacles, float)[:, :2], odo_cap)])
            self.ts = np.concatenate([self.ts, np.full(len(obstacles), float(t))])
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

    def points(self, odo_now, t):
        """Remembered points (+ the blind stop row) in the robot frame of NOW."""
        c = self.c
        keep = (t - self.ts) <= float(c.get("memory_s", 20.0))
        self.pts, self.ts = self.pts[keep], self.ts[keep]
        p = self.pts if not len(self.blind_pts) else np.vstack([self.pts, self.blind_pts])
        if not len(p):
            return np.zeros((0, 2))
        r = self._to_robot(p, odo_now)
        far = np.hypot(r[:, 0], r[:, 1]) <= float(c.get("memory_radius_m", 2.5))
        if len(self.pts):
            self.pts, self.ts = self.pts[far[:len(self.pts)]], self.ts[far[:len(self.pts)]]
        return r[far]
