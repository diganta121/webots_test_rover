"""The core's terrain step (V7 INT-01 / INT-02, lead-owned glue): depth frame -> cloud (gravity-aligned) -> LOCAL map (odometry frame,
feeds SAFETY) + GLOBAL elevation map (world frame, feeds PLANNING) -> traversability -> safety points + planner mask.

Invariants (CLAUDE.md): terrain never bypasses the safety supervisor (it only ADDS stop points / a tilt hold reason); the local map
(no world pose) feeds safety, the global map feeds planning; everything is behind terrain.enabled (the core builds this object only
then); every map change bumps its rev (ElevationMap._dirty)."""
import math
import time

import numpy as np

from . import terrain_cfg
from .cloud import cloud_for_frame
from .elevation import ElevationMap, LocalMap

LIMIT_DEFAULTS = {
    # Fallback limits used only when traversability.py is not available (the trav agent's DEFAULTS win when it is).
    "max_step_m": 0.08, "max_drop_m": 0.10, "max_slope_deg": 20.0,
}


def _compose_inv(pose, delta):
    """World pose at capture time from the world pose NOW and the robot motion capture->now (expressed at capture)."""
    x, y, th = pose
    dx, dy, dth = delta
    th0 = th - dth
    c, s = math.cos(th0), math.sin(th0)
    return (x - (c * dx - s * dy), y - (s * dx + c * dy), th0)


class TerrainRuntime:
    def __init__(self, cfg, log=None):
        self.cfg = cfg
        self.tc = terrain_cfg(cfg)
        self.log = log or (lambda *a, **k: None)
        self.emap = ElevationMap(cfg)
        self.local = LocalMap(cfg)
        self.trav = self.trav_local = None
        self.limits = dict(LIMIT_DEFAULTS)
        try:                                                   # traversability (trav agent); optional until merged
            from .traversability import Traversability
            self.trav, self.trav_local = Traversability(cfg, log=self.log), Traversability(cfg, log=self.log)
            self.limits = dict(self.trav.limits)
        except Exception as e:                                  # noqa: BLE001
            self.log(f"terrain: traversability not available ({e!r}): simple step / drop limits", "WARN", "terrain")
        self.limits.update(self.tc.get("limits") or {})
        self.risk = float(self.tc.get("risk", 0.3))
        self.last = dict(ms=0.0, att="", cells=0, lethal=0, pts=0)
        self.safety_pts = np.zeros((0, 2))
        self.lethal_world = None
        self._trav_t = -1e9
        self.n = 0
        self.last_cloud = None

    def clear(self):
        """Forget the terrain memory (global elevation map and the robot-centric local map). Called by the Arena reset: the next
        depth frames rebuild it from scratch, and the cached traversability is recomputed at once."""
        self.emap.clear()
        self.local = LocalMap(self.cfg)
        self.safety_pts = np.zeros((0, 2))
        self.lethal_world = None
        self._trav_t = -1e9

    # ------------------------------------------------------------------ per depth frame
    def step(self, fr, frame, core, t):
        t0 = time.perf_counter()
        cloud, att = cloud_for_frame(fr, self.cfg, frame, core)
        if att.other:
            core._event_once("terrain_att", f"terrain: attitude sources disagree by {att.disagree_deg:.1f} deg ({att.src} vs {att.other})",
                             "WARN", "terrain", 10.0)
        self.last_cloud = cloud                                 # the STVL (stvl.py) reuses it instead of building a second one
        odo = core.hist.pose_at(fr.t) if core.hist is not None else None
        self.local.add(cloud, odo, t=fr.t)
        if core.ekf.initialised:
            pose_cap = _compose_inv(tuple(float(v) for v in core.ekf.x[:3]), core.hist.delta(fr.t))
            self.emap.integrate(cloud, pose_cap, float(core.ekf.pos_std), fr.t)
        self.n += 1
        self.safety_pts = self._local_lethal(core, t)
        hz = float(self.tc.get("trav_hz", 2.0))
        if self.trav is not None and t - self._trav_t >= 1.0 / max(hz, 0.1):
            self._trav_t = t
            self.trav.update(self.emap, None, self.risk)
            self.lethal_world = self.trav.lethal
        self.last = dict(ms=round((time.perf_counter() - t0) * 1e3, 2), att=att.src, cells=int(self.emap.seen.sum()),
                         lethal=int(self.lethal_world.sum()) if self.lethal_world is not None else 0, pts=int(len(cloud.pts)),
                         safety_pts=int(len(self.safety_pts)), rev=self.emap.rev)
        return self.safety_pts

    def _local_lethal(self, core, t):
        """Lethal cells of the robot-frame local map near the robot, as robot-frame points for the safety corridor."""
        half = float(self.tc.get("safety_half_m", 1.5))
        odo = core.hist.pose_at(t) if core.hist is not None else None
        c = self.local.crop(odo, half)
        if self.trav_local is not None:
            self.trav_local.update(c, dict(self.limits, unknown="allowed_near_known"), self.risk)
            m = self.trav_local.lethal & c.seen
            r = getattr(self.trav_local, "reason", None)
            if r is not None:
                m = m & (r != 6)                              # 6 = unknown: a PLANNING cost; safety stops only for seen bad ground
        else:
            h = np.where(c.seen, c.h, 0.0)
            m = c.seen & ((h > float(self.limits["max_step_m"])) | (h < -float(self.limits["max_drop_m"])))
        iy, ix = np.nonzero(m)
        if len(ix) == 0:
            return np.zeros((0, 2))
        x, y = c.cell_to_world(ix, iy)
        return np.stack([np.asarray(x, float), np.asarray(y, float)], 1)

    def planner_mask(self, grid):
        """Global lethal terrain resampled onto the occupancy grid (bool, grid shape) or None."""
        return self._to_grid(self.lethal_world, grid)

    def walkable_mask(self, grid):
        """Cells the 3D map has SEEN and judged traversable (known, not lethal, not 'unknown' reason): gentle hills, slopes below
        max_slope_deg. A 2D range reading in such a cell is a slope seen edge-on (phantom wall), not an obstacle. None until known."""
        tr = self.trav
        if tr is None or self.lethal_world is None or getattr(tr, "known", None) is None:
            return None
        ok = np.asarray(tr.known, bool) & ~np.asarray(self.lethal_world, bool)
        r = getattr(tr, "reason", None)
        if r is not None:
            ok &= (np.asarray(r) != 6)
        return self._to_grid(ok, grid)

    def _to_grid(self, L, grid):
        if L is None:
            return None
        e = self.emap
        if (e.nx, e.ny, round(e.res, 6), round(e.ox, 6), round(e.oy, 6)) == (grid.nx, grid.ny, round(grid.res, 6), round(grid.ox, 6), round(grid.oy, 6)):
            return np.asarray(L).astype(bool)
        iy, ix = np.mgrid[0:grid.ny, 0:grid.nx]
        wx, wy = grid.ox + (ix + 0.5) * grid.res, grid.oy + (iy + 0.5) * grid.res
        ex = np.floor((wx - e.ox) / e.res).astype(int)
        ey = np.floor((wy - e.oy) / e.res).astype(int)
        ok = (ex >= 0) & (ex < e.nx) & (ey >= 0) & (ey < e.ny)
        out = np.zeros((grid.ny, grid.nx), bool)
        out[ok] = np.asarray(L)[ey[ok], ex[ok]]
        return out

    def status(self):
        return dict(self.last, limits=self.limits, risk=self.risk)
