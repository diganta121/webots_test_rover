"""Safe-region memory: the ground the rover has already crossed without trouble ("proven"), and where trouble happened ("bad").

Layers (ny, nx), same grid convention as the elevation map / OccupancyGrid (row = y, cell centre = origin + (i + 0.5) * res):

  proven     uint16   how many times the footprint swept the cell with NO slip / stall / tilt warning / bump
  proven_t   float32  last time it was proven (s, the caller's clock)
  h_ref      float32  elevation of the cell when it was proven (nan = not known yet): invalidation reference
  bad        uint16   how many times trouble happened with the cell under the footprint
  bad_kind   uint8    BAD_KINDS code of the LAST trouble there (slip / stall = soft ground; tilt; bump)
  bad_t      float32  time of the last trouble

Use in planning (``apply``): proven cells are cheaper (cost * (1 - discount * min(proven / discount_n, 1))), bad cells cost more
(+ bad_penalty[kind], capped at 0.95: a bad cell is never made lethal by memory alone, the rover may need to retreat across it),
and LETHAL cells stay lethal: memory never overrides a new obstacle. ``invalidate`` drops the proven flag where the terrain
changed by more than max_step since it was proven (a rock put down on the path, a dug-out track).

Proprioception has a delay (imu_motion reports slip after ~0.75 s of evidence), so ``observe`` keeps the footprints of the last
``lag_s`` seconds pending: an event marks all of them bad, and only footprints older than lag_s without an event become proven.

Persistence: ``save(path, sig)`` / ``load(path, sig)`` (npz with the grid geometry and an arena signature: another arena, another
grid or a corrupt file is ignored and logged, never raised: CLAUDE.md invariant 6).
"""
from __future__ import annotations

import collections
import json
import math
import os

import cv2
import numpy as np

BAD_KINDS = {0: "none", 1: "slip", 2: "stall", 3: "tilt", 4: "bump"}
KIND_CODE = {v: k for k, v in BAD_KINDS.items()}
SOFT_KINDS = ("slip", "stall")              # depth cannot see softness: these say "sand here"

DEFAULTS = {
    "enabled": True,
    "discount": 0.5,            # proven ground costs up to 50 % less (the risk the map was wrong there is gone: we drove on it)
    "discount_n": 3,            # ... reached after this many clean passes (one pass = half the discount at n = 2 ...)
    "bad_penalty": {"slip": 0.5, "stall": 0.6, "tilt": 0.8, "bump": 0.8},   # added cost (0..1) of a cell where trouble happened
    "bad_decay_s": 0.0,         # > 0: a bad mark fades out over this many seconds (sand dries / gets packed); 0 = until cleared
    "penalty_radius_m": 0.22,   # the planner moves the rover CENTRE: a bad cell costs within this radius (half the rover width)
    "lag_s": 1.0,               # proprioception delay: footprints of the last lag_s are pending (an event marks them bad)
    "min_speed_mps": 0.02,      # only footprints while really moving (commanded |v| or |w| * half track above this)
    "max_pose_std_m": 0.3,      # do not mark anything while the pose is this uncertain (it would paint the wrong cells)
    "retreat_min_m": 0.3,       # nearest_proven: the retreat target is at least this far from the rover
    "soft_speed_scale": 0.7,    # speed cap factor while the footprint is on soft (slip / stall) ground (never raises a cap)
    "rough_speed_min": 0.5,     # speed factor at roughness = max_roughness_m (linear from 1.0 at 0)
}


def footprint(pose, length, width, pad=0.0):
    """World corners (4, 2) of the rover rectangle at pose (x, y, yaw): robot x forward, y left."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = 0.5 * length + pad, 0.5 * width + pad
    pts = np.array([(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)], np.float64)
    return np.column_stack([x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]])


class SafeMemory:
    def __init__(self, res, ox, oy, nx, ny, cfg=None, log=None):
        self.res, self.ox, self.oy, self.nx, self.ny = float(res), float(ox), float(oy), int(nx), int(ny)
        c = dict(DEFAULTS)
        sm = ((cfg or {}).get("terrain", {}) or {}).get("safe_memory", {}) if cfg is not None else {}
        for k, v in (sm or {}).items():
            if k == "bad_penalty" and isinstance(v, dict):
                c[k] = dict(DEFAULTS["bad_penalty"], **v)
            elif k in c:
                c[k] = v
        self.c = c
        self.log = log
        self.rev = 0
        self._pending = collections.deque()          # (t, polygon)
        self.clear()

    @classmethod
    def like(cls, grid, cfg=None, log=None):
        """Same geometry as an elevation map / OccupancyGrid / Traversability-like object (res, ox, oy, nx, ny)."""
        return cls(grid.res, grid.ox, grid.oy, grid.nx, grid.ny, cfg, log)

    # ------------------------------------------------------------------ layers
    def clear(self, what="all"):
        shp = (self.ny, self.nx)
        if what in ("all", "proven"):
            self.proven = np.zeros(shp, np.uint16)
            self.proven_t = np.zeros(shp, np.float32)
            self.h_ref = np.full(shp, np.nan, np.float32)
        if what in ("all", "bad"):
            self.bad = np.zeros(shp, np.uint16)
            self.bad_kind = np.zeros(shp, np.uint8)
            self.bad_t = np.zeros(shp, np.float32)
        self._pending.clear()
        self.rev += 1

    def _mask(self, poly):
        """Cells whose centre lies inside the world polygon (N, 2)."""
        p = (np.asarray(poly, np.float64) - (self.ox, self.oy)) / self.res - 0.5     # cell-centre coordinates
        m = np.zeros((self.ny, self.nx), np.uint8)
        cv2.fillPoly(m, [np.round(p * 16).astype(np.int32)], 1, lineType=cv2.LINE_8, shift=4)
        return m.astype(bool)

    def mark_driven(self, footprint_world, t, ok, event=None, emap=None):
        """One footprint (world polygon (N, 2)) swept at time t. ok: no trouble -> proven (+1, time, elevation reference from
        emap where known); not ok: bad (+1, kind = event: 'slip' | 'stall' | 'tilt' | 'bump') and the proven flag is dropped."""
        m = self._mask(footprint_world)
        if not m.any():
            return 0
        if ok:
            m = m & (self.bad == 0)                  # a clean pass does not whitewash a cell where trouble happened (clear / decay do)
            self.proven[m] = np.minimum(self.proven[m].astype(np.int32) + 1, 65535).astype(np.uint16)
            self.proven_t[m] = t
            if emap is not None:
                h = np.asarray(emap.h, np.float32)
                known = np.asarray(emap.seen, bool) & np.isfinite(h)
                setm = m & known & ~np.isfinite(self.h_ref)
                self.h_ref[setm] = h[setm]
        else:
            self.bad[m] = np.minimum(self.bad[m].astype(np.int32) + 1, 65535).astype(np.uint16)
            self.bad_kind[m] = KIND_CODE.get(event or "bump", KIND_CODE["bump"])      # unknown trouble counts as a bump
            self.bad_t[m] = t
            self.proven[m] = 0
            self.h_ref[m] = np.nan
        self.rev += 1
        return int(m.sum())

    # ------------------------------------------------------------------ the core hook (one call per control tick)
    @staticmethod
    def event_of(motion):
        """The trouble an imu_motion.ImuMotion-like object reports now (most severe first), or None."""
        if motion is None:
            return None
        if getattr(motion, "bump", False):
            return "bump"
        if getattr(motion, "tilt_warn", False):
            return "tilt"
        if getattr(motion, "stalled", False) or getattr(motion, "turn_stalled", False):
            return "stall"
        if getattr(motion, "slip", False):
            return "slip"
        return None

    def observe(self, pose, t, motion, moving, pose_std, length, width, emap=None):
        """Call every control tick. pose (x, y, yaw) world NOW; motion = core.motion (ImuMotion) or None; moving = the rover is
        commanded to move (|v| or |w| * half track > min_speed_mps); pose_std = position std (m). Returns the event or None."""
        if pose is None or pose_std is None or pose_std > self.c["max_pose_std_m"]:
            self._pending.clear()                    # a lost pose would paint the wrong cells
            return None
        ev = self.event_of(motion)
        poly = footprint(pose, length, width)
        if ev is not None:
            for _, p in self._pending:
                self.mark_driven(p, t, False, ev)
            self._pending.clear()
            self.mark_driven(poly, t, False, ev)
            return ev
        lag = float(self.c["lag_s"])
        while self._pending and t - self._pending[0][0] > lag:
            tp, p = self._pending.popleft()
            self.mark_driven(p, tp, True, None, emap)
        if moving:
            if not self._pending or t - self._pending[-1][0] >= 0.1:      # 10 Hz is plenty at <= 0.35 m/s
                self._pending.append((t, poly))
        return None

    # ------------------------------------------------------------------ planning
    def penalty(self, t=None):
        """Added cost (0..0.95) of the bad cells (by kind; fading over bad_decay_s when set and t is given), spread over
        penalty_radius_m so that a rover CENTRE that would put the body on a bad cell pays it."""
        pen = np.zeros((self.ny, self.nx), np.float32)
        for code, name in BAD_KINDS.items():
            if code:
                pen[self.bad_kind == code] = float(self.c["bad_penalty"].get(name, 0.5))
        pen[self.bad == 0] = 0.0
        d = float(self.c["bad_decay_s"] or 0.0)
        if d > 0 and t is not None:
            pen *= np.clip(1.0 - (t - self.bad_t) / d, 0.0, 1.0)
        k = int(round(float(self.c["penalty_radius_m"]) / self.res))
        if k > 0 and pen.any():                      # grey dilation: a centre within the radius has the body on the bad cell
            pen = cv2.dilate(pen, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1)))
        return np.minimum(pen, 0.95)

    def discount(self):
        """Multiplier (1 - discount .. 1) of the cost of proven cells (1 where not proven or bad)."""
        k = np.minimum(self.proven.astype(np.float32) / max(float(self.c["discount_n"]), 1.0), 1.0)
        f = 1.0 - float(self.c["discount"]) * k
        f[self.bad > 0] = 1.0
        return f.astype(np.float32)

    def apply(self, cost, lethal=None, t=None):
        """Planning cost with the memory: proven cheaper, bad dearer, lethal untouched (stays 1.0 / stays lethal)."""
        cost = np.asarray(cost, np.float32)
        if cost.shape != (self.ny, self.nx):
            raise ValueError(f"cost grid {cost.shape} != memory grid {(self.ny, self.nx)}")
        out = np.minimum(cost * self.discount() + self.penalty(t), 0.95)
        leth = (cost >= 1.0) if lethal is None else (np.asarray(lethal, bool) | (cost >= 1.0))
        out[leth] = 1.0
        return out.astype(np.float32)

    def invalidate(self, emap, max_step):
        """Drop 'proven' where the elevation now differs from the reference by more than max_step (something changed there);
        sets the reference where it was missing. Returns the number of cells that lost the flag."""
        h = np.asarray(emap.h, np.float32)
        known = np.asarray(emap.seen, bool) & np.isfinite(h)
        pv = self.proven > 0
        setm = pv & known & ~np.isfinite(self.h_ref)
        self.h_ref[setm] = h[setm]
        changed = pv & known & np.isfinite(self.h_ref) & (np.abs(h - self.h_ref) > float(max_step))
        n = int(changed.sum())
        if n:
            self.proven[changed] = 0
            self.h_ref[changed] = np.nan
            self.rev += 1
            if self.log:
                self.log(f"safe memory: {n} proven cells changed height by > {max_step} m: no longer proven", "INFO")
        return n

    def nearest_proven(self, pose, reachable_mask, min_dist=None):
        """Retreat target: the world centre (x, y) of the nearest proven, never-bad cell that is reachable from the rover (same
        connected component of ``reachable_mask``, True = the rover centre may be there, e.g. ~inflated lethal) and at least
        min_dist (default retreat_min_m) away. None if there is none."""
        reach = np.asarray(reachable_mask, bool)
        ix, iy = int((pose[0] - self.ox) // self.res), int((pose[1] - self.oy) // self.res)
        if not (0 <= ix < self.nx and 0 <= iy < self.ny):
            return None
        n, lab = cv2.connectedComponents(reach.astype(np.uint8), connectivity=8)
        r = 3                                         # the rover may stand inside the inflation: take the components around it
        ids = np.unique(lab[max(iy - r, 0):iy + r + 1, max(ix - r, 0):ix + r + 1])
        ids = ids[ids > 0]
        if ids.size == 0:
            return None
        cand = (self.proven > 0) & (self.bad == 0) & np.isin(lab, ids)
        ys, xs = np.nonzero(cand)
        if ys.size == 0:
            return None
        cx, cy = self.ox + (xs + 0.5) * self.res, self.oy + (ys + 0.5) * self.res
        d = np.hypot(cx - pose[0], cy - pose[1])
        md = self.c["retreat_min_m"] if min_dist is None else min_dist
        ok = d >= md
        if not ok.any():
            return None
        i = int(np.argmin(np.where(ok, d, np.inf)))
        return float(cx[i]), float(cy[i])

    # ------------------------------------------------------------------ TRV-03: soft ground and speed
    def soft_under(self, pose, length, width, ahead_m=0.0):
        """Fraction of the footprint (stretched ahead_m forward) on cells marked soft (slip / stall)."""
        x, y, yaw = pose
        ex = 0.5 * ahead_m
        m = self._mask(footprint((x + ex * math.cos(yaw), y + ex * math.sin(yaw), yaw), length + ahead_m, width))
        if not m.any():
            return 0.0
        soft = (self.bad > 0) & np.isin(self.bad_kind, [KIND_CODE[k] for k in SOFT_KINDS])
        return float(soft[m].mean())

    def speed_scale(self, pose, length, width, trav=None, ahead_m=0.3):
        """Speed cap factor (<= 1) for the safety supervisor: soft_speed_scale on remembered soft ground ahead / under the rover,
        and from the roughness under the footprint (1.0 at 0 .. rough_speed_min at max_roughness_m). Multiply it into
        safety.scale with min(): it never raises any other limit."""
        s = 1.0
        if self.soft_under(pose, length, width, ahead_m) > 0.05:
            s = min(s, float(self.c["soft_speed_scale"]))
        if trav is not None and getattr(trav, "roughness", None) is not None and trav.roughness.shape == (self.ny, self.nx):
            m = self._mask(footprint(pose, length, width))
            r = trav.roughness[m]
            r = r[np.isfinite(r)]
            if r.size:
                lim = float(trav.limits.get("max_roughness_m", 0.03))
                f = 1.0 - (1.0 - float(self.c["rough_speed_min"])) * min(float(np.percentile(r, 90)) / lim, 1.0)
                s = min(s, f)
        return s

    # ------------------------------------------------------------------ persistence / status
    def _geom(self):
        return dict(res=self.res, ox=self.ox, oy=self.oy, nx=self.nx, ny=self.ny)

    def save(self, path, sig=None):
        """npz with the layers, the grid geometry and the arena signature (dict, e.g. memory.WorldMemory.signature())."""
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        meta = json.dumps(dict(geom=self._geom(), sig=sig, version=1), sort_keys=True, default=str)
        tmp = path + ".tmp.npz"
        np.savez_compressed(tmp, proven=self.proven, proven_t=self.proven_t, h_ref=self.h_ref, bad=self.bad,
                            bad_kind=self.bad_kind, bad_t=self.bad_t, meta=np.array(meta))
        os.replace(tmp, path)
        return True

    def load(self, path, sig=None):
        """True when loaded. Missing / corrupt file, another grid or another arena signature: logged, ignored, False."""
        try:
            with np.load(path, allow_pickle=False) as d:
                meta = json.loads(str(d["meta"]))
                if meta.get("geom") != json.loads(json.dumps(self._geom())):
                    raise ValueError("saved on another grid")
                if sig is not None and meta.get("sig") != json.loads(json.dumps(sig, sort_keys=True, default=str)):
                    raise ValueError("saved in another arena")
                layers = {k: d[k] for k in ("proven", "proven_t", "h_ref", "bad", "bad_kind", "bad_t")}
            for k, v in layers.items():
                if v.shape != (self.ny, self.nx):
                    raise ValueError(f"layer {k} has shape {v.shape}")
            self.proven, self.proven_t = layers["proven"].astype(np.uint16), layers["proven_t"].astype(np.float32)
            self.h_ref, self.bad = layers["h_ref"].astype(np.float32), layers["bad"].astype(np.uint16)
            self.bad_kind, self.bad_t = layers["bad_kind"].astype(np.uint8), layers["bad_t"].astype(np.float32)
            self._pending.clear()
            self.rev += 1
            return True
        except FileNotFoundError:
            return False
        except Exception as e:                                     # corrupt / foreign: never stop the rover from starting
            if self.log:
                self.log(f"safe memory {os.path.basename(str(path))} ignored: {e}", "WARN")
            return False

    def status(self):
        a = self.res * self.res
        out = dict(proven_m2=round(float((self.proven > 0).sum()) * a, 2), bad_m2=round(float((self.bad > 0).sum()) * a, 2),
                   pending=len(self._pending), rev=self.rev)
        for code, name in BAD_KINDS.items():
            if code:
                out[name + "_m2"] = round(float(((self.bad > 0) & (self.bad_kind == code)).sum()) * a, 2)
        return out
