"""Dashboard mesh service (v8): builds meshes on its OWN worker thread from SNAPSHOTS of the maps, caches the PLY bytes per map revision.
The control loop never waits for it: the snapshot is a copy of a few arrays taken under the app lock, the numpy work happens off the lock.

kinds: terrain (terrain.enabled: the whole floor, coloured by difficulty, with the routes), map3d (the persistent 3D map, saved between runs: map3d.enabled), elevation (terrain.enabled: heightfield), voxels (stvl.enabled: surface of
the voxel layer), map (the occupancy grid extruded)."""
import json
import threading
import time

import numpy as np

from . import mesh as M


def _fin(x):
    """A finite float rounded for JSON, else None."""
    try:
        x = float(x)
    except (TypeError, ValueError):
        return None
    return round(x, 2) if np.isfinite(x) else None


WHY = {"terrain": "the floor map is switched off (terrain.enabled) or has seen nothing yet", "elevation": "the floor map is switched off (terrain.enabled)",
       "map3d": "neither the 3D map (map3d.enabled) nor the floor map has anything yet",
       "voxels": "neither the voxel layer (stvl.enabled) nor a depth picture is there yet", "map": "no range sensor is in use: there is no obstacle map"}


def block_centres(h, stone, res, ox, oy, top_m=0.7):
    """Voxel centres of the cells `stone`, each a column from the lowest ground around it up to its height (NaN height = never seen)."""
    import cv2
    ground = cv2.erode(np.where(np.isfinite(h), h, 1e3).astype(np.float32), np.ones((7, 7), np.uint8))
    iy, ix = np.nonzero(stone & np.isfinite(h))
    lo = np.floor(ground[iy, ix] / res).astype(int)
    n = np.maximum(np.floor(np.minimum(h[iy, ix], top_m) / res).astype(int) - lo, 0) + 1
    i = np.repeat(np.arange(len(ix)), n)
    k = np.arange(len(i)) - np.repeat(np.cumsum(n) - n, n) + lo[i]
    return np.stack([ox + (ix[i] + 0.5) * res, oy + (iy[i] + 0.5) * res, (k + 0.5) * res], 1)


class MeshService:
    ROUTE_RGB = {"fastest": (255, 255, 255), "optimal": (60, 200, 255)}
    Z_SCALE = 2.0                               # heights are drawn this much taller than they are (the viewer divides it out for the readout)
    KINDS = ("terrain", "map3d", "elevation", "voxels", "map")

    def __init__(self, core_getter, lock=None, height_m=0.5):
        self._core = core_getter
        self._lock = lock
        self.height_m = float(height_m)
        self._cache = {}                        # kind -> (rev, bytes, info)
        self._busy = {}                         # kind -> Thread
        self._err = {}
        self._closed = False

    def close(self):
        self._closed = True

    def _snapshot(self, kind):
        """(rev, builder callable) from the live core; or None when that source does not exist. Copies what the builder needs."""
        c = self._core()
        if c is None:
            return None
        if kind == "terrain":                   # the floor as one surface, coloured by difficulty, with the live routes on it
            t = getattr(c, "terrain", None)
            if t is None or getattr(t, "classes", None) is None:
                return None
            snap, cls = t.emap.copy(), np.array(t.classes)
            r = getattr(getattr(c, "route", None), "result", None)
            routes = [(np.asarray(p), self.ROUTE_RGB[m]) for m, p in ((r or {}).get("shown") or {}).items() if p is not None]
            rover = None
            ekf = getattr(c, "ekf", None)
            if ekf is not None and getattr(ekf, "initialised", False):
                cfg = getattr(c, "cfg", None) or {}
                rb = (cfg.get("robot") or {}) if hasattr(cfg, "get") else {}
                rover = (float(ekf.x[0]), float(ekf.x[1]), float(ekf.x[2]), float(rb.get("length_m", 0.47)), float(rb.get("width_m", 0.51)))
            rev = (snap.rev, None if r is None else round(r["t"], 2), None if rover is None else tuple(round(q, 1) for q in rover[:2]) + (round(rover[2], 1),))
            meta = dict(z_scale=self.Z_SCALE)
            ln = getattr(c, "lanes", None)
            lane = ln.mask(snap) if ln is not None else None
            if ln is not None:
                rev += (ln.rev,)
                meta["lanes_m"] = round(ln.length_m(), 1)
            if rover is not None:
                meta["rover"] = dict(x=rover[0], y=rover[1], yaw=rover[2])
            if r is not None:                   # what the legend shows: the time and length of each way
                lens = {m: float(np.hypot(*np.diff(np.asarray(p, float), axis=0).T).sum()) for m, p in (r.get("shown") or {}).items() if p is not None and len(p) > 1}
                meta["routes"] = {m: dict(time_s=_fin((r.get("times") or {}).get(m)), length_m=_fin(lens.get(m))) for m in (r.get("shown") or {})}
                meta["route_driven"] = r.get("mode")
            return rev, lambda: M.terrain_mesh(snap, cls, routes, z_scale=self.Z_SCALE, rover=rover, meta=meta, lane=lane)
        if kind == "map3d":
            m = getattr(c, "map3d", None)
            if m is None:                       # not switched on: the obstacle cells of the floor map as blocks
                t = getattr(c, "terrain", None)
                if t is None or getattr(t, "classes", None) is None:
                    return None
                from .classes import OBSTACLE
                e = t.emap
                h, stone, res, ox, oy = np.where(e.seen, e.h, np.nan), np.asarray(t.classes) == OBSTACLE, e.res, e.ox, e.oy
                note = "obstacle cells of the floor map (the 3D map, map3d.enabled, is off)"
                return ("floor", e.rev, t.cls_rev), lambda: self._noted(M.voxel_mesh(block_centres(h, stone, res, ox, oy), res, hmin=0.0, hmax=0.7), note)
            centres, res, rev = m.voxel_centres(), m.res, m.rev
            return rev, lambda: M.voxel_mesh(centres, res, hmin=0.0, hmax=0.7)
        if kind == "elevation":
            t = getattr(c, "terrain", None)
            if t is None:
                return None
            snap = t.emap.copy()
            return snap.rev, lambda: M.heightfield_mesh(snap)
        if kind == "voxels":
            s = getattr(c, "stvl", None)
            if s is None:                       # not switched on: the last depth picture as voxels, where the rover took it
                t, ekf = getattr(c, "terrain", None), getattr(c, "ekf", None)
                cl = getattr(t, "last_cloud", None)
                if cl is None or not getattr(ekf, "initialised", False):
                    return None
                from .runtime import _compose_inv
                x, y, yaw = _compose_inv(tuple(float(v) for v in ekf.x[:3]), c.hist.delta(cl.t))
                z0, res, cs, sn = float(t.emap.z0 or 0.0), float(t.emap.res), np.cos(yaw), np.sin(yaw)
                note = "the last depth picture only (the voxel layer, stvl.enabled, is off)"

                def build():
                    P = cl.pts
                    pts = np.stack([x + cs * P[:, 0] - sn * P[:, 1], y + sn * P[:, 0] + cs * P[:, 1], P[:, 2] + z0], 1)
                    return self._noted(M.voxel_mesh(pts, res, hmin=0.0, hmax=1.0), note)
                return ("picture", cl.t), build
            centres, res, rev = s.voxel_centres(), s.res, s.rev
            return rev, lambda: M.voxel_mesh(centres, res, hmin=0.0, hmax=1.0)
        if kind == "map":
            g = getattr(c, "grid", None)
            if g is None:
                return None
            from types import SimpleNamespace
            snap = SimpleNamespace(L=g.L.copy(), res=g.res, ox=g.ox, oy=g.oy, nx=g.nx, ny=g.ny, thresh=g.thresh,
                                   prior=g.prior.copy(), blind=g.blind.copy(), terrain=g.terrain.copy(), stvl=g.stvl.copy())
            return g.rev, lambda: M.grid_mesh(snap, height_m=self.height_m)
        return None

    @staticmethod
    def _noted(mesh, note):
        mesh.info["note"] = note
        return mesh

    def _work(self, kind, rev, build):
        try:
            mesh = build()
            head = "caterpillar mesh"
            if mesh.info.get("note"):           # travels with the mesh: the page shows it
                head += "\ncomment note " + json.dumps(mesh.info["note"])
            self._cache[kind] = (rev, M.ply_bytes(mesh, head), dict(mesh.info, triangles=int(len(mesh.f)), rev=rev, t=time.time()))
            self._err.pop(kind, None)
        except Exception as e:                  # noqa: BLE001
            self._err[kind] = repr(e)
        finally:
            self._busy.pop(kind, None)

    def get(self, kind, wait_s=5.0):
        """dict(state=ready|building|unavailable|error, data=PLY bytes, info). Starts a build when the cached one is older than the map."""
        if kind not in self.KINDS or self._closed:
            return dict(state="unavailable", data=b"", info={})
        if self._lock is not None:
            with self._lock:
                snap = self._snapshot(kind)
        else:
            snap = self._snapshot(kind)
        if snap is None:
            return dict(state="unavailable", data=b"", info=dict(why=WHY[kind]))
        rev, build = snap
        cached = self._cache.get(kind)
        if (cached is None or cached[0] != rev) and kind not in self._busy:
            th = threading.Thread(target=self._work, args=(kind, rev, build), daemon=True, name=f"mesh-{kind}")
            self._busy[kind] = th
            th.start()
        th = self._busy.get(kind)
        if th is not None and (cached is None or wait_s > 0):
            th.join(max(wait_s, 0.0))
        cached = self._cache.get(kind)
        if kind in self._err and cached is None:
            return dict(state="error", data=b"", info=dict(error=self._err[kind]))
        if cached is None:
            return dict(state="building", data=b"", info={})
        return dict(state="ready", data=cached[1], info=cached[2])
