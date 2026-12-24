"""Persistent memory (the data/ folder).

  layout.json     Setup-tab edits: tag positions, task points, start pose, obstacles (written by WorldMap.save)
  grid.npz        the occupancy map the LiDAR built (+ crater layer)
  obstacles.json  rocks / craters learned by YOLO and the depth camera (layout obstacles are not duplicated here)
  last_pose.json  last pose estimate (optional 'resume pose' after a restart in the middle of a run)
  markers.json    where the tags really are + good viewpoints, learned from sightings (search hints and vantage points)
  meta.json       arena signature: a saved map is only loaded if the arena size, flips and grid match
  map3d.npz       the persistent 3D map (autonomy/map3d.py): own switches map3d.load / map3d.save, independent of meta.json and memory.load_map;
                  map3d.prev.npz = the file as the previous session left it (also what "clear" leaves behind)
  terrain.npz     the floor map (autonomy/terrain/: fused heights per cell): own switches terrain.load / terrain.save; terrain.prev.npz as above.
                  A file of another arena / grid / tag layout, or a corrupt one, is ignored (the next start never fails because of it)
"""
import json
import math
import os
import time

import numpy as np

from .config import ROOT, world_kind


def saved_grid_geometry(mem_dir, res):
    """([x0, y0], [w, h]) of the saved occupancy map in `mem_dir` (world.kind learned: the map decides the extent), or None when there is
    none, it is unreadable or it was made with another cell size. Never raises."""
    try:
        d = mem_dir if os.path.isabs(mem_dir) else os.path.join(ROOT, mem_dir)
        z = np.load(os.path.join(d, "grid.npz"))
        r, nx, ny = float(z["res"]), int(z["nx"]), int(z["ny"])
        if abs(r - float(res)) > 1e-9 or nx < 4 or ny < 4 or nx * ny > 40_000_000:
            return None
        ox, oy = float(z["ox"]), float(z["oy"])
        if not all(math.isfinite(v) for v in (ox, oy)):
            return None
        return [ox, oy], [(nx + 0.5) * r, (ny + 0.5) * r]
    except Exception:
        return None


class WorldMemory:
    def __init__(self, cfg):
        self.cfg = cfg
        d = cfg["memory"]["dir"]
        self.dir = d if os.path.isabs(d) else os.path.join(ROOT, d)
        self.last_save = 0.0

    def _p(self, name):
        return os.path.join(self.dir, name)

    def signature(self):
        w = self.cfg["_world"]
        lc = self.cfg["lidar"]
        if world_kind(self.cfg) == "learned":          # an unknown room: only the grid has to fit (no layout size, no flips)
            return dict(kind="learned", res=lc["grid_res_m"], cells=[int(lc["grid_size_m"][0] / lc["grid_res_m"]), int(lc["grid_size_m"][1] / lc["grid_res_m"])],
                        origin=[round(float(v), 3) for v in lc["grid_origin"]])
        return dict(W=w.W, H=w.H, flip_h=w.flip_h, flip_v=w.flip_v, res=lc["grid_res_m"], size=list(lc["grid_size_m"]), origin=list(lc["grid_origin"]))

    def map3d_signature(self, core):
        """What a saved 3D map must match: the arena signature and where the tags are (a moved tag = another frame)."""
        tags = {str(i): [round(float(m["x"]), 3), round(float(m["y"]), 3)] for i, m in self.cfg["markers"].items()}
        return dict(arena=json.loads(json.dumps(self.signature())), tags=tags)

    def terrain_signature(self, core):
        """What a saved floor map must match: the same as the 3D map (arena signature + where the tags are)."""
        return self.map3d_signature(core)

    def save_terrain(self, core, wait=False):
        """Write the floor map on its own thread (wait=True: before returning, for shutdown / rebuild). Returns a text or None."""
        t = getattr(core, "terrain", None)
        if t is None or not (self.cfg.get("terrain") or {}).get("save", True):
            return None
        started = t.save(self._p("terrain.npz"), self.terrain_signature(core), wait=wait)
        return f"floor map ({int(t.emap.seen.sum())} cells)" if started else None

    def load_terrain(self, core):
        """Load terrain.npz into the core's floor map (before the rover moves). Returns lines for the log; never raises."""
        t = getattr(core, "terrain", None)
        if t is None:
            return []
        try:
            if t.load(self._p("terrain.npz"), self.terrain_signature(core)):
                return [f"floor map loaded: {t.from_file} cells (remembered, shown as such until seen again)"]
            return ["no usable saved floor map (starting an empty one)"]
        except Exception as e:                         # noqa: BLE001
            return [f"saved floor map ignored ({e!r})"]

    def save_map3d(self, core, wait=False):
        """Write the 3D map on its own thread (wait=True: before returning, for shutdown / rebuild). Only copies arrays here. Returns a text or None."""
        m = getattr(core, "map3d", None)
        if m is None or not self.cfg["map3d"].get("save", True):
            return None
        started = m.save(self._p("map3d.npz"), self.map3d_signature(core), wait=wait)
        return f"3D map ({m.status()['voxels']} voxels)" if started else None

    def load_map3d(self, core):
        """Load map3d.npz into the core's 3D map (before the rover moves). Returns lines for the log; never raises."""
        m = getattr(core, "map3d", None)
        if m is None:
            return []
        try:
            if m.load(self._p("map3d.npz"), self.map3d_signature(core)):
                return [f"3D map loaded: {m.from_file} voxels saved, {m.status()['stored']} kept (session {m.session})"]
            return ["no usable saved 3D map (starting an empty one)"]
        except Exception as e:                         # noqa: BLE001
            return [f"saved 3D map ignored ({e!r})"]

    def save(self, core, wait=False):
        os.makedirs(self.dir, exist_ok=True)
        saved = []
        s3 = self.save_map3d(core, wait)
        if s3:
            saved.append(s3)
        st = self.save_terrain(core, wait)
        if st:
            saved.append(st)
        if core.grid is not None and core.grid.scans > 0:
            core.grid.save(self._p("grid.npz"))
            saved.append("map")
        core.obstacles.save(self._p("obstacles.json"))
        mm = getattr(core, "markers_mem", None)
        if mm is not None and mm.items:
            mm.save(self._p("markers.json"))
            saved.append(f"{len(mm.items)} remembered tags")
        saved.append(f"{len([i for i in core.obstacles.items if i['src'] != 'layout'])} learned obstacles")
        with open(self._p("meta.json"), "w") as f:
            json.dump(dict(self.signature(), saved_wall=time.time()), f)
        if core.ekf.initialised:
            with open(self._p("last_pose.json"), "w") as f:
                json.dump(dict(x=float(core.ekf.x[0]), y=float(core.ekf.x[1]), yaw=float(core.ekf.x[2]), std=float(core.ekf.pos_std),
                               wall=time.time(), sig=self.signature()), f)
            saved.append("pose")
        self.last_save = time.time()
        return saved

    def _sig_ok(self):
        try:
            with open(self._p("meta.json")) as f:
                m = json.load(f)
        except Exception:
            return False
        sig = self.signature()
        return all(m.get(k) == sig[k] for k in sig)

    def load(self, core):
        """Load the map + learned obstacles into a freshly built core. Returns lines describing what happened."""
        if not os.path.exists(self._p("meta.json")):
            return ["nothing saved yet"]
        if not self._sig_ok():
            return ["saved map ignored: the arena size, flips or grid changed since it was saved"]
        try:
            return self._load(core)
        except Exception as e:                         # persistence never stops the rover from starting (CLAUDE.md invariant 6)
            return [f"saved memory ignored ({e!r})"]

    def _load(self, core):
        report = []
        if core.grid is not None and os.path.exists(self._p("grid.npz")):
            ok = core.grid.load(self._p("grid.npz"))
            k = float(self.cfg["memory"].get("map_load_scale", 1.0))
            if ok and k != 1.0:
                core.grid.L *= k                    # less confident: new scans overwrite drifted old walls quickly
            report.append(("occupancy map loaded" + (f" (confidence x{k:g})" if k != 1.0 else "")) if ok else "saved map has a different grid: ignored")
        mm = getattr(core, "markers_mem", None)
        if mm is not None and os.path.exists(self._p("markers.json")):
            if mm.load(self._p("markers.json")):
                n = len([m for m in mm.as_list() if m["confirmed"]])
                report.append(f"{len(mm.items)} remembered tags loaded ({n} confirmed)")
            else:
                report.append("markers.json unreadable: ignored")
        if core.obstacles.load(self._p("obstacles.json")):
            report.append(f"{len([i for i in core.obstacles.items if i['src'] != 'layout'])} learned obstacles loaded")
        return report

    def load_pose(self):
        try:
            with open(self._p("last_pose.json")) as f:
                d = json.load(f)
        except Exception:
            return None
        if time.time() - d["wall"] > self.cfg["memory"]["resume_max_age_s"] or d.get("sig") != self.signature():
            return None
        return d

    def clear(self, what="map"):
        names = {"map": ["grid.npz"], "obstacles": ["obstacles.json"], "pose": ["last_pose.json"], "layout": ["layout.json"],
                 "markers": ["markers.json"], "map3d": [], "terrain": [],
                 "all": ["grid.npz", "obstacles.json", "last_pose.json", "meta.json", "layout.json", "markers.json"]}[what]
        gone = []
        if what in ("map", "map3d", "all") and os.path.exists(self._p("map3d.npz")):
            os.replace(self._p("map3d.npz"), self._p("map3d.prev.npz"))       # the 3D map goes, one backup stays
            gone.append("map3d.npz")
        if what in ("map", "terrain", "all") and os.path.exists(self._p("terrain.npz")):
            os.replace(self._p("terrain.npz"), self._p("terrain.prev.npz"))   # so does the floor map
            gone.append("terrain.npz")
        for n in names:
            if os.path.exists(self._p(n)):
                os.remove(self._p(n))
                gone.append(n)
        return gone

    def info(self):
        out = {}
        for n in ("layout.json", "grid.npz", "obstacles.json", "last_pose.json", "markers.json", "meta.json", "map3d.npz", "map3d.prev.npz", "terrain.npz", "terrain.prev.npz"):
            p = self._p(n)
            ex = os.path.exists(p)
            out[n] = dict(exists=ex, kb=round(os.path.getsize(p) / 1024.0, 1) if ex else 0, age_s=round(time.time() - os.path.getmtime(p)) if ex else None)
        return out
