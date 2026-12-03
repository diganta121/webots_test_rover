"""Persistent memory (the data/ folder).

  layout.json     Setup-tab edits: tag positions, task points, start pose, obstacles (written by WorldMap.save)
  grid.npz        the occupancy map the LiDAR built (+ crater layer)
  obstacles.json  rocks / craters learned by YOLO and the depth camera (layout obstacles are not duplicated here)
  last_pose.json  last pose estimate (optional 'resume pose' after a restart in the middle of a run)
  markers.json    where the tags really are + good viewpoints, learned from sightings (search hints and vantage points)
  meta.json       arena signature: a saved map is only loaded if the arena size, flips and grid match
"""
import json
import os
import time

from .config import ROOT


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
        return dict(W=w.W, H=w.H, flip_h=w.flip_h, flip_v=w.flip_v, res=lc["grid_res_m"], size=list(lc["grid_size_m"]), origin=list(lc["grid_origin"]))

    def save(self, core):
        os.makedirs(self.dir, exist_ok=True)
        saved = []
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
                 "markers": ["markers.json"],
                 "all": ["grid.npz", "obstacles.json", "last_pose.json", "meta.json", "layout.json", "markers.json"]}[what]
        gone = []
        for n in names:
            if os.path.exists(self._p(n)):
                os.remove(self._p(n))
                gone.append(n)
        return gone

    def info(self):
        out = {}
        for n in ("layout.json", "grid.npz", "obstacles.json", "last_pose.json", "markers.json", "meta.json"):
            p = self._p(n)
            ex = os.path.exists(p)
            out[n] = dict(exists=ex, kb=round(os.path.getsize(p) / 1024.0, 1) if ex else 0, age_s=round(time.time() - os.path.getmtime(p)) if ex else None)
        return out
