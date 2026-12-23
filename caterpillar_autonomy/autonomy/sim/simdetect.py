"""Simulated YOLO: project the TRUE rocks/craters into the camera image as boxes (with noise, dropouts, false positives)."""
import math

import numpy as np

from ..yolo import Detection


def sim_detections(sim, rng=None, drop=0.08, px_noise=3.0, false_pos=0.0, max_range=6.0, min_range=0.5):
    cfg, cam = sim.cfg, sim.cam
    cc = sim.cam_cfg
    rng = rng or sim.rng
    psi, th = sim.yaw, math.radians(cc["pitch_deg"])
    C = np.array([sim.x + math.cos(psi) * cc["x_m"] - math.sin(psi) * cc["y_m"],
                  sim.y + math.sin(psi) * cc["x_m"] + math.cos(psi) * cc["y_m"], cc["z_m"]])
    pc = psi + math.radians(cc.get("yaw_deg", 0.0))
    fwd = np.array([math.cos(pc) * math.cos(th), math.sin(pc) * math.cos(th), -math.sin(th)])
    right = np.array([math.sin(pc), -math.cos(pc), 0.0])
    down = np.cross(fwd, right)

    def proj(P):
        d = P - C
        z = d @ fwd
        if z < 0.2:
            return None
        return cam.fx * (d @ right) / z + cam.cx, cam.fy * (d @ down) / z + cam.cy

    out = []
    items = [("rock", o) for o in sim.obstacles] + [("crater", c) for c in sim.craters]
    for kind, o in items:
        r = o["r"]
        h = o.get("h", 0.18) if kind == "rock" else 0.0
        rg = math.hypot(o["x"] - sim.x, o["y"] - sim.y)
        if rg > max_range or rg < min_range or rng.random() < drop:
            continue
        pts = []
        for a in np.linspace(0, 2 * math.pi, 12, endpoint=False):
            for z in ((0.0, h) if h else (0.0,)):
                p = proj(np.array([o["x"] + r * math.cos(a), o["y"] + r * math.sin(a), z]))
                if p is None:
                    pts = None
                    break
                pts.append(p)
            if pts is None:
                break
        if not pts:
            continue
        pts = np.array(pts)
        x1, y1 = pts.min(axis=0)
        x2, y2 = pts.max(axis=0)
        if x1 < -10 or x2 > cam.width + 10 or y2 < 0 or y1 > cam.height:
            continue                                         # must be fully in view (partially visible = unreliable box)
        n = rng.normal(0, px_noise, 4)
        out.append(Detection(kind, float(np.clip(rng.normal(0.8, 0.08), 0.3, 0.99)), (x1 + n[0], y1 + n[1], x2 + n[2], y2 + n[3]), kind))
    H = float(cfg["sim"].get("platform_h_m", 0.0) or 0.0)
    for p in getattr(sim, "spectators", ()):                 # people outside the arena: the camera sees them over / through the walls
        rg = math.hypot(p["x"] - sim.x, p["y"] - sim.y)
        if rg > 9.0 or rng.random() < drop:
            continue
        # the platform's own floor hides the legs: the lowest visible point lies on the line from the lens over the rim (the box used to reach down to
        # the hall floor, seen through the platform, and the feet were then projected into the middle of the arena)
        x0, x1, y0, y1 = sim._rect()
        dx, dy = p["x"] - C[0], p["y"] - C[1]
        f = min([1.0] + [q for q in ((x1 - C[0]) / dx if dx > 0 else (x0 - C[0]) / dx if dx < 0 else 1.0,
                                     (y1 - C[1]) / dy if dy > 0 else (y0 - C[1]) / dy if dy < 0 else 1.0) if q > 0.05])      # share of the way to the person where the rim is
        low = max(-H, C[2] * (1.0 - 1.0 / f)) if H > 0 else 0.0
        if low >= p["h"] - H:
            continue
        pts = [proj(np.array([p["x"] + p["r"] * math.cos(a), p["y"] + p["r"] * math.sin(a), z]))
               for a in (0.0, math.pi / 2, math.pi, 1.5 * math.pi) for z in (low, p["h"] - H)]
        if any(q is None for q in pts):
            continue
        pts = np.array(pts)
        x1, y1 = pts.min(axis=0)
        x2, y2 = pts.max(axis=0)
        if x2 < 0 or x1 > cam.width or y2 < 0 or y1 > cam.height:
            continue
        x1, x2, y1, y2 = max(x1, 0.0), min(x2, cam.width - 1.0), max(y1, 0.0), min(y2, cam.height - 1.0)   # clipped like a real detector
        out.append(Detection("obstacle", float(np.clip(rng.normal(0.85, 0.05), 0.5, 0.99)), (x1, y1, x2, y2), "person"))
    if false_pos and rng.random() < false_pos:
        u, v = rng.uniform(80, cam.width - 80), rng.uniform(cam.cy + 20, cam.height - 20)
        out.append(Detection("rock", 0.55, (u - 20, v - 30, u + 20, v), "rock"))
    return out


class TruthView:
    """Minimal 'sim-like' object so Webots (supervisor truth) can reuse sim_detections."""

    def __init__(self, cfg, cam, rng):
        self.cfg, self.cam, self.rng = cfg, cam, rng
        self.x = self.y = self.yaw = 0.0
        self.obstacles = [dict(o) for o in cfg["sim"]["obstacles"]]
        self.craters = [dict(o) for o in cfg["sim"]["craters"]]

    @property
    def cam_cfg(self):
        return self.cfg["camera"]

    def set_pose(self, x, y, yaw):
        self.x, self.y, self.yaw = x, y, yaw
