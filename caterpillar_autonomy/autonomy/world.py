"""World layout: the competition arena drawing, the horizontal/vertical flip that maps it onto the real room, and
conversion to the internal frame used by the filter, planner and simulators.

Frames
  layout   : the drawing. origin top-left, x right, y DOWN, heading deg 0 = east, 90 = south.  (arena.yaml, data/layout.json)
  display  : layout after the flips (what the real arena looks like seen from above). The GUI works in this frame.
  internal : display with y turned UP (x right, y up, yaw counter-clockwise, radians). EVERYTHING in the core uses this.
Flips are involutions and commute, so display->layout is the same function as layout->display.
"""
import copy
import json
import math
import os

import yaml

from .config import ROOT


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


class WorldMap:
    def __init__(self, layout, flip_h=False, flip_v=False):
        self.L = copy.deepcopy(layout)
        self.flip_h, self.flip_v = bool(flip_h), bool(flip_v)

    # ------------------------------------------------------------------ construction / persistence
    @staticmethod
    def default_layout(path=None):
        with open(path or os.path.join(ROOT, "config", "arena.yaml"), "r", encoding="utf-8") as f:
            L = yaml.safe_load(f)
        L["markers"] = {int(k): v for k, v in L["markers"].items()}
        for i, o in enumerate(L["obstacles"]):
            o.setdefault("uid", i + 1)
        return L

    @staticmethod
    def data_dir(cfg):
        d = cfg.get("memory", {}).get("dir", "data")
        return d if os.path.isabs(d) else os.path.join(ROOT, d)

    @classmethod
    def load(cls, cfg):
        """Factory layout overlaid with the saved layout (data/layout.json) unless memory says not to."""
        mem = cfg.get("memory", {})
        L = cls.default_layout(os.path.join(ROOT, cfg.get("world", {}).get("arena_file", "config/arena.yaml")))
        p = os.path.join(cls.data_dir(cfg), "layout.json")
        if mem.get("use_saved_layout", True) and os.path.exists(p):
            try:
                with open(p, "r", encoding="utf-8") as f:
                    saved = json.load(f)
                for k in ("start_pose", "tasks", "berm"):
                    if k in saved:
                        L[k] = saved[k]
                if "markers" in saved:
                    L["markers"] = {int(k): v for k, v in saved["markers"].items()}
                if "obstacles" in saved:
                    L["obstacles"] = saved["obstacles"]
            except Exception as e:                       # a corrupt file must never stop the robot from starting
                print(f"[world] could not read {p}: {e!r}; using factory layout")
        w = cfg.get("world", {})
        return cls(L, w.get("flip_h", False), w.get("flip_v", False))

    def save(self, cfg):
        d = self.data_dir(cfg)
        os.makedirs(d, exist_ok=True)
        keep = {k: self.L[k] for k in ("start_pose", "tasks", "berm", "markers", "obstacles")}
        with open(os.path.join(d, "layout.json"), "w", encoding="utf-8") as f:
            json.dump(keep, f, indent=1)

    # ------------------------------------------------------------------ frames
    @property
    def W(self):
        return float(self.L["arena"]["width"])

    @property
    def H(self):
        return float(self.L["arena"]["height"])

    def l2d(self, x, y):
        return (self.W - x if self.flip_h else x, self.H - y if self.flip_v else y)

    d2l = l2d

    def d2i(self, x, y):
        return (x, self.H - y)

    def i2d(self, x, y):
        return (x, self.H - y)

    def l2i(self, x, y):
        return self.d2i(*self.l2d(x, y))

    def heading_l2d(self, h):
        if self.flip_h:
            h = 180.0 - h
        if self.flip_v:
            h = -h
        return wrap_deg(h)

    heading_d2l = heading_l2d

    @staticmethod
    def yaw_from_display_heading(h_deg):
        return math.atan2(-math.sin(math.radians(h_deg)), math.cos(math.radians(h_deg)))

    @staticmethod
    def display_heading_from_yaw(yaw):
        return wrap_deg(-math.degrees(yaw))

    # ------------------------------------------------------------------ internal-frame products (for the core)
    def markers_internal(self):
        out = {}
        for mid, m in self.L["markers"].items():
            x, y = self.l2i(m["x"], m["y"])
            out[int(mid)] = dict(x=x, y=y, normal_yaw=self.yaw_from_display_heading(self.heading_l2d(m["facing_deg"])),
                                 center_z=m.get("center_z", 0.45), size_m=m.get("size_m", 0.40), sigma_m=m.get("sigma_m", 0.05))
        return out

    def start_internal(self):
        s = self.L["start_pose"]
        x, y = self.l2i(s["x"], s["y"])
        return dict(x=x, y=y, yaw=self.yaw_from_display_heading(self.heading_l2d(s["heading_deg"])),
                    sigma_m=s.get("sigma_m", 0.15), sigma_yaw=math.radians(s.get("sigma_deg", 8.0)))

    def tasks_internal(self):
        out = {}
        for name, t in self.L.get("tasks", {}).items():
            x, y = self.l2i(t["x"], t["y"])
            out[name] = dict(x=x, y=y, yaw=self.yaw_from_display_heading(self.heading_l2d(t["heading_deg"])))
        return out

    def obstacles_internal(self, kind=None):
        out = []
        for o in self.L["obstacles"]:
            if kind and o["kind"] != kind:
                continue
            x, y = self.l2i(o["x"], o["y"])
            out.append(dict(kind=o["kind"], x=x, y=y, r=o["r"], uid=o.get("uid")))
        return out

    def zones_display(self):
        out = {}
        for k, z in self.L["zones"].items():
            x0, y0 = self.l2d(z["x"], z["y"])
            x1, y1 = self.l2d(z["x"] + z["w"], z["y"] + z["h"])
            out[k] = dict(x=min(x0, x1), y=min(y0, y1), w=abs(x1 - x0), h=abs(y1 - y0), color=z.get("color", "#555"), label=z.get("label", k))
        return out

    def display_json(self):
        """Everything the GUI map needs, in the display frame (y down)."""
        mk = {}
        for mid, m in self.L["markers"].items():
            x, y = self.l2d(m["x"], m["y"])
            mk[int(mid)] = dict(x=x, y=y, facing_deg=self.heading_l2d(m["facing_deg"]), sigma_m=m.get("sigma_m", 0.05),
                                center_z=m.get("center_z", 0.45), size_m=m.get("size_m", 0.4))
        s = self.L["start_pose"]
        sx, sy = self.l2d(s["x"], s["y"])
        tasks = {}
        for n, t in self.L.get("tasks", {}).items():
            x, y = self.l2d(t["x"], t["y"])
            tasks[n] = dict(x=x, y=y, heading_deg=self.heading_l2d(t["heading_deg"]))
        obs = []
        for o in self.L["obstacles"]:
            x, y = self.l2d(o["x"], o["y"])
            obs.append(dict(uid=o["uid"], kind=o["kind"], x=x, y=y, r=o["r"]))
        bx, by = self.l2d(self.L["berm"]["x"], self.L["berm"]["y"])
        return dict(W=self.W, H=self.H, flip_h=self.flip_h, flip_v=self.flip_v, zones=self.zones_display(), markers=mk,
                    start=dict(x=sx, y=sy, heading_deg=self.heading_l2d(s["heading_deg"]), sigma_m=s.get("sigma_m", 0.15), sigma_deg=s.get("sigma_deg", 8.0)),
                    tasks=tasks, obstacles=obs, berm=dict(x=bx, y=by, w=self.L["berm"]["w"], h=self.L["berm"]["h"]))

    # ------------------------------------------------------------------ edits (arguments in the DISPLAY frame)
    def set_marker(self, mid, x=None, y=None, facing_deg=None, **extra):
        m = self.L["markers"].setdefault(int(mid), dict(x=1.0, y=1.0, facing_deg=0.0, center_z=0.45, size_m=0.4, sigma_m=0.05))
        if x is not None or y is not None:
            dx, dy = self.l2d(m["x"], m["y"])
            m["x"], m["y"] = self.d2l(dx if x is None else x, dy if y is None else y)
        if facing_deg is not None:
            m["facing_deg"] = self.heading_d2l(facing_deg)
        for k in ("sigma_m", "center_z", "size_m"):
            if k in extra and extra[k] is not None:
                m[k] = float(extra[k])

    def del_marker(self, mid):
        self.L["markers"].pop(int(mid), None)

    def set_start(self, x=None, y=None, heading_deg=None, sigma_m=None, sigma_deg=None):
        s = self.L["start_pose"]
        if x is not None or y is not None:
            dx, dy = self.l2d(s["x"], s["y"])
            s["x"], s["y"] = self.d2l(dx if x is None else x, dy if y is None else y)
        if heading_deg is not None:
            s["heading_deg"] = self.heading_d2l(heading_deg)
        if sigma_m is not None:
            s["sigma_m"] = float(sigma_m)
        if sigma_deg is not None:
            s["sigma_deg"] = float(sigma_deg)

    def set_task(self, name, x=None, y=None, heading_deg=None):
        t = self.L.setdefault("tasks", {}).setdefault(name, dict(x=1.0, y=1.0, heading_deg=0.0))
        if x is not None or y is not None:
            dx, dy = self.l2d(t["x"], t["y"])
            t["x"], t["y"] = self.d2l(dx if x is None else x, dy if y is None else y)
        if heading_deg is not None:
            t["heading_deg"] = self.heading_d2l(heading_deg)

    def add_obstacle(self, kind, x, y, r=None):
        uid = max([o.get("uid", 0) for o in self.L["obstacles"]] + [0]) + 1
        lx, ly = self.d2l(x, y)
        self.L["obstacles"].append(dict(uid=uid, kind=kind, x=lx, y=ly, r=r or (0.15 if kind == "rock" else 0.28)))
        return uid

    def move_obstacle(self, uid, x=None, y=None, r=None):
        for o in self.L["obstacles"]:
            if o.get("uid") == uid:
                if x is not None or y is not None:
                    dx, dy = self.l2d(o["x"], o["y"])
                    o["x"], o["y"] = self.d2l(dx if x is None else x, dy if y is None else y)
                if r is not None:
                    o["r"] = float(r)

    def del_obstacle(self, uid):
        self.L["obstacles"] = [o for o in self.L["obstacles"] if o.get("uid") != uid]


def inject_world(raw):
    """Put the internal-frame products of the layout into the config dict (called by load_config)."""
    w = WorldMap.load(raw)
    raw["_world"] = w
    raw["markers"] = w.markers_internal()
    sp = w.start_internal()
    raw["start_pose"] = sp
    raw["tasks"] = w.tasks_internal()
    raw["tasks"]["start"] = dict(x=sp["x"], y=sp["y"], yaw=sp["yaw"])
    sim = raw.setdefault("sim", {})
    sim["arena"] = dict(cx=w.W / 2, cy=w.H / 2, w=w.W, h=w.H)
    sim["obstacles"] = w.obstacles_internal("rock")
    sim["craters"] = w.obstacles_internal("crater")
    return w
