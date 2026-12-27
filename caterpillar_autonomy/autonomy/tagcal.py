"""'Calibrate tags' (tag_calibration in robot.yaml; test bot only): the reference tag is taped by hand, the others are measured from it.

While it is active every camera frame that shows the reference tag and another tag gives that tag's place and facing relative to the reference
(the rover stands still; nothing goes into the pose filter). The medians, laid on the taped reference, give the new layout. Whether the layout's y
(towards the dump) is to the robot's right or left (world.flip_h / flip_v) comes out of the same measurement. Nothing is written before save().
Accuracy depends on the camera calibration and on the reference tag's own apparent angle (2 - 6 deg in one frame): check one distance by tape."""
import math
import os
import re

import numpy as np

from .config import ROOT
from .mathutil import wrap

DEFAULTS = dict(enabled=False, reference=0, min_frames=30, max_range_m=3.0, max_view_angle_deg=60.0)


def tagcal_cfg(cfg):
    return {**DEFAULTS, **(cfg.get("tag_calibration") or {})}


class TagCalibration:
    def __init__(self, cfg):
        self.cfg = cfg
        self.active = False
        self.seen = {}                  # id -> [(forward, left of the reference tag, facing relative to it)]
        self.ref_frames = 0
        self._cache = None              # (key, result): the dashboard asks every tick

    def start(self):
        self.seen, self.ref_frames, self.active, self._cache = {}, 0, True, None

    def stop(self):
        self.active = False

    def add(self, obs, still):
        """obs: the detections of one frame (p_robot, normal_heading, range_m, view_angle)."""
        c = tagcal_cfg(self.cfg)
        if not self.active or not still:
            return
        ok = {o.id: o for o in obs if o.range_m <= c["max_range_m"] and o.view_angle <= math.radians(c["max_view_angle_deg"])}
        ref = ok.pop(int(c["reference"]), None)
        if ref is None:
            return
        self.ref_frames += 1
        n0 = ref.normal_heading
        co, si = math.cos(n0), math.sin(n0)
        for tid, o in ok.items():
            dx, dy = o.p_robot[0] - ref.p_robot[0], o.p_robot[1] - ref.p_robot[1]
            v = (co * dx + si * dy, -si * dx + co * dy, wrap(o.normal_heading - n0))
            if all(math.isfinite(q) for q in v):
                a = self.seen.setdefault(int(tid), [])
                a.append(v)
                del a[:-600]                                   # the last 600 frames are plenty

    # ------------------------------------------------------------------ result
    def result(self):
        """dict(ok, why, flip_v, tags=[{id, n, old, new, moved_m, spread_m, spread_deg}], distances=[...]) in LAYOUT coordinates."""
        c = tagcal_cfg(self.cfg)
        w = self.cfg["_world"]
        layout = w.L["markers"]
        ref = int(c["reference"])
        r = layout.get(ref)
        good = {k: np.array(v) for k, v in self.seen.items() if len(v) >= int(c["min_frames"]) and k in layout}
        out = dict(ok=False, why="", flip_v=bool(w.flip_v), frames=self.ref_frames, seen={k: len(v) for k, v in self.seen.items()}, tags=[], distances=[],
                   reference=ref)
        if r is None:
            out["why"] = f"tag {ref} (the reference) is not in the arena file"
            return out
        if not good:
            out["why"] = f"not enough frames yet: tag {ref} and another tag must be in view together {int(c['min_frames'])} times"
            return out
        med = {}
        for k, a in good.items():
            ang = math.atan2(float(np.median(np.sin(a[:, 2]))), float(np.median(np.cos(a[:, 2]))))
            med[k] = (float(np.median(a[:, 0])), float(np.median(a[:, 1])), ang)
        f0 = math.radians(r["facing_deg"])
        u = (math.cos(f0), math.sin(f0))

        def place(k, mirrored):
            fwd, left, dn = med[k]
            lv = (-u[1], u[0]) if mirrored else (u[1], -u[0])          # layout (y down) direction of the reference tag's physical left
            return r["x"] + fwd * u[0] + left * lv[0], r["y"] + fwd * u[1] + left * lv[1], wrap(f0 + dn if mirrored else f0 - dn)

        # mirrored or not: by the facing of a tag that faces sideways (+90 and -90 cannot be confused); else by which puts the tags nearer the file
        side = [k for k in med if abs(math.sin(math.radians(layout[k]["facing_deg"]) - f0)) > 0.5]

        def cost(mirrored):
            if side:
                return sum(abs(wrap(place(k, mirrored)[2] - math.radians(layout[k]["facing_deg"]))) for k in side)
            return sum(math.hypot(place(k, mirrored)[0] - layout[k]["x"], place(k, mirrored)[1] - layout[k]["y"]) for k in med)

        mirrored = cost(True) < cost(False)
        out["flip_v"] = bool(mirrored) != bool(w.flip_h)
        lv = (-u[1], u[0]) if mirrored else (u[1], -u[0])
        for k in sorted(med):
            x, y, f = place(k, mirrored)
            a = good[k]
            px = a[:, 0] * u[0] + a[:, 1] * lv[0]
            py = a[:, 0] * u[1] + a[:, 1] * lv[1]
            dang = np.array([wrap(v - med[k][2]) for v in a[:, 2]])
            old = layout[k]
            out["tags"].append(dict(id=k, n=len(a), old=dict(x=old["x"], y=old["y"], facing_deg=old["facing_deg"]),
                                    new=dict(x=round(x, 3), y=round(y, 3), facing_deg=round(math.degrees(f), 1)),
                                    moved_m=round(math.hypot(x - old["x"], y - old["y"]), 3),
                                    spread_m=[round(float(np.std(px)), 3), round(float(np.std(py)), 3)],
                                    spread_deg=round(math.degrees(float(np.std(dang))), 1)))
        ids = [ref] + sorted(med)
        pos = {ref: (0.0, 0.0), **{k: med[k][:2] for k in med}}
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                out["distances"].append(dict(a=a, b=b, measured_m=round(math.dist(pos[a], pos[b]), 3),
                                             file_m=round(math.hypot(layout[a]["x"] - layout[b]["x"], layout[a]["y"] - layout[b]["y"]), 3)))
        out["ok"] = True
        return out

    def status(self):
        if not tagcal_cfg(self.cfg)["enabled"]:
            return None
        if not (self.active or self.seen):
            return dict(active=False, ok=False, why="", tags=[], distances=[], frames=0, seen={})
        key = self.ref_frames // 10                            # worked out again every 10 frames
        if self._cache is None or self._cache[0] != key:
            self._cache = (key, self.result())
        return dict(active=self.active, **self._cache[1])


def write_arena(cfg, tags):
    """Put x, y, facing_deg of the measured tags into the arena file of this config (the other text stays). Returns the path."""
    path = os.path.join(ROOT, cfg["world"]["arena_file"])
    with open(path, encoding="utf-8") as f:
        text = f.read()
    for t in tags:
        m = re.search(rf"^(\s*{int(t['id'])}:\s*\{{)(.*)(\}}.*)$", text, re.M)
        if m is None:
            raise ValueError(f"tag {t['id']} has no one-line entry in {path}")
        body = m.group(2)
        for key, val in t["new"].items():
            body, n = re.subn(rf"\b{key}:\s*-?[\d.]+", f"{key}: {val}", body)
            if n != 1:
                raise ValueError(f"tag {t['id']}: no {key} in {path}")
        text = text[:m.start()] + m.group(1) + body + m.group(3) + text[m.end():]
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(text)
    os.replace(tmp, path)
    return path
