"""'Calibrate tags' (tag_calibration in robot.yaml; test bot only): the reference tag is taped by hand, the others are measured from it.

While it is active every camera frame that shows the reference tag and another tag gives that tag's place and facing relative to the reference
(the rover stands still; nothing goes into the pose filter). The medians, laid on the taped reference, give the new layout. Whether the layout's y
(towards the dump) is to the robot's right or left (world.flip_h / flip_v) comes out of the same measurement. Nothing is written before save().
Accuracy depends on the camera calibration and on the reference tag's own apparent angle (2 - 6 deg in one frame): check one distance by tape.

Rigid pairs (ekf.tag_pairs): when the reference tag's partner is in the frame too, the line through the two gives the direction instead of the
reference tag's apparent angle. With spacing_m entered, the partner is put at that distance, and another pair seen whole is placed as one rigid body
(centre and angle); how far the measured spacing misses the entered one goes into the tags' sigma_m."""
import math
import os
import re

import numpy as np

from .config import ROOT
from .mathutil import wrap
from .tag_guard import tag_pairs

DEFAULTS = dict(enabled=False, reference=0, min_frames=30, max_range_m=3.0, max_view_angle_deg=60.0)


def tagcal_cfg(cfg):
    return {**DEFAULTS, **(cfg.get("tag_calibration") or {})}


class TagCalibration:
    def __init__(self, cfg):
        self.cfg = cfg
        self.active = False
        self.seen = {}                  # id -> [(forward, left of the reference tag, facing relative to it)]
        self.seen_pair = {}             # the same with the reference tag's partner on +x (frames that show both)
        self.ref_frames = 0
        self._cache = None              # (key, result): the dashboard asks every tick

    def start(self):
        self.seen, self.ref_frames, self.active, self._cache = {}, 0, True, None
        self.seen_pair = {}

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
        mate = self._mate()
        if mate in ok:
            vec = {}
            for tid, o in ok.items():
                dx, dy = o.p_robot[0] - ref.p_robot[0], o.p_robot[1] - ref.p_robot[1]
                vec[tid] = (co * dx + si * dy, -si * dx + co * dy, wrap(o.normal_heading - n0))
            turn = math.atan2(vec[mate][1], vec[mate][0])
            ct, st = math.cos(turn), math.sin(turn)
            for tid, (f, l, d) in vec.items():
                v = (ct * f + st * l, -st * f + ct * l, wrap(d - turn))
                if all(math.isfinite(q) for q in v):
                    a = self.seen_pair.setdefault(int(tid), [])
                    a.append(v)
                    del a[:-600]

    def _mate(self):
        """The other tag of the reference tag's rigid pair, or None."""
        ref = int(tagcal_cfg(self.cfg)["reference"])
        return next((b if a == ref else a for a, b, _ in tag_pairs(self.cfg) if ref in (a, b)), None)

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
        def middle(a):
            return (float(np.median(a[:, 0])), float(np.median(a[:, 1])), math.atan2(float(np.median(np.sin(a[:, 2]))), float(np.median(np.cos(a[:, 2])))))

        med = {k: middle(a) for k, a in good.items()}
        mate = self._mate()
        line = None                                     # direction reference -> partner in the file (layout): the pair's frame
        paired = {k: np.array(v) for k, v in self.seen_pair.items() if len(v) >= int(c["min_frames"]) and k in layout}
        if mate in paired and math.hypot(layout[mate]["x"] - r["x"], layout[mate]["y"] - r["y"]) > 0.05:
            line = math.atan2(layout[mate]["y"] - r["y"], layout[mate]["x"] - r["x"])
        f0 = math.radians(r["facing_deg"])
        u = (math.cos(f0), math.sin(f0))

        def place(k, mirrored, by_line=True):
            (fwd, left, dn), a0 = (middle(paired[k]), line) if by_line and line is not None and k in paired else (med[k], f0)
            e = (math.cos(a0), math.sin(a0))
            lv = (-e[1], e[0]) if mirrored else (e[1], -e[0])          # layout (y down) direction of the physical left of that axis
            return r["x"] + fwd * e[0] + left * lv[0], r["y"] + fwd * e[1] + left * lv[1], wrap(a0 + dn if mirrored else a0 - dn)

        # mirrored or not: by the facing of a tag that faces sideways (+90 and -90 cannot be confused); else by which puts the tags nearer the file
        side = [k for k in med if abs(math.sin(math.radians(layout[k]["facing_deg"]) - f0)) > 0.5]

        def cost(mirrored):                  # by the reference tag's own frame: along the pair line both ways give the same facings
            if side:
                return sum(abs(wrap(place(k, mirrored, False)[2] - math.radians(layout[k]["facing_deg"]))) for k in side)
            return sum(math.hypot(place(k, mirrored, False)[0] - layout[k]["x"], place(k, mirrored, False)[1] - layout[k]["y"]) for k in med)

        mirrored = cost(True) < cost(False)
        if line is not None and mate in med:
            x, y, _ = place(mate, mirrored, False)
            if abs(wrap(math.atan2(y - r["y"], x - r["x"]) - line)) > math.radians(60):
                line = None                  # the partner does not stand on the side the file says: the file's line is no help
        out["flip_v"] = bool(mirrored) != bool(w.flip_h)
        for k in sorted(med):
            x, y, f = place(k, mirrored)
            a, a0 = (paired[k], line) if line is not None and k in paired else (good[k], f0)
            e = (math.cos(a0), math.sin(a0))
            lv = (-e[1], e[0]) if mirrored else (e[1], -e[0])
            px = a[:, 0] * e[0] + a[:, 1] * lv[0]
            py = a[:, 0] * e[1] + a[:, 1] * lv[1]
            mean = middle(a)[2]
            dang = np.array([wrap(v - mean) for v in a[:, 2]])
            old = layout[k]
            out["tags"].append(dict(id=k, n=len(a), old=dict(x=old["x"], y=old["y"], facing_deg=old["facing_deg"]),
                                    new=dict(x=round(x, 3), y=round(y, 3), facing_deg=round(math.degrees(f), 1)),
                                    moved_m=round(math.hypot(x - old["x"], y - old["y"]), 3),
                                    spread_m=[round(float(np.std(px)), 3), round(float(np.std(py)), 3)],
                                    spread_deg=round(math.degrees(float(np.std(dang))), 1)))
        self._rigid(out, r, ref, mate)
        ids = [ref] + sorted(med)
        pos = {ref: (0.0, 0.0), **{k: med[k][:2] for k in med}}
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                out["distances"].append(dict(a=a, b=b, measured_m=round(math.dist(pos[a], pos[b]), 3),
                                             file_m=round(math.hypot(layout[a]["x"] - layout[b]["x"], layout[a]["y"] - layout[b]["y"]), 3)))
        out["ok"] = True
        return out

    def _rigid(self, out, r, ref, mate):
        """Spacing inside a rigid pair is held (ekf.tag_pairs spacing_m): the partner of the reference stands that far from it, every other pair seen
        whole is moved as one body. -> out["pairs"], new x / y of the tags, their sigma_m and, in out["why"], the misses."""
        new = {t["id"]: t["new"] for t in out["tags"]}
        new[ref] = dict(x=r["x"], y=r["y"], facing_deg=r["facing_deg"])
        spread = {t["id"]: math.hypot(*t["spread_m"]) for t in out["tags"]}
        out["pairs"], notes = [], []
        for a, b, s in tag_pairs(self.cfg):
            if a not in new or b not in new:
                missing = [k for k in (a, b) if k not in new]
                if len(missing) == 1:
                    notes.append(f"tag {missing[0]} not measured: it keeps its place in the file")
                continue
            pa, pb = np.array([new[a]["x"], new[a]["y"]], float), np.array([new[b]["x"], new[b]["y"]], float)
            d = float(np.hypot(*(pb - pa)))
            if d < 1e-6:
                continue
            miss = abs(d - s) if s else 0.0
            reference = ref in (a, b)
            e = (pb - pa) / d
            if s:
                if reference:                                   # the reference tag is taped: only its partner moves
                    k, q = (mate, (pb if a == ref else pa))
                    q0 = np.array([r["x"], r["y"]], float)
                    q = q0 + s * (q - q0) / d
                    new[k].update(x=round(float(q[0]), 3), y=round(float(q[1]), 3))
                else:                                           # 3 numbers: centre x, y and angle; the spacing stays
                    mid = (pa + pb) / 2.0
                    for k, q in ((a, mid - s / 2.0 * e), (b, mid + s / 2.0 * e)):
                        new[k].update(x=round(float(q[0]), 3), y=round(float(q[1]), 3))
            sigma = None
            if not reference:
                sigma = round(math.sqrt(0.03 ** 2 + miss ** 2 + max(spread[a], spread[b]) ** 2), 3)
                new[a]["sigma_m"] = new[b]["sigma_m"] = sigma
            mid = (pa + pb) / 2.0
            out["pairs"].append(dict(ids=[a, b], spacing_m=s, measured_m=round(d, 3), residual_m=round(miss, 3), x=round(float(mid[0]), 3),
                                     y=round(float(mid[1]), 3), angle_deg=round(math.degrees(math.atan2(e[1], e[0])), 1), sigma_m=sigma))
            if miss > 0.05:
                notes.append(f"tags {a}-{b}: measured {d:.2f} m apart, entered {s:.2f} m ({100 * miss:.0f} cm): check the spacing, the tag size and "
                             "the camera calibration before you save")
        for t in out["tags"]:                                   # moved_m after the pair was made rigid
            t["moved_m"] = round(math.hypot(t["new"]["x"] - t["old"]["x"], t["new"]["y"] - t["old"]["y"]), 3)
        out["why"] = "; ".join(notes)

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
        body = re.sub(r",\s*placeholder:\s*true", "", m.group(2))             # measured now: it may be used
        for key, val in t["new"].items():
            body, n = re.subn(rf"\b{key}:\s*-?[\d.]+", f"{key}: {val}", body)
            if n == 0 and key == "sigma_m":
                body, n = f"{body}, sigma_m: {val}", 1
            if n != 1:
                raise ValueError(f"tag {t['id']}: no {key} in {path}")
        tail = re.sub(r"(#.*?)\s*\bCALIBRATE\b.*$", r"\1 (measured)", m.group(3))
        text = text[:m.start()] + m.group(1) + body + tail + text[m.end():]
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(text)
    os.replace(tmp, path)
    return path
