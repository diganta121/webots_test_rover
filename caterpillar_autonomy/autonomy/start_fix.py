"""Where does the rover stand at the start? From the tags alone, without believing the configured start pose (2026: the start is random).

While the rover turns on the spot every tag sighting is put into the odometry frame (wheels + IMU, exact over one turn). The tags' measured positions are then
laid over their positions in the arena file. Two tags at least min_base_m apart give position AND heading from positions alone; a tag's own apparent
angle (2-6 deg off) is only used when a full lap shows one tag, and as a check against mixed-up tags. Pure Python: tested without a rover."""
import math

import numpy as np

from .mathutil import wrap

MIN_N = 8                  # sightings of one tag before it counts
MIN_BASE_M = 0.6           # two tags closer together than this give no usable heading
MAX_MISFIT_M = 0.35        # tags farther than this from their places in the arena file: no position (a tag board badly measured misses by 0.2 m; a wrong tag size by 1 m)


STRICT = dict(min_tags=1, min_base_m=MIN_BASE_M, max_misfit_m=MAX_MISFIT_M, max_pair_err_m=0.0, max_yaw_deg=35.0)   # mission.zones.start_fix (robot.yaml)


def start_fix_cfg(cfg):
    return {**STRICT, **(((cfg.get("mission") or {}).get("zones") or {}).get("start_fix") or {})}


class StartFix:
    def __init__(self, markers, cfg=None):
        self.markers = markers
        self.c = start_fix_cfg(cfg) if cfg is not None else dict(STRICT)
        self.seen = {}             # id -> [(x, y, facing, range)] in the odometry frame

    def add(self, tid, p_robot, normal_heading, rng, odo):
        """One sighting; odo: odometry pose (x, y, yaw) when the image was taken."""
        if tid not in self.markers or not all(math.isfinite(v) for v in (*p_robot, normal_heading, rng, *odo)):
            return
        c, s = math.cos(odo[2]), math.sin(odo[2])
        self.seen.setdefault(tid, []).append((odo[0] + c * p_robot[0] - s * p_robot[1], odo[1] + s * p_robot[0] + c * p_robot[1], wrap(odo[2] + normal_heading), rng))

    def good(self):
        return [k for k, v in self.seen.items() if len(v) >= MIN_N]

    def base(self):
        """Largest distance (arena file) between two tags seen often enough."""
        g = [self.markers[k] for k in self.good()]
        return max((math.hypot(a["x"] - b["x"], a["y"] - b["y"]) for a in g for b in g), default=0.0)

    def ready(self):
        return len(self.good()) >= self.c["min_tags"] and self.base() >= self.c["min_base_m"]

    def _pairs(self, g, A):
        """[(a, b, measured m, arena file m)] of the tags g at the places A (odometry frame)."""
        return [(a, b, float(math.hypot(*(A[i] - A[j]))), math.hypot(self.markers[a]["x"] - self.markers[b]["x"], self.markers[a]["y"] - self.markers[b]["y"]))
                for i, a in enumerate(g) for j, b in enumerate(g) if i < j]

    def solve(self, odo, strict=True):
        """dict(x, y, yaw, sigma_m, sigma_yaw, tags, misfit) of the rover now (odometry pose odo), or None: nothing usable seen."""
        g = sorted(self.good())
        if not g:
            return None
        need = self.c["min_tags"] if strict else 1
        if len(g) < need:
            return dict(bad=f"only tag {', '.join(map(str, g))} seen: {need} tags that agree are needed before driving")
        A = np.array([np.median(np.array(self.seen[k])[:, :2], axis=0) for k in g])               # odometry frame
        B = np.array([(self.markers[k]["x"], self.markers[k]["y"]) for k in g], float)             # arena
        r = np.array([np.median([v[3] for v in self.seen[k]]) for k in g])
        # heading from the tags' own angles: rough
        d = np.concatenate([np.array([self.markers[k]["normal_yaw"] - v[2] for v in self.seen[k]]) for k in g])
        rough = math.atan2(float(np.median(np.sin(d))), float(np.median(np.cos(d))))
        w = 1.0 / (0.03 + 0.02 * r) ** 2
        a0, b0 = (w[:, None] * A).sum(0) / w.sum(), (w[:, None] * B).sum(0) / w.sum()
        P, Q = A - a0, B - b0
        base, note = self.base(), ""
        measured = "; ".join(f"tags {a}-{b} measured {d:.2f} m, arena file {f:.2f} m" for a, b, d, f in self._pairs(g, A))
        tol = self.c["max_pair_err_m"] if strict else 0.0
        if tol > 0 and any(abs(d - f) > tol for _, _, d, f in self._pairs(g, A)):
            return dict(bad=f"the tags do not stand as the arena file says: {measured} (allowed difference {100 * tol:.0f} cm): run 'Calibrate tags' "
                            "or measure the tags")
        if need >= 2 and base < self.c["min_base_m"]:
            return dict(bad=f"the tags {g} stand too close together for a heading ({measured})")
        if base >= self.c["min_base_m"]:
            th = math.atan2(float((w * (P[:, 0] * Q[:, 1] - P[:, 1] * Q[:, 0])).sum()), float((w * (P * Q).sum(1)).sum()))
            sy = max(0.02, 0.05 / base)
            if abs(wrap(th - rough)) > math.radians(self.c["max_yaw_deg"] if strict else 35.0):
                return dict(bad=f"the tags {sorted(g)} do not stand as the arena file says (heading from their positions and from their faces differ by "
                                f"{abs(math.degrees(wrap(th - rough))):.0f} deg; {measured})")
        else:
            th, sy, note = rough, 0.09, "one tag only"
        c, s = math.cos(th), math.sin(th)
        R = np.array([[c, -s], [s, c]])
        misfit = float(np.max(np.hypot(*(P @ R.T - Q).T))) if len(g) > 1 else 0.0
        if misfit > (self.c["max_misfit_m"] if strict else MAX_MISFIT_M):
            return dict(bad=f"the tags {sorted(g)} do not stand as the arena file says (they miss their places by {100 * misfit:.0f} cm): measure the tags, "
                            f"and check the tag size (vision.tag_size_m). {measured}")
        p = R @ (np.array(odo[:2]) - a0) + b0
        sm = 0.04 + 0.02 * float(r.min()) + 0.5 * misfit + (sy * float(np.hypot(*(p - b0))) if len(g) == 1 else 0.0)
        return dict(x=float(p[0]), y=float(p[1]), yaw=wrap(odo[2] + th), sigma_m=sm, sigma_yaw=sy, tags=sorted(g), misfit=round(misfit, 3), note=note, bad="")
