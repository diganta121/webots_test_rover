"""Marker memory: where each tag REALLY is, learned from sightings (data/markers.json).

Every sighting made while the pose estimate is good (std < marker_memory.max_pose_std_m) and the tag is close enough
to measure well gives a world position + facing direction. They are fused (inverse-variance weighted, circular mean for
the facing) and a tag counts as 'confirmed' after min_sightings consistent sightings. If several sightings in a row
disagree strongly with the fused value, the tag was moved: the memory restarts from the new sightings.

It also keeps the best VIEWPOINTS: robot poses from which the tag was seen squarely at a good range. The search goes
back to such a point (or to a computed vantage point in front of the tag) and turns to face it.

Deliberately NOT fed back into the pose filter: tag sightings correct the pose, and if the pose also moved the tags we
would get a loop that can drift together. The memory is used for searching only. The dashboard can copy confirmed
positions into the layout (Setup) once you have checked them, which is where the filter takes its tag poses from.
"""
import json
import math
import os

from .mathutil import wrap


class MarkerMemory:
    def __init__(self, cfg):
        self.cfg = cfg
        self.c = cfg.get("marker_memory", {})
        self.items = {}                     # id -> dict

    # ------------------------------------------------------------ learning
    def observe(self, tid, pose, pose_std, obs, t):
        """pose = (x, y, yaw) world, at the time of the frame (latency compensated). Returns True if it was used."""
        c = self.c
        if pose_std > c.get("max_pose_std_m", 0.30):
            return False
        if obs.range_m > c.get("max_range_m", 4.0) or obs.view_angle > math.radians(c.get("max_view_angle_deg", 60.0)):
            return False
        cs, sn = math.cos(pose[2]), math.sin(pose[2])
        px, py = obs.p_robot
        wx, wy = pose[0] + cs * px - sn * py, pose[1] + sn * px + cs * py
        nyaw = wrap(pose[2] + obs.normal_heading)
        r = obs.range_m
        s_obs = 0.03 + 0.03 * r
        var = s_obs ** 2 + pose_std ** 2 / 2.0
        s_n = 0.05 + 0.03 * r + 0.02 * r * math.sin(obs.view_angle) ** 2
        var_n = s_n ** 2
        m = self.items.get(tid)
        if m is None:
            m = self.items[tid] = dict(x=wx, y=wy, normal_yaw=nyaw, var=var, var_n=var_n, n=1, t=t, conflicts=0, views=[])
        else:
            sig = math.sqrt(m["var"] + var)
            if math.hypot(wx - m["x"], wy - m["y"]) > 4.0 * sig + 0.10:
                m["conflicts"] += 1
                if m["conflicts"] >= c.get("reset_after_conflicts", 4):        # the tag was moved: start again
                    self.items[tid] = dict(x=wx, y=wy, normal_yaw=nyaw, var=var, var_n=var_n, n=1, t=t, conflicts=0, views=[])
                return False
            m["conflicts"] = 0
            k = m["var"] / (m["var"] + var)
            m["x"] += k * (wx - m["x"])
            m["y"] += k * (wy - m["y"])
            kn = m["var_n"] / (m["var_n"] + var_n)
            m["normal_yaw"] = wrap(m["normal_yaw"] + kn * wrap(nyaw - m["normal_yaw"]))
            floor = c.get("min_sigma_m", 0.02) ** 2
            m["var"] = max(m["var"] * var / (m["var"] + var), floor)
            m["var_n"] = max(m["var_n"] * var_n / (m["var_n"] + var_n), math.radians(1.0) ** 2)
            m["n"] += 1
            m["t"] = t
        self._add_view(self.items[tid], pose, obs)
        return True

    def _add_view(self, m, pose, obs):
        """Keep up to 4 good, spread-out viewpoints (score: square-on view at about 1.5-2.5 m is best)."""
        score = abs(obs.range_m - 2.0) + 1.5 * obs.view_angle
        v = dict(x=float(pose[0]), y=float(pose[1]), score=round(score, 3))
        views = [w for w in m["views"] if math.hypot(w["x"] - v["x"], w["y"] - v["y"]) > 0.4 or w["score"] < score]
        if not any(math.hypot(w["x"] - v["x"], w["y"] - v["y"]) <= 0.4 for w in views):
            views.append(v)
        m["views"] = sorted(views, key=lambda w: w["score"])[:4]

    # ------------------------------------------------------------ queries
    def confirmed(self, tid):
        m = self.items.get(tid)
        if m is None or m["n"] < self.c.get("min_sightings", 3):
            return None
        return m

    def search_marker(self, tid):
        """The marker the SEARCH should use: confirmed memory, as a {x, y, normal_yaw, sigma_m} dict, or None."""
        m = self.confirmed(tid)
        if m is None:
            return None
        return dict(x=m["x"], y=m["y"], normal_yaw=m["normal_yaw"], sigma_m=math.sqrt(m["var"]), learned=True, n=m["n"])

    def as_list(self):
        return [dict(id=k, x=round(v["x"], 3), y=round(v["y"], 3), normal_yaw=round(v["normal_yaw"], 3), n=v["n"],
                     sigma_m=round(math.sqrt(v["var"]), 3), confirmed=v["n"] >= self.c.get("min_sightings", 3),
                     views=v["views"]) for k, v in sorted(self.items.items())]

    # ------------------------------------------------------------ persistence (never stops the rover from starting)
    def save(self, path):
        with open(path, "w") as f:
            json.dump({str(k): v for k, v in self.items.items()}, f)

    def load(self, path):
        try:
            with open(path) as f:
                d = json.load(f)
            items = {}
            for k, v in d.items():
                if all(key in v for key in ("x", "y", "normal_yaw", "var", "n")):
                    v.setdefault("var_n", 0.01)
                    v.setdefault("conflicts", 0)
                    v.setdefault("views", [])
                    v.setdefault("t", 0.0)
                    items[int(k)] = v
            self.items = items
            return True
        except (OSError, ValueError, TypeError, AttributeError):
            return False

    def clear(self):
        self.items = {}
