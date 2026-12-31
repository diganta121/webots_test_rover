"""Look at the start tags on purpose: a stop on the way to every dump, and a short look after some driving and turning (mission.zones.tag_look).

Owner 2026-12-28, watching the test bot in the simulator: the position drifts most while it turns and drives away from the tags, and one tag alone does not
bring it back. So before each dump the rover passes a point from which as many tags as possible are in ONE picture, stands still there until pictures with
two or more tags corrected the position, and goes on. In between it does the same from where it stands, every every_m metres or every_turns turns since the last
such picture (one turn = turn_deg of heading change added up, either way), but only where the tags can be seen from. Every look has a time limit and never holds
up the mission. Only tag places of the arena file are used, no obstacle positions. All motion goes through the SafetySupervisor. UNVERIFIED on the rover."""
import math

from .mathutil import wrap

DEFAULTS = dict(enabled=False, before_dump=True, want_tags=3, min_tags=2, detour_max_m=2.0, near_m=0.7, far_m=4.5, min_px=20.0, view_angle_deg=55.0, edge_deg=5.0,
                every_m=6.0, every_turns=3.0, turn_deg=90.0, std_m=0.6, retry_m=1.5, goal_near_m=0.8, pictures=4, look_s=3.0, time_max_s=25.0,
                fresh_m=0.0)


def look_cfg(cfg):
    return {**DEFAULTS, **((cfg["mission"].get("zones") or {}).get("tag_look") or {})}


class TagLook:
    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.way = self.turn = 0.0            # driven / turned since the last good look at the tags
        self.wait, self.fails = 0.0, 0        # no further look before this much was driven (after one that failed, longer each time)
        self.t_good, self._seen_t = None, -math.inf      # time of the last picture with enough tags, of the last picture looked at here
        self.log = []                         # one dict per look (telemetry, tests)

    @property
    def c(self):
        return look_cfg(self.cfg)

    @property
    def on(self):
        return bool(self.c["enabled"]) and bool(self.cfg.get("markers"))

    @property
    def need(self):
        """Tags of one picture that make a good fix: min_tags, or all there are."""
        return max(1, min(int(self.c["min_tags"]), len(self.cfg.get("markers") or {})))

    # ---------------------------------------------------------------- bookkeeping
    def good_pictures(self, core, since):
        """Capture times of the pictures since `since` in which enough tags went into the position together."""
        ids = {}
        for f in reversed(core.tag_fixes):
            if f[0] < since:
                break
            if len(f) > 6 and not f[6]:       # refused: the position did not take it
                continue
            ids.setdefault(f[0], set()).add(f[5])
        return sorted(t for t, s in ids.items() if len(s) >= self.need)

    def count(self, core, ds, dth):
        """Every control step of the mission. The start search (its full turn) does not count: its result is a good look."""
        if core is not None and (getattr(core, "start_fix", None) is not None or not core.pose_found):
            self.way = self.turn = 0.0
            return
        self.way += abs(ds)
        self.turn += abs(dth)
        self.wait = max(self.wait - abs(ds), 0.0)
        if core is None or not core.tag_fixes or core.tag_fixes[-1][0] <= self._seen_t:
            return
        self._seen_t = core.tag_fixes[-1][0]
        got = self.good_pictures(core, self._seen_t - 1.5)
        if len(got) >= min(int(self.c["pictures"]), 3):
            self.way = self.turn = 0.0
            self.t_good = got[-1]

    def due(self, std=0.0):
        """Why a look is due, or ''. std: the position error claimed now."""
        c = self.c
        if self.wait > 0.0:
            return ""
        turns = self.turn / math.radians(max(float(c["turn_deg"]), 1.0))
        if float(c["every_m"]) > 0 and self.way >= float(c["every_m"]):
            return f"{self.way:.1f} m driven since the last look at {self.need} tags"
        if float(c["every_turns"]) > 0 and turns >= float(c["every_turns"]):
            return f"{turns:.1f} turns of {c['turn_deg']:g} deg since the last look at {self.need} tags"
        if 0.0 < float(c["std_m"]) < std:
            return f"position only known to +-{std:.2f} m"
        return ""

    def fresh(self, std, std_ok):
        """The stop before a dump is not needed: a good look (either camera) within the last fresh_m metres and the position is still well known. 0 = off."""
        return float(self.c["fresh_m"]) > 0.0 and self.t_good is not None and self.way <= float(self.c["fresh_m"]) and std <= std_ok

    # ---------------------------------------------------------------- geometry
    def _lens(self, cam):
        """tan of the half opening angles and the focal length in pixels."""
        c = self.cfg["camera"]
        if cam is not None:
            return cam.width / (2.0 * cam.fx), cam.height / (2.0 * cam.fy), cam.fx
        h = math.tan(float(c["hfov_rad"]) / 2.0)
        return h, h * float(c["height"]) / float(c["width"]), float(c["width"]) / (2.0 * h)

    def _sees(self, m, x, y, lens):
        """Bearing (world) of tag m from a camera standing at x, y when its distance and its angle allow it to be read, else None."""
        c = self.c
        dx, dy = m["x"] - x, m["y"] - y
        d = math.hypot(dx, dy)
        size = float(m.get("size_m") or self.cfg["vision"]["tag_size_m"])
        if not float(c["near_m"]) <= d <= min(float(c["far_m"]), lens[2] * size / float(c["min_px"])):
            return None
        if abs(wrap(m["normal_yaw"] - math.atan2(-dy, -dx))) > math.radians(float(c["view_angle_deg"])):
            return None
        return math.atan2(dy, dx)

    def visible(self, pose, cam=None):
        """Ids of the tags that are wholly in the picture from pose, by the arena file."""
        lens, cc = self._lens(cam), self.cfg["camera"]
        cs, sn, p = math.cos(pose[2]), math.sin(pose[2]), math.radians(float(cc.get("pitch_deg", 0.0)))
        xm, ym = float(cc.get("x_m", 0.0)), float(cc.get("y_m", 0.0))
        x, y = pose[0] + cs * xm - sn * ym, pose[1] + sn * xm + cs * ym
        rim = math.tan(math.radians(float(self.c["edge_deg"])))
        out = []
        for i, m in self.cfg["markers"].items():
            if self._sees(m, x, y, lens) is None:
                continue
            dx, dy = m["x"] - x, m["y"] - y
            f, left = cs * dx + sn * dy, -sn * dx + cs * dy
            half = 0.55 * float(m.get("size_m") or self.cfg["vision"]["tag_size_m"])        # with a strip of its white border
            up = float(m.get("center_z", 0.45)) - float(cc.get("z_m", 0.0))
            whole = f > 0.0
            for h in (up - half, up + half):
                z = f * math.cos(p) - h * math.sin(p)                                      # along the axis of the lens
                whole = whole and z > 0.05 and (abs(left) + half) / z <= lens[0] - rim and abs(f * math.sin(p) + h * math.cos(p)) / z <= lens[1]
            if whole:
                out.append(i)
        return out

    def aim(self, x, y, cam=None):
        """(yaw, ids): the heading at x, y with the most tags in the picture, those spread evenly about its middle; None when no tag can be seen."""
        lens = self._lens(cam)
        b = sorted(q for q in (self._sees(m, x, y, lens) for m in self.cfg["markers"].values()) if q is not None)
        if not b:
            return None
        k = max(range(len(b)), key=lambda i: wrap(b[i] - b[i - 1]) % (2 * math.pi) if len(b) > 1 else 0.0)      # start behind the widest gap
        b = [b[k] + wrap(q - b[k]) % (2 * math.pi) for q in b[k:] + b[:k]]
        fov = 2.0 * math.atan(lens[0])
        best = None
        for i in range(len(b)):
            for j in range(i, len(b)):
                if b[j] - b[i] > fov:
                    break
                yaw = wrap(0.5 * (b[i] + b[j]))
                ids = self.visible((x, y, yaw), cam)
                if ids and (best is None or (len(ids), b[i] - b[j]) > best[0]):
                    best = ((len(ids), b[i] - b[j]), yaw, ids)
        return None if best is None else best[1:]

    def spot(self, p, goal, box=None, blocked=None, cam=None, v=0.1, w=0.4):
        """The point to pass on the way p -> goal: the most tags in one picture (up to want_tags), then the least time. box: (x0, x1, y0, y1) it must lie in;
        blocked(x, y): the map says the rover cannot stand there. -> (x, y, yaw, ids) or None: no point shows enough tags within the detour allowed."""
        c, need = self.c, self.need
        want = max(need, min(int(c["want_tags"]), len(self.cfg["markers"])))
        reach = 0.5 * float(c["detour_max_m"])
        x0, x1 = min(p[0], goal[0]) - reach, max(p[0], goal[0]) + reach
        y0, y1 = min(p[1], goal[1]) - reach, max(p[1], goal[1]) + reach
        if box is not None:
            x0, x1, y0, y1 = max(x0, box[0]), min(x1, box[1]), max(y0, box[2]), min(y1, box[3])
        if x1 <= x0 or y1 <= y0:
            return None
        step = max(0.15, math.sqrt((x1 - x0) * (y1 - y0) / 400.0))
        direct, best = math.dist(p[:2], goal[:2]), None
        for i in range(int((x1 - x0) / step) + 1):
            for j in range(int((y1 - y0) / step) + 1):
                x, y = x0 + i * step, y0 + j * step
                a, b = math.dist(p[:2], (x, y)), math.dist((x, y), goal[:2])
                if a + b - direct > float(c["detour_max_m"]) or (blocked is not None and blocked(x, y)):
                    continue
                q = self.aim(x, y, cam)
                if q is None or len(q[1]) < need:
                    continue
                go, on = (math.atan2(y - p[1], x - p[0]) if a > 0.1 else p[2]), (math.atan2(goal[1] - y, goal[0] - x) if b > 0.1 else q[0])
                far = sum(math.hypot(self.cfg["markers"][k]["x"] - x, self.cfg["markers"][k]["y"] - y) for k in q[1]) / len(q[1])
                cost = (a + b) / v + (abs(wrap(go - p[2])) + abs(wrap(q[0] - go)) + abs(wrap(on - q[0]))) / w + 2.0 * far + 4.0 * b      # b: the error grows again on the way to the goal
                key = (-min(len(q[1]), want), cost)
                if best is None or key < best[0]:
                    best = (key, (x, y, q[0], q[1]))
        return None if best is None else best[1]
