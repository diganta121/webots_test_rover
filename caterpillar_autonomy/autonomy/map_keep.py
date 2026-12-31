"""Keep the map, but the job comes first (owner 2026-12-28), and notice that the rover was moved by hand or is lost. UNVERIFIED on the rover.

  small pose correction            added up; from ekf.redraw_map_m on, the cells and keyframes drawn since the last good fix (two tags or a near one) move
                                   with it, the rest of the map stays
  things changed, position sure    drawn with a limit on the old evidence, so the new readings overwrite the old cells
  position unsure, scan misfits    nothing is drawn; the map stays
  moved by hand / lost             the command is zero, the map is frozen; the position is found on the map (the whole map, slam.global_match;
                                   only a clearly unique peak) or from two tags, then mapping goes on
  bad enough                       not found within timeout_s, or the map keeps contradicting a position the tags are sure of: wiped. Then: carried = search
                                   for the tags from nothing; no sign of being carried = keep the last position, much less sure, and go back to the tags;
                                   no tags to look for = a running mission faults

Nothing releases the rover, and no search turn begins, before it has been left in peace for calm_s (nobody holds it any more).
competition.no_walls: no matching against the map at all (it is mostly walls): tags only. It can only ask for a stop; the SafetySupervisor stays the
last step. Settings map_keep.* (on in profiles.hardware)."""
import math
import threading

import numpy as np

from .arena_edge import arena_rect, walls_allowed
from .mathutil import wrap
from .pose_error import PoseError
from .slam import compose, global_match, inverse, scan_fit
from .start_fix import StartFix

DEFAULTS = dict(enabled=False, move_max_m=1.0, sure_std_m=0.15, sure_tag_s=3.0, overwrite_logodds=3.0, trust_full_std_m=0.10, trust_zero_std_m=0.35,
                trust_min=0.35, fit_tol_m=0.10, fit_ok=0.6, free_min=0.12, lost_scans=8, lost_s=1.0, contradict_s=5.0, idle_s=1.5, carry_shake_s=1.5,
                move_m=0.25, fit_moved=0.75, tilt_deg=12.0, found_score=0.6, found_margin=0.06, yaw_span_deg=30.0, timeout_s=15.0,
                fit_points=40, fit_sectors=4, way_forget_s=30.0, calm_s=2.0, calm_wz=0.15, calm_tilt_deg=3.0, calm_move_m=0.10, blind_timeout_s=4.0)


class MapKeep:
    def __init__(self, core):
        self.core = core
        self.c = {**DEFAULTS, **(core.cfg.get("map_keep") or {})}
        self.on = bool(self.c["enabled"])
        self.sync = bool((core.cfg.get("runtime") or {}).get("deterministic", False))
        self.reset()

    def reset(self):
        """A new run, a new map, or another part of the rover takes over the position."""
        self.lost = None                 # dict while the position is lost
        self.find_pending = False        # gave up: look for the tags as soon as the mission drives
        self.back_pending = ""           # gave up without a sign that it was carried: go back to the tags as soon as the mission drives
        self.adrift = False              # the map was started from a roughly known position: drawn all the same (it is right in itself) until a good fix
        self.core.live_warn.pop("lost", None)
        self._new_grid(None)
        self._idle_reset()

    def _new_grid(self, grid):
        self._grid = grid
        self.mark, self.mark_t = (0, 0), self.core.t_prev if getattr(self.core, "t_prev", None) is not None else -math.inf      # (grid.scans, keyframes), time of the last good fix: what was drawn since moves with a correction
        self.steps = []                  # [grid.scans, keyframes, time, world transform] of the corrections the map has not followed yet
        self.off_map = False             # the correction began while the scans did not fit and were not drawn: nothing to move
        self.bad = None                  # [t of the first, count] of scans in a row that do not fit the map
        self.fit = None                  # (share that fits, share on known free floor) of the last scan

    def _idle_reset(self):
        self._idle = self._shake = 0.0
        self._way = [0.0, 0.0]           # LiDAR odometry since the rover stands, robot frame of the start
        self._turned = 0.0
        self._tilt0 = None
        self._lifted = False
        self.disturbed_t = -1e9
        self._carried = False            # the IMU felt it during this standstill

    @property
    def frozen(self):
        """Nothing may be drawn into the map: lost, or it moves while nothing is commanded (a map that follows a slow carry would always fit it)."""
        if self.lost is not None:
            return True
        if not self.on:
            return False
        if self._carried and self.core.t_prev is not None and self.core.t_prev - self.disturbed_t < 1.0:
            return True
        return math.hypot(*self._way) > 0.4 * float(self.c["move_m"])

    def _set_mark(self):
        core, g = self.core, self.core.grid
        self.mark = (g.scans, len(core.slam.nodes) if core.slam is not None else 0) if g is not None else (0, 0)
        self.mark_t = core.t_prev if core.t_prev is not None else -math.inf
        self.steps, self.off_map = [], False

    # ------------------------------------------------------------------ corrections (keep the map)
    def correct(self, jump, why, pre, solid=True):
        """A tag / wall fix moved the pose from `pre`. solid: two tags or a near one. The corrections since the last solid fix are added up (one far tag
        corrects in steps of 10 cm); when they make redraw_map_m, what was drawn since that fix moves. Only a solid fix says "all good up to here"."""
        core = self.core
        g = core.grid
        if g is None:
            return
        if g is not self._grid:
            self._new_grid(g)
        limit = float(core.cfg["ekf"].get("redraw_map_m", 0.15))
        if self.lost is not None or self.off_map or (self.bad is not None and not self.steps):      # the scans of the wrong pose did not fit and were not drawn
            self.off_map = True
            if jump >= limit:
                core._event(f"position corrected by {jump:.2f} m ({why}): the map is kept as it is", "INFO", "ekf")
        elif jump > float(self.c["move_max_m"]):                     # carried, or long gone wrong: the live scans and the fit check decide
            core._event(f"position corrected by {jump:.2f} m ({why}): too far to move the map with it; kept until the scans say otherwise", "WARN", "ekf")
            self._set_mark()
        else:
            self._add_step(compose(core.ekf.x, inverse(pre)))
            total = np.zeros(3)
            for q in self.steps:
                total = compose(q[3], total)
            x = core.ekf.x
            way = math.dist(compose(inverse(total), x)[:2], x[:2])
            if way >= limit:
                self._move_map(way, why)
        if solid:
            self._set_mark()
            self.adrift = False
        self.bad = None

    def _add_step(self, T):
        core, q = self.core, self.steps
        at = [self.core.grid.scans, len(core.slam.nodes) if core.slam is not None else 0, core.t_prev if core.t_prev is not None else 0.0]
        if q and q[-1][0] == at[0] and q[-1][1] == at[1]:            # nothing was drawn in between: one correction
            q[-1][2:] = [at[2], compose(T, q[-1][3])]
        else:
            q.append(at + [T])
        if len(q) > 100:                                             # a long way with one far tag: two neighbours become one
            self.steps = [b[:3] + [compose(b[3], a[3])] for a, b in zip(q[::2], q[1::2])] + (q[-1:] if len(q) % 2 else [])

    def _move_map(self, way, why):
        """What was drawn since the last good fix, each part by the corrections that came after it."""
        core, g, steps = self.core, self.core.grid, self.steps
        n = g.move_hits([(q[0], q[3]) for q in steps], self.mark[0])
        k = 0
        if core.slam is not None:
            for q in steps:
                k = max(k, core.slam.move_since(self.mark[1], q[3], q[1]))
        now = steps[-1][2]
        for it in core.obstacles.items:
            seen = float(it.get("last_t", -math.inf))
            if it["src"] in ("layout", "tilt") or not self.mark_t < seen <= now:      # not measured here, or already seen when the position was good
                continue
            for q in steps:
                if q[2] >= seen:
                    c, s = math.cos(q[3][2]), math.sin(q[3][2])
                    it["x"], it["y"] = float(q[3][0] + c * it["x"] - s * it["y"]), float(q[3][1] + s * it["x"] + c * it["y"])
        self.steps = []
        core._offs.clear()
        core._refresh_blind()
        if core.stvl is not None:
            core.stvl.clear_all()
        core._event(f"map moved with the correction of {way:.2f} m ({why}): {n} cells and {k} keyframes drawn since the last good fix", "WARN", "ekf")

    def draw_args(self):
        """grid.integrate settings for the live scan: an uncertain pose counts less; a sure one may overwrite old cells. LiDAR only, like the fit
        check: the depth camera's narrow, noisy pseudo-scan overwrote its own walls (simulated garage 2026-12-31: map precision 0.89 -> 0.71)."""
        if not self.on or self.core.range_src != "lidar":
            return {}
        std, full, zero = self.core.ekf.pos_std, float(self.c["trust_full_std_m"]), float(self.c["trust_zero_std_m"])
        trust = 1.0 if std <= full else max(float(self.c["trust_min"]), 1.0 - (std - full) / max(zero - full, 1e-3))
        if self.adrift:
            trust = 1.0
        return dict(trust=trust, limit=float(self.c["overwrite_logodds"]) if std <= float(self.c["sure_std_m"]) else None)

    # ------------------------------------------------------------------ every LiDAR scan
    def _points(self, xy):
        r = np.hypot(xy[:, 0], xy[:, 1])
        far, m = float(self.core.cfg["slam"]["max_match_range_m"]), self.core.motion
        if self.core.f["imu"] and m.valid:                           # tilted, the flat LiDAR plane meets the floor (or passes over the walls) farther out
            tilt = math.sin(min(math.hypot(m.roll, m.pitch), 1.5))
            if tilt > 0.02:
                far = min(far, 0.8 * float((self.core.cfg.get("ros_bridge") or {}).get("lidar_z_m", 0.2)) / tilt)
        xy = xy[(r > 0.2) & (r < far)]
        return xy[::max(1, len(xy) // 180)]

    def _fit(self, pose, pts):
        """None: no opinion (too little map, too few points, or all of them on one side: legs, a large empty arena)."""
        g = self.core.grid
        if len(pts) < int(self.c["fit_points"]):
            return None
        if len(np.unique(np.floor(np.arctan2(pts[:, 1], pts[:, 0]) / (math.pi / 6.0)))) < int(self.c["fit_sectors"]):
            return None
        r = scan_fit(g.L, g.res, (g.ox, g.oy), pose, pts, float(self.c["fit_tol_m"]))
        return None if r is None or r[2] < 30 else r

    def scan(self, t, xy):
        """True = this scan may be matched, kept as a keyframe and drawn."""
        core = self.core
        if self.lost is None and (not self.on or core.range_src != "lidar"):
            return True
        if core.grid is not self._grid:
            self._new_grid(core.grid)
        if self.lost is not None:
            if core.range_src == "lidar" and walls_allowed(core.cfg):
                self._relocalise(t, self._points(xy))
            return False
        wz = core.motion.wz if core.motion.valid else core.w_prev
        if not walls_allowed(core.cfg) or abs(wz) > 0.6 or core.grid.scans < 10:    # no walls: the map is no witness. A fast turn smears the scan
            return not self.frozen
        lx = core.cfg["lidar"]
        r = self._fit(core.ekf.x, self._points(xy))
        self.fit = None if r is None else r[:2]
        unsure = core.ekf.pos_std > float(lx.get("map_max_std_m", 1e9))              # nothing is drawn then anyway: the map is not up to date
        if r is None or unsure or r[0] >= float(self.c["fit_ok"]) or r[1] < float(self.c["free_min"]):
            self.bad = None
            self.off_map = self.off_map and r is None
            return not self.frozen
        if core.manual_now:                                                          # driven by RC: never "lost" then; judged when CH5 is back on auto
            self.bad = None
            return False
        if self.bad is None:
            self.bad = [t, 0]
        self.bad[1] += 1
        if self.bad[1] >= int(self.c["lost_scans"]) and t - self.bad[0] >= float(self.c["lost_s"]):
            sure = core.ekf.pos_std <= float(self.c["sure_std_m"]) and t - core.ekf.last_tag_t <= float(self.c["sure_tag_s"])
            if not sure:
                self.lose(t, f"the scan does not fit the map ({100 * r[0]:.0f} % of it)")
            elif t - self.bad[0] >= float(self.c["contradict_s"]):
                core._wipe_map(f"map started again: it keeps contradicting a position the tags are sure of ({100 * r[0]:.0f} % of the scan fits)")
                self._new_grid(core.grid)
        return False

    def lidar_motion(self, m):
        """The LiDAR odometry's step (robot frame), added up while nothing is commanded. Slowly forgotten: a long standstill is no carrying."""
        if self.lost is not None:
            self.lost["way"].append((m["t"], m["dx"], m["dy"]))
        if self._idle > 0.0:
            k = math.exp(-max(m["t"] - (m["t_prev"] if m["t_prev"] is not None else m["t"]), 0.0) / max(float(self.c["way_forget_s"]), 1.0))
            self._way, self._turned = [k * self._way[0], k * self._way[1]], k * self._turned
            c, s = math.cos(self._turned), math.sin(self._turned)
            self._way[0] += c * m["dx"] - s * m["dy"]
            self._way[1] += s * m["dx"] + c * m["dy"]
            self._turned += m["dth"]

    # ------------------------------------------------------------------ every control step
    def step(self, frame, t, dt):
        """Why the command is to be held at zero, '' = it is not."""
        core = self.core
        if self.find_pending and core.mission.running and core.mission.state == "GOTO" and not frame.manual:
            self.find_pending = False
            core.mission.recovery.find_start(t, again=True)
        if self.back_pending and self.lost is None and core.mission.running and core.mission.state == "GOTO" and not frame.manual:
            why, self.back_pending = self.back_pending, ""
            core.mission.zone.back_to_tags(t, why)
        if core.start_fix is not None or not core.ekf.initialised:
            self._idle_reset()
            return ""
        if self.on:
            self._watch_standstill(frame, t, dt)
        if self.lost is None:
            return ""
        L = self.lost
        if not self._calm(frame, t):                                 # before ANY way out: somebody may hold it
            return f"position lost ({L['why']}): held until it is left in peace for {float(self.c['calm_s']):g} s"
        sol = None
        if L["tags"].together():
            sol = L["tags"].solve(core.hist.pose_at(t))
        if sol is not None and not sol["bad"]:
            self.found(t, sol["x"], sol["y"], sol["yaw"], sol["sigma_m"], sol["sigma_yaw"], f"two tags ({', '.join(map(str, sol['tags']))})")
            return ""
        limit = float(self.c["timeout_s"])
        if not (core.range_src == "lidar" and walls_allowed(core.cfg)):      # no search on the map: standing longer finds nothing
            limit = min(limit, float(self.c["blind_timeout_s"]))
        if t - max(L["t0"], L["felt_t"]) >= limit:                   # (the time it is being carried does not count)
            self._give_up(t)
            return "position not found on the map: looking for the tags again"      # held for this step too: the search takes over in the next
        return f"position lost ({L['why']}): stopped, looking for it"

    def _calm(self, frame, t):
        """Lost: has the rover been left in peace for calm_s? Vibration, turning, a changing tilt, the LiDAR seeing it move, or RC driving = no. What was
        seen until then (tags, places on the map) is thrown away: it was measured on the move."""
        core, L, c = self.core, self.lost, self.c
        felt, m = bool(frame.manual), core.motion
        if core.f["imu"] and m.valid and core.imu.fresh(t):
            tilt = math.degrees(math.hypot(m.roll, m.pitch))
            if L["tilt"] is None:
                L["tilt"] = tilt
            moved = m.shaking or abs(m.wz) > float(c["calm_wz"]) or abs(tilt - L["tilt"]) > float(c["calm_tilt_deg"])
            if moved:
                L["tilt"] = tilt
            felt = felt or moved
            if moved and not frame.manual and t - L["t0"] > float(c["idle_s"]):      # (before that it may be its own braking)
                L["moved"] = True
        L["way"] = [q for q in L["way"] if t - q[0] <= float(c["calm_s"])]
        if math.hypot(sum(q[1] for q in L["way"]), sum(q[2] for q in L["way"])) > float(c["calm_move_m"]):
            felt = True
        if felt:
            L["felt_t"], L["cand"], L["job"] = t, None, None
            if L["tags"].frames:
                L["tags"] = StartFix(core.cfg["markers"], core.cfg)
        return t - max(L["t0"], L["felt_t"]) >= float(c["calm_s"])

    def _watch_standstill(self, frame, t, dt):
        """Motion while nothing is commanded: carried or pushed."""
        core = self.core
        busy = abs(core.v_prev) + abs(core.w_prev) > 1e-3 or frame.manual or getattr(frame.mech, "state", "") == "busy"
        if busy:
            self._idle_reset()
            return
        self._idle += dt
        if self._idle < float(self.c["idle_s"]):
            self._way, self._turned = [0.0, 0.0], 0.0
            return
        if core.f["imu"] and core.motion.valid and core.imu.fresh(t):
            m = core.motion
            tilt = math.degrees(math.hypot(m.roll, m.pitch))
            if self._tilt0 is None:
                self._tilt0 = tilt
            tipped = abs(tilt - self._tilt0) > float(self.c["tilt_deg"])
            if tipped:
                self._lifted, self._tilt0 = True, tilt          # set down on a slope: not "still moving" for ever
            self._shake = min(self._shake + dt, 5.0) if m.shaking else max(self._shake - dt, 0.0)
            if tipped or (m.shaking and self._shake > 0.3) or abs(m.wz) > 0.35:
                self.disturbed_t, self._carried = t, True
        if self.lost is not None:
            return
        fit = self.fit[0] if self.fit is not None else 1.0
        way = math.hypot(*self._way)
        why = ""
        if self._lifted:
            why = "lifted: the tilt changed while nothing was commanded"
        elif self._shake >= float(self.c["carry_shake_s"]):
            why = "carried: it shakes while nothing is commanded"
        elif walls_allowed(core.cfg) and fit < float(self.c["fit_moved"]) and (way > float(self.c["move_m"]) or self._carried):
            why = "moved while nothing was commanded"
        if why:
            self.lose(t, why, moved=True)

    # ------------------------------------------------------------------ lost and found
    def lose(self, t, why, moved=False):
        """Stop, freeze the map, look for the position. moved: there is a sign that somebody lifted or carried it. -> '' or why nothing was done."""
        core = self.core
        if self.lost is not None:
            self.lost["moved"] = self.lost["moved"] or moved
            return "it is already looking for its position"
        if core.start_fix is not None:
            return "it is already looking for the start tags"
        if not core.ekf.initialised:
            return "it has no position yet"
        self.back_pending = ""
        self.lost = dict(t0=t, why=why, moved=moved, felt_t=t, tilt=None, way=[], tags=StartFix(core.cfg["markers"], core.cfg), cand=None, job=None, next=t + 0.3)
        core.pose_found = False
        for i in (0, 1):
            core.ekf.P[i, i] = max(core.ekf.P[i, i], 0.6 ** 2)
        core._stand_at = None
        if core.terrain is not None:
            core.terrain.restart()                       # the floor map's cells since the last fix are in an unknown place
        if core.lanes is not None:
            core.lanes.pending = []
        text = core.live_warn["lost"] = f"position lost: {why}. Stopped, the map is kept; looking for the position on it and for two tags"
        core._event(text, "WARN", "ekf")
        return ""

    def _relocalise(self, t, pts):
        core, L = self.core, self.lost
        job = L["job"]
        if job is not None:
            if "result" not in job:
                return
            L["job"] = None
            self._judge(t, job["result"], pts)
            return
        wz = core.motion.wz if core.motion.valid else 0.0
        if t < L["next"] or t - L["felt_t"] < 0.5 or abs(wz) > 0.2 or len(pts) < 20:      # not while it is still being carried
            return
        L["next"] = t + 0.5
        g = core.grid
        hint = float(core.ekf.x[2]) if core.f["imu"] and core.imu.fresh(t) else None      # the gyro carried the heading along
        args = (g.L.copy(), g.res, (g.ox, g.oy), pts.copy(), hint, math.radians(float(self.c["yaw_span_deg"])))
        job = L["job"] = {}

        def work():
            try:
                job["result"] = global_match(*args)
            except Exception as e:                                      # noqa: BLE001
                job["result"] = None
                core._event(f"search on the whole map failed: {e!r}", "ERROR", "slam")
        if self.sync:
            work()
        else:
            threading.Thread(target=work, daemon=True, name="map-search").start()

    def _judge(self, t, r, pts):
        """Accept only a clear winner inside the arena, seen twice."""
        L = self.lost
        box = arena_rect(self.core.cfg)
        if r is not None and box is not None and not (box[0] <= r["pose"][0] <= box[1] and box[2] <= r["pose"][1] <= box[3]):
            L["cand"] = None                                 # seen 2026-12-29: (3.10, -0.18), outside: no such place, so no winner at all
            self.core._event_once("searchout", f"search on the map: the best place ({r['pose'][0]:.2f}, {r['pose'][1]:.2f}) is outside the arena: not believed",
                                  "INFO", "slam", 5.0)
            return
        fit = None if r is None else self._fit(r["pose"], pts)
        clear = (fit is not None and r["score"] >= float(self.c["found_score"]) and r["score"] - r["second"] >= float(self.c["found_margin"])
                 and fit[0] >= float(self.c["fit_ok"]))
        if not clear:
            L["cand"] = None
            if r is not None:
                self.core._event_once("search", f"search on the map: no clear place (best {r['score']:.2f}, next {r['second']:.2f})", "INFO", "slam", 5.0)
            return
        p, q = r["pose"], L["cand"]
        if t - max(L["t0"], L["felt_t"]) < float(self.c["calm_s"]) or q is None or math.hypot(p[0] - q[0], p[1] - q[1]) > 0.15 or abs(wrap(p[2] - q[2])) > math.radians(10):
            L["cand"] = p
            return
        self.found(t, p[0], p[1], p[2], 0.08, 0.05, f"the map (fits {r['score']:.2f}, next best {r['second']:.2f})")

    def found(self, t, x, y, yaw, sigma, sigma_yaw, how):
        core = self.core
        pre = core.ekf.x[:3].copy()
        core.ekf.init_pose(x, y, yaw, sigma, sigma_yaw, t)
        core.pose_error = PoseError()
        if core.f["imu"] and core.imu.raw is not None:
            core.imu.zero_world(yaw, weight=1.0, t=t)
        core._rock_jump(pre, t)
        core.reset_tracks()
        core.pose_found = True
        core.pose_epoch += 1
        core._offs.clear()
        core._map3d_anchor()
        core._terrain_anchor(None)
        if core.slam is not None:
            core.slam.field = None
        self.lost = None
        self._set_mark()
        self.bad = self.fit = None
        self.adrift = False
        self._idle_reset()
        core.live_warn.pop("lost", None)
        core._event(f"position found again from {how}: ({x:.2f}, {y:.2f}), {math.degrees(yaw):.0f} deg; mapping goes on", "INFO", "ekf")

    def _give_up(self, t):
        """Bad enough: the map goes, the job goes on."""
        core, L = self.core, self.lost
        core._wipe_map(f"map started again: the position was not found on it in {t - L['t0']:.0f} s ({L['why']})")
        self.lost = None
        core.live_warn.pop("lost", None)
        self._new_grid(core.grid)
        self._idle_reset()
        ms = core.mission
        zone = (core.cfg["mission"].get("zones") or {}).get("enabled", False)
        tags = bool(zone and core.cfg.get("markers") and core.f["camera"] and core.f["ekf"] and ms.recovery.enabled)
        if tags and L["moved"]:
            core.forget_pose()                    # looks for the tags; a running mission turns for them (find_start) once it drives
            self.find_pending = True
        elif tags:                                # nobody lifted it: about where it believes to be (lose() has opened the uncertainty). Not a fault:
            core.pose_found = True                # from the far end no tag can be seen
            self.adrift = True
            self.back_pending = "the scan did not fit the map, position only roughly known"
            core._event(f"no sign that the rover was carried: going on from about here (+-{core.ekf.pos_std:.1f} m), looking for the start tags first", "WARN", "ekf")
        else:                                     # nothing that could tell where it is: a new map from about here, and nobody drives on it
            self.adrift = True
            if ms.running:
                ms.fault("position lost, and there are no start tags to find it by: put the rover on the start spot, reset the start pose, then Retry", t)
