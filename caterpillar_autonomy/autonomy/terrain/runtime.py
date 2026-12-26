"""The core's terrain step (V7 INT-01 / INT-02, lead-owned glue): depth frame -> cloud (gravity-aligned) -> LOCAL map (odometry frame,
feeds SAFETY) + GLOBAL elevation map (world frame, feeds PLANNING) -> traversability -> safety points + planner mask.

Invariants (CLAUDE.md): terrain never bypasses the safety supervisor (it only ADDS stop points / a tilt hold reason); the local map
(no world pose) feeds safety, the global map feeds planning; everything is behind terrain.enabled (the core builds this object only
then); every map change bumps its rev (ElevationMap._dirty)."""
import math
import os
import shutil
import threading
import time

import cv2
import numpy as np

from . import terrain_cfg
from ..simspeed import speed_factor
from . import hidden
from .attitude import AttitudeTracker
from .cloud import align_gravity, cloud_for_frame, depth_to_cloud
from .elevation import ElevationMap, LocalMap

LIMIT_DEFAULTS = {
    # Fallback limits used only when traversability.py is not available (the trav agent's DEFAULTS win when it is).
    "max_step_m": 0.08, "max_drop_m": 0.10, "max_slope_deg": 20.0,
}


USE_DEFAULTS = {"planner": True, "safety": True, "speed": False}        # the code's defaults = what `terrain.enabled` always did (+ no speed cap);
                                                                        # robot.yaml profiles.hardware switches all three off (record and show only)


# Fallbacks for keys of the persistent-map / ground-class work, used only when robot.yaml lacks the block (the yaml is the source of the numbers).
EXTRA_DEFAULTS = {
    "use": dict(USE_DEFAULTS),
    "max_std_m": 0.0,
    "anchor": {"max_jump_m": 1.0, "sigma_k": 1.0, "keep_grow_m": 0.1},
    "planner": {"gain": 4.0, "remembered": 1.0},
    # things in the zone where the camera does not see the floor: shown by fewer than `looks` pictures (0.25 s apart) and by none for after_s = forgotten; 0 = off
    "blind": {"looks": 4, "after_s": 3.0, "min_h_m": 0.05},
    "hidden": dict(hidden.DEFAULTS),                       # ground that falls away behind an edge (hidden.py)
    "judge": {"own_process": True, "late_s": 1.0},         # traversability + classes of the whole map in a worker process (judge.py)
    # local (safety) map: a step or hole within what the rocking of the rover / a picture that did not fit the map could fake is not judged as a thing
    "local": {"tilt_doubt_k": 1.0, "tilt_doubt_max_m": 0.03, "tilt_doubt_seam_s": 0.05},
    "speed_factor": {"easy": 1.0, "medium": 0.6, "hard": 0.3, "unknown": 0.7, "min_mps": 0.05},      # the owner's table (robot.yaml wins): share of the top speed
}


def _with_extra_defaults(tc):
    for k, v in EXTRA_DEFAULTS.items():
        if isinstance(v, dict):
            cur = dict(tc.get(k) or {})
            for kk, vv in v.items():
                cur.setdefault(kk, vv)
            tc[k] = cur
        else:
            tc.setdefault(k, v)
    return tc


def _plain(x):
    """Config section as plain dicts / lists (the Cfg class does not travel to another process)."""
    if isinstance(x, dict):
        return {k: _plain(v) for k, v in x.items()}
    return [_plain(v) for v in x] if isinstance(x, (list, tuple)) else x


def _compose_inv(pose, delta):
    """World pose at capture time from the world pose NOW and the robot motion capture->now (expressed at capture)."""
    x, y, th = pose
    dx, dy, dth = delta
    th0 = th - dth
    c, s = math.cos(th0), math.sin(th0)
    return (x - (c * dx - s * dy), y - (s * dx + c * dy), th0)


class TerrainRuntime:
    def __init__(self, cfg, log=None, worker=False):
        """worker: the whole map may be judged in a process of its own (terrain.judge.own_process). Off in simulators and tests, whose runs repeat."""
        self.cfg = cfg
        self.tc = _with_extra_defaults(terrain_cfg(cfg))
        self.log = log or (lambda *a, **k: None)
        self.emap = ElevationMap(cfg)
        self.local = LocalMap(cfg)
        self.att = AttitudeTracker(self.tc.get("attitude"), self.log)      # which roll / pitch belongs to a picture, and may it be believed
        self._pic_t = self._fix_t = -math.inf  # time of the last picture in the map / of the last picture before the last fix
        self.forgotten = 0                     # cells dropped by _forget_blind
        self.trav = self.trav_local = None
        self.limits = dict(LIMIT_DEFAULTS)
        try:                                                   # traversability (trav agent); optional until merged
            from .traversability import Traversability
            self.trav, self.trav_local = Traversability(cfg, log=self.log), Traversability(cfg, log=self.log)
            self.limits = dict(self.trav.limits)
        except Exception as e:                                  # noqa: BLE001
            self.log(f"terrain: traversability not available ({e!r}): simple step / drop limits", "WARN", "terrain")
        self.limits.update(self.tc.get("limits") or {})
        self.risk = float(self.tc.get("risk", 0.3))
        self.last = dict(ms=0.0, att="", cells=0, lethal=0, pts=0)
        self.safety_pts = np.zeros((0, 2))
        self.lethal_world = None
        self._trav_t = -1e9
        self._want_worker = bool(worker) and bool(self.tc["judge"]["own_process"])
        self._worker = None                    # judge.JudgeWorker, started with the first map
        self._epoch, self._job = 0, None       # the map was cleared / moved this often; the job in the worker: (epoch, time of the map, cells seen in this run)
        self._judge_lag = 0.0                  # s from handing over the map to having the classes (last job)
        self.cls_t = None                      # time of the map the classes were made from
        self.n = 0
        self.last_cloud = None
        self.classes = None                    # uint8 (ny, nx) on the elevation grid (classes.classify), None until the first traversability
        self.seen_now = None                   # bool (ny, nx): cells measured in THIS run (not only remembered from a file); same moment as classes
        self.cls_rev = 0                       # bumped when classes (or the map under them) changed: the core re-derives the planner layers
        self._classify = None                  # classes.classify, resolved lazily (tests may set a stand-in)
        self._cls_key = None
        self._layers = (None, None, None)      # (key, hard bool, soft float32) on the elevation grid
        self._drv = self._imp = (None, None)   # (key, answer): drivable / impassable cells of the present classes
        self._dist_total, self._last_odo = 0.0, None
        self.anchor_stats = dict(fixes=0, moved=0, dropped=0)
        self.last_error = ""
        # persistence (like map3d.py): the file is written on a thread from a copy; one previous copy; a bad file is ignored
        self._wlock = threading.Lock()
        self._wthread = None
        self._saved_rev, self._backed_up, self._bak_ok = -1, False, True
        self.saved_wall, self.from_file = None, 0

    def use(self, name):
        """terrain.use.<name> (planner | safety | speed): what the map may DO. Off = it only records (and shows)."""
        u = ((self.cfg.get("terrain") if self.cfg is not None else None) or {}).get("use") or {}     # live: a dashboard switch acts at once
        return bool(u.get(name, USE_DEFAULTS[name]))

    def clear(self, keep_local=False):
        """Forget the terrain memory (global elevation map and the robot-centric local map). Called by the Arena reset: the next
        depth frames rebuild it from scratch, and the cached traversability is recomputed at once.
        keep_local: the local map and the stop points stay (they need no position): a crater at the bumper is out of the camera's view."""
        with self._wlock:                                      # a write in progress finishes first, so it cannot bring the old map back
            self.emap.clear()
        if not keep_local:
            self.local = LocalMap(self.cfg)
            self.safety_pts = np.zeros((0, 2))
        self.lethal_world = None
        self.classes, self._cls_key, self._layers = None, None, (None, None, None)
        self.cls_rev += 1
        self._dist_total, self._last_odo = 0.0, None
        self._map_moved()

    def _map_moved(self):
        """The map changed under a job in the worker (cleared, moved, dropped cells): its answer is not used, the next picture asks again."""
        self._epoch += 1
        self._trav_t = -1e9

    def close(self):
        """Stop the worker process."""
        w, self._worker, self._job, self._want_worker = self._worker, None, None, False
        if w is not None:
            w.close()

    # ------------------------------------------------------------------ per depth frame
    def step(self, fr, frame, core, t):
        t0 = time.perf_counter()
        cloud, att = self._cloud(fr, frame, core, t)
        if att is None:                                         # nothing tells which way is down: write nothing, stop for nothing, say why (attitude.py)
            self.last_cloud, self.safety_pts = None, np.zeros((0, 2))
            self.last = dict(self.last, att="none", pts=0, safety_pts=0, ms=round((time.perf_counter() - t0) * 1e3, 2))
            return self.safety_pts
        if att.other:
            core._event_once("terrain_att", f"terrain: attitude sources disagree by {att.disagree_deg:.1f} deg ({att.src} vs {att.other})",
                             "WARN", "terrain", 10.0)
        self.last_cloud = cloud                                 # the STVL (stvl.py) reuses it instead of building a second one
        odo = core.hist.pose_at(fr.t) if core.hist is not None else None
        if self.use("safety"):                                  # the local map feeds ONLY the safety stop points
            self.local.add(cloud, odo, t=fr.t)
        if self.trusted(core):
            pose_cap = _compose_inv(tuple(float(v) for v in core.ekf.x[:3]), core.hist.delta(fr.t))
            self._pic_t = float(fr.t)
            self.emap.integrate(cloud, pose_cap, float(core.ekf.pos_std), fr.t, dist=self._dist(odo))
            self._forget_blind(self.emap, pose_cap, cloud, fr)
        if self.use("safety"):
            self._forget_blind(self.local.map, odo or self.local.odo, cloud, fr)
        if self.tc["hidden"]["enabled"]:
            limits = (float(self.limits["max_slope_deg"]), float((self.tc.get("route") or {}).get("stop_slope_deg", 22.0)))
            for_route, for_stop = hidden.find(fr, self.cfg["depth"], cloud.att, self.tc["hidden"], limits, float(self.tc["min_range_m"]))
            if self.trusted(core):
                self.emap.add_hidden(*for_route, pose_cap, fr.t)
            if self.use("safety"):
                self.local.map.add_hidden(*for_stop, odo or self.local.odo, fr.t)
        self.n += 1
        self.safety_pts = self._local_lethal(core, t) if self.use("safety") else np.zeros((0, 2))
        period = 1.0 / max(float(self.tc.get("trav_hz", 2.0)), 0.1)
        self.poll(t)
        if self.trav is not None and t - self._trav_t >= period - min(self._judge_lag, 0.5 * period):      # asked for earlier by what the worker takes: not older than without it
            self._judge_global(t)
        self.last = dict(ms=round((time.perf_counter() - t0) * 1e3, 2), att=att.src, cells=int(self.emap.seen.sum()),
                         lethal=int(self.lethal_world.sum()) if self.lethal_world is not None else 0, pts=int(len(cloud.pts)),
                         safety_pts=int(len(self.safety_pts)), rev=self.emap.rev, remembered=int(self.emap.remembered().sum()))
        return self.safety_pts

    # ------------------------------------------------------------------ judging the whole map
    def _judge_global(self, t):
        """Traversability + classes of the whole map: handed to the worker when there is one that is ready, else here and now (always for the first map)."""
        from .classes import classify
        if self._want_worker and self._worker is None:
            self._start_worker()
        w = self._worker
        if w is not None and w.ready and self._classify is classify and self.classes is not None:
            busy = w.busy_s                                         # real seconds ...
            if busy is None:
                e = self.emap
                self._trav_t = t
                self._job = (self._epoch, t, self._seen_now(), e.rev)
                w.submit(_plain(self.trav.cfg_terrain), self.tc, self.risk, e.res, (e.ox, e.oy), {k: getattr(e, k).copy() for k in ("h", "var", "seen", "edge_n")})
                return
            busy *= speed_factor(self.cfg or {})                    # ... in the rover's time (Webots faster than real time)
            late = float(self.tc["judge"]["late_s"])
            if busy < late:
                return                                          # asked again with the next picture
            if self._job[0] == self._epoch or busy > 10.0 * late:       # once per late answer
                self.log(f"terrain: the worker process has needed {busy:.1f} s for the ground classes, judging in the control loop (slower)", "WARN", "terrain")
            self._epoch += 1                                    # its answer comes too late to be used; then it is asked again
            if busy > 10.0 * late:
                self.close()
        self._trav_t, self.cls_t = t, t
        self.trav.update(self.emap.despeckled(), None, self.risk)
        self.lethal_world = self.trav.lethal
        self._update_classes()

    def _start_worker(self):
        try:
            from .judge import JudgeWorker
            self._worker = JudgeWorker()
        except Exception as e:                                  # noqa: BLE001
            self._want_worker = False
            self.log(f"terrain: no worker process ({e!r}), judging the ground in the control loop (slower)", "WARN", "terrain")

    def poll(self, t):
        """Take over a finished answer of the worker (cheap: called every control tick)."""
        if self._job is None or self._worker is None:
            return
        lag = self._worker.busy_s
        try:
            r = self._worker.result()
        except Exception as e:                                  # noqa: BLE001
            self.log(f"terrain: the worker process failed ({e!r}), judging the ground in the control loop (slower)", "WARN", "terrain")
            self.close()
            self._trav_t = -1e9
            return
        if r is None:
            return
        (epoch, t_map, seen_now, rev), self._job = self._job, None
        self._judge_lag = float(lag) * speed_factor(self.cfg or {})
        if epoch != self._epoch:
            return
        self.trav.install(r[0])
        self.lethal_world = self.trav.lethal
        self.classes, self.seen_now, self.cls_t = r[1], seen_now, t_map
        self._mark_hidden()
        self._cls_key = (rev, self.trav.rev)
        self.cls_rev += 1

    def _seen_now(self):
        """What this run has measured itself, from near enough to be sure; the rest (a file, a glimpse from far away) costs, but never closes a way."""
        return self.emap.seen & np.isfinite(self.emap.last_t) & self.emap.close

    # ------------------------------------------------------------------ attitude, floor offset, blind zone
    def _cloud(self, fr, frame, core, t):
        """Depth picture -> (level cloud, attitude) with the attitude of the moment the picture was taken; (None, None) when none can be believed."""
        a, tc = self.att, self.tc
        if not a.c["tracker"]:
            return cloud_for_frame(fr, self.cfg, frame, core)
        a.observe(frame, core)
        mount = self.cfg["depth"]
        odo = core.hist.pose_at(fr.t) if core.hist is not None else None
        a.drive(odo)
        if a.offset.open and a.learn(fr, mount, odo[2] if odo is not None else 0.0, self._level_place(core), t):
            self._forget_run()                                  # it was mapped with the tilted attitude
        c = depth_to_cloud(fr, mount, float(tc["voxel_m"]), (float(tc["min_range_m"]), float(tc["max_range_m"])), int(tc["stride"]))
        att = a.at(fr.t, mount, c, t)
        warn = getattr(core, "live_warn", None)                 # health panel
        if warn is not None:
            if a.problem:
                core._event_once("terrain_attitude", a.problem, "WARN", "terrain", 30.0)
                warn["terrain_attitude"] = a.problem
            else:
                warn.pop("terrain_attitude", None)
        return (None, None) if att is None else (align_gravity(c, att.roll, att.pitch, att.src), att)

    def _level_place(self, core):
        """The rover stands in the start zone and knows that from the tags (the only ground of the arena known to be level)."""
        zm = getattr(core, "zonemap", None)
        if zm is None or not core.pose_found:
            return False                                        # no zones, no tags: the test with two headings decides
        x = core.ekf.x
        return zm.probs(float(x[0]), float(x[1]), float(core.ekf.pos_std)).get("start", 0.0) >= float(self.att.offset.c["start_zone_p"])

    def _forget_run(self):
        """Drop what this run has measured so far (a map from a file stays)."""
        e = self.emap
        mine = e.seen & np.isfinite(e.last_t)
        if mine.any():
            e._vacate(mine)
            e._dirty()
            self._map_moved()
        if not e.seen.any():
            e.z0 = e._z_pose = None
        self.local = LocalMap(self.cfg)

    def _forget_blind(self, m, pose, cloud, fr):
        """Things near the rover that only a few pictures showed and none has shown lately (somebody walked past the bumper): the camera sees the floor
        only from about 1 m on, no ray would ever clear them."""
        c = self.tc["blind"]
        if int(c["looks"]) <= 0:
            return
        down = math.radians(float(self.cfg["depth"].get("pitch_deg", 0.0) or 0.0)) - cloud.att[1] + math.atan2(fr.depth.shape[0] - fr.cy, fr.fy)
        r = float(cloud.origin[0]) + float(cloud.origin[2]) / math.tan(min(max(down, 0.1), 1.5))       # from here on the floor is in the picture
        if m is self.emap:
            m.forget_kept(pose, min(r, 3.0), fr.t - float(self.tc["hidden"]["keep_s"]))
        self.forgotten += m.forget_unconfirmed(pose, min(r, 3.0), int(c["looks"]), float(c["after_s"]), float(c["min_h_m"]), fr.t)

    def hold(self, t):
        """'' or why the rover must stand: the floor map steers it (terrain.use.safety) and cannot be kept up."""
        return self.att.hold(t) if self.use("safety") else ""

    def trusted(self, core):
        """May this frame be written into the (persistent) global map: the pose filter is initialised, a zone mission has FOUND its position
        (before that the rover may stand anywhere), and the position std is within terrain.max_std_m (0 = no limit)."""
        if not core.ekf.initialised or (core.mission.zone.active and not core.pose_found):
            return False
        lim = float(self.tc.get("max_std_m", 0.0))
        return lim <= 0.0 or float(core.ekf.pos_std) <= lim

    def _dist(self, odo):
        """Path length of the odometry frame so far (never goes down); None without odometry."""
        if odo is None:
            return None
        if self._last_odo is not None:
            self._dist_total += math.hypot(odo[0] - self._last_odo[0], odo[1] - self._last_odo[1])
        self._last_odo = (odo[0], odo[1])
        return self._dist_total

    # ------------------------------------------------------------------ pose corrections
    def anchor(self, pre, post, core):
        """A tag / wall / start fix was accepted (pose `pre` before, `post` now): move the cells measured since the previous fix by their share."""
        odo = core.hist.pose_at(float("inf")) if core.hist is not None else None
        a = self.tc.get("anchor") or {}
        dist, e, pts = self._dist(odo) if odo is not None else self._dist_total, self.emap, None
        big = math.hypot(float(post[0]) - float(pre[0]), float(post[1]) - float(pre[1])) > float(a.get("max_jump_m", 1.0))
        if big and self.tc["hidden"]["enabled"] and self.classes is not None and self.classes.shape == e.seen.shape:
            # the just measured cells are dropped, but not what was dangerous in them (medium 2026-12-25: 6131 cells, a crater with them, and the next route led in)
            bad = np.isfinite(e.ds) & np.isin(self.classes, self._class_consts().IMPASSABLE)
            edges = e.hidden(self.tc["hidden"]["looks"]) & (e.hid_t > self._fix_t)
            pts = e.moved_by_fix(bad | edges, pre, post, dist)
            e.hid[edges] = 0
        self._fix_t = self._pic_t
        r = self.emap.anchor(pre, post, dist,
                             float(a.get("max_jump_m", 1.0)), float(a.get("sigma_k", 1.0)),
                             float(a.get("min_move_m", 0.04)), math.radians(float(a.get("min_move_deg", 1.0))))
        st = self.anchor_stats
        st["fixes"] += 1
        st["moved"] += r["moved"]
        st["dropped"] += r["dropped"]
        if self._job is not None and (r["moved"] or r["dropped"]):
            self._map_moved()
        kept = e.keep_marks(pts, float(a.get("keep_grow_m", 0.1)), self._pic_t) if pts is not None and len(pts) else 0
        if r["dropped"]:
            core._event(f"terrain: pose jumped {r['jump']:.2f} m at a fix, {r['dropped']} just-measured cells dropped, dangerous ground kept as {kept} moved cells",
                        "WARN", "terrain")
        return r

    def restart(self):
        """The position is lost (forget_pose) or the rover was carried: the cells measured since the last fix are in an unknown place: drop
        them. The committed map stays."""
        op = np.isfinite(self.emap.ds) & self.emap.seen
        n = int(op.sum())
        if n:
            self.emap._vacate(op)
            self.emap._dirty()
            self.anchor_stats["dropped"] += n
            if self._job is not None:
                self._map_moved()
        self.emap.anchor_dist = None
        self._last_odo = None

    # ------------------------------------------------------------------ ground classes
    def _update_classes(self):
        if self._classify is None:
            try:
                from .classes import classify
                self._classify = classify
            except Exception as e:                              # noqa: BLE001
                self._classify = False
                self.log(f"terrain: ground classes not available ({e!r}): planner / speed use only the lethal cells", "WARN", "terrain")
        if not self._classify or self.trav is None:
            return
        key = (self.emap.rev, self.trav.rev)
        if key == self._cls_key:
            return
        self._cls_key = key
        self.classes = np.asarray(self._classify(self.emap.despeckled(), self.trav, self.tc), np.uint8)
        self.seen_now = self._seen_now()
        self._mark_hidden()
        self.cls_rev += 1

    def _mark_hidden(self):
        """Edges that pictures looked over, on ground nobody has measured: impassable for the route, as evidence of this run."""
        m = self.emap.hidden(self.tc["hidden"]["looks"]) if self.tc["hidden"]["enabled"] else None
        if m is not None and m.any():
            self.classes = np.where(m, np.uint8(self._class_consts().OBSTACLE), self.classes)
            self.seen_now = self.seen_now | m

    def _shown_step(self, c, looks):
        """Cells of the crop `c` at a step that at least `looks` pictures have shown (bool): both sides of it, within 10 cm, in cells with that many looks each.
        The floor beside a thing is OBSTACLE too and has been seen for long, also when the thing itself was somebody walking past (2 pictures): its looks say
        nothing about the thing. A thing `forget_unconfirmed` takes away has fewer looks, so it never left a mark here."""
        ok = c.seen & (c.looks >= looks)
        ker = np.ones((5, 5), np.uint8)
        hi = cv2.dilate(np.where(ok, c.h, np.float32(-1e9)).astype(np.float32), ker)
        lo = cv2.erode(np.where(ok, c.h, np.float32(1e9)).astype(np.float32), ker)
        return ok & (hi - lo > float(self.limits["max_step_m"]))

    def _remember_things(self, things, c, odo, t):
        """Craters and steps of the robot-frame crop `c` into the edge layer of the local map: it goes on when the measured cells are forgotten (local.keep_s)."""
        iy, ix = np.nonzero(things)
        if not len(ix) or odo is None:
            return
        x, y = c.cell_to_world(ix, iy)
        co, si, m = math.cos(odo[2]), math.sin(odo[2]), self.local.map
        jx, jy = m.world_to_cell(odo[0] + co * x - si * y, odo[1] + si * x + co * y)
        k = (jx >= 0) & (jy >= 0) & (jx < m.nx) & (jy < m.ny)
        m.hid[jy[k], jx[k]] = 5
        m.hid_t[jy[k], jx[k]] = float(t)

    def _class_consts(self):
        from . import classes as C
        return C

    def _drivable(self):
        if self.classes is None or self.seen_now is None:
            return None
        key = (self.cls_rev, id(self.classes), id(self.seen_now))
        if self._drv[0] != key:                                 # asked for every tick, new twice a second
            C = self._class_consts()
            self._drv = (key, self.seen_now & np.isin(self.classes, (C.SMOOTH, C.ROUGH, C.HARSH)))
        return self._drv[1]

    def drivable_cells(self):
        """Cells of the floor map measured from near in this run and found drivable (bool, elevation grid), or None before the first classes."""
        return self._drivable()

    def drivable_mask(self, grid):
        """Grid cells whose floor was SEEN in this run and found drivable. There the floor map decides: a 2-D range hit is a slope seen edge-on, and a
        `crater` of the older per-picture detector is the far side of a hill."""
        m = self._drivable()
        return None if m is None else self._to_grid(m, grid)

    def is_drivable(self, x, y):
        m = self._drivable()
        ix, iy = self.emap.world_to_cell(x, y)
        return bool(m is not None and 0 <= ix < self.emap.nx and 0 <= iy < self.emap.ny and m[iy, ix])

    def plain_floor(self, pts):
        """World points (N, 2) -> bool: the cell and its 8 neighbours were measured from near in this run, are drivable, and no picture has shown a step there."""
        m = self._drivable()
        P = np.asarray(pts, float).reshape(-1, 2)
        if m is None or not len(P):
            return np.zeros(len(P), bool)
        key = (self.cls_rev, self.emap.rev)
        if getattr(self, "_plain", (None,))[0] != key:
            good = m & (self.emap.edge_n < 2)
            self._plain = (key, cv2.erode(good.astype(np.uint8), np.ones((3, 3), np.uint8), borderValue=0).astype(bool))
        ix = np.floor((P[:, 0] - self.emap.ox) / self.emap.res).astype(int)
        iy = np.floor((P[:, 1] - self.emap.oy) / self.emap.res).astype(int)
        ok = (ix >= 0) & (iy >= 0) & (ix < self.emap.nx) & (iy < self.emap.ny)
        ok[ok] = self._plain[1][iy[ok], ix[ok]]
        return ok

    def free_behind(self, pose, length_m, width_m, dist_m):
        """True when the strip behind the tail (the body's width + rear_margin_m on each side, dist_m long) was measured in this run and is easy or medium
        ground: at most 3 % of it unknown or hard and nothing impassable in it (2026-12-25: it backed onto the rim of a crater, which counts as hard). The evidence that lets the rover back out of a corner without a rear sensor."""
        if self.classes is None or self.seen_now is None or pose is None:
            return False
        C, res = self._class_consts(), float(self.emap.res)
        width_m = width_m + 2.0 * float(self.tc.get("rear_margin_m", 0.1))
        d = -0.5 * length_m - np.arange(0.0, dist_m + 1e-6, 0.5 * res)
        w = np.linspace(-0.5 * width_m, 0.5 * width_m, max(3, int(width_m / res) + 1))
        D, S = (a.ravel() for a in np.meshgrid(d, w))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        ix = np.floor((pose[0] + c * D - s * S - self.emap.ox) / res).astype(int)
        iy = np.floor((pose[1] + s * D + c * S - self.emap.oy) / res).astype(int)
        if (ix < 0).any() or (iy < 0).any() or (ix >= self.emap.nx).any() or (iy >= self.emap.ny).any():
            return False
        cls = self.classes[iy, ix]
        if np.isin(cls, C.IMPASSABLE).any():
            return False
        return float((self.seen_now[iy, ix] & np.isin(cls, (C.SMOOTH, C.ROUGH))).mean()) >= 0.97

    def suspect(self):
        """Unseen ground that may hide a hole (bool, elevation grid): the route planner counts it as HARSH until it has been looked at."""
        return self._hidden((self.emap.ny, self.emap.nx))

    def _hidden(self, shape):
        """Compact unseen patches that are likely holes (the inside of a crater the camera looks over). The traversability also guesses hidden drops
        across single rows / columns of ground nobody has seen: those thin lines closed every way through (2026-12-24) and are left out."""
        sh = getattr(self.trav, "shadow", None)
        if sh is None or sh.shape != shape or not sh.any():
            return np.zeros(shape, bool)
        import cv2
        return cv2.morphologyEx((sh & ~self.emap.seen).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)).astype(bool)

    def layers(self):
        """(hard bool, soft float32) on the ELEVATION grid, cached per class revision.
        hard: impassable ground (OBSTACLE / CRATER / STEEP, plus today's lethal cells) that was SEEN IN THIS RUN.
        soft (0..1, times terrain.planner.gain in the planner): impassable ground that is only REMEMBERED from a file and not seen again yet:
        a high cost, never a wall (an old rock that is gone must not close the only way for ever). ROUGH / HARSH are NOT costed here: the
        route planner (terrain/fastpath.py) reads `classes` and `seen_now` and weighs them by speed."""
        key = (self.cls_rev, self.emap.rev)
        if self._layers[0] == key:
            return self._layers[1], self._layers[2]
        e = self.emap
        pc = self.tc.get("planner") or {}
        imp = np.zeros((e.ny, e.nx), bool)
        soft = np.zeros((e.ny, e.nx), np.float32)
        if self.classes is not None and self.classes.shape == imp.shape:
            C = self._class_consts()
            k = (self.cls_rev, id(self.classes))
            if self._imp[0] != k:
                self._imp = (k, np.isin(self.classes, C.IMPASSABLE))
            imp = self._imp[1]
        elif self.lethal_world is not None and self.lethal_world.shape == imp.shape:
            imp |= np.asarray(self.lethal_world, bool)
        old = imp & e.remembered()
        hard = imp & ~old
        soft = np.where(old | self._hidden(imp.shape), np.float32(pc.get("remembered", 1.0)), soft).astype(np.float32)     # a guess is never a wall
        self._layers = (key, hard, soft)
        return hard, soft

    def ground_speed(self, pose, length_m, v_max_mps, lane=None):
        """Speed caps from the ground class under and just ahead of / behind the rover: (v_forward, v_backward), each a positive m/s or None.
        The table is terrain.speed_factor (the owner's, shared with the route planner): cap = factor(class) * v_max_mps, not below min_mps;
        easy = SMOOTH, medium = ROUGH, hard = HARSH, unknown = never seen. Impassable classes give no cap (planner / safety deal with them).
        lane: cells driven before without trouble (lanes.py), one grade easier.
        Samples: the rover centre, the bumper and one body length from the centre, along the heading (reverse: behind)."""
        if self.classes is None:
            return None, None
        sf = self.tc["speed_factor"]
        C = self._class_consts()
        fac = {C.SMOOTH: float(sf["easy"]), C.ROUGH: float(sf["medium"]), C.HARSH: float(sf["hard"]), C.UNKNOWN: float(sf["unknown"])}
        e = self.emap
        x, y, yaw = (float(v) for v in pose[:3])
        c, s = math.cos(yaw), math.sin(yaw)
        out = []
        for sign in (1.0, -1.0):
            worst = None
            for d in (0.0, 0.5 * length_m, length_m):
                ix, iy = e.world_to_cell(x + sign * d * c, y + sign * d * s)
                if 0 <= ix < e.nx and 0 <= iy < e.ny:
                    k = int(self.classes[iy, ix])
                    if lane is not None and lane.shape == self.classes.shape and lane[iy, ix]:
                        k = {C.ROUGH: C.SMOOTH, C.UNKNOWN: C.SMOOTH, C.HARSH: C.ROUGH}.get(k, k)
                    f = fac.get(k)
                    if f is not None and f < 1.0 and (worst is None or f < worst):
                        worst = f
            out.append(None if worst is None else max(worst * float(v_max_mps), float(sf["min_mps"])))
        return out[0], out[1]

    # ------------------------------------------------------------------ file
    def snapshot_rev(self):
        return self.emap.rev

    def save(self, path, sig, wait=False):
        """Write the floor map to `path` (npz) on a thread (wait=True: here, for shutdown / rebuild). Copies the arrays in the caller, writes a
        temporary file, os.replace; the file the previous session left is kept once as <name>.prev.npz. Never raises. True when a write started."""
        try:
            e = self.emap
            if not e.seen.any() and not os.path.exists(path):
                return False
            if e.rev == self._saved_rev:
                return False
            if not wait and self._wthread is not None and self._wthread.is_alive():
                return False                                   # the last write still runs: the next autosave takes it
            snap = e.copy()
            self._saved_rev = e.rev
            if wait:
                self._write(path, sig, snap)
            else:
                self._wthread = threading.Thread(target=self._write, args=(path, sig, snap), daemon=True, name="terrain-save")
                self._wthread.start()
            return True
        except Exception as ex:                                # noqa: BLE001
            self.last_error = repr(ex)
            self.log(f"terrain map save failed: {ex!r}", "WARN", "terrain")
            return False

    @staticmethod
    def prev_path(path):
        root, ext = os.path.splitext(path)
        return root + ".prev" + ext

    def _write(self, path, sig, snap):
        tmp = path + ".tmp"
        try:
            with self._wlock:
                os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
                with open(tmp, "wb") as f:                     # a file object: numpy adds no ".npz" to the name
                    snap.save(f, sig)
                if not self._backed_up and self._bak_ok and os.path.exists(path):
                    shutil.copy2(path, self.prev_path(path) + ".tmp")
                    os.replace(self.prev_path(path) + ".tmp", self.prev_path(path))
                self._backed_up = True
                os.replace(tmp, path)
                self.saved_wall = time.time()
                self.last_error = ""
        except Exception as ex:                                # noqa: BLE001
            self.last_error = repr(ex)
            self._saved_rev = -1
            self.log(f"terrain map save failed: {ex!r}", "WARN", "terrain")
            try:
                os.remove(tmp)
            except OSError:
                pass

    def load(self, path, sig):
        """Load the saved floor map (before the rover moves). True when loaded; a corrupt file falls back to the previous copy; a file of another
        arena (size, flips, tag positions) or grid is ignored. Never raises."""
        try:
            with self._wlock:
                ok = self.emap.load(path, sig, self.log)
                self._bak_ok = self.emap.load_why != "corrupt"      # never copy a broken file over a good previous copy
                if not ok and self.emap.load_why == "corrupt" and os.path.exists(self.prev_path(path)):
                    ok = self.emap.load(self.prev_path(path), sig, self.log)
                    if ok:
                        self.log("terrain map: the saved file was unreadable, the previous session's copy is used", "WARN", "terrain")
                if ok:
                    self.from_file = int(self.emap.seen.sum())
                    self._saved_rev = -1
                    self._cls_key, self._layers = None, (None, None, None)
                    self._map_moved()
                    self.cls_rev += 1
                return ok
        except Exception as ex:                                # noqa: BLE001
            self.log(f"terrain map file ignored ({ex!r})", "WARN", "terrain")
            return False

    def _tilt_doubt(self, c, trav, hole):
        """Cells of the robot-frame local map `c` whose step / rise is within what the pictures behind them could have faked, bool (or None = no
        doubt anywhere, also on every surprise: then the judge is the plain one). Two pictures taken while the rover rocked (attitude and picture are
        not from the same instant, 1-2 deg = 2-4 cm per metre) or one that did not fit the map leave a seam of a few cm between neighbouring cells;
        in the camera's blind zone (< 0.9 m) nothing measures those cells again, so the seam stopped the rover on hill crests for 10 s (keep_s).
        The budget of a cell is terrain.local.tilt_doubt_k x (its own error bound + the largest of its neighbours', each at most tilt_doubt_max_m,
        see ElevationMap.terr): a cell is in doubt when its evidence (the largest of step / above / below) is not more than the limit (max_step_m,
        max_drop_m for a hole) + that budget. A steady rover has a budget of 0: nothing changes. A stone / hole well above the limit never is."""
        try:
            loc = self.tc.get("local") or {}
            k = float(loc.get("tilt_doubt_k", 1.0))
            terr = getattr(c, "terr", None)
            if k <= 0.0 or terr is None:
                return None
            terr = np.minimum(np.nan_to_num(np.asarray(terr, np.float32), nan=0.0, posinf=0.0, neginf=0.0), float(loc.get("tilt_doubt_max_m", 0.03)))
            if not (terr > 0.0).any():
                return None
            ker = np.ones((3, 3), np.uint8)
            near = cv2.dilate(terr, ker)
            budget = k * (terr + near)
            ev = np.maximum.reduce([np.nan_to_num(np.asarray(a, np.float32), nan=np.inf) for a in (trav.step, trav.above, trav.below)])
            lim = np.where(hole, float(self.limits["max_drop_m"]), float(self.limits["max_step_m"]))
            # a SEAM: the neighbourhood was measured by different pictures. A stone seen for the first time (all its cells from one picture) is none.
            hi = cv2.dilate(np.where(c.seen, np.asarray(c.last_t, np.float64), -np.inf), ker)
            lo = cv2.erode(np.where(c.seen, np.asarray(c.last_t, np.float64), np.inf), ker)
            with np.errstate(invalid="ignore", over="ignore"):
                seam = (hi - lo) > float(loc.get("tilt_doubt_seam_s", 0.05))          # (inf - inf = nan: False)
            return seam & (budget > 0.0) & (ev <= lim + budget)
        except Exception as ex:                                 # noqa: BLE001   fail safe: no doubt = the plain (stricter) judge
            if not getattr(self, "_doubt_err", ""):
                self.log(f"terrain: tilt doubt failed, plain judge ({ex!r})", "WARN", "terrain")
            self._doubt_err = repr(ex)
            return None

    def _local_lethal(self, core, t):
        """Lethal cells of the robot-frame local map near the robot, as robot-frame points for the safety corridor."""
        half = float(self.tc.get("safety_half_m", 1.5))
        odo = core.hist.pose_at(t) if core.hist is not None else None
        keep = None                                             # craters and steps seen now (judge of the route only)
        c = self.local.crop(odo, half, ("h", "var", "seen", "last_t", "terr", "looks", "hid", "hid_t"))
        if self.trav_local is not None:
            c = c.despeckled()
            by_class = bool((self.tc.get("route") or {}).get("enabled", False) and self._classify)
            self.trav_local.update(c, dict(self.limits, unknown="allowed_near_known"), self.risk, seen_only=by_class)
            if by_class:
                # the same judge as the route planner, on this map of the last seconds alone (no position needed): solid things and holes stop the
                # rover, hard ground only slows it (owner 2026-12-24), a slope stops it from stop_slope_deg. Two judges with two rules stopped the
                # rover on every hill crest the route led over (Webots floor3).
                from . import classes as K
                from .traversability import no_nan
                slope = no_nan(self.trav_local.slope)
                cls = self._classify(c, self.trav_local, self.tc)
                thing = (cls == K.OBSTACLE) | (cls == K.CRATER)
                doubt = self._tilt_doubt(c, self.trav_local, cls == K.CRATER) if (thing & c.seen).any() else None
                if doubt is not None:
                    thing &= ~doubt
                m = c.seen & (thing | (slope > math.radians(float(self.tc["route"]["stop_slope_deg"]))))
                keep = cls == K.CRATER
                looks = int(self.tc["hidden"]["step_looks"])
                if looks > 0:                                 # an edge at the wheels is in the camera's blind zone: forgotten after keep_s, the rover drove over it
                    keep |= (cls == K.OBSTACLE) & self._shown_step(c, looks)
                keep &= c.seen & thing
            else:
                m = self.trav_local.lethal & c.seen
                r = getattr(self.trav_local, "reason", None)
                if r is not None:
                    m = m & (r != 6)                          # 6 = unknown: a PLANNING cost; safety stops only for seen bad ground
                    doubt = self._tilt_doubt(c, self.trav_local, r == 5) if m.any() else None
                    if doubt is not None:
                        m &= ~(doubt & np.isin(r, (3, 5, 7)))        # STEP, DROP, OBSTACLE: the reasons a seam between two pictures can fake
        else:
            h = np.where(c.seen, c.h, 0.0)
            m = c.seen & ((h > float(self.limits["max_step_m"])) | (h < -float(self.limits["max_drop_m"])))
        if self.tc["hidden"]["enabled"]:
            m = m | c.hidden(self.tc["hidden"]["looks"], t, self.tc["hidden"]["keep_s"])
            if keep is not None:
                self._remember_things(keep, c, odo, t)
        iy, ix = np.nonzero(m)
        if len(ix) == 0:
            return np.zeros((0, 2))
        x, y = c.cell_to_world(ix, iy)
        return np.stack([np.asarray(x, float), np.asarray(y, float)], 1)

    def planner_mask(self, grid):
        """Impassable terrain seen in this run (lethal cells + OBSTACLE / CRATER / STEEP) resampled onto the occupancy grid (bool, grid shape) or
        None until the first traversability. Remembered-only ground is a soft cost instead (soft_layer)."""
        if self.lethal_world is None:
            return None
        return self._to_grid(self.layers()[0], grid)

    def soft_layer(self, grid):
        """Remembered-only impassable ground as a 0..1 layer for OccupancyGrid.set_soft (grid shape), or None."""
        if self.lethal_world is None:
            return None
        return self._to_grid(self.layers()[1], grid)

    def walkable_mask(self, grid):
        """Cells the 3D map has SEEN and judged traversable (known, not lethal, not 'unknown' reason): gentle hills, slopes below
        max_slope_deg. A 2D range reading in such a cell is a slope seen edge-on (phantom wall), not an obstacle. None until known."""
        tr = self.trav
        if tr is None or self.lethal_world is None or getattr(tr, "known", None) is None:
            return None
        ok = np.asarray(tr.known, bool) & ~np.asarray(self.lethal_world, bool)
        r = getattr(tr, "reason", None)
        if r is not None:
            ok &= (np.asarray(r) != 6)
        return self._to_grid(ok, grid)

    def _to_grid(self, L, grid):
        if L is None:
            return None
        e = self.emap
        if (e.nx, e.ny, round(e.res, 6), round(e.ox, 6), round(e.oy, 6)) == (grid.nx, grid.ny, round(grid.res, 6), round(grid.ox, 6), round(grid.oy, 6)):
            return np.array(L)
        iy, ix = np.mgrid[0:grid.ny, 0:grid.nx]
        wx, wy = grid.ox + (ix + 0.5) * grid.res, grid.oy + (iy + 0.5) * grid.res
        ex = np.floor((wx - e.ox) / e.res).astype(int)
        ey = np.floor((wy - e.oy) / e.res).astype(int)
        ok = (ex >= 0) & (ex < e.nx) & (ey >= 0) & (ey < e.ny)
        L = np.asarray(L)
        out = np.zeros((grid.ny, grid.nx), L.dtype)
        out[ok] = L[ey[ok], ex[ok]]
        return out

    def status(self):
        return dict(self.last, attitude=self.att.status(), forgotten=self.forgotten, classes_t=self.cls_t, worker=self._worker is not None and self._worker.ready, worker_ms=round(self._judge_lag * 1e3, 1), limits=self.limits, risk=self.risk, anchors=dict(self.anchor_stats), from_file=self.from_file,
                    saved_wall=self.saved_wall, save_error=self.last_error, classes=self.classes is not None,
                    use={k: self.use(k) for k in USE_DEFAULTS})
