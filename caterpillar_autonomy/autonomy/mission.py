"""Mission state machine.  Deliberately small (review item: do not build 120 states).

tour  : visit each tag in `mission.tour`, stop at its standoff, pause, next.   (default below stage 6)
cycle : per cycle  goto excavation tag -> excavate -> goto dump tag -> dump.   (default at stage 6)
Excavate = ARM_DOWN, advance, ARM_UP, retreat (retrace); zone mission with zones.dig.method spot: one EXCAVATE command, standing still.  Dump = DUMP.  Mechanism steps are skipped when the
mechanism stage is off.
"""
import copy
import math

from . import navigator as nv
from .recovery import Recovery
from .types import DriveCommand
from .zone_run import ZoneRun, berm_sides, corner_xy, dig_xy, home_xy, side_waypoints

STEP_KINDS = ("goto", "excavate", "dump", "pause", "goto_waypoint", "follow_route")
STEP_FIELDS = {          # kind -> (field, type, lo, hi): the editable fields of a plan step (dashboard Behaviour tab)
    "goto": [("target", "target", None, None), ("distance_m", float, 0.0, 6.0), ("lateral_m", float, -3.0, 3.0), ("pause_s", float, 0.0, 600.0),
             ("timeout_s", float, 0.0, 3600.0)],
    "excavate": [("target", "target", None, None), ("advance_m", float, 0.0, 1.5), ("retreat", bool, None, None), ("speed_mps", float, 0.02, 0.3),
                 ("settle_s", float, 0.0, 600.0)],
    "dump": [("target", "target", None, None), ("settle_s", float, 0.0, 600.0)],
    "pause": [("pause_s", float, 0.0, 600.0)],
    "goto_waypoint": [("target", "target", None, None), ("pause_s", float, 0.0, 600.0), ("timeout_s", float, 0.0, 3600.0)],     # target w:<name>
    "follow_route": [("target", "target", None, None), ("pause_s", float, 0.0, 600.0), ("timeout_s", float, 0.0, 3600.0)],        # target r:<name>
}
MAX_PLAN_STEPS = 100


def apply_profile(cfg):
    """Lay the chosen mission.profiles block (profiles.use) over cfg["mission"], in place; doing it twice changes nothing. Returns an error text or ""."""
    pr = cfg["mission"].get("profiles") or {}
    name = pr.get("use")
    if not name:
        return ""
    if name == "use" or not isinstance(pr.get(name), dict):
        return f"unknown mission profile {name!r} (mission.profiles has: {', '.join(sorted(k for k in pr if k != 'use'))})"

    def lay(dst, src):
        for k, v in src.items():
            if isinstance(v, dict) and isinstance(dst.get(k), dict):
                lay(dst[k], v)
            else:
                dst[k] = copy.deepcopy(v)
    lay(cfg["mission"], pr[name])
    return ""


def default_plan(cfg, mode=None, mech_on=None):
    """The plan the mission builds when `mission.plan` is not set (same as the old implicit plan), as a list of step dicts."""
    mc = cfg["mission"]
    if mech_on is None:
        mech_on = bool(cfg["features"]["mechanism"])
    mode = mode or mc.get("mode", "auto")
    zones_on = bool((mc.get("zones") or {}).get("enabled"))
    if mode == "auto":
        mode = "cycle" if (mech_on or zones_on) else "tour"      # a zone mission is never silently replaced by the tag tour
    if mode == "tour":
        return [dict(kind="goto", target=i) for i in mc["tour"]]
    if zones_on:
        return zone_plan(cfg, mc["cycles_total"], mech_on)       # without a mechanism too: the driving is the same
    n = mc["cycles_total"] if mech_on else 1
    r = mc["roles"]       # each role: a tag id, or "p:<task point>" (see config/arena.yaml tasks / Setup tab)
    rl = r.get("relocalize")   # 2026 rules (no tags at the far zones): a spot that sees the start-zone tags, visited first and after each dump
    out = [dict(kind="goto", target=rl)] if rl not in (None, "") else []
    for _ in range(n):
        out += [dict(kind="goto", target=r["excavation"]), dict(kind="excavate", target=r["excavation"]),
                dict(kind="goto", target=r["dump"]), dict(kind="dump", target=r["dump"])]
        if rl not in (None, ""):
            out.append(dict(kind="goto", target=rl))
    return out


def dig_offset(zc, n):
    """Sideways shift (m) of the dig spot in cycle n (0-based): 0, +s, -s, +2s, -2s ... clamped to +-dig_shift_max_m."""
    s = float(zc.get("dig_shift_m", 0.0))
    k = (n + 1) // 2
    return max(-float(zc["dig_shift_max_m"]), min(float(zc["dig_shift_max_m"]), (k if n % 2 else -k) * s))


def zone_waypoints(cfg, cycles):
    """{name: waypoint} for the zone mission: z_dig_<n> (cycle n) and z_dump, from the start-relative offsets in mission.zones.
    The dig spot shifts sideways (perpendicular to the start -> excavation line) each cycle."""
    zc = cfg["mission"]["zones"]
    sx, sy = float(cfg["start_pose"]["x"]), float(cfg["start_pose"]["y"])
    ex, ey = dig_xy(cfg)
    fx, fy = home_xy(cfg) if zc.get("dig_point") else (sx, sy)
    d = math.hypot(ex - fx, ey - fy) or 1.0
    px, py = -(ey - fy) / d, (ex - fx) / d            # unit vector, left of the travel direction
    wps = {}
    for n in range(max(1, int(cycles))):
        o = dig_offset(zc, n)
        wps[f"z_dig_{n}"] = dict(x=ex + px * o, y=ey + py * o, yaw=None, tol_m=max(0.05, float(zc["excavation"]["tol_m"])), pass_through=False)
        # tol_m is what the rules accept; arrive_m is where the rover stops driving, so the pose error still fits inside tol_m
        wps[f"z_dig_{n}"].update(cx=ex, cy=ey)            # the given point: ZoneRun places the random dig spots around it
        wps[f"z_dig_{n}"]["arrive_m"] = min(wps[f"z_dig_{n}"]["tol_m"], float(zc.get("dig_arrive_m", 0.20)))
    # dump_point (from the start corner, like dig_point: it follows the layout flips) wins over the offset from the start pose, which does not
    dx, dy = corner_xy(cfg, zc["dump_point"]["x_m"], zc["dump_point"]["y_m"]) if zc.get("dump_point") else (sx + float(zc["dump"]["x_m"]), sy + float(zc["dump"]["y_m"]))
    wps["z_dump"] = dict(x=dx, y=dy, yaw=None,
                         tol_m=max(0.05, float(zc["dump"]["tol_m"])), pass_through=False)
    wps["z_dump"]["arrive_m"] = min(wps["z_dump"]["tol_m"], float(zc.get("dump_arrive_m", 0.15)))
    if (zc.get("berm") or {}).get("enabled"):
        wps.update(side_waypoints(berm_sides(cfg)[0]))       # a pose in front of the berm target instead of the point
    return wps


def zone_plan(cfg, cycles, mech_on=True):
    """Cycle plan from the zone offsets: go to the dig spot, excavate, go to the dump point, dump (no tag needed)."""
    wps = zone_waypoints(cfg, cycles)
    berm = bool((cfg["mission"]["zones"].get("berm") or {}).get("enabled"))
    cfg.setdefault("waypoints", {}).update(wps)       # replaces earlier generated values (the start pose may have changed)
    out = []
    for n in range(max(1, int(cycles))):
        out += [dict(kind="goto_waypoint", target=f"w:z_dig_{n}", cycle=n, phase="dig"), dict(kind="excavate", cycle=n, phase="dig")]
        out += [dict(kind="goto_waypoint", target="w:z_dump_in", cycle=n, phase="dump", runup=True)] if berm else []
        out += [dict(kind="goto_waypoint", target="w:z_dump", cycle=n, phase="dump"), dict(kind="dump", cycle=n, phase="dump")]
    return out


def target_xy(cfg, tid):
    """Internal-frame point a goto ends at: the stand-off of a tag, or a task point p:<name>. None if unknown."""
    tid = _tid(tid)
    if isinstance(tid, str) and tid.startswith("p:"):
        p = (cfg.get("tasks") or {}).get(tid[2:])
        return None if p is None else (float(p["x"]), float(p["y"]))
    m = (cfg.get("markers") or {}).get(tid)
    if m is None:
        return None
    off = (cfg["mission"].get("offsets") or {}).get(tid) or {"distance_m": 1.0}
    return nv.TargetTracker.standoff((m["x"], m["y"]), m["normal_yaw"], off)


def role_problems(cfg):
    """Mission roles that point at the wrong part of the arena (2026 rules: the old roles excavation = tag 2 / dump = tag 1 would now
    'excavate' and 'dump' in the start zone, where the tags are). Advisory: shown on the health panel and logged at start."""
    from .zones import ZoneMap
    rs = ZoneMap(cfg).rects()
    out = []
    if not rs:
        return out

    def inside(key, xy):
        r = rs.get(key)
        return r is not None and r[1] <= xy[0] <= r[2] and r[3] <= xy[1] <= r[4]

    roles = cfg["mission"].get("roles") or {}
    for role, zone, want in (("excavation", "excavation", True), ("dump", "start", False)):
        v = roles.get(role)
        xy = target_xy(cfg, v) if v not in (None, "") else None
        if xy is None or zone not in rs:
            continue
        if inside(zone, xy) != want:
            where = "outside the excavation zone" if want else "in the start zone"
            out.append(f"mission role {role} = {v} ends at ({xy[0]:.1f}, {xy[1]:.1f}), {where}: check mission.roles for this arena "
                       f"({cfg.get('world', {}).get('arena_file', 'config/arena.yaml')})")
    return out


def plan_tuples(plan):
    """Old tuple form [(kind, target)] of a plan (kept for tests / comparisons); pause steps have no old equivalent."""
    return [(s["kind"], s.get("target")) for s in plan if s["kind"] != "pause"]


def _tid(v):
    if isinstance(v, str):
        v = v.strip()
        if v.startswith(("p:", "w:", "r:")):
            return v
        try:
            return int(v)
        except ValueError:
            return v
    return int(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else v


def validate_plan(cfg, plan):
    """Check a list of step dicts. Returns a list of dict(index, field, msg); empty = the plan can run."""
    errs = []
    if not isinstance(plan, list) or not plan:
        return [dict(index=-1, field="", msg="the plan is empty: add at least one step")]
    if len(plan) > MAX_PLAN_STEPS:
        errs.append(dict(index=-1, field="", msg=f"too many steps ({len(plan)} > {MAX_PLAN_STEPS})"))
    for i, st in enumerate(plan):
        if not isinstance(st, dict):
            errs.append(dict(index=i, field="", msg="step is not an object"))
            continue
        k = st.get("kind")
        if k not in STEP_KINDS:
            errs.append(dict(index=i, field="kind", msg=f"unknown step kind {k!r} (use {', '.join(STEP_KINDS)})"))
            continue
        for name, typ, lo, hi in STEP_FIELDS[k]:
            if name not in st or st[name] is None:
                if name == "target" and k in ("goto", "goto_waypoint", "follow_route"):
                    errs.append(dict(index=i, field="target", msg="a go-to step needs a target (tag id or p:<task point>)"))
                continue
            v = st[name]
            if typ == "target" and k in ("goto_waypoint", "follow_route"):
                t = _tid(v)
                pre = "w:" if k == "goto_waypoint" else "r:"
                table = cfg.get("waypoints", {}) if k == "goto_waypoint" else cfg.get("routes", {})
                if not (isinstance(t, str) and t.startswith(pre)):
                    errs.append(dict(index=i, field=name, msg=f"a {k} step needs a target like {pre}<name>"))
                elif t[2:] not in table:
                    errs.append(dict(index=i, field=name, msg=f"unknown {'waypoint' if pre == 'w:' else 'route'} {t[2:]!r} (known: {sorted(table)}); define it in the Setup tab"))
                elif k == "follow_route" and not table[t[2:]]:
                    errs.append(dict(index=i, field=name, msg=f"route {t[2:]!r} has no waypoints"))
                elif k == "follow_route" and any(w not in cfg.get("waypoints", {}) for w in table[t[2:]]):
                    errs.append(dict(index=i, field=name, msg=f"route {t[2:]!r} uses a waypoint that no longer exists"))
                if not cfg["features"]["ekf"]:
                    errs.append(dict(index=i, field=name, msg="waypoints need the pose filter (stage >= 4)"))
            elif typ == "target":
                t = _tid(v)
                if isinstance(t, str):
                    if not t.startswith("p:"):
                        errs.append(dict(index=i, field=name, msg=f"target {v!r} is neither a tag id nor p:<task point>"))
                    elif k == "goto" and t[2:] not in cfg.get("tasks", {}):
                        errs.append(dict(index=i, field=name, msg=f"unknown task point {t} (define it in the Setup tab)"))
                    elif k == "goto" and not cfg["features"]["ekf"]:
                        errs.append(dict(index=i, field=name, msg="map-point targets need the pose filter (stage >= 4)"))
                elif isinstance(t, int):
                    if k == "goto" and t not in cfg["markers"]:
                        errs.append(dict(index=i, field=name, msg=f"unknown tag {t} (tags in the map: {sorted(cfg['markers'])})"))
                else:
                    errs.append(dict(index=i, field=name, msg=f"bad target {v!r}"))
            elif typ is bool:
                if not isinstance(v, bool):
                    errs.append(dict(index=i, field=name, msg=f"{name} must be true or false"))
            else:
                try:
                    x = float(v)
                except (TypeError, ValueError):
                    errs.append(dict(index=i, field=name, msg=f"{name} must be a number"))
                    continue
                if not (x == x) or x < lo or x > hi:
                    errs.append(dict(index=i, field=name, msg=f"{name} = {x:g} is outside {lo:g} .. {hi:g}"))
    return errs


def normalize_plan(plan):
    """Deep copy with targets turned into int / 'p:name'."""
    out = []
    for st in plan:
        d = copy.deepcopy(dict(st))
        if d.get("target") is not None:
            d["target"] = _tid(d["target"])
        out.append(d)
    return out

STOPPED, GOTO, PAUSE, ARM_DOWN, ADVANCE, ARM_UP, RETREAT, SETTLE, DUMP, DONE, FAULT, MANUAL, RECOVER_ARM = (
    "STOPPED", "GOTO", "PAUSE", "EXC_ARM_DOWN", "EXC_ADVANCE", "EXC_ARM_UP", "EXC_RETREAT", "SETTLE", "DUMP",
    "DONE", "FAULT", "MANUAL", "RECOVER_ARM")
RECOVER = "RECOVER"            # competition mode: a recovery maneuver (recovery.py) is running instead of a fault


def dump_jerk(j, since_s):
    """Speed now (m/s) of the short back-and-forth that shakes the sand out while the gate is open (mission.dump.jerk; owner 2027-01-01).
    `count` times back then forward, leg_s each way, so the rover ends where it stood. 0 = stand. UNVERIFIED."""
    j = j or {}
    leg = float(j.get("leg_s", 0.4))
    s = since_s - float(j.get("start_s", 3.0))
    if not j.get("enabled") or leg <= 0.0 or not 0.0 <= s < 2.0 * leg * int(j.get("count", 2)):
        return 0.0
    return float(j.get("speed_mps", 0.1)) * (-1.0 if s % (2.0 * leg) < leg else 1.0)


class Mission:
    def __init__(self, cfg, nav):
        self.cfg, self.nav = cfg, nav
        self.log = lambda *a, **k: None
        self.plan_error = ""
        self.profile_error = apply_profile(cfg)
        mc = cfg["mission"]
        self.mech_on = bool(cfg["features"]["mechanism"])
        mode = mc.get("mode", "auto")
        zones_on = bool((mc.get("zones") or {}).get("enabled"))
        self.mode = ("cycle" if self.mech_on or zones_on else "tour") if mode == "auto" else mode
        self.plan = self._build_plan()
        self.idx = 0
        self.state = STOPPED
        self.reason = ""
        self.running = False
        self.t_state = 0.0
        self.seq = 0
        self._mech_pending, self._arm_ended = None, False
        self.hw = cfg.get("profile") == "hardware"
        self.arm_out = self.mech_on and self.hw      # an arm action was sent and nothing says that the arm is up again (real arm: unknown after a program start)
        self._arm_was = False
        self.arm_locked = False      # the arm board was reconnected in this run: fold, then no dig and no dump until the next start()
        self._link_gen, self._rejoin_ok, self._folded_t = None, False, None
        self._mech_sent, self._mech_busy = 0.0, False
        self.mech_resend_s = float(mc.get("mech_resend_s", 2.0))
        self._dist = 0.0
        self._was_manual = False
        self.cycle = 0
        self.route = None            # follow_route in progress: dict(name, wps, i)
        self.plan_once = None        # 'Drive route now': a one-step plan used by the next start() only
        self.step_t0 = 0.0
        self.tl = None               # transition timeline (timeline.Timeline), set by the core
        self.log = lambda *a, **k: None
        self.arm = None              # 4-DOF arm excavation machine (autonomy/arm/excavate.py), only with arm.enabled and the mechanism stage
        self._arm_task = None        # name of the arm task in progress (dig | dump | stow)
        self._arm_t0 = 0.0
        if self.mech_on and (cfg.get("arm") or {}).get("enabled"):
            from .arm.excavate import Excavator
            self.arm = Excavator(cfg)
        self.deferred = []           # skipped step groups, tried once more at the end of the plan (recovery)
        self._retried = set()        # ids of the step dicts that come from `deferred`
        self.recovery = Recovery(cfg, self)
        nav.ladder_env = self.recovery.ladder_env
        self.zone = ZoneRun(self)    # time limits and the return to dump of the zone mission (zone_run.py); idle for every other plan

    GOTO, RECOVER = GOTO, RECOVER      # state names for recovery.py

    # -------------------------------------------------------------- plan
    def _build_plan(self):
        """mission.plan (the edited plan) when set and valid, else the generated one (tour / cycle). A list of step dicts."""
        custom = self.cfg["mission"].get("plan")
        if custom:
            errs = validate_plan(self.cfg, custom)
            if not errs:
                return normalize_plan(custom)
            self.plan_error = "; ".join((f"step {e['index'] + 1}: " if e["index"] >= 0 else "") + e["msg"] for e in errs)
            self.log(f"mission.plan ignored (invalid): {self.plan_error}; using the generated plan", "WARN", "mission")
        return default_plan(self.cfg, self.mode, self.mech_on)

    def reload_plan(self):
        """Take a changed mission.plan / tour / roles; refused while the mission runs."""
        if self.running:
            return False
        self.plan_error = ""
        self.plan = self._build_plan()
        self.idx = 0
        return True

    def role_of(self, tid):
        for role, v in self.cfg["mission"]["roles"].items():
            if _tid(v) == tid:
                return {"excavation": "excavation zone", "dump": "dump zone", "start": "start zone"}.get(role, role)
        return None

    def target_text(self, tid):
        if isinstance(tid, str):
            return {"w": "waypoint ", "r": "route "}.get(tid[:1], "point ") + tid[2:]
        r = self.role_of(tid)
        return f"tag {tid}" + (f" ({r})" if r else "")

    def step_text(self, i=None):
        i = self.idx if i is None else i
        if not (0 <= i < len(self.plan)):
            return ""
        st = self.plan[i]
        k = st["kind"]
        if k == "goto":
            return f"go to {self.target_text(st['target'])}"
        if k == "pause":
            return f"pause {st.get('pause_s', 0):g} s"
        if k == "goto_waypoint":
            return f"go to waypoint {str(st['target'])[2:]}"
        if k == "follow_route":
            return f"follow route {str(st['target'])[2:]}"
        return f"{k} at {self.target_text(st['target'])}" if st.get("target") is not None else k

    def opt(self, name, default):
        """A per-step override (mission.plan) or the global setting."""
        if 0 <= self.idx < len(self.plan):
            v = self.plan[self.idx].get(name)
            if v is not None:
                return v
        return default

    # -------------------------------------------------------------- user control
    def start(self, t):
        if self.state in (STOPPED, DONE, FAULT):
            self.idx, self.cycle, self.reason = 0, 0, ""
            self.arm_locked, self._link_gen, self._rejoin_ok = False, None, False
            self.route = None
            self._arm_task = self._mech_pending = None           # an old DONE must not count for a new command
            self.recovery.reset_run()
            self.deferred, self._retried = [], set()
            self.zone.reset()
            self.plan, self.plan_once = (self.plan_once, None) if self.plan_once else (self._build_plan(), None)
            self.plan = list(self.plan)
            self.running = True
            if self.profile_error:
                return self.fault(self.profile_error, t)
            self._scanned = False                # the first tag step of this run starts with a full look-around (search.scan_first)
            self._enter_step(t, "Start")
            if self.running and self.mech_on and self.arm_out:   # stopped in the middle of a scoop: never drive with the arm in the sand
                self._scanned = False                            # (the step begins again after this)
                self._set(RECOVER_ARM, t, "Start: the arm may still be down: raising the arm first")

    def stop(self):
        self.running = False
        self.recovery.cancel()
        self.reason = "stopped by operator"
        self._to(STOPPED, "stopped by the operator")

    def retry(self, t):
        if self.state in (FAULT,) or self.nav.mode in (nv.NOT_FOUND, nv.NO_PATH):
            self.reason = ""
            self.running = True
            self.nav.retry()
            self._link_gen, self._rejoin_ok = None, False      # the run had ended: a reconnect since then needs confirm_home
            self.step_t0 = t                     # a fresh time budget, or a step time-out faults again at once
            if self.state == FAULT and self.mech_on and self.arm_out:
                self._mech_pending = self._arm_task = None
                return self._set(RECOVER_ARM, t, "Retry: the arm may still be down: raising the arm first")
            self._set(GOTO, t, f"Retry: searching / approaching again ({self.step_text()})")

    def fault(self, why, t, kind=None):
        """kind: the fault class (recovery.KINDS). In competition mode a recovery ladder may take over instead; no kind = always a fault."""
        if kind is None and why.startswith("core exception:"):
            kind = "exception"               # competition mode: held, and on again when the core runs (recovery.py)
        if self.zone.on_fault(why, t, kind):
            return
        if kind and self.recovery.engage(kind, why, t):
            return
        self.recovery.cancel()
        self.reason, self.running = why, False
        self._to(FAULT, why)

    # -------------------------------------------------------------- recovery (competition mode)
    def enter_recover(self, t, why):
        self._set(RECOVER, t, "recovery: " + why)

    def skip_target(self, t, why):
        """Give up on this target for now (never for a "jam"): skip its step and the mechanism steps that depend on it, come back at the end of the plan (once)."""
        self.recovery.cancel()
        if why.startswith("jam "):           # a jam (recovery kind "jam", Mission.fault(..., kind="jam")) never gives the target up: the same step again
            self.recovery._note(f"{self.step_text()}: {why}; the same target again", "WARN")
            return self._enter_step(t, "jam: same target again")
        if self.zone.on_skip(t, why):
            return
        i, j = self.idx, self.idx + 1
        grp = [self.plan[i]]
        while j < len(self.plan) and self.plan[j]["kind"] in ("excavate", "dump"):
            grp.append(self.plan[j])
            j += 1
        if id(self.plan[i]) in self._retried:
            more = j < len(self.plan) or bool(self.deferred)
            if more and self.cfg["autonomy"].get("give_up_target", False):
                self.recovery._note(f"giving up {self.step_text(i)} for good ({why}); carrying on with the rest of the plan", "ERROR")
                self.idx = j - 1
                return self._next(t, "target given up")
            # owner directive 2026-12-16: never give up; a failing target goes to the back of the queue again
            self.deferred.append([dict(g) for g in grp])
            self.recovery._note(f"{self.step_text(i)} failed again ({why}); queued again, the rest of the plan goes first", "WARN")
            self.idx = j - 1
            return self._next(t, "target re-queued")
        self.deferred.append([dict(g) for g in grp])
        self.recovery._note(f"skipping {self.step_text(i)} for now ({why}); it comes back at the end of the plan", "WARN")
        self.idx = j - 1
        self._next(t, "target skipped")

    def _recovery_end(self, res, t):
        rec = self.recovery
        if res.startswith("fault:"):
            rec.cancel()
            self.reason, self.running = res[6:] or rec.why, False
            return self._to(FAULT, self.reason)
        if res == "escalate":
            kind, why = rec.kind, rec.why
            rec.gen = None
            if rec.engage(kind, why, t):
                return
            rec.cancel()
            self.reason, self.running = why, False
            return self._to(FAULT, why)
        was = rec.resume_state
        rec.cancel()
        if was == GOTO:
            if not rec.nav_begun and self.nav.mode not in (nv.IDLE,):
                self.nav.retry()
            self.step_t0 = t
            self._set(GOTO, t, "recovery done: approaching again")
        elif self.mech_on:
            self._mech_pending = None
            self._set(RECOVER_ARM, t, "recovery done: raising the arm first")
        else:
            self._resume_step(t, "recovery done")

    # -------------------------------------------------------------- internals
    def _to(self, state, why="", force=False):
        """Change the mission state and record it in the timeline (force: also when the state stays the same, a new step began)."""
        old, self.state = self.state, state
        if self.tl is not None and (force or old != state):
            self.tl.add("mission", old, state, why or "(change not annotated in mission.py)", step=self.idx)

    def _set(self, state, t, why=""):
        self.t_state, self._dist = t, 0.0
        self._arm_ended = False              # the mechanism answered DONE in this state (ZoneRun.arm_min_s may keep the rover standing longer)
        self._folded_t = None
        self._to(state, why, force=True)

    def _enter_step(self, t, why=""):
        why = (why + ": ") if why else ""
        if self.idx >= len(self.plan) and self.deferred:
            for grp in self.deferred:
                self.plan.extend(grp)
                self._retried.update(id(g) for g in grp)
            self.log(f"recovery: coming back to {sum(len(g) for g in self.deferred)} skipped step(s)", "WARN", "recovery")
            self.deferred = []
        if self.idx >= len(self.plan):
            if self.mode == "tour" and self.cfg["mission"]["tour_loop"]:
                self.idx = 0
            else:
                self.running = False
                if self.zone.clock["enabled"] and self.zone.summary:
                    self.zone.report(t)
                self._to(DONE, why + "every step of the plan is done", force=True)
                return
        self.recovery.new_step()
        if self.zone.on_step(t):             # may put a "pass the start tags" step in front of the dump leg; True = no time left, the run is over
            return
        step = self.plan[self.idx]
        kind, tid = step["kind"], step.get("target")
        why += f"step {self.idx + 1}/{len(self.plan)}: {self.step_text()}"
        if self.arm_locked and kind in ("excavate", "dump"):
            self.log(f"mission {why}: SKIPPED, the arm stays folded after the arm board reconnect", "WARN", "mission")
            return self._next(t, f"{kind} skipped (arm folded)")
        if kind == "goto":
            if isinstance(tid, str) and tid.startswith("p:"):
                task = self.cfg["tasks"].get(tid[2:])
                if task is None:
                    return self.fault(f"unknown task point {tid} (define it in the Setup tab)", t)
                if not self.cfg["features"]["ekf"]:
                    return self.fault("map-point targets need stage >= 4 (pose filter)", t)
                try:                                         # a hand-written task without x / y / yaw must not crash the start (fuzz)
                    pt = (float(task["x"]), float(task["y"]), None if task.get("yaw") is None else float(task["yaw"]))
                except (KeyError, TypeError, ValueError):
                    return self.fault(f"task point {tid} is malformed (needs x, y and optionally yaw): {task!r}"[:200], t)
                self.nav.begin(tid, {"distance_m": 0.0}, point=pt)
            else:
                off = dict(self.cfg["mission"]["offsets"].get(int(tid), {"distance_m": 1.0, "lateral_m": 0.0}))
                if step.get("distance_m") is not None:
                    off["distance_m"] = float(step["distance_m"])
                if step.get("lateral_m") is not None:
                    off["lateral_m"] = float(step["lateral_m"])
                scan = bool(self.cfg["search"].get("scan_first", False)) and not getattr(self, "_scanned", False)
                self._scanned = True                 # only the FIRST tag step: later ones use what that look-around remembered
                self.nav.begin(int(tid), off, scan_first=scan)
            self.log(f"mission step {self.idx + 1}/{len(self.plan)}: go to {tid}", "INFO", "mission")
            self.step_t0 = t
            self._set(GOTO, t, why)
        elif kind == "excavate":
            self._set(ARM_DOWN, t, why)
        elif kind == "dump":
            self._set(DUMP, t, why)
        elif kind == "pause":
            self._set(PAUSE, t, why)
        elif kind == "goto_waypoint":
            self.route = None
            self._begin_wp(str(tid)[2:], t, f"mission step {self.idx + 1}/{len(self.plan)}: go to waypoint {str(tid)[2:]}")
        elif kind == "follow_route":
            names = list(self.cfg.get("routes", {}).get(str(tid)[2:], []))
            if not names or not self.cfg["features"]["ekf"]:
                return self.fault(f"route {str(tid)[2:]!r}: unknown, empty, or no pose filter (stage >= 4)", t)
            self.route = dict(name=str(tid)[2:], wps=names, i=0)
            self._begin_wp(names[0], t, f"mission step {self.idx + 1}/{len(self.plan)}: route {self.route['name']}: waypoint 1/{len(names)} ({names[0]})")

    def _begin_wp(self, name, t, msg):
        wp = self.cfg.get("waypoints", {}).get(name)
        if wp is None:
            return self.fault(f"unknown waypoint {name!r} (define it in the Setup tab)", t)
        if not self.cfg["features"]["ekf"]:
            return self.fault("waypoints need stage >= 4 (pose filter)", t)
        last = not self.route or self.route["i"] >= len(self.route["wps"]) - 1
        self.nav.begin(f"w:{name}", {"distance_m": 0.0}, point=(wp["x"], wp["y"], wp["yaw"]), point_tol=wp.get("arrive_m", wp["tol_m"]),
                       pass_through=bool(wp["pass_through"]) and not last)
        self.log(msg, "INFO", "mission")
        self.step_t0 = t if not self.route or self.route["i"] == 0 else self.step_t0
        self._set(GOTO, t, msg.replace("mission step", "step"))

    def _after_arrival(self, t):
        """A waypoint was reached. Route: pass-through waypoints blend straight into the next one; a normal waypoint stops
        (step pause_s, else 0.5 s) and then goes on; after the last one the plan continues as for any other go-to."""
        rt = self.route
        if rt and rt["i"] < len(rt["wps"]) - 1:
            wp = self.cfg["waypoints"].get(rt["wps"][rt["i"]], {})
            if wp.get("pass_through"):
                return self._next_wp(t)
            self._set(PAUSE if self.mode == "tour" else SETTLE, t, "waypoint reached: short hold, then the next one")
            return
        # last waypoint: keep self.route until the hold is over (_hold_done clears it), so the hold is the route's 0.5 s
        self._set(PAUSE if self.mode == "tour" else SETTLE, t, "last waypoint reached: hold")

    def _next_wp(self, t):
        rt = self.route
        rt["i"] += 1
        n = rt["wps"][rt["i"]]
        self._begin_wp(n, t, f"route {rt['name']}: waypoint {rt['i'] + 1}/{len(rt['wps'])} ({n})")

    def _next(self, t, why=""):
        self.idx += 1
        self._enter_step(t, why)

    def _resume_step(self, t, why):
        """Go on after an interruption (manual, recovery): the step again, or the next one when its dig / dump was already done."""
        if self.zone.work_done():
            self._next(t, why + ", this step's work was already done")
        else:
            self._enter_step(t, why)

    def _hold_done(self, t, why=""):
        if self.route and self.route["i"] < len(self.route["wps"]) - 1:
            self._next_wp(t)
        else:
            self.route = None
            self._next(t, why)

    def _ex(self):
        """Excavation settings: mission.excavate with this step's overrides (advance_m, retreat, speed_mps)."""
        ex = dict(self.cfg["mission"]["excavate"])
        if 0 <= self.idx < len(self.plan):
            for k in ("advance_m", "retreat", "speed_mps"):
                if self.plan[self.idx].get(k) is not None:
                    ex[k] = self.plan[self.idx][k]
        return ex

    def _mech(self, action, mech, t, timeout):
        """Issue `action` once and wait for DONE. Returns (cmd_fields, finished)."""
        if self._mech_pending is None:
            if not self.mech_on:
                return {}, True
            self.seq += 1
            self._mech_pending, self._mech_sent, self._mech_busy = (self.seq, t), t, False
            self._arm_was, self.arm_out = getattr(self, "arm_out", False), True
            return {"mech_action": action, "mech_seq": self.seq}, False
        seq, t0 = self._mech_pending
        if mech.seq == seq and mech.result == "DONE":
            self._mech_pending = None
            self.arm_out = action == "ARM_DOWN"
            return {}, True
        self._mech_busy = self._mech_busy or (mech.seq == seq and mech.result == "BUSY")      # kept: the late DONE of the old action replaces the BUSY
        if self._mech_busy and t - t0 <= timeout + float(self.zone.dig_cfg["timeout_s"]):
            if t - self._mech_sent < self.mech_resend_s:
                return {}, False                     # still doing the action before this one (a scoop cut off by manual / Stop): stand still, ask again
            self.seq += 1
            self._mech_pending, self._mech_sent, self._mech_busy = (self.seq, t0), t, False
            return {"mech_action": action, "mech_seq": self.seq}, False
        if mech.seq == seq and (mech.result or "").startswith(("UNKNOWN", "LIMITS", "REFUSED")):
            self.arm_out = self._arm_was             # refused: the board moved nothing
        failed = (f"{action}: {mech.result}" if mech.seq == seq and mech.result and mech.result != "DONE"
                  else f"{action}: timeout" if t - t0 > timeout else "")
        not_up = action == "ARM_UP" or (action == "DUMP" and self.arm_out)       # the arm may be down or out: never drive on, ask the operator
        if failed and not not_up and self.zone.mech_failed(failed, t):
            self._mech_pending = None                # zone mission, competition mode: logged; the rover still goes to dump
            return {}, True
        if mech.seq == seq and mech.result and mech.result != "DONE":
            self.fault(f"mechanism {action}: {mech.result}" + ("; look at the arm, then Retry" if not_up else ""), t)
            self._mech_pending = None
            return {}, False
        if t - t0 > timeout:
            self.fault(f"mechanism {action}: timeout" + ("; look at the arm, then Retry" if not_up else ""), t)
            self._mech_pending = None
            return {}, False
        if mech.seq != seq and t - t0 >= self.mech_resend_s:
            # the mechanism never reported this seq: the one-tick command was lost on the way (ROS link): send it again
            return {"mech_action": action, "mech_seq": seq}, False
        return {}, False

    def _arm_block(self, mech):
        """Why the real 4-DOF arm waits for the operator ("" = it does not, or there is none)."""
        if not self.mech_on or not self.hw:
            return ""
        fb = mech.arm if mech is not None else None
        if fb is None:
            return "no feedback from the arm board" if self.arm is not None else ""
        return fb.block

    def _link_check(self, mech, t):
        """The arm board link died during this run: from here on fold only (owner 2027-01-01: no homing, do not extend mid run)."""
        fb = mech.arm if mech is not None and self.mech_on and self.hw else None
        if fb is None:
            return
        if self._link_gen is None:
            self._link_gen = fb.link_gen
        if fb.link_gen <= self._link_gen:
            return
        self._link_gen = fb.link_gen
        self.arm_locked = self._rejoin_ok = self.arm_out = True
        self._mech_pending = self._arm_task = None
        self.recovery.cancel()
        self.log("arm board link lost during the run: the arm is folded, no more digging or dumping in this run", "WARN", "mission")
        self._set(RECOVER_ARM, t, "arm board link lost during a run: fold the arm")

    def _fold(self, mech, t, out):
        """RECOVER_ARM of a locked arm: the rover stands until the board, reconnected, has been at the folded pose for fold_settle_s."""
        g = self.cfg["arm"]["guard"]
        fb = mech.arm if mech is not None else None
        limit = float(g.get("fold_timeout_s", 60.0))
        if t - self.t_state > limit:
            seen = "no feedback from the arm board" if fb is None or fb.lost else fb.block or fb.nack or f"board state {fb.state!r}"
            return self.fault(f"arm: not folded {limit:g} s after the arm board link was lost ({seen})", t)
        if fb is None or fb.lost:
            self._folded_t = None
            return
        if fb.block and not fb.fold_only and self._rejoin_ok:                # the new guard: no confirm_home, fold only
            self._folded_t = None
            out.mech_action, out.mech_seq = "ARM_REJOIN", max(1, self.seq)   # asked again until it has enough current readings
            return
        if fb.block or fb.nack:
            return self.fault(f"arm: {fb.block or 'the mechanism board refuses joint commands (' + fb.nack + ')'}", t)
        home = [float(x) for x in g["home_deg"]]
        out.arm_servo, out.arm_speed_dps = home, float(self.cfg["arm"]["dig"]["joint_speed_dps"])
        # the angles are the board's commands, not measured, and a restarted board reports home at once: hence the settle time
        at_home = (fb.state not in ("", "LOCKED", "RELAXED") and fb.servo_deg and len(fb.servo_deg) == len(home)
                   and all(abs(a - h) <= float(g["home_tol_deg"]) for a, h in zip(fb.servo_deg, home)))
        if not at_home:
            self._folded_t = None
            return
        if self._folded_t is None:
            self._folded_t = t
        if t - self._folded_t >= float(g.get("fold_settle_s", 2.0)):
            self.arm_out = False
            self._resume_step(t, "arm is folded")

    def _arm_run(self, task, mech, t, out):
        """Run one arm task (dig | dump | stow) on the excavation machine. Returns True when the mission may go on.
        Competition mode does not fault the mission over a failed scoop: it is logged and the mission continues (the machine already
        retried shallower / slower), unless the arm is not back in its stow pose: then the rover must not drive; debug mode faults with the reason."""
        ex = self.arm
        if self._arm_task != task:
            ex.start(task, t)
            self._arm_task, self._arm_t0, self.arm_out = task, t, True
        fb = mech.arm if mech is not None else None
        o = ex.step(t, fb)
        for e in ex.drain_log():
            self.log(f"arm {e['task']}: {e['msg']}", "WARN" if e["kind"] in ("overload", "skip", "failed", "unreachable", "blind") else "INFO", "arm")
        out.arm_servo, out.arm_speed_dps = o.servo_deg, o.speed_dps
        why = ""
        if fb is not None and fb.nack and not o.done:
            why = f"the mechanism board refuses joint commands ({fb.nack})"
        elif t - self._arm_t0 > float(self.cfg["arm"].get("task_timeout_s", 180.0)) and not o.done:
            why = f"arm {task} took longer than {self.cfg['arm'].get('task_timeout_s', 180.0):g} s"
        if why:
            ex.state = "DONE"
            ex.result = dict(ok=False, why=why, retries=ex.retries, overloads=ex.n_overloads, depth_scale=ex.depth_scale)
            o.done, o.ok, o.fault = True, False, why
        if not o.done:
            return False
        self._arm_task = None
        if o.ok:
            self.arm_out = False                     # every arm task ends stowed
            return True
        off = [abs(fb.servo_deg[j.channel] - h) for j, h in zip(ex.chain.joints, ex.chain.home_servo())] if fb is not None and fb.servo_deg else [math.inf]
        if ex.competition and not max(off) <= float(self.cfg["arm"]["dig"]["tracking_tol_deg"]):
            self.fault(f"arm {task} failed and the arm is not stowed ({o.info.get('why') or o.fault or why}): look at the arm, then Retry", t)
            return False
        if ex.competition:
            self.log(f"arm {task} failed ({o.info.get('why') or o.fault or why}): continuing the mission", "WARN", "arm")
            return True
        self.fault(f"arm {task}: {o.fault or o.info.get('why')}", t)
        return False

    # -------------------------------------------------------------- step
    def step(self, c, mech, manual, t):
        """c = navigator context. Returns a DriveCommand (before safety filtering)."""
        out = DriveCommand()
        mc = self.cfg["mission"]
        if self.running and self._link_gen is None and mech is not None and mech.arm is not None:
            self._link_gen = mech.arm.link_gen       # the baseline of this run, also while on manual
        if manual:
            if self.running:
                self._to(MANUAL, "RC switch on manual (CH5 > 1500): autonomy is off, the motors are zero")
                self._was_manual = True
                self.recovery.manual_seen()
            return out
        if self._was_manual and self.running and not self.recovery.manual_stable(t):
            return out                                # competition: CH5 must stay on auto for manual_resume_s
        if self._was_manual and self.running:
            self._was_manual = False
            self._mech_pending = None
            self._arm_task = None
            if self.mech_on:
                self._set(RECOVER_ARM, t, "back from manual: raising the arm first")
            else:
                self._resume_step(t, "back from manual")
        if not self.running:
            return out
        self._link_check(mech, t)
        block = "" if self.arm_locked and self.state == RECOVER_ARM else self._arm_block(mech)     # _fold judges the block itself
        if block:
            self._arm_task = self._mech_pending = None           # Retry begins the arm task again
            self.fault(f"arm: {block}", t)
            return out
        if not self.arm_locked and mech is not None and mech.arm is not None and mech.arm.fold_only:
            out.mech_action, out.mech_seq = "ARM_FOLD_END", max(1, self.seq)      # a new run of the operator: the arm works again
            return out                                # one cycle standing, before any arm action of this run is asked
        self.zone.tick(c, t)                        # may end the dig leg (time limit) or accept / turn at the dig point
        if not self.running:
            return out
        st = self.state

        if st == GOTO:
            v, w = self.nav.step(c)
            out.v, out.w, out.pwm_override, out.reason = v, w, self.nav.pwm_override, self.nav.mode
            out.pivot_clear = getattr(self.nav, "scan_override", False)
            if self.nav.mode == nv.ARRIVED:
                if self.zone.arrived(t):
                    pass
                elif isinstance(self.nav.target, str) and self.nav.target.startswith("w:"):
                    self._after_arrival(t)
                else:
                    self._set(PAUSE if self.mode == "tour" else SETTLE, t, f"arrived at the stand-off of {self.nav.target} ({self.nav.arrived_by}): hold")
            elif self.opt("timeout_s", 0.0) and t - self.step_t0 > float(self.opt("timeout_s", 0.0)):
                self.fault(f"step {self.idx + 1} ({self.step_text()}) took longer than its {self.opt('timeout_s', 0.0):g} s time-out", t)
            elif self.nav.mode in (nv.NOT_FOUND, nv.NO_PATH, nv.TURN_FAULT) and self.recovery.engage(
                    {nv.NOT_FOUND: "not_found", nv.NO_PATH: "no_path", nv.TURN_FAULT: "turn"}[self.nav.mode],
                    self.nav.fault_reason if self.nav.mode == nv.TURN_FAULT else self.nav.mode.lower().replace("_", " "), t):
                pass
            elif self.nav.mode in (nv.NOT_FOUND, nv.NO_PATH, nv.TURN_FAULT):
                self.reason = ("target not found" if self.nav.mode == nv.NOT_FOUND else "no path around obstacle" if self.nav.mode == nv.NO_PATH
                               else self.nav.fault_reason)
                self.running = False
                self._to(FAULT, self.reason)
        elif st == RECOVER:
            cmd, res = self.recovery.step(c, t)
            if res is not None:
                self._recovery_end(res, t)
            else:
                out.v, out.w, out.pwm_override, out.retrace, out.reason = cmd
        elif st == PAUSE:
            step = self.plan[self.idx] if 0 <= self.idx < len(self.plan) else {}
            hold = step.get("pause_s") if step.get("pause_s") is not None else (0.5 if self.route else mc["tour_pause_s"])
            if t - self.t_state >= hold:
                self._hold_done(t, "pause over")
        elif st == SETTLE:
            step = self.plan[self.idx] if 0 <= self.idx < len(self.plan) else {}
            hold = next((step[k] for k in ("pause_s", "settle_s") if step.get(k) is not None), 0.5 if self.route else mc["excavate"]["settle_s"])
            if t - self.t_state >= hold:
                self._hold_done(t, "settle time over")
        elif st == RECOVER_ARM and self.arm_locked:
            self._fold(mech, t, out)
        elif st == RECOVER_ARM and self.arm is not None:
            if self._arm_run("stow", mech, t, out):
                self._resume_step(t, "arm is stowed")
        elif st == ARM_DOWN and self.arm is not None:
            if self._arm_run("dig", mech, t, out):
                self.zone.scoop_done(c)
                self._set(SETTLE, t, "scoop finished (arm stowed): hold")
        elif st == ARM_DOWN and self.zone.spot_dig:          # the arm digs on its own, the chassis stands still (v = w = 0)
            dg = self.zone.dig_cfg
            f, done = ({}, True) if self._arm_ended else self._mech(str(dg["action"]), mech, t, float(dg["timeout_s"]))
            self._arm_ended = done
            out.mech_action, out.mech_seq = f.get("mech_action"), f.get("mech_seq", 0)
            if done and t - self.t_state >= self.zone.arm_min_s("dig"):
                self.zone.scoop_done(c)
                if self.zone.arm_failed and self.arm_out:
                    self._set(ARM_UP, t, "the scoop did not end properly: raising the arm before driving")
                else:
                    self._set(SETTLE, t, "scoop finished: hold")
        elif st == DUMP and self.arm is not None:
            if self._arm_run("dump", mech, t, out):
                self._set(SETTLE, t, "dumped")
        elif st == RECOVER_ARM:
            f, done = self._mech("ARM_UP", mech, t, mc["excavate"]["action_timeout_s"])
            out.mech_action, out.mech_seq = f.get("mech_action"), f.get("mech_seq", 0)
            if done:
                self._resume_step(t, "arm is up")
        elif st == ARM_DOWN:
            f, done = self._mech("ARM_DOWN", mech, t, mc["excavate"]["action_timeout_s"])
            out.mech_action, out.mech_seq = f.get("mech_action"), f.get("mech_seq", 0)
            if done and self.zone.arm_failed:
                self._set(ARM_UP, t, "the arm did not go down: raising it, no advance")
            elif done:
                self._set(ADVANCE, t, "arm is down: driving into the sand")
        elif st == ADVANCE:
            self._dist += c.ds
            ex = self._ex()
            if self.zone.advance_blocked(c):
                self._set(ARM_UP, t, f"something is ahead after {self._dist:.2f} m: lifting the arm here, not pushing")
            elif self._dist >= ex["advance_m"] or t - self.t_state > 3.0 * ex["advance_m"] / max(ex["speed_mps"], 0.02) + 2.0:
                self._set(ARM_UP, t, f"advanced {self._dist:.2f} m (or the advance time ran out): lifting the arm")
            else:
                out.v, out.reason = ex["speed_mps"], "excavate advance"
        elif st == ARM_UP:
            f, done = self._mech("ARM_UP", mech, t, mc["excavate"]["action_timeout_s"])
            out.mech_action, out.mech_seq = f.get("mech_action"), f.get("mech_seq", 0)
            if done:
                back = self._ex()["retreat"] and not self.zone.spot_dig      # a spot dig did not drive into the sand: nothing to back out of
                self._set(RETREAT if back else SETTLE, t, "arm is up" + (": backing out" if back else ""))
        elif st == RETREAT:
            self._dist += -c.ds
            ex = self._ex()
            if self._dist >= ex["advance_m"] or t - self.t_state > 3.0 * ex["advance_m"] / max(ex["speed_mps"], 0.02) + 2.0:
                self._set(SETTLE, t, "backed out")
            else:
                out.v, out.retrace, out.reason = -ex["speed_mps"], ex["allow_retrace_reverse"], "excavate retreat"
                out.reverse_long = True
        elif st == DUMP:
            slow = 2.0 * float(self.zone.clock["arm_dump_s"]) if self.zone.active and self.zone.clock["enabled"] else 0.0
            f, done = ({}, True) if self._arm_ended else self._mech("DUMP", mech, t, max(float(mc["dump"]["action_timeout_s"]), slow))
            self._arm_ended = done
            out.mech_action, out.mech_seq = f.get("mech_action"), f.get("mech_seq", 0)
            v = 0.0 if done else dump_jerk(mc["dump"].get("jerk"), t - self.t_state)
            if v:
                out.v, out.reason = v, "dumping: shaking the load out"
            if done and (not self.zone.active or t - self.t_state >= self.zone.arm_min_s("dump")):
                self._set(SETTLE, t, "dumped")
        out.reverse_long = out.reverse_long or st in (RETREAT, DUMP, SETTLE, ARM_UP, ARM_DOWN)   # excavating / dumping: longer reverse allowed
        return out
