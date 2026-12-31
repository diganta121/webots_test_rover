"""Zone mission supervisor (mission.zones): makes sure every cycle ends at the dump point.

Why: in the field the rover reached the excavation zone, got stuck there and never came back. With no tag at the far side the pose
drifts, the dig point can end up inside a wall's safety margin, and the generic recovery ladder retries the same spot and queues the dig
again for ever. This object belongs to the Mission and only acts on steps that carry `cycle` / `phase` (made by mission.zone_plan):

  dig leg     no progress near the point but inside the accepted distance -> dig there; stuck near the zone for stuck_s in total, or the cycle
              needs the rest of its time for the way back -> go to dump (empty). A blocked point is tried once more a little nearer the start.
  dig         along the wall, not into it (the heading is chosen when the rover is close); stops pushing when something is ahead; a failed
              mechanism action or a wheel stall lifts the arm and goes on to dump.
  dump leg    a poor position estimate first passes a spot that sees the start tags.
Nothing here bypasses the SafetySupervisor: it only changes which step the mission is on. Limits: mission.zones.limits.

Time bank (limits.bank, docs/PLAN_STRATEGY.md S1 / S2): ONE clock for the whole run. A blocked or slow leg no longer ends the cycle: it gives up the LANE
(a pass-through waypoint beside the straight line dump <-> dig, mission.zones.lanes), never the target. Only when the time left is needed for the
remaining dump legs and dumps (reserve_s) does the dig leg go to dump empty. lanes.enabled false: the same leg again, no lane points. bank: false = the per-cycle rules above, as before.

Berm (zones.berm.enabled, mission profile cac10): the dump is a POSE, not a point. The bucket must open above the berm target, so the rover stands an
arm's reach away from it, facing it, after a short straight run-up; a blocked side is changed for the next one. Before a dump a poor position is checked at
the start tags, on the way. Sides are chosen without the arena walls. Clock (zones.clock.enabled): a further cycle, or a further scoop, is only begun
when the time left covers it; at run_s the mission ends and says what was achieved.

Tag looks (zones.tag_look.enabled, tag_look.py): before EVERY dump a point with as many start tags as possible in one picture, there a stop until two or more
tags corrected the position; and between the tags a short look every few metres or turns.
"""
import math
import random

from .arena_edge import walls_allowed
from .keepin import fence_box
from .mathutil import wrap
from .tag_look import TagLook

DEFAULTS = dict(stuck_s=90.0, near_m=2.5, far_stall_s=60.0, far_stall_s_per_m=6.0, cycle_s=400.0, cycle_route_m=16.0, cycle_max_s=900.0, return_speed_frac=0.5, return_extra_s=40.0, no_progress_s=12.0, blocked_accept_s=2.0, progress_m=0.10,
                accept_margin_m=0.08, retry_shift_m=0.25, dump_tries=4, reloc_std_m=0.30, reloc_done_std_m=0.12, reloc_dist_m=1.8,
                max_std_m=2.5, tag_view_m=4.0, advance_blocked_s=1.5, look_first=True, find_start=True, search_drive=False,
                run_s=1800.0, start_survey=None, bank=True, leg_reserve_s=90.0, dump_reserve_s=15.0)


LANES = dict(enabled=True, offsets_m=[0.0, -1.2, 1.2], wall_m=0.8, tol_m=0.5, far_m=2.0)

DIG = dict(method="advance", scoops=1, move_m=0.5, random_m=0.0, keep_in_m=0.15, arrive_m=0.12, action="EXCAVATE", timeout_s=60.0, hold_s=3.0, seed=None)

# Where the sand has to go: the berm target, in metres from the top-left corner of the start zone as the rules give it (x right, y down the page).
# mission.zones.berm; every number of the arm (arm.dump.x_m / y_m = where the bucket opens) is a placeholder until it is measured.
BERM = dict(enabled=False, x_m=1.0, y_m=4.25, w_m=1.25, h_m=0.9, spread_m=0.20, min_share=0.8, run_up_m=0.6, run_up_skip_deg=35.0, body_gap_m=0.05,
            redo_max=2, check_s=30.0, check_look_s=2.0)

# Time model of one cycle (mission.zones.clock). GUESS until measured on the rover: arm times = the state machine of autonomy/arm with the arm.* placeholders.
CLOCK = dict(enabled=False, min_cycles=2, arm_dig_s=24.0, arm_dump_s=12.0, leg_s=0.0, margin_s=20.0, hold_sim=True)


def corner_xy(cfg, x, y):
    """Metres from the top-left corner of the start zone (x right, y down, the way the rules are drawn) -> internal frame, flips included."""
    w = cfg.get("_world")
    if w is not None:
        z = (w.L.get("zones") or {}).get("start") or {}
        return tuple(float(v) for v in w.l2i(float(z.get("x", 0.0)) + float(x), float(z.get("y", 0.0)) + float(y)))
    a = cfg["sim"]["arena"]
    return a["cx"] - a["w"] / 2 + float(x), a["cy"] + a["h"] / 2 - float(y)


def home_xy(cfg):
    """Middle of the start zone, internal frame: "back there" for the choices that must not depend on the start pose or on walls."""
    w = cfg.get("_world")
    z = ((w.L.get("zones") or {}).get("start") or {}) if w is not None else {}
    return corner_xy(cfg, 0.5 * float(z.get("w", 2.0)), 0.5 * float(z.get("h", 2.0)))


def berm_rect(cfg):
    """(cx, cy, half width x, half height y) of the berm target, internal frame."""
    b = {**BERM, **((cfg["mission"].get("zones") or {}).get("berm") or {})}
    x, y = corner_xy(cfg, b["x_m"], b["y_m"])
    return x, y, 0.5 * float(b["w_m"]), 0.5 * float(b["h_m"])


def bucket_xy(pose, reach_x, reach_y=0.0):
    """World point below the bucket of a rover standing at pose (x, y, yaw); reach in the robot frame (arm.dump.x_m / y_m, arm.dig.reach_*)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * reach_x - s * reach_y, pose[1] + s * reach_x + c * reach_y


# the pile as an even disc of radius 1: 300 points, equal area each (sunflower)
_DISC = tuple((math.sqrt((i + 0.5) / 300.0) * math.cos(2.399963 * i), math.sqrt((i + 0.5) / 300.0) * math.sin(2.399963 * i)) for i in range(300))


def share_on(rect, xy, spread):
    """Share (0..1) of a bucket emptied at xy that lands on the berm: an even disc of radius `spread` (GUESS) against the rectangle."""
    cx, cy, hx, hy = rect
    return sum(1 for a, b in _DISC if abs(xy[0] + spread * a - cx) <= hx and abs(xy[1] + spread * b - cy) <= hy) / float(len(_DISC))


def berm_sides(cfg):
    """Where the rover can stand to empty the bucket on the berm, best first: [dict(x, y, yaw, in_x, in_y, tol_m, arrive_m, std_ok_m, room)], internal frame.
    Eight headings towards the berm. A side counts only when it lies towards the start zone AND towards the excavation, seen from the berm: the other
    sides are where the arena ends (no wall position is used). The stand-off is the reach of the arm, or more when the front of the rover would stand
    on the berm (the sand then lands nearer its edge). The tolerances follow from the berm size, the spread of the sand and the heading tolerance."""
    b = {**BERM, **((cfg["mission"].get("zones") or {}).get("berm") or {})}
    rect, spread, need = berm_rect(cfg), float(b["spread_m"]), float(b["min_share"])
    cx, cy, hx, hy = rect
    d = (cfg.get("arm") or {}).get("dump") or {}
    rx, ry = float(d.get("x_m", 1.1)), float(d.get("y_m", 0.0))
    home, dig, lever = home_xy(cfg), dig_xy(cfg), abs(rx) * math.sin(math.radians(float(cfg["mission"]["heading_tol_deg"])))
    out = []
    for i in range(8):
        h = wrap(i * math.pi / 4.0)
        c, s = math.cos(h), math.sin(h)
        if any((-c) * (q[0] - cx) + (-s) * (q[1] - cy) < -0.1 * math.dist(q, (cx, cy)) for q in (home, dig)):
            continue
        ext = hx * abs(c) + hy * abs(s)
        short = min(max(0.0, ext + 0.5 * float(cfg["robot"]["length_m"]) + float(b["body_gap_m"]) - rx), max(0.0, ext - spread))
        aim = (cx - short * c, cy - short * s)
        room = 0.0
        while room < 1.0 and all(share_on(rect, (aim[0] + (room + 0.02) * math.cos(k * math.pi / 4) - q * s, aim[1] + (room + 0.02) * math.sin(k * math.pi / 4) + q * c), spread) >= need
                                 for k in range(8) for q in (-lever, lever)):
            room += 0.02
        x, y = aim[0] - c * rx + s * ry, aim[1] - s * rx - c * ry
        arrive = max(0.05, min(float(cfg["mission"]["zones"].get("dump_arrive_m", 0.12)), room / 3.0))
        run = float(b["run_up_m"])
        out.append(dict(x=x, y=y, yaw=h, in_x=x - run * c, in_y=y - run * s, arrive_m=arrive, tol_m=max(arrive, 0.75 * room), std_ok_m=max(0.06, 0.5 * (room - arrive)), room=room))
    best = max(q["room"] for q in out)                            # with a short arm a slanted side can leave no room for any error: not offered
    return sorted([q for q in out if q["room"] >= min(0.1, best)], key=lambda q: math.dist((q["x"], q["y"]), home))


def side_waypoints(s):
    """The two waypoints of one side of the berm: the start of the straight run-up and the dump pose."""
    return dict(z_dump_in=dict(x=s["in_x"], y=s["in_y"], yaw=None, tol_m=0.25, arrive_m=0.15, pass_through=False),
                z_dump=dict(x=s["x"], y=s["y"], yaw=s["yaw"], tol_m=s["tol_m"], arrive_m=s["arrive_m"], std_ok_m=s["std_ok_m"], pass_through=False))


def dig_xy(cfg):
    """The given excavation point, internal frame: zones.dig_point (from the start corner) or, without it, the old offset from the start pose."""
    z = cfg["mission"]["zones"]
    if z.get("dig_point"):
        return corner_xy(cfg, z["dig_point"]["x_m"], z["dig_point"]["y_m"])
    return float(cfg["start_pose"]["x"]) + float(z["excavation"]["x_m"]), float(cfg["start_pose"]["y"]) + float(z["excavation"]["y_m"])


TIME_KINDS = ("drive", "turn", "tags", "dig", "dump", "stand")


def time_kind(state, phase, recovery, ds, dth, dt):
    """Where this control step's time goes, for the per-cycle log: one of TIME_KINDS."""
    if state == "DUMP":
        return "dump"
    if state.startswith("EXC_") or (phase == "dig" and state == "SETTLE"):
        return "dig"
    if phase == "reloc" or recovery == "look":
        return "tags"
    dt = max(dt, 1e-3)
    return "drive" if abs(ds) / dt > 0.02 else "turn" if abs(dth) / dt > 0.05 else "stand"


def time_text(spent):
    return ", ".join(f"{k} {spent.get(k, 0.0):.0f} s" for k in TIME_KINDS) + f", all {sum(spent.values()):.0f} s"


class ZoneRun:
    def __init__(self, mission):
        self.m = mission
        self.look = TagLook(mission.cfg)
        self.reset()

    def reset(self):
        self.cyc = None                # cycle number the clock belongs to
        self.cyc_s = 0.0               # seconds of this cycle (manual / dead link not counted)
        self.cyc_lim = None            # its time limit: worked out in the first tick with a known position
        self.near_s = 0.0              # seconds near the dig point without digging, this cycle
        self.near_best, self.stall_s = math.inf, 0.0       # closest so far on this dig leg, seconds since it got closer
        self.shifted = False           # the dig point of this cycle was already moved once
        self.shift_n = 0               # ... how often (limits.retry_sides: nearer the start, then to either side of it)
        self.reloc = False             # this cycle already passed the start tags
        self.dump_fails = 0
        self.late = False
        self.arm_failed = False
        self.done = False              # the dig / dump of the current step really happened
        self.block_s = 0.0
        self.wait_s = 0.0              # seconds in a row that the safety layer keeps the rover from the dig point
        self.looked = False            # the start heading was checked against a tag (once per run)
        self.best, self.best_t, self.goal = math.inf, None, None
        self.rng = random.Random(self.dig_cfg["seed"])     # seed null = different spots every run
        self.t0 = None                 # time bank: mission clock at the start of the run
        self.leg_key, self.leg_s = None, 0.0               # (cycle, phase) of the leg the lane state belongs to, seconds on it
        self.lane, self.lane_fail = 0, set()               # index into lanes.offsets_m in use on this leg, lanes that failed on it
        self.lane_log = []             # one dict per lane change (telemetry, tests, batch report)
        self.ctx = None                # the latest control context (grid, terrain) for the lane reachability check
        self.scooped = None            # where the last scoop of this cycle was taken
        self.summary = []              # one dict per cycle: what happened (telemetry, scoring)
        self.side, self.redo = 0, 0    # berm: index into berm_sides in use, arrivals at the berm that were not good enough (this cycle)
        self.check_until = self.look_t0 = None             # berm: the position check at the start tags ends at this time / it stands and looks since
        self.stop_cyc = None           # the cycle for which the tag stop before the dump was decided
        self.looks = 0                 # tag looks already made at the tag stop of this cycle
        self.look.reset()
        self.spent = {}                      # cycle number -> {kind: seconds} (time_kind)
        self.took = {}                 # clock: seconds the last dig leg / dump leg of this run took ("dig" / "dump")
        self.leg_t0 = None             # ... (cycle, phase, time) the leg began
        self.result = ""               # what was achieved, set at the end of the run
        self.t_now = 0.0               # mission time of the last tick

    # ---------------------------------------------------------------- helpers
    @property
    def c(self):
        return {**DEFAULTS, **((self.m.cfg["mission"].get("zones") or {}).get("limits") or {})}

    @property
    def lanes(self):
        L = {**LANES, **((self.m.cfg["mission"].get("zones") or {}).get("lanes") or {})}
        return L if L["enabled"] else {**L, "offsets_m": [0.0]}          # off: only the direct way, driven again and again

    @property
    def bank(self):
        """Time bank on (limits.bank): the run clock decides about an empty dump, a blocked leg changes the lane."""
        return bool(self.c["bank"])

    @property
    def dig_cfg(self):
        return {**DIG, **((self.m.cfg["mission"].get("zones") or {}).get("dig") or {})}

    @property
    def berm(self):
        return {**BERM, **((self.m.cfg["mission"].get("zones") or {}).get("berm") or {})}

    @property
    def clock(self):
        return {**CLOCK, **((self.m.cfg["mission"].get("zones") or {}).get("clock") or {})}

    def _rect(self):
        """The arena rectangle, or None: no walls known, or they must not be used."""
        k, cfg = self.core, self.m.cfg
        return k.edge.rect() if k is not None and (cfg.get("arena_edge") or {}).get("virtual_walls", True) and walls_allowed(cfg) else None

    @property
    def spot_dig(self):
        """This excavate step is one arm command with the chassis standing still (zone mission, zones.dig.method spot)."""
        return self.active and self.step.get("kind") == "excavate" and self.dig_cfg["method"] == "spot"

    @property
    def step(self):
        m = self.m
        return m.plan[m.idx] if 0 <= m.idx < len(m.plan) else {}

    @property
    def active(self):
        return self.m.running and self.step.get("phase") is not None

    @property
    def competition(self):
        return self.active and self.m.recovery.enabled

    @property
    def core(self):
        return self.m.recovery.core

    def _pose(self):
        k = self.core
        return None if k is None or not k.ekf.initialised else tuple(float(v) for v in k.ekf.x[:3])

    def pose_std(self):
        k = self.core
        if k is None:
            return 0.0
        e = getattr(k, "pose_error", None)
        return e.std(k.ekf) if e is not None else float(k.ekf.pos_std)

    def _note(self, msg, level="WARN"):
        self.m.log(f"zone cycle {(self.step.get('cycle') or 0) + 1}: {msg}", level, "mission")

    def _wp(self, name):
        return (self.m.cfg.get("waypoints") or {}).get(name)

    def _dist(self, name):
        p, w = self._pose(), self._wp(name)
        return math.inf if p is None or w is None else math.hypot(w["x"] - p[0], w["y"] - p[1])

    def tag_dist(self):
        p, mk = self._pose(), self.m.cfg.get("markers") or {}
        return math.inf if p is None or not mk else min(math.hypot(v["x"] - p[0], v["y"] - p[1]) for v in mk.values())

    # ---------------------------------------------------------------- time bank
    def time_left(self, t):
        """Seconds of the run (limits.run_s) not used yet. Manual and link-lost time COUNTS: the competition clock runs."""
        return float(self.c["run_s"]) - (0.0 if self.t0 is None else t - self.t0)

    def reserve_s(self):
        """Time the remaining dumps need: for every dump step still ahead (this cycle's included) a leg and the dump itself."""
        n = sum(1 for s in self.m.plan[max(self.m.idx, 0):] if s.get("kind") == "dump")
        return n * (float(self.c["leg_reserve_s"]) + float(self.c["dump_reserve_s"]))

    def bank_short(self, t):
        return self.bank and self.time_left(t) < self.reserve_s()

    # ---------------------------------------------------------------- clock (zones.clock)
    def leg_need(self, phase):
        """Seconds one dig / dump leg takes: as measured in this run, else clock.leg_s, else from the distance and the speed."""
        if phase in self.took:
            return self.took[phase]
        cfg, z = self.m.cfg, self._wp("z_dump")
        d = 8.0 if z is None else math.dist(dig_xy(cfg), (z["x"], z["y"]))
        return float(self.clock["leg_s"] or 0.0) or d / max(0.7 * float(cfg["approach"]["v_max_mps"]), 0.02) + 12.0

    def cycle_need(self, legs=2):
        """Seconds for a whole cycle (legs 2), or for one scoop, the way back and the dump (legs 1)."""
        c = self.clock
        return (self.leg_need("dig") if legs == 2 else 0.0) + float(c["arm_dig_s"]) + self.leg_need("dump") + float(c["arm_dump_s"])

    def clock_short(self, t, n, legs):
        """Cycle n (0-based) cannot be ended in time any more. The first min_cycles cycles are given up only when it is hopeless (half the time it takes)."""
        c, left = self.clock, self.time_left(t)
        if n < int(c["min_cycles"]):
            return left < 0.5 * self.cycle_need(legs)
        return left < self.cycle_need(legs) + float(c["margin_s"])

    def finish(self, t, why):
        """End of the run: stop here and say what was achieved."""
        m = self.m
        self.report(t, why)
        m.recovery.cancel()
        m.running = False
        m._to("DONE", why, force=True)

    def report(self, t, why=""):
        s, t0 = self.summary, t if self.t0 is None else self.t0
        good = sum(1 for q in s if q["dug"] and q["dumped"] and q.get("share", 1.0) >= float(self.berm["min_share"]))
        self.result = (f"{good} full cycle(s) in {t - t0:.0f} s of {float(self.c['run_s']):.0f} s" + (f" ({why})" if why else "") + ": "
                       + ("; ".join(f"cycle {q['cycle']} " + ("dug" if q["dug"] else "not dug") + (", dumped" if q["dumped"] else ", not dumped")
                                    + (f" at {q['t']:.0f} s, about {100 * q['share']:.0f} % on the berm by our own position" if "share" in q else "") for q in s) or "nothing done"))
        self.m.reason = self.result
        self.m.log("run over: " + self.result, "INFO" if good else "WARN", "mission")
        for n, spent in sorted(self.spent.items()):
            self.m.log(f"time of cycle {n + 1}: {time_text(spent)}", "INFO", "mission")

    def arm_min_s(self, kind):
        """The least time a scoop / dump takes. Simulators only: their arm is done in 2 - 4 s, which makes every run look faster than it can be."""
        c = self.clock
        hold = float(self.dig_cfg["hold_s"]) if kind == "dig" and not self.m.mech_on else 0.0
        if not c["enabled"] or not c["hold_sim"] or self.m.hw or self.arm_failed:
            return hold
        return max(hold, float(c["arm_dig_s"] if kind == "dig" else c["arm_dump_s"]))

    # ---------------------------------------------------------------- berm (zones.berm)
    def std_ok(self):
        return float((self._wp("z_dump") or {}).get("std_ok_m", self.c["reloc_std_m"]))

    def landing(self):
        """Share of the sand that would land on the berm from where the rover believes it stands."""
        d, p = (self.m.cfg.get("arm") or {}).get("dump") or {}, self._pose()
        return 1.0 if p is None else share_on(berm_rect(self.m.cfg), bucket_xy(p, float(d.get("x_m", 1.1)), float(d.get("y_m", 0.0))), float(self.berm["spread_m"]))

    def _use_side(self, i):
        sides = berm_sides(self.m.cfg)
        self.side = i % len(sides)
        self.m.cfg["waypoints"].update(side_waypoints(sides[self.side]))
        return len(sides)

    def _next_side(self, t, why):
        """The berm cannot be reached from this side: the next one (round and round until the run clock ends it)."""
        m, n = self.m, self.step.get("cycle")
        k = self._use_side(self.side + 1)
        w = self._wp("z_dump")
        self._note(f"{why[:80]}: berm from side {self.side + 1} of {k}, standing at ({w['x']:.1f}, {w['y']:.1f}), heading {math.degrees(w['yaw']):.0f} deg")
        m.idx = next(i for i in range(m.idx, -1, -1) if m.plan[i].get("runup") and m.plan[i].get("cycle") == n)
        m._enter_step(t, "other side of the berm")
        return True

    def _dump_leg_failed(self, t, why):
        p = self._pose()
        if p is not None and math.dist(p[:2], berm_rect(self.m.cfg)[:2]) < float(self.c["near_m"]):
            return self._next_side(t, why)
        self._note(f"way to dump blocked ({why[:80]}): again")       # far away: another side of the berm changes nothing
        self.m._enter_step(t, "dump leg again")
        return True

    def _check_spot(self):
        """Waypoint z_tags for the position check: in front of the start tag that costs the least detour and turning on the way to the berm."""
        cfg, p, w = self.m.cfg, self._pose(), self._wp("z_dump_in")
        mk, r = cfg.get("markers") or {}, float(self.c["reloc_dist_m"])
        if not mk or p is None or w is None:
            return False

        def cost(q):
            a, b = math.atan2(q[1] - p[1], q[0] - p[0]), math.atan2(w["y"] - q[1], w["x"] - q[0])
            return math.dist(p[:2], q[:2]) + math.dist(q[:2], (w["x"], w["y"])) + 0.35 * (abs(wrap(q[2] - a)) + abs(wrap(b - q[2])))
        x, y, yaw = min(((v["x"] + r * math.cos(v["normal_yaw"]), v["y"] + r * math.sin(v["normal_yaw"]), wrap(v["normal_yaw"] + math.pi)) for v in mk.values()), key=cost)
        cfg["waypoints"]["z_tags"] = dict(x=x, y=y, yaw=yaw, tol_m=0.4, arrive_m=0.3, pass_through=False)
        return True

    def arrived(self, t):
        """The navigator is at a waypoint. True = handled here: the run-up and the tag check go straight on, without the stop of a normal waypoint."""
        st = self.step
        if st.get("look"):
            return self._at_tag_stop(t)
        if not self.berm["enabled"] or st.get("phase") is None:
            return False
        if st.get("runup"):
            self.m._next(t, "run-up done")
            return True
        if st["phase"] != "reloc":
            return False
        self.look_t0 = t if self.look_t0 is None else self.look_t0
        known = self.pose_std() <= self.std_ok()
        if known or t - self.look_t0 > float(self.berm["check_look_s"]):
            self._note(f"position check: +-{self.pose_std():.2f} m" + ("" if known else ", no better from here: going on"), "INFO")
            self.m._next(t, "position check done")
        return True

    def _at_tag_stop(self, t):
        """At the point with the good view: look once, then go on whatever came of it."""
        if self.looks or not self._level():
            self.m._next(t, "tag stop done")
        else:
            self.looks += 1
            self.m.recovery.tag_look(t, "stop before the dump")
        return True

    def _work_here(self, t, d):
        """Near enough: work here. Where the heading matters the navigator still turns to it (its arrival circle is widened to the rover)."""
        nav = self.m.nav
        if self.berm["enabled"] and nav.kind == "point" and nav.point is not None and nav.point[2] is not None:
            nav.point_tol = max(float(nav.point_tol or 0.0), d + 0.05)
        else:
            self.m._after_arrival(t)

    # ---------------------------------------------------------------- called by the mission
    def on_step(self, t):
        """A step of the plan begins (it may be changed here). True = the run is over, nothing begins."""
        if self.t0 is None:
            self.t0 = t
        self.done = self.arm_failed = False
        self.block_s = self.wait_s = 0.0
        self.best, self.best_t, self.goal = math.inf, None, None
        st = self.step
        n = st.get("cycle")
        if n is None:
            return
        if self.clock["enabled"] and n != self.cyc and n > 0 and st["phase"] == "dig" and self.clock_short(t, n, 2):
            self.finish(t, f"no time for cycle {n + 1}: {self.time_left(t):.0f} s left, it takes about {self.cycle_need():.0f} s"
                        + (f" + {self.clock['margin_s']:g} s reserve" if n >= int(self.clock["min_cycles"]) else ""))
            return True
        ph = "dig" if st["phase"] == "dig" else "dump"
        if st["kind"] == "goto_waypoint":
            if not st.get("scoop") and (self.leg_t0 is None or self.leg_t0[:2] != (n, ph)):
                self.leg_t0 = (n, ph, t)
        elif self.leg_t0 is not None and self.leg_t0[:2] == (n, ph):
            self.took[ph], self.leg_t0 = t - self.leg_t0[2], None
        if n != self.cyc:
            self.redo = 0
            self.cyc, self.cyc_s, self.cyc_lim, self.near_s = n, 0.0, None, 0.0
            self.near_best, self.stall_s = math.inf, 0.0
            self.shifted = self.reloc = self.late = False
            self.shift_n = 0
            self.dump_fails = 0
            self.summary.append(dict(cycle=n + 1, dug=False, dumped=False, why="", scoops=0))
            self.scooped = None
            if st["phase"] == "dig" and st["kind"] == "goto_waypoint" and self.dig_cfg["method"] == "spot":
                self._random_spot(str(st["target"])[2:])
        if st.get("scoop"):
            self.near_best, self.stall_s = math.inf, 0.0         # a new short way: its own "not getting closer" clock
        key = (n, st.get("phase"))
        if self.bank and not st.get("via") and key != self.leg_key:      # a new leg: its own clocks, no failed lanes yet
            self.leg_key, self.leg_s = key, 0.0
            self.lane, self.lane_fail = 0, set()
            self.near_best, self.stall_s = math.inf, 0.0
        self._tag_stop(t, st, n)
        if self.berm["enabled"]:
            return self._on_berm_step(t, self.step, n)
        st = self.step
        if st["phase"] == "dump" and st["kind"] == "goto_waypoint" and not self.reloc and self.competition:
            std = self.pose_std()
            if std > float(self.c["reloc_std_m"]) and self._reloc_point():
                self.reloc = True
                self.m.plan.insert(self.m.idx, dict(kind="goto_waypoint", target="w:z_tags", cycle=n, phase="reloc"))
                self._note(f"position error about {std:.2f} m: passing the start tags before the dump", "INFO")

    # ---------------------------------------------------------------- tag looks (zones.tag_look)
    def _tag_stop(self, t, st, n):
        """A dump leg begins: put a stop at a point with a good view of the start tags in front of it, once per cycle. Not when the time left is needed."""
        L, k, p = self.look, self.core, self._pose()
        if st["phase"] != "dump" or st["kind"] != "goto_waypoint" or self.reloc or self.stop_cyc == n or not (L.on and L.c["before_dump"] and self.competition) or k is None or p is None:
            return
        w, v, lim = self._wp(str(st["target"])[2:]), max(float(self.m.cfg["approach"]["v_max_mps"]), 0.02), float(L.c["time_max_s"])
        spare = self.time_left(t) - (self.clock["enabled"] or self.bank) * (self.leg_need("dump") + float(self.clock["arm_dump_s"]))
        if w is None or spare < lim + float(L.c["detour_max_m"]) / v:
            return
        self.stop_cyc = n
        if L.fresh(self.pose_std(), self.std_ok()):
            self._note(f"no stop at the start tags: they were seen {L.way:.1f} m ago (position +-{self.pose_std():.2f} m)", "INFO")
            return
        later = sum(1 for s in self.m.plan[self.m.idx:] if s.get("kind") == "excavate")          # the cycles after this one: not lost for a look nobody needs
        if self.clock["enabled"] and later and self.pose_std() <= self.std_ok() and spare < later * self.cycle_need() + float(self.clock["margin_s"]) + 15.0:
            self._note(f"no stop at the start tags: the time is needed for the next cycle and the position is known to +-{self.pose_std():.2f} m", "INFO")
            return
        box, grid = self._stand_box(), k.grid
        q = L.spot(p, (w["x"], w["y"]), box, None if grid is None else grid.blocked_world, k.cam, v, float(self.m.cfg["search"]["aim_rate_rad_s"]) * 0.6)
        if q is None:
            self._note(f"no point on the way shows {L.need} start tags in one picture: straight to the dump", "INFO")
            return
        x, y, yaw, ids = q
        if grid is not None and not (self._reachable(p[:2], (x, y)) and self._reachable((x, y), (w["x"], w["y"]))):
            self._note("the point with the best view of the start tags cannot be reached: straight to the dump", "INFO")
            return
        self.reloc, self.looks, self.look_t0 = True, 0, None
        self.m.cfg["waypoints"]["z_tags"] = dict(x=x, y=y, yaw=None, tol_m=0.4, arrive_m=0.2, pass_through=False)
        self.check_until = t + 2.0 * math.dist(p[:2], (x, y)) / v + lim + 15.0
        self.m.plan.insert(self.m.idx, dict(kind="goto_waypoint", target="w:z_tags", cycle=n, phase="reloc", look=True))
        self._note(f"stop at ({x:.1f}, {y:.1f}) on the way to the dump to look at the start tags {', '.join(map(str, ids))} (position now +-{self.pose_std():.2f} m)", "INFO")

    def _soft_look(self, c, t, d):
        """A short look at the start tags from where the rover stands: due by distance or turns, tags can be seen from here, room and turning budget left."""
        L, k, m = self.look, self.core, self.m
        if not L.on or k is None or self.step.get("scoop") or m.nav.mode != "MAP" or c.blocked or d < float(L.c["goal_near_m"]):
            return False
        why = L.due(self.pose_std())
        p = self._pose()
        if not why or p is None or self.bank_short(t) or (self.clock["enabled"] and self.clock_short(t, int(self.step["cycle"]), 1)):
            return False
        q = L.aim(p[0], p[1], k.cam)
        if q is None or len(q[1]) < L.need or m.nav.guard.left() < abs(wrap(q[0] - p[2])) + math.radians(90.0) or not self._level():
            return False
        self._note(f"{why}: looking at the start tags {', '.join(map(str, q[1]))} from here", "INFO")
        m.recovery.tag_look(t, why)
        return True

    def back_to_tags(self, t, why):
        """The position is only roughly known (map_keep.py): look at the start tags from here, or go back to where they can be seen; then the same step again."""
        L, k, m, p = self.look, self.core, self.m, self._pose()
        st = self.step
        if not self.competition or k is None or p is None or st.get("phase") in (None, "reloc") or st["kind"] != "goto_waypoint":
            return False
        q = L.aim(p[0], p[1], k.cam) if L.on else None
        if q is not None and len(q[1]) >= L.need:
            m.recovery.tag_look(t, why)
            return True
        if not self._reloc_point():
            return False
        w = self._wp("z_tags")
        s = L.spot((w["x"], w["y"], w["yaw"]), (w["x"], w["y"]), self._stand_box(), None, k.cam) if L.on else None
        if s is not None:
            m.cfg["waypoints"]["z_tags"] = w = dict(x=s[0], y=s[1], yaw=None, tol_m=0.4, arrive_m=0.2, pass_through=False)
        self.reloc, self.looks, self.look_t0 = self.reloc or st["phase"] == "dump", 0, None      # (the stop before the dump is this one)
        v = max(float(m.cfg["approach"]["v_max_mps"]), 0.02)
        self.check_until = t + 2.0 * math.dist(p[:2], (w["x"], w["y"])) / v + float(L.c["time_max_s"]) + 15.0
        m.plan.insert(m.idx, dict(kind="goto_waypoint", target="w:z_tags", cycle=st["cycle"], phase="reloc", **({"look": True} if L.on else {})))
        self._note(f"{why}: back to ({w['x']:.1f}, {w['y']:.1f}), where the start tags can be seen", "WARN")
        m._enter_step(t, "back to the start tags")
        return True

    def _stand_box(self):
        """(x0, x1, y0, y1) the middle of the rover may stand in, or None: no known limits."""
        rb = self.m.cfg["robot"]
        box, body = self._rect() or fence_box(self.m.cfg), 0.5 * math.hypot(float(rb["length_m"]), float(rb["width_m"])) + 0.05
        return None if box is None else (box[0] + body, box[1] - body, box[2] + body, box[3] - body)

    def _level(self):
        """No turning on the spot for a look on a slope: the rover slides there (autonomy.look_around_max_tilt_deg)."""
        mo = getattr(self.core, "motion", None)
        return mo is None or not mo.valid or math.degrees(max(abs(float(mo.roll)), abs(float(mo.pitch)))) <= float(self.m.cfg["autonomy"].get("look_around_max_tilt_deg", 6.0))

    def _on_berm_step(self, t, st, n):
        m, b = self.m, self.berm
        if st["phase"] != "dump":
            return
        self.near_best, self.stall_s = math.inf, 0.0                 # run-up, dump pose: each its own distance
        if st["kind"] == "goto_waypoint":
            std = self.pose_std()
            if not self.reloc and self.competition and std > self.std_ok() and self._check_spot():
                self.reloc, self.look_t0 = True, None
                d = self._dist("z_tags")
                self.check_until = t + d / max(float(m.cfg["approach"]["v_max_mps"]) * float(self.c["return_speed_frac"]), 0.02) + float(b["check_s"])
                m.plan.insert(m.idx, dict(kind="goto_waypoint", target="w:z_tags", cycle=n, phase="reloc"))
                self._note(f"position error about {std:.2f} m, the dump needs {self.std_ok():.2f} m: looking at the start tags on the way", "INFO")
            return
        share = self.landing()
        if share >= float(b["min_share"]) or not self.competition:
            return
        k = len(berm_sides(m.cfg))
        why = f"only about {100 * share:.0f} % of the sand would land on the berm from here"
        if self.redo >= int(b["redo_max"]) + k - 1:
            self._note(f"{why}, tried again {self.redo} times: dumping here", "ERROR")
            return
        self.redo += 1
        if self.redo > int(b["redo_max"]):
            self._use_side(self.side + 1)
            why += f", side {self.side + 1} of {k}"
        self._note(f"{why}: driving to the dump pose again ({self.redo})")
        m.plan[m.idx:m.idx] = [dict(kind="goto_waypoint", target="w:z_dump_in", cycle=n, phase="dump", runup=True),
                               dict(kind="goto_waypoint", target="w:z_dump", cycle=n, phase="dump")]

    def _random_spot(self, name):
        """First dig spot of a cycle: random inside zones.dig.random_m around the given point (evenly over the area)."""
        wp, d = self._wp(name), self.dig_cfg
        if wp is None or "cx" not in wp:
            return
        r = max(0.0, min(float(d["random_m"]), float(wp["tol_m"]) - float(d["keep_in_m"]))) * math.sqrt(self.rng.random())
        a = self.rng.uniform(-math.pi, math.pi)
        if not walls_allowed(self.m.cfg):                             # nobody may ask where the arena ends: only the half towards the start zone
            h = home_xy(self.m.cfg)
            a = math.atan2(h[1] - wp["cy"], h[0] - wp["cx"]) + 0.5 * a
        wp.update(x=wp["cx"] + r * math.cos(a), y=wp["cy"] + r * math.sin(a), arrive_m=min(float(wp["tol_m"]), float(d["arrive_m"])))
        self._note(f"dig spot {r:.2f} m from the excavation point (random)", "INFO")

    def scoop_done(self, c):
        """One excavate command is finished. More to do in this cycle: put "drive to the next spot, excavate" in front of the way back."""
        st, m, d, p = self.step, self.m, self.dig_cfg, self._pose()
        if not self.active:
            return
        self.done = True                                         # at once, not in the next tick: a manual switch in between would dig twice
        self.summary[-1]["dug"] = self.summary[-1]["dug"] or not self.arm_failed
        if d["method"] != "spot" or self.arm_failed:
            return
        k = int(st.get("scoop", 0)) + 1
        self.summary[-1]["scoops"] = k
        self.scooped = None if p is None else p[:2]
        wp = self._wp(f"z_dig_{st['cycle']}")
        if k >= int(d["scoops"]) or p is None or wp is None or "cx" not in wp:
            return
        if self.clock["enabled"]:                                # another scoop must not cost a later cycle its time
            q, ahead = self.clock, len({s["cycle"] for s in m.plan[m.idx:] if s.get("phase") == "dig" and s["cycle"] > st["cycle"]})
            need = float(q["arm_dig_s"]) + 10.0 + self.leg_need("dump") + float(q["arm_dump_s"]) + ahead * self.cycle_need() + float(q["margin_s"])
            if self.time_left(self.t_now) < need:
                self._note(f"no further scoop: {self.time_left(self.t_now):.0f} s left, with it the rest of the run takes about {need:.0f} s", "INFO")
                return
        x, y, why = self.next_spot(c, p, (wp["cx"], wp["cy"]), float(wp["tol_m"]) - float(d["keep_in_m"]), float(d["move_m"]))
        far = math.hypot(x - p[0], y - p[1])
        if far > 0.05:                                           # it stops arrive_m short of the point: aim that much further, so the move itself is move_m
            q = (far + 0.8 * float(d["arrive_m"])) / far
            x, y = p[0] + q * (x - p[0]), p[1] + q * (y - p[1])
        name = f"z_dig_{st['cycle']}_{k}"
        m.cfg["waypoints"][name] = dict(wp, x=x, y=y, yaw=None, arrive_m=float(d["arrive_m"]))
        m.plan[m.idx + 1:m.idx + 1] = [dict(kind="goto_waypoint", target=f"w:{name}", cycle=st["cycle"], phase="dig", scoop=k, move_m=round(far, 3)),
                                       dict(kind="excavate", cycle=st["cycle"], phase="dig", scoop=k)]
        self._note(f"scoop {k}/{int(d['scoops'])} done: next spot {far:.2f} m away at {math.degrees(math.atan2(y - p[1], x - p[0])):.0f} deg{why}", "INFO")

    def next_spot(self, c, p, centre, keep, move):
        """Point `move` m from the pose p in a random direction: inside `keep` m of the given point, floor free that far plus room for the front
        of the rover and the arm. No such direction: a shorter move, then the direction with the most free floor."""
        rect, h0 = self._rect(), None if walls_allowed(self.m.cfg) else home_xy(self.m.cfg)

        def past(x, y):                                          # no wall may be used: never farther from the start zone than the given point
            return h0 is not None and (x - centre[0]) * (centre[0] - h0[0]) + (y - centre[1]) * (centre[1] - h0[1]) > 1e-9
        room = float(self.m.cfg["robot"]["length_m"]) / 2 + float(self.m.cfg["safety"]["margin_m"]) + 0.2
        turn = self.rng.uniform(-math.pi, math.pi)
        dirs = [wrap(turn + i * math.radians(10.0)) for i in range(36)]
        self.rng.shuffle(dirs)
        free = {h: self._free_lane(p[0], p[1], h, rect, c.grid) for h in dirs}
        for f in (1.0, 0.85, 0.7, 0.5):
            for h in dirs:
                x, y = p[0] + f * move * math.cos(h), p[1] + f * move * math.sin(h)
                if math.hypot(x - centre[0], y - centre[1]) <= keep and free[h] >= f * move + room and not past(x, y):
                    return x, y, "" if f == 1.0 else " (shorter: a full move leaves the accepted area or has no free floor)"
        inside = [h for h in dirs if math.hypot(p[0] + 0.5 * move * math.cos(h) - centre[0], p[1] + 0.5 * move * math.sin(h) - centre[1]) <= keep
                  and not past(p[0] + 0.5 * move * math.cos(h), p[1] + 0.5 * move * math.sin(h))]
        if inside:
            h = max(inside, key=lambda q: free[q])
            return p[0] + 0.5 * move * math.cos(h), p[1] + 0.5 * move * math.sin(h), " (little room: the freest direction)"
        return centre[0], centre[1], " (back to the excavation point)"

    def cycle_limit(self):
        """Time limit of this cycle: cycle_s, plus the planned time (the slow return speed) for every metre here -> dig -> dump beyond cycle_route_m.
        36 x 20 m: 68 m of driving do not fit into the 400 s that a 9 x 5 m arena needs, the rover turned back before it had dug."""
        L, a, b = self.c, self._wp(f"z_dig_{self.cyc}"), self._wp("z_dump")
        lim, d = float(L["cycle_s"]), self._dist(f"z_dig_{self.cyc}")
        if a is None or b is None or not math.isfinite(d):
            return lim
        far = d + math.hypot(a["x"] - b["x"], a["y"] - b["y"]) - float(L["cycle_route_m"])
        v = max(float(self.m.cfg["approach"]["v_max_mps"]) * float(L["return_speed_frac"]), 0.02)
        return max(lim, min(float(L["cycle_max_s"]), lim + max(0.0, far) / v))

    def _reloc_point(self):
        """Writes waypoint z_tags: reloc_dist_m in front of the start-zone tag nearest to the dump point, facing it. False without tags."""
        cfg, d = self.m.cfg, self._wp("z_dump")
        mk = cfg.get("markers") or {}
        if not mk or d is None:
            return False
        r = float(self.c["reloc_dist_m"])
        best = min(((v["x"] + r * math.cos(v["normal_yaw"]), v["y"] + r * math.sin(v["normal_yaw"]), v["normal_yaw"]) for v in mk.values()),
                   key=lambda q: math.hypot(q[0] - d["x"], q[1] - d["y"]))
        cfg["waypoints"]["z_tags"] = dict(x=best[0], y=best[1], yaw=wrap(best[2] + math.pi), tol_m=0.4, pass_through=False)
        return True

    def tick(self, c, t):
        """Every control cycle while the mission runs, before the state machine."""
        st, m = self.step, self.m
        self.t_now = t
        if st.get("phase") is None:
            return
        r = m.recovery
        k = time_kind(m.state, st["phase"], r.kind if r.active else None, getattr(c, "ds", 0.0), getattr(c, "dth", 0.0), c.dt)
        spent = self.spent.setdefault(int(st.get("cycle", 0)), {})
        spent[k] = spent.get(k, 0.0) + c.dt
        if self.look.on and self.core is not None:
            self.look.count(self.core, getattr(c, "ds", 0.0), getattr(c, "dth", 0.0))
        if self.clock["enabled"] and self.time_left(t) <= 0.0 and m.state in ("GOTO", "RECOVER"):      # (an arm that is out ends its work first)
            return self.finish(t, "the run time is over")
        k = self.core
        if k is not None and k.safety.info.get("limit") == "link lost":
            return                                               # the clock does not run while the motor link is down
        L = self.c
        if (k is not None and L["find_start"] and not k.pose_found and self.competition and m.state in ("GOTO", "RECOVER") and st["kind"] == "goto_waypoint"
                and k.f["camera"] and k.f["ekf"] and m.cfg.get("markers")):
            if m.state == "GOTO":                                # (Stop and Start again on the way: the position is still good, pose_found stays)
                self.looked = True
                m.recovery.find_start(t, again=k.keep.find_pending)
                k.keep.find_pending = False
            return                                               # no clocks and no distances while the position is unknown
        self.cyc_s += c.dt
        self.ctx = c
        if self.cyc_lim is None:
            self.cyc_lim = self.cycle_limit()
        kind, state = st["kind"], m.state
        if kind == "excavate" and state in ("EXC_ARM_UP", "EXC_RETREAT", "SETTLE") and not self.done:
            self.done = True
            self.summary[-1]["dug"] = self.summary[-1]["dug"] or not self.arm_failed
        elif kind == "dump" and state == "SETTLE" and not self.done:
            self.done = True
            self.summary[-1]["dumped"] = True
            if self.berm["enabled"]:
                self.summary[-1].update(share=round(self.landing(), 2), t=round(t - self.t0, 1))
            self._note(f"dumped after {self.cyc_s:.0f} s" + ("" if self.summary[-1]["dug"] else f" (empty: {self.summary[-1]['why']})"), "INFO")
            self._note(f"time so far: {time_text(self.spent.get(int(st.get('cycle', 0)), {}))}", "INFO")
        if not self.late and self.cyc_s > self.cyc_lim:
            self.late = True
            self._note(f"over the {self.cyc_lim:.0f} s cycle limit at {m.step_text()}")
        if kind != "goto_waypoint" or not self.competition or state not in ("GOTO", "RECOVER"):
            return
        if st.get("look"):
            if state == "GOTO" and (self.looks or t > self.check_until):
                m._next(t, "tag stop done" if self.looks else "tag stop not reached in time")
            return
        if st["phase"] == "reloc" and self.berm["enabled"]:
            known = self.pose_std() <= self.std_ok()
            if (known or t > self.check_until) and state == "GOTO":
                self._note(f"position known again (+-{self.pose_std():.2f} m)" if known else f"no start tag seen in time (+-{self.pose_std():.2f} m): going on to the berm", "INFO" if known else "WARN")
                m._next(t, "position check over")
            return
        if st.get("runup") and state == "GOTO":
            p, w, r = self._pose(), self._wp("z_dump"), self._wp("z_dump_in")
            if p is not None and (math.dist(p[:2], (r["x"], r["y"])) < r["tol_m"] or (math.dist(p[:2], (w["x"], w["y"])) > 0.3
                                  and abs(wrap(math.atan2(w["y"] - p[1], w["x"] - p[0]) - w["yaw"])) < math.radians(float(self.berm["run_up_skip_deg"])))):
                return m._next(t, "lined up with the berm")
        if st["phase"] == "reloc":
            if self.pose_std() < float(L["reloc_done_std_m"]) and state == "GOTO":
                self._note(f"position known again (+-{self.pose_std():.2f} m)", "INFO")
                m._next(t, "tags seen")
            return
        if self.bank:
            self.leg_s += c.dt
            if st["phase"] == "dig" and not st.get("scoop") and self.clock["enabled"]:
                n = int(st["cycle"])
                if self.clock_short(t, n, 1):
                    why = f"{self.time_left(t):.0f} s left, dig, way back and dump take about {self.cycle_need(1):.0f} s"
                    return self.go_dump(t, why) if n == 0 else self.finish(t, f"cycle {n + 1} cannot be ended: {why}")      # the first trip back counts even empty
            elif st["phase"] == "dig" and not st.get("scoop") and self.bank_short(t):
                return self.go_dump(t, f"time bank: {self.time_left(t):.0f} s left, the dumps need {self.reserve_s():.0f} s")
            if st.get("via"):                                    # on the way to a lane point: only the leg clock, never an arrival at the target
                if self.leg_s > float(L["cycle_s"]) and state == "GOTO":
                    self._lane_failed(t, f"no lane point reached in {self.leg_s:.0f} s")
                return
        wp = self._wp(str(st["target"])[2:])
        d = self._dist(str(st["target"])[2:])
        if wp is None or not math.isfinite(d):
            return
        if not self.looked and state == "GOTO":
            self.looked = True
            b = self.first_tag(t) if L["look_first"] else None
            if b is not None:
                self._note(f"no tag seen yet: turning {math.degrees(b):+.0f} deg to a start tag first, the heading was only set by hand", "INFO")
                m.recovery.first_look(t, b)
                return
        if state == "GOTO" and self._soft_look(c, t, d):
            return
        if st["phase"] == "dig":
            if d < 1.2 and (self.berm["enabled"] or not st.get("scoop")) and state == "GOTO" and m.nav.kind == "point" and m.nav.point is not None and m.nav.point[2] is None:
                m.nav.point = (m.nav.point[0], m.nav.point[1], self.dig_heading(c))
            if d < float(L["near_m"]):
                self.near_s += c.dt
            self.stall_s += c.dt
            if d < self.near_best - 0.25:
                self.near_best, self.stall_s = d, 0.0
            home = self._dist("z_dump")
            back = home / max(float(m.cfg["approach"]["v_max_mps"]) * float(L["return_speed_frac"]), 0.02) + float(L["return_extra_s"])
            stall_lim = float(L["far_stall_s"]) + float(L["far_stall_s_per_m"]) * max(0.0, self.near_best - 8.0)      # far away a detour takes longer (16 m: 108 s)
            if self.bank and not st.get("scoop"):
                if self.near_s > float(L["stuck_s"]):
                    why, self.near_s = f"stuck near the excavation point for {self.near_s:.0f} s", 0.0
                    return self.leg_blocked(t, why, d)
                if self.stall_s > stall_lim:
                    return self.leg_blocked(t, f"not getting closer to the excavation point for {self.stall_s:.0f} s ({self.near_best:.1f} m away at best)", d)
                if self.leg_s > self.cyc_lim - back:
                    return self.leg_blocked(t, f"{self.leg_s:.0f} s on this leg and the way back needs about {back:.0f} s", d)
            else:
                if self.near_s > float(L["stuck_s"]):
                    return self.go_dump(t, f"stuck near the excavation point for {self.near_s:.0f} s")
                if self.stall_s > stall_lim:
                    return self.go_dump(t, f"not getting closer to the excavation point for {self.stall_s:.0f} s ({self.near_best:.1f} m away at best)")
                if self.cyc_s > self.cyc_lim - back and not self.bank:        # (bank: only the leg clock above; a second scoop is a short way)
                    return self.go_dump(t, f"{self.cyc_s:.0f} s used and the way back needs about {back:.0f} s")
        elif st["phase"] == "dump" and self.bank and self.lanes["enabled"]:       # the way back: same "not getting closer" rule, the lane changes
            self.stall_s += c.dt
            if d < self.near_best - 0.25:
                self.near_best, self.stall_s = d, 0.0
            if self.stall_s > float(L["far_stall_s"]) + float(L["far_stall_s_per_m"]) * max(0.0, self.near_best - 8.0):
                return self.leg_blocked(t, f"not getting closer to the dump point for {self.stall_s:.0f} s ({self.near_best:.1f} m away at best)", d)
        elif st["phase"] == "dump" and self.berm["enabled"]:
            self.stall_s += c.dt
            if d < self.near_best - 0.25:
                self.near_best, self.stall_s = d, 0.0
            if self.stall_s > float(L["far_stall_s"]) and state == "GOTO":
                return self._dump_leg_failed(t, f"not getting closer to the dump pose for {self.stall_s:.0f} s")
        if st.get("scoop") and state == "GOTO" and self.scooped is not None:
            p = self._pose()
            if math.dist(p[:2], self.scooped) >= float(st.get("move_m", math.inf)) - 0.03 and self._close_enough(st, wp, d, float(L["accept_margin_m"])):
                self._work_here(t, d)                            # moved far enough: stop here (it is aimed further; Webots: one move was 0.68 m)
                return
        # the safety layer stops the last bit of the way (a wall's margin) and the place is good enough: dig here, waiting does not move the wall
        self.wait_s = self.wait_s + c.dt if k is not None and k.safety.info.get("blocked") else 0.0
        if st["phase"] == "dig" and state == "GOTO" and self.wait_s > float(L["blocked_accept_s"]) and self._close_enough(st, wp, d, float(L["accept_margin_m"])):
            self._note(f"{d:.2f} m from the point (accepted within {wp['tol_m']:g} m) and blocked ({k.safety.info.get('limit')}): working here", "INFO")
            self.wait_s = 0.0
            self._work_here(t, d)                                # (berm: still turns to the dig heading first)
            return
        # close enough for the rules and no longer getting closer: work here instead of fighting for the last centimetres
        if d < self.best - float(L["progress_m"]) or self.best_t is None:
            self.best, self.best_t = min(d, self.best), self.cyc_s
        elif state == "GOTO" and self._close_enough(st, wp, d, float(L["accept_margin_m"])) and self.cyc_s - self.best_t > float(L["no_progress_s"]):
            self._note(f"{d:.2f} m from the point (accepted within {wp['tol_m']:g} m) and not getting closer: working here", "INFO")
            self.best_t = self.cyc_s
            self._work_here(t, d)

    def _close_enough(self, st, wp, d, margin):
        """Inside what the rules accept. Random dig spots: judged from the GIVEN point, and a further scoop must be away from the last one."""
        if st["phase"] == "dig" and "cx" in wp and self.dig_cfg["method"] == "spot":
            p = self._pose()
            d = math.hypot(wp["cx"] - p[0], wp["cy"] - p[1])
            if st.get("scoop") and self.scooped is not None and math.hypot(p[0] - self.scooped[0], p[1] - self.scooped[1]) < 0.5 * float(self.dig_cfg["move_m"]):
                return False
        return d <= float(wp["tol_m"]) - margin

    def first_tag(self, t):
        """Bearing (rad, robot frame) of the start tag that needs the smallest turn; None when tags were seen just now or none is near enough.
        A start heading set by hand is several degrees off, and 8 m further that is 1 m to the side (Webots, Nav2 seed 2: 7.7 deg)."""
        k, p = self.core, self._pose()
        if k is None or p is None or sum(1 for f in k.tag_fixes if t - f[0] < 5.0 and (len(f) < 7 or f[6])) >= 8:
            return None
        out, cc = [], self.m.cfg["camera"]
        pitch, lens = math.radians(float(cc["pitch_deg"])), float(cc.get("x_m", 0.0))
        up, down = math.tan(math.atan2(k.cam.cy, k.cam.fy) - pitch), math.tan(-math.atan2(k.cam.height - k.cam.cy, k.cam.fy) - pitch)      # edges of the picture (slopes)
        for v in (self.m.cfg.get("markers") or {}).values():
            dx, dy = v["x"] - p[0], v["y"] - p[1]
            size, mid, d = float(v.get("size_m", 0.2)), float(v.get("center_z", 0.45)) - float(cc["z_m"]), math.hypot(dx, dy)
            half = 0.55 * size                                                        # with a strip of its white border; all of it must be in the picture:
            whole = down * (d - lens) < mid - half and mid + half < up * (d - lens)     # above the lens: not too near, below it: not too far
            if whole and 0.7 < d < float(self.c["tag_view_m"]) and abs(wrap(v["normal_yaw"] - math.atan2(-dy, -dx))) < math.radians(50.0):
                out.append(wrap(math.atan2(dy, dx) - p[2]))
        return min(out, key=abs) if out else None

    def dig_heading(self, c):
        """World heading to dig in: along the nearest known wall, or across the start -> excavation line when no wall is known; of the two
        directions the one with more free floor (map from the sensors + the arena rectangle), then the smaller turn."""
        x, y, yaw = self._pose()
        cfg, rect, w = self.m.cfg, self._rect(), self._wp(str(self.step.get("target"))[2:])
        strip = bool(cfg["mission"]["zones"].get("dig_point")) or not walls_allowed(cfg)
        if strip:                                                 # along the excavation strip = across the way from the start zone, judged at the dig spot
            g, home = dig_xy(cfg), home_xy(cfg)                   # (judged 1.2 m before it, the wall rule took the wrong wall: 64 of 253 recorded digs reached beyond the arena)
            base = math.atan2(g[1] - home[1], g[0] - home[0]) + math.pi / 2
            x, y = (w["x"], w["y"]) if w is not None else (x, y)
        elif rect is not None:
            gx, gy = min(x - rect[0], rect[1] - x), min(y - rect[2], rect[3] - y)
            base = math.pi / 2 if gx < gy else 0.0
        else:
            z = cfg["mission"]["zones"]["excavation"]
            base = math.atan2(float(z["y_m"]), float(z["x_m"])) + math.pi / 2
        need = float(cfg["robot"]["length_m"]) / 2 + float(cfg["mission"]["excavate"]["advance_m"]) + float(cfg["safety"]["margin_m"]) + 0.2

        def score(h):
            return min(self._free(x, y, h, rect, c.grid), need) - 0.02 * abs(wrap(h - yaw))
        best = max((base, base + math.pi), key=score)
        if self._free(x, y, best, rect, c.grid) < need:           # both ways along the wall are short: any direction with room
            more = [base + i * math.pi / 4 for i in range(8)]
            if strip:                                             # a little inwards at most: the bucket has to stay inside the strip and the arena
                more = [base + math.radians(20.0), base + math.radians(160.0)]
            best = max([best] + more, key=score)
        return wrap(best)

    def _free_lane(self, x, y, h, rect, grid):
        """_free for the whole width the safety supervisor keeps clear, not only the middle line: along a slanted wall a front corner is stopped first,
        and the rover then stood 12 s in front of a dig spot it could not reach."""
        hw = float(self.m.cfg["robot"]["width_m"]) / 2 + float(self.m.cfg["safety"]["margin_m"])
        return min(self._free(x - o * math.sin(h), y + o * math.cos(h), h, rect, grid) for o in (0.0, -hw, -0.5 * hw, 0.5 * hw, hw))

    @staticmethod
    def _free(x, y, h, rect, grid, reach=2.0, step=0.05):
        cs, sn, r = math.cos(h), math.sin(h), 0.0
        occ = None if grid is None else grid.occupied()
        while r < reach:
            r += step
            px, py = x + r * cs, y + r * sn
            if rect is not None and not (rect[0] < px < rect[1] and rect[2] < py < rect[3]):
                return r
            if occ is not None and r > 0.2:
                ix, iy = grid.world_to_cell(px, py)
                if 0 <= ix < grid.nx and 0 <= iy < grid.ny and occ[iy, ix]:
                    return r
        return reach

    def go_dump(self, t, why):
        """Leave the dig leg of this cycle: the next step is this cycle's way to the dump point."""
        m, n = self.m, self.step.get("cycle")
        j = next((i for i in range(m.idx, len(m.plan)) if m.plan[i].get("cycle") == n and m.plan[i].get("phase") == "dump"), None)
        if j is None:
            return False
        self.summary[-1]["why"] = why
        self._note(f"{why}: going to dump " + (f"after {self.summary[-1]['scoops'] or 1} scoop(s)" if self.summary[-1]["dug"] else "without digging"))
        m.recovery.cancel()
        digging, m.idx = self.step.get("kind") == "excavate", j
        self.done = False
        m._mech_pending = m._arm_task = None                     # an unanswered ARM_DOWN must not count as the answer to DUMP
        if digging and m.mech_on:
            m._set("RECOVER_ARM", t, f"{why[:60]}: raising the arm before driving")       # then this (new) step
        else:
            m._enter_step(t, why)
        return True

    # ---------------------------------------------------------------- lanes (S2)
    def lane_point(self, i):
        """(x, y) of lane i for this cycle: the middle of the line dump <-> dig point, `offsets_m[i]` to its left, at least wall_m inside the known
        arena. None when the point cannot be placed away from the straight line (clipped to nothing) or the waypoints are missing."""
        a, b = self._wp("z_dump"), self._wp(f"z_dig_{self.step.get('cycle')}")
        if a is None or b is None:
            return None
        dx, dy = b["x"] - a["x"], b["y"] - a["y"]
        n = math.hypot(dx, dy)
        off = float(self.lanes["offsets_m"][i])
        if n < 1e-6:
            return None
        x, y = 0.5 * (a["x"] + b["x"]) - dy / n * off, 0.5 * (a["y"] + b["y"]) + dx / n * off
        rect = self._rect()
        if rect is not None:
            w = float(self.lanes["wall_m"])
            x, y = min(max(x, rect[0] + w), rect[1] - w), min(max(y, rect[2] + w), rect[3] - w)
        if off != 0.0 and math.hypot(x - 0.5 * (a["x"] + b["x"]), y - 0.5 * (a["y"] + b["y"])) < 0.5 * abs(off):
            return None                                          # the wall margin ate the sideways step: this lane is the same as the straight line
        return x, y

    def _reachable(self, a, b):
        """The rover's own planner (terrain planner when it steers, else A*) finds a route a -> b on the grid it has now. True when there is no grid to ask."""
        grid = getattr(self.ctx, "grid", None)
        if grid is None:
            return True
        try:
            if (self.m.cfg.get("terrain") or {}).get("steer", False) and getattr(self.ctx, "trav", None) is not None:
                from .terrain.planner import plan as terrain_plan
                path, _cost, _why = terrain_plan(grid, self.ctx.trav, None, a, b, self.m.cfg)
                if path:
                    return True
            from .lidar_proc import astar
            return astar(grid, a, b) is not None
        except Exception:                                        # advisory: a planner error must not stop the lane change
            return True

    def leg_blocked(self, t, why, d):
        """A dig / dump leg is blocked or too slow (bank on). Near the target: today's small shift of the dig point, once. Otherwise the LANE is
        given up, never the target. d = distance to the target (inf = unknown)."""
        m, st = self.m, self.step
        if st["phase"] == "dump" and self.berm["enabled"] and (d <= float(self.lanes["far_m"]) or not self.lanes["enabled"]):
            return self._dump_leg_failed(t, why)
        if self.bank_short(t) and st["phase"] == "dig" and not self.clock["enabled"]:
            return self.go_dump(t, f"time bank: {self.time_left(t):.0f} s left, the dumps need {self.reserve_s():.0f} s ({why[:60]})")
        near = d <= float(self.lanes["far_m"])
        if near and st["phase"] == "dig" and not st.get("scoop") and self._shift_dig_point(t, why):
            return True
        if near and st["phase"] == "dump" and self.dump_fails < int(self.c["dump_tries"]) - 1:
            self.dump_fails += 1
            self._note(f"way to dump blocked near the point ({why[:80]}): try {self.dump_fails + 1}")
            self.near_best, self.stall_s = math.inf, 0.0
            m._enter_step(t, "dump leg again")
            return True
        self.dump_fails = 0
        return self._lane_failed(t, why)

    def _lane_failed(self, t, why):
        """The lane in use failed on this leg: take the next lane that did not (all used: the list starts again). A via step in progress is dropped."""
        m, st = self.m, self.step
        if st.get("via"):
            del m.plan[m.idx]                                    # the next step is the leg itself
            st = self.step
        offs = list(self.lanes["offsets_m"])
        self.lane_fail.add(self.lane)
        if len(self.lane_fail) >= len(offs) > 1:
            self._note("every lane failed on this leg: starting the list again", "WARN")
            self.lane_fail = {self.lane}
        order = [(self.lane + k) % len(offs) for k in range(1, len(offs) + 1)] if offs else []
        nxt, pt = None, None
        for i in order:
            if i in self.lane_fail:
                continue
            pt = None if float(offs[i]) == 0.0 else self.lane_point(i)
            if float(offs[i]) == 0.0 or pt is not None:
                p, tw = self._pose(), self._wp(str(st["target"])[2:])
                if pt is None or p is None or tw is None or (self._reachable(p[:2], pt) and self._reachable(pt, (tw["x"], tw["y"]))):
                    nxt = i
                    break
            self.lane_fail.add(i)                                # cannot be placed here, or the rover's planner finds no route through it
        self.near_best, self.stall_s, self.leg_s, self.near_s = math.inf, 0.0, 0.0, 0.0
        self.best, self.best_t = math.inf, None
        old, self.lane = self.lane, (self.lane if nxt is None else nxt)
        self.lane_log.append(dict(t=round(t, 1), cycle=st.get("cycle"), phase=st.get("phase"), frm=old, to=self.lane, why=why[:100]))
        if nxt is None or pt is None:
            self._note(f"{why}: the same target again ({self.time_left(t):.0f} s of the run left)" if nxt is None else f"{why}: lane {self.lane} (direct)")
            m._enter_step(t, "lane: direct")
            return True
        name = f"z_lane_{st.get('cycle')}_{st.get('phase')}_{len(self.lane_log)}"
        m.cfg["waypoints"][name] = dict(x=pt[0], y=pt[1], yaw=None, tol_m=float(self.lanes["tol_m"]), pass_through=True)
        m.plan.insert(m.idx, dict(kind="goto_waypoint", target=f"w:{name}", cycle=st.get("cycle"), phase=st["phase"], via=True))
        self._note(f"{why}: other lane {self.lane} (offset {float(offs[self.lane]):+.1f} m) via ({pt[0]:.1f}, {pt[1]:.1f}); the target stays", "WARN")
        m._enter_step(t, "lane changed")
        return True

    def on_skip(self, t, why):
        """The recovery ladder gave up on this step (Mission.skip_target). True = handled here (a zone step is never queued for later)."""
        st, m = self.step, self.m
        if st.get("phase") is None:
            return False
        if self.bank and st.get("via"):
            return self._lane_failed(t, f"lane point not reachable ({why[:60]})")
        if self.bank and st["kind"] == "goto_waypoint" and st["phase"] in ("dig", "dump") and not st.get("scoop"):
            d = self._dist(str(st["target"])[2:])
            if st["phase"] == "dump" and self.berm["enabled"]:
                return self.leg_blocked(t, f"blocked ({why[:60]})", d)
            if st["phase"] == "dump" and not self.lanes["enabled"]:       # no lanes: the same leg again, the cycle is never ended
                self._note(f"way to dump blocked ({why[:80]}): again", "WARN")
                m._enter_step(t, "dump leg again")
                return True
            return self.leg_blocked(t, f"blocked ({why[:80]})", d)
        if st["phase"] == "reloc":
            m._next(t, "could not reach the start tags: straight to dump")
        elif st["kind"] == "excavate":                          # digging itself was given up (too steep here); before 2026-12-23 a crash: no target
            return self.go_dump(t, f"cannot dig here ({why[:80]})")
        elif st["kind"] == "dump":
            m._next(t, f"dump step given up ({why[:60]})")
        elif st["phase"] == "dig":
            if st.get("scoop") or not self._shift_dig_point(t, why):
                return self.go_dump(t, f"the excavation point is blocked ({why[:80]})")
        elif self.berm["enabled"]:
            return self._dump_leg_failed(t, f"blocked ({why[:60]})")
        else:
            self.dump_fails += 1
            if self.dump_fails >= int(self.c["dump_tries"]):
                self.summary[-1]["why"] += " dump point not reached"
                self._note(f"dump point not reached after {self.dump_fails} tries: next cycle", "ERROR")
                m.idx = next((i for i in range(m.idx, len(m.plan)) if m.plan[i].get("cycle") != st["cycle"]), len(m.plan))
                m._enter_step(t, "dump given up")
            else:
                self._note(f"way to dump blocked ({why[:80]}): try {self.dump_fails + 1}")
                m._enter_step(t, "dump leg again")
        return True

    def _shift_dig_point(self, t, why):
        """The dig point of this cycle moves retry_shift_m, nearer the start first, then to its sides (retry_sides_deg, each once per cycle), and the leg starts again. False = not possible."""
        m, st = self.m, self.step
        wp, sp = self._wp(str(st["target"])[2:]), m.cfg["start_pose"]
        if m.cfg["mission"]["zones"].get("dig_point"):
            sp = dict(zip("xy", home_xy(m.cfg)))
        s = float(self.c["retry_shift_m"])
        if self.shift_n == 0:
            self.shift0 = (wp["x"], wp["y"])
        d = math.hypot(sp["x"] - self.shift0[0], sp["y"] - self.shift0[1])
        sides = list(self.c.get("retry_sides_deg", [0.0]))[:None if self.bank else 1]      # direction of each try, seen from the first point towards the start
        if self.shift_n >= len(sides) or s <= 0 or d < 2 * s:
            return False
        ux, uy, a = (sp["x"] - self.shift0[0]) / d, (sp["y"] - self.shift0[1]) / d, math.radians(float(sides[self.shift_n]))
        self.shifted, self.shift_n = True, self.shift_n + 1
        wp["x"] = self.shift0[0] + s * (ux * math.cos(a) - uy * math.sin(a))
        wp["y"] = self.shift0[1] + s * (ux * math.sin(a) + uy * math.cos(a))
        if "cx" in wp and self.dig_cfg["method"] == "spot":     # random spot + shift may be too far from the given point to count
            r, keep = math.hypot(wp["x"] - wp["cx"], wp["y"] - wp["cy"]), float(wp["tol_m"]) - float(self.dig_cfg["keep_in_m"])
            if r > keep > 0:
                wp["x"], wp["y"] = wp["cx"] + (wp["x"] - wp["cx"]) * keep / r, wp["cy"] + (wp["y"] - wp["cy"]) * keep / r
        self._note(f"the excavation point is blocked: try {self.shift_n}: up to {s:.2f} m " + ("nearer the start" if self.shift_n == 1 else "to the side"))
        m._enter_step(t, "dig point moved")
        return True

    def mech_failed(self, what, t):
        if not self.competition:
            return False
        self.arm_failed = True
        self.summary[-1]["why"] = f"mechanism {what}"
        self._note(f"mechanism {what}: carrying on", "ERROR")
        return True

    def on_fault(self, why, t, kind):
        """A stall while digging lifts the arm and goes on, instead of ending the mission at the excavation zone."""
        m = self.m
        if kind != "stall" or not self.competition or self.step.get("kind") != "excavate" or m.state not in ("EXC_ADVANCE", "EXC_RETREAT"):
            return False
        self._note(f"{why} while digging: " + ("lifting the arm" if m.state == "EXC_ADVANCE" else "stopping the retreat"))
        m._set("EXC_ARM_UP" if m.state == "EXC_ADVANCE" else "SETTLE", t, why)
        if self.core is not None:
            self.core.stall_t = 0.0
        return True

    def work_done(self):
        return self.active and self.done

    def advance_blocked(self, c):
        self.block_s = self.block_s + c.dt if (self.active and c.blocked) else 0.0
        return self.block_s > float(self.c["advance_blocked_s"])

    def ladder_owns(self, kind):
        """Explorer mode: the ladder (ladder.py) has done what can be done at this spot. No recovery on top of it and no try counted: on_skip changes
        something else (approach side of the dig point) or drives the leg again, and the ladder goes on with its next round there."""
        return bool(kind == "no_path" and self.active and self.competition and self.step.get("phase") is not None
                    and getattr(getattr(self.core, "ext", None), "lad", None) is not None)

    def no_more_tries(self, kind, n):
        """On the dig leg a blocked spot gets ONE recovery, not the whole ladder; digging on a slope that trips the tilt stop gets two."""
        if self.competition and self.step["kind"] == "excavate" and kind == "tilt":
            return n > 2
        phases = ("dig", "reloc") + (("dump",) if self.bank and self.lanes["enabled"] and self.step["kind"] == "goto_waypoint" else ())
        return self.competition and self.step["phase"] in phases and kind in ("no_path", "stuck", "dither", "stall", "not_found", "lost") and n > 1

    def owns_lost_pose(self):
        return self.active and (self.step["phase"] == "dig" or self.tag_dist() > float(self.c["tag_view_m"]))

    def trusts(self, std):
        """A waypoint leg goes on with a poor pose: standing still or spinning where no tag can be seen never improves it."""
        return self.competition and self.step["kind"] == "goto_waypoint" and std < float(self.c["max_std_m"])
