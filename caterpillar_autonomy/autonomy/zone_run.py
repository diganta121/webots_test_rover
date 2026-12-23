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
"""
import math
import random

from .mathutil import wrap

DEFAULTS = dict(stuck_s=90.0, near_m=2.5, far_stall_s=60.0, far_stall_s_per_m=6.0, cycle_s=400.0, cycle_route_m=16.0, cycle_max_s=900.0, return_speed_frac=0.5, return_extra_s=40.0, no_progress_s=12.0, blocked_accept_s=2.0, progress_m=0.10,
                accept_margin_m=0.08, retry_shift_m=0.25, dump_tries=4, reloc_std_m=0.30, reloc_done_std_m=0.12, reloc_dist_m=1.8,
                max_std_m=2.5, tag_view_m=4.0, advance_blocked_s=1.5, look_first=True, find_start=True, search_drive=False)


DIG = dict(method="advance", scoops=1, move_m=0.5, random_m=0.0, keep_in_m=0.15, arrive_m=0.12, action="EXCAVATE", timeout_s=60.0, hold_s=3.0, seed=None)


class ZoneRun:
    def __init__(self, mission):
        self.m = mission
        self.reset()

    def reset(self):
        self.cyc = None                # cycle number the clock belongs to
        self.cyc_s = 0.0               # seconds of this cycle (manual / dead link not counted)
        self.cyc_lim = None            # its time limit: worked out in the first tick with a known position
        self.near_s = 0.0              # seconds near the dig point without digging, this cycle
        self.near_best, self.stall_s = math.inf, 0.0       # closest so far on this dig leg, seconds since it got closer
        self.shifted = False           # the dig point of this cycle was already moved once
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
        self.scooped = None            # where the last scoop of this cycle was taken
        self.summary = []              # one dict per cycle: what happened (telemetry, scoring)

    # ---------------------------------------------------------------- helpers
    @property
    def c(self):
        return {**DEFAULTS, **((self.m.cfg["mission"].get("zones") or {}).get("limits") or {})}

    @property
    def dig_cfg(self):
        return {**DIG, **((self.m.cfg["mission"].get("zones") or {}).get("dig") or {})}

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

    # ---------------------------------------------------------------- called by the mission
    def on_step(self, t):
        self.done = self.arm_failed = False
        self.block_s = self.wait_s = 0.0
        self.best, self.best_t, self.goal = math.inf, None, None
        st = self.step
        n = st.get("cycle")
        if n is None:
            return
        if n != self.cyc:
            self.cyc, self.cyc_s, self.cyc_lim, self.near_s = n, 0.0, None, 0.0
            self.near_best, self.stall_s = math.inf, 0.0
            self.shifted = self.reloc = self.late = False
            self.dump_fails = 0
            self.summary.append(dict(cycle=n + 1, dug=False, dumped=False, why="", scoops=0))
            self.scooped = None
            if st["phase"] == "dig" and st["kind"] == "goto_waypoint" and self.dig_cfg["method"] == "spot":
                self._random_spot(str(st["target"])[2:])
        if st.get("scoop"):
            self.near_best, self.stall_s = math.inf, 0.0         # a new short way: its own "not getting closer" clock
        if st["phase"] == "dump" and st["kind"] == "goto_waypoint" and not self.reloc and self.competition:
            std = self.pose_std()
            if std > float(self.c["reloc_std_m"]) and self._reloc_point():
                self.reloc = True
                self.m.plan.insert(self.m.idx, dict(kind="goto_waypoint", target="w:z_tags", cycle=n, phase="reloc"))
                self._note(f"position error about {std:.2f} m: passing the start tags before the dump", "INFO")

    def _random_spot(self, name):
        """First dig spot of a cycle: random inside zones.dig.random_m around the given point (evenly over the area)."""
        wp, d = self._wp(name), self.dig_cfg
        if wp is None or "cx" not in wp:
            return
        r = max(0.0, min(float(d["random_m"]), float(wp["tol_m"]) - float(d["keep_in_m"]))) * math.sqrt(self.rng.random())
        a = self.rng.uniform(-math.pi, math.pi)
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
        k, rect = self.core, None
        if (self.m.cfg.get("arena_edge") or {}).get("virtual_walls", True) and k is not None:
            rect = k.edge.rect()
        room = float(self.m.cfg["robot"]["length_m"]) / 2 + float(self.m.cfg["safety"]["margin_m"]) + 0.2
        turn = self.rng.uniform(-math.pi, math.pi)
        dirs = [wrap(turn + i * math.radians(10.0)) for i in range(36)]
        self.rng.shuffle(dirs)
        free = {h: self._free_lane(p[0], p[1], h, rect, c.grid) for h in dirs}
        for f in (1.0, 0.85, 0.7, 0.5):
            for h in dirs:
                x, y = p[0] + f * move * math.cos(h), p[1] + f * move * math.sin(h)
                if math.hypot(x - centre[0], y - centre[1]) <= keep and free[h] >= f * move + room:
                    return x, y, "" if f == 1.0 else " (shorter: a full move leaves the accepted area or has no free floor)"
        inside = [h for h in dirs if math.hypot(p[0] + 0.5 * move * math.cos(h) - centre[0], p[1] + 0.5 * move * math.sin(h) - centre[1]) <= keep]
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
        if st.get("phase") is None:
            return
        k = self.core
        if k is not None and k.safety.info.get("limit") == "link lost":
            return                                               # the clock does not run while the motor link is down
        L = self.c
        if (k is not None and L["find_start"] and not k.pose_found and self.competition and m.state in ("GOTO", "RECOVER") and st["kind"] == "goto_waypoint"
                and k.f["camera"] and k.f["ekf"] and m.cfg.get("markers")):
            if m.state == "GOTO":                                # (Stop and Start again on the way: the position is still good, pose_found stays)
                self.looked = True
                m.recovery.find_start(t)
            return                                               # no clocks and no distances while the position is unknown
        self.cyc_s += c.dt
        if self.cyc_lim is None:
            self.cyc_lim = self.cycle_limit()
        kind, state = st["kind"], m.state
        if kind == "excavate" and state in ("EXC_ARM_UP", "EXC_RETREAT", "SETTLE") and not self.done:
            self.done = True
            self.summary[-1]["dug"] = self.summary[-1]["dug"] or not self.arm_failed
        elif kind == "dump" and state == "SETTLE" and not self.done:
            self.done = True
            self.summary[-1]["dumped"] = True
            self._note(f"dumped after {self.cyc_s:.0f} s" + ("" if self.summary[-1]["dug"] else f" (empty: {self.summary[-1]['why']})"), "INFO")
        if not self.late and self.cyc_s > self.cyc_lim:
            self.late = True
            self._note(f"over the {self.cyc_lim:.0f} s cycle limit at {m.step_text()}")
        if kind != "goto_waypoint" or not self.competition or state not in ("GOTO", "RECOVER"):
            return
        if st["phase"] == "reloc":
            if self.pose_std() < float(L["reloc_done_std_m"]) and state == "GOTO":
                self._note(f"position known again (+-{self.pose_std():.2f} m)", "INFO")
                m._next(t, "tags seen")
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
        if st["phase"] == "dig":
            if d < 1.2 and not st.get("scoop") and state == "GOTO" and m.nav.kind == "point" and m.nav.point is not None and m.nav.point[2] is None:
                m.nav.point = (m.nav.point[0], m.nav.point[1], self.dig_heading(c))
            if d < float(L["near_m"]):
                self.near_s += c.dt
            self.stall_s += c.dt
            if d < self.near_best - 0.25:
                self.near_best, self.stall_s = d, 0.0
            home = self._dist("z_dump")
            back = home / max(float(m.cfg["approach"]["v_max_mps"]) * float(L["return_speed_frac"]), 0.02) + float(L["return_extra_s"])
            if self.near_s > float(L["stuck_s"]):
                return self.go_dump(t, f"stuck near the excavation point for {self.near_s:.0f} s")
            if self.stall_s > float(L["far_stall_s"]) + float(L["far_stall_s_per_m"]) * max(0.0, self.near_best - 8.0):      # far away a detour takes longer (16 m: 108 s)
                return self.go_dump(t, f"not getting closer to the excavation point for {self.stall_s:.0f} s ({self.near_best:.1f} m away at best)")
            if self.cyc_s > self.cyc_lim - back:
                return self.go_dump(t, f"{self.cyc_s:.0f} s used and the way back needs about {back:.0f} s")
        if st.get("scoop") and state == "GOTO" and self.scooped is not None:
            p = self._pose()
            if math.dist(p[:2], self.scooped) >= float(st.get("move_m", math.inf)) - 0.03 and self._close_enough(st, wp, d, float(L["accept_margin_m"])):
                m._after_arrival(t)                              # moved far enough: stop here (it is aimed further; Webots: one move was 0.68 m)
                return
        # the safety layer stops the last bit of the way (a wall's margin) and the place is good enough: dig here, waiting does not move the wall
        self.wait_s = self.wait_s + c.dt if k is not None and k.safety.info.get("blocked") else 0.0
        if st["phase"] == "dig" and state == "GOTO" and self.wait_s > float(L["blocked_accept_s"]) and self._close_enough(st, wp, d, float(L["accept_margin_m"])):
            self._note(f"{d:.2f} m from the point (accepted within {wp['tol_m']:g} m) and blocked ({k.safety.info.get('limit')}): working here", "INFO")
            m._after_arrival(t)
            return
        # close enough for the rules and no longer getting closer: work here instead of fighting for the last centimetres
        if d < self.best - float(L["progress_m"]) or self.best_t is None:
            self.best, self.best_t = min(d, self.best), self.cyc_s
        elif state == "GOTO" and self._close_enough(st, wp, d, float(L["accept_margin_m"])) and self.cyc_s - self.best_t > float(L["no_progress_s"]):
            self._note(f"{d:.2f} m from the point (accepted within {wp['tol_m']:g} m) and not getting closer: working here", "INFO")
            m._after_arrival(t)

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
        if k is None or p is None or sum(1 for f in k.tag_fixes if t - f[0] < 5.0) >= 8:
            return None
        out, cc = [], self.m.cfg["camera"]
        up = math.atan2(k.cam.cy, k.cam.fy) - math.radians(float(cc["pitch_deg"]))      # highest ray of the camera
        for v in (self.m.cfg.get("markers") or {}).values():
            dx, dy = v["x"] - p[0], v["y"] - p[1]
            top = float(v.get("center_z", 0.45)) + 0.5 * float(v.get("size_m", 0.2)) - float(cc["z_m"])
            near = max(0.7, 1.15 * top / math.tan(up)) if up > 0.05 else math.inf       # closer than this its top is cut off
            if near < math.hypot(dx, dy) < float(self.c["tag_view_m"]) and abs(wrap(v["normal_yaw"] - math.atan2(-dy, -dx))) < math.radians(50.0):
                out.append(wrap(math.atan2(dy, dx) - p[2]))
        return min(out, key=abs) if out else None

    def dig_heading(self, c):
        """World heading to dig in: along the nearest known wall, or across the start -> excavation line when no wall is known; of the two
        directions the one with more free floor (map from the sensors + the arena rectangle), then the smaller turn."""
        x, y, yaw = self._pose()
        cfg, rect = self.m.cfg, None
        k = self.core
        if (cfg.get("arena_edge") or {}).get("virtual_walls", True) and k is not None:
            rect = k.edge.rect()
        if rect is not None:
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
            best = max([best] + [base + i * math.pi / 4 for i in range(8)], key=score)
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

    def on_skip(self, t, why):
        """The recovery ladder gave up on this step (Mission.skip_target). True = handled here (a zone step is never queued for later)."""
        st, m = self.step, self.m
        if st.get("phase") is None:
            return False
        if st["phase"] == "reloc":
            m._next(t, "could not reach the start tags: straight to dump")
        elif st["kind"] == "excavate":                          # digging itself was given up (too steep here); before 2026-12-23 a crash: no target
            return self.go_dump(t, f"cannot dig here ({why[:80]})")
        elif st["kind"] == "dump":
            m._next(t, f"dump step given up ({why[:60]})")
        elif st["phase"] == "dig":
            wp, sp = self._wp(str(st["target"])[2:]), m.cfg["start_pose"]
            s = float(self.c["retry_shift_m"])
            d = math.hypot(sp["x"] - wp["x"], sp["y"] - wp["y"])
            if self.shifted or st.get("scoop") or s <= 0 or d < 2 * s:
                return self.go_dump(t, f"the excavation point is blocked ({why[:80]})")
            self.shifted = True
            wp["x"] += (sp["x"] - wp["x"]) / d * s
            wp["y"] += (sp["y"] - wp["y"]) / d * s
            if "cx" in wp and self.dig_cfg["method"] == "spot":     # random spot + shift may be too far from the given point to count
                r, keep = math.hypot(wp["x"] - wp["cx"], wp["y"] - wp["cy"]), float(wp["tol_m"]) - float(self.dig_cfg["keep_in_m"])
                if r > keep > 0:
                    wp["x"], wp["y"] = wp["cx"] + (wp["x"] - wp["cx"]) * keep / r, wp["cy"] + (wp["y"] - wp["cy"]) * keep / r
            self._note(f"the excavation point is blocked: one try up to {s:.2f} m nearer the start")
            m._enter_step(t, "dig point moved")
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

    def no_more_tries(self, kind, n):
        """On the dig leg a blocked spot gets ONE recovery, not the whole ladder; digging on a slope that trips the tilt stop gets two."""
        if self.competition and self.step["kind"] == "excavate" and kind == "tilt":
            return n > 2
        return self.competition and self.step["phase"] in ("dig", "reloc") and kind in ("no_path", "stuck", "dither", "stall", "not_found", "lost") and n > 1

    def owns_lost_pose(self):
        return self.active and (self.step["phase"] == "dig" or self.tag_dist() > float(self.c["tag_view_m"]))

    def trusts(self, std):
        """A waypoint leg goes on with a poor pose: standing still or spinning where no tag can be seen never improves it."""
        return self.competition and self.step["kind"] == "goto_waypoint" and std < float(self.c["max_std_m"])
