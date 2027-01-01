"""Description of the state machines for the dashboard Behaviour tab (drawn as SVG / HTML from this data).

THE SPEC CANNOT DRIFT FROM THE CODE: tests/test_fsm.py reads navigator.py and mission.py (constants, string states, every state a
line of code can assign) and fails when a state is missing here or has no edge into it; a simulated search (tag hidden at first)
records the transition timeline and the test fails when two consecutive entries are not an edge of this spec.

Navigator: one NODE at any time (`Navigator.node()`): the approach modes (VISUAL MAP BLIND ALIGN AVOID), the end states (ARRIVED
NO_PATH NOT_FOUND TURN_FAULT), START (a target was just given) and the search sub-states (RETRACE SEARCH_AIM SEARCH_DWELL SEARCH_SWEEP
SEARCH_TURN MOVE_TURN RECOVER_MOVE GOTO_SPOT). Mission: one state at any time (`Mission.state`); the step kinds of the plan choose the
state after a step ends, drawn through the virtual node ENTER_STEP.

The TRANSITIONS are code (navigator.py / mission.py) and safety relevant: shown, not editable. What drives them can be edited: the
thresholds named in `params` of each edge (existing config keys, live like the sliders), the order of the recovery strategies and the
mission plan (steps and their fields). Edge labels contain {config.path} placeholders; the page fills them with the live values.

Edge fields: id, frm / to (a node id, a list of node ids or a group "@ANY" / "@SEARCH" / "@APPROACH"), label, params, kind:
  ""            an ordinary edge
  "any"         from every node (not drawn as a line)
  "unreachable" the code sets the state but overwrites it in the same cycle (see NOTE in navigator._plan_avoid); shown dashed
  "guard"       from every pivot / turn (the turn guard); listed, not drawn as many lines
"""
from . import navigator as nv
from .mission import STEP_FIELDS, STEP_KINDS
from . import mission as ms

# (path, label, min, max, step, unit): every editable threshold of the navigator diagram. Ranges are enforced by the server.
NAV_PARAMS = {
    "approach.turn_only_deg": ("Pivot when the bearing is above", 10, 90, 1, "deg"),
    "approach.turn_exit_frac": ("... and stop pivoting below this fraction of it", 0.3, 0.95, 0.05, ""),
    "approach.max_blind_s": ("Blind approach: longest time without seeing the tag", 0, 60, 1, "s"),
    "approach.max_blind_dist_m": ("Blind approach: only if the stand-off was this close at the last sight", 0, 6, 0.1, "m"),
    "approach.hold_s": ("Keep steering on the estimate through detection flicker", 0, 5, 0.1, "s"),
    "approach.v_max_mps": ("Approach speed limit", 0.05, 0.5, 0.01, "m/s"),
    "mission.arrival_tol_m": ("Arrival tolerance (distance to the stand-off)", 0.03, 0.5, 0.01, "m"),
    "mission.heading_tol_deg": ("Arrival tolerance (heading)", 1, 20, 1, "deg"),
    "lidar.avoid_trigger_s": ("Blocked this long before avoiding", 0.1, 5, 0.1, "s"),
    "lidar.avoid_timeout_s": ("No path this long = NO_PATH", 2, 60, 1, "s"),
    "lidar.avoid_backoff_after_s": ("Blocked this long while avoiding: back off", 0.5, 10, 0.1, "s"),
    "lidar.avoid_backoff_m": ("Back-off distance", 0.05, 1.0, 0.05, "m"),
    "lidar.escape.pivot_deg": ("Escape: first pivot toward the freer side", 15, 90, 5, "deg"),
    "lidar.escape.forward_m": ("Escape: forward creep after each pivot", 0.05, 1.0, 0.05, "m"),
    "lidar.escape.rungs": ("Escape: pivot + creep rungs before NO_PATH", 1, 8, 1, ""),
    "lidar.escape.blocked_s": ("Escape: the corridor holding a rung this long ends it", 0.2, 3.0, 0.1, "s"),
    "lidar.escape.rung_timeout_s": ("Escape: one rung at most", 2, 30, 1, "s"),
    "approach.blocked_cycles": ("Blocked this many times at one spot = stop the cycle (0 = off)", 0, 10, 1, ""),
    "approach.blocked_arrive_m": ("... and count as arrived this close to the stand-off", 0, 1.5, 0.05, "m"),
    "search.look_s": ("Look pause after aiming", 0, 2, 0.05, "s"),
    "search.dwell_s": ("Stepped mode: pause between turn steps", 0, 2, 0.05, "s"),
    "search.max_sweep_deg": ("One full look-around", 90, 720, 10, "deg"),
    "search.scan_first_deg": ("First look-around of a mission: full turn", 180, 720, 10, "deg"),
    "search.scan_first": ("First tag of a mission: turn one full circle first", None, None, None, "switch"),
    "search.spin_cap_deg": ("Turning limit per spot (hard maximum 720)", 180, 720, 30, "deg"),
    "search.spot_reset_m": ("Distance that resets the turning budget", 0.2, 3, 0.1, "m"),
    "search.max_recoveries": ("Give up after N recoveries (0 = never)", 0, 40, 1, ""),
    "search.max_time_s": ("Total search time limit (0 = none)", 0, 600, 5, "s"),
    "search.pivot_stall_s": ("Pivot without rotation: give up after (0 = off)", 0, 10, 0.5, "s"),
    "search.heading_tol_deg": ("Aim tolerance", 1, 20, 1, "deg"),
    "ai.min_conf": ("AI: least model confidence to act on a 'marker in view' answer", 0.0, 1.0, 0.05, ""),
    "ai.max_legs": ("AI: most legs toward model answers per target", 0, 20, 1, ""),
    "ai.leg_m": ("AI: leg length toward the board", 0.2, 3.0, 0.1, "m"),
    "ai.leg_speed_mps": ("AI: leg speed", 0.05, 0.4, 0.01, "m/s"),
    "search.sweep_rate_rad_s": ("Sweep speed", 0.1, 1.5, 0.05, "rad/s"),
    "search.min_frames_in_view": ("A tag crossing the view must be in this many camera frames (limits the sweep speed)", 1, 10, 1, ""),
    "search.recover_step_m": ("Step recovery: move this far", 0.1, 2.0, 0.1, "m"),
    "search.hint_leg_m": ("Step recovery with a hint: at most this far toward the tag", 0.5, 4.0, 0.1, "m"),
    "search.spot_speed_mps": ("Driving speed between look-around spots", 0.05, 0.3, 0.01, "m/s"),
    "search.retrace": ("Retrace our own path when the tag is lost", None, None, None, "switch"),
}

RECOVERY_LABELS = {
    "vantage": "Vantage point in front of the remembered tag",
    "open_space": "Open space nearby (away from walls and rocks)",
    "explore": "Explore: the spot that shows the most unseen floor",
    "step_move": "Fixed step: turn and move a short way, then look again",
}

# ---------------------------------------------------------------------------------------------------------------- navigator
SEARCH_IDS = list(nv.SEARCH_NODES)                                   # RETRACE SEARCH_AIM SEARCH_DWELL SEARCH_SWEEP SEARCH_TURN MOVE_TURN RECOVER_MOVE GOTO_SPOT
APPROACH_IDS = [nv.VISUAL, nv.MAP, nv.BLIND, nv.ALIGN, nv.AVOID, nv.ESCAPE, nv.UNBLOCK]
END_IDS = [nv.ARRIVED, nv.NO_PATH, nv.NOT_FOUND, nv.TURN_FAULT]
NAV_IDS = [nv.IDLE, nv.START] + APPROACH_IDS + END_IDS + SEARCH_IDS
GROUPS = {"@ANY": NAV_IDS, "@SEARCH": SEARCH_IDS, "@APPROACH": APPROACH_IDS}

# (id, label, group, overview x, y, search-view x, y, one line of what the rover does there)
_NODES = [
    (nv.IDLE, "IDLE", "end", None, None, None, None, "No target yet (before the first Start)."),
    (nv.START, "START", "start", 70, 110, None, None,
     "A target was just given (a new mission step, a waypoint, or Retry). Nothing is decided yet: the next cycle looks for the tag / the map point, or starts a search."),
    (nv.VISUAL, "VISUAL", "approach", 235, 110, None, None,
     "The camera sees the tag (or saw it within approach.hold_s). The rover drives to the stand-off point in front of it: speed from a braking curve, steering by a PID on the bearing; it pivots on the spot first when the tag is far to the side."),
    (nv.MAP, "MAP", "approach", 400, 110, None, None,
     "The tag is not in view but the pose filter is trusted: the rover steers to the stand-off point known from the map (or to a task point / waypoint)."),
    (nv.BLIND, "BLIND", "approach", 565, 110, None, None,
     "The tag has been out of view longer than hold_s: the rover finishes the approach on its own estimate (dead reckoning), for up to approach.max_blind_s and only if it was close when it last saw the tag."),
    (nv.ALIGN, "ALIGN", "approach", 730, 110, None, None,
     "Inside the arrival tolerance of the stand-off point: the rover turns on the spot until it faces the tag squarely."),
    (nv.ARRIVED, "ARRIVED", "end", 905, 110, None, None, "Stand-off reached with the heading inside the tolerance. The mission goes on (hold, then the next step)."),
    (nv.AVOID, "AVOID", "approach", 650, 255, None, None,
     "Something blocks the way. The rover follows a path around it (A* on the occupancy grid, or the terrain planner with terrain.steer); "
     "blocked at close range with no path: ESCAPE (or, with lidar.escape off, a back-off onto floor seen free)."),
    (nv.ESCAPE, "ESCAPE", "approach", 650, 360, None, None,
     "Blocked by the safety corridor and no path from here. Never reverses: pivot toward the freer side (lidar.escape.pivot_deg), creep forward "
     "(forward_m) if the front is clear, replan; the sides alternate and the pivot grows; the blocking spot stays a grid obstacle for "
     "cooldown_s. A path -> AVOID, the straight way free -> the approach, all rungs used -> NO_PATH (the mission's recovery)."),
    (nv.UNBLOCK, "UNBLOCK", "approach", 400, 255, None, None,
     "Explorer mode (Nav2 drives): the way is blocked. One ladder, each rung once per spot and only when it can help: another route round the marked spot, "
     "back out over known ground, a small turn to look again (level ground only), farther back, creep, the other way (explorer.ladder). Then the route is driven again."),
    (nv.NO_PATH, "NO_PATH", "end", 905, 255, None, None,
     "No path to the goal for lidar.avoid_timeout_s (the goal point is inside an obstacle, or the rover is walled in): the mission faults, Retry once it is clear. Before the fix the rover cycled MAP -> AVOID -> 'went around' forever (fuzz case 28)."),
    (nv.TURN_FAULT, "TURN_FAULT", "end", 905, 360, None, None,
     "A closed-loop turn went the wrong way or far too far (turn guard). The rover stops and the mission faults: check the turn calibration."),
    (nv.NOT_FOUND, "NOT_FOUND", "end", 905, 460, None, None,
     "The search gave up (too many recoveries, the time limit, or no look-around spot is left). The mission faults; Retry searches again."),
    (nv.RETRACE, "RETRACE", "search", None, None, 110, 130,
     "The tag was seen on this leg and is lost: drive back along our own breadcrumbs to where it was last seen."),
    (nv.SCAN, "SCAN (first turn)", "search", None, None, 110, 400,
     "First look-around of a mission (search.scan_first): pivot one FULL turn (scan_first_deg) on the spot, even when the target is seen, so every marker is remembered; then aim at the target's remembered bearing."),
    (nv.AIM, "AIM", "search", None, None, 110, 270,
     "Turn toward where the map / memory says the tag is, a bit early, so the sweep reaches it soon. Counts against the turning budget of this spot."),
    (nv.DWELL, "DWELL", "search", None, None, 400, 200,
     "Stand still and look for look_s (dwell_s when stepping), so the camera frame is sharp."),
    (nv.SWEEP, "SWEEP", "search", None, None, 690, 130,
     "Continuous one-direction turn; the speed never lets the tag cross the view in fewer than min_frames_in_view camera frames. Counts against the turning budget."),
    (nv.TURN, "TURN (stepped)", "search", None, None, 690, 270,
     "Stepped mode (search.mode = stepped): turn a fraction of the field of view, dwell, repeat."),
    (nv.MOVE_TURN, "MOVE_TURN", "search", None, None, 520, 440,
     "Step recovery, part 1: turn toward the expected direction (or alternately left / right when there is no hint) before moving a short way."),
    (nv.RMOVE, "RECOVER_MOVE", "search", None, None, 770, 440,
     "Step recovery, part 2: drive the short step straight ahead (recover_step_m), then look around again."),
    (nv.AI_AIM, "AI_AIM", "search", None, None, 400, 340,
     "AI branch: a vision-language model says a marker board is in view at a bearing (ai.min_conf, each answer used once, at most ai.max_legs times per target): turn there (guarded turn), then drive a short leg (ai.leg_m) toward it, steering on newer answers; the tag decoder takes over as soon as it reads the tag."),
    (nv.GOTO_SPOT, "GOTO_SPOT", "search", None, None, 230, 440,
     "A full look-around found nothing: drive to the next look-around spot (vantage point / open space / explore spot), then look around there."),
]

_ENTRY = [nv.START] + APPROACH_IDS


def _E(frm, to, label, params=(), kind="", id=None, bend=0.0):
    return dict(id=id or (f"{frm}>{to}" if isinstance(frm, str) and isinstance(to, str) else None), frm=frm, to=to, label=label,
                params=list(params), kind=kind, bend=bend)


def _edges():
    A, S = nv, SEARCH_IDS
    E = _E
    ed = [
        # ---- a new target
        E("@ANY", nv.START, "a new target is given (mission step begins, next waypoint, Retry)", [], "any", "any>START"),
        E(nv.START, nv.VISUAL, "the tag is in the first frame"),
        E(nv.START, nv.MAP, "no tag in view; the pose is trusted and the map (or a task point) gives the stand-off point"),
        E(nv.START, nv.ALIGN, "already inside the arrival tolerance of the stand-off point ({mission.arrival_tol_m} m)", ["mission.arrival_tol_m"]),
        E(nv.START, nv.ARRIVED, "pass-through waypoint: already at / past it"),
        # ---- approach: where the target estimate comes from
        E(nv.VISUAL, nv.BLIND, "tag not seen for {approach.hold_s} s: keep steering on the estimate, up to {approach.max_blind_s} s if it was within {approach.max_blind_dist_m} m when last seen",
          ["approach.hold_s", "approach.max_blind_s", "approach.max_blind_dist_m"]),
        E(nv.VISUAL, nv.MAP, "tag not seen for {approach.hold_s} s and the pose filter is trusted: use the map's stand-off point", ["approach.hold_s"]),
        E(nv.MAP, nv.VISUAL, "tag seen"),
        E(nv.BLIND, nv.VISUAL, "tag seen again"),
        E(nv.BLIND, nv.MAP, "the pose filter is trusted again: the map takes over"),
        # ---- approach: arriving
        E([nv.VISUAL, nv.MAP, nv.BLIND], nv.ALIGN, "distance to the stand-off point < {mission.arrival_tol_m} m", ["mission.arrival_tol_m", "approach.v_max_mps"], "", "approach>ALIGN"),
        E(nv.ALIGN, nv.ARRIVED, "|heading error| < {mission.heading_tol_deg} deg (or the final turn made no rotation for {search.pivot_stall_s} s: accepted)",
          ["mission.heading_tol_deg", "search.pivot_stall_s"]),
        E(nv.ALIGN, [nv.VISUAL, nv.MAP, nv.BLIND], "pushed away: distance > 2 x {mission.arrival_tol_m} m, aligning stops and the approach goes on", ["mission.arrival_tol_m"], "", "ALIGN>approach"),
        E([nv.VISUAL, nv.MAP, nv.BLIND], nv.ARRIVED, "pass-through waypoint reached or passed (no stop, the mission switches to the next one at once)", [], "", "approach>ARRIVED"),
        E([nv.VISUAL, nv.MAP, nv.BLIND, nv.AVOID], nv.ARRIVED, "stand-off point blocked by an obstacle: blocked {approach.blocked_cycles} times at the same spot with no progress, within {approach.blocked_arrive_m} m of it: stop here (arrived_by 'blocked')",
          ["approach.blocked_cycles", "approach.blocked_arrive_m"], "", "approach>ARRIVED(blocked)"),
        # ---- avoidance
        E([nv.VISUAL, nv.MAP, nv.BLIND, nv.ALIGN], nv.AVOID, "path blocked for {lidar.avoid_trigger_s} s (LiDAR map / safety corridor): plan a way around; or blocked {lidar.avoid_backoff_after_s} s with no path: back off, then plan",
          ["lidar.avoid_trigger_s", "lidar.avoid_backoff_after_s", "lidar.avoid_backoff_m"], "", "approach>AVOID"),
        E(S, nv.AVOID, "target found again while the way ahead is blocked (blocked time kept from before)", [], "", "search>AVOID"),
        E(nv.AVOID, nv.VISUAL, "path finished, or avoid time over 4 x {lidar.avoid_timeout_s} s, or the pose / map is lost: back to the approach", ["lidar.avoid_timeout_s"]),
        # ---- escape (v11 phase 3): blocked at close range with no path, forwards only
        E([nv.VISUAL, nv.MAP, nv.BLIND, nv.ALIGN], nv.ESCAPE, "blocked {lidar.avoid_backoff_after_s} s by the safety corridor and no A* path from here "
          "(lidar.escape.enabled): pivot toward the freer side, then creep forward", ["lidar.avoid_backoff_after_s", "lidar.escape.pivot_deg", "lidar.escape.forward_m"],
          "", "approach>ESCAPE"),
        E(nv.AVOID, nv.ESCAPE, "blocked {lidar.avoid_backoff_after_s} s at close range while following the path: escape forwards instead of backing off",
          ["lidar.avoid_backoff_after_s"]),
        E(S, nv.ESCAPE, "target found again while an escape was under way (the ladder goes on)", [], "", "search>ESCAPE"),
        E(nv.ESCAPE, nv.AVOID, "after a rung (pivot or forward creep) a path around opened up: follow it"),
        E(nv.ESCAPE, nv.VISUAL, "after a rung the straight way to the goal is free, or the pose / map is lost, or the escape was interrupted: back to the approach"),
        E(nv.ESCAPE, nv.NO_PATH, "all {lidar.escape.rungs} rungs tried (pivots both ways, forward creeps), still blocked with no path: the mission's recovery takes over",
          ["lidar.escape.rungs", "lidar.escape.blocked_s", "lidar.escape.rung_timeout_s"]),
        E([nv.VISUAL, nv.MAP, nv.BLIND, nv.ALIGN, nv.AVOID], nv.NO_PATH,
          "no A* path to the goal for {lidar.avoid_timeout_s} s, counted across back-offs and replans (the goal is inside an obstacle or walled in): the mission faults, Retry continues",
          ["lidar.avoid_timeout_s"], "", "approach>NO_PATH"),
        E([nv.VISUAL, nv.MAP, nv.BLIND, nv.AVOID], nv.NO_PATH, "blocked {approach.blocked_cycles} times at the same spot with no progress toward the goal (hand-overs to AVOID / ESCAPE), further than {approach.blocked_arrive_m} m from it: the goal is blocked, the mission faults",
          ["approach.blocked_cycles", "approach.blocked_arrive_m"], "", "approach>NO_PATH(cycle)"),
        E(nv.MAP, nv.UNBLOCK, "explorer mode: the safety check stops the rover explorer.ladder.blocked_s, or Nav2 aborted / went silent and our own driver cannot take over (the body would touch something, no route): the ladder starts",
          [], "", "explorer>UNBLOCK"),
        E(S, nv.UNBLOCK, "explorer mode: the target is found again (pose trusted again) and the way is blocked at once", [], "", "search>UNBLOCK"),
        E(nv.UNBLOCK, nv.MAP, "a rung has changed something (another route, another place, another view): the driver of this leg (Nav2 or our own, explorer.handover) goes on"),
        E(nv.UNBLOCK, [nv.VISUAL, nv.ALIGN], "the tag is in view, or the goal is within the tolerance: the approach goes on"),
        E(nv.UNBLOCK, nv.ARRIVED, "within the tolerance of the goal, facing it"),
        E(nv.UNBLOCK, nv.NO_PATH, "every rung was used at this spot: the mission changes something else (approach side of the dig point, the leg again)", [], "",
          "explorer ladder>NO_PATH"),
        E(nv.MAP, nv.NO_PATH, "explorer mode (nav:=explorer): Nav2 failed this leg explorer.max_fails times, or sent no velocity for "
          "explorer.silent_s after the goal: the mission faults, Retry continues", [], "", "explorer>NO_PATH"),
        # ---- closed-loop turn guard
        E([nv.VISUAL, nv.MAP, nv.BLIND, nv.ALIGN, nv.ESCAPE, nv.SCAN, nv.AIM, nv.SWEEP, nv.TURN, nv.MOVE_TURN, nv.AI_AIM], nv.TURN_FAULT,
          "turn guard: the measured rotation has the wrong sign (> 10 deg) or the pivot turned more than the goal + 45 deg", [], "guard", "turn_guard>TURN_FAULT"),
        # ---- target lost: a new search starts
        E([nv.VISUAL, nv.BLIND, nv.ALIGN, nv.AVOID, nv.ESCAPE], nv.RETRACE,
          "target lost for good (not seen for {approach.hold_s} s and the blind limits are used up) and it was seen on this leg: retrace the breadcrumbs ({search.retrace})",
          ["approach.hold_s", "approach.max_blind_s", "approach.max_blind_dist_m", "search.retrace"], "", "lost>RETRACE"),
        E([nv.START] + [nv.VISUAL, nv.BLIND, nv.ALIGN, nv.AVOID, nv.ESCAPE], nv.AIM,
          "no usable target; the map / memory says where the tag is: aim there first, then sweep", ["approach.hold_s"], "", "lost>SEARCH_AIM"),
        E(nv.START, nv.SCAN, "first tag of the mission and search.scan_first is on: turn one full circle before anything else", ["search.scan_first", "search.scan_first_deg", "search.sweep_rate_rad_s"], "", "START>SEARCH_SCAN"),
        E(nv.SCAN, nv.AIM, "full turn done (or the spot's turning budget used up) and the map / memory now says where the target is: aim there first", ["search.scan_first_deg", "search.spin_cap_deg"], "", "SCAN>SEARCH_AIM"),
        E(nv.SCAN, nv.SWEEP, "full turn done and no hint where the target is (search.mode = continuous): sweep on", [], "", "SCAN>SEARCH_SWEEP"),
        E(nv.SCAN, nv.TURN, "full turn done and no hint, search.mode = stepped", [], "", "SCAN>SEARCH_TURN"),
        E(_ENTRY, nv.SWEEP, "no usable target and no hint (search.mode = continuous): sweep in one direction", [], "", "lost>SEARCH_SWEEP"),
        E(_ENTRY, nv.TURN, "no usable target and no hint, search.mode = stepped: turn / look / turn", [], "", "lost>SEARCH_TURN"),
        # ---- search
        E(nv.RETRACE, nv.DWELL, "breadcrumbs finished, or blocked (safety stop), or no pose: look around here"),
        E(nv.AIM, nv.DWELL, "heading within {search.heading_tol_deg} deg of the aim point (stop early by the measured lag), or 12 s, or the turn cap", ["search.heading_tol_deg"]),
        E(nv.DWELL, nv.SWEEP, "looked for {search.look_s} s (continuous mode)", ["search.look_s", "search.sweep_rate_rad_s", "search.min_frames_in_view"]),
        E(nv.DWELL, nv.TURN, "looked for {search.dwell_s} s (stepped mode)", ["search.dwell_s"]),
        E(nv.TURN, nv.DWELL, "turned one step (a fraction of the field of view), or it timed out", ["search.heading_tol_deg"]),
        E([nv.AIM, nv.SWEEP, nv.TURN], nv.GOTO_SPOT,
          "look-around finished without the tag ({search.max_sweep_deg} deg looked at, or {search.spin_cap_deg} deg turned at this spot, or a pivot made no rotation for {search.pivot_stall_s} s): "
          "recovery n+1, a spot is planned in the order of search.recovery_order",
          ["search.max_sweep_deg", "search.spin_cap_deg", "search.pivot_stall_s", "search.spot_reset_m", "search.spot_speed_mps"], "", "recover>GOTO_SPOT"),
        E([nv.AIM, nv.SWEEP, nv.TURN], nv.MOVE_TURN,
          "same trigger, but no spot is available and step_move is on: turn toward the hint (or zig-zag) and move {search.recover_step_m} m",
          ["search.recover_step_m", "search.hint_leg_m"], "", "recover>MOVE_TURN"),
        E(nv.MOVE_TURN, nv.RMOVE, "turn done and the step is longer than 5 cm: drive it", ["search.heading_tol_deg"]),
        E(nv.MOVE_TURN, nv.DWELL, "turn done and no move needed: look around again"),
        E(nv.RMOVE, nv.DWELL, "moved the step length, or blocked: look around again"),
        E(nv.GOTO_SPOT, nv.AIM, "arrived at the spot (or blocked / time-out): a fresh look-around, aiming at the expected bearing first (a hint exists)", ["search.spot_speed_mps"], "", "GOTO_SPOT>SEARCH_AIM"),
        E(nv.GOTO_SPOT, nv.SWEEP, "arrived at the spot (or blocked / time-out): a fresh look-around, no hint: sweep", [], "", "GOTO_SPOT>SEARCH_SWEEP"),
        E(nv.GOTO_SPOT, nv.TURN, "arrived at the spot, stepped mode, no hint", [], "", "GOTO_SPOT>SEARCH_TURN"),
        E([nv.AIM, nv.SWEEP, nv.TURN], nv.NOT_FOUND, "more than {search.max_recoveries} recoveries, or no spot is left and step_move is off", ["search.max_recoveries"], "", "recover>NOT_FOUND"),
        E("@SEARCH", nv.NOT_FOUND, "searching for longer than {search.max_time_s} s", ["search.max_time_s"], "", "search>NOT_FOUND"),
        # ---- ai branch: VLM search guide
        E([nv.DWELL, nv.SWEEP, nv.TURN, nv.AIM], nv.AI_AIM, "a new VLM answer: marker board in view at a bearing inside the field of view, confidence >= {ai.min_conf}, "
          "fewer than {ai.max_legs} legs on this target, turn budget left", ["ai.min_conf", "ai.max_legs"], "", "search>AI_AIM"),
        E(nv.AI_AIM, nv.DWELL, "leg of {ai.leg_m} m driven, blocked, time-out, two answers without the board, or the turn cap: look around here", ["ai.leg_m", "ai.leg_speed_mps"]),
        # ---- target found again
        E("@SEARCH", nv.VISUAL, "tag seen again (it must be in view in {search.min_frames_in_view} camera frames during a sweep)", ["search.min_frames_in_view"], "", "search>VISUAL"),
        E("@SEARCH", nv.MAP, "the map (pose trusted) or a task point gives the target again", [], "", "search>MAP"),
        E("@SEARCH", nv.ALIGN, "found again inside the arrival tolerance", [], "", "search>ALIGN"),
        E("@SEARCH", nv.ARRIVED, "pass-through waypoint reached while searching", [], "", "search>ARRIVED"),
    ]
    return ed


def _norm_edges():
    out, seen = [], set()
    for e in _edges():
        if e["id"] is None:
            e["id"] = f"{e['frm']}>{e['to']}"
        assert e["id"] not in seen, f"duplicate edge id {e['id']}"
        seen.add(e["id"])
        out.append(e)
    return out


EDGES = _norm_edges()


def expand(edge):
    """The (frm, to) node pairs of an edge (lists and groups expanded)."""
    def ids(x):
        if isinstance(x, (list, tuple)):
            return [i for y in x for i in ids(y)]
        return list(GROUPS.get(x, [x]))
    return [(a, b) for a in ids(edge["frm"]) for b in ids(edge["to"]) if a != b]


def label_paths():
    """Config paths used in {placeholders} of the edge labels (shown live next to the thresholds)."""
    import re
    out = set()
    for e in EDGES + MISSION_STATE_EDGES:
        out.update(re.findall(r"\{([^}]+)\}", e["label"]))
    return sorted(out)


def nav_pairs():
    """set of (frm, to) pairs that are edges of the navigator diagram."""
    return {p for e in EDGES for p in expand(e)}


def nav_spec():
    nodes = [dict(id=i, label=l, group=g, x=x, y=y, sx=sx, sy=sy, desc=d) for (i, l, g, x, y, sx, sy, d) in _NODES]
    edges = [dict(e, pairs=[list(p) for p in expand(e)] if e["kind"] != "any" else []) for e in EDGES]
    return dict(nodes=nodes, edges=edges, groups=GROUPS, params={k: dict(zip(("label", "min", "max", "step", "unit"), v)) for k, v in NAV_PARAMS.items()},
                recovery_labels=RECOVERY_LABELS, flow=APPROACH_FLOW,
                note="The transitions are code (navigator.py) and safety relevant: they cannot be edited here. The thresholds behind them can.")


# What the approach does each control cycle, in order (the 'approach / align' sub-diagram): each step has branches that are nodes (or
# the pivot / drive choice) and the live gauges that decide it (Navigator.live()).
APPROACH_FLOW = [
    dict(id="src", title="1. Where is the target?",
         text="Every cycle the target point is refreshed: from the camera when the tag is seen, else from the map / task point, else carried along by dead reckoning. "
              "If none of these is usable (hold and blind limits used up), the search takes over.",
         branches=[dict(node=nv.VISUAL, text="tag seen within hold_s"), dict(node=nv.MAP, text="not seen: the map / task point gives it"),
                   dict(node=nv.BLIND, text="not seen for hold_s: dead reckoning, up to max_blind_s"),
                   dict(node="SEARCH", text="nothing usable: search")], gauges=["src"]),
    dict(id="avoid", title="2. Is the way blocked?",
         text="Occupancy grid and safety corridor. Blocked for avoid_trigger_s: plan a path around (A* or the terrain planner, at most 5 per second). "
              "Nose inside a margin with no path: ESCAPE forwards (pivot toward the freer side, creep, replan), never reverse.",
         branches=[dict(node=nv.AVOID, text="blocked: go around"), dict(node=nv.ESCAPE, text="no path from here: pivot / creep out"),
                   dict(node=None, text="clear: continue")], gauges=["blocked", "avoid", "escape"]),
    dict(id="close", title="3. Close enough to the stand-off point?",
         text="Distance below the arrival tolerance: stop driving and turn to face the tag (ALIGN); ARRIVED when the heading error is inside its tolerance.",
         branches=[dict(node=nv.ALIGN, text="inside the tolerance: face the tag"), dict(node=nv.ARRIVED, text="heading inside the tolerance: done"),
                   dict(node=None, text="further away: continue")], gauges=["dist", "heading"]),
    dict(id="steer", title="4. Pivot or drive?",
         text="Bearing to the stand-off point above turn_only_deg: turn on the spot, keep turning until it is below turn_only_deg x exit fraction (no chatter). "
              "Otherwise drive: trapezoid speed, PID on the bearing, the tag kept inside the field of view.",
         branches=[dict(node="PIVOT", text="|beta| large: pivot on the spot"), dict(node="DRIVE", text="drive and steer")], gauges=["bearing"]),
    dict(id="guard", title="5. Turn guard",
         text="Every pivot is watched: a rotation with the wrong sign (> 10 deg) or more than the goal + 45 deg stops the rover and faults the mission (TURN_FAULT).",
         branches=[dict(node=nv.TURN_FAULT, text="wrong way / too far: stop")], gauges=["guard"]),
]

# ------------------------------------------------------------------------------------------------------------------ mission
# Mission states and their edges. ENTER_STEP is virtual: the code that starts the next step of the plan (mission._enter_step) puts the
# mission into GOTO / PAUSE / ARM_DOWN / DUMP depending on the kind of the step, or DONE / FAULT.
ENTER_STEP = "ENTER_STEP"
MISSION_STATE_IDS = [ms.STOPPED, ms.GOTO, ms.PAUSE, ms.ARM_DOWN, ms.ADVANCE, ms.ARM_UP, ms.RETREAT, ms.SETTLE, ms.DUMP, ms.DONE, ms.FAULT,
                     ms.MANUAL, ms.RECOVER_ARM, ms.RECOVER]
_RUNNING = [ms.GOTO, ms.PAUSE, ms.ARM_DOWN, ms.ADVANCE, ms.ARM_UP, ms.RETREAT, ms.SETTLE, ms.DUMP, ms.RECOVER_ARM, ms.RECOVER]
MISSION_GROUPS = {"@ANY": MISSION_STATE_IDS, "@RUNNING": _RUNNING}
_MNODES = [  # id, label, x, y, kind, text
    (ms.STOPPED, "STOPPED", 75, 50, "side", "Waiting for Start."),
    (ENTER_STEP, "next step", 255, 50, "virtual", "Start of a plan step (mission._enter_step): its kind decides the state."),
    (ms.GOTO, "GOTO", 440, 50, "step", "Driving to the target of the step: the navigator (approach / search) is in charge."),
    (ms.PAUSE, "PAUSE", 625, 50, "step", "A pause step, or the hold after arriving in tour mode."),
    (ms.DONE, "DONE", 905, 50, "side", "Every step of the plan is finished."),
    (ms.ARM_DOWN, "EXC_ARM_DOWN", 255, 160, "step", "Excavate: the chassis stands still while the arm lowers / digs (waits for the mechanism to say DONE)."),
    (ms.ADVANCE, "EXC_ADVANCE", 440, 160, "step", "Excavate: driving forward into the sand with the arm down."),
    (ms.ARM_UP, "EXC_ARM_UP", 625, 160, "step", "Excavate: lifting the arm with the load."),
    (ms.RETREAT, "EXC_RETREAT", 780, 160, "step", "Excavate: backing out along our own path."),
    (ms.SETTLE, "SETTLE", 925, 160, "step", "Short hold after arriving / after a mechanism action, then the next step."),
    (ms.DUMP, "DUMP", 255, 265, "step", "Dump: raising the dump bed (waits for the mechanism to say DONE)."),
    (ms.MANUAL, "MANUAL (CH5)", 470, 265, "side", "The RC switch is on manual: autonomy is off, the motors are zero."),
    (ms.RECOVER_ARM, "RECOVER_ARM", 680, 265, "side", "Back from manual: the arm is raised first, then the same step again."),
    (ms.RECOVER, "RECOVER", 680, 355, "side", "Competition mode: a fault is being corrected by a bounded recovery ladder (back off, smaller turns, another stand-off, wait for a worker...). See RECOVERY.md."),
    (ms.FAULT, "FAULT", 880, 265, "side", "A step failed (not found, no path, mechanism, stall, watchdog, exception). Fix it, then Retry."),
]


def _mission_edges():
    M = _E
    return [
        M([ms.STOPPED, ms.DONE, ms.FAULT], ENTER_STEP, "Start (the plan begins at step 1)", [], "", "start>ENTER_STEP"),
        M([ms.STOPPED, ms.DONE, ms.FAULT], ms.RECOVER_ARM, "Start / Retry after a stop in the middle of an arm action: raise the arm first", [], "", "start>RECOVER_ARM"),
        M(ms.FAULT, ms.GOTO, "Retry: search / approach again with a fresh time budget", [], "", "FAULT>GOTO"),
        M(ENTER_STEP, ms.GOTO, "the step is a goto / waypoint / route step"),
        M(ENTER_STEP, ms.PAUSE, "the step is a pause"),
        M(ENTER_STEP, ms.ARM_DOWN, "the step is an excavate"),
        M(ENTER_STEP, ms.DUMP, "the step is a dump"),
        M(ENTER_STEP, ms.DONE, "no steps left (tour_loop off)"),
        M(ENTER_STEP, ms.FAULT, "the step cannot start (unknown task point / waypoint / route, no pose filter)"),
        M(ms.GOTO, ms.PAUSE, "the navigator ARRIVED (tour mode): hold {mission.tour_pause_s} s", ["mission.tour_pause_s"]),
        M(ms.GOTO, ms.SETTLE, "the navigator ARRIVED (cycle mode, or a waypoint): short hold"),
        M(ms.GOTO, ENTER_STEP, "route: pass-through waypoint reached, the next waypoint starts at once", [], "", "GOTO>ENTER_STEP"),
        M([ms.PAUSE, ms.SETTLE], ENTER_STEP, "hold over: the next step (or the next waypoint of a route)", [], "", "hold>ENTER_STEP"),
        M(ms.ARM_DOWN, ms.ADVANCE, "arm is down"),
        M(ms.ARM_DOWN, ms.SETTLE, "zone mission, dig method spot (or the 4-DOF arm): the scoop is finished, the chassis stood still"),
        M(ms.ARM_DOWN, ms.ARM_UP, "the mechanism did not finish: raise the arm before driving"),
        M(ms.ADVANCE, ms.ARM_UP, "advanced advance_m (or the time ran out)"),
        M(ms.ARM_UP, ms.RETREAT, "arm is up, retreat on"),
        M(ms.ARM_UP, ms.SETTLE, "arm is up, no retreat"),
        M(ms.RETREAT, ms.SETTLE, "backed out"),
        M(ms.DUMP, ms.SETTLE, "dumped"),
        M(ms.MANUAL, ms.RECOVER_ARM, "CH5 back to autonomy (mechanism on): raise the arm"),
        M(ms.MANUAL, ENTER_STEP, "CH5 back to autonomy (no mechanism): the same step again", [], "", "MANUAL>ENTER_STEP"),
        M(ms.RECOVER_ARM, ENTER_STEP, "arm up: the same step again", [], "", "RECOVER_ARM>ENTER_STEP"),
        M(ms.GOTO, ms.RECOVER, "competition mode: no path / turn guard / stall / target lost: the recovery ladder takes over instead of a fault", [], "", "GOTO>RECOVER"),
        M([ms.PAUSE, ms.ARM_DOWN, ms.ADVANCE, ms.ARM_UP, ms.RETREAT, ms.SETTLE, ms.DUMP, ms.RECOVER_ARM], ms.RECOVER, "competition mode: a silent worker (watchdog) or a tilt stop is waited out", [], "", "any>RECOVER"),
        M(ms.RECOVER, ms.GOTO, "recovery done: approach / search again with a fresh time budget", [], "", "RECOVER>GOTO"),
        M(ms.RECOVER, ENTER_STEP, "target skipped after the ladder (it comes back at the end of the plan)", [], "", "RECOVER>ENTER_STEP"),
        M(ms.RECOVER, ms.RECOVER_ARM, "recovery done during a mechanism step: raise the arm first"),
        M("@RUNNING", ms.RECOVER_ARM, "arm board link lost during a run: fold the arm, no dig / dump for the rest of the run"),
        M("@RUNNING", ms.MANUAL, "CH5 > 1500: manual drive", [], "any", "any>MANUAL"),
        M("@ANY", ms.FAULT, "not found / no path / time-out / stall / watchdog / mechanism / exception", [], "any", "any>FAULT"),
        M("@ANY", ms.STOPPED, "Stop pressed", [], "any", "any>STOPPED"),
    ]


MISSION_STATE_EDGES = _mission_edges()


def _expand_m(edge):
    def ids(x):
        if isinstance(x, (list, tuple)):
            return [i for y in x for i in ids(y)]
        return list(MISSION_GROUPS.get(x, [x]))
    return [(a, b) for a in ids(edge["frm"]) for b in ids(edge["to"]) if a != b]


def mission_pairs():
    return {p for e in MISSION_STATE_EDGES for p in _expand_m(e)}


def mission_states_spec():
    nodes = [dict(id=i, label=l, x=x, y=y, kind=k, desc=t) for (i, l, x, y, k, t) in _MNODES]
    edges = [dict(e, pairs=[list(p) for p in _expand_m(e)] if e["kind"] != "any" else []) for e in MISSION_STATE_EDGES]
    return dict(nodes=nodes, edges=edges)


def resolve(which, frm, to):
    """Edge ids that explain a recorded change frm -> to, or [] when the spec has none (a 'jump'). A change through the virtual node
    ENTER_STEP (mission) resolves to the two edges."""
    if which == "nav":
        return [e["id"] for e in EDGES if (frm, to) in expand(e)][:1] if (frm, to) in nav_pairs() else []
    if (frm, to) in mission_pairs():
        return [e["id"] for e in MISSION_STATE_EDGES if (frm, to) in _expand_m(e)][:1]
    for e1 in MISSION_STATE_EDGES:                                # via ENTER_STEP: frm -> ENTER_STEP -> to
        if ENTER_STEP in (e1["to"] if isinstance(e1["to"], list) else [e1["to"]]) and (frm, ENTER_STEP) in _expand_m(e1):
            for e2 in MISSION_STATE_EDGES:
                if (ENTER_STEP, to) in _expand_m(e2):
                    return [e1["id"], e2["id"]]
    return []


def mission_spec(mission):
    """Nodes / edges of the mission diagram: the CURRENT plan as a chain, plus the fixed side states."""
    plan = mission.plan
    nodes, edges = [], []
    for i, st in enumerate(plan):
        nodes.append(dict(id=f"step{i}", label=f"{i + 1}. {mission.step_text(i)}", kind=st["kind"], idx=i, step=st))
        if i:
            edges.append(dict(id=f"step{i - 1}>step{i}", frm=f"step{i - 1}", to=f"step{i}", label="arrived / done"))
    side = [dict(id="STOPPED", label="STOPPED", kind="side", desc="Waiting for Start."),
            dict(id="MANUAL", label="MANUAL (CH5)", kind="side", desc="The RC switch is on manual: autonomy is off, the motors are zero."),
            dict(id="RECOVER_ARM", label="RECOVER_ARM", kind="side", desc="Back from manual: the arm is raised first."),
            dict(id="FAULT", label="FAULT", kind="side", desc="A step failed (not found, no path, mechanism, stall, watchdog, exception). Fix it, then Retry."),
            dict(id="DONE", label="DONE", kind="side", desc="Every step finished.")]
    nodes += side
    if plan:
        edges.append(dict(id="STOPPED>step0", frm="STOPPED", to="step0", label="Start"))
        edges.append(dict(id=f"step{len(plan) - 1}>DONE", frm=f"step{len(plan) - 1}", to="DONE", label="last step done"))
    edges += [dict(id="any>FAULT", frm="step*", to="FAULT", label="not found / no path / time-out / stall / watchdog / exception", kind="fault"),
              dict(id="any>MANUAL", frm="step*", to="MANUAL", label="CH5 > 1500", kind="fault"),
              dict(id="MANUAL>RECOVER_ARM", frm="MANUAL", to="RECOVER_ARM", label="CH5 back to autonomy"),
              dict(id="RECOVER_ARM>step", frm="RECOVER_ARM", to="step*", label="arm up, then the same step again"),
              dict(id="FAULT>STOPPED", frm="FAULT", to="STOPPED", label="Retry / Start")]
    return dict(nodes=nodes, edges=edges, kinds=list(STEP_KINDS), states=mission_states_spec(),
                fields={k: [dict(name=n, type=("target" if t == "target" else "bool" if t is bool else "number"), min=lo, max=hi)
                            for n, t, lo, hi in v] for k, v in STEP_FIELDS.items()},
                note="Transitions are fixed (mission.py). The steps and their fields are the plan: edit, then Save / Apply.")


# mission state -> the plan step index it belongs to is `mission.idx`; the side states are matched by name
SIDE_STATES = ("STOPPED", "MANUAL", "RECOVER_ARM", "FAULT", "DONE")
