"""Static description of the two state machines, for the dashboard Behaviour tab (drawn as SVG from this data).

The TRANSITIONS are code (navigator.py / mission.py) and safety relevant: they are shown but cannot be edited. What can be
edited is what drives them: the thresholds named in `params` of each edge (existing config keys, live like the sliders), the
order of the recovery strategies, and the mission plan (steps and their fields).

Edge labels contain {config.path} placeholders; the page fills them with the live values.
"""
from .mission import STEP_FIELDS, STEP_KINDS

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
    "search.look_s": ("Look pause after aiming", 0, 2, 0.05, "s"),
    "search.max_sweep_deg": ("One full look-around", 90, 720, 10, "deg"),
    "search.spin_cap_deg": ("Turning limit per spot (hard maximum 720)", 180, 720, 30, "deg"),
    "search.spot_reset_m": ("Distance that resets the turning budget", 0.2, 3, 0.1, "m"),
    "search.max_recoveries": ("Give up after N recoveries (0 = never)", 0, 40, 1, ""),
    "search.max_time_s": ("Total search time limit (0 = none)", 0, 600, 5, "s"),
    "search.pivot_stall_s": ("Pivot without rotation: give up after (0 = off)", 0, 10, 0.5, "s"),
    "search.heading_tol_deg": ("Aim tolerance", 1, 20, 1, "deg"),
    "search.sweep_rate_rad_s": ("Sweep speed", 0.1, 1.5, 0.05, "rad/s"),
    "search.retrace": ("Retrace our own path when the tag is lost", None, None, None, "switch"),
}

RECOVERY_LABELS = {
    "vantage": "Vantage point in front of the remembered tag",
    "open_space": "Open space nearby (away from walls and rocks)",
    "explore": "Explore: the spot that shows the most unseen floor",
    "step_move": "Fixed step: turn and move a short way, then look again",
}


def nav_spec():
    N = lambda i, label, group, x, y, desc, modes=None: dict(id=i, label=label, group=group, x=x, y=y, desc=desc, modes=modes or [i])
    nodes = [
        N("VISUAL", "VISUAL", "approach", 150, 80, "Tag in view: steer to the stand-off point (PID on the bearing, D on the measured yaw rate)."),
        N("MAP", "MAP", "approach", 350, 80, "Tag not in view, pose trusted: steer to the stand-off point known from the map (or a task point)."),
        N("BLIND", "BLIND", "approach", 550, 80, "Tag just left the view: finish the approach on the propagated estimate."),
        N("ALIGN", "ALIGN", "approach", 750, 80, "At the stand-off: turn on the spot to face the tag squarely."),
        N("ARRIVED", "ARRIVED", "end", 920, 80, "Stand-off reached with the heading inside the tolerance. The mission goes on."),
        N("AVOID", "AVOID", "approach", 250, 215, "Planned path around an obstacle (A* on the LiDAR map)."),
        N("NO_PATH", "NO_PATH", "end", 470, 215, "No path around the obstacle for too long. The mission faults; Retry once it is clear."),
        N("RETRACE", "RETRACE", "search", 90, 380, "The tag was seen on this leg and is lost: drive back along our own breadcrumbs to where it was seen."),
        N("SEARCH_AIM", "AIM", "search", 260, 380, "Turn toward where the map / memory says the tag is, a little early, then sweep.", ["SEARCH_AIM"]),
        N("SEARCH_DWELL", "DWELL", "search", 430, 380, "Stand still and look (look_s), so the camera frame is sharp.", ["SEARCH_DWELL", "DWELL"]),
        N("SEARCH_SWEEP", "SWEEP", "search", 600, 380, "Continuous one-direction sweep (counts against the turning budget of this spot).", ["SEARCH_SWEEP"]),
        N("SEARCH_TURN", "TURN (stepped)", "search", 600, 480, "Stepped mode (search.mode = stepped): turn a fraction of the field of view, dwell, repeat.", ["SEARCH_TURN"]),
        N("RECOVER_MOVE", "GOTO SPOT / MOVE", "search", 790, 380, "A full look-around found nothing: drive to the next look-around spot (see the order below) or do a fixed turn-and-move step.", ["RECOVER_MOVE"]),
        N("NOT_FOUND", "NOT_FOUND", "end", 940, 480, "Search gave up (max_recoveries or the time limit). The mission faults; Retry searches again.", ["NOT_FOUND"]),
    ]
    E = lambda a, b, label, params=(), kind="": dict(id=f"{a}>{b}", frm=a, to=b, label=label, params=list(params), kind=kind)
    edges = [
        E("VISUAL", "VISUAL", "pivot on the spot: |bearing| > {approach.turn_only_deg} deg, until below {approach.turn_exit_frac} x that",
          ["approach.turn_only_deg", "approach.turn_exit_frac"], "self"),
        E("VISUAL", "BLIND", "tag out of view for < {approach.hold_s} s, then blind for up to {approach.max_blind_s} s if it was seen within {approach.max_blind_dist_m} m",
          ["approach.hold_s", "approach.max_blind_s", "approach.max_blind_dist_m"]),
        E("VISUAL", "MAP", "tag not in view and the pose filter is trusted (map hint)", []),
        E("MAP", "VISUAL", "tag seen", []),
        E("BLIND", "VISUAL", "tag seen again", []),
        E("VISUAL", "ALIGN", "distance to the stand-off < {mission.arrival_tol_m} m", ["mission.arrival_tol_m", "approach.v_max_mps"]),
        E("MAP", "ALIGN", "distance to the stand-off < {mission.arrival_tol_m} m", ["mission.arrival_tol_m"]),
        E("BLIND", "ALIGN", "distance to the stand-off < {mission.arrival_tol_m} m", ["mission.arrival_tol_m"]),
        E("ALIGN", "ARRIVED", "|heading error| < {mission.heading_tol_deg} deg", ["mission.heading_tol_deg"]),
        E("VISUAL", "AVOID", "path blocked for {lidar.avoid_trigger_s} s (LiDAR map / safety corridor)", ["lidar.avoid_trigger_s"]),
        E("AVOID", "VISUAL", "path finished or the way is clear", ["lidar.avoid_backoff_after_s"]),
        E("AVOID", "NO_PATH", "no path for {lidar.avoid_timeout_s} s", ["lidar.avoid_timeout_s"]),
        E("BLIND", "RETRACE", "blind time / distance used up: the tag is lost for good (search starts)", ["approach.max_blind_s", "approach.max_blind_dist_m", "search.retrace"], "to_search"),
        E("VISUAL", "SEARCH_AIM", "tag lost (hold time over), the map says where it is", ["approach.hold_s"], "to_search"),
        E("RETRACE", "SEARCH_DWELL", "breadcrumbs finished or blocked: look around here", []),
        E("SEARCH_AIM", "SEARCH_DWELL", "heading within {search.heading_tol_deg} deg of the aim point (or 12 s)", ["search.heading_tol_deg"]),
        E("SEARCH_DWELL", "SEARCH_SWEEP", "after {search.look_s} s of looking", ["search.look_s", "search.sweep_rate_rad_s"]),
        E("SEARCH_DWELL", "SEARCH_TURN", "stepped mode: after the dwell", []),
        E("SEARCH_SWEEP", "RECOVER_MOVE", "turned {search.max_sweep_deg} deg without the tag, or {search.spin_cap_deg} deg used at this spot, or a pivot made no rotation for {search.pivot_stall_s} s",
          ["search.max_sweep_deg", "search.spin_cap_deg", "search.pivot_stall_s", "search.spot_reset_m"]),
        E("SEARCH_TURN", "RECOVER_MOVE", "same limits as the sweep", ["search.max_sweep_deg", "search.spin_cap_deg"]),
        E("RECOVER_MOVE", "SEARCH_DWELL", "arrived at the new spot (or blocked / time-out): look around again", []),
        E("RECOVER_MOVE", "NOT_FOUND", "more than {search.max_recoveries} recoveries, or the search took longer than {search.max_time_s} s", ["search.max_recoveries", "search.max_time_s"]),
        E("SEARCH_SWEEP", "VISUAL", "tag seen (needs the tag in view in {search.min_frames_in_view} frames)", []),
    ]
    return dict(nodes=nodes, edges=edges, params={k: dict(zip(("label", "min", "max", "step", "unit"), v)) for k, v in NAV_PARAMS.items()},
                recovery_labels=RECOVERY_LABELS,
                note="The transitions are code (navigator.py) and safety relevant: they cannot be edited here. The thresholds behind them can.")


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
    return dict(nodes=nodes, edges=edges, kinds=list(STEP_KINDS),
                fields={k: [dict(name=n, type=("target" if t == "target" else "bool" if t is bool else "number"), min=lo, max=hi)
                            for n, t, lo, hi in v] for k, v in STEP_FIELDS.items()},
                note="Transitions are fixed (mission.py). The steps and their fields are the plan: edit, then Save / Apply.")


# mission state -> the plan step index it belongs to is `mission.idx`; the side states are matched by name
SIDE_STATES = ("STOPPED", "MANUAL", "RECOVER_ARM", "FAULT", "DONE")
