"""Plain-language description of what the rover is doing (dashboard banner).

narrate(n) is a pure function of a dict of status pieces (see AutonomyCore._narr_inputs) and returns
(text, key): `text` is the sentence (numbers update every tick), `key` identifies the SITUATION (it only changes when
the situation does), so the history shows "what happened" instead of one line per tick.
"""
import math

SEARCH_NAMES = {"SEARCH_SCAN": "scanning", "SEARCH_AIM": "aiming", "SEARCH_DWELL": "looking", "SEARCH_SWEEP": "sweeping", "SEARCH_TURN": "turning",
                "RETRACE": "retrace", "RECOVER_MOVE": "moving", "GOTO_SPOT": "moving"}


def _side(deg):
    return "left" if deg >= 0 else "right"


def _tag(n):
    t = n.get("target")
    return "the target" if t is None else (f"tag {t}" if not isinstance(t, str) else f"point {t[2:] if t.startswith('p:') else t}")


def _plan_text(sr):
    """'Next if not found: ...' from the search planner's last proposal, or None."""
    g = sr.get("goal")
    if not g:
        return None
    why = g.get("why") or g.get("kind") or "a new spot"
    s = f"Next if not found: {why}"
    if g.get("x") is not None:
        s += f" at ({g['x']:.1f}, {g['y']:.1f})"
    if g.get("dist") is not None:
        s += f", {g['dist']:.1f} m away"
    if sr.get("sightings"):
        s += f" (tag remembered from {sr['sightings']} sightings)"
    return s + "."


def narrate(n):
    """n: dict with estop, manual, ch5, link, mission, reason, step, steps, step_desc, target, target_desc, nav_mode, nav_info,
    tags, search, safety, v, w, state_age. Returns (text, key)."""
    if n.get("estop"):
        return "Emergency stop active. Press Clear, then Start.", "estop"
    if n.get("manual"):
        ch5 = n.get("ch5")
        return "Manual control" + (f" (CH5 = {ch5})" if ch5 else "") + ": the receiver is driving, autonomy is off.", "manual"
    ms = n.get("mission", "STOPPED")
    if ms == "FAULT":
        return f"Fault: {n.get('reason') or 'unknown'}. Fix it, then press Retry (keeps the map and pose) or Start.", "fault:" + str(n.get("reason"))
    if not n.get("link", True):
        return "The motor board is not answering (link lost): the rover is held stopped.", "link"
    sf = n.get("safety") or {}
    lim = sf.get("limit") or ""
    stopped = abs(n.get("v", 0.0)) < 0.02 and abs(n.get("w", 0.0)) < 0.02
    if ms == "STOPPED":
        return "Stopped. Press Start to run the mission.", "stopped"
    if ms == "DONE":
        return f"Mission complete ({n.get('steps', 0)} steps).", "done"
    i, k = n.get("step", 0) + 1, n.get("steps", 0)
    head = f"Mission step {min(i, k)}/{k}: "
    if lim.startswith("stuck on a slope"):                          # before everything else, also in RECOVER
        return f"{head}{lim}.", "safety:stuck on a slope"
    desc = n.get("step_desc") or ""
    if ms in ("PAUSE", "SETTLE"):
        return head + f"arrived at {n.get('target_desc') or _tag(n)}; settling before the next step.", "settle:" + str(i)
    if ms == "EXC_ARM_DOWN":
        return head + "excavate: standing still while the arm works.", "exc_down"
    if ms == "EXC_ADVANCE":
        return head + "excavate: driving forward into the sand.", "exc_adv"
    if ms == "EXC_ARM_UP":
        return head + "excavate: raising the arm.", "exc_up"
    if ms == "EXC_RETREAT":
        return head + "excavate: backing out along our own track.", "exc_ret"
    if ms == "DUMP":
        return head + "dumping the load.", "dump"
    if ms == "RECOVER_ARM":
        return "Going on after an interruption: raising the arm first.", "recover_arm"
    if ms != "GOTO":
        return f"{ms}.", ms
    target = n.get("target_desc") or _tag(n)
    pre = head + f"go to {target}. "
    rt = n.get("route")
    if rt:
        d = (n.get("nav_info") or {}).get("d")
        pre = f"Route {rt['name']}: waypoint {rt['i'] + 1}/{rt['n']} ({rt['wp']})" + (f", {d:.1f} m to go. " if d is not None else ". ")
    elif isinstance(n.get("target"), str) and str(n.get("target")).startswith("w:"):
        pre = head + f"go to waypoint {str(n['target'])[2:]}. "
    mode = n.get("nav_mode", "")
    ni = n.get("nav_info") or {}
    tags = [t for t in (n.get("tags") or []) if t.get("id") == n.get("target")]
    sr = n.get("search") or {}
    if lim and stopped and lim not in ("estop", "manual", "link lost"):
        cl = sf.get("clearance")
        return (f"{pre}Stopped by safety: {lim}" + (f" at {cl:.2f} m" if cl is not None else "") + (f" (by {sf['source']})." if sf.get("source") else " (LiDAR/depth corridor)."), "safety:" + lim)
    if mode == "NOT_FOUND":
        return f"Not found after {sr.get('recoveries', 0)} recoveries: {target} could not be located. Press Retry to search again.", "not_found"
    if mode == "NO_PATH":
        return pre + "No way found right now: clearing the map around me, looking again and planning anew by myself.", "no_path"
    if mode == "VISUAL":
        if tags:
            t = tags[0]
            return (pre + f"Tag in view at {t['range']:.1f} m, {abs(t['bearing']):.0f} deg {_side(t['bearing'])}; driving to the stand-off"
                    + (f" ({ni['d']:.1f} m to go)." if ni.get("d") is not None else "."), "visual")
        return pre + "Tag in view; driving to the stand-off.", "visual"
    if mode == "MAP":
        return (pre + "Tag not in view: driving to the stand-off from the map"
                + (f" ({ni['d']:.1f} m to go, {abs(ni['beta']):.0f} deg {_side(ni['beta'])})." if ni.get("d") is not None else "."), "map")
    if mode == "BLIND":
        return pre + f"Tag out of view; finishing the approach blind ({ni.get('age', 0):.1f} s since it was last seen).", "blind"
    if mode == "ALIGN":
        return pre + "At the stand-off point; turning to face the tag squarely.", "align"
    if mode == "ARRIVED":
        return pre + "Arrived.", "arrived"
    if mode == "AVOID":
        return pre + "Driving around an obstacle (planned path).", "avoid"
    if mode == "UNBLOCK":
        return pre + "The way is blocked here: finding another one by myself (another route, a step back, another look).", "unblock"
    if mode == "ESCAPE":
        return pre + "Blocked with no way around from here: turning toward open floor and creeping forward to find one (never reversing).", "escape"
    if mode in ("SEARCH_SCAN", "SEARCH_DWELL", "SEARCH_SWEEP", "SEARCH_TURN", "SEARCH_AIM", "RETRACE", "RECOVER_MOVE", "GOTO_SPOT"):
        sp, cap = sr.get("spin_deg", 0), sr.get("spin_cap", 720)
        nxt = _plan_text(sr)
        rec = f" Recovery {sr.get('recoveries', 0)}/{sr.get('max_recoveries') or 'unlimited'}." if sr.get("recoveries") else ""
        d = sr.get("dir")
        way = "CCW" if (d or 1) > 0 else "CW"
        s = f"Searching for {_tag(n)}: "
        if mode == "SEARCH_SCAN":
            return (f"First look-around: turning {way} one full circle to see every marker, {sp:.0f} of {cap:.0f} deg used at this spot; "
                    f"then going for {_tag(n)}." + rec), "search:scan" + way
        if mode == "RETRACE":
            return s + "the tag was lost, driving back along our own path to where it was last seen." + rec, "search:retrace"
        if mode == "SEARCH_AIM":
            return s + "turning toward where the map says it is, then sweeping." + rec, "search:aim"
        if mode == "SEARCH_DWELL":
            return s + f"standing still to look ({sp:.0f} of {cap:.0f} deg used at this spot)." + rec, "search:look"
        if mode in ("SEARCH_SWEEP", "SEARCH_TURN"):
            return s + f"sweeping {way}, {sp:.0f} of {cap:.0f} deg used at this spot." + (" " + nxt if nxt else "") + rec, "search:sweep" + way
        g = sr.get("goal") or {}
        return (s + (f"driving to {g.get('why') or 'a new look-around spot'}" + (f" at ({g['x']:.1f}, {g['y']:.1f})" if g.get("x") is not None else "")
                     if g else "moving to a new spot") + "." + rec, "search:move")
    return pre + f"({mode})", "nav:" + str(mode)


def narrate_context(n):
    """Extra sentences that follow the mission sentence: where in the arena (zone + confidence), a pose-doubt warning with its reasons, and
    what the YOLO models see. n: dict(zone=dict(label, conf), plaus=dict(doubtful, reasons), objects=[dict(label, x, y, conf)]). '' when nothing to say."""
    parts = []
    z = n.get("zone")
    if z:
        parts.append(f"Position: {z['label']} ({z['conf'] * 100:.0f} % sure).")
    pc = n.get("plaus")
    if pc and pc.get("doubtful"):
        parts.append("Pose doubtful: " + "; ".join(pc.get("reasons") or ["unknown"]) + ".")
    obs = sorted((n.get("objects") or []), key=lambda o: math.hypot(o["x"], o["y"]))[:3]
    if obs:
        bits = []
        for o in obs:
            d, b = math.hypot(o["x"], o["y"]), math.degrees(math.atan2(o["y"], o["x"]))
            bits.append(f"{o['label']} {'within ' if o.get('cut') else ''}{d:.1f} m " + ("ahead" if abs(b) < 10 else f"{abs(b):.0f} deg {_side(b)}"))
        parts.append("Camera sees: " + ", ".join(bits) + ".")
    return " ".join(parts)
