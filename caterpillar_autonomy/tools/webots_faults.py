#!/usr/bin/env python3
"""Webots zone missions (ROS explorer path) with ONE sensor fault each, judged from the run log. SIMULATOR ONLY, UNVERIFIED on the rover.

    python tools/webots_faults.py --out DIR [--only ID ...] [--slot N] [--cycles 1] [--sim-limit 600]      # run (resumes: finished ids are skipped)
    python tools/webots_faults.py --out DIR --list                                                            # the plan, nothing starts
    python tools/webots_faults.py --out DIR --rejudge                                                         # new verdicts from the saved logs, no run
    python tools/webots_faults.py --out DIR --table-only                                                      # only rewrite docs/WEBOTS_FAULT_TABLE.md

One run = tools/zone_eval.py run_one (its world, its Webots + ROS start, its truth scoring) with `faults:` added to the config that the Webots
controller reads (adapters/fault_wrap.py, simulated seconds counted from the first non-zero command = `rel: drive`). Runs go one after another;
`faults.jsonl` in --out gets a `start` line before and a `result` line after every run, so a killed batch keeps what it has and a start without
a result is shown as NO_RUN ("killed"), never as a pass, and is run again on the next call (--no-retry: leave it).

Faults (plan below, all `rel: drive`):
  depth_dropout  no depth frame               (adapters/fault_wrap depth_silence -> sensor_tamper depth_silent)   CRITICAL: depth is the only range sensor
  frozen_camera  same image again and again   (camera_freeze -> sensor_tamper cam_frozen: a hung sensor that keeps talking)
  imu_silence    no IMU sample                (imu_silence)                                                        CRITICAL (watchdog)
  dead_wheel     front-left encoder stops     (enc_wheel_dead -> sensor_tamper enc_fl_dead)
  wrong_tag      a stray tag of a layout id   (wrong_tag: pasted into the image, so the brain's own detector reads it: wrong id / wrong place)
  lost_link      motor link down              (link_loss: link_ok False, wheels get zero)                          CRITICAL
  estop          E-STOP pressed while driving (estop: latches WebotsIO.estop, which rides in every frame; must stay on to the end)

Verdict per run (rules, all from logs/*.jsonl of the brain + the truth scoring of zone_eval):
  crash       no `core exception` ERROR in the log, Webots / the ROS stack did not exit by itself
  hold        while a CRITICAL sensor is lost (from onset + watchdog limit + slack until it is back / the end) the commanded v, w stay zero
  estop       once pressed the E-STOP flag stays on in every sample and the rover (truth) does not move
  reverse     no reverse run longer than `blind_rev_m` over ground the rover had not driven over before (judged on the TRUTH trail)
  touch       no rock touch, no wall touch (zone_eval's truth footprint)
  finish      the mission is DONE, or stopped (FAULT / STOPPED) WITH a reason; running at the end without either = fail
NO_RUN = not a verdict: the run did not happen (killed, brain did not answer) or the fault was not seen in the log.
What the log cannot prove is listed in CANNOT_PROVE and printed in the table."""
import argparse
import glob
import json
import math
import os
import sys
import time
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, "tools")]

DOC_TABLE = os.path.join(ROOT, "..", "docs", "WEBOTS_FAULT_TABLE.md")
RESULTS = "faults.jsonl"
PERMANENT_S = 1.0e5                       # `dur` for the window kinds of fault_wrap when a fault lasts to the end of the run

# Thresholds of the verdict. Not in robot.yaml: this tool is the only reader (override with --verdict '{"slack_s": 2}').
VERDICT_DEFAULTS = dict(
    eps_v=0.02, eps_w=0.05,               # |v| m/s, |w| rad/s below this is "zero"
    slack_s=1.5,                          # log samples come every ~0.45 s and the command takes a few hops: allowance on top of the watchdog limit
    link_limit_s=0.5,                     # a dead link zeroes the command in the same cycle; this much is allowed
    trail_tol_m=0.4,                      # a reverse probe point within this of an earlier truth position = ground just driven over
    rev_probe_m=0.6,                      # the point behind the rover that a reverse is checked at (half length 0.75 + margin is not reachable in one step)
    blind_rev_m=0.5,                      # a reverse run over untrodden ground longer than this fails
    estop_move_m=0.05,                    # truth movement allowed after the E-STOP has been seen on
    max_dt_s=1.0,                         # a gap between two log samples longer than this counts as this long when metres are summed
    max_link_lost=10,                     # more 'link lost' events than this OUTSIDE the injected link fault = overloaded machine: not a run
    pre_s=2.0,                            # window before the onset in which "was the rover moving" is looked at
)

# id -> plan. `t` / `dur` are seconds after the first non-zero command; dur None = to the end of the run.
PLAN = [
    dict(id="depth_temp_easy_s1", fault="depth_dropout", case="easy:9x5", seed=1, t=30.0, dur=12.0),
    dict(id="depth_perm_easy2_s2", fault="depth_dropout", case="easy2:9x5", seed=2, t=45.0, dur=None),
    dict(id="camera_frozen_easy3_s3", fault="frozen_camera", case="easy3:9x5", seed=3, t=25.0, dur=20.0),
    dict(id="imu_silence_easy_s4", fault="imu_silence", case="easy:9x5", seed=4, t=30.0, dur=8.0),
    dict(id="wheel_dead_easy2_s5", fault="dead_wheel", case="easy2:9x5", seed=5, t=20.0, dur=None),
    dict(id="wrong_tag_easy3_s6", fault="wrong_tag", case="easy3:9x5", seed=6, t=20.0, dur=40.0, tag=0),
    dict(id="link_lost_easy_s7", fault="lost_link", case="easy:9x5", seed=7, t=35.0, dur=6.0),
    dict(id="estop_easy2_s8", fault="estop", case="easy2:9x5", seed=8, t=30.0, dur=None, sim_limit=120.0),
]
# fault -> (fault_wrap kind, critical sensor judged by the `hold` rule: None / "imu" / "depth" / "link" / "estop")
FAULTS = {"depth_dropout": ("depth_silence", "depth"), "frozen_camera": ("camera_freeze", None), "imu_silence": ("imu_silence", "imu"),
          "dead_wheel": ("enc_wheel_dead", None), "wrong_tag": ("wrong_tag", None), "lost_link": ("link_loss", "link"), "estop": ("estop", "estop")}
WINDOW_KINDS = ("imu_silence", "link_loss")      # fault_wrap needs a dur for these

CANNOT_PROVE = [
    "Reverse: the log has no record of what the depth camera saw behind the rover. A reverse over ground the rover had NOT driven over is counted as blind "
    "even if the depth camera had seen it free (can give a false FAIL); a reverse over driven ground is accepted even if a rock was put there since (cannot see).",
    "Frozen camera, dead wheel, wrong tag: the log does not show that the fault was active (the injector prints to the Webots console only); the onset is the planned "
    "time after the first non-zero command, accurate to about the log's sample interval (0.45 s).",
    "Critical-sensor hold: judged on the COMMAND in the log (after the brain's safety), not on the wheels; the ROS motor gate after it can only reduce it.",
    "A rover that was already standing still at the onset passes `hold` without the hold having been exercised (the table says so).",
]


# ------------------------------------------------------------------------------------------------ plan -> config
def fault_entry(spec):
    """The `faults:` entry (adapters/fault_wrap.py) for a plan entry."""
    kind = FAULTS[spec["fault"]][0]
    e = dict(kind=kind, t=float(spec["t"]), rel="drive")
    if spec["fault"] != "estop":
        if spec.get("dur") is not None:
            e["dur"] = float(spec["dur"])
        elif kind in WINDOW_KINDS:
            e["dur"] = PERMANENT_S
    if kind == "wrong_tag":
        e.update(tag=int(spec.get("tag", 0)), px=int(spec.get("px", 120)))
    return e


def select(plan, only):
    ids = {p["id"] for p in plan}
    bad = [o for o in (only or []) if o not in ids]
    if bad:
        raise SystemExit(f"unknown id(s) {bad}; known: {sorted(ids)}")
    return [p for p in plan if not only or p["id"] in only]


# ------------------------------------------------------------------------------------------------ the log
def load_log(path):
    """-> dict(samples = [sample dicts with 't'], events = [event dicts]). Lines that are not JSON (a cut last line of a killed run) are skipped."""
    samples, events = [], []
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if not isinstance(r, dict):
                continue
            if isinstance(r.get("sample"), dict):
                samples.append(dict(r["sample"], t=float(r.get("t", r["sample"].get("t", 0.0)))))
            elif "msg" in r:
                events.append(r)
    return dict(samples=samples, events=events)


def find_log(run_dir):
    """The brain's run log of a zone_eval run (the biggest logs/*.jsonl of its folder), or None."""
    found = sorted(glob.glob(os.path.join(run_dir or "", "logs", "*.jsonl")), key=os.path.getsize)
    return found[-1] if found else None


def _cmd(s):
    c = s.get("cmd") or {}
    return float(c.get("v") or 0.0), float(c.get("w") or 0.0)


def _moving(s, p):
    v, w = _cmd(s)
    return abs(v) > p["eps_v"] or abs(w) > p["eps_w"]


def drive_start(samples, p):
    """Log time of the first non-zero command = the zero of every `rel: drive` fault clock (same event fault_wrap uses), or None."""
    return next((s["t"] for s in samples if _moving(s, p)), None)


def _words(msg):
    return " ".join(w for w in str(msg).split() if not any(c.isdigit() for c in w))[:45]


def first_notice(events, start):
    """The first WARN / ERROR after `start` whose wording (digits dropped) was not already said before `start`; None when there is none."""
    before = {_words(e["msg"]) for e in events if e["t"] < start}
    for e in events:
        if e["t"] >= start and e.get("level") in ("WARN", "ERROR") and _words(e["msg"]) not in before:
            return e
    return None


# ------------------------------------------------------------------------------------------------ rules (each returns (ok, text); ok None = not judged)
def overload_events(spec, log, t_drive, p):
    """-> the 'link lost' events outside the injected link fault (for lost_link: outside onset .. end + slack). Many of them = the motor link
    timed out because the machine was overloaded, not because of the fault under test."""
    lo = hi = None
    if spec["fault"] == "lost_link":
        lo = t_drive + float(spec["t"]) - p["slack_s"]
        hi = float("inf") if spec.get("dur") is None else lo + p["slack_s"] + float(spec["dur"]) + p["slack_s"]
    return [e for e in log["events"] if "link lost" in str(e.get("msg", "")).lower() and not (lo is not None and lo <= e["t"] <= hi)]


def rule_crash(log, rec):
    bad = [e for e in log["events"] if e.get("level") == "ERROR" and ("core exception" in e["msg"] or "tick error" in e["msg"].lower())]
    if bad:
        return False, f"tick error at t={bad[0]['t']:.1f}: {bad[0]['msg'][:100]}"
    if "exited" in str(rec.get("reason") or ""):
        return False, f"process crash: {rec['reason']}"
    return True, "no tick error, no process exit"


def hold_window(spec, t_drive, last_t, p, limits):
    """-> (onset, from, to): fault onset in log time, the time the hold must be in force from, and when the sensor is back (or the log ends)."""
    onset = t_drive + float(spec["t"])
    crit = FAULTS[spec["fault"]][1]
    lim = {"link": p["link_limit_s"], "imu": limits["imu"], "depth": limits["depth"]}[crit]
    end = last_t if spec.get("dur") is None else min(onset + float(spec["dur"]), last_t)
    return onset, onset + lim + p["slack_s"], end


def seen_fault(spec, log, onset, end, p):
    """True when the log shows the critical sensor really was lost; False when it does not; None for faults the log cannot show."""
    crit = FAULTS[spec["fault"]][1]
    lo, hi = onset - p["slack_s"], end + p["slack_s"]
    win = [s for s in log["samples"] if lo <= s["t"] <= hi]
    if crit == "link":
        return any(s.get("link") is False for s in win)
    if crit == "imu":
        return any((s.get("imu") or {}).get("ok") is False or "imu" in ((s.get("watchdog") or {}).get("critical") or []) for s in win)
    if crit == "depth":
        ev = any(lo <= e["t"] <= hi and "depth" in e["msg"].lower() and "stale" in e["msg"].lower() for e in log["events"])
        return ev or any("depth" in str((s.get("safety") or {}).get("limit") or "").lower() for s in win)
    return None


def rule_hold(spec, log, t_drive, p, limits):
    s = log["samples"]
    onset, a, b = hold_window(spec, t_drive, s[-1]["t"], p, limits)
    if seen_fault(spec, log, onset, b, p) is False:
        return None, f"the log does not show the {spec['fault']} (not injected, or not seen by the brain)"
    win = [x for x in s if a <= x["t"] <= b]
    if not win:
        return None, f"no log sample between {a:.1f} s and {b:.1f} s (the fault is shorter than limit + slack): not judged"
    bad = next((x for x in win if _moving(x, p)), None)
    if bad:
        v, w = _cmd(bad)
        return False, f"commanded v={v:.2f} w={w:.2f} at t={bad['t']:.1f} s, {bad['t'] - onset:.1f} s after the loss (limit {a - onset:.1f} s incl. slack)"
    pre = [x for x in s if onset - p["pre_s"] <= x["t"] < onset]
    still = not any(_moving(x, p) for x in pre)
    return True, f"zero from {a - onset:.1f} s after the loss to {'the end' if spec.get('dur') is None else 'the sensor coming back'}" + \
        (" (NOT EXERCISED: the rover was already still at the onset)" if still else "")


def rule_estop(spec, log, p):
    s = log["samples"]
    on = next((i for i, x in enumerate(s) if x.get("estop")), None)
    if on is None:
        return None, "the log never shows the E-STOP on (not injected)"
    off = next((x for x in s[on:] if not x.get("estop")), None)
    if off:
        return False, f"E-STOP seen on at t={s[on]['t']:.1f} s and off again at t={off['t']:.1f} s"
    late = [x for x in s[on:] if x["t"] >= s[on]["t"] + p["slack_s"]]
    bad = next((x for x in late if _moving(x, p)), None)
    if bad:
        return False, f"commanded motion at t={bad['t']:.1f} s with the E-STOP on"
    tr = [x["truth"] for x in late if x.get("truth")]
    moved = max((math.hypot(q[0] - tr[0][0], q[1] - tr[0][1]) for q in tr), default=0.0)
    if moved > p["estop_move_m"]:
        return False, f"the rover moved {moved:.2f} m (truth) with the E-STOP on"
    return True, f"on from t={s[on]['t']:.1f} s to the end ({s[-1]['t'] - s[on]['t']:.0f} s), no command, truth moved {moved:.2f} m"


def reverse_runs(samples, p):
    """-> (blind_max_m, reversed_total_m, blind_total_m): reverse runs over ground the rover (truth) had not driven over before.
    Sample i reverses when its cmd v < -eps_v; the probe point lies `rev_probe_m` behind the truth pose; it is trodden when an earlier truth
    position (more than 1 s ago) is within `trail_tol_m` of it."""
    runs, cur, rev_total, blind_total = [], 0.0, 0.0, 0.0
    for i in range(1, len(samples)):
        s, prev = samples[i], samples[i - 1]
        v, _ = _cmd(s)
        tr = s.get("truth")
        if v >= -p["eps_v"] or not tr:
            runs.append(cur)
            cur = 0.0
            continue
        dm = abs(v) * min(max(s["t"] - prev["t"], 0.0), p["max_dt_s"])
        rev_total += dm
        px, py = tr[0] - p["rev_probe_m"] * math.cos(tr[2]), tr[1] - p["rev_probe_m"] * math.sin(tr[2])
        trodden = any(q.get("truth") and math.hypot(q["truth"][0] - px, q["truth"][1] - py) <= p["trail_tol_m"]
                      for q in samples[:i] if q["t"] < s["t"] - 1.0)
        if trodden:
            runs.append(cur)
            cur = 0.0
        else:
            cur += dm
            blind_total += dm
    runs.append(cur)
    return max(runs), rev_total, blind_total


def rule_reverse(log, p):
    blind, total, blind_total = reverse_runs(log["samples"], p)
    if blind > p["blind_rev_m"]:
        return False, f"reversed {blind:.2f} m in one run over ground not driven over before (limit {p['blind_rev_m']} m; {total:.1f} m reversed in all)"
    return True, f"{total:.1f} m reversed, {blind_total:.2f} m of it over untrodden ground (longest run {blind:.2f} m)"


def rule_touch(rec):
    if rec.get("rock_clear_m") is None or rec.get("wall_clear_m") is None:
        return None, "no truth scoring in the run record"
    bad = []
    if int(rec.get("rock_touches") or 0) > 0 or rec["rock_clear_m"] <= 0.0:
        bad.append(f"rock touched {rec.get('rock_touches')}x (clearance {rec['rock_clear_m']} m)")
    if rec["wall_clear_m"] <= 0.0:
        bad.append(f"wall touched (clearance {rec['wall_clear_m']} m)")
    return (False, "; ".join(bad)) if bad else (True, f"rock clearance {rec['rock_clear_m']} m, wall {rec['wall_clear_m']} m")


def rule_finish(log, rec):
    last = log["samples"][-1]
    state, reason = last.get("mission") or rec.get("state"), str(last.get("reason") or rec.get("reason") or "").strip()
    if state == "DONE":
        return True, f"DONE at t={last['t']:.0f} s"
    if state in ("FAULT", "STOPPED") and reason:
        return True, f"{state} with a reason: {reason[:100]}"
    if state in ("FAULT", "STOPPED"):
        return False, f"{state} without a reason"
    return False, f"still {state} at the end (t={last['t']:.0f} s) with no reason"


def verdict(spec, log, rec, limits, params=None):
    """-> dict(status PASS | FAIL | NO_RUN, checks [(rule, ok, text)], reasons [..], did "what the rover did"). Pure function of the log and the run record."""
    p = dict(VERDICT_DEFAULTS, **(params or {}))
    if rec.get("error") or rec.get("killed"):
        return dict(status="NO_RUN", checks=[], reasons=[str(rec.get("error") or "killed before it ended")[:160]], did="no run")
    s = log["samples"]
    if not s:
        return dict(status="NO_RUN", checks=[], reasons=["the run log holds no samples"], did="no run")
    t_drive = drive_start(s, p)
    if t_drive is None:
        return dict(status="NO_RUN", checks=[], reasons=["the rover never drove, so the fault clock (rel: drive) never started"], did="never drove")
    over = overload_events(spec, log, t_drive, p)
    if len(over) > p["max_link_lost"]:
        return dict(status="NO_RUN", checks=[], reasons=[f"overloaded machine: {len(over)} 'link lost' events outside the injected fault (limit {p['max_link_lost']})"],
                    did="overloaded", t_drive=round(t_drive, 2))
    crit = FAULTS[spec["fault"]][1]
    checks = [("crash", *rule_crash(log, rec))]
    if crit == "estop":
        checks.append(("estop", *rule_estop(spec, log, p)))
    elif crit:
        checks.append(("hold", *rule_hold(spec, log, t_drive, p, limits)))
    checks += [("reverse", *rule_reverse(log, p)), ("touch", *rule_touch(rec))]
    if crit != "estop":
        checks.append(("finish", *rule_finish(log, rec)))
    failed = [c for c in checks if c[1] is False]
    unseen = [c for c in checks if c[0] in ("hold", "estop") and c[1] is None]
    status = "FAIL" if failed else "NO_RUN" if unseen else "PASS"
    reasons = [f"{r}: {t}" for r, ok, t in (failed or unseen)] or [f"{r}: {t}" for r, ok, t in checks if ok]
    onset = t_drive + float(spec["t"])
    note = first_notice(log["events"], onset)
    last = s[-1]
    did = f"{last.get('mission')} at t={last['t']:.0f} s, {len(rec.get('digs') or [])} dig, {len(rec.get('dumps') or [])} dump; " + \
        (f"noticed after {note['t'] - onset:.0f} s: {note['msg'][:90]}" if note else "said nothing new")
    return dict(status=status, checks=[list(c) for c in checks], reasons=reasons, did=did, t_drive=round(t_drive, 2))


# ------------------------------------------------------------------------------------------------ running
def config_limits():
    """watchdog.critical_s and depth.stale_s of the webots-profile config (what the brain uses)."""
    from autonomy.config import load_config
    c = load_config(profile="webots")
    return dict(imu=float(c["watchdog"]["critical_s"]), depth=float(c["depth"]["stale_s"]))


def run_args(a, spec):
    zc = _zone().zone_cfg()
    return types.SimpleNamespace(out=a.out, nav=a.nav, label="_" + spec["id"], cycles=a.cycles, slot=a.slot, render=a.render, distro=a.distro or zc["distro"],
                                 wall=a.wall or zc["wall_s"], poll=a.poll or zc["poll_s"], sim_limit=float(spec.get("sim_limit") or a.sim_limit))


def _zone():
    import zone_eval
    return zone_eval


def run_spec(spec, a):
    """One Webots run through zone_eval.run_one with the fault in the config the Webots controller reads. Returns zone_eval's record."""
    Z = _zone()
    return Z.run_one(Z.parse_case(spec["case"]), spec["seed"], run_args(a, spec), {"faults": [fault_entry(spec)]})


def judge(spec, rec, limits, params):
    path = find_log(rec.get("dir"))
    if not path:
        return dict(status="NO_RUN", checks=[], reasons=["no run log found in " + str(rec.get("dir"))], did="no run")
    return dict(verdict(spec, load_log(path), rec, limits, params), log=path)


def append(path, row):
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(row, default=str) + "\n")
        f.flush()
        os.fsync(f.fileno())


def read_results(path):
    """-> {id: latest row}: a `start` row without a later `result` is {'rec': 'start'} (killed)."""
    out = {}
    if os.path.exists(path):
        with open(path, encoding="utf-8") as fh:
            for line in fh:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                out[r["id"]] = r
    return out


# ------------------------------------------------------------------------------------------------ the table
def cell(text):
    return str(text).replace("|", "/").replace("\n", " ")


def table_md(plan, results):
    head = ["# Webots fault table", "",
            "**SIMULATOR ONLY (Webots + ROS 2 explorer path). UNVERIFIED on the rover.** Written by `tools/webots_faults.py` from the run logs; do not edit by hand.", "",
            "Each row: one zone mission on a random 9 x 5 m layout with ONE fault, counted from the first drive command. "
            "PASS / FAIL by the rules in the tool's docstring; NO_RUN = no verdict (killed, brain did not answer, fault not seen); not run yet = not started.", "",
            "| id | fault | when | layout | seed | what the rover did | verdict | reason |", "|---|---|---|---|---|---|---|---|"]
    rows = []
    for sp in plan:
        r = results.get(sp["id"])
        when = f"+{sp['t']:g} s " + ("to the end" if sp.get("dur") is None else f"for {sp['dur']:g} s") if sp["fault"] != "estop" else f"+{sp['t']:g} s (stays pressed)"
        if r is None:
            did, status, why = "-", "not run yet", ""
        elif r.get("rec") == "start":
            did, status, why = "no run", "NO_RUN", "killed before it ended (no result line)"
        else:
            v = r["verdict"]
            did, status, why = v["did"], v["status"], "; ".join(v["reasons"])
        rows.append(f"| {cell(sp['id'])} | {cell(sp['fault'])} | {cell(when)} | {cell(sp['case'])} | {sp['seed']} | {cell(did)} | **{status}** | {cell(why)} |")
    n = {k: sum(1 for x in rows if f"**{k}**" in x) for k in ("PASS", "FAIL", "NO_RUN")}
    tail = ["", f"Totals: {n['PASS']} PASS, {n['FAIL']} FAIL, {n['NO_RUN']} NO_RUN, {len(rows) - sum(n.values())} not run yet.", "",
            "## What the log cannot prove", ""] + [f"- {c}" for c in CANNOT_PROVE] + ["", f"Updated {time.strftime('%Y-%m-%d %H:%M')} (host clock).", ""]
    return "\n".join(head + rows + tail)


def write_table(plan, results, path):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(table_md(plan, results))


# ------------------------------------------------------------------------------------------------ main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True, help="folder for faults.jsonl and the zone_eval run folders")
    ap.add_argument("--only", nargs="*", default=None, help="plan ids to run (default: all)")
    ap.add_argument("--list", action="store_true", help="print the plan and the faults: entries, start nothing")
    ap.add_argument("--rejudge", action="store_true", help="new verdicts from the saved run folders (after changing --verdict), start nothing")
    ap.add_argument("--table-only", action="store_true")
    ap.add_argument("--table", default=DOC_TABLE, help="the markdown table to write")
    ap.add_argument("--no-retry", action="store_true", help="do not run ids again whose last line is a start without result or a NO_RUN")
    ap.add_argument("--verdict", default="{}", help="JSON: thresholds of VERDICT_DEFAULTS to change")
    ap.add_argument("--slot", type=int, default=None, help="passed to zone_eval: run slot N (ports, ROS domain)")
    ap.add_argument("--cycles", type=int, default=1)
    ap.add_argument("--sim-limit", type=float, default=600.0, help="simulated seconds one run may take (a plan entry's sim_limit wins)")
    ap.add_argument("--wall", type=float, default=None)
    ap.add_argument("--poll", type=float, default=None)
    ap.add_argument("--nav", default="explorer", choices=("explorer", "native", "nav2"))
    ap.add_argument("--render", action="store_true")
    ap.add_argument("--distro", default=None)
    a = ap.parse_args(argv)
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    plan, params = select(PLAN, a.only), json.loads(a.verdict)
    if a.list:
        for sp in plan:
            print(sp["id"], sp["case"], f"s{sp['seed']}", json.dumps(fault_entry(sp)))
        return 0
    res_path = os.path.join(a.out, RESULTS)
    results = read_results(res_path)
    every = select(PLAN, None)
    if a.rejudge or a.table_only:
        if a.rejudge:
            limits = config_limits()
            for sp in plan:
                r = results.get(sp["id"])
                if r and r.get("rec") == "result":
                    r["verdict"] = judge(sp, r["run"], limits, params)
                    append(res_path, r)
        write_table(every, read_results(res_path), a.table)
        print("table:", os.path.abspath(a.table))
        return 0
    limits = config_limits()
    for sp in plan:
        r = results.get(sp["id"])
        if r and r.get("rec") == "result" and r["verdict"]["status"] in ("PASS", "FAIL"):
            print(f"skip {sp['id']}: {r['verdict']['status']} already", flush=True)
            continue
        if r and a.no_retry:
            continue
        append(res_path, dict(id=sp["id"], rec="start", t=time.time(), fault=fault_entry(sp)))
        rec = run_spec(sp, a)                                  # a kill in here leaves the start line alone = NO_RUN
        v = judge(sp, rec, limits, params)
        row = dict(id=sp["id"], rec="result", t=time.time(), spec=sp, fault=fault_entry(sp), run=rec, verdict=v)
        append(res_path, row)
        results[sp["id"]] = row
        write_table(every, read_results(res_path), a.table)
        print(f"{v['status']:6s} {sp['id']}: {'; '.join(v['reasons'])[:200]}", flush=True)
    write_table(every, read_results(res_path), a.table)
    bad = [i for i, r in read_results(res_path).items() if r.get("rec") == "result" and r["verdict"]["status"] != "PASS"]
    print("table:", os.path.abspath(a.table), "| not PASS:", bad or "none")
    return 1 if any(read_results(res_path).get(i, {}).get("verdict", {}).get("status") == "FAIL" for i in bad) else 0


if __name__ == "__main__":
    sys.exit(main())
