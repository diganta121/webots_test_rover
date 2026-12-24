"""Read a run log (logs/*.jsonl) back into arrays: the path the rover drove, what it was doing, the events.

Used by tools/plot_run.py (PNG + text summary) and the dashboard Runs tab (/api/runs, /api/run). Works on old logs too
(no `world` / `trace` records): the world then comes from the current config of the log's profile.
The log is the RunLogger file: one JSON object per line, either an event {id, t, level, cat, msg, data?}, a status sample
{t, sample: {...}} (5 Hz) or a world record {t, world: {...}}. All positions in the INTERNAL frame (x right, y up, metres).
"""
import json
import math
import os
import re

# What the navigator node means, for colouring the path (the Behaviour tab nodes, fsm_spec.py)
ACTIVITY = {
    "VISUAL": "approach", "BLIND": "approach", "ALIGN": "approach", "MAP": "drive to map target",
    "AVOID": "avoid", "ESCAPE": "avoid", "UNBLOCK": "avoid", "NO_PATH": "avoid",
    "RETRACE": "search", "SEARCH_SCAN": "search", "SEARCH_AIM": "search", "SEARCH_DWELL": "search", "SEARCH_SWEEP": "search", "SEARCH_TURN": "search",
    "MOVE_TURN": "search", "RECOVER_MOVE": "search", "GOTO_SPOT": "search",
    "ARRIVED": "arrived", "NOT_FOUND": "fault", "TURN_FAULT": "fault", "IDLE": "idle", "START": "idle",
}
ACT_COLOR = {"approach": "#2e7d32", "drive to map target": "#1565c0", "avoid": "#ef6c00", "search": "#8e24aa",
             "arrived": "#00897b", "fault": "#c62828", "idle": "#9e9e9e", "manual": "#795548", "stopped": "#bdbdbd"}


def activity(mission, node, manual=False):
    if manual or mission == "MANUAL":
        return "manual"
    if mission in ("STOPPED", "DONE", None):
        return "stopped" if mission != "DONE" else "arrived"
    if mission == "FAULT":
        return "fault"
    if mission not in ("GOTO",):                  # PAUSE / SETTLE / digging / dumping: the rover is at a target
        return "arrived" if mission in ("PAUSE", "SETTLE") else "idle"
    return ACTIVITY.get(node or "", "idle")


def list_runs(log_dir, limit=200):
    out = []
    try:
        names = sorted((n for n in os.listdir(log_dir) if n.endswith(".jsonl")), reverse=True)
    except OSError:
        return out
    for n in names[:limit]:
        p = os.path.join(log_dir, n)
        try:
            st = os.stat(p)
        except OSError:
            continue
        m = re.match(r"(\d{8})_(\d{6})_stage(\d+)_(\w+)\.jsonl", n)
        out.append(dict(name=n, bytes=st.st_size, mtime=st.st_mtime,
                        date=f"{m.group(1)[:4]}-{m.group(1)[4:6]}-{m.group(1)[6:]} {m.group(2)[:2]}:{m.group(2)[2:4]}:{m.group(2)[4:]}" if m else "",
                        stage=int(m.group(3)) if m else None, profile=m.group(4) if m else ""))
    return out


class Run:
    """Arrays of one run. `rows` are dicts per status sample (decimated by `every`); `events` the logged events."""

    def __init__(self, path, every=1, max_rows=None):
        self.path, self.name = path, os.path.basename(path)
        m = re.match(r"\d{8}_\d{6}_stage(\d+)_(\w+)\.jsonl", self.name)
        self.stage, self.profile = (int(m.group(1)), m.group(2)) if m else (None, "")
        self.world, self.rows, self.events = None, [], []
        k = 0
        with open(path, encoding="utf-8", errors="replace") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    d = json.loads(line)
                except ValueError:
                    continue                                     # a half-written last line
                if "world" in d:
                    if self.world is None:
                        self.world = d["world"]
                elif "sample" in d:
                    k += 1
                    if (k - 1) % every:
                        continue
                    r = self._row(d)
                    if r is not None:
                        self.rows.append(r)
                elif "msg" in d:
                    self.events.append(dict(t=d.get("t", 0.0), level=d.get("level", "INFO"), cat=d.get("cat", ""), msg=d.get("msg", ""),
                                            data=d.get("data")))
        self.t0 = self.rows[0]["t"] if self.rows else 0.0     # hardware logs use the monotonic clock: show seconds since the run start
        for r in self.rows:
            r["t"] = round(r["t"] - self.t0, 3)
        for e in self.events:
            e["t"] = round(e["t"] - self.t0, 3)
        if max_rows and len(self.rows) > max_rows:
            s = len(self.rows) / float(max_rows)
            self.rows = [self.rows[int(i * s)] for i in range(max_rows)]
        if self.world is None:
            self.world = default_world(self.profile or "hardware", self.stage)

    @staticmethod
    def _row(d):
        s = d["sample"]
        p = s.get("pose") or {}
        if p.get("x") is None:
            return None
        tr = s.get("truth")
        tr = list(tr) if isinstance(tr, (list, tuple)) and len(tr) >= 3 else None
        trc = s.get("trace") or {}
        cmd = s.get("cmd") or {}
        node = trc.get("node") or s.get("nav")
        tags = s.get("tags") or []
        saf = s.get("safety") or {}
        return dict(t=float(s.get("t", d.get("t", 0.0))), x=p["x"], y=p["y"], yaw=p.get("yaw", 0.0), std=p.get("std"),
                    truth=tr, mission=s.get("mission"), step=s.get("step"), target=s.get("target"), node=node,
                    act=activity(s.get("mission"), node, s.get("manual")), goal=trc.get("goal"), plan=trc.get("plan"),
                    v=cmd.get("v", 0.0), w=cmd.get("w", 0.0), pwm=cmd.get("pwm"),
                    tags=[(tg.get("id"), tg.get("range")) for tg in tags if isinstance(tg, dict)] if tags and isinstance(tags[0], dict) else list(tags),
                    narrative=s.get("narrative") or "", limit=saf.get("limit", ""), blocked=saf.get("blocked", False),
                    manual=bool(s.get("manual")), estop=bool(s.get("estop")), yaw_src=s.get("yaw_src"))

    # ------------------------------------------------------------------ derived
    def pose_errors(self):
        """(t, position error, heading error deg) where the truth is known (simulators)."""
        out = []
        for r in self.rows:
            if r["truth"]:
                tx, ty, tth = r["truth"][:3]
                dh = math.degrees(math.atan2(math.sin(r["yaw"] - tth), math.cos(r["yaw"] - tth)))
                out.append((r["t"], math.hypot(r["x"] - tx, r["y"] - ty), dh))
        return out

    def distance(self, key="est"):
        d, prev = 0.0, None
        for r in self.rows:
            p = (r["x"], r["y"]) if key == "est" else (tuple(r["truth"][:2]) if r["truth"] else None)
            if p and prev:
                step = math.hypot(p[0] - prev[0], p[1] - prev[1])
                if step < 1.0:                                       # a pose jump (tag re-init) is not driving
                    d += step
            prev = p or prev
        return d

    def changes(self):
        """Consecutive (t, mission, node) changes: the timeline of what it was doing."""
        out, prev = [], None
        for r in self.rows:
            key = (r["mission"], r["node"], r["target"])
            if key != prev:
                out.append(dict(t=r["t"], mission=r["mission"], node=r["node"], target=r["target"], act=r["act"],
                                x=r["x"], y=r["y"], narrative=r["narrative"]))
                prev = key
        return out

    def summary(self, max_lines=80):
        """A text summary a person (or Claude) can read: the timeline, faults / warnings, distances, pose error."""
        L = []
        if not self.rows:
            return f"{self.name}: no status samples"
        t0, t1 = self.rows[0]["t"], self.rows[-1]["t"]
        L.append(f"run {self.name}: profile {self.profile or '?'}, stage {self.stage}, {t1 - t0:.1f} s, {len(self.rows)} samples, "
                 f"{len(self.events)} events")
        L.append(f"driven (estimate): {self.distance():.2f} m" + (f", truth {self.distance('truth'):.2f} m" if any(r['truth'] for r in self.rows) else ""))
        pe = self.pose_errors()
        if pe:
            e = sorted(x[1] for x in pe)
            L.append(f"pose error vs truth: median {e[len(e) // 2]:.3f} m, p95 {e[int(0.95 * (len(e) - 1))]:.3f} m, max {e[-1]:.3f} m; "
                     f"heading median {sorted(abs(x[2]) for x in pe)[len(pe) // 2]:.1f} deg")
        acts = {}
        for a, b in zip(self.rows, self.rows[1:]):
            acts[a["act"]] = acts.get(a["act"], 0.0) + (b["t"] - a["t"])
        L.append("time per activity: " + ", ".join(f"{k} {v:.0f} s" for k, v in sorted(acts.items(), key=lambda kv: -kv[1])))
        L.append("timeline (mission / navigator node / target):")
        ch = self.changes()
        step = max(1, len(ch) // max_lines)
        for c in ch[::step]:
            L.append(f"  {c['t']:7.1f} s  {c['mission'] or '-':8s} {c['node'] or '-':13s} target {c['target']!s:6s} at ({c['x']:.2f}, {c['y']:.2f})"
                     + (f"  | {c['narrative'][:110]}" if c["narrative"] else ""))
        bad = [e for e in self.events if e["level"] in ("WARN", "ERROR")]
        if bad:
            L.append(f"warnings / errors ({len(bad)}):")
            seen = set()
            for e in bad:
                key = (e["cat"], e["msg"][:60])
                if key in seen:
                    continue
                seen.add(key)
                L.append(f"  {e['t']:7.1f} s  {e['level']:5s} [{e['cat']}] {e['msg'][:150]}")
                if len(seen) > 40:
                    L.append("  ...")
                    break
        return "\n".join(L)

    def to_json(self, max_rows=1500):
        """Compact form for the dashboard Runs tab."""
        rows = self.rows
        if len(rows) > max_rows:
            s = len(rows) / float(max_rows)
            rows = [rows[int(i * s)] for i in range(max_rows)]
        keep = ("t", "x", "y", "yaw", "std", "truth", "mission", "node", "act", "target", "goal", "v", "w", "narrative", "limit", "tags")
        return dict(name=self.name, profile=self.profile, stage=self.stage, world=self.world, colors=ACT_COLOR,
                    rows=[{k: r[k] for k in keep} for r in rows],
                    plans=[dict(t=r["t"], plan=r["plan"]) for r in self.rows if r.get("plan")][-200:],
                    events=[e for e in self.events if e["level"] in ("WARN", "ERROR") or e["cat"] in ("mission", "nav", "safety")][-400:],
                    summary=self.summary())


def default_world(profile, stage=None):
    """The world from the current config (old logs had no world record)."""
    try:
        from .config import load_config
        from .core import AutonomyCore
        cfg = load_config(profile=profile if profile in ("hardware", "webots") else "hardware", stage=stage or 1,
                          overrides={"dashboard": {"enabled": False}})
        snap = AutonomyCore.world_snapshot(_CfgOnly(cfg))
        snap["from_config"] = True
        return snap
    except Exception as e:                                              # a drawing without the world is still a drawing
        return dict(arena=dict(w=9.0, h=5.0, cx=4.5, cy=2.5), markers={}, rocks=[], craters=[], tasks={}, waypoints={}, error=repr(e))


class _CfgOnly:
    """Enough of a core for world_snapshot (no camera, threads or files)."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.f = dict(cfg.get("features", {}))
