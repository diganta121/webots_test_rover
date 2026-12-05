"""Event log (ring buffer + JSONL file) and the periodic sample log.

Every module logs through  core.log(msg, level, cat, **data).  Levels DEBUG < INFO < WARN < ERROR.
Categories used: core mission nav search vision imu enc ekf slam depth yolo safety memory hw selftest tune pattern config narrate terrain
"""
import collections
import json
import os
import time

LEVELS = {"DEBUG": 10, "INFO": 20, "WARN": 30, "ERROR": 40}


class RunLogger:
    def __init__(self, directory, stage, profile, max_events=5000, write_debug=False):
        os.makedirs(directory, exist_ok=True)
        name = time.strftime("%Y%m%d_%H%M%S") + f"_stage{stage}_{profile}.jsonl"
        self.path = os.path.join(directory, name)
        self.f = open(self.path, "a", encoding="utf-8")
        self.events = collections.deque(maxlen=max_events)
        self.next_id = 1
        self.write_debug = write_debug
        self._last = 0.0
        self.counts = collections.Counter()

    # ------------------------------------------------------------------ events
    def event(self, t, msg, level="INFO", cat="core", **data):
        e = dict(id=self.next_id, t=round(float(t), 3), wall=time.strftime("%H:%M:%S"), level=level, cat=cat, msg=str(msg))
        if data:
            e["data"] = {k: (round(v, 4) if isinstance(v, float) else v) for k, v in data.items()}
        self.next_id += 1
        self.counts[level] += 1
        self.events.append(e)
        if level != "DEBUG" or self.write_debug:
            try:
                self.f.write(json.dumps(e, default=str) + "\n")
                self.f.flush()
            except ValueError:
                pass
        return e

    def query(self, since=0, level="INFO", cats=None, q="", limit=800):
        lv = LEVELS.get(level, 20)
        q = (q or "").lower()
        out = []
        for e in list(self.events):
            if e["id"] <= since or LEVELS.get(e["level"], 20) < lv:
                continue
            if cats and e["cat"] not in cats:
                continue
            if q and q not in e["msg"].lower() and q not in json.dumps(e.get("data", {})).lower():
                continue
            out.append(e)
        return out[-limit:]

    @property
    def recent(self):                      # (t, msg) pairs, kept for older callers
        return [(e["t"], e["msg"]) for e in list(self.events)[-60:]]

    def categories(self):
        return sorted({e["cat"] for e in list(self.events)})

    def world(self, t, w):
        """The world of this run (arena, markers, layout rocks / craters, tasks, waypoints, start pose) so a log can be drawn
        later without the config (tools/plot_run.py, the dashboard Runs tab). Written again when the world changes."""
        try:
            self.f.write(json.dumps({"t": round(float(t), 3), "world": w}, default=str) + "\n")
            self.f.flush()
        except ValueError:
            pass

    # ------------------------------------------------------------------ samples
    def sample(self, t, status):
        if t - self._last < 0.2:
            return
        self._last = t
        try:
            self.f.write(json.dumps({"t": round(t, 3), "sample": status}, default=str) + "\n")
        except ValueError:
            pass

    def close(self):
        try:
            self.f.close()
        except Exception:
            pass


class SeriesBuffer:
    """Fixed-rate numeric time series for the graphs tab (name -> deque of values aligned with t)."""

    def __init__(self, maxlen=6000):
        self.maxlen = maxlen
        self.t = collections.deque(maxlen=maxlen)
        self.data = {}

    def add(self, t, values):
        self.t.append(float(t))
        n = len(self.t)
        for k, v in values.items():
            d = self.data.get(k)
            if d is None:
                d = self.data[k] = collections.deque([float("nan")] * (n - 1), maxlen=self.maxlen)
            d.append(float(v) if v is not None else float("nan"))
        for k, d in self.data.items():
            while len(d) < n:
                d.append(float("nan"))

    def names(self):
        return sorted(self.data)

    def get(self, names, since_t=None, max_points=800):
        ts = list(self.t)
        i0 = 0
        if since_t is not None:
            while i0 < len(ts) and ts[i0] <= since_t:
                i0 += 1
        step = max(1, (len(ts) - i0) // max_points)
        out = dict(t=ts[i0::step])
        for k in names:
            d = self.data.get(k)
            out[k] = [None if (x != x) else round(x, 5) for x in list(d)[i0::step]] if d is not None else []
        return out

    def to_csv(self, names=None):
        names = names or self.names()
        rows = ["t," + ",".join(names)]
        cols = [list(self.data[n]) for n in names]
        for i, t in enumerate(self.t):
            rows.append(f"{t:.3f}," + ",".join("" if c[i] != c[i] else f"{c[i]:.5g}" for c in cols))
        return "\n".join(rows)
