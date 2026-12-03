"""Per-section timing: rolling windows (median / p95 / max over the last seconds) and budgets.

The core times every section of one control tick (imu, odometry, filter, vision_poll, tags, lidar, slam, map, depth, yolo,
nav, safety, total); the App adds the whole tick (read_frame + step + apply). `Timing.table()` is what the dashboard
timing card shows, `Timing.ema` feeds the graph signals `time.<section>_ms`.
"""
import collections
import time

SECTIONS = ["imu", "odometry", "filter", "vision_poll", "tags", "lidar", "slam", "map", "depth", "yolo", "nav", "safety", "total", "tick"]

# Share of the control period each section may use before it is shown red (p95 > budget).
# 'total' = the core step, 'tick' = read_frame + step + apply. The rest of a period is for the other threads and the OS.
BUDGET_SHARE = dict(imu=0.04, odometry=0.06, filter=0.06, vision_poll=0.12, tags=0.08, lidar=0.18, slam=0.14, map=0.08,
                    depth=0.08, yolo=0.04, nav=0.10, safety=0.06, total=0.60, tick=0.75)


class Timing:
    def __init__(self, window_s=10.0, maxlen=3000):
        self.window_s = window_s
        self.win = {n: collections.deque(maxlen=maxlen) for n in SECTIONS}
        self.ema = {}
        self._cache = None
        self._cache_t = 0.0

    def add(self, t, name, ms):
        d = self.win.get(name)
        if d is None:
            d = self.win[name] = collections.deque(maxlen=3000)
        d.append((t, ms))
        old = self.ema.get(name)
        self.ema[name] = ms if old is None else old + 0.1 * (ms - old)

    def table(self, now, period_s, max_age=0.5):
        """{section: dict(p50, p95, max, n, budget, over)} over the last window_s seconds; cached for max_age s of wall time."""
        w = time.monotonic()
        if self._cache is not None and w - self._cache_t < max_age:
            return self._cache
        out = {}
        for name, d in self.win.items():
            vals = sorted(ms for (t, ms) in list(d) if now - t <= self.window_s)
            if not vals:
                continue
            n = len(vals)
            p95 = vals[min(n - 1, int(0.95 * n))]
            budget = BUDGET_SHARE.get(name, 0.1) * period_s * 1000.0
            out[name] = dict(p50=round(vals[n // 2], 3), p95=round(p95, 3), max=round(vals[-1], 3), n=n, budget=round(budget, 2),
                             over=bool(p95 > budget))
        self._cache, self._cache_t = out, w
        return out
