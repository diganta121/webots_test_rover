"""Pattern test: drive a fixed pattern and compare how far each odometry source drifts.

Sources: cmd (command model), enc (wheel encoders), imu (IMU velocity + yaw), vo (visual odometry), ekf (fused), slam
(last scan-match pose), truth (simulator / Webots supervisor).  With truth, errors are against the true path; without it,
a returning pattern (square, out_and_back, figure8, spin) should end where it started, so the 'closure' of each source shows
its drift.  Tape-measure the real end offset afterwards and enter it to get true errors on the real rover.
Results are saved to logs/pattern_*.json.  Run it from the dashboard Tools tab or `python tools/run_part.py pattern`.
"""
import json
import math
import os
import threading
import time

import numpy as np

from .mathutil import wrap
from .slam import relative

PATTERNS = ["square", "out_and_back", "figure8", "spin", "straight"]


def segments(name, size=1.0, speed=0.12, turn=0.5):
    """[(v, w, seconds)] of COMMANDED motion."""
    t_side = size / speed
    if name == "square":
        return [(speed, 0.0, t_side), (0.0, turn, (math.pi / 2) / turn)] * 4
    if name == "out_and_back":
        return [(speed, 0.0, t_side), (0.0, turn, math.pi / turn), (speed, 0.0, t_side), (0.0, turn, math.pi / turn)]
    if name == "straight":
        return [(speed, 0.0, t_side)]
    if name == "spin":
        return [(0.0, turn, 2 * math.pi / turn), (0.0, -turn, 2 * math.pi / turn)]
    if name == "figure8":
        r = size / 2.0
        w = speed / r
        T = 2 * math.pi / w
        return [(speed, w, T), (speed, -w, T)]
    raise ValueError(f"unknown pattern {name}")


def analyse(name, start, samples, dists, seen, has_truth):
    """start / samples: {source: [x, y, yaw]} snapshots. Returns the comparison table and paths (start-relative)."""
    res = dict(pattern=name, has_truth=has_truth, sources={}, paths={})
    truth_rel = [relative(np.array(start["truth"]), np.array(s["truth"])) for s in samples] if has_truth else None
    for k in ("cmd", "enc", "imu", "vo", "ekf", "slam", "truth"):
        if k not in samples[-1] or not seen.get(k):
            continue
        rel = [relative(np.array(start[k]), np.array(s[k])) for s in samples]
        end = rel[-1]
        d = dict(end=[round(float(x), 4) for x in end], closure_m=round(float(math.hypot(end[0], end[1])), 3),
                 yaw_end_deg=round(math.degrees(float(end[2])), 2), path_m=round(float(dists.get(k, 0.0)), 3))
        if truth_rel is not None and k != "truth":
            te = truth_rel[-1]
            d["err_vs_truth_m"] = round(float(math.hypot(end[0] - te[0], end[1] - te[1])), 3)
            d["yaw_err_vs_truth_deg"] = round(math.degrees(abs(wrap(end[2] - te[2]))), 2)
            n = min(len(rel), len(truth_rel))
            d["rms_vs_truth_m"] = round(float(np.sqrt(np.mean([(rel[i][0] - truth_rel[i][0]) ** 2 + (rel[i][1] - truth_rel[i][1]) ** 2 for i in range(n)]))), 3)
        res["sources"][k] = d
        res["paths"][k] = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in rel[:: max(1, len(rel) // 200)]]
    if truth_rel is not None:
        tp = np.array([r[:2] for r in truth_rel])
        res["truth_path_m"] = round(float(np.sum(np.hypot(*np.diff(tp, axis=0).T))), 3) if len(tp) > 1 else 0.0
        for k, d in res["sources"].items():
            if d["path_m"] and res["truth_path_m"] > 0.05:
                d["path_err_pct"] = round(100.0 * (d["path_m"] - res["truth_path_m"]) / res["truth_path_m"], 1)
    return res


class PatternRunner:
    def __init__(self, app):
        self.app = app
        self.thread = None
        self.state = dict(running=False, name="", progress=0.0, result=None, msg="")
        self._cancel = False

    def snapshot(self):
        return dict(self.state, patterns=PATTERNS)

    def cancel(self):
        self._cancel = True
        self.app.core.override = None

    def start(self, name="square", size=1.0, speed=0.12, turn=0.5, repeats=1):
        if self.thread and self.thread.is_alive():
            return False
        if name not in PATTERNS:
            return False
        self._cancel = False
        self.thread = threading.Thread(target=self._run, args=(name, size, speed, turn, repeats), daemon=True, name="pattern")
        self.thread.start()
        return True

    def set_measured(self, dx, dy, dyaw_deg):
        r = self.state.get("result")
        if not r:
            return None
        r["measured_end"] = [float(dx), float(dy), float(dyaw_deg)]
        for v in r["sources"].values():
            end = v["end"]
            v["err_vs_measured_m"] = round(float(math.hypot(end[0] - dx, end[1] - dy)), 3)
            v["yaw_err_vs_measured_deg"] = round(math.degrees(abs(wrap(end[2] - math.radians(dyaw_deg)))), 2)
        return r

    def _wait(self, sec, sample):
        core = self.app.core
        t0 = core.t_prev or 0.0
        last = t0
        while (core.t_prev or 0.0) - t0 < sec:
            if self._cancel:
                return False
            if (core.t_prev or 0.0) - last >= 0.25:
                last = core.t_prev or 0.0
                sample()
            time.sleep(0.005)
        return True

    def _run(self, name, size, speed, turn, repeats):
        app = self.app
        st = self.state
        st.update(running=True, name=name, progress=0.0, result=None, msg="starting")
        try:
            core = app.core
            core.stop()
            time.sleep(0.2)
            with app.lock:
                core.reset_tracks()
                start = {k: [float(x) for x in v] for k, v in core.tracks.items()}
            has_truth = core.status.get("truth") is not None
            samples = []

            def sample():
                samples.append({k: [float(x) for x in v] for k, v in core.tracks.items()})
            sample()
            core._event(f"pattern '{name}' started: size {size} m, speed {speed} m/s, turn {turn} rad/s", "INFO", "pattern")
            segs = segments(name, size, speed, turn) * max(1, int(repeats))
            total, done = sum(s[2] for s in segs), 0.0
            for v, w, sec in segs:
                core.override = (v, w, 1e18)
                ok = self._wait(sec, sample)
                done += sec
                st["progress"] = round(done / total, 3)
                if not ok:
                    break
            core.override = (0.0, 0.0, 1e18)
            self._wait(1.0, sample)
            core.override = None
            sample()
            st["result"] = analyse(name, start, samples, dict(core.track_dist), dict(core.track_seen), has_truth)
            st["msg"] = "cancelled" if self._cancel else "done"
            fn = os.path.join(app.log_dir, time.strftime("pattern_%Y%m%d_%H%M%S.json"))
            with open(fn, "w") as f:
                json.dump(st["result"], f)
            core._event(f"pattern '{name}' finished: " + ", ".join(f"{k} closure {v['closure_m']} m" for k, v in st["result"]["sources"].items()),
                        "INFO", "pattern", file=fn)
        except Exception as e:
            st["msg"] = f"error: {e!r}"
            self.app.core.override = None
        finally:
            st["running"] = False
