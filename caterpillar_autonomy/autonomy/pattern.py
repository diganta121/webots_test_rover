"""Pattern test: drive a fixed pattern and compare how far each odometry source drifts.

Sources: cmd (command model), enc (wheel encoders), imu (IMU velocity + yaw), vo (visual odometry), ekf (fused), slam
(last scan-match pose), truth (simulator / Webots supervisor).  With truth, errors are against the true path; without it,
a returning pattern (square, out_and_back, figure8, spin) should end where it started, so the 'closure' of each source shows
its drift.  Tape-measure the real end offset afterwards and enter it to get true errors on the real rover.
The drive is CLOSED LOOP: a turn ends when the measured yaw change reaches the target, a drive leg when the measured distance does
(never on a clock alone), each with a timeout; when the safety supervisor holds the motors the segment clock pauses, and the run
aborts after pattern.hold_abort_s.  It refuses to start under e-stop, RC manual, a safety hold or a running mission.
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


# a limit that only slows the rover is not a hold
SOFT_LIMITS = ("speed reduced for clearance",)


def segment_target(v, w, sec):
    """How a commanded segment is judged: ('turn', radians) for a pivot / arc, ('drive', metres) for a straight leg."""
    if abs(w) > 1e-6:
        return "turn", w * sec
    return "drive", abs(v) * sec


class PatternRunner:
    def __init__(self, app):
        self.app = app
        self.thread = None
        self.state = dict(running=False, name="", progress=0.0, result=None, msg="")
        self._cancel = False
        self.pc = app.cfg["pattern"]

    def snapshot(self):
        return dict(self.state, patterns=PATTERNS)

    def cancel(self):
        self._cancel = True
        self.app.core.override = None

    def preflight(self, size=0.0):
        """Empty string when it is safe to start, else why not (shown in the state message). size: the longest straight leg (m)."""
        core = self.app.core
        fr = self.app.last_frame
        if core.estop or (fr is not None and fr.estop):
            return "refused: e-stop is active"
        if fr is not None and fr.manual:
            return "refused: RC is in manual (CH5): switch to auto first"
        if fr is not None and not fr.link_ok:
            return "refused: motor link is down"
        if core.safety.hold:
            return f"refused: safety hold ({core.safety.hold})"
        if core.wd.critical:
            return f"refused: watchdog critical ({core.wd.text()})"
        if core.mission.running:
            return "refused: a mission is running (stop it first)"
        scene = core.safety.scene_problem(core.t_prev or 0.0, float(size) + float(self.app.cfg["pattern"]["front_margin_m"]))
        if scene:
            return "refused: " + scene
        return ""

    def start(self, name="square", size=1.0, speed=0.12, turn=0.5, repeats=1):
        if self.thread and self.thread.is_alive():
            return False
        if name not in PATTERNS:
            return False
        why = self.preflight(size)
        if why:
            self.state.update(running=False, name=name, msg=why)
            self.app.core._event(f"pattern '{name}' {why}", "WARN", "pattern")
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

    # ---- closed loop helpers
    def _loop_source(self):
        core = self.app.core
        if core.f["imu"] and core.motion.valid:
            return "imu"
        if core.ekf.initialised:
            return "ekf"
        if core.f["encoders"]:
            return "enc"
        return "cmd"

    def _pose(self, src):
        """Where `src` says the rover is; "odo" = the odometry the core drives with (wheels, corrected by the cameras): it never jumps at a tag."""
        return self.app.core.hist.pose_at(math.inf) if src == "odo" else self.app.core.tracks[src]

    def _held(self):
        """'' when the motors follow the request, else why they do not (safety output differs from the request)."""
        core, fr = self.app.core, self.app.last_frame
        if core.estop or (fr is not None and fr.estop):
            return "estop"
        if fr is not None and fr.manual:
            return "manual"
        if fr is not None and not fr.link_ok:
            return "link lost"
        if core.safety.hold:
            return core.safety.hold
        lim = core.safety.info.get("limit", "")
        return lim if (lim and lim not in SOFT_LIMITS) else ""

    def _pwm(self):
        """Pivots use the same raw PWM as the search turns on hardware (mixer PWM for a small w may not move a loaded skid steer)."""
        if self.app.cfg["profile"] != "hardware":
            return None
        return self.app.cfg["search"].get("turn_pwm") or None

    def _segment(self, idx, v, w, sec, sample, carry):
        """Run one segment until the MEASURED yaw / distance is reached.  Returns the record (ok, reason, requested, measured, held_s)."""
        core, pc = self.app.core, self.pc
        kind, target = segment_target(v, w, sec)
        sgn = math.copysign(1.0, w) if kind == "turn" else 1.0
        nominal = abs(target)
        target = max(0.0, nominal + sgn * carry.get(kind, 0.0))         # shortfall / coast of the earlier legs of this kind is made up here
        src = self._loop_source() if kind == "turn" else "odo"           # the IMU turns right but adds up its accelerometer to a distance: 16 % too long, legs too short
        pivot = abs(v) < 1e-6 and abs(w) > 1e-6
        pwm = self._pwm() if pivot else None
        early = math.radians(float(pc["early_deg"])) if kind == "turn" else 0.0
        limit_s = float(pc["timeout_factor"]) * sec
        rec = dict(index=idx, kind=kind, v=v, w=w, requested=round(math.degrees(nominal) if kind == "turn" else nominal, 3),
                   unit="deg" if kind == "turn" else "m", source=src, ok=False, reason="", measured=0.0, held_s=0.0, seconds=0.0)
        p0 = tuple(self._pose(src))
        last_yaw, yaw_acc, clock, held_run, held_tot = float(p0[2]), 0.0, 0.0, 0.0, 0.0
        t_last = last_sample = core.t_prev or 0.0
        core.override = (v, w, 1e18) + ((pwm,) if pwm else ())
        settle_left = None                                               # after the target: stop, and measure the coast too
        while True:
            if self._cancel:
                rec["reason"] = "cancelled"
                break
            time.sleep(0.005)
            t = core.t_prev or 0.0
            dt = t - t_last
            if dt <= 0.0:
                continue
            t_last = t
            p = self._pose(src)
            yaw_acc += wrap(float(p[2]) - last_yaw)
            last_yaw = float(p[2])
            dist = float(math.hypot(p[0] - p0[0], p[1] - p0[1]))
            if t - last_sample >= 0.25:
                last_sample = t
                sample()
            why = self._held()
            if why:                                                     # the motors are not doing what we asked: pause the clock
                held_run += dt
                held_tot += dt
                self.state["msg"] = f"held by safety: {why}"
                if held_run > float(pc["hold_abort_s"]):
                    rec["reason"] = f"held by safety for {held_run:.1f} s: {why}"
                    break
                continue
            if held_run:
                self.state["msg"] = "running"
            held_run = 0.0
            if settle_left is not None:
                settle_left -= dt
                if settle_left <= 0.0:
                    break
                continue
            clock += dt
            done = abs(yaw_acc) if kind == "turn" else dist
            if done >= abs(target) - early:
                rec["ok"] = True
                core.override = (0.0, 0.0, 1e18)
                settle_left = float(pc["settle_s"])
                continue
            if clock > limit_s:
                rec["reason"] = f"timeout after {clock:.1f} s ({done:.2f} of {abs(target):.2f} {'rad' if kind == 'turn' else 'm'} measured)"
                break
        if rec["ok"]:                                                    # cumulative signed residual (requested - got) of this kind
            got = abs(yaw_acc) if kind == "turn" else dist
            carry[kind] = carry.get(kind, 0.0) + sgn * (nominal - got)
        rec.update(measured=round(math.degrees(yaw_acc) if kind == "turn" else dist, 3), held_s=round(held_tot, 2), seconds=round(clock, 2))
        return rec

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
            recs, failed, carry = [], None, {}
            st["msg"] = "running"
            for i, (v, w, sec) in enumerate(segs):
                rec = self._segment(i, v, w, sec, sample, carry)
                recs.append(rec)
                st["progress"] = round((i + 1) / len(segs), 3)
                if not rec["ok"]:
                    failed = rec
                    break
            core.override = (0.0, 0.0, 1e18)
            self._wait(1.0, sample)
            core.override = None
            sample()
            st["result"] = analyse(name, start, samples, dict(core.track_dist), dict(core.track_seen), has_truth)
            st["result"].update(segments=recs, held_s=round(sum(r["held_s"] for r in recs), 2),
                                failures=[dict(index=r["index"], reason=r["reason"]) for r in recs if not r["ok"]], complete=failed is None)
            if failed is not None:
                st["msg"] = ("cancelled" if failed["reason"] == "cancelled" else
                             f"FAILED at segment {failed['index'] + 1}/{len(segs)} ({failed['kind']}): {failed['reason']}")
                core._event(f"pattern '{name}' {st['msg']}", "WARN", "pattern")
            else:
                st["msg"] = "done"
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
