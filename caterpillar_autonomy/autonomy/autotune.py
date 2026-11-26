"""Auto-tuner: guided experiments on the real rover (or the simulator) that measure instead of guess.

  turn_sweep   spin full revolutions at increasing rate / PWM with a marker in view. The fastest setting whose detection
               stays reliable (marker seen in >= min_frames_in_view camera frames EVERY revolution) becomes the search speed.
               This automatically accounts for motion blur, vibration and the real camera frame rate.
  deadband     (hardware) ramp forward PWM until the IMU feels the rover move -> hardware.pwm_min
  heading_pid  60-degree step turns for a grid of (kp, kd); cost = settling time + overshoot -> approach.k_w / kd_w
  ramps        forward pulses at increasing acceleration; keep the highest one with little slip (IMU slip ratio) -> safety.accel_mps2
  approach     drive to a marker's standoff with different (v_max, k_w): time + arrival error + heading error -> approach.*
Results stay PENDING until you press Apply (live) or Save (written to config/user_overrides.yaml, like the self-test).
Needs: IMU data (stage >= 2) for turn_sweep / heading_pid / ramps, a visible marker for turn_sweep / approach, clear floor.
"""
import math
import threading
import time

import numpy as np

from .mathutil import wrap

EXPERIMENTS = [
    ("turn_sweep", "Search sweep speed", "Spins full revolutions at rising speed with a marker in view; keeps the fastest speed that still sees it every revolution."),
    ("deadband", "Minimum drive PWM", "Ramps forward PWM until the IMU feels the rover move (real rover only)."),
    ("heading_pid", "Turn PID (kp, kd)", "60-degree step turns for a grid of gains; minimises settling time and overshoot."),
    ("ramps", "Acceleration limit", "Forward pulses at increasing acceleration; keeps the highest one with little wheel slip."),
    ("approach", "Approach trials", "Drives to a marker with different speed / steering gain; scores time, position and heading error."),
]

DEFAULTS = dict(
    turn_sweep=dict(rates=[0.3, 0.45, 0.6, 0.8, 1.0, 1.3], pwms=[70, 85, 100, 120, 140, 170, 200], revs=2, marker=0, reliable=0.95),
    deadband=dict(start=30, stop=170, step=5, hold_s=0.9),
    heading_pid=dict(kp=[0.8, 1.2, 1.8, 2.6], kd=[0.0, 0.2, 0.4], step_deg=60, settle_deg=4.0),
    ramps=dict(accel=[0.3, 0.6, 1.0, 1.6], dist_m=0.6, speed=0.15, min_slip_ratio=0.8),
    approach=dict(v_max=[0.12, 0.2, 0.3], k_w=[1.0, 1.5, 2.2], marker=0, max_s=60.0),
)


class Cancelled(Exception):
    pass


class AutoTuner:
    def __init__(self, app):
        self.app = app
        self.settings = {k: {kk: (list(vv) if isinstance(vv, list) else vv) for kk, vv in v.items()} for k, v in DEFAULTS.items()}
        self.results = {k: dict(status="pending", msg="", table=[], best=None, proposal={}) for k, _, _ in EXPERIMENTS}
        self.prompt = None
        self._answer = None
        self._ev = threading.Event()
        self.thread = None
        self._cancel = False
        self.current = None
        self.pending = {}
        self.auto_answer = None          # tests: answer every prompt automatically

    # ------------------------------------------------------------------ API
    def snapshot(self):
        return dict(experiments=[dict(id=i, title=t, desc=d, **self.results[i]) for i, t, d in EXPERIMENTS], settings=self.settings,
                    prompt=self.prompt, busy=bool(self.thread and self.thread.is_alive()), current=self.current, pending=self.pending)

    def set_setting(self, exp, key, value):
        if exp in self.settings and key in self.settings[exp]:
            old = self.settings[exp][key]
            self.settings[exp][key] = [float(x) for x in value] if isinstance(old, list) else type(old)(value[0] if isinstance(value, list) else value)
            return True
        return False

    def run(self, ids):
        if self.thread and self.thread.is_alive():
            return False
        self._cancel = False
        self.app.core.stop()
        self.thread = threading.Thread(target=self._run, args=(list(ids),), daemon=True, name="autotune")
        self.thread.start()
        return True

    def answer(self, v):
        self._answer = v
        self._ev.set()

    def cancel(self):
        self._cancel = True
        self._ev.set()
        self.app.core.override = None
        self.app.raw_pwm = None

    def apply(self):
        for path, v in self.pending.items():
            self.app.set_param(path, v, persist=False)
        return len(self.pending)

    def save(self):
        for path, v in self.pending.items():
            self.app.set_param(path, v, persist=True)
        n = len(self.pending)
        self.pending = {}
        return n

    # ------------------------------------------------------------------ plumbing
    @property
    def core(self):
        return self.app.core

    def now(self):
        return self.core.t_prev or 0.0

    def wait(self, sec):
        t0 = self.now()
        while self.now() - t0 < sec:
            if self._cancel:
                raise Cancelled()
            time.sleep(0.005)

    def ask(self, text, options=("Ready",), timeout=600):
        if self.auto_answer is not None:
            return self.auto_answer
        self._answer = None
        self._ev.clear()
        self.prompt = dict(text=text, options=list(options))
        t0 = time.time()
        while not self._ev.wait(0.1):
            if self._cancel or time.time() - t0 > timeout:
                self.prompt = None
                raise Cancelled()
        self.prompt = None
        if self._cancel:
            raise Cancelled()
        return self._answer

    def cmd(self, v=0.0, w=0.0, pwm=None):
        self.core.override = (v, w, 1e18, pwm)

    def halt(self, settle=0.6):
        self.cmd(0.0, 0.0)
        self.app.raw_pwm = None
        self.wait(settle)
        self.core.override = None

    def yaw(self):
        """Unwrapped IMU yaw (rad) or None."""
        c = self.core
        if c.imu.raw is None:
            return None
        y = c.imu.raw
        if getattr(self, "_yl", None) is None:
            self._yl, self._yu = y, y
        self._yu += wrap(y - self._yl)
        self._yl = y
        return self._yu

    def reset_yaw(self):
        self._yl = None

    def hardware(self):
        return getattr(self.app.io, "motor", None) is not None

    def propose(self, path, value):
        self.pending[path] = value

    def log(self, msg, level="INFO", **data):
        self.core._event(msg, level, "tune", **data)

    # ------------------------------------------------------------------ driver
    def _run(self, ids):
        try:
            for i, _, _ in EXPERIMENTS:
                if i not in ids:
                    continue
                self.current = i
                r = self.results[i]
                r.update(status="running", msg="", table=[], best=None, proposal={})
                self.log(f"auto-tune '{i}' started")
                try:
                    getattr(self, "x_" + i)(r)
                    if r["status"] == "running":
                        r["status"] = "done"
                except Cancelled:
                    r["status"], r["msg"] = "cancelled", "cancelled"
                except Exception as e:
                    r["status"], r["msg"] = "error", f"{e!r}"
                    self.log(f"auto-tune {i} failed: {e!r}", "ERROR")
                finally:
                    self.core.override = None
                    self.app.raw_pwm = None
                self.log(f"auto-tune '{i}': {r['status']} {r['msg']}", "INFO" if r["status"] == "done" else "WARN", proposal=r["proposal"])
        finally:
            self.current = None
            self.prompt = None

    # ------------------------------------------------------------------ experiments
    def x_turn_sweep(self, r):
        s = self.settings["turn_sweep"]
        if self.yaw() is None:
            r.update(status="error", msg="needs the IMU (stage >= 2 with IMU data) to count revolutions")
            return
        hw = self.hardware()
        mk = int(s["marker"])
        self.ask(f"Place the rover 1.5-3 m in front of marker {mk}, facing it, with room to spin. Press Ready.")
        cand = s["pwms"] if hw else s["rates"]
        min_frames = int(self.core.cfg["search"]["min_frames_in_view"])
        best = None
        for val in cand:
            self.reset_yaw()
            self.yaw()
            revs, rates = [], []
            for _ in range(int(s["revs"])):
                y0 = self.yaw()
                t0, last_img, frames, seen = self.now(), None, 0, 0
                if hw:
                    self.cmd(0.0, 0.5, int(val))
                else:
                    self.cmd(0.0, float(val))
                while abs(self.yaw() - y0) < 2 * math.pi:
                    if self._cancel:
                        raise Cancelled()
                    if self.now() - t0 > 45:
                        break
                    img = self.core.last_image
                    if img is not None and img is not last_img:
                        last_img = img
                        frames += 1
                        if any(o.id == mk for o in self.core.obs_all):
                            seen += 1
                    time.sleep(0.002)
                T = self.now() - t0
                revs.append(dict(T=T, frames=frames, seen=seen))
                rates.append(2 * math.pi / max(T, 1e-3))
            self.halt()
            rate = float(np.mean(rates))
            reliab = float(np.mean([x["seen"] >= min_frames for x in revs]))
            row = dict(setting=val, rate_rad_s=round(rate, 3), deg_per_s=round(math.degrees(rate)), reliability=round(reliab, 2),
                       seen_frames=[x["seen"] for x in revs], rev_time_s=round(float(np.mean([x["T"] for x in revs])), 1))
            r["table"].append(row)
            self.log(f"turn_sweep: setting {val}: {row['deg_per_s']} deg/s, tag in {row['seen_frames']} frames per revolution, reliability {reliab:.2f}")
            if reliab >= s["reliable"] and (best is None or rate > best["rate_rad_s"]):
                best = row
            if reliab < 0.5 and best is not None:
                break                                                   # clearly too fast: stop climbing
        if best is None:
            r.update(status="error", msg="the marker was never seen reliably: check that it is in view and the camera works")
            return
        r["best"] = best
        rate = round(0.9 * best["rate_rad_s"], 3)                      # 10 % margin below the limit
        r["proposal"] = {"search.sweep_rate_rad_s": rate, "search.turn_rate_rad_s": rate}
        if hw:
            r["proposal"]["search.turn_pwm"] = int(best["setting"])
        r["msg"] = f"fastest reliable sweep {best['deg_per_s']} deg/s -> using {math.degrees(rate):.0f} deg/s"
        for k, v in r["proposal"].items():
            self.propose(k, v)

    def x_deadband(self, r):
        s = self.settings["deadband"]
        io = self.app.io
        if not hasattr(io, "pwm_to_slots") or getattr(io, "motor", None) is None:
            r.update(status="skipped", msg="needs the real motor board (the simulator has no PWM)")
            return
        if not self.core.motion.valid:
            r.update(status="error", msg="needs IMU acceleration data (19-field IMU line)")
            return
        self.ask("Rover on the FLOOR with 1 m clear ahead. It will creep forward with rising PWM until it moves. Press Ready.")
        found = None
        for pwm in range(int(s["start"]), int(s["stop"]) + 1, int(s["step"])):
            l, rr = io.pwm_to_slots(pwm, pwm)
            self.app.raw_pwm = (l, rr, time.time() + s["hold_s"] + 0.5)
            t0 = self.now()
            moved = False
            while self.now() - t0 < s["hold_s"]:
                if self._cancel:
                    raise Cancelled()
                m = self.core.motion
                if m.vib > self.core.cfg["imu"]["vib_moving"] * 1.5 or abs(m.a_f) > 0.15:
                    moved = True
                time.sleep(0.01)
            r["table"].append(dict(pwm=pwm, moved=moved, vib=round(self.core.motion.vib, 3), a_f=round(self.core.motion.a_f, 3)))
            self.app.raw_pwm = (0, 0, time.time() + 0.4)
            self.wait(0.6)
            if moved:
                found = pwm
                break
        self.app.raw_pwm = None
        if found is None:
            r.update(status="error", msg="never moved: check power and the PWM range")
            return
        r["best"] = dict(pwm_min=found + 5)
        r["proposal"] = {"hardware.pwm_min": found + 5}
        r["msg"] = f"first motion at PWM {found}; hardware.pwm_min = {found + 5}"
        self.propose("hardware.pwm_min", found + 5)

    def x_heading_pid(self, r):
        s = self.settings["heading_pid"]
        a = self.core.cfg["approach"]
        if self.yaw() is None:
            r.update(status="error", msg="needs the IMU (stage >= 2 with IMU data)")
            return
        self.ask("Rover on the floor with room to turn on the spot. It will turn back and forth by 60 degrees. Press Ready.")
        best = None
        for kp in s["kp"]:
            for kd in s["kd"]:
                costs = []
                for sign in (+1, -1):
                    self.reset_yaw()
                    y0 = self.yaw()
                    target = y0 + sign * math.radians(s["step_deg"])
                    t0 = self.now()
                    settled_t, over = None, 0.0
                    while self.now() - t0 < 7.0:
                        if self._cancel:
                            raise Cancelled()
                        y = self.yaw()
                        e = target - y
                        wz = self.core.motion.wz if self.core.motion.valid else 0.0
                        w = max(-a["w_turn_max_rad_s"], min(a["w_turn_max_rad_s"], kp * e - kd * wz))
                        if abs(w) < a["w_min_rad_s"] and abs(e) > math.radians(1.5):
                            w = math.copysign(a["w_min_rad_s"], e)
                        self.cmd(0.0, w)
                        over = max(over, sign * (y - target))
                        if abs(e) < math.radians(s["settle_deg"]):
                            settled_t = settled_t if settled_t is not None else self.now() - t0
                            if self.now() - t0 - settled_t > 0.4:
                                break
                        else:
                            settled_t = None
                        time.sleep(0.01)
                    self.halt(0.4)
                    T = settled_t if settled_t is not None else 7.0
                    costs.append(T + 0.3 * max(math.degrees(over), 0) + (3.0 if settled_t is None else 0.0))
                cost = float(np.mean(costs))
                row = dict(kp=kp, kd=kd, cost=round(cost, 2), settled=all(c < 7 for c in costs))
                r["table"].append(row)
                self.log(f"heading_pid: kp {kp} kd {kd}: cost {cost:.2f}")
                if best is None or cost < best["cost"]:
                    best = row
        r["best"] = best
        r["proposal"] = {"approach.k_w": float(best["kp"]), "approach.kd_w": float(best["kd"])}
        r["msg"] = f"best kp {best['kp']}, kd {best['kd']} (cost {best['cost']})"
        for k, v in r["proposal"].items():
            self.propose(k, v)

    def x_ramps(self, r):
        s = self.settings["ramps"]
        if not self.core.motion.valid:
            r.update(status="error", msg="needs IMU acceleration data")
            return
        self.ask("Rover with at least 1.5 m clear ahead. It makes short forward pulses at rising acceleration and backs up after each. Press Ready.")
        sc = self.core.cfg["safety"]
        old = sc["accel_mps2"]
        best = None
        try:
            for acc in s["accel"]:
                sc["accel_mps2"] = float(acc)
                self.core.motion.slip_ratio = 1.0
                t0, worst, vib = self.now(), 1.0, 0.0
                d0 = self.core.dist_total
                self.cmd(float(s["speed"]), 0.0)
                while self.core.dist_total - d0 < s["dist_m"] and self.now() - t0 < 8.0:
                    if self._cancel:
                        raise Cancelled()
                    worst = min(worst, self.core.motion.slip_ratio)
                    vib = max(vib, self.core.motion.vib)
                    time.sleep(0.01)
                self.halt()
                row = dict(accel=acc, min_slip_ratio=round(worst, 2), peak_vib=round(vib, 2), stalled=bool(self.core.motion.stalled))
                r["table"].append(row)
                self.log(f"ramps: accel {acc} m/s^2: min slip ratio {worst:.2f}")
                if worst >= s["min_slip_ratio"] and (best is None or acc > best["accel"]):
                    best = row
                d1 = self.core.dist_total
                self.cmd(-float(s["speed"]), 0.0)                    # come back
                t1 = self.now()
                while self.core.dist_total - d1 < s["dist_m"] * 0.95 and self.now() - t1 < 8.0:
                    if self._cancel:
                        raise Cancelled()
                    time.sleep(0.01)
                self.halt()
        finally:
            sc["accel_mps2"] = old
        if best is None:
            r.update(status="error", msg="even the gentlest acceleration slipped")
            return
        r["best"] = best
        r["proposal"] = {"safety.accel_mps2": float(best["accel"]), "safety.decel_ramp_mps2": round(float(best["accel"]) * 2.0, 2)}
        r["msg"] = f"highest acceleration with little slip: {best['accel']} m/s^2"
        for k, v in r["proposal"].items():
            self.propose(k, v)

    def x_approach(self, r):
        s = self.settings["approach"]
        core = self.core
        mk = int(s["marker"])
        if core.cfg["markers"].get(mk) is None:
            r.update(status="error", msg=f"marker {mk} is not in the map")
            return
        self.ask(f"Place the rover in the open where marker {mk} is visible from 2.5 m or more. It drives to the marker's standoff point "
                 "for every setting; between trials it returns to this start by itself (stage >= 4), otherwise you are asked to move it. Press Ready.")
        a = core.cfg["approach"]
        mc = core.cfg["mission"]
        old = (a["v_max_mps"], a["k_w"], list(mc["tour"]), mc["mode"])
        start_pose = core.ekf.x.copy() if core.ekf.initialised else None
        best = None
        try:
            for vmax in s["v_max"]:
                for kw in s["k_w"]:
                    a["v_max_mps"], a["k_w"] = float(vmax), float(kw)
                    row = self._trial(mk, s["max_s"])
                    row.update(v_max=vmax, k_w=kw)
                    r["table"].append(row)
                    self.log(f"approach: v_max {vmax} k_w {kw}: {row['result']} t={row['time_s']} s pos_err={row['pos_err_m']} m head_err={row['head_err_deg']} deg")
                    if row["result"] == "ok" and (best is None or row["cost"] < best["cost"]):
                        best = row
                    if core.cfg["features"]["ekf"] and start_pose is not None:
                        self._goto_point(start_pose)
                    else:
                        self.ask("Move the rover back to the start position and press Ready.")
        finally:
            a["v_max_mps"], a["k_w"] = old[0], old[1]
            mc["tour"], mc["mode"] = old[2], old[3]
            core.cfg["tasks"].pop("_tuner_start", None)
        if best is None:
            r.update(status="error", msg="no trial reached the marker")
            return
        r["best"] = best
        r["proposal"] = {"approach.v_max_mps": float(best["v_max"]), "approach.k_w": float(best["k_w"])}
        r["msg"] = f"best: v_max {best['v_max']} m/s, k_w {best['k_w']} (cost {best['cost']})"
        for k, v in r["proposal"].items():
            self.propose(k, v)

    def _start_mission(self, tour):
        core = self.core
        core.cfg["mission"]["tour"] = tour
        core.mission.mode = "tour"
        core.mission.state, core.mission.running = "STOPPED", False
        core.start(self.now())

    def _wait_mission(self, max_s):
        core = self.core
        t0 = self.now()
        while self.now() - t0 < max_s:
            if self._cancel:
                raise Cancelled()
            if core.mission.state in ("PAUSE", "DONE", "FAULT"):
                break
            time.sleep(0.01)
        return self.now() - t0

    def _trial(self, marker, max_s):
        core = self.core
        self._start_mission([marker])
        T = self._wait_mission(max_s)
        st = core.mission.state
        tr = core.nav.tr
        ok = core.nav.mode == "ARRIVED"
        pos = tr.dist if tr.valid else 9.9
        head = abs(math.degrees(wrap(tr.nh + math.pi))) if tr.valid else 90.0
        core.stop()
        self.halt()
        cost = T + 30.0 * pos + 0.15 * head if ok else 999.0
        return dict(result="ok" if ok else ("fault" if st == "FAULT" else "timeout"), time_s=round(T, 1), pos_err_m=round(pos, 3),
                    head_err_deg=round(head, 1), cost=round(cost, 1))

    def _goto_point(self, pose):
        self.core.cfg["tasks"]["_tuner_start"] = dict(x=float(pose[0]), y=float(pose[1]), yaw=float(pose[2]))
        self._start_mission(["p:_tuner_start"])
        self._wait_mission(60)
        self.core.stop()
        self.halt()
