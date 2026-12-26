"""Auto-tuner: guided experiments on the real rover (or the simulator) that measure instead of guess.

  turn_sweep   turn LEFT 45 deg and back RIGHT 45 deg at increasing rate / PWM with a marker straight ahead. The fastest setting
               whose detection stays reliable (marker seen in >= min_frames_in_view camera frames every pass through the view)
               becomes the search speed. This automatically accounts for motion blur, vibration and the real camera frame rate.
  deadband     (hardware) ramp forward PWM until the IMU feels the rover move -> hardware.pwm_min
  heading_pid  60-degree step turns for a grid of (kp, kd); cost = settling time + overshoot -> approach.k_w / kd_w
  ramps        forward pulses at increasing acceleration; keep the highest one with little slip (IMU slip ratio) -> safety.accel_mps2
  approach     drive to a marker's standoff with different (v_max, k_w): time + arrival error + heading error -> approach.*
  cmd_model    drive / turn in front of a tag; the tag (camera) and the IMU measure what really happened
               -> cmd_model.v_gain / w_gain (the stage-1 dead reckoning and the search turn counting depend on these)
  straight     (hardware) drive straight; the heading drift measures the left/right imbalance -> hardware.trim_right
  latency      wiggle with a tag in view: the lag between the camera bearing and the IMU heading -> camera.latency_s;
               a turn step: the delay until the gyro responds -> cmd_model.lag_s, safety.cmd_delay_s;
               IMU line gaps -> imu.predict_max_s (how long a gap may be bridged by prediction)
Results stay PENDING until you press Apply (live) or Save (written to config/user_overrides.yaml, like the self-test).
Every experiment ANNOUNCES what it will do (prompt + dashboard narrative), moves in small steps, never turns without a measured
stop (turnguard.guarded_turn: wrong sign / more than |goal| + 45 deg / stop lead) and has a declared MOTION BUDGET (max turning,
max distance, see EXPERIMENT_MOTION): when the measured motion exceeds it the experiment stops and says so.
Needs: IMU data (stage >= 2) for turn_sweep / heading_pid / ramps, a visible marker for turn_sweep / approach, clear floor.
"""
import math
import threading
import time

import numpy as np

from .mathutil import wrap
from .turnguard import SIGN_MESSAGE, guarded_turn, stop_lead

EXPERIMENTS = [
    ("turn_sweep", "Search sweep speed", "Spins full revolutions at rising speed with a marker in view; keeps the fastest speed that still sees it every revolution."),
    ("deadband", "Minimum drive PWM", "Ramps forward PWM until the IMU feels the rover move (real rover only)."),
    ("heading_pid", "Turn PID (kp, kd)", "60-degree step turns for a grid of gains; minimises settling time and overshoot."),
    ("ramps", "Acceleration limit", "Forward pulses at increasing acceleration; keeps the highest one with little wheel slip."),
    ("approach", "Approach trials", "Drives to a marker with different speed / steering gain; scores time, position and heading error."),
    ("cmd_model", "Command model (speed / turn gains)", "Drives and turns in front of a tag; the camera (and IMU) measure the real motion. Fixes dead reckoning at stage 1."),
    ("straight", "Drive straight (left/right trim)", "Drives straight; the heading drift gives the right-side PWM trim (real rover)."),
    ("latency", "Latencies and gap filling", "Camera delay vs the IMU (wiggle with a tag in view), motor response delay, IMU line gaps."),
]

DEFAULTS = dict(
    turn_sweep=dict(rates=[0.3, 0.45, 0.6, 0.8, 1.0, 1.3], pwms=[70, 85, 100, 120, 140, 170, 200], revs=2, marker=0, reliable=0.95, arc_deg=45.0),
    deadband=dict(start=30, stop=170, step=5, hold_s=0.9),
    heading_pid=dict(kp=[0.8, 1.4, 2.2], kd=[0.0, 0.3], step_deg=30, settle_deg=4.0),
    ramps=dict(accel=[0.3, 0.6, 1.0, 1.6], dist_m=0.4, speed=0.15, min_slip_ratio=0.8),
    approach=dict(v_max=[0.12, 0.2, 0.3], k_w=[1.0, 1.5, 2.2], marker=0, max_s=60.0),
    cmd_model=dict(speeds=[0.10, 0.15], drive_s=3.0, turn_rate=0.35, turn_deg=20.0, marker=0),
    straight=dict(speed=0.12, drive_s=3.0, rounds=2),
    latency=dict(marker=0, cycles=3, wiggle_rate=0.35, wiggle_deg=15.0, step_deg=30.0, max_lag_s=0.4),
)


def motion_budget(exp, st, hw=False):
    """Declared motion of one experiment: dict(rot_deg, dist_m, text). rot_deg = total turning (all turns added), dist_m = total path
    length. None = not bounded by a number (the approach trials drive a real mission: they are bounded by max_s per trial and the
    720 deg spin limit per spot). The tuner enforces these numbers (BudgetExceeded) and announces `text` before moving."""
    sw = st["turn_sweep"]
    if exp == "turn_sweep":
        n = len(sw["pwms"] if hw else sw["rates"])
        arc = float(sw.get("arc_deg", 45.0))
        return dict(rot_deg=n * int(sw["revs"]) * arc * 1.3 + 30, dist_m=0.1,
                    text=f"turns LEFT {arc:.0f} deg and back RIGHT {arc:.0f} deg at each of up to {n} speeds (about {n * 2 * arc:.0f} deg of turning in all), "
                         f"with the tag straight ahead. Space: a free circle of 1 m")
    if exp == "deadband":
        d = st["deadband"]
        return dict(rot_deg=25, dist_m=0.5, text="creeps FORWARD with rising PWM until it moves (at most 0.5 m). Space: 1 m clear ahead")
    if exp == "heading_pid":
        h = st["heading_pid"]
        n = len(h["kp"]) * len(h["kd"]) * 2
        return dict(rot_deg=n * float(h["step_deg"]) * 1.4 + 30, dist_m=0.1,
                    text=f"makes {n} short turns of {h['step_deg']:.0f} deg, alternately LEFT and RIGHT (about {n * h['step_deg']:.0f} deg of turning in all). Space: a free circle of 1 m")
    if exp == "ramps":
        r = st["ramps"]
        return dict(rot_deg=25, dist_m=len(r["accel"]) * r["dist_m"] * 2 * 1.3 + 0.3,
                    text=f"makes {len(r['accel'])} short pulses FORWARD of {r['dist_m']} m, each followed by the same distance BACK (about {len(r['accel']) * r['dist_m'] * 2:.1f} m in all). Space: 1 m clear ahead")
    if exp == "approach":
        return dict(rot_deg=None, dist_m=None, text=f"drives a normal mission step to the tag for {len(st['approach']['v_max']) * len(st['approach']['k_w'])} settings, "
                                                    f"at most {st['approach']['max_s']:.0f} s each; the 720 deg limit per spot applies")
    if exp == "cmd_model":
        c = st["cmd_model"]
        d = sum(c["speeds"]) * c["drive_s"] * 2
        return dict(rot_deg=4 * c["turn_deg"] * 1.5 + 30, dist_m=d * 1.3 + 0.3,
                    text=f"drives FORWARD {d / 2:.1f} m toward the tag and back, then turns LEFT {c['turn_deg']:.0f} deg and RIGHT {c['turn_deg']:.0f} deg. Space: 1 m ahead and around")
    if exp == "straight":
        r = st["straight"]
        d = r["speed"] * (r["drive_s"] + 0.6 + 1.0) * 2 * r["rounds"]
        return dict(rot_deg=30, dist_m=d * 1.3 + 0.3, text=f"drives straight FORWARD and BACK {int(r['rounds'])} times, {r['speed'] * r['drive_s']:.1f} m each way. Space: {r['speed'] * r['drive_s'] + 0.5:.1f} m clear ahead")
    if exp == "latency":
        c = st["latency"]
        rot = c["cycles"] * 2 * c["wiggle_deg"] + c["step_deg"]
        return dict(rot_deg=rot * 1.5 + 20, dist_m=0.1, text=f"makes {c['cycles']} small wiggles of {c['wiggle_deg']:.0f} deg LEFT and RIGHT, then one {c['step_deg']:.0f} deg turn "
                                                              f"(about {rot:.0f} deg of turning). Tag straight ahead. Space: a free circle of 1 m")
    return dict(rot_deg=None, dist_m=None, text="")


class Cancelled(Exception):
    pass


class BudgetExceeded(Exception):
    pass


class TurnProblem(Exception):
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
        self.last_prompt = None
        self.budget = None               # the running experiment's motion budget (see motion_budget)
        self.auto_answer = None          # tests: answer every prompt automatically
        self.announce = None             # what the running experiment is about to do (shown on the dashboard, no button to press)

    # ------------------------------------------------------------------ API
    def snapshot(self):
        hw = self.hardware()
        return dict(experiments=[dict(id=i, title=t, desc=d, motion=motion_budget(i, self.settings, hw), **self.results[i]) for i, t, d in EXPERIMENTS], settings=self.settings,
                    prompt=self.prompt, announce=self.announce, busy=bool(self.thread and self.thread.is_alive()), current=self.current, pending=self.pending)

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
        self.announce = None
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
        """Control-loop time. Also the motion-budget meter: every loop of every experiment calls this, so the declared budget is
        enforced everywhere without each experiment having to remember."""
        t = self.core.t_prev or 0.0
        b = self.budget
        if b is not None:
            self._account(b, t)
        return t

    def begin_budget(self, exp, hw=None):
        m = motion_budget(exp, self.settings, self.hardware() if hw is None else hw)
        c = self.core
        self.budget = dict(exp=exp, rot=None if m["rot_deg"] is None else math.radians(m["rot_deg"]), dist=m["dist_m"], rot_used=0.0, yl=None, t=None,
                           d0=c.track_dist["cmd"], text=m["text"], rot_deg=m["rot_deg"])
        return m

    def rebase_budget(self):
        """After a prompt the user may have carried the rover somewhere: start counting again."""
        b = self.budget
        if b is not None:
            b.update(rot_used=0.0, yl=None, t=None, d0=self.core.track_dist["cmd"])

    def _account(self, b, t):
        c = self.core
        if c.imu.raw is not None and c.imu.fresh(t):
            y = c.imu.raw
            if b["yl"] is not None:
                b["rot_used"] += abs(wrap(y - b["yl"]))
            b["yl"] = y
        elif b["t"] is not None and c.override is not None and t < c.override[2]:
            b["rot_used"] += abs(c.override[1]) * (t - b["t"])          # no heading measurement: the commanded rotation is the bound
        b["t"] = t
        if b["rot"] is not None and b["rot_used"] > b["rot"] + math.radians(5):
            raise BudgetExceeded(f"motion budget exceeded: turned {math.degrees(b['rot_used']):.0f} deg, declared at most {b['rot_deg']:.0f} deg")
        moved = (c.track_dist["cmd"] - b["d0"]) / max(c.cfg["cmd_model"]["v_gain"], 0.2)         # commanded path (the IMU speed noise of a pivot is not distance)
        if b["dist"] is not None and moved > b["dist"] + 0.1:
            raise BudgetExceeded(f"motion budget exceeded: commanded {moved:.2f} m of driving, declared at most {b['dist']:.1f} m")

    def turn(self, goal_deg, rate=0.35, pwm=None, on_sleep=None, lead=True):
        """ONE guarded closed-loop turn (turnguard.guarded_turn): stops on a wrong sign (TurnProblem), never more than |goal| + 45 deg,
        stops early by the stop lag. Returns the result dict (turned, overshoot, lag_s, rate, status)."""
        def setw(w):
            self.core.override = (0.0, w, 1e18, pwm if (pwm and abs(w) > 1e-3) else None)

        def sl(sec):
            end = self.now() + sec
            while self.now() < end:
                if self._cancel:
                    raise Cancelled()
                if on_sleep:
                    on_sleep()
                time.sleep(0.004)
        cfg = self.core.cfg["search"]
        lead_rad = (stop_lead(rate, float(cfg.get("turn_stop_lag_s", 0.15))) + math.radians(float(cfg.get("turn_lead_deg", 0.0)))) if lead else 0.0
        r = guarded_turn(setw, lambda: self._yaw_meas()[0], self.now, sl, lambda: self._cancel, math.radians(goal_deg), rate, lead_rad=lead_rad,
                         settle_s=0.8)
        self.core.override = None
        if r["status"] == "sign":
            raise TurnProblem(SIGN_MESSAGE)
        if r["status"] == "no_heading":
            raise TurnProblem("no heading source that measures rotation (IMU or camera gyro)")
        return r

    def wait(self, sec):
        t0 = self.now()
        while self.now() - t0 < sec:
            if self._cancel:
                raise Cancelled()
            time.sleep(0.005)

    def ask(self, text, options=("Ready",), timeout=600, wait=False):
        """Announce an experiment's next motion. Runs at once (the Run click is the go): the text goes to the dashboard and the log.
        wait=True only where a person must physically move the rover; then it blocks until a button is pressed."""
        b = self.budget
        if b is not None and b["text"] and "Next:" not in text:
            text = text + " Next: it " + b["text"] + "."
        self.last_prompt = text
        if self.auto_answer is not None:
            self.rebase_budget()
            return self.auto_answer
        if not wait:
            self.announce = text
            self.log(f"auto-tune announces: {text}")
            self.rebase_budget()
            return "Ready"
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
        self.rebase_budget()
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
                m = self.begin_budget(i)
                self.log(f"auto-tune '{i}' started; it will {m['text']}", "INFO", rot_deg=m["rot_deg"], dist_m=m["dist_m"])
                try:
                    getattr(self, "x_" + i)(r)
                    if r["status"] == "running":
                        r["status"] = "done"
                except Cancelled:
                    r["status"], r["msg"] = "cancelled", "cancelled"
                except BudgetExceeded as e:
                    r["status"], r["msg"] = "error", str(e)
                    self.log(f"auto-tune {i} stopped: {e}", "ERROR")
                except TurnProblem as e:
                    r["status"], r["msg"] = "error", str(e)
                    self.log(f"auto-tune {i} stopped: {e}", "ERROR")
                except Exception as e:
                    r["status"], r["msg"] = "error", f"{e!r}"
                    self.log(f"auto-tune {i} failed: {e!r}", "ERROR")
                finally:
                    self.core.override = None
                    self.app.raw_pwm = None
                    self.budget = None
                    self.announce = None
                self.log(f"auto-tune '{i}': {r['status']} {r['msg']}", "INFO" if r["status"] == "done" else "WARN", proposal=r["proposal"])
        finally:
            self.current = None
            self.prompt = None

    # ------------------------------------------------------------------ experiments
    def x_turn_sweep(self, r):
        s = self.settings["turn_sweep"]
        if self._yaw_meas()[0] is None:
            r.update(status="error", msg="needs a heading that measures rotation (IMU, stage >= 2, or the camera gyro) to stop the turns")
            return
        hw = self.hardware()
        mk = int(s["marker"])
        self.ask(f"Place the rover 1.5-3 m in front of marker {mk}, facing it squarely, with room to turn.")
        cand = s["pwms"] if hw else s["rates"]
        min_frames = int(self.core.cfg["search"]["min_frames_in_view"])
        arc = float(s.get("arc_deg", 45.0))
        best = None
        for val in cand:
            passes, rates = [], []
            for k in range(int(s["revs"])):
                sign = 1.0 if k % 2 == 0 else -1.0                                  # LEFT then back RIGHT: the rover ends where it began
                st = dict(last=None, frames=0, seen=0, out=False)

                def count():
                    img = self.core.last_image
                    if img is not None and img is not st["last"]:
                        st["last"] = img
                        if any(o.id == mk for o in self.core.obs_all):
                            st["seen"] += 1
                            st["frames"] += 1
                        elif st["seen"] == 0:
                            pass                                                     # tag not yet seen: not counted as a frame in view
                r_ = self.turn(sign * arc, rate=(0.5 if hw else float(val)), pwm=(int(val) if hw else None), on_sleep=count)
                rates.append(r_["rate"])
                passes.append(dict(seen=st["seen"], turned=r_["turned"]))
            self.halt()
            rate = float(np.mean(rates)) if rates else 0.0
            reliab = float(np.mean([x["seen"] >= min_frames for x in passes]))
            row = dict(setting=val, rate_rad_s=round(rate, 3), deg_per_s=round(math.degrees(rate)), reliability=round(reliab, 2),
                       seen_frames=[x["seen"] for x in passes], turned_deg=[round(math.degrees(x["turned"])) for x in passes])
            r["table"].append(row)
            self.log(f"turn_sweep: setting {val}: {row['deg_per_s']} deg/s, tag in {row['seen_frames']} frames per pass, reliability {reliab:.2f}")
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
        self.ask("Rover on the FLOOR with 1 m clear ahead.")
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
        self.ask(f"Rover on the floor with room to turn on the spot. It will turn back and forth by {s['step_deg']:.0f} degrees.")
        best = None
        for kp in s["kp"]:
            for kd in s["kd"]:
                costs, flags = [], []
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
                        if sign * (y - y0) < -math.radians(10):                     # measured rotation opposite to the command: stop
                            self.halt()
                            raise TurnProblem(SIGN_MESSAGE)
                        if abs(y - y0) > math.radians(s["step_deg"]) + math.radians(45):
                            self.halt()
                            raise TurnProblem(f"the turn went {math.degrees(abs(y - y0)):.0f} deg for a {s['step_deg']:.0f} deg step (cap |goal| + 45 deg): the loop gain or the heading scale is wrong")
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
                    flags.append(settled_t is not None)
                cost = float(np.mean(costs))
                row = dict(kp=kp, kd=kd, cost=round(cost, 2), settled=all(flags))
                r["table"].append(row)
                self.log(f"heading_pid: kp {kp} kd {kd}: cost {cost:.2f}, settled {row['settled']}")
        good = [x for x in r["table"] if x["settled"]]
        if not good:
            r.update(status="error", best=None, proposal={},
                     msg=f"FAILED: no gain settled on both turns in any of the {len(r['table'])} tries (no turn ended within {s['settle_deg']:.0f} deg "
                         f"of the target in 7 s); nothing proposed")
            self.log("heading_pid: no gain settled in any try: nothing proposed", "ERROR")
            return
        best = min(good, key=lambda x: x["cost"])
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
        self.ask("Rover with at least 1.5 m clear ahead.")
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
                 "for every setting; between trials it returns to this start by itself (stage >= 4), otherwise you are asked to move it.")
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
                        self.ask("Move the rover back to the start position, then press Ready.", wait=True)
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

    # ------------------------------------------------------------------ new calibrations
    def _tag(self, mk, n=8, timeout=3.0):
        """Median (forward, left, bearing) of tag `mk` over n fresh frames, robot frame of now, or None."""
        core = self.core
        xs, last, t0 = [], None, self.now()
        while len(xs) < n and self.now() - t0 < timeout:
            if self._cancel:
                raise Cancelled()
            img = core.last_image
            if img is not last:
                last = img
                o = next((o for o in core.obs_all if o.id == mk), None)
                if o is not None:
                    xs.append((o.p_robot[0], o.p_robot[1], o.bearing))
            time.sleep(0.005)
        if len(xs) < max(3, n // 2):
            return None
        a = np.array(xs)
        return float(np.median(a[:, 0])), float(np.median(a[:, 1])), float(np.median(a[:, 2]))

    def _yaw_meas(self):
        """A heading that really measures rotation: IMU, else the camera gyro (integrated by the core), else None."""
        y = self.yaw()
        if y is not None:
            return y, "IMU"
        if getattr(self.core, "yaw_src", None) == "camera":
            return self._unwrap_hist(), "camera gyro"
        return None, None

    def _unwrap_hist(self):
        y = self.core.hist.x[2]
        if getattr(self, "_hl", None) is None:
            self._hl, self._hu = y, y
        self._hu += wrap(y - self._hl)
        self._hl = y
        return self._hu

    def x_cmd_model(self, r):
        s = self.settings["cmd_model"]
        core = self.core
        mk = int(s["marker"])
        cm = core.cfg["cmd_model"]
        self.ask(f"Place the rover 2.5-3.5 m straight in front of tag {mk}, facing it, with free floor between.")
        if self._tag(mk) is None:
            r.update(status="error", msg=f"tag {mk} is not visible")
            return
        vg = []
        for v in s["speeds"]:
            a = self._tag(mk)
            d0 = core.track_dist["cmd"]
            self.cmd(float(v), 0.0)
            self.wait(float(s["drive_s"]))
            self.halt(0.8)
            b = self._tag(mk)
            cmd_d = (core.track_dist["cmd"] - d0) / max(cm["v_gain"], 1e-3)       # what was commanded (after the ramps)
            if a is None or b is None or cmd_d < 0.05:
                r["table"].append(dict(test=f"drive {v}", result="tag lost"))
                continue
            real = a[0] - b[0]
            g = real / cmd_d
            vg.append(g)
            r["table"].append(dict(test=f"drive {v} m/s", commanded_m=round(cmd_d, 3), real_m=round(real, 3), gain=round(g, 3)))
            self.log(f"cmd_model: drive {v} m/s: commanded {cmd_d:.2f} m, tag says {real:.2f} m, gain {g:.2f}")
            d1 = core.track_dist["cmd"]
            self.cmd(-float(v), 0.0)                                                # back to the start
            while (core.track_dist["cmd"] - d1) / max(cm["v_gain"], 1e-3) < cmd_d * 0.97:
                if self._cancel:
                    raise Cancelled()
                time.sleep(0.01)
            self.halt(0.8)
        wg = []
        for sign in (+1, -1):
            a = self._tag(mk)
            y0, src = self._yaw_meas()
            h0 = core.tracks["cmd"][2]
            rate = float(s["turn_rate"]) * sign
            self.cmd(0.0, rate)
            t0 = self.now()
            while abs(wrap(core.tracks["cmd"][2] - h0)) / max(cm["w_gain"], 1e-3) < math.radians(s["turn_deg"]) and self.now() - t0 < 8.0:
                if self._cancel:
                    raise Cancelled()
                time.sleep(0.005)
            self.halt(0.8)
            b = self._tag(mk)
            y1, _ = self._yaw_meas()
            cmd_th = wrap(core.tracks["cmd"][2] - h0) / max(cm["w_gain"], 1e-3)
            if y0 is not None and y1 is not None:
                real, how = y1 - y0, src
            elif a is not None and b is not None:
                real, how = -(b[2] - a[2]), "tag bearing"                          # the tag moves the other way in the image
            else:
                r["table"].append(dict(test=f"turn {'left' if sign > 0 else 'right'}", result="no heading reference"))
                continue
            g = real / cmd_th if abs(cmd_th) > 1e-3 else float("nan")
            if math.isfinite(g) and g < -0.2 and abs(real) > math.radians(5):
                raise TurnProblem(SIGN_MESSAGE)
            if math.isfinite(g):
                wg.append(g)
            r["table"].append(dict(test=f"turn {'left' if sign > 0 else 'right'}", commanded_deg=round(math.degrees(cmd_th), 1),
                                   real_deg=round(math.degrees(real), 1), gain=round(g, 3), measured_by=how))
            self.log(f"cmd_model: turn: commanded {math.degrees(cmd_th):.0f} deg, {how} says {math.degrees(real):.0f} deg, gain {g:.2f}")
        prop = {}
        if vg:
            prop["cmd_model.v_gain"] = round(float(np.clip(np.median(vg), 0.2, 1.5)), 3)
        if wg:
            prop["cmd_model.w_gain"] = round(float(np.clip(np.median(wg), 0.2, 1.5)), 3)
        if not prop:
            r.update(status="error", msg="nothing could be measured (tag lost?)")
            return
        r["proposal"] = prop
        r["best"] = prop
        r["msg"] = ", ".join(f"{k.split('.')[-1]} {v}" for k, v in prop.items())
        for k, v in prop.items():
            self.propose(k, v)

    def x_straight(self, r):
        s = self.settings["straight"]
        core = self.core
        io = self.app.io
        if getattr(io, "motor", None) is None:
            r.update(status="skipped", msg="needs the real motor board (the trim is applied in the PWM mixer)")
            return
        if self._yaw_meas()[0] is None:
            r.update(status="error", msg="needs a heading that measures rotation: IMU, or the camera gyro (stage 1, textured view)")
            return
        h = core.cfg["hardware"]
        T = core.cfg["robot"]["track_width_m"]
        self.ask(f"Rover on the floor with {s['speed'] * s['drive_s'] + 0.5:.1f} m clear ahead.")
        trim = float(h.get("trim_right", 1.0))
        for k in range(int(s["rounds"])):
            for direction in (+1, -1):
                y0, src = self._yaw_meas()
                t0 = self.now()
                self.cmd(direction * float(s["speed"]), 0.0)
                self.wait(0.6)                                   # skip the ramp
                ya, ta = self._yaw_meas()[0], self.now()
                self.wait(float(s["drive_s"]))
                yb, tb = self._yaw_meas()[0], self.now()
                self.halt(0.8)
                wz = (yb - ya) / max(tb - ta, 1e-3)
                v = direction * float(s["speed"])
                imb = wz * T / v                                 # (v_right - v_left) / v_mean for equal commands
                if direction > 0:
                    new = float(np.clip(trim * (1.0 - imb), 0.7, 1.3))
                    r["table"].append(dict(run=k + 1, drift_deg_s=round(math.degrees(wz), 2), imbalance_pct=round(100 * imb, 1),
                                           trim_before=round(trim, 3), trim_after=round(new, 3), measured_by=src))
                    self.log(f"straight: run {k + 1}: drift {math.degrees(wz):+.2f} deg/s ({100 * imb:+.1f} % right faster) -> trim_right {new:.3f}")
                    trim = new
                    self.app.set_param("hardware.trim_right", round(trim, 3), persist=False)    # applied live for the next run
        r["proposal"] = {"hardware.trim_right": round(trim, 3)}
        r["best"] = dict(trim_right=round(trim, 3))
        r["msg"] = f"hardware.trim_right = {trim:.3f}"
        self.propose("hardware.trim_right", round(trim, 3))

    def x_latency(self, r):
        s = self.settings["latency"]
        core = self.core
        prop = {}
        mk = int(s["marker"])
        has_imu = core.imu.raw is not None and core.f["imu"]
        # ---- IMU line gaps (rover): how long may a gap be bridged by prediction?
        st = getattr(getattr(self.app, "io", None), "stream", None)
        if st is not None and len(st.imu_times) > 20:
            g = np.diff(np.array(st.imu_times))
            p95 = float(np.percentile(g, 95))
            prop["imu.predict_max_s"] = round(float(np.clip(2.0 * p95, 0.02, 0.10)), 3)
            r["table"].append(dict(test="IMU gaps", median_ms=round(1000 * float(np.median(g)), 1), p95_ms=round(1000 * p95, 1),
                                   max_ms=round(1000 * float(g.max()), 1)))
        if not has_imu:
            r["table"].append(dict(test="camera / motor latency", result="needs the IMU"))
        else:
            self.ask(f"Rover 1.5-3 m in front of tag {mk}, facing it, room to turn.")
            # ---- camera latency: world bearing of the tag = heading + camera bearing must stay constant while turning
            core.obs_log.clear()
            core.yaw_log.clear()
            for k in range(int(s["cycles"])):
                for sign in (+1, -1):
                    self.turn(sign * float(s["wiggle_deg"]), rate=float(s["wiggle_rate"]))
            self.halt(0.8)
            obs = [(t, b) for (t, i, b, rg) in list(core.obs_log) if i == mk]
            yl = list(core.yaw_log)
            if len(obs) >= 15 and len(yl) >= 30:
                ty = np.array([x[0] for x in yl])
                yaw = np.unwrap(np.array([x[1] for x in yl]))
                to = np.array([x[0] for x in obs])
                bo = np.unwrap(np.array([x[1] for x in obs]))
                best, res = None, []
                for lag in np.arange(-0.1, float(s["max_lag_s"]) + 1e-9, 0.005):
                    sel = (to - lag > ty[0]) & (to - lag < ty[-1])
                    if sel.sum() < 10:
                        continue
                    wb = np.interp(to[sel] - lag, ty, yaw) + bo[sel]
                    v = float(np.var(wb))
                    res.append((lag, v))
                    if best is None or v < best[1]:
                        best = (lag, v)
                if best is not None:
                    old = float(core.cfg["camera"].get("latency_s", 0.0))
                    new = round(float(np.clip(old + best[0], 0.0, 0.4)), 3)
                    v0 = next((v for lg, v in res if abs(lg) < 1e-9), best[1])
                    prop["camera.latency_s"] = new
                    r["table"].append(dict(test="camera latency", extra_lag_ms=round(1000 * best[0]), latency_s=new,
                                           jitter_deg_before=round(math.degrees(math.sqrt(v0)), 2),
                                           jitter_deg_after=round(math.degrees(math.sqrt(best[1])), 2)))
                    self.log(f"latency: camera frames are {1000 * best[0]:+.0f} ms off -> camera.latency_s {new}")
            else:
                r["table"].append(dict(test="camera latency", result=f"tag {mk} seen in only {len(obs)} frames"))
            # ---- motor response: command a turn step, when does the gyro answer?
            self.wait(0.5)
            yl0 = len(core.yaw_log)
            t_cmd = self.now()
            self.turn(float(s["step_deg"]), rate=float(s["wiggle_rate"]), lead=False)
            self.halt(0.8)
            seg = [x for x in list(core.yaw_log)[yl0:] if x[0] >= t_cmd - 0.2]
            if len(seg) > 20:
                tt = np.array([x[0] for x in seg]) - t_cmd
                wz = np.abs(np.array([x[2] for x in seg]))
                steady = float(np.median(wz[(tt > 0.8) & (tt < 1.5)])) if np.any((tt > 0.8) & (tt < 1.5)) else float(wz.max())
                if steady > 0.05:
                    t10 = float(tt[np.argmax(wz > 0.1 * steady)])
                    t63 = float(tt[np.argmax(wz > 0.63 * steady)])
                    prop["cmd_model.lag_s"] = round(max(t63, 0.0), 3)
                    cur = float(core.cfg["safety"]["cmd_delay_s"])
                    if t10 + 0.05 > cur:
                        prop["safety.cmd_delay_s"] = round(t10 + 0.05, 3)     # only ever proposed LARGER (safety)
                    r["table"].append(dict(test="motor response", first_motion_ms=round(1000 * t10), t63_ms=round(1000 * t63),
                                           steady_deg_s=round(math.degrees(steady), 1)))
        if not prop:
            r.update(status="error", msg="nothing could be measured")
            return
        r["proposal"] = prop
        r["best"] = prop
        r["msg"] = ", ".join(f"{k} = {v}" for k, v in prop.items())
        for k, v in prop.items():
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
