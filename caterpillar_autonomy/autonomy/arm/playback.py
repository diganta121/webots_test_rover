"""Recorded arm motions and the gate, played by the host as timed JOINTS (ESP32_2_Servos_Only has no action for either).
Motions and gate settings are the MOVIS Arm_GUI's own files (movis/Arm_GUI). No serial port here: adapters/hardware.py sends
what tick() returns, through ArmGuard. UNVERIFIED on the arm."""
import importlib.util
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
GATE = 4                                  # servo index of the gate (a5)
TICK_MAX_S = 0.1                          # a stalled control loop adds at most this much motion time: no recorded pose is skipped
LAG_DEG = 15.0                            # the motion waits while the reported angles are farther than this from the command (at 60 deg/s a healthy arm is 5 - 10 behind)


def _theirs(folder, name):
    mod = sys.modules.get("movis_" + name)
    if mod is None:
        spec = importlib.util.spec_from_file_location("movis_" + name, os.path.join(folder, name + ".py"))
        mod = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = mod
        spec.loader.exec_module(mod)
    return mod


def _span(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


class Playback:
    def __init__(self, cfg):
        self.c = cfg                                  # config arm.playback
        self.dir = os.path.join(ROOT, cfg["dir"])
        self.speed = float(cfg["speed_dps"])
        self.steps = []                               # (target[5], time_s, ramp)
        self.trail = []                               # poses of an arm motion that has not finished: the way back
        self.active = False
        self.action = ""
        self.i, self.origin, self.cmd = 0, None, None
        self.t, self.t_last, self.late = 0.0, 0.0, 0.0       # motion time in this step, time of the last tick, seconds spent waiting for the arm
        self.pre = 0                                  # 1 = the plan starts with closing the gate
        self.back = 0                                 # so many steps at the start of the plan are the way back of an unfinished motion
        self.normal = None                            # last good gate "normal" angle

    # ------------------------------------------------------------ plans
    def _gate_cfg(self):
        gate = _theirs(self.dir, "arm_gate")
        return gate, gate.load(os.path.join(self.dir, self.c["gate_file"]))

    def _gate_normal(self, now_deg):
        """The gate angle of every arm motion: "normal" of the gate settings. Without usable settings the gate stays where it is."""
        try:
            deg = self._gate_cfg()[1]["normal"]["deg"]
        except (OSError, ValueError):                 # a broken file must not keep the arm from going up
            deg = None
        if deg is not None:
            self.normal = deg
        return now_deg if self.normal is None else self.normal

    def _motion(self, names, gate_deg):
        am = _theirs(self.dir, "arm_motion")
        out = []
        for n in names:
            out += [(list(it.angles) + [gate_deg], it.time_s, True) for it in am.load_csv(os.path.join(self.dir, "motions", n))]
        return out

    def _gate(self, pose):
        gate, cfg = self._gate_cfg()
        if not gate.complete(cfg):
            raise ValueError(f"gate angles and times are not set ({self.c['gate_file']}: GATE page of movis/Arm_GUI)")
        to = lambda p: list(pose[:GATE]) + [cfg[p]["deg"]]
        return [(to(p), cfg[p]["time_s"], False) for p in gate.POSITIONS if cfg[p]["time_s"] > 0] + [(to("normal"), 0.0, False)]

    def _plan(self, action, pose, normal):
        """-> (way back along an unfinished motion, steps of the action)."""
        way = [list(p[:GATE]) + [normal] for p in self.trail[::-1]]
        back = [(p, 2.0 * _span(p, q) / self.speed, True) for q, p in zip(way, way[1:])]
        rest = list(self.c["rest_deg"]) + [normal]
        if action == "ARM_UP" or (action == "DUMP" and way):
            back.append((rest, float(self.c["rest_s"]), True))
        if action == "ARM_UP":
            return back, []
        if action == "DUMP":
            return back, self._gate(rest if way else pose)
        names = (self.c.get("motions") or {}).get(action)
        if not names:
            raise ValueError(f"no recorded motion for {action}")
        return back, self._motion(names, normal)

    # ------------------------------------------------------------ run
    def start(self, action, servo, now):
        """ValueError (readable) = nothing to play, nothing changed."""
        if not servo:
            raise ValueError("the board has not reported the arm angles yet")
        servo = list(servo)
        normal = self._gate_normal(servo[GATE])
        try:
            back, steps = self._plan(action, servo, normal)
        except OSError as e:
            raise ValueError(f"motion file: {e}")
        shut = servo[:GATE] + [normal]
        self.pre = int((action != "DUMP" or bool(back)) and _span(shut, servo) > float(self.c["done_tol_deg"]))
        if self.pre:                                  # left open by an interrupted DUMP: close it before the arm moves
            back = [(shut, 0.0, True)] + back
        self.steps, self.back, self.i, self.origin = back + steps, len(back), 0, servo
        self.t, self.t_last, self.late = 0.0, now, 0.0
        self.cmd, self.active = list(servo), True
        self.action = action
        if action not in ("DUMP", "ARM_UP") and not self.trail:
            self.trail = [shut]

    def _duration(self, target, time_s, ramp):
        return max(time_s, _span(target, self.origin) / self.speed) if ramp else time_s

    def tick(self, now, servo):
        """-> (servo target to send, "busy" | "done" | why it failed). Every recorded pose is commanded for at least one tick."""
        dt, self.t_last = min(max(0.0, now - self.t_last), TICK_MAX_S), now
        if self.i < len(self.steps):
            target, time_s, ramp = self.steps[self.i]
            if ramp and servo and _span(servo, self.cmd) > LAG_DEG:            # (gate times count from the command, travel included)
                self.late += dt
                if self.late > float(self.c["reach_timeout_s"]):
                    self.halt()
                    return self.cmd, "the arm does not follow: the board reports other angles than commanded"
                return self.cmd, "busy"
            self.late = 0.0
            self.t += dt
            dur = self._duration(target, time_s, ramp)
            if self.t < dur:
                f = self.t / dur if ramp else 1.0
                self.cmd = [a + (b - a) * f for a, b in zip(self.origin, target)]
                return self.cmd, "busy"
            self.i, self.t, self.origin, self.cmd = self.i + 1, self.t - dur, target, list(target)
            if self.i <= self.back:
                if self.i > self.pre:
                    del self.trail[max(0, len(self.trail) - 1):]         # that part of the way back is done
            elif ramp and self.trail:
                self.trail.append(list(target))
            if self.i < len(self.steps):
                return self.cmd, "busy"
            self.t = 0.0
            self.trail = self.trail[-1:]                                 # the motion is over: nothing to go back through
        else:
            self.t += dt
        if servo and _span(servo, self.cmd) <= float(self.c["done_tol_deg"]):
            self.active, self.trail = False, []
            return self.cmd, "done"
        if self.t > float(self.c["reach_timeout_s"]):
            self.active = False
            return self.cmd, "the board did not report the last pose"
        return self.cmd, "busy"

    def halt(self):
        if self.active and self.trail:
            if self.i < self.back:
                self.trail[-1] = list(self.cmd)       # on the way back: the pose it came from is behind it, never go there again
            else:
                self.trail.append(list(self.cmd))     # where it was stopped
        self.active = False

    def forget(self):
        """The board restarted, the arm is not where the motion left it: no way back."""
        self.trail = []
