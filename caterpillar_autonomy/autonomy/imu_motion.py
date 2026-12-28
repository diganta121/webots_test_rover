"""IMU-based motion state: attitude, acceleration, velocity (with drift control), distance, and consistency checks.

Velocity is integrated acceleration pulled gently toward a reference (encoders if healthy, else the command model, or
an absolute source such as visual odometry via observe_speed()).  With no absolute source the reference is the command
model with a long time constant, so quick real accelerations (and their absence = slip) show up first.

Without healthy encoders an accelerometer bias must not drive the position (2026-12-28: motors dead, commands going on, 14 m of pose):
the speed stays between 0 and the recent commands (imu.cmd_bound_s), a steady command is followed without integrating (imu.vel_tau_steady_s),
and with imu.quiet_still_s no vibration means speed 0, unless the gyro turns or a camera / LiDAR sees motion (observe_motion). UNVERIFIED.

Checks (thresholds in config imu.*, CALIBRATE on the real rover):
  slip_ratio  measured speed change / expected speed change for command steps          (<1 = wheels slipping / heavy load)
  turn_ratio  gyro yaw rate / commanded yaw rate during turns
  stalled     commanded forward for >stall_s but no vibration, no acceleration (with encoders also: no speed)
  tilt        |roll|/|pitch| warn and stop levels;   bump: sudden acceleration spike
speed_scale (min_speed_scale..1.0) shrinks a little per second while slipping and recovers slowly ("slow down a bit").
"""
import collections
import math

import numpy as np

from .mathutil import clamp


class ImuMotion:
    def __init__(self, cfg, mount):
        self.c = cfg["imu"]
        self.zone = bool(((cfg.get("mission") or {}).get("zones") or {}).get("enabled", False))
        self.mount = mount
        self.valid = False
        self.roll = self.pitch = 0.0
        self.a_f = self.a_l = self.wz = 0.0
        self.v = 0.0
        self.ds = 0.0
        self.dist = 0.0
        self.vib = 0.0
        self.slip_ratio = 1.0
        self.turn_ratio = 1.0
        self.stalled = False
        self.turn_stalled = False
        self.slip = False
        self.tilt_warn = False
        self.tilt_stop = False
        self.bump = False
        self.speed_scale = 1.0
        self.bias_f = self.bias_l = 0.0
        self._still = 0.0
        self._amag_lp = 0.0
        self._vibq = collections.deque(maxlen=12)
        self._win = collections.deque(maxlen=60)       # (t, a_f, v_ref, w_cmd, wz)
        self._t_eval = 0.0
        self._slip_n = 0
        self._move_t = 0.0
        self._bump_t = -1e9
        self._ext = []                                  # (v, tau) absolute speed observations this step
        self.events = []
        self.quiet = False                              # no vibration for imu.quiet_still_s: the motors do not run
        self._shake_t = None                            # last time the vibration said "running"
        self._cmds = collections.deque()                # (t, v_ref) of the last imu.cmd_bound_s: the speed stays inside
        self._commanded = False                         # a drive was commanded at least once: before that there is nothing to bound by
        self._ext_last = (-1e9, 0.0)                    # (t, v) last absolute speed observation: may widen that bound
        self._seen = collections.deque()                # (t, source, dx, dy, dth) a camera / the LiDAR measured
        self._ref_was, self._steady_s = 0.0, 0.0        # the command speed of the last sample, unchanged this long

    def observe_speed(self, v, tau=0.5):
        self._ext.append((v, tau))

    def observe_motion(self, source, t, dx, dy, dth):
        """A camera or the LiDAR measured this motion (robot frame). Only a witness that the rover moves, it does not set the speed."""
        self._seen.append((t, source, float(dx), float(dy), float(dth)))
        while self._seen and t - self._seen[0][0] > float(self.c.get("witness_s", 2.0)):
            self._seen.popleft()

    def seen_moving(self, t):
        """True when one source has seen a way or a turn add up over the last witness_s (noise around zero cancels, motion does not)."""
        total = {}
        for te, source, dx, dy, dth in self._seen:
            if t - te <= float(self.c.get("witness_s", 2.0)):
                a = total.setdefault(source, [0.0, 0.0, 0.0])
                a[0], a[1], a[2] = a[0] + dx, a[1] + dy, a[2] + dth
        return any(math.hypot(x, y) > float(self.c.get("witness_m", 0.03)) or abs(a) > math.radians(float(self.c.get("witness_deg", 5.0)))
                   for x, y, a in total.values())

    @property
    def shaking(self):
        return self.vib >= self.c["vib_moving"]

    def reset(self):
        self.v = 0.0
        self.ds = 0.0
        self._cmds.clear()
        self._seen.clear()

    def update_batch(self, t, dt, samples, v_cmd, w_cmd, v_ref, ref_is_encoder=False):
        """Process EVERY IMU sample since the last control step (the sensor board sends 100 Hz, the loop runs slower).
        Vibration, bumps and the velocity integral then see the full-rate signal. No new sample this step: the
        velocity is carried forward (a short, predicted gap) instead of re-integrating an old acceleration."""
        if not samples:
            if self.valid:
                self.ds = self.v * dt
                self.dist += abs(self.ds)
            self.events = []
            return self
        ds, ev, wz = 0.0, [], []
        t_last = samples[-1].t
        prev = getattr(self, "_batch_prev_t", None)
        for smp in samples:
            dti = (smp.t - prev) if prev is not None else dt / len(samples)
            dti = min(max(dti, 1e-3), 0.1)
            prev = smp.t
            self.update(t - (t_last - smp.t), dti, smp, v_cmd, w_cmd, v_ref, ref_is_encoder)
            ds += self.ds
            ev += self.events
            wz.append(self.wz)
        self._batch_prev_t = prev
        self.ds, self.events = ds, ev
        self.wz = sum(wz) / len(wz)
        return self

    def update(self, t, dt, s, v_cmd, w_cmd, v_ref, ref_is_encoder=False):
        """s = ImuSample or None. v_ref = reference speed (m/s). Returns self."""
        self.ds = 0.0
        self.events = []
        if s is None:
            self.valid = False
            return self
        c = self.c
        m = self.mount
        self.valid = True
        if s.q is not None:
            self.roll, self.pitch, _ = m.attitude(s.q)
        wz = float(m.vec(s.gyro)[2]) * c.get("gyro_scale", 1.0) * c.get("yaw_scale", 1.0) if s.gyro is not None else 0.0
        self.wz = wz
        lin = None
        if s.lin is not None:
            lin = m.vec(s.lin)
        elif s.acc is not None:
            lin = m.vec(s.acc) - m.gravity_in_robot(s.q)
        if lin is None:
            self.valid = s.gyro is not None
            return self
        # ---- vibration (RMS of the high-passed acceleration magnitude)
        mag = float(np.linalg.norm(lin))
        self._amag_lp += (dt / (0.4 + dt)) * (mag - self._amag_lp)
        hp = mag - self._amag_lp
        self._vibq.append(hp * hp)
        self.vib = math.sqrt(sum(self._vibq) / len(self._vibq))
        if self._shake_t is None or self.shaking:
            self._shake_t = t
        quiet_s = float(c.get("quiet_still_s", 0.0) or 0.0)
        self.quiet = quiet_s > 0.0 and t - self._shake_t >= quiet_s      # long enough to bridge the pauses of pulsed motors
        seen = self.seen_moving(t)
        parked = self.quiet and not ref_is_encoder and not seen and abs(wz) <= 0.08      # commanded or not
        # ---- stationary bookkeeping: accelerometer bias and zero-velocity update
        moving_cmd = abs(v_cmd) > 0.01 or abs(w_cmd) > 0.02
        self._still = 0.0 if (moving_cmd or abs(wz) > 0.08) else self._still + dt
        if self._still > 0.6:
            self.bias_f += 0.03 * (lin[0] - self.bias_f)
            self.bias_l += 0.03 * (lin[1] - self.bias_l)
            self.v *= 0.5
            if abs(self.v) < 0.01:
                self.v = 0.0
        elif parked:
            self.bias_f += 0.03 * (lin[0] - self.bias_f)
            self.bias_l += 0.03 * (lin[1] - self.bias_l)
        a_f, a_l = lin[0] - self.bias_f, lin[1] - self.bias_l
        k = dt / (0.12 + dt)
        self.a_f += k * (a_f - self.a_f)
        self.a_l += k * (a_l - self.a_l)
        # ---- impact
        if abs(a_f) > c["bump_acc"] or abs(a_l) > c["bump_acc"]:
            if t - self._bump_t > 1.0:
                self.events.append(("WARN", "imu", f"impact/bump: a_f={a_f:.1f} a_l={a_l:.1f} m/s^2"))
            self._bump_t = t
        self.bump = (t - self._bump_t) < 0.5
        # ---- velocity: integrate, then pull toward the reference
        pivot_cmd = abs(v_cmd) < 0.01 and abs(w_cmd) > 0.02
        # No encoders and the same command for a while: the true forward acceleration is about zero, what the accelerometer still reads is bias
        # and shaking. It is not integrated then, and the speed follows the command quickly (imu.vel_tau_steady_s).
        steady_tau = float(c.get("vel_tau_steady_s", 0.0) or 0.0)
        self._steady_s = self._steady_s + dt if abs(v_ref - self._ref_was) <= 0.05 * dt + 1e-9 else 0.0     # a ramp is not steady
        self._ref_was = v_ref
        steady = steady_tau > 0.0 and not ref_is_encoder and abs(v_cmd) > 0.01 and self._steady_s >= 0.5
        if not pivot_cmd and not steady:                 # a pivot has no forward travel: its accelerometer reading is w^2 r, not speed
            self.v += self.a_f * dt
        tau = c["vel_tau_enc_s"] if ref_is_encoder else steady_tau if steady else c["vel_tau_s"]
        self.v += (dt / tau) * (v_ref - self.v)
        for vm, tm in self._ext:
            self.v += (dt / max(tm, dt)) * (vm - self.v)
            self._ext_last = (t, vm)
        self._ext = []
        if pivot_cmd:
            # Pivot command: a skid-steer pivot has no forward speed. An IMU off the turning centre feels a steady centripetal
            # acceleration (w^2 r) that integrates into a phantom speed; on the rover (2026-12-02, encoders off) it read 0.8-1.5 m/s,
            # the pose slid ~2 m during one pivot, the bearing to the goal never closed and the turn guard faulted 14 times.
            self.v += (dt / max(float(c.get("pivot_vel_tau_s", 0.2)), dt)) * (0.0 - self.v)
        vmax = float(c.get("v_clamp_mps", 1.0))
        self.v = clamp(self.v, -vmax, vmax)
        bound_s = float(c.get("cmd_bound_s", 0.0) or 0.0)
        self._cmds.append((t, v_ref))
        while self._cmds and t - self._cmds[0][0] > bound_s:
            self._cmds.popleft()
        self._commanded = self._commanded or abs(v_cmd) > 0.01     # not at the start: the encoders have no first difference yet
        if bound_s > 0.0 and self._commanded and not ref_is_encoder:   # between 0 and what was commanded (with the motor lag); a measured speed may exceed it
            refs = [r for _, r in self._cmds] + [0.0]
            if t - self._ext_last[0] <= 0.5:
                refs.append(self._ext_last[1])
            self.v = clamp(self.v, min(refs), max(refs))
        if parked:
            self.v = 0.0
        self.ds = self.v * dt
        self.dist += abs(self.ds)
        # ---- consistency windows
        self._win.append((t, self.a_f, v_ref, w_cmd, wz))
        if t - self._t_eval > 0.25 and len(self._win) > 8:
            self._t_eval = t
            self._evaluate(t)
        # ---- stall: commanded forward, nothing happens
        quiet = abs(v_cmd) > 0.05 and not self.shaking and abs(self.a_f) < 0.1
        if quiet_s > 0.0 and not ref_is_encoder:         # the speed is no evidence here: it is made from the command
            quiet = quiet and not seen
        else:
            quiet = quiet and abs(self.v) < 0.03
        self._move_t = self._move_t + dt if quiet else 0.0
        stalled = self._move_t > c["stall_s"]
        if stalled and not self.stalled:
            self.events.append(("WARN", "imu", "no motion/vibration seen while driving: stalled or stuck?"))
        self.stalled = stalled
        # ---- tilt
        tilt = max(abs(self.roll), abs(self.pitch))
        was = self.tilt_warn
        self.tilt_warn = tilt > math.radians(c["tilt_warn_deg"])
        self.tilt_stop = tilt > math.radians(c["tilt_stop_deg"])
        if self.tilt_warn and not was:
            self.events.append(("WARN", "imu", f"tilt {math.degrees(tilt):.0f} deg (roll {math.degrees(self.roll):.0f}, pitch {math.degrees(self.pitch):.0f})"))
        # ---- speed scale: a small slowdown while slipping, slow recovery
        z = (c.get("zone_slip") or {}) if self.zone else {}
        if self.slip or (self.turn_stalled and z.get("turn_stall_slowdown", True)):
            self.speed_scale = max(z.get("min_speed_scale", c["min_speed_scale"]), self.speed_scale - c["slip_slowdown_per_s"] * dt)
        else:
            self.speed_scale = min(1.0, self.speed_scale + z.get("slip_recover_per_s", c["slip_recover_per_s"]) * dt)
        if self.tilt_warn:
            self.speed_scale = min(self.speed_scale, c["tilt_speed_scale"])
        return self

    def _evaluate(self, t):
        c = self.c
        w = [x for x in self._win if t - x[0] <= 1.2]
        if len(w) < 6:
            return
        dt_w = w[-1][0] - w[0][0]
        exp_dv = w[-1][2] - w[0][2]
        meas_dv = sum(x[1] for x in w[1:]) * (dt_w / max(len(w) - 1, 1))
        if abs(exp_dv) > c["slip_min_dv"]:
            r = clamp(meas_dv / exp_dv, 0.0, 1.5)
            self.slip_ratio += 0.35 * (r - self.slip_ratio)
        else:
            self.slip_ratio += 0.02 * (1.0 - self.slip_ratio)
        was = self.slip
        self._slip_n = self._slip_n + 1 if self.slip_ratio < c["slip_ratio_low"] else 0
        self.slip = self._slip_n >= c.get("slip_persist_evals", 3)          # ~0.75 s below the threshold
        if self.slip and not was:
            self.events.append(("WARN", "imu", f"slip suspected: speed gain only {self.slip_ratio * 100:.0f}% of expected; slowing down slightly"))
        if was and not self.slip:
            self.events.append(("INFO", "imu", "slip cleared"))
        wc = sum(x[3] for x in w) / len(w)
        wm = sum(x[4] for x in w) / len(w)
        if abs(wc) > 0.2:
            self.turn_ratio += 0.35 * (clamp(wm / wc, 0.0, 1.5) - self.turn_ratio)
        else:
            self.turn_ratio += 0.02 * (1.0 - self.turn_ratio)
        was = self.turn_stalled
        self.turn_stalled = self.turn_ratio < c["turn_ratio_low"]
        if self.turn_stalled and not was:
            self.events.append(("WARN", "imu", f"turn efficiency only {self.turn_ratio * 100:.0f}% of commanded (raise turn PWM / sand drag)"))
