"""Guards for every closed-loop turn (navigator search / aim / align, self-test, auto-tuner).

The failure these guards exist for (real rover: 'asked for 90 deg, turned 180', 'turned 360 + 90 to change the heading by 90'):
a closed loop computes  remaining = goal - turned  from a MEASURED rotation. If the measured rotation has the opposite sign to the
command (swap_sides / invert_turn / imu.yaw_sign / a mounted-rotated IMU wrong), `remaining` GROWS while the rover turns, and
only a time-out ends it. Three rules, applied everywhere:

  1. sign      measured rotation opposite to the goal by more than WRONG_DEG  -> stop, say so (never 'turn harder')
  2. cap       the total rotation for ONE requested turn never exceeds |goal| + EXTRA_DEG (no second lap)
  3. lead      stop early by the rotation that still happens after the stop command (rate x stop lag): no overshoot

TurnGuard is the bookkeeping (pure, unit tested); guarded_turn() runs one complete turn with it for calibration code.
"""
import math

WRONG_DEG = 10.0
EXTRA_DEG = 45.0
SIGN_MESSAGE = ("turn sign mismatch: the rover rotates the other way from the command. Check hardware.invert_turn / swap_sides / imu.yaw_sign and run the "
                "'Turn direction and size' self-test; a stalled or dragging wheel / track (one side not pushing) gives the same symptom")


class TurnGuard:
    """Accumulates the measured rotation of one requested turn (signed, radians, CCW +) and judges it.
    state: 'run' | 'done' | 'wrong_sign' | 'overshoot'."""

    def __init__(self, goal, wrong_deg=WRONG_DEG, extra_deg=EXTRA_DEG, tol=0.0, lead=0.0):
        self.goal = float(goal)
        self.wrong = math.radians(wrong_deg)
        self.extra = math.radians(extra_deg)
        self.tol = float(tol)
        self.lead = float(lead)
        self.turned = 0.0
        self.state = "run"

    def update(self, dth, lead=None):
        self.turned += dth
        if lead is not None:
            self.lead = lead
        sg = 1.0 if self.goal >= 0 else -1.0
        progress = self.turned * sg
        if progress < -self.wrong:
            self.state = "wrong_sign"
        elif abs(self.turned) > abs(self.goal) + self.extra:
            self.state = "overshoot"
        elif abs(self.goal) - progress <= self.tol + self.lead:
            self.state = "done"
        else:
            self.state = "run"
        return self.state

    @property
    def remaining(self):
        return self.goal - self.turned

    @property
    def stopped(self):
        return self.state != "run"


def stop_lead(wz, lag_s, extra_rad=0.0):
    """Rotation (rad) that still happens after the stop command: measured rate x stop lag (+ a fixed part)."""
    return abs(wz) * max(lag_s, 0.0) + max(extra_rad, 0.0)


def guarded_turn(set_w, get_yaw, now, sleep, cancelled, goal, rate, lead_rad=0.0, tol=math.radians(2.0), settle_s=1.2, timeout_factor=3.0,
                 max_extra_deg=EXTRA_DEG, wrong_deg=WRONG_DEG, abort_factor=1.5):
    """Turn by `goal` radians (CCW +) at |rate| rad/s with the three guards, then stop and measure what happened after the stop.

    set_w(w)        command a pure turn (w rad/s through the core: safety filter and ramps apply)
    get_yaw()       unwrapped measured heading (rad) or None (then nothing can be measured: refuse)
    now()/sleep(s)  time of the control loop
    Returns dict(status, turned, at_stop, overshoot, lag_s, rate, time). status: ok | sign | overshoot | timeout | no_heading | cancelled.
    Never commands a rotation of more than |goal| + max_extra_deg, never turns on after the sign is wrong."""
    y0 = get_yaw()
    if y0 is None:
        return dict(status="no_heading", turned=0.0, at_stop=0.0, overshoot=0.0, lag_s=0.0, rate=0.0, time=0.0)
    g = TurnGuard(goal, wrong_deg, max_extra_deg, tol, lead_rad)
    sg = 1.0 if goal >= 0 else -1.0
    t0 = now()
    t_limit = timeout_factor * abs(goal) / max(abs(rate), 0.05) + 3.0
    yl, status, rates = y0, "ok", []
    while True:
        if cancelled():
            set_w(0.0)
            return dict(status="cancelled", turned=yl - y0, at_stop=yl - y0, overshoot=0.0, lag_s=0.0, rate=0.0, time=now() - t0)
        y = get_yaw()
        if y is None:
            status = "no_heading"
            break
        dth = y - yl
        yl = y
        rem = goal - (y - y0)
        w = sg * min(abs(rate), max(abs(rem) * 2.0, 0.15))           # slow down for the last part
        st = g.update(dth)
        if st == "wrong_sign":
            status = "sign"
            break
        if st == "overshoot":
            status = "overshoot"
            break
        if abs(y - y0) > abs(goal) * abort_factor + math.radians(5):
            status = "overshoot"
            break
        if st == "done":
            break
        if now() - t0 > t_limit:
            status = "timeout"
            break
        set_w(w)
        rates.append((now() - t0, y - y0))
        sleep(0.02)
    set_w(0.0)
    at_stop, t_stop = yl - y0, now()
    if status == "no_heading":
        return dict(status=status, turned=at_stop, at_stop=at_stop, overshoot=0.0, lag_s=0.0, rate=0.0, time=t_stop - t0)
    sleep(settle_s)
    y_end = get_yaw()
    y_end = yl if y_end is None else y_end
    # steady rate: slope of the heading over the middle of the run
    T = t_stop - t0
    mid = [(t, y) for (t, y) in rates if 0.3 * T < t < 0.9 * T]
    meas_rate = abs(mid[-1][1] - mid[0][1]) / (mid[-1][0] - mid[0][0]) if len(mid) >= 2 and mid[-1][0] > mid[0][0] else 0.0
    over = (y_end - y0) - at_stop
    lag = abs(over) / meas_rate if meas_rate > 1e-3 else 0.0
    return dict(status=status, turned=y_end - y0, at_stop=at_stop, overshoot=over * sg, lag_s=lag, rate=meas_rate, time=t_stop - t0)
