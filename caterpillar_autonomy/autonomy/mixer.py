"""(v, w) command -> left / right PWM for the motor ESP32, honouring the motion fixes (swap / invert / trim).
One implementation shared by the hardware adapter and by the simulated traffic panel (so the panel shows what WOULD be sent)."""
import math

DEFAULT_HW = dict(full_pwm_speed_mps=0.30, pwm_min=70, pwm_max=255, trim_right=1.0, invert_turn=False, invert_forward=False,
                  swap_sides=False, invert_left=False, invert_right=False, cmd_hz=20)


def mix(cmd, h, rb):
    """Returns (left_pwm, right_pwm) as floats, signed, after the swap / invert fixes."""
    v, w = cmd.v, cmd.w
    if h.get("invert_forward"):
        v = -v
    if h.get("invert_turn"):
        w = -w
    if cmd.pwm_override and abs(v) < 1e-3 and abs(w) > 1e-3:            # pivot with a raw PWM (search turn knob)
        p = float(cmd.pwm_override)
        l, r = -math.copysign(p, w), math.copysign(p, w)
    else:
        vl, vr = v - w * rb["track_width_m"] / 2.0, v + w * rb["track_width_m"] / 2.0
        ul, ur = vl / h["full_pwm_speed_mps"], vr / h["full_pwm_speed_mps"]
        m = max(abs(ul), abs(ur), 1.0)
        ul, ur = ul / m, ur / m

        def to_pwm(u):
            if abs(u) < 0.02:
                return 0.0
            return math.copysign(h["pwm_min"] + (h["pwm_max"] - h["pwm_min"]) * abs(u), u)
        l, r = to_pwm(ul), to_pwm(ur)
    r *= float(h.get("trim_right", 1.0))                               # straight-line trim (auto-tuner 'straight')
    if abs(r) > h["pwm_max"]:
        k = h["pwm_max"] / abs(r)
        l, r = l * k, r * k
    if h.get("swap_sides"):
        l, r = r, l
    if h.get("invert_left"):
        l = -l
    if h.get("invert_right"):
        r = -r
    return l, r


def sim_hw(cfg):
    """Hardware settings for the simulated traffic panel: the real ones when the profile has them, else sensible defaults."""
    h = dict(DEFAULT_HW)
    h.update(cfg.get("hardware") or {})
    return h
