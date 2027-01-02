"""Logic behind the dashboard Arm tab (the tab only draws): describe the chain, forward / inverse kinematics previews, jog safety checks."""
from .kinematics import ArmChain

PARAM_KEYS = ("axis", "link", "sign", "zero_deg", "limit_lo_deg", "limit_hi_deg", "channel", "home_deg", "servo_min_deg", "servo_max_deg", "us_min", "us_max")


def describe(cfg):
    """Everything the tab needs to draw and edit: the joints (config values), mount, dig / dump points, home pose and its FK."""
    a = cfg["arm"]
    try:
        ch = ArmChain.from_cfg(cfg)
    except (KeyError, ValueError, TypeError) as e:
        return dict(ok=False, error=f"arm config does not describe a chain: {e}")
    home = ch.home_servo()
    return dict(ok=True, enabled=bool(a.get("enabled")), mount=dict(a["mount"]), order=list(a["joint_order"]),
                joints={n: {k: a["joints"][n].get(k) for k in PARAM_KEYS} for n in a["joint_order"]},
                limits=[[j.limit_lo_deg, j.limit_hi_deg] for j in ch.joints], home=home, home_pose=ch.pose(home),
                dig=dict(a["dig"]), dump=dict(a["dump"]), max_reach_m=ch.max_reach_m(), current_fitted=bool((a.get("current") or {}).get("fitted", True)),
                us=[[j.deg_to_us(j.limit_lo_deg), j.deg_to_us(j.limit_hi_deg)] for j in ch.joints])


def fk(cfg, servo_deg):
    ch = ArmChain.from_cfg(cfg)
    servo_deg = [float(x) for x in servo_deg][:ch.n]
    if len(servo_deg) != ch.n:
        raise ValueError(f"need {ch.n} joint angles")
    p = ch.pose(servo_deg)
    p["violations"] = ch.check_limits(servo_deg)
    return p


def ik(cfg, target, pitch_deg=None, seed=None):
    ch = ArmChain.from_cfg(cfg)
    r = ch.ik([float(x) for x in target], None if pitch_deg is None else float(pitch_deg), seed)
    out = dict(ok=r.ok, reason=r.reason, method=r.method, error_m=r.error_m, servo_deg=r.servo_deg, pitch_deg=r.pitch_deg)
    if r.ok:
        out["pose"] = ch.pose(r.servo_deg)
    return out


def jog_allowed(cfg, mission_running, hardware, connected, limits_ok):
    """(ok, why). The sim may always jog (unless a mission runs the arm); hardware only with the board connected AND LIMITS_CONFIRMED."""
    if not cfg["arm"].get("enabled"):
        return False, "arm.enabled is false"
    if mission_running:
        return False, "a mission is running: stop it first"
    if hardware and not connected:
        return False, "the mechanism board is not connected"
    if hardware and not limits_ok:
        return False, "the board has not confirmed its limits (LIMITS_CONFIRMED is false in the firmware)"
    return True, ""
