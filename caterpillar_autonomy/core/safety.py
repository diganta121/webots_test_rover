from dataclasses import dataclass
import time


@dataclass
class SafetyDecision:
    allowed: bool
    left: float
    right: float
    state: str
    reason: str


class SafetySupervisor:
    """High-level interlocks. The motor ESP32 must independently enforce its watchdog."""
    def __init__(self, cfg):
        s = cfg.get("safety", {})
        self.require_lidar = bool(s.get("require_lidar_for_motion", False))
        self.lidar_stale_s = float(s.get("lidar_stale_s", 0.60))
        self.imu_stale_s = float(s.get("imu_stale_s", 0.35))
        self.require_imu = bool(s.get("require_imu_for_motion", False))
        self.max_command = float(s.get("max_command_fraction", 0.20))
        self.latched = False
        self.reason = ""

    def latch(self, reason):
        self.latched = True
        self.reason = str(reason)

    def reset(self, explicit=False):
        if explicit:
            self.latched = False
            self.reason = ""

    def evaluate(self, left, right, rc_mode, motor_online, camera_ok,
                 imu_age_s=None, lidar_age_s=None, external_stop=False):
        why = ""
        if external_stop:
            why = "REMOTE_STOP"
        elif self.latched:
            why = self.reason or "SAFETY_LATCHED"
        elif rc_mode in ("FAILSAFE_STOP", "UNKNOWN", "LEGACY_UNSAFE"):
            why = f"RC_{rc_mode}"
        elif rc_mode in ("STOP", "MANUAL"):
            return SafetyDecision(False, 0.0, 0.0, rc_mode, f"RC_{rc_mode}")
        elif not motor_online:
            why = "MOTOR_CONTROLLER_OFFLINE"
        elif not camera_ok:
            why = "CAMERA_UNAVAILABLE"
        elif self.require_imu and (imu_age_s is None or imu_age_s > self.imu_stale_s):
            why = "IMU_STALE_OR_MISSING"
        elif self.require_lidar and (lidar_age_s is None or lidar_age_s > self.lidar_stale_s):
            why = "LIDAR_STALE_OR_MISSING"
        if why:
            self.latch(why)
            return SafetyDecision(False, 0.0, 0.0, "STOP", why)
        lim = max(0.0, min(1.0, self.max_command))
        l = max(-lim, min(lim, float(left)))
        r = max(-lim, min(lim, float(right)))
        return SafetyDecision(True, l, r, "NORMAL", "OK")
