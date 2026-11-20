"""Small, identifiable motor/terrain model; tune from measured runs, not guesses."""
from dataclasses import dataclass
import math

@dataclass
class SandModel:
    max_linear_speed_mps: float = 0.35
    command_deadband: float = 0.04
    motor_time_constant_s: float = 0.25
    slip_scale_prior: float = 0.75
    process_noise_scale: float = 2.5
    max_yaw_rate_rad_s: float = 0.45
    accel_limit_mps2: float = 0.18

    def command_to_wheel_speed(self, left_fraction, right_fraction, dt, last_left=0.0, last_right=0.0):
        def target(u):
            u=float(u)
            if abs(u)<self.command_deadband:return 0.0
            u=math.copysign((abs(u)-self.command_deadband)/(1-self.command_deadband),u)
            return u*self.max_linear_speed_mps
        alpha=1.0-math.exp(-max(0.0,float(dt))/max(0.01,self.motor_time_constant_s))
        l=last_left+alpha*(target(left_fraction)-last_left)
        r=last_right+alpha*(target(right_fraction)-last_right)
        lim=self.accel_limit_mps2*max(0.0,float(dt))
        l=max(last_left-lim,min(last_left+lim,l)); r=max(last_right-lim,min(last_right+lim,r))
        return l,r

    def slip_from_residual(self, predicted_yaw_delta, imu_yaw_delta):
        """Bounded inconsistency score; not a learned physical slip coefficient."""
        err=abs(float(predicted_yaw_delta)-float(imu_yaw_delta))
        return min(1.0,err/0.35)
