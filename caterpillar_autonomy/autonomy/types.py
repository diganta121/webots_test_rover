from dataclasses import dataclass, field
from typing import Optional, Tuple

import numpy as np


@dataclass
class TagObs:
    """One AprilTag measurement, already projected onto the ground plane in the robot frame
    (x forward, y left, yaw counter-clockwise positive)."""
    id: int
    t: float
    p_robot: Tuple[float, float]      # tag centre
    normal_heading: float             # heading of the tag's outward normal, robot frame
    range_m: float
    bearing: float                    # left positive
    quality: float
    err: float
    center_px: Tuple[float, float] = (0.0, 0.0)
    view_angle: float = 0.0           # angle between tag normal and the line of sight


@dataclass
class LidarScan:
    t: float
    xy: np.ndarray                    # (N, 2) points in the robot frame
    n_raw: int = 0


@dataclass
class MechStatus:
    state: str = "unavailable"        # unavailable | idle | busy | error
    seq: int = 0
    action: str = ""
    result: str = ""                  # DONE | NACK code | ""


@dataclass
class SensorFrame:
    t: float
    image: Optional[np.ndarray] = None
    image_new: bool = False
    imu_yaw: Optional[float] = None   # radians, already sign/mount corrected, arbitrary zero
    imu_ok: bool = False
    wheel_pos: Optional[Tuple[float, float]] = None   # cumulative left/right wheel angles (rad)
    lidar: Optional[LidarScan] = None
    lidar_new: bool = False
    manual: bool = False              # human has taken over (CH5 manual on the real rover)
    link_ok: bool = True
    estop: bool = False
    mech: MechStatus = field(default_factory=MechStatus)
    truth: Optional[Tuple[float, float, float]] = None  # simulator ground truth, logging only


@dataclass
class DriveCommand:
    v: float = 0.0                    # m/s, forward positive
    w: float = 0.0                    # rad/s, counter-clockwise positive
    mech_action: Optional[str] = None
    mech_seq: int = 0
    reason: str = ""
    pwm_override: Optional[int] = None   # raw PWM magnitude for pivot turns (hardware search turn knob)
    retrace: bool = False            # reversing over ground we just drove (allowed without rear LiDAR evidence)
