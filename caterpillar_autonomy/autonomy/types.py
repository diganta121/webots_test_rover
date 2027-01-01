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
    size_px: float = 0.0              # mean side length of the detected tag outline in the image (camera focal length calibration)
    corners_px: tuple = ()            # the four detected corners (image pixels), for the dashboard overlay
    agree: int = 1                    # how many preprocessing passes found this tag (multi-pass mode): the detection confidence
    cam_xyz: tuple = ()               # the tag centre in the CAMERA frame (x right, y down, z forward, m) from the pose solution: z is compared with the depth image
    noise: float = 1.0                # how many times the usual noise this sighting has: picture edge, view angle (tag_guard.noise_factor; 1 while the guard is off)


@dataclass
class LidarScan:
    t: float                          # time of the LAST point (end of the revolution), host clock
    xy: np.ndarray                    # (N, 2) points in the robot frame
    n_raw: int = 0
    frac: Optional[np.ndarray] = None  # (N,) 0..1 position of each point within the revolution (deskew), if known
    t0: Optional[float] = None        # time of the first point


@dataclass
class ImuSample:
    """One BNO055 reading (sensor frame; the mount matrix maps it to the robot frame)."""
    t: float
    q: Tuple[float, float, float, float]               # w, x, y, z   sensor -> world
    gyro: Optional[Tuple[float, float, float]] = None   # rad/s
    acc: Optional[Tuple[float, float, float]] = None    # m/s^2 including gravity (specific force, +g up at rest)
    lin: Optional[Tuple[float, float, float]] = None    # m/s^2 gravity removed (BNO055 linear acceleration)
    cal: Tuple[int, int, int, int] = (3, 3, 3, 3)       # sys, gyro, accel, mag (0..3)
    ts_us: int = 0


@dataclass
class DepthFrame:
    t: float
    depth: np.ndarray                                   # (H, W) float32 metres, 0 / nan = invalid
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0


@dataclass
class ArmFeedback:
    """What the v2 mechanism board (or the simulated arm) reported since the last frame (autonomy/arm/)."""
    servo_deg: Optional[list] = None  # actual servo angles (deg), None = not known yet
    cur: list = field(default_factory=list)      # CurSample (autonomy/arm/protocol.py), oldest first, t = host time
    state: str = ""
    limits_ok: bool = False           # the board accepts joint commands (LIMITS_CONFIRMED)
    nack: str = ""                    # last JOINTS refusal (LIMITS_NOT_CONFIRMED ...), "" = none
    ovl: str = ""                     # the board's own last-line stop reason ("" = none)
    block: str = ""                   # real arm: why the host sends no arm command until the operator acts (autonomy/arm/guard.py), "" = free
    lost: bool = False                # real arm: the mechanism link is dead and being reopened (adapters/hardware.py)
    link_gen: int = 0                 # real arm: counts the link losses, so the mission sees one it missed (manual)
    fold_only: bool = False           # real arm: after a reconnect in a run the guard accepts the home (folded) pose only


@dataclass
class MechStatus:
    state: str = "unavailable"        # unavailable | idle | busy | error
    seq: int = 0
    action: str = ""
    result: str = ""                  # DONE | NACK code | ""
    arm: Optional[ArmFeedback] = None  # v2 board: joint angles + current samples (None = legacy board / arm off)


@dataclass
class SensorFrame:
    t: float
    image: Optional[np.ndarray] = None
    image_new: bool = False
    image_t: Optional[float] = None   # capture time of the image (camera thread, latency-corrected); None = t
    imu_yaw: Optional[float] = None   # radians, already sign/mount corrected, arbitrary zero
    imu_ok: bool = False
    wheel_pos: Optional[Tuple[float, float]] = None   # cumulative left/right wheel angles (rad)
    wheels: Optional[Tuple[float, float, float, float]] = None   # cumulative FL, FR, RL, RR wheel angles (rad)
    imu: Optional["ImuSample"] = None                 # full IMU sample (preferred over imu_yaw)
    imu_batch: Optional[list] = None                  # every IMU sample since the last frame (hardware: 100 Hz), oldest first
    depth: Optional["DepthFrame"] = None
    depth_new: bool = False
    lidar: Optional[LidarScan] = None
    lidar_new: bool = False
    manual: bool = False              # human has taken over (CH5 manual on the real rover)
    link_ok: bool = True
    estop: bool = False
    mech: MechStatus = field(default_factory=MechStatus)
    truth: Optional[Tuple[float, float, float]] = None  # simulator ground truth, logging only
    aux: dict = field(default_factory=dict)            # simulator hooks (e.g. 'detect' -> simulated YOLO detections)


@dataclass
class DriveCommand:
    v: float = 0.0                    # m/s, forward positive
    w: float = 0.0                    # rad/s, counter-clockwise positive
    mech_action: Optional[str] = None
    mech_seq: int = 0
    arm_servo: Optional[list] = None    # v2 board: target servo angles (deg, one per servo) from the excavation machine; None = no command
    arm_speed_dps: float = 0.0          # slew limit that goes with arm_servo
    reason: str = ""
    pwm_override: Optional[int] = None   # raw PWM magnitude for pivot turns (hardware search turn knob)
    pulse_duty: float = 0.0             # motor pulse on-share of a pivot (turntune.py); 0 = hardware.pulse_on_s / pulse_off_s
    retrace: bool = False            # reversing over ground we just drove (allowed without rear LiDAR evidence)
    pivot_clear: bool = False        # the first full turn of a mission (SEARCH_SCAN): skip ONLY the pivot-clearance veto (safety.scan_pivot_override)
    reverse_long: bool = False       # the mission is excavating / dumping: the longer reverse limit applies (safety.reverse_max_work_m)
