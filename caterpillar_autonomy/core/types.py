from dataclasses import dataclass, field
from typing import Optional, Sequence
import time


@dataclass
class IMUSample:
    timestamp_s: float
    quaternion_wxyz: Sequence[float]
    calibration: Sequence[int] = (0, 0, 0, 0)
    receive_time_s: float = field(default_factory=time.monotonic)
    valid: bool = True


@dataclass
class LidarScan:
    timestamp_s: float
    angles_rad: Sequence[float]
    ranges_m: Sequence[float]
    qualities: Optional[Sequence[float]] = None
    receive_time_s: float = field(default_factory=time.monotonic)


@dataclass
class SensorFrame:
    timestamp_s: float
    detections: dict = field(default_factory=dict)
    imu: Optional[IMUSample] = None
    lidar: Optional[LidarScan] = None
    encoder_delta_m: Optional[tuple] = None
    health: dict = field(default_factory=dict)
    camera_image: object = None  # BGR for OpenCV hardware; RGBA for Webots adapter
    camera_encoding: str = "BGR"
    imu_yaw_rad: Optional[float] = None


@dataclass
class DriveCommand:
    left: float = 0.0  # normalized -1..1
    right: float = 0.0
    reason: str = "idle"
    expires_at_s: float = 0.0

    def clipped(self):
        from dataclasses import replace
        return replace(self, left=max(-1.0, min(1.0, float(self.left))),
                       right=max(-1.0, min(1.0, float(self.right))))
