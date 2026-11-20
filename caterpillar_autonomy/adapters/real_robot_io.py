"""Thin real-hardware adapter; camera and ESP32 ownership remain on the host."""
import time
from core.interfaces import RobotIO
from core.types import SensorFrame, DriveCommand
from estimation.pose_filter import quaternion_to_yaw


class RealRobotIO(RobotIO):
    def __init__(self, camera, devices, lidar_reader=None):
        self.camera = camera
        self.devices = devices
        self.lidar = lidar_reader
        self.last_frame = None

    def read_frame(self) -> SensorFrame:
        ok, frame = self.camera.read()
        if not ok or frame is None:
            raise RuntimeError("USB camera frame read failed")
        self.last_frame = frame
        self.devices.poll()
        imu = None if self.lidar is None else self.lidar.last_imu
        yaw = None
        if imu is not None and getattr(imu, "valid", False):
            yaw = quaternion_to_yaw(imu.quaternion_wxyz)
        return SensorFrame(
            timestamp_s=time.monotonic(), imu=imu,
            health=self.health(), camera_image=frame,
            camera_encoding="BGR", imu_yaw_rad=yaw,
        )

    def write_drive(self, command: DriveCommand):
        command = command.clipped()
        if command.expires_at_s and time.monotonic() > command.expires_at_s:
            return self.devices.hold()
        return self.devices.drive(command.left, command.right)

    def health(self):
        lidar_ok = bool(self.lidar and self.lidar.ser and self.lidar.ser.is_open)
        return {
            "motor": self.devices.motor_online,
            "mechanism": self.devices.mechanism_online,
            "lidar": lidar_ok,
        }

    def close(self):
        self.devices.stop()
        self.devices.close()
        if self.lidar:
            self.lidar.close()
        self.camera.release()
