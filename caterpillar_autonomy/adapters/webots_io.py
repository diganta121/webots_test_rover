"""Webots sensor/actuator adapter. Import only from a Webots controller environment."""
import time
import numpy as np
from core.interfaces import RobotIO
from core.types import SensorFrame, DriveCommand


class WebotsRobotIO(RobotIO):
    def __init__(self, robot, cfg):
        self.robot = robot
        self.cfg = cfg
        wc = cfg["webots"]
        self.step_ms = int(robot.getBasicTimeStep())
        self.camera = robot.getDevice(wc.get("camera_device", "camera rgb"))
        if self.camera is None:
            raise RuntimeError("Configured Webots camera was not found")
        self.camera.enable(self.step_ms)
        self.width, self.height = self.camera.getWidth(), self.camera.getHeight()
        self.motors = [robot.getDevice(n) for n in wc["motors"]]
        if len(self.motors) != 4 or any(m is None for m in self.motors):
            raise RuntimeError("Webots needs four configured wheel motors")
        for motor in self.motors:
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)
        self.max_w = float(wc.get("max_wheel_rad_s", 6.28))
        self.enc = []
        if wc.get("use_encoders", False):
            for name in (wc.get("left_encoder"), wc.get("right_encoder")):
                sensor = robot.getDevice(name)
                if sensor is None:
                    raise RuntimeError(f"Configured Webots encoder {name!r} missing")
                sensor.enable(self.step_ms)
                self.enc.append(sensor)
        self.last_pos = None
        self.imu = None
        if wc.get("use_imu", False):
            try:
                self.imu = robot.getDevice(wc.get("imu"))
                if self.imu is not None:
                    self.imu.enable(self.step_ms)
            except Exception:
                self.imu = None
        self._last_frame = None

    def step(self):
        return self.robot.step(self.step_ms)

    def read_frame(self) -> SensorFrame:
        raw = self.camera.getImage()
        if raw is None:
            raise RuntimeError("Webots camera returned no image")
        frame = np.frombuffer(raw, dtype=np.uint8).reshape((self.height, self.width, 4)).copy()
        self._last_frame = frame
        return SensorFrame(
            timestamp_s=float(self.robot.getTime()),
            encoder_delta_m=self.read_encoder_delta(),
            health=self.health(), camera_image=frame,
            camera_encoding="BGRA", imu_yaw_rad=self.read_imu_yaw(),
        )

    def read_imu_yaw(self):
        if self.imu is None:
            return None
        try:
            return float(self.imu.getRollPitchYaw()[2])
        except Exception:
            return None

    def read_encoder_delta(self):
        if len(self.enc) != 2:
            return None
        try:
            values = (float(self.enc[0].getValue()), float(self.enc[1].getValue()))
            delta = None if self.last_pos is None else (
                (values[0] - self.last_pos[0]) * float(self.cfg["webots"]["wheel_radius_m"]),
                (values[1] - self.last_pos[1]) * float(self.cfg["webots"]["wheel_radius_m"]),
            )
            self.last_pos = values
            return delta
        except Exception:
            return None

    def write_drive(self, command: DriveCommand):
        c = command.clipped()
        left, right = c.left * self.max_w, c.right * self.max_w
        self.motors[0].setVelocity(left)
        self.motors[2].setVelocity(left)
        self.motors[1].setVelocity(right)
        self.motors[3].setVelocity(right)
        return True

    def health(self):
        return {
            "camera": self.camera is not None,
            "motors": len(self.motors) == 4 and all(self.motors),
            "encoders": len(self.enc) == 2,
            "imu": self.imu is not None,
        }

    def close(self):
        for motor in self.motors:
            motor.setVelocity(0.0)
