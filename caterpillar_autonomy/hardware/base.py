from abc import ABC, abstractmethod

class RobotBackend(ABC):
    """Minimal contract shared by simulated and physical robot adapters."""
    @abstractmethod
    def set_wheel_speeds(self, left_fraction: float, right_fraction: float): ...
    @abstractmethod
    def emergency_stop(self): ...
    def get_odometry(self): return None
    def get_imu(self): return None
    def capabilities(self): return {}
    def close(self): pass
