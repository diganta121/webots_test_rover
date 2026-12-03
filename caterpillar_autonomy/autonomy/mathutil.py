import math

import numpy as np


def wrap(a):
    """Wrap an angle to (-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def rot2(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def quat_to_yaw(w, x, y, z):
    """Yaw (rotation about +Z, counter-clockwise positive) of a w,x,y,z quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def slew(prev, target, rate, dt):
    step = rate * dt
    return clamp(target, prev - step, prev + step)


class Pose2D:
    __slots__ = ("x", "y", "yaw")

    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = float(x), float(y), float(yaw)

    def to_world(self, p_robot):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (self.x + c * p_robot[0] - s * p_robot[1], self.y + s * p_robot[0] + c * p_robot[1])

    def to_robot(self, p_world):
        dx, dy = p_world[0] - self.x, p_world[1] - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (c * dx + s * dy, -s * dx + c * dy)

    def __repr__(self):
        return f"Pose2D({self.x:.3f}, {self.y:.3f}, {math.degrees(self.yaw):.1f}deg)"
