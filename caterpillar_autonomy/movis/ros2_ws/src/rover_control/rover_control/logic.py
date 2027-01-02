"""ROS-free logic behind cmd_vel_mux and hardware_monitor (unit-tested in test/test_logic.py)."""
import math
from collections import deque

# Diagnostic levels, same numbers as diagnostic_msgs/DiagnosticStatus
OK, WARN, ERROR, STALE = 0, 1, 2, 3
LEVEL_NAMES = {OK: 'OK', WARN: 'WARN', ERROR: 'ERROR', STALE: 'STALE'}


def level_to_int(level):
    """DiagnosticStatus.level arrives as bytes in rclpy, as an int elsewhere."""
    if isinstance(level, (bytes, bytearray)):
        return level[0] if level else 0
    return int(level)


def level_to_bytes(level):
    return bytes([int(level)])


# ------------------------------------------------------------------ command mux

def _clean(value, limit):
    if value is None or not math.isfinite(value):
        return 0.0
    return max(-limit, min(limit, float(value)))


class MuxLogic:
    """Chooses which velocity command reaches the rover.

    Priority: E-stop (always zero) > teleop (GUI) > navigation > idle (zero).
    A source counts as active only while its last message is younger than its timeout,
    so a crashed GUI or planner can never leave the rover driving.
    A teleop message of (0, 0) is still teleop: it holds the rover still instead of
    handing control straight back to navigation.
    """

    def __init__(self, teleop_timeout=0.5, nav_timeout=0.5, max_linear=0.5, max_angular=1.0):
        self.teleop_timeout = teleop_timeout
        self.nav_timeout = nav_timeout
        self.max_linear = max_linear
        self.max_angular = max_angular
        self.estop = False
        self._teleop = None   # (time, lin, ang)
        self._nav = None

    def set_teleop(self, now, lin, ang):
        self._teleop = (now, lin, ang)

    def set_nav(self, now, lin, ang):
        self._nav = (now, lin, ang)

    def set_estop(self, active):
        self.estop = bool(active)

    def output(self, now):
        """Returns (linear, angular, source) with source one of estop/teleop/nav/idle."""
        if self.estop:
            return 0.0, 0.0, 'estop'
        if self._teleop and now - self._teleop[0] <= self.teleop_timeout:
            return (_clean(self._teleop[1], self.max_linear),
                    _clean(self._teleop[2], self.max_angular), 'teleop')
        if self._nav and now - self._nav[0] <= self.nav_timeout:
            return (_clean(self._nav[1], self.max_linear),
                    _clean(self._nav[2], self.max_angular), 'nav')
        return 0.0, 0.0, 'idle'


# ------------------------------------------------------------------ hardware watchdog

class Watch:
    """Tracks one thing that should be alive: a sensor topic, or a bridge's status message.

    kind 'topic'  : alive while messages keep arriving (age <= max_age).
    kind 'status' : the message is a bridge DiagnosticStatus; its own level and text are
                    reported while fresh, and a missing bridge is reported as an error.
    """

    def __init__(self, name, topic, max_age=1.5, required=True, kind='topic'):
        self.name = name
        self.topic = topic
        self.max_age = float(max_age)
        self.required = bool(required)
        self.kind = kind
        self.count = 0
        self.last = None
        self._stamps = deque(maxlen=64)
        self.remote_level = OK
        self.remote_message = ''

    def on_message(self, now, level=None, message=''):
        self.count += 1
        self.last = now
        self._stamps.append(now)
        if level is not None:
            self.remote_level = level
            self.remote_message = message

    def age(self, now):
        return None if self.last is None else now - self.last

    def rate(self, now, window=2.0):
        recent = [t for t in self._stamps if now - t <= window]
        if len(recent) < 2:
            return 0.0
        span = recent[-1] - recent[0]
        return (len(recent) - 1) / span if span > 0 else 0.0

    def state(self, now):
        """Returns (level, message). Missing required devices are ERROR, optional ones WARN."""
        missing = ERROR if self.required else WARN
        age = self.age(now)
        if age is None:
            what = 'bridge node not running?' if self.kind == 'status' else 'never received'
            return missing, 'not connected: %s (%s)' % (what, self.topic)
        if age > self.max_age:
            return missing, 'not connected: no data for %.1f s' % age
        if self.kind == 'status':
            level = self.remote_level
            if level != OK and not self.required:
                level = min(level, WARN)
            return level, self.remote_message or LEVEL_NAMES.get(level, '?')
        return OK, 'connected, %.1f Hz' % self.rate(now)


def summarize(watches, now):
    """Returns (ready, rows). ready is True when every required device is OK.

    rows is a list of dicts: name, topic, required, level, message, rate, age.
    """
    rows = []
    ready = True
    for w in watches:
        level, message = w.state(now)
        if w.required and level != OK:
            ready = False
        rows.append({
            'name': w.name, 'topic': w.topic, 'required': w.required,
            'level': level, 'message': message,
            'rate': w.rate(now), 'age': w.age(now),
        })
    return ready, rows


# Default devices. Edit config/rover.yaml (hardware_monitor) to match the real topics.
# name, topic, ROS message type, max age in seconds, required, kind
DEFAULT_WATCHES = [
    ('ESP32 #1 Drive', '/drive/status', 'diagnostic_msgs/msg/DiagnosticStatus', 2.0, True, 'status'),
    ('ESP32 #2 Sensors/Servos', '/mech/status', 'diagnostic_msgs/msg/DiagnosticStatus', 2.0, True, 'status'),
    ('Wheel encoders', '/drive/encoders', 'std_msgs/msg/Int32MultiArray', 1.0, True, 'topic'),
    ('Battery voltage', '/mech/battery', 'sensor_msgs/msg/BatteryState', 1.5, True, 'topic'),
    ('LiDAR', '/scan', 'sensor_msgs/msg/LaserScan', 1.5, True, 'topic'),
    ('RealSense colour', '/camera/camera/color/image_raw', 'sensor_msgs/msg/Image', 1.5, True, 'topic'),
    ('RealSense depth', '/camera/camera/depth/image_rect_raw', 'sensor_msgs/msg/Image', 1.5, True, 'topic'),
    ('IMU', '/imu', 'sensor_msgs/msg/Imu', 1.0, False, 'topic'),
]
