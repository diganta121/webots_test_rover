#!/usr/bin/env python3
"""mechanism_bridge: ROS 2 node for ESP32 #2 (arm servos, current and voltage sensors).

  subscribes  /mech/servo_cmd       std_msgs/Float32MultiArray  5 target angles in DEGREES (NaN = keep that one)
              /estop                std_msgs/Bool               True freezes the arm where it is (HOLD)
  publishes   /mech/servo_state     std_msgs/Float32MultiArray  actual servo angles in degrees (5)
              /mech/arm_state       std_msgs/String             LOCKED IDLE MOVING HOLD RELAXED (from the board)
              /mech/servos_enabled  std_msgs/Bool               latched; True = armed here AND driven by the board
              /mech/current_a       std_msgs/Float32MultiArray  [left drive, right drive, total, arm] in A
              /mech/battery         sensor_msgs/BatteryState    supply voltage
              /mech/status          diagnostic_msgs/DiagnosticStatus
  services    /mech/servo_enable    std_srvs/SetBool   True: arm the servos (they attach where the board says they are,
                                                       then move to `home_deg`); False: RELAX (arm goes limp)
              /mech/servo_neutral   std_srvs/Trigger   go to the `home_deg` pose
              /mech/servo_stop      std_srvs/Trigger   HOLD: freeze where they are

The board never moves a servo until its firmware constant LIMITS_CONFIRMED is true. Until then it answers
every JOINTS with NACKJ,LIMITS_NOT_CONFIRMED, which this node reports in the status and in the service reply.

Board behaviour this node accounts for:
  * JOINTS / SPEED / HOLD / RELAX carry one shared sequence number that must keep increasing, or the
    board silently ignores the line. The node continues from the number the board reports in its ARM line.
  * The board does not acknowledge those commands; success of a service call is judged from the ARM line.
  * Angles are clamped here to `servo_min_deg` / `servo_max_deg` (the board clamps again).
  * The board has no host watchdog: if this node dies the arm simply holds its last target.
"""
import math
import queue
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float32MultiArray, String
from std_srvs.srv import SetBool, Trigger

from rover_control import protocol as P
from rover_control.logic import ERROR, OK, WARN, level_to_bytes
from rover_control.serial_link import CONNECTED, DISCONNECTED, SerialLink

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

# Matches MIN_DEG / MAX_DEG / HOME_DEG in ESP32_2_Sensors_Servos.ino. Change both together.
DEFAULT_MIN = [45.0, 16.0, 30.0, 40.0, 0.0]
DEFAULT_MAX = [225.0, 180.0, 260.0, 250.0, 180.0]
DEFAULT_HOME = [154.2, 21.5, 260.0, 211.1, 90.0]

LIMITS_HINT = ('firmware refuses to move: set LIMITS_CONFIRMED = true in ESP32_2_Sensors_Servos.ino '
               'after calibrating, then re-flash')


class MechanismBridge(Node):
    def __init__(self):
        super().__init__('mechanism_bridge')
        dp = self.declare_parameter
        dp('port', 'auto')                 # 'auto' = find the board that answers ESP32_MECHANISM
        dp('baud', 115200)
        dp('estop_topic', '/estop')
        dp('ack_timeout', 1.0)             # s a service call waits to see the board react
        dp('servo_min_deg', DEFAULT_MIN)
        dp('servo_max_deg', DEFAULT_MAX)
        dp('home_deg', DEFAULT_HOME)
        dp('speed_dps', 0.0)               # >0: send SPEED on enable (board default 40, max 120). 0 = leave it
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.ack_timeout = float(g('ack_timeout'))
        self.min_deg = [float(v) for v in g('servo_min_deg')]
        self.max_deg = [float(v) for v in g('servo_max_deg')]
        self.home_deg = [float(v) for v in g('home_deg')]
        self.speed_dps = float(g('speed_dps'))
        for name, arr in (('servo_min_deg', self.min_deg), ('servo_max_deg', self.max_deg), ('home_deg', self.home_deg)):
            if len(arr) != P.SERVO_COUNT:
                raise ValueError('%s needs %d values' % (name, P.SERVO_COUNT))

        self.link = SerialLink(str(g('port')), int(g('baud')), ident=P.MECH_IDENT)
        self.link.start()

        cb = ReentrantCallbackGroup()   # services wait for the board; timers and the topic must keep running
        self.pub_current = self.create_publisher(Float32MultiArray, '/mech/current_a', 10)
        self.pub_battery = self.create_publisher(BatteryState, '/mech/battery', 10)
        self.pub_servo = self.create_publisher(Float32MultiArray, '/mech/servo_state', 10)
        self.pub_arm_state = self.create_publisher(String, '/mech/arm_state', 10)
        self.pub_enabled = self.create_publisher(Bool, '/mech/servos_enabled', LATCHED)
        self.pub_status = self.create_publisher(DiagnosticStatus, '/mech/status', 10)

        self.create_subscription(Float32MultiArray, '/mech/servo_cmd', self._on_servo_cmd, 10,
                                 callback_group=cb)
        self.create_subscription(Bool, str(g('estop_topic')), self._on_estop, LATCHED, callback_group=cb)
        self.create_service(SetBool, '/mech/servo_enable', self._on_enable, callback_group=cb)
        self.create_service(Trigger, '/mech/servo_neutral', self._on_neutral, callback_group=cb)
        self.create_service(Trigger, '/mech/servo_stop', self._on_stop, callback_group=cb)

        self.seq = 0
        self.seq_lock = threading.Lock()
        self.nacks = {}                    # seq -> NACKJ code
        self.armed = False                 # host-side gate: commands are only sent while True
        self.published_enabled = None
        self.arm_state = ''                # '' until the first ARM line
        self.angles = None                 # actual angles from the board, degrees
        self.target = None                 # last commanded angles (host side), degrees
        self.limits_refused = False        # saw NACKJ,LIMITS_NOT_CONFIRMED
        self.last_telemetry = 0.0
        self.telemetry_times = []
        self.estop = False
        self.nack_count = 0
        self.ovl_count = 0
        self.last_ovl = (0.0, '')

        self.create_timer(0.01, self._drain, callback_group=cb)
        self.create_timer(0.5, self._publish_status, callback_group=cb)
        self.get_logger().info('mechanism_bridge up (port=%s)' % g('port'))

    # ---------------------------------------------------------- helpers

    @property
    def attached(self):
        return self.arm_state in P.ARM_ATTACHED_STATES

    def _next_seq(self):
        with self.seq_lock:
            self.seq = (self.seq + 1) & 0x7FFFFFFF
            return self.seq

    def _send(self, builder, *args):
        """Send one sequenced command. Returns (seq, sent_ok)."""
        seq = self._next_seq()
        return seq, self.link.send(builder(seq, *args))

    def _clamp(self, values):
        return [max(self.min_deg[i], min(self.max_deg[i], v)) for i, v in enumerate(values)]

    def _wait(self, seq, done):
        """Wait until done() is true, the board NACKs `seq`, or the timeout. Returns (ok, text)."""
        end = time.monotonic() + self.ack_timeout
        while time.monotonic() < end:
            code = self.nacks.pop(seq, None)
            if code is not None:
                return False, self._nack_text(code)
            if done():
                return True, 'ok'
            time.sleep(0.02)
        code = self.nacks.pop(seq, None)
        if code is not None:
            return False, self._nack_text(code)
        if done():
            return True, 'ok'
        return False, 'the board did not react within %.1f s (arm state %s)' % (
            self.ack_timeout, self.arm_state or 'unknown')

    @staticmethod
    def _nack_text(code):
        if code == 'LIMITS_NOT_CONFIRMED':
            return 'refused (LIMITS_NOT_CONFIRMED): ' + LIMITS_HINT
        return 'refused by the board: %s' % code

    def _not_ready(self):
        if not self.link.connected:
            return 'ESP32 #2 not connected'
        if self.angles is None:
            return 'ESP32 #2 connected but no ARM data yet'
        return ''

    # ---------------------------------------------------------- topic / service handlers

    def _on_servo_cmd(self, msg):
        if self.estop:
            self.get_logger().warn('servo command ignored: E-stop is engaged', throttle_duration_sec=2.0)
            return
        if not self.armed:
            self.get_logger().warn('servo command ignored: servos not enabled (call /mech/servo_enable)',
                                   throttle_duration_sec=2.0)
            return
        data = [float(v) for v in msg.data]
        if len(data) != P.SERVO_COUNT or any(math.isinf(v) for v in data):
            self.get_logger().warn('servo_cmd needs %d angles in degrees (NaN = keep)' % P.SERVO_COUNT,
                                   throttle_duration_sec=2.0)
            return
        base = self.target or self.angles
        if base is None:
            return
        wanted = [base[i] if math.isnan(v) else v for i, v in enumerate(data)]
        wanted = self._clamp(wanted)
        self.target = wanted
        self._send(P.cmd_joints, wanted)

    def _on_estop(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self._send(P.cmd_hold)

    def _on_enable(self, request, response):
        problem = self._not_ready()
        if problem:
            response.success, response.message = False, problem
            return response
        if request.data:
            # Take the pose the board already holds (HOME after power-up) so nothing is commanded to jump.
            start = self._clamp(list(self.angles))
            seq, sent = self._send(P.cmd_joints, start)
            if not sent:
                response.success, response.message = False, 'ESP32 #2 not connected'
                return response
            ok, text = self._wait(seq, lambda: self.attached)
            self.armed = ok
            self.target = start if ok else None
            if ok:
                if self.speed_dps > 0:
                    self._send(P.cmd_speed, self.speed_dps)
                home = self._clamp(self.home_deg)          # enabling brings the arm to the home pose (slewed)
                self.target = home
                self._send(P.cmd_joints, home)
                text = 'servos enabled, moving to the home pose %s' % ', '.join('%.0f' % a for a in home)
        else:
            self.armed = False
            self.target = None
            seq, sent = self._send(P.cmd_relax)
            if not sent:
                response.success, response.message = False, 'ESP32 #2 not connected'
                return response
            ok, text = self._wait(seq, lambda: self.arm_state == P.ARM_RELAXED)
            if ok:
                text = 'servos released (arm is limp)'
        self._publish_enabled()
        response.success, response.message = ok, text
        return response

    def _on_neutral(self, _request, response):
        problem = self._not_ready()
        if not problem and not self.armed:
            problem = 'servos are not enabled'
        if not problem and self.estop:
            problem = 'E-stop is engaged'
        if problem:
            response.success, response.message = False, problem
            return response
        wanted = self._clamp(self.home_deg)
        self.target = wanted
        seq, sent = self._send(P.cmd_joints, wanted)
        if not sent:
            response.success, response.message = False, 'ESP32 #2 not connected'
            return response
        ok, text = self._wait(seq, lambda: self.arm_state in (P.ARM_MOVING, P.ARM_IDLE))
        response.success = ok
        response.message = 'moving to the home pose' if ok else text
        return response

    def _on_stop(self, _request, response):
        problem = self._not_ready()
        if problem:
            response.success, response.message = False, problem
            return response
        seq, sent = self._send(P.cmd_hold)
        if not sent:
            response.success, response.message = False, 'ESP32 #2 not connected'
            return response
        if self.angles is not None:
            self.target = list(self.angles)
        # HOLD changes MOVING -> HOLD; if the arm was already still there is nothing to observe.
        ok, text = self._wait(seq, lambda: self.arm_state in (P.ARM_HOLD, P.ARM_IDLE, P.ARM_LOCKED, P.ARM_RELAXED))
        response.success = ok
        response.message = 'servos frozen in place' if ok else text
        return response

    # ---------------------------------------------------------- lines from the board

    def _drain(self):
        while True:
            try:
                stamp, line = self.link.rx.get_nowait()
            except queue.Empty:
                break
            if line == CONNECTED:
                self.get_logger().info('ESP32 #2 connected on %s (%s)' % (self.link.port, self.link.board_name))
                self.limits_refused = False
            elif line == DISCONNECTED:
                self.get_logger().warn('ESP32 #2 disconnected: %s' % self.link.last_error)
                self.armed = False
                self.target = None
                self.angles = None
                self.arm_state = ''
                self.telemetry_times.clear()
                self._publish_enabled()
            elif line.startswith('CUR,'):
                parsed = P.parse_cur(line)
                if parsed:
                    self._on_current(stamp, parsed)
            elif line.startswith('ARM,'):
                parsed = P.parse_arm(line)
                if parsed:
                    self._on_arm(stamp, *parsed)
            elif line.startswith('NACKJ,'):
                parsed = P.parse_nackj(line)
                if parsed:
                    self._on_nackj(*parsed)
            elif line.startswith('OVL,'):
                parsed = P.parse_ovl(line)
                if parsed:
                    self.ovl_count += 1
                    self.last_ovl = (time.monotonic(), '%s %.2f A' % parsed)
                    self.get_logger().error('ESP32 #2 over-current stop: %s' % self.last_ovl[1])
            elif line.startswith(('ERR,', 'NACK,')):
                self.nack_count += 1
                self.get_logger().warn('ESP32 #2 reports %s' % line, throttle_duration_sec=2.0)

    def _mark_telemetry(self, stamp):
        self.last_telemetry = stamp
        self.telemetry_times.append(stamp)
        self.telemetry_times = [t for t in self.telemetry_times if stamp - t <= 2.0]

    def _on_current(self, stamp, cur):
        self._mark_telemetry(stamp)
        self.pub_current.publish(Float32MultiArray(
            data=[cur['left_a'], cur['right_a'], cur['total_a'], cur['arm_a']]))
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.voltage = float(cur['volts'])
        b.current = float('nan')
        b.charge = float('nan')
        b.capacity = float('nan')
        b.design_capacity = float('nan')
        b.percentage = float('nan')
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        b.present = True
        self.pub_battery.publish(b)

    def _on_arm(self, stamp, jseq, state, angles):
        self._mark_telemetry(stamp)
        with self.seq_lock:
            self.seq = max(self.seq, jseq)       # stay ahead of the board's last accepted number
        self.arm_state = state
        self.angles = list(angles)
        self.pub_servo.publish(Float32MultiArray(data=[float(a) for a in angles]))
        self.pub_arm_state.publish(String(data=state))
        if state == P.ARM_RELAXED and self.armed:
            self.armed = False
        self._publish_enabled()

    def _on_nackj(self, seq, code):
        self.nack_count += 1
        self.nacks[seq] = code
        if len(self.nacks) > 50:
            self.nacks.pop(next(iter(self.nacks)))
        if code == 'LIMITS_NOT_CONFIRMED':
            self.limits_refused = True
            self.armed = False
            self.target = None
        self.get_logger().warn('ESP32 #2 refused JOINTS %d: %s' % (seq, code), throttle_duration_sec=1.0)

    def _publish_enabled(self):
        enabled = bool(self.armed and self.attached)
        if enabled != self.published_enabled:
            self.published_enabled = enabled
            self.pub_enabled.publish(Bool(data=enabled))

    # ---------------------------------------------------------- status

    def _publish_status(self):
        now = time.monotonic()
        s = DiagnosticStatus()
        s.name = 'ESP32 #2 Sensors/Servos'
        s.hardware_id = self.link.port or 'unconnected'
        age = now - self.last_telemetry if self.last_telemetry else None
        recent_ovl = self.last_ovl[0] > 0 and now - self.last_ovl[0] < 10.0
        if not self.link.connected:
            level, text = ERROR, 'not connected: %s' % (self.link.last_error or 'searching')
        elif age is None or age > 1.0:
            level, text = WARN, 'connected but no sensor data'
        elif recent_ovl:
            level, text = WARN, 'arm over-current stop: %s' % self.last_ovl[1]
        elif self.limits_refused:
            level, text = WARN, 'connected on %s, arm locked (LIMITS_NOT_CONFIRMED in firmware)' % self.link.port
        else:
            level, text = OK, 'connected on %s' % self.link.port
        s.level = level_to_bytes(level)
        s.message = text
        values = {
            'connected': str(self.link.connected).lower(),
            'port': self.link.port,
            'board': self.link.board_name,
            'telemetry_hz': '%.1f' % (len(self.telemetry_times) / 2.0),
            'arm_state': self.arm_state or 'unknown',
            'servos_enabled': str(bool(self.armed and self.attached)).lower(),
            'limits_confirmed': 'false' if self.limits_refused else 'unknown',
            'refused_commands': str(self.nack_count),
            'overcurrent_stops': str(self.ovl_count),
        }
        s.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        self.pub_status.publish(s)

    def destroy_node(self):
        if self.link.connected and self.armed:
            self._send(P.cmd_hold)          # leave the arm holding, not limp
        self.link.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MechanismBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
