#!/usr/bin/env python3
"""drive_bridge: ROS 2 node for ESP32 #1 (motors, encoders, RC receiver).

  subscribes  /cmd_vel            geometry_msgs/Twist       (from cmd_vel_mux)
              /estop              std_msgs/Bool             (latched; True = stop and hold)
  publishes   /odom               nav_msgs/Odometry         (+ odom -> base_link TF)
              /drive/encoders     std_msgs/Int32MultiArray  [FL, FR, RL, RR] ticks
              /drive/rc           std_msgs/Int32MultiArray  [ch5, left, right]
              /drive/status       diagnostic_msgs/DiagnosticStatus
  service     /drive/zero_encoders  std_srvs/Trigger

The ESP32 stops its motors if no DRIVE line arrives for 300 ms, so this node sends one at
`drive_rate_hz` all the time (zeros when there is no fresh command or the E-stop is on).

The board counts since power-up and cannot be zeroed, so `/drive/encoders` is the board's count minus
the count seen when this node connected (or when /drive/zero_encoders was last called). Odometry
integrates the raw counts and is not affected by zeroing.
"""
import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Int32MultiArray
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from rover_control import protocol as P
from rover_control.logic import ERROR, OK, WARN, level_to_bytes
from rover_control.serial_link import CONNECTED, DISCONNECTED, SerialLink

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class DriveBridge(Node):
    def __init__(self):
        super().__init__('drive_bridge')
        dp = self.declare_parameter
        dp('port', 'auto')                 # 'auto' = find the board that answers ESP32_ROVER
        dp('baud', 115200)
        dp('cmd_vel_topic', '/cmd_vel')
        dp('estop_topic', '/estop')
        dp('odom_topic', '/odom')
        dp('odom_frame', 'odom')
        dp('base_frame', 'base_link')
        dp('publish_tf', True)             # set False if an EKF owns odom -> base_link
        dp('wheel_diameter', 0.175)        # m
        dp('track_width', 0.66)            # m
        dp('motor_cpr', 7.0)
        dp('gear_ratio', 100.0)
        dp('ticks_per_meter', 0.0)         # 0 = compute from the three values above
        dp('encoder_signs', [1, 1, 1, 1])  # per wheel FL, FR, RL, RR (-1 if it counts backwards)
        dp('max_wheel_speed', 0.42)        # m/s that maps to 255 PWM before max_pwm
        dp('max_pwm', 120)
        dp('min_pwm', 80)
        dp('cmd_timeout', 0.5)             # s without /cmd_vel -> zeros
        dp('drive_rate_hz', 20.0)
        dp('invert_left', False)
        dp('invert_right', False)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        tpm = float(g('ticks_per_meter'))
        if tpm <= 0.0:
            tpm = P.ticks_per_meter(float(g('motor_cpr')), float(g('gear_ratio')), float(g('wheel_diameter')))
        signs = [int(s) for s in g('encoder_signs')]
        if len(signs) != 4:
            raise ValueError('encoder_signs needs 4 entries (FL, FR, RL, RR)')
        self.odom = P.DiffDriveOdom(tpm, float(g('track_width')), signs)

        self.track_width = float(g('track_width'))
        self.max_wheel_speed = float(g('max_wheel_speed'))
        self.max_pwm = int(g('max_pwm'))
        self.min_pwm = int(g('min_pwm'))
        self.cmd_timeout = float(g('cmd_timeout'))
        self.invert_left = bool(g('invert_left'))
        self.invert_right = bool(g('invert_right'))
        self.odom_frame = str(g('odom_frame'))
        self.base_frame = str(g('base_frame'))

        self.link = SerialLink(str(g('port')), int(g('baud')), ident=P.DRIVE_IDENT)
        self.link.start()

        self.pub_odom = self.create_publisher(Odometry, str(g('odom_topic')), 20)
        self.pub_enc = self.create_publisher(Int32MultiArray, '/drive/encoders', 20)
        self.pub_rc = self.create_publisher(Int32MultiArray, '/drive/rc', 10)
        self.pub_status = self.create_publisher(DiagnosticStatus, '/drive/status', 10)
        self.tf = TransformBroadcaster(self) if g('publish_tf') else None

        self.create_subscription(Twist, str(g('cmd_vel_topic')), self._on_cmd, 10)
        self.create_subscription(Bool, str(g('estop_topic')), self._on_estop, LATCHED)
        self.create_service(Trigger, '/drive/zero_encoders', self._on_zero)

        self.target = (0.0, 0.0)
        self.last_cmd = 0.0
        self.estop = False
        self.seq = 0
        self.enc_times = []
        self.rc = None
        self.applied = None
        self.board_errors = 0
        self.last_error = ''
        self.last_enc = 0.0
        self.raw_counts = None             # latest raw ENC counts (FL, FR, RL, RR)
        self.enc_offset = None             # counts subtracted for /drive/encoders; None = take the next sample

        self.create_timer(0.01, self._drain)
        self.create_timer(1.0 / float(g('drive_rate_hz')), self._drive)
        self.create_timer(0.5, self._publish_status)
        self.get_logger().info('drive_bridge up (port=%s)' % g('port'))

    # ---------------------------------------------------------- inputs

    def _on_cmd(self, msg):
        self.target = (float(msg.linear.x), float(msg.angular.z))
        self.last_cmd = time.monotonic()

    def _on_estop(self, msg):
        if msg.data != self.estop:
            self.get_logger().warn('E-STOP %s' % ('ENGAGED' if msg.data else 'released'))
        self.estop = bool(msg.data)
        if self.estop:
            self._next_seq_send(P.cmd_stop)

    def _on_zero(self, _request, response):
        if not self.link.connected or self.raw_counts is None:
            response.success = False
            response.message = 'ESP32 #1 not connected (no encoder data yet)'
            return response
        self.enc_offset = list(self.raw_counts)
        response.success = True
        response.message = 'encoder display zeroed (the board itself keeps counting)'
        return response

    # ---------------------------------------------------------- outputs to the board

    def _next_seq_send(self, builder, *args):
        self.seq = (self.seq + 1) & 0x7FFFFFFF
        return self.link.send(builder(self.seq, *args))

    def _drive(self):
        if self.estop:
            self._next_seq_send(P.cmd_stop)
            return
        lin, ang = self.target
        if time.monotonic() - self.last_cmd > self.cmd_timeout:
            lin, ang = 0.0, 0.0
        left, right = P.twist_to_pwm(lin, ang, self.track_width, self.max_wheel_speed,
                                     self.max_pwm, self.min_pwm)
        if self.invert_left:
            left = -left
        if self.invert_right:
            right = -right
        self._next_seq_send(P.cmd_drive, left, right)

    # ---------------------------------------------------------- lines from the board

    def _drain(self):
        while not self.link.rx.empty():
            stamp, line = self.link.rx.get_nowait()
            if line == CONNECTED:
                self.get_logger().info('ESP32 #1 connected on %s (%s)' % (self.link.port, self.link.board_name))
                self.odom.reset_reference()
                self.enc_offset = None
                self.raw_counts = None
                self.last_error = ''
                self.link.send('CAPS?')
            elif line == DISCONNECTED:
                self.get_logger().warn('ESP32 #1 disconnected: %s' % self.link.last_error)
                self.enc_times.clear()
                self.rc = None
                self.applied = None
            elif line.startswith('ENC,'):
                parsed = P.parse_enc(line)
                if parsed:
                    self._on_enc(stamp, *parsed)
            elif line.startswith('RC,'):
                parsed = P.parse_rc(line)
                if parsed:
                    self.rc = parsed
                    self.pub_rc.publish(Int32MultiArray(data=list(parsed)))
            elif line.startswith('ACK,DRIVE,'):
                parsed = P.parse_drive_ack(line)
                if parsed:
                    self.applied = parsed[1:3]
            elif line.startswith('CAPS,'):
                caps = P.parse_caps(line) or {}
                if caps.get('enc') == '0':
                    self.last_error = 'encoders failed to start on the board (ENC_INIT)'
                    self.get_logger().error('ESP32 #1: %s' % self.last_error)
            elif line.startswith('ERR,'):
                self.board_errors += 1
                self.last_error = P.parse_err(line) or line
                self.get_logger().warn('ESP32 #1 reports %s' % line, throttle_duration_sec=2.0)

    def _on_enc(self, stamp, ts_ms, counts):
        self.last_enc = stamp
        self.enc_times.append(stamp)
        self.enc_times = [t for t in self.enc_times if stamp - t <= 2.0]
        self.raw_counts = list(counts)
        if self.enc_offset is None:
            self.enc_offset = list(counts)
        self.pub_enc.publish(Int32MultiArray(data=[counts[i] - self.enc_offset[i] for i in range(4)]))
        if not self.odom.update(ts_ms, counts):
            return

        now = self.get_clock().now().to_msg()
        qz = math.sin(0.5 * self.odom.yaw)
        qw = math.cos(0.5 * self.odom.yaw)

        if self.tf is not None:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.odom.x
            t.transform.translation.y = self.odom.y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf.sendTransform(t)

        o = Odometry()
        o.header.stamp = now
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = self.odom.x
        o.pose.pose.position.y = self.odom.y
        o.pose.pose.orientation.z = qz
        o.pose.pose.orientation.w = qw
        o.twist.twist.linear.x = self.odom.vx
        o.twist.twist.angular.z = self.odom.wz
        for i, var in ((0, 0.02), (7, 0.02), (14, 1e6), (21, 1e6), (28, 1e6), (35, 0.05)):
            o.pose.covariance[i] = var
            o.twist.covariance[i] = var
        self.pub_odom.publish(o)

    # ---------------------------------------------------------- status

    def _publish_status(self):
        now = time.monotonic()
        s = DiagnosticStatus()
        s.name = 'ESP32 #1 Drive'
        s.hardware_id = self.link.port or 'unconnected'
        enc_age = now - self.last_enc if self.last_enc else None
        if not self.link.connected:
            level, text = ERROR, 'not connected: %s' % (self.link.last_error or 'searching')
        elif enc_age is None or enc_age > 1.0:
            level, text = WARN, 'connected but no encoder data' + (
                ' (board reported %s)' % self.last_error if self.last_error else '')
        else:
            level, text = OK, 'connected on %s' % self.link.port
        s.level = level_to_bytes(level)
        s.message = text
        rc_valid = bool(self.rc and self.rc[0] > 0)
        values = {
            'connected': str(self.link.connected).lower(),
            'port': self.link.port,
            'board': self.link.board_name,
            'encoder_hz': '%.1f' % (len(self.enc_times) / 2.0),
            'rc_receiver': 'yes' if rc_valid else 'no',
            'rc_override': 'yes' if (self.rc and self.rc[0] > 1500) else 'no',
            'applied_pwm': '%d,%d' % self.applied if self.applied else '',
            'estop': str(self.estop).lower(),
            'board_errors': str(self.board_errors),
            'last_board_error': self.last_error,
        }
        s.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        self.pub_status.publish(s)

    def destroy_node(self):
        self.link.send('STOP,0')
        self.link.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DriveBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
