#!/usr/bin/env python3
"""cmd_vel_mux: decides who drives the rover and applies the software E-stop and speed limits.

  subscribes  /cmd_vel_teleop   geometry_msgs/Twist   from the GUI (or any teleop)
              /cmd_vel_nav      geometry_msgs/Twist   from Nav2 / autonomy
              /estop            std_msgs/Bool         latched, True = zero output
  publishes   /cmd_vel          geometry_msgs/Twist   to drive_bridge, at `rate_hz`, always
              /cmd_vel_source   std_msgs/String       estop | teleop | nav | idle

Priority: E-stop > teleop > navigation > zero. A source that stops publishing for longer than
its timeout is ignored, so a closed GUI or a crashed planner cannot leave the rover moving.
The output is published continuously (zeros when idle) so a missing /cmd_vel always means this
node is down. This is a software stop: the physical E-stop must still cut motor power.
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from rover_control.logic import MuxLogic

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class CmdVelMux(Node):
    def __init__(self):
        super().__init__('cmd_vel_mux')
        dp = self.declare_parameter
        dp('teleop_topic', '/cmd_vel_teleop')
        dp('nav_topic', '/cmd_vel_nav')
        dp('out_topic', '/cmd_vel')
        dp('estop_topic', '/estop')
        dp('teleop_timeout', 0.5)
        dp('nav_timeout', 0.5)
        dp('max_linear', 0.5)       # m/s
        dp('max_angular', 1.0)      # rad/s
        dp('rate_hz', 20.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.logic = MuxLogic(float(g('teleop_timeout')), float(g('nav_timeout')),
                              float(g('max_linear')), float(g('max_angular')))
        self.pub = self.create_publisher(Twist, str(g('out_topic')), 10)
        self.pub_source = self.create_publisher(String, '/cmd_vel_source', 10)
        self.create_subscription(Twist, str(g('teleop_topic')), self._on_teleop, 10)
        self.create_subscription(Twist, str(g('nav_topic')), self._on_nav, 10)
        self.create_subscription(Bool, str(g('estop_topic')), self._on_estop, LATCHED)
        self.create_timer(1.0 / float(g('rate_hz')), self._tick)
        self.last_source = None

    def _on_teleop(self, msg):
        self.logic.set_teleop(time.monotonic(), msg.linear.x, msg.angular.z)

    def _on_nav(self, msg):
        self.logic.set_nav(time.monotonic(), msg.linear.x, msg.angular.z)

    def _on_estop(self, msg):
        self.logic.set_estop(msg.data)

    def _tick(self):
        lin, ang, source = self.logic.output(time.monotonic())
        out = Twist()
        out.linear.x = lin
        out.angular.z = ang
        self.pub.publish(out)
        if source != self.last_source:
            self.last_source = source
            self.pub_source.publish(String(data=source))
            self.get_logger().info('command source: %s' % source)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelMux()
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
