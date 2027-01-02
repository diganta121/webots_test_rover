#!/usr/bin/env python3
"""hardware_monitor: tells you, in one place, which boards and sensors are connected.

It watches a list of topics (see config/rover.yaml). A device counts as connected while its
topic keeps delivering messages. The two ESP32 bridges report their own status (serial port
found, board answered, telemetry flowing), and this node passes that on.

  publishes   /hardware/status   diagnostic_msgs/DiagnosticArray   one entry per device, 2 Hz
              /hardware/ready    std_msgs/Bool                      True when every REQUIRED
                                                                    device is OK
"""
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Bool

from rover_control.logic import DEFAULT_WATCHES, Watch, level_to_bytes, level_to_int, summarize


class HardwareMonitor(Node):
    def __init__(self):
        super().__init__('hardware_monitor')
        names, topics, types, ages, required, kinds = (list(col) for col in zip(*DEFAULT_WATCHES))
        dp = self.declare_parameter
        dp('watch_names', names)
        dp('watch_topics', topics)
        dp('watch_types', types)
        dp('watch_max_age', [float(a) for a in ages])
        dp('watch_required', required)
        dp('watch_kinds', kinds)         # 'status' = a bridge's DiagnosticStatus, 'topic' = any topic
        dp('publish_hz', 2.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        columns = [g('watch_names'), g('watch_topics'), g('watch_types'),
                   g('watch_max_age'), g('watch_required'), g('watch_kinds')]
        if len({len(c) for c in columns}) != 1:
            raise ValueError('all watch_* parameters must have the same number of entries')

        self.watches = []
        for name, topic, type_name, max_age, req, kind in zip(*columns):
            watch = Watch(name, topic, max_age, req, kind)
            self.watches.append(watch)
            msg_type = get_message(type_name)
            # Sensors publish best-effort and bridges reliable; a best-effort subscriber hears both.
            # Plain topics only need to know a message arrived, so skip deserialising camera frames.
            self.create_subscription(msg_type, topic, self._make_callback(watch), qos_profile_sensor_data,
                                     raw=(kind != 'status'))

        self.pub = self.create_publisher(DiagnosticArray, '/hardware/status', 10)
        self.pub_ready = self.create_publisher(Bool, '/hardware/ready', 10)
        self.create_timer(1.0 / float(g('publish_hz')), self._publish)
        self.get_logger().info('watching %d devices' % len(self.watches))

    def _make_callback(self, watch):
        def callback(msg):
            if watch.kind == 'status':
                watch.on_message(time.monotonic(), level_to_int(msg.level), msg.message)
            else:
                watch.on_message(time.monotonic())
        return callback

    def _publish(self):
        now = time.monotonic()
        ready, rows = summarize(self.watches, now)
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        for row in rows:
            s = DiagnosticStatus()
            s.name = row['name']
            s.level = level_to_bytes(row['level'])
            s.message = row['message']
            s.hardware_id = row['topic']
            s.values = [
                KeyValue(key='required', value=str(row['required']).lower()),
                KeyValue(key='rate_hz', value='%.1f' % row['rate']),
                KeyValue(key='age_s', value='' if row['age'] is None else '%.2f' % row['age']),
            ]
            array.status.append(s)
        self.pub.publish(array)
        self.pub_ready.publish(Bool(data=ready))


def main(args=None):
    rclpy.init(args=args)
    node = HardwareMonitor()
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
