#!/usr/bin/env python3
"""Republish an external CompressedImage topic at a lower rate. Run ON THE JETSON, next to a camera driver that has its own ROS node
(for example the RealSense ROS driver). Adapted from ROS_LAB waypoint_mission/tools/image_throttle.py (owner's repo).

    python3 -m ros.image_throttle --src /camera/camera/color/image_raw/compressed

You do NOT need this when the wrapper node runs: it already publishes a throttled, JPEG-compressed camera view itself
(`/caterpillar/camera/compressed`, rate `ros.camera_hz`). Use this only to forward a driver's own topic to the GUI under the
bandwidth cap (4,000 Kbps average, rules). Why throttle: a full-rate stream overflows the laptop's default socket buffer over Wi-Fi
and starves the other topics on the same DDS socket.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import rclpy  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402

from ros import messages as M  # noqa: E402
from ros.rosutil import apply_domain_id  # noqa: E402


def main(argv=None):
    cfg = M.load_ros_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", required=True, help="the driver's CompressedImage topic")
    ap.add_argument("--dst", default=M.topic(cfg["namespace"], M.TOPIC_CAMERA))
    ap.add_argument("--hz", type=float, default=float(cfg["camera_hz"]))
    args = ap.parse_args(argv)
    apply_domain_id(cfg)
    rclpy.init()
    node = rclpy.create_node("caterpillar_image_throttle")
    pub = node.create_publisher(CompressedImage, args.dst, qos_profile_sensor_data)
    gate = M.RateGate(args.hz)

    def cb(msg):
        if gate.allow(time.monotonic()):
            pub.publish(msg)

    node.create_subscription(CompressedImage, args.src, cb, qos_profile_sensor_data)
    node.get_logger().info(f"{args.src} -> {args.dst} at <= {args.hz} Hz")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
