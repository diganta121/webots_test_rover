"""The only place that knows the QoS choices, shared by the wrapper node and the GUI so the two always match. Needs rclpy.

* Telemetry, world, camera: BEST_EFFORT, depth 1. Over Wi-Fi a late sample is worthless; reliable delivery would queue old ones.
* Command, ack: RELIABLE, depth 10. A command must arrive (the guard still decides if it is allowed).
* Heartbeat: BEST_EFFORT, depth 1. A lost one is replaced by the next; the guard only needs one inside `link_timeout_s`.
"""
import os

from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

BEST_EFFORT = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
RELIABLE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)

QOS = dict(telemetry=BEST_EFFORT, world=BEST_EFFORT, camera=BEST_EFFORT, heartbeat=BEST_EFFORT, command=RELIABLE, ack=RELIABLE)


def apply_domain_id(ros_cfg):
    """Set ROS_DOMAIN_ID from the config unless the user already exported one in this shell (the shell wins). Must run BEFORE
    rclpy.init(). Returns the id in use."""
    if "ROS_DOMAIN_ID" not in os.environ:
        os.environ["ROS_DOMAIN_ID"] = str(int(ros_cfg["domain_id"]))
    return os.environ["ROS_DOMAIN_ID"]
