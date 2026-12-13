"""lidar_node: the 2D LiDAR (port `lidar`). Publishes /scan_points (PointCloud2, robot frame) and /scan (LaserScan, laser frame).

Point cloud fields: x, y, z (= 0), frac (position in the revolution, NaN when unknown), t_rel (first point time minus last point time,
NaN when unknown). Stamps: the scan's time (its last point) + the host's epoch offset.
"""
import dataclasses
import math
import sys

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Header

from . import common
from .nav2_terrain import mask_blind_sectors

RELIABLE5 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=5)
SCAN_FIELDS = ["x", "y", "z", "frac", "t_rel"]
RANGE_MIN_M = 0.05           # LaserScan range_min (the points closer than this are not in /scan)
SCAN_TIME_S = 0.1


def laser_scan_arrays(xy, lidar_cfg, bins, range_max):
    """Robot-frame points -> per-bin nearest range in the LASER frame (p_l = R(-yaw) (p - mount)). Returns the ranges (bins,) with inf where
    empty. Points outside [RANGE_MIN_M, range_max] are dropped. Bin i is centred on -pi + i * (2 pi / bins)."""
    yaw = math.radians(float(lidar_cfg["yaw_deg"]))
    mount = np.array([float(lidar_cfg["x_m"]), float(lidar_cfg["y_m"])])
    c, s = math.cos(-yaw), math.sin(-yaw)
    p = (np.asarray(xy, float).reshape(-1, 2) - mount) @ np.array([[c, -s], [s, c]]).T
    r = np.hypot(p[:, 0], p[:, 1])
    ok = np.isfinite(r) & (r >= RANGE_MIN_M) & (r <= range_max)
    inc = 2.0 * math.pi / bins
    ang = np.arctan2(p[:, 1], p[:, 0])
    idx = np.rint((ang + math.pi) / inc).astype(int) % bins
    ranges = np.full(bins, np.inf)
    np.minimum.at(ranges, idx[ok], r[ok])
    return mask_blind_sectors(ranges, lidar_cfg.get("blind_sectors_deg") or [])


def scan_cloud_arrays(scan):
    """LidarScan -> (N, 5) float32 rows of SCAN_FIELDS."""
    xy = np.asarray(scan.xy, np.float32).reshape(-1, 2)
    n = xy.shape[0]
    out = np.full((n, 5), np.nan, np.float32)
    out[:, 0:2] = xy
    out[:, 2] = 0.0
    if scan.frac is not None and len(scan.frac) == n:
        out[:, 3] = np.asarray(scan.frac, np.float32)
    if scan.t0 is not None:
        out[:, 4] = float(scan.t0) - float(scan.t)
    return out


class LidarNode(Node):
    def __init__(self):
        super().__init__("lidar_node")
        self.source, stage, port = common.read_source_params(self, default_port=-1)
        self.cfg, _ov, lc = common.load_for(self.source, stage)
        self.port = port if port > 0 else int(lc["ports"]["lidar"])
        self.lidar_cfg = self.cfg["lidar"]
        self.bins = int(self.cfg["ros_bridge"]["scan_bins"])
        self.range_max = float(self.lidar_cfg["max_range_m"])
        self.offset = 0.0
        self.pub_points = self.create_publisher(PointCloud2, "/scan_points", RELIABLE5)
        self.pub_scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        from autonomy.roslink import Endpoint
        from autonomy import auth
        self.ep = Endpoint(self.port, self._on_frame, bind=lc["bind"], token=auth.get_token(self.cfg.get("security")),
                           on_link=self._on_link, log=lambda m: self.get_logger().info(m))
        self.ep.start()
        self.get_logger().info(f"lidar_node listening on port {self.ep.port}")

    def _on_link(self, up, hello):
        if up:
            self.offset = float(hello.get("epoch_offset", 0.0) or 0.0)

    def _on_frame(self, h, payload):
        if h.get("ch") != "scan":
            return
        from autonomy.roslink import unpack_scan
        scan = unpack_scan(h, payload)
        t = scan.t + self.offset
        scan = dataclasses.replace(scan, t=t, t0=None if scan.t0 is None else scan.t0 + self.offset)
        self._publish_points(scan, t)
        self._publish_laser(scan, t)

    def _publish_points(self, scan, t):
        hdr = Header(frame_id="base_link", stamp=common.stamp(t))
        self.pub_points.publish(common.make_cloud(hdr, SCAN_FIELDS, scan_cloud_arrays(scan)))

    def _publish_laser(self, scan, t):
        bins = self.bins
        inc = 2.0 * math.pi / bins
        msg = LaserScan()
        msg.header = Header(frame_id="laser", stamp=common.stamp(t))
        msg.angle_min = -math.pi
        msg.angle_max = -math.pi + inc * (bins - 1)
        msg.angle_increment = inc
        msg.time_increment = 0.0
        msg.scan_time = SCAN_TIME_S
        msg.range_min = RANGE_MIN_M
        msg.range_max = self.range_max
        msg.ranges = [float(r) for r in laser_scan_arrays(scan.xy, self.lidar_cfg, bins, self.range_max)]
        self.pub_scan.publish(msg)

    def destroy_node(self):
        self.ep.stop()
        return super().destroy_node()


def main(argv=None):
    rclpy.init(args=argv)
    node = LidarNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
