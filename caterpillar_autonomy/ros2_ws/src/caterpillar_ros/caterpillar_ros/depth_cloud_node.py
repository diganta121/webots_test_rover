"""depth_cloud_node: deprojects the depth image (16UC1 millimetres) into a point cloud for the costmaps (STVL) and RViz.

Subscribes /camera/depth/image_rect_raw and /camera/depth/camera_info; publishes /depth/points (PointCloud2 x, y, z in camera_optical:
x right, y down, z forward). Parameters: stride (4, every n-th pixel in each direction, on top of the camera node's own stride),
/depth/obstacles is the same view for Nav2 in explorer mode: base_link, z = height above the ground the point stands on (DepthProcessor.above_ground),
so a slope is not a wall. max_range (5.0 m), min_range (0.15 m). Values come from the launch file, which reads them from robot.yaml's depth section.
"""
import sys

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Header

from . import common

OPTICAL = "camera_optical"
CLOUD_FIELDS = ["x", "y", "z"]


def deproject(depth_mm, fx, fy, cx, cy, stride, min_range, max_range):
    """uint16 millimetres (H, W) -> (N, 3) float32 camera_optical points. Invalid (0), NaN and out-of-range pixels are dropped."""
    mm = np.asarray(depth_mm)[::stride, ::stride].astype(np.float32)
    z = mm * 0.001
    v, u = np.nonzero(np.isfinite(z) & (z >= min_range) & (z <= max_range))
    zz = z[v, u]
    uu = (u * stride).astype(np.float32)
    vv = (v * stride).astype(np.float32)
    x = (uu - cx) * zz / fx
    y = (vv - cy) * zz / fy
    return np.stack([x, y, zz], axis=1).astype(np.float32)


class DepthCloudNode(Node):
    def __init__(self):
        super().__init__("depth_cloud_node")
        self.declare_parameter("source", "sim")
        self.declare_parameter("stage", -1)
        self.declare_parameter("port", -1)
        self.declare_parameter("stride", 0)          # 0 = automatic: about 160 columns
        self.declare_parameter("max_range", 5.0)
        self.declare_parameter("min_range", 0.15)
        self.stride = max(0, int(self.get_parameter("stride").value))
        self.max_range = float(self.get_parameter("max_range").value)
        self.min_range = float(self.get_parameter("min_range").value)
        self.intr = None                       # (fx, fy, cx, cy) from the latest depth camera_info
        self.pub = self.create_publisher(PointCloud2, "/depth/points", qos_profile_sensor_data)
        cfg, _ov, _lc = common.load_for(str(self.get_parameter("source").value), int(self.get_parameter("stage").value))
        from autonomy.depth import DepthProcessor
        self.proc = DepthProcessor(cfg)
        self.pub_obst = self.create_publisher(PointCloud2, "/depth/obstacles", qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera/depth/camera_info", self._on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/depth/image_rect_raw", self._on_image, qos_profile_sensor_data)
        self.get_logger().info(f"depth_cloud_node: stride {self.stride}, range {self.min_range}..{self.max_range} m")

    def _on_info(self, m):
        self.intr = (float(m.k[0]), float(m.k[4]), float(m.k[2]), float(m.k[5]))

    def _on_image(self, m):
        if self.intr is None or m.encoding != "16UC1":
            return
        mm = np.frombuffer(bytes(m.data), "<u2").reshape(int(m.height), int(m.width))
        fx, fy, cx, cy = self.intr
        stride = self.stride or max(1, int(m.width) // 160)
        pts = deproject(mm, fx, fy, cx, cy, stride, self.min_range, self.max_range)
        self.pub.publish(common.make_cloud(Header(frame_id=OPTICAL, stamp=m.header.stamp), CLOUD_FIELDS, pts))
        if self.pub_obst.get_subscription_count() > 0:             # only the explorer's costmaps listen
            from autonomy.types import DepthFrame
            fr = DepthFrame(0.0, mm.astype(np.float32) * 0.001, fx, fy, cx, cy)
            self.pub_obst.publish(common.make_cloud(Header(frame_id="base_link", stamp=m.header.stamp), CLOUD_FIELDS, self.proc.above_ground(fr)))


def main(argv=None):
    rclpy.init(args=argv)
    node = DepthCloudNode()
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
