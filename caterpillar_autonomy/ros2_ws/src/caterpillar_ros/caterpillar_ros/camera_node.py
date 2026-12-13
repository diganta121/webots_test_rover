"""camera_node: the camera and the depth stream (port `camera`). Frames come from the hardware host as JPEG (colour) and zlib'd millimetres (depth).

Publishes:
  /camera/sim_detections   std_msgs/String  {"t", "d"} first, only when the frame carries detections (simulator / Webots)
  /camera/image_raw/compressed  sensor_msgs/CompressedImage (jpeg, payload unchanged, frame camera_optical)
  /camera/camera_info      CameraInfo (camera_optical; from the frame's intrinsics, else computed from camera.hfov_rad)
  /camera/factory_info     CameraInfo, ONLY when the frame carries intrinsics (the brain reads only this one as factory intrinsics)
  /camera/depth/image_rect_raw  sensor_msgs/Image 16UC1 millimetres (frame depth_optical) and /camera/depth/camera_info (depth_optical)
"""
import array
import json
import math
import sys

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Header, String

from . import common

RELIABLE2 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=2)
RELIABLE10 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
OPTICAL = "camera_optical"
DEPTH_OPTICAL = "depth_optical"


def hfov_intrinsics(width, height, hfov_rad):
    """Pinhole intrinsics from the horizontal field of view (the same formula as vision.CameraModel.from_fov)."""
    f = (width / 2.0) / math.tan(hfov_rad / 2.0)
    return float(width), float(height), f, f, width / 2.0, height / 2.0


def camera_info(stamp, w, h, fx, fy, cx, cy, frame=OPTICAL):
    """CameraInfo with K and P filled, no distortion (the stack undistorts itself, from its own calibration)."""
    msg = CameraInfo()
    msg.header = Header(frame_id=frame, stamp=stamp)
    msg.width, msg.height = int(w), int(h)
    msg.distortion_model = "plumb_bob"
    msg.d = [0.0] * 5
    msg.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    msg.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return msg


def depth_mm(depth_m):
    """Metres (float32, 0 = invalid) -> uint16 millimetres, the wire form of the depth image."""
    mm = np.where(np.isfinite(depth_m) & (depth_m > 0), np.rint(np.asarray(depth_m, np.float64) * 1000.0), 0.0)
    return np.clip(mm, 0, 65535).astype("<u2")


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera_node")
        self.source, stage, port = common.read_source_params(self, default_port=-1)
        self.cfg, _ov, lc = common.load_for(self.source, stage)
        self.port = port if port > 0 else int(lc["ports"]["camera"])
        self.hfov = float(self.cfg["camera"]["hfov_rad"])
        self.offset = 0.0
        self.pub_det = self.create_publisher(String, "/camera/sim_detections", RELIABLE10)
        self.pub_img = self.create_publisher(CompressedImage, "/camera/image_raw/compressed", RELIABLE2)
        self.pub_info = self.create_publisher(CameraInfo, "/camera/camera_info", RELIABLE10)
        self.pub_factory = self.create_publisher(CameraInfo, "/camera/factory_info", RELIABLE10)
        self.pub_depth = self.create_publisher(Image, "/camera/depth/image_rect_raw", RELIABLE2)
        self.pub_depth_info = self.create_publisher(CameraInfo, "/camera/depth/camera_info", RELIABLE10)
        from autonomy.roslink import Endpoint
        from autonomy import auth
        self.ep = Endpoint(self.port, self._on_frame, bind=lc["bind"], token=auth.get_token(self.cfg.get("security")),
                           on_link=self._on_link, log=lambda m: self.get_logger().info(m))
        self.ep.start()
        self.get_logger().info(f"camera_node listening on port {self.ep.port}")

    def _on_link(self, up, hello):
        if up:
            self.offset = float(hello.get("epoch_offset", 0.0) or 0.0)

    def _on_frame(self, h, payload):
        if h.get("ch") == "image":
            self._on_image(h, payload)
        elif h.get("ch") == "depth":
            self._on_depth(h, payload)

    def _on_image(self, h, payload):
        t = float(h["t"]) + self.offset
        stamp = common.stamp(t)
        if h.get("detect") is not None:
            self.pub_det.publish(String(data=json.dumps({"t": t, "d": h["detect"]}, allow_nan=False)))
        img = CompressedImage()
        img.header = Header(frame_id=OPTICAL, stamp=stamp)
        img.format = "jpeg"
        img.data = array.array("B", payload)
        self.pub_img.publish(img)
        w, hgt = int(h["w"]), int(h["h"])
        intr = h.get("intr")
        if intr:
            w, hgt, fx, fy, cx, cy = (float(x) for x in intr)
            factory = camera_info(stamp, w, hgt, fx, fy, cx, cy)
            self.pub_factory.publish(factory)
        else:
            w, hgt, fx, fy, cx, cy = hfov_intrinsics(w, hgt, self.hfov)
        self.pub_info.publish(camera_info(stamp, w, hgt, fx, fy, cx, cy))

    def _on_depth(self, h, payload):
        from autonomy.roslink import unpack_depth
        d, _gray = unpack_depth(h, payload)          # the VIO gray image is not forwarded yet
        stamp = common.stamp(float(d.t) + self.offset)
        mm = depth_mm(d.depth)
        msg = Image()
        msg.header = Header(frame_id=DEPTH_OPTICAL, stamp=stamp)
        msg.height, msg.width = int(mm.shape[0]), int(mm.shape[1])
        msg.encoding = "16UC1"
        msg.is_bigendian = 0
        msg.step = 2 * msg.width
        msg.data = array.array("B", mm.tobytes())
        self.pub_depth.publish(msg)
        self.pub_depth_info.publish(camera_info(stamp, msg.width, msg.height, d.fx, d.fy, d.cx, d.cy, DEPTH_OPTICAL))

    def destroy_node(self):
        self.ep.stop()
        return super().destroy_node()


def main(argv=None):
    rclpy.init(args=argv)
    node = CameraNode()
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
