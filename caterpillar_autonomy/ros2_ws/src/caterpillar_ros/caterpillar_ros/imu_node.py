"""imu_node: the BNO055 (port `imu`). Publishes /imu/raw (caterpillar_interfaces/ImuRaw, the exact stack sample, lossless) and /imu/data
(sensor_msgs/Imu, for tools that expect the standard message).

Sample layout = autonomy.roslink.pack_imu: [t, qw, qx, qy, qz, gx, gy, gz, ax, ay, az, lx, ly, lz, cal, ts_us]. Missing values are NaN
in /imu/raw and zero in /imu/data (with covariance -1 on the orientation, which the standard defines as 'unknown').
"""
import math
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Header

from caterpillar_interfaces.msg import ImuRaw

from . import common

RELIABLE100 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=100)
IMU_N = 16


def covariance(axes_known, known, unknown):
    """3x3 diagonal, row-major (9 numbers): `known` variance on the axes the stream carries, `unknown` on the others."""
    v = [known if k else unknown for k in axes_known]
    return [v[0], 0.0, 0.0, 0.0, v[1], 0.0, 0.0, 0.0, v[2]]


def sample_to_data(vals, known, unknown):
    """One stack sample (16 floats, NaN = missing) -> the sensor_msgs/Imu values as a dict (pure; tested).
    The orientation is only reported when all four quaternion numbers are there; otherwise its covariance is -1 (unknown)."""
    q = vals[1:5]
    q_ok = all(math.isfinite(x) for x in q)
    fin = [0.0 if not math.isfinite(x) else x for x in vals[5:11]]
    return dict(
        qw=q[0] if q_ok else 1.0, qx=q[1] if q_ok else 0.0, qy=q[2] if q_ok else 0.0, qz=q[3] if q_ok else 0.0,
        orientation_covariance=covariance([True, True, True], known, unknown) if q_ok else [-1.0] + [0.0] * 8,
        gyro=fin[0:3], acc=fin[3:6],
        gyro_covariance=covariance([False, False, True], known, unknown),
        acc_covariance=covariance([True, True, False], known, unknown),
    )


class ImuNode(Node):
    def __init__(self):
        super().__init__("imu_node")
        self.source, stage, port = common.read_source_params(self, default_port=-1)
        self.cfg, _ov, lc = common.load_for(self.source, stage)
        self.port = port if port > 0 else int(lc["ports"]["imu"])
        rb = self.cfg["ros_bridge"]
        self.var_known = float(rb["imu_var_known"])
        self.var_unknown = float(rb["imu_var_unknown"])
        self.offset = 0.0
        self.pub_raw = self.create_publisher(ImuRaw, "/imu/raw", RELIABLE100)
        self.pub_data = self.create_publisher(Imu, "/imu/data", qos_profile_sensor_data)
        from autonomy.roslink import Endpoint
        from autonomy import auth
        self.ep = Endpoint(self.port, self._on_frame, bind=lc["bind"], token=auth.get_token(self.cfg.get("security")),
                           on_link=self._on_link, log=lambda m: self.get_logger().info(m))
        self.ep.start()
        self.get_logger().info(f"imu_node listening on port {self.ep.port}")

    def _on_link(self, up, hello):
        if up:
            self.offset = float(hello.get("epoch_offset", 0.0) or 0.0)

    def _on_frame(self, h, payload):
        if h.get("ch") != "imu":
            return
        for raw in h.get("s") or []:
            if raw is None or len(raw) != IMU_N:
                continue
            vals = [math.nan if v is None else float(v) for v in raw]
            vals[0] += self.offset
            self._publish(vals)

    def _publish(self, vals):
        stamp = common.stamp(vals[0])
        raw = ImuRaw(header=Header(frame_id="imu_link", stamp=stamp), sample=vals)
        self.pub_raw.publish(raw)
        d = sample_to_data(vals, self.var_known, self.var_unknown)
        msg = Imu()
        msg.header = Header(frame_id="imu_link", stamp=stamp)
        msg.orientation.w, msg.orientation.x = d["qw"], d["qx"]
        msg.orientation.y, msg.orientation.z = d["qy"], d["qz"]
        msg.orientation_covariance = d["orientation_covariance"]
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = d["gyro"]
        msg.angular_velocity_covariance = d["gyro_covariance"]
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = d["acc"]
        msg.linear_acceleration_covariance = d["acc_covariance"]
        self.pub_data.publish(msg)

    def destroy_node(self):
        self.ep.stop()
        return super().destroy_node()


def main(argv=None):
    rclpy.init(args=argv)
    node = ImuNode()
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
