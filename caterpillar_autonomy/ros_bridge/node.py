"""ROS 2 node: publishes what ros_bridge.bridge.Bridge converts from the telemetry stream, and offers /<prefix>/estop (std_srvs/Trigger).

Needs rclpy (ROS 2 Humble on Ubuntu 22.04, e.g. WSL2): `ros2 run`-less start from the repo,
    source /opt/ros/humble/setup.bash
    cd caterpillar_autonomy && python3 -m ros_bridge.node --ros-args -p host:=<rover host> -p port:=8770
There is NO cmd_vel: manual driving stays on the RC transmitter (TELEMETRY.md). rclpy is imported only here, inside main().
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ros_bridge.bridge import Bridge                  # noqa: E402
from ros_bridge.client import TelemetryClient         # noqa: E402
from ros_bridge.defaults import RC_DEFAULTS           # noqa: E402


def load_rc(path=None):
    """The ros_bridge section of config/robot.yaml (defaults for missing keys)."""
    import yaml
    path = path or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "robot.yaml")
    with open(path, encoding="utf-8") as f:
        return dict(RC_DEFAULTS, **((yaml.safe_load(f) or {}).get("ros_bridge") or {}))


def fill(msg, d):
    """Copy a dict (as built by ros_bridge.convert) into a ROS message object, recursively. Lists of dicts are not used except
    TFMessage.transforms, which node code builds itself."""
    for k, v in d.items():
        if isinstance(v, dict):
            fill(getattr(msg, k), v)
        else:
            setattr(msg, k, v)
    return msg


def main(argv=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, LaserScan
    from std_srvs.srv import Trigger
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    types = {"nav_msgs/Odometry": Odometry, "nav_msgs/OccupancyGrid": OccupancyGrid, "sensor_msgs/Imu": Imu, "sensor_msgs/LaserScan": LaserScan,
             "sensor_msgs/CameraInfo": CameraInfo, "sensor_msgs/CompressedImage": CompressedImage, "sensor_msgs/Image": Image}
    rc = load_rc()

    class BridgeNode(Node):
        def __init__(self):
            super().__init__("caterpillar_bridge")
            for k in ("host", "port", "topic_prefix"):
                self.declare_parameter(k, rc[k])
            rc.update({k: self.get_parameter(k).value for k in ("host", "port", "topic_prefix")})
            self.bridge = Bridge(rc)
            self.pubs = {}
            self.tf = TransformBroadcaster(self)
            self.static_tf = StaticTransformBroadcaster(self)
            self.client = TelemetryClient(rc["host"], rc["port"], self.on_message, rc["channels"], rc["reconnect_s"]).start()
            self.create_service(Trigger, f"/{rc['topic_prefix']}/estop", self.on_estop)
            self.get_logger().info(f"telemetry client -> {rc['host']}:{rc['port']}")

        def pub(self, topic, typ):
            if topic not in self.pubs:
                if typ == "nav_msgs/OccupancyGrid":                      # latched: a late RViz still gets the last map
                    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
                elif typ.startswith("sensor_msgs"):
                    qos = qos_profile_sensor_data
                else:
                    qos = 10
                self.pubs[topic] = self.create_publisher(types[typ], topic, qos)
            return self.pubs[topic]

        def on_message(self, h, payload):
            for o in self.bridge.handle(h, payload, self.client.hello):
                if o.kind == "topic":
                    self.pub(o.topic, o.type).publish(fill(types[o.type](), o.msg))
                else:
                    tfs = [fill(TransformStamped(), t) for t in o.msg]
                    (self.static_tf if o.kind == "static_tf" else self.tf).sendTransform(tfs)
            if self.bridge.errors and self.bridge.last_error:
                self.get_logger().warning(self.bridge.last_error, throttle_duration_sec=5.0)

        def on_estop(self, _req, res):
            try:
                self.client.estop()
                res.success, res.message = True, "e-stop sent to the rover"
            except ConnectionError as e:
                res.success, res.message = False, str(e)
            return res

    rclpy.init(args=argv)
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.client.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
