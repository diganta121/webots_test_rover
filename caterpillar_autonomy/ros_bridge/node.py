"""ROS 2 node: publishes what ros_bridge.bridge.Bridge converts from the telemetry stream, and offers /<prefix>/estop (std_srvs/Trigger).

Needs rclpy (ROS 2 Humble on Ubuntu 22.04, e.g. WSL2): `ros2 run`-less start from the repo,
    source /opt/ros/humble/setup.bash
    cd caterpillar_autonomy && python3 -m ros_bridge.node --ros-args -p host:=<rover host> -p port:=8770
There is NO cmd_vel: manual driving stays on the RC transmitter (TELEMETRY.md). rclpy is imported only here, inside main().
"""
import array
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


def _is_float_field(cur):
    """True when the message field currently holds a float / a float array (rclpy: float64 and float32 fields)."""
    if isinstance(cur, float):
        return True
    if isinstance(cur, array.array):
        return cur.typecode in "fd"
    return getattr(getattr(cur, "dtype", None), "kind", None) == "f"


def coerce(cur, v):
    """rclpy's setters reject an int for a float field (and ints inside a float array: `orientation_covariance=[k, 0, 0, ...]` raised
    AssertionError on the first IMU message). `cur` is the field's current value (it tells the type), `v` the new one.
    A ROS `byte` field (DiagnosticStatus.level) holds a length-1 bytes object in rclpy: an int becomes that."""
    if isinstance(cur, bytes) and isinstance(v, int) and not isinstance(v, bool) and 0 <= v < 256:
        return bytes([v])
    if isinstance(v, bool) or not _is_float_field(cur):
        return v
    if isinstance(v, (list, tuple)):
        return [float(x) for x in v]
    if isinstance(v, int):
        return float(v)
    return v


def fill(msg, d, elem=None):
    """Copy a dict (as built by ros_bridge.convert) into a ROS message object, recursively. A list of dicts needs the class of its items
    (rclpy lists do not know it): `elem` maps the field name to that class (`ELEMENT_FIELDS` in main()); TFMessage.transforms is built by the node."""
    for k, v in d.items():
        if isinstance(v, dict):
            fill(getattr(msg, k), v, elem)
        elif isinstance(v, (list, tuple)) and v and isinstance(v[0], dict):
            cls = (elem or {})[k]
            setattr(msg, k, [fill(cls(), item, elem) for item in v])
        else:
            setattr(msg, k, coerce(getattr(msg, k), v))
    return msg


def main(argv=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from geometry_msgs.msg import Point, PoseStamped, TransformStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, LaserScan, PointCloud2, PointField
    from std_msgs.msg import ColorRGBA
    from visualization_msgs.msg import Marker, MarkerArray
    from std_srvs.srv import Trigger
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    types = {"nav_msgs/Odometry": Odometry, "nav_msgs/OccupancyGrid": OccupancyGrid, "sensor_msgs/Imu": Imu, "sensor_msgs/LaserScan": LaserScan,
             "sensor_msgs/CameraInfo": CameraInfo, "sensor_msgs/CompressedImage": CompressedImage, "sensor_msgs/Image": Image,
             "sensor_msgs/PointCloud2": PointCloud2, "nav_msgs/Path": Path, "visualization_msgs/Marker": Marker,
             "visualization_msgs/MarkerArray": MarkerArray, "diagnostic_msgs/DiagnosticArray": DiagnosticArray}
    elem = {"fields": PointField, "poses": PoseStamped, "markers": Marker, "points": Point, "colors": ColorRGBA,
            "status": DiagnosticStatus, "values": KeyValue}                 # list-of-dict field name -> item class (fill)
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
                elif typ in ("nav_msgs/Path", "visualization_msgs/MarkerArray"):   # planned path, obstacles: reliable AND latched, they are only sent when
                    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)   # they change
                elif typ == "visualization_msgs/Marker":                 # terrain mesh, status text: reliable, volatile (the mesh is big; only the newest matters)
                    qos = QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE, reliability=ReliabilityPolicy.RELIABLE)
                elif typ.startswith("sensor_msgs"):                      # includes the stvl PointCloud2: best effort, volatile
                    qos = qos_profile_sensor_data
                else:
                    qos = 10
                self.pubs[topic] = self.create_publisher(types[typ], topic, qos)
            return self.pubs[topic]

        def on_message(self, h, payload):
            try:                                                  # an exception here would end the client thread = no data for ever
                self._publish(h, payload)
            except Exception as e:                                # noqa: BLE001
                self.bridge.errors += 1
                self.bridge.last_error = f"{h.get('ch')}: publish {type(e).__name__}: {e}"
            if self.bridge.errors and self.bridge.last_error:
                self.get_logger().warning(self.bridge.last_error, throttle_duration_sec=5.0)

        def _publish(self, h, payload):
            for o in self.bridge.handle(h, payload, self.client.hello):
                if o.kind == "topic":
                    self.pub(o.topic, o.type).publish(fill(types[o.type](), o.msg, elem))
                else:
                    tfs = [fill(TransformStamped(), t) for t in o.msg]
                    (self.static_tf if o.kind == "static_tf" else self.tf).sendTransform(tfs)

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
