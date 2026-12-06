"""Message router: one telemetry message in -> a list of Output(topic, type, msg, kind) out. Pure Python (no rclpy), shared by
node.py and the tests. `kind` is "topic", "tf" or "static_tf"; for tf kinds msg is a list of TransformStamped dicts."""
from collections import namedtuple

from . import convert as cv
from .defaults import RC_DEFAULTS

Output = namedtuple("Output", "topic type msg kind")


class Bridge:
    def __init__(self, rc=None, clock=None):
        self.rc = dict(RC_DEFAULTS, **(rc or {}))
        self.stamp = cv.Stamper(clock) if clock else cv.Stamper()
        self.hello = None
        self.errors = 0
        self.last_error = None

    def topic(self, name):
        return f"/{self.rc['topic_prefix']}/{name}"

    def handle(self, h, payload, hello=None):
        """Convert one message. `hello` = the client's current hello (cfg may have been refreshed by a `cfg` message)."""
        if hello is not None:
            self.hello = hello
        ch = h.get("ch")
        try:
            fn = getattr(self, "_on_" + str(ch), None)
            return fn(h, payload) if fn else []
        except Exception as e:                                          # a bad message must not kill the bridge
            self.errors += 1
            self.last_error = f"{ch}: {type(e).__name__}: {e}"
            return []

    def _on_hello(self, h, _):
        self.hello = h
        return self.static()

    def _on_cfg(self, h, _):
        if self.hello is not None:
            self.hello = dict(self.hello, cfg=h["cfg"], camera=h.get("camera", self.hello.get("camera")))
        return self.static() if self.hello is not None else []

    def static(self):
        tfs = cv.static_transforms(self.hello, self.stamp(self.hello.get("t", 0.0)), self.rc)
        return [Output("/tf_static", "tf2_msgs/TFMessage", tfs, "static_tf")]

    def _on_state(self, h, _):
        st = h.get("st") or {}
        stamp = self.stamp(h.get("t"))
        out = []
        odom = cv.state_to_odometry(st, stamp, self.rc)
        if odom is not None:
            out.append(Output(self.topic("odom"), "nav_msgs/Odometry", odom, "topic"))
            out.append(Output("/tf", "tf2_msgs/TFMessage", [cv.odometry_to_tf(odom)], "tf"))
        imu = cv.state_to_imu(st, stamp, self.rc)
        if imu is not None:
            out.append(Output(self.topic("imu"), "sensor_msgs/Imu", imu, "topic"))
        return out

    def _on_scan(self, h, payload):
        stamp = self.stamp(h.get("ts", h.get("t")))
        return [Output(self.topic("scan"), "sensor_msgs/LaserScan", cv.scan_to_laserscan(h, payload, stamp, self.hello, self.rc), "topic")]

    def _on_grid(self, h, payload):
        stamp = self.stamp(h.get("t"))
        return [Output(self.topic("map"), "nav_msgs/OccupancyGrid", cv.grid_to_occupancy(h, payload, stamp, self.hello, self.rc), "topic")]

    def _on_camera(self, h, payload):
        r = cv.camera_to_compressed(h, payload, self.stamp(h.get("ts", h.get("t"))), self.hello, self.rc)
        if r is None:
            return []
        img, info = r
        return [Output(self.topic("camera/image/compressed"), "sensor_msgs/CompressedImage", img, "topic"),
                Output(self.topic("camera/camera_info"), "sensor_msgs/CameraInfo", info, "topic")]

    def _on_depth(self, h, payload):
        img, info = cv.depth_to_image(h, payload, self.stamp(h.get("t")), self.hello, self.rc)
        out = [Output(self.topic("depth/image"), "sensor_msgs/Image", img, "topic")]
        if info is not None:
            out.append(Output(self.topic("depth/camera_info"), "sensor_msgs/CameraInfo", info, "topic"))
        return out
