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
        self._diag_t = None                                             # rover time of the last diagnostics / status text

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
        out += self._status(h, st, stamp)
        return out

    def _status(self, h, st, stamp):
        """/diagnostics and the status text marker, at most diagnostics_hz (the state channel runs at telemetry.state_hz)."""
        t = float(h.get("t") or 0.0)
        if self._diag_t is not None and 0.0 <= t - self._diag_t < 1.0 / max(float(self.rc["diagnostics_hz"]), 0.01):
            return []
        self._diag_t = t
        out = [Output("/diagnostics", "diagnostic_msgs/DiagnosticArray", cv.state_to_diagnostics(st, stamp, self.rc), "topic")]
        text = cv.state_to_status_text(st, stamp, self.rc)
        if text is not None:
            out.append(Output(self.topic("status_text"), "visualization_msgs/Marker", text, "topic"))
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

    def _on_stvl(self, h, payload):
        return [Output(self.topic("stvl"), "sensor_msgs/PointCloud2", cv.stvl_to_pointcloud2(h, payload, self.stamp(h.get("t")), self.rc), "topic")]

    def _on_terrain(self, h, payload):
        return [Output(self.topic("terrain_mesh"), "visualization_msgs/Marker", cv.terrain_to_marker(h, payload, self.stamp(h.get("t")), self.rc), "topic")]

    def _on_obstacles(self, h, _):
        return [Output(self.topic("obstacles"), "visualization_msgs/MarkerArray", cv.obstacles_to_markers(h, self.stamp(h.get("t")), self.rc), "topic")]

    def _on_path(self, h, _):
        return [Output(self.topic("path"), "nav_msgs/Path", cv.path_to_nav_path(h, self.stamp(h.get("t")), self.rc), "topic")]

    def _on_depth(self, h, payload):
        img, info = cv.depth_to_image(h, payload, self.stamp(h.get("t")), self.hello, self.rc)
        out = [Output(self.topic("depth/image"), "sensor_msgs/Image", img, "topic")]
        if info is not None:
            out.append(Output(self.topic("depth/camera_info"), "sensor_msgs/CameraInfo", info, "topic"))
        return out
