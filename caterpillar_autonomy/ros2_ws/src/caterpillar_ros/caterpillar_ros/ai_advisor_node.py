"""ai_advisor_node (optional, laptop): asks a vision-language model about the newest camera frame and publishes the answers on /ai/hint.

It reuses the stack's own advisor (autonomy/ai/advisor.py, the same logic as ground_station/advisor.py): the frame goes in with its
capture time, the answer comes back with that time, and the brain (core.ai_inject) judges its age in ROS time. Advisory only: the
safety supervisor does not read it. The brain accepts hints only when its ai.backend is `ground_station`.

If the model backend is not available the node logs it once and idles (it never raises into ROS).
Model: parameter `model` (a backend spec such as ollama:qwen2.5vl:3b), default ai.ground_station.backend of robot.yaml.
"""
import json
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from . import common

RELIABLE2 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=2)
RELIABLE5 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=5)


def hint_dict(a):
    """One answer (autonomy.ai.advisor.Advice) -> the message core.ai_inject reads (the same keys ground_station/advisor.py sends)."""
    return dict(cmd="hint", task=a.task, img_t=float(a.t), seen=bool(a.seen), conf=float(a.conf), ms=float(a.ms),
                bearing_deg=None if a.bearing is None else float(np.degrees(a.bearing)), free=a.free, near=a.near,
                obstacle=a.obstacle, text=a.text)


class AdvisorNode(Node):
    def __init__(self):
        super().__init__("ai_advisor_node")
        self.declare_parameter("source", "sim")
        self.declare_parameter("stage", -1)
        self.declare_parameter("poll_s", 0.2)
        self.declare_parameter("model", "")
        self.poll_s = float(self.get_parameter("poll_s").value)
        self.cfg, _ov, _lc = common.load_for(str(self.get_parameter("source").value), int(self.get_parameter("stage").value))
        self.adv = None
        self.latest = None              # (t, img) of the newest camera frame
        self.pub = self.create_publisher(String, "/ai/hint", RELIABLE5)
        self.create_subscription(CompressedImage, "/camera/image_raw/compressed", self._on_image, RELIABLE2)
        self.create_timer(self.poll_s, self._tick)
        self._build()

    def _build(self):
        from autonomy.ai.advisor import VlmAdvisor
        from autonomy.ai.backends import make_backend
        ai = self.cfg["ai"]
        gs = dict(ai.get("ground_station") or {})
        spec = str(self.get_parameter("model").value) or str(gs.pop("backend", "ollama:qwen2.5vl:3b"))
        try:
            conf = dict(ai, **gs)
            if spec.startswith("ollama:"):               # the server may run on the Windows host / another computer: look for it
                from autonomy.ai.discovery import find_ollama
                url, why = find_ollama(conf, spec.split(":", 1)[1])
                self.get_logger().info(f"advisor: {why}")
                if url:
                    conf["url"] = url
            be = make_backend(spec, conf)
            self.adv = VlmAdvisor(dict(ai, backend="ai_advisor_node"), float(self.cfg["camera"]["hfov_rad"]),
                                  log=lambda text, *a, **k: self.get_logger().info(str(text)), backend=be)
            self.get_logger().info(f"advisor model: {be.describe() if hasattr(be, 'describe') else spec}")
        except Exception as e:                       # the advisor is optional: log once, idle
            self.get_logger().warn(f"advisor idle, model {spec!r} not available: {e!r}")

    def _on_image(self, m):
        import cv2
        img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            self.latest = (common.seconds(m.header.stamp), img)

    def _tick(self):
        if self.adv is None or self.latest is None:
            return
        from autonomy.ai.advisor import TASKS
        now = time.monotonic()
        t_img, img = self.latest
        for task in TASKS:
            if self.adv.due(task, now):
                self.adv.submit(task, img, t_img, now)
                break
        for a in self.adv.poll(now):
            if a.error:
                self.get_logger().warn(f"advisor error: {a.error}", throttle_duration_sec=10.0)
                continue
            self.pub.publish(String(data=json.dumps(hint_dict(a), allow_nan=False)))

    def destroy_node(self):
        if self.adv is not None:
            self.adv.close()
        return super().destroy_node()


def main(argv=None):
    rclpy.init(args=argv)
    node = AdvisorNode()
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
