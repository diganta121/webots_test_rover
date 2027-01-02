"""base_node: the rover's base (port `base`). Receives the state from the hardware host, publishes it, forwards drive commands back.

Publishes /clock (only when the host runs on the source clock, i.e. the simulators), /rover/state, /rover/gate, /joint_states.
Subscribes /drive_cmd and /rover/arm (confirm_home, clear_stop, halt as JSON; both from the brain) and offers the /rover/estop service. Stamps are the source clock + the host's epoch offset.
"""
import json
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool

from caterpillar_interfaces.msg import DriveCommand, GateStatus, RoverState

from . import common

RELIABLE10 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
RELIABLE1 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1)
WHEELS = ("front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint", "rear_right_wheel_joint")
# drawn pose of the 4-DOF arm (rad, CAD zero): folded up in front of the rover. NOT measured: no board reports the joint angles yet, display only
ARM_POSE = {"arm_yaw_joint": 1.571, "arm_shoulder_joint": 1.9, "arm_elbow_joint": 2.35, "arm_wrist_joint": 0.45}
EXTRA_KEYS = ("mech", "aux", "truth", "health")


def state_to_msg(s, t):
    """The host's state dict -> RoverState (pure data mapping; NaN for a missing IMU yaw, empty arrays for missing wheels)."""
    msg = RoverState()
    msg.header.stamp = common.stamp(t)
    msg.header.frame_id = "base_link"
    msg.seq = int(s.get("seq", 0)) & 0xFFFFFFFF
    msg.manual = bool(s.get("manual", False))
    msg.link_ok = bool(s.get("link_ok", False))
    msg.estop = bool(s.get("estop", False))
    msg.imu_ok = bool(s.get("imu_ok", False))
    msg.imu_yaw = common.nan_or(s.get("imu_yaw"))
    msg.wheels = [float(x) for x in (s.get("wheels") or [])]
    msg.wheel_pos = [float(x) for x in (s.get("wheel_pos") or [])]
    msg.extra_json = json.dumps({k: s.get(k) for k in EXTRA_KEYS}, default=str, allow_nan=False)
    return msg


def gate_to_msg(g, t):
    msg = GateStatus()
    msg.header.stamp = common.stamp(t)
    msg.header.frame_id = "base_link"
    msg.v = float(g.get("v", 0.0))
    msg.w = float(g.get("w", 0.0))
    msg.blocked = bool(g.get("blocked", False))
    msg.held = bool(g.get("held", False))
    msg.estop = bool(g.get("estop", False))
    msg.manual = bool(g.get("manual", False))
    msg.limit = str(g.get("limit") or "")
    age = g.get("cmd_age_s")
    msg.cmd_age_s = -1.0 if age is None else float(age)
    return msg


def joint_wheels(s):
    w = s.get("wheels")
    return [float(x) for x in w] if w and len(w) == 4 else [0.0, 0.0, 0.0, 0.0]


class BaseNode(Node):
    def __init__(self):
        super().__init__("base_node")
        self.source, stage, port = common.read_source_params(self, default_port=-1)
        self.cfg, _ov, lc = common.load_for(self.source, stage)
        self.port = port if port > 0 else int(lc["ports"]["base"])
        self.offset = 0.0
        self.clock_source = False
        self.pub_state = self.create_publisher(RoverState, "/rover/state", RELIABLE10)
        self.pub_gate = self.create_publisher(GateStatus, "/rover/gate", RELIABLE10)
        self.pub_joints = self.create_publisher(JointState, "/joint_states", RELIABLE10)
        self.pub_clock = self.create_publisher(Clock, "/clock", RELIABLE10)
        self.create_subscription(DriveCommand, "/drive_cmd", self._on_drive, RELIABLE1)
        self.create_subscription(String, "/rover/arm", self._on_arm, RELIABLE10)
        self.create_service(SetBool, "/rover/estop", self._on_estop)
        from autonomy.roslink import Endpoint
        from autonomy import auth
        self.ep = Endpoint(self.port, self._on_frame, bind=lc["bind"], token=auth.get_token(self.cfg.get("security")),
                           on_link=self._on_link, log=lambda m: self.get_logger().info(m))
        self.ep.start()
        self.get_logger().info(f"base_node listening on port {self.ep.port} (source {self.source}); waiting for the hardware host")

    # ------------------------------------------------------------------ from the hardware host (socket thread)
    def _on_link(self, up, hello):
        if up:
            self.offset = float(hello.get("epoch_offset", 0.0) or 0.0)
            self.clock_source = hello.get("clock") == "source"

    def _on_frame(self, h, payload):
        if h.get("ch") == "state":
            self._on_state(h)

    def _on_state(self, s):
        t = float(s["t"]) + self.offset
        if self.clock_source:
            self.pub_clock.publish(Clock(clock=common.stamp(t)))           # the clock goes first: the brain times on it
        self.pub_state.publish(state_to_msg(s, t))
        if s.get("gate") is not None:
            self.pub_gate.publish(gate_to_msg(s["gate"], t))
        js = JointState()
        js.header.stamp = common.stamp(t)
        js.name = list(WHEELS) + list(ARM_POSE) + ["gate_slide_joint"]
        js.position = joint_wheels(s) + list(ARM_POSE.values()) + [0.0]
        self.pub_joints.publish(js)

    # ------------------------------------------------------------------ from ROS
    def _on_drive(self, m):
        d = common.drive_dict(m, roslink_t=common.seconds(m.header.stamp))
        if not self.ep.send(d):
            self.get_logger().warn("drive command dropped: no hardware host connected", throttle_duration_sec=2.0)

    def _on_arm(self, m):
        from autonomy.roslink import arm_word
        try:
            d = arm_word(json.loads(m.data))
        except (TypeError, ValueError) as e:
            self.get_logger().warn(f"arm message ignored: {e!r}")
            return
        if not self.ep.send(d):
            self.get_logger().warn(f"arm {d['do']} dropped: no hardware host connected", throttle_duration_sec=2.0)

    def _on_estop(self, req, resp):
        ok = self.ep.send({"cmd": "estop", "on": bool(req.data)})
        resp.success = bool(ok)
        resp.message = "sent" if ok else "no hardware host connected"
        return resp

    def destroy_node(self):
        self.ep.stop()
        return super().destroy_node()


def main(argv=None):
    rclpy.init(args=argv)
    node = BaseNode()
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
