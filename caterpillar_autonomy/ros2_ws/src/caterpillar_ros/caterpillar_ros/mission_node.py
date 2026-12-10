"""mission_node (nav2 mode only): runs the tag tour through Nav2's navigate_to_pose action.

Goals: for each tag in mission.tour, a stand-off point `distance_m` in front of the tag (the tag's outward normal, per mission.offsets),
facing the tag (yaw = normal + pi), in frame map. /mission/command "start" runs them in order, "stop" cancels. Each goal has its own
timeout (param goal_timeout_s): on timeout it is cancelled and the tour goes on. /mission/state: IDLE, GOTO <tag>, DONE, FAILED <tag>.
"""
import math
import sys
import threading

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.executors import ExternalShutdownException
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String

from . import common

RELIABLE5 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=5)


def tour_goals(cfg):
    """[(tag, x, y, yaw)] in map frame, from robot.yaml's mission block and the arena's marker poses."""
    mission = cfg["mission"]
    offsets = mission.get("offsets") or {}
    goals = []
    for tag in mission["tour"]:
        tag = int(tag)
        m = cfg["markers"][tag]
        d = float((offsets.get(tag) or offsets.get(str(tag)) or {}).get("distance_m", 1.0))
        n = float(m["normal_yaw"])
        goals.append((tag, float(m["x"]) + d * math.cos(n), float(m["y"]) + d * math.sin(n), n + math.pi))
    return goals


def goal_pose(x, y, yaw, stamp):
    ps = PoseStamped()
    ps.header.frame_id = "map"
    ps.header.stamp = stamp
    ps.pose.position.x, ps.pose.position.y = float(x), float(y)
    ps.pose.orientation.z = math.sin(yaw / 2.0)
    ps.pose.orientation.w = math.cos(yaw / 2.0)
    return ps


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")
        self.declare_parameter("source", "sim")
        self.declare_parameter("stage", -1)
        self.declare_parameter("goal_timeout_s", 180.0)
        self.declare_parameter("server_wait_s", 30.0)
        source = str(self.get_parameter("source").value)
        self.cfg, _ov, _lc = common.load_for(source, int(self.get_parameter("stage").value))
        self.goal_timeout = float(self.get_parameter("goal_timeout_s").value)
        self.server_wait = float(self.get_parameter("server_wait_s").value)
        self.goals = tour_goals(self.cfg)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.pub_state = self.create_publisher(String, "/mission/state", RELIABLE5)
        self.create_subscription(String, "/mission/command", self._on_command, RELIABLE5)
        self._lock = threading.Lock()
        self._run = None                       # the worker thread of the running tour
        self._stop = threading.Event()
        self._handle = None                    # the goal currently active
        self._set_state("IDLE")
        self.get_logger().info(f"mission_node: {len(self.goals)} goals from mission.tour {self.cfg['mission']['tour']}")

    def _set_state(self, text):
        self.pub_state.publish(String(data=text))
        self.get_logger().info(f"mission: {text}")

    def _on_command(self, msg):
        cmd = (msg.data or "").strip().lower()
        if cmd == "start":
            self._start()
        elif cmd == "stop":
            self._cancel()
        else:
            self.get_logger().warn(f"unknown mission command {msg.data!r}")

    def _start(self):
        with self._lock:
            if self._run is not None and self._run.is_alive():
                return
            self._stop.clear()
            self._run = threading.Thread(target=self._tour, daemon=True, name="tour")
            self._run.start()

    def _cancel(self):
        self._stop.set()
        with self._lock:
            h = self._handle
        if h is not None:
            h.cancel_goal_async()
        self._set_state("IDLE")

    def _wait(self, fut, timeout):
        """Waits for a future that the executor completes. False on timeout or stop."""
        done = threading.Event()
        fut.add_done_callback(lambda _f: done.set())
        end = None if timeout is None else timeout
        while not self._stop.is_set():
            if done.wait(0.05 if end is None else min(0.05, end)):
                return True
            if end is not None:
                end -= 0.05
                if end <= 0:
                    return False
        return False

    def _tour(self):
        stamp_now = self.get_clock().now().to_msg
        if not self.client.wait_for_server(timeout_sec=self.server_wait):
            self._set_state("FAILED navigate_to_pose server not running")
            return
        failed = []
        for tag, x, y, yaw in self.goals:
            if self._stop.is_set():
                return
            self._set_state(f"GOTO {tag}")
            goal = NavigateToPose.Goal()
            goal.pose = goal_pose(x, y, yaw, stamp_now())
            send = self.client.send_goal_async(goal)
            if not self._wait(send, self.server_wait):
                if not self._stop.is_set():
                    self._set_state(f"FAILED {tag}")
                return
            if not send.result().accepted:
                self._set_state(f"FAILED {tag}")
                return
            handle = send.result()
            with self._lock:
                self._handle = handle
            res = handle.get_result_async()
            if not self._wait(res, self.goal_timeout):
                handle.cancel_goal_async()
                self.get_logger().warn(f"goal for tag {tag} timed out after {self.goal_timeout:.0f} s; cancelled, going on")
                if self._stop.is_set():
                    return
                failed.append(tag)
                continue
            with self._lock:
                self._handle = None
            if res.result().status != GoalStatus.STATUS_SUCCEEDED:       # aborted / cancelled by Nav2: not an arrival
                self.get_logger().warn(f"goal for tag {tag} was not reached (action status {res.result().status})")
                failed.append(tag)
            else:
                self._set_state(f"REACHED {tag}")
        if not self._stop.is_set():
            self._set_state("DONE" if not failed else "FAILED " + " ".join(str(t) for t in failed))


def main(argv=None):
    rclpy.init(args=argv)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._stop.set()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
