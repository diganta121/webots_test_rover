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
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from caterpillar_interfaces.msg import RoverState

from . import common
from .nav2_goals import waypoint_goal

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
        self.current_yaw = 0.0
        self.rover_state = None
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.pub_state = self.create_publisher(String, "/mission/state", RELIABLE5)
        self.create_subscription(String, "/mission/command", self._on_command, RELIABLE5)
        self.create_subscription(Odometry, "/odom", self._on_odom, RELIABLE5)
        self.create_subscription(RoverState, "/rover/state", self._on_rover_state, RELIABLE5)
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
        elif cmd.startswith("waypoint:"):
            self._start_waypoint((msg.data or "").partition(":")[2].strip())
        else:
            self.get_logger().warn(f"unknown mission command {msg.data!r}")

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.current_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _on_rover_state(self, msg):
        self.rover_state = msg
        reason = self._hold_reason()
        if reason and self._run is not None and self._run.is_alive() and not self._stop.is_set():
            self._cancel(f"HELD {reason}")

    def _hold_reason(self):
        state = self.rover_state
        if state is None:
            return "waiting for rover state"
        if state.estop:
            return "E-stop active"
        if state.manual:
            return "manual control active"
        if not state.link_ok:
            return "motor link unavailable"
        return ""

    def _start(self):
        reason = self._hold_reason()
        if reason:
            self._set_state(f"FAILED start refused: {reason}")
            return
        with self._lock:
            if self._run is not None and self._run.is_alive():
                return
            self._stop.clear()
            self._run = threading.Thread(target=self._tour, daemon=True, name="tour")
            self._run.start()

    def _start_waypoint(self, name):
        reason = self._hold_reason()
        if reason:
            self._set_state(f"FAILED WAYPOINT {name}: {reason}")
            return
        try:
            goal = waypoint_goal(self.cfg, name, self.current_yaw)
        except (KeyError, TypeError, ValueError) as exc:
            self._set_state(f"FAILED WAYPOINT {name}: {exc}")
            return
        with self._lock:
            if self._run is not None and self._run.is_alive():
                self._set_state(f"FAILED WAYPOINT {name}: another mission is active")
                return
            self._stop.clear()
            self._run = threading.Thread(target=self._go_waypoint, args=(goal,), daemon=True, name="direct-waypoint")
            self._run.start()

    def _go_waypoint(self, goal):
        name, x, y, yaw = goal
        if not self.client.wait_for_server(timeout_sec=self.server_wait):
            self._set_state("FAILED WAYPOINT navigate_to_pose server not running")
            return
        self._set_state(f"GOTO WAYPOINT {name} ({x:.3f}, {y:.3f})")
        request = NavigateToPose.Goal()
        request.pose = goal_pose(x, y, yaw, self.get_clock().now().to_msg())
        sent = self.client.send_goal_async(request)
        if not self._wait(sent, self.server_wait) or not sent.result().accepted:
            self._cancel_if_accepted(sent)
            if not self._stop.is_set():
                self._set_state(f"FAILED WAYPOINT {name}: goal rejected")
            return
        handle = sent.result()
        with self._lock:
            cancelled = self._stop.is_set()
            if not cancelled:
                self._handle = handle
        if cancelled:
            handle.cancel_goal_async()
            return
        result = handle.get_result_async()
        if not self._wait(result, self.goal_timeout):
            handle.cancel_goal_async()
            with self._lock:
                self._handle = None
            if not self._stop.is_set():
                self._set_state(f"FAILED WAYPOINT {name}: timed out")
            return
        with self._lock:
            self._handle = None
        if result.result().status == GoalStatus.STATUS_SUCCEEDED:
            self._set_state(f"DONE WAYPOINT {name}")
        elif not self._stop.is_set():
            self._set_state(f"FAILED WAYPOINT {name}: Nav2 status {result.result().status}")

    def _cancel(self, state="IDLE"):
        self._stop.set()
        with self._lock:
            h = self._handle
        if h is not None:
            h.cancel_goal_async()
        self._set_state(state)

    @staticmethod
    def _cancel_if_accepted(future):
        """Cancel a goal that is accepted after stop/timeout raced its response future."""
        def cancel_when_ready(fut):
            try:
                response = fut.result()
                if response is not None and response.accepted:
                    response.cancel_goal_async()
            except Exception:  # noqa: BLE001 - late action response must not revive a stopped mission
                return
        if future.done():
            cancel_when_ready(future)
        else:
            future.add_done_callback(cancel_when_ready)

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
                self._cancel_if_accepted(send)
                if not self._stop.is_set():
                    self._set_state(f"FAILED {tag}")
                return
            if not send.result().accepted:
                self._set_state(f"FAILED {tag}")
                return
            handle = send.result()
            with self._lock:
                cancelled = self._stop.is_set()
                if not cancelled:
                    self._handle = handle
            if cancelled:
                handle.cancel_goal_async()
                return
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
