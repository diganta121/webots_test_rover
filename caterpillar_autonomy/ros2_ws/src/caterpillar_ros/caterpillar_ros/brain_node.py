"""brain_node: the autonomy core (App + adapters/ros_io.py) inside ROS 2. It is the only node that thinks; the device nodes only move data.

Inputs (subscriptions) -> RosIO:  /rover/state, /imu/raw, /scan_points, /camera/image_raw/compressed (+ /camera/factory_info,
/camera/sim_detections), /camera/depth/image_rect_raw (+ /camera/depth/camera_info).
Outputs: /drive_cmd (the core's command; the base node forwards it, the hardware host's motor gate is the last check),
TF odom->base_link (odometry, never jumps) and map->odom (pose-filter correction), /odom, and the GUI topics (the same ones
ros/wrapper_node.py publishes: telemetry, world, camera, ack; commands and heartbeat come in).
Map / plan / markers / hazards are published at a steady-clock rate.

nav == "native": the core's own navigator drives the rover. nav == "nav2": Nav2 drives; its /cmd_vel goes in as the core's drive override
(the core's SafetySupervisor stays the last check), and GUI start / stop go to mission_node over /mission/command.

nav == "explorer": RTAB-Map builds the map and Nav2 drives (launch/explorer.launch.py), but our core still decides the goal. The core's
ExternalDrive (autonomy/explorer.py) hands each approach goal to Nav2 as a NavigateToPose action (goal in RTAB-Map's map frame, built from
the robot-relative goal and map->base_link); Nav2's /cmd_vel goes back into the core with core.ext_cmd. There is no Proxy and no
mission_node: Start goes to the core. RTAB-Map owns /map and map->odom, so the core grid is published on /core/map and the core plan on
/core/plan. The "ALIGN" log line (1 Hz) compares RTAB-Map's map->base_link with the core pose and, in the simulator, the truth.
explorer.odom_source == "fused" (read once in __init__ as self.odom_fused): the odom->base_link TF and /odom carry the core's tag-corrected
pose (core.ekf.x) instead of the raw odometry, so RTAB-Map's odometry is the corrected pose; falls back to the raw odometry until the
filter is initialised. Default "raw" = unchanged.
With "fused" the frame `odom` IS the arena frame (the core's own pose is odom -> base_link, the internal frame, x right / y up), so two
things of ours are exact in it and go to Nav2 in frame `odom`: the floor map as costs (/terrain/costs, a StaticLayer in pursuit mode) and
our route (core.route.result) as a FollowPath action instead of NavigateToPose when it is fresh (autonomy/explorer.py ActionChooser). The
core's SafetySupervisor caps the speed by ground class (terrain.use.speed); nothing here does that.

Control thread: runs app.tick() on every new state (or after state_timeout_s without one, which lets the core see the link as lost).
If the thread dies, the motors are stopped and the node exits with an error. Nothing may keep driving on a dead loop.
"""
import array
import collections
import json
import math
import sys
import threading
import time
import traceback

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Quaternion, Transform, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from action_msgs.msg import GoalStatus
from nav2_msgs.action import FollowPath, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap, ManageLifecycleNodes
from std_srvs.srv import Empty, Trigger
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time

from caterpillar_interfaces.msg import DriveCommand, ImuRaw, RoverState

from . import common

RELIABLE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
RELIABLE2 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=2)
RELIABLE5 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=5)
RELIABLE100 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=100)
RELIABLE1 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1)
MAP_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
STEADY = Clock(clock_type=ClockType.STEADY_TIME)
SCAN_FIELDS = ("x", "y", "z", "frac", "t_rel")
HAZARD_PREFIXES = ("crater", "edge", "fence", "yolo", "monodepth")
# explorer mode only (nav:=explorer): our own depth obstacles, the remembered blind zone and the terrain / stvl / map points, so Nav2's
# costmap sees what our safety stops for. Nav2 plans in the RTAB-Map map: those points go in base_link (see _tick_hazards).
EXPLORER_EXTRA_PREFIXES = ("depth", "terrain", "stvl", "map")
HAZARD_Z_M = 0.2
DETECT_MATCH_S = 1e-6          # a detection message and its image carry the same time (rounding of the stamp only)
NAVS = ("native", "nav2", "explorer")
MAP_HZ, PLAN_HZ, MARKER_HZ, HAZARD_HZ, GUARD_HZ = 2.0, 2.0, 2.0, 5.0, 10.0
NAV2_GOAL_TTL_S = 0.4          # Nav2 cmd_vel: each command drives this long (the core's own clamp applies on top)
NAV2_ACTION = "navigate_to_pose"
FOLLOW_ACTION = "follow_path"
FOLLOW_CONTROLLER_ID = "FollowPath"          # the controller plugin id in config/nav2_explorer.yaml
FOLLOW_GOAL_CHECKER_ID = "goal_checker"      # ... and its goal / progress checkers
FOLLOW_PROGRESS_CHECKER_ID = "progress_checker"
TERRAIN_COSTS_TOPIC = "/terrain/costs"       # the same name as map_topic of terrain_layer in config/nav2_explorer.yaml
GOAL_STATUS_TEXT = {GoalStatus.STATUS_ABORTED: "aborted", GoalStatus.STATUS_CANCELED: "canceled", GoalStatus.STATUS_UNKNOWN: "unknown status"}


def yaw_quat(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def to_robot_points(pose, world_pts):
    """World points (N, 2) -> the robot frame of pose = [x, y, yaw]: the inverse of roslink.to_world, vectorised (the same formula as
    mathutil.Pose2D.to_robot, applied to all points at once). Row vector [dx, dy] times [[c, -s], [s, c]]."""
    pts = np.asarray(world_pts, float).reshape(-1, 2) - np.array([pose[0], pose[1]])
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pts @ np.array([[c, -s], [s, c]])


def crater_disc(x, y, r, spacing=0.1):
    """Filled disc of points (world, metres) for a crater footprint: a grid `spacing` apart, inside radius r."""
    k = np.arange(-r, r + spacing / 2, spacing)
    X, Y = np.meshgrid(k, k)
    keep = X * X + Y * Y <= r * r
    return np.stack([x + X[keep], y + Y[keep]], axis=1)


def grid_data(grid):
    """OccupancyGrid cells from the core's grid: 100 occupied (evidence, prior, blind or terrain), 0 free, -1 unknown."""
    occ = (grid.L > grid.thresh) | grid.prior | grid.blind | grid.terrain | grid.fence
    return np.where(occ, 100, np.where(grid.L < 0, 0, -1)).astype(np.int8).ravel()


def make_marker(mid, ns, mtype, frame, stamp, pos, yaw, scale, rgba, text=""):
    m = Marker()
    m.header = Header(frame_id=frame, stamp=stamp)
    m.ns, m.id, m.type, m.action = ns, int(mid), mtype, Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(pos[0]), float(pos[1]), float(pos[2])
    m.pose.orientation = yaw_quat(yaw)
    m.scale.x, m.scale.y, m.scale.z = [float(v) for v in scale]
    m.color.r, m.color.g, m.color.b, m.color.a = [float(v) for v in rgba]
    m.text = text
    return m


class Proxy:
    """Replaces App.command in nav2 mode (GUI and website alike): start / retry go to mission_node, stop / estop go there AND to the
    core; every other command is the App's own."""

    def __init__(self, app, publish_mission):
        self._command = app.command                  # the original: `app.command` is replaced by this object's method
        self._publish_mission = publish_mission

    def command(self, name, arg=None):
        if name in ("start", "retry"):
            self._publish_mission("start")
            return None
        if name in ("stop", "estop"):
            self._publish_mission("stop")
        return self._command(name, arg)


class BrainNode(Node):
    def __init__(self):
        super().__init__("brain_node")
        self.declare_parameter("source", "sim")
        self.declare_parameter("stage", -1)
        self.declare_parameter("nav", "native")
        self.declare_parameter("dashboard", True)
        self.source = str(self.get_parameter("source").value)
        stage = int(self.get_parameter("stage").value)
        self.nav = str(self.get_parameter("nav").value)
        if self.nav not in NAVS:
            raise ValueError(f"nav must be one of {NAVS}, got {self.nav!r}")
        self.hazard_prefixes = HAZARD_PREFIXES + EXPLORER_EXTRA_PREFIXES if self.nav == "explorer" else HAZARD_PREFIXES
        cfg, ov, lc = common.load_for(self.source, stage)
        if self.nav == "explorer":              # before the App is built: the core then owns the ExternalDrive hand-over
            ov.setdefault("explorer", {})["enabled"] = True
            cfg["explorer"]["enabled"] = True
        from . import params
        explorer = self.nav == "explorer"
        self.odom_fused = explorer and params.odom_fused(cfg)
        self.lidar_only = explorer and params.lidar_only(cfg)                   # no RTAB-Map: map = odom = the arena frame
        self.plan_frame = params.plan_frame(cfg) if explorer else "map"         # the frame Nav2 plans in: goals are sent in it
        self.lc = lc
        stride = max(1, int(cfg["depth"]["stride"]) // max(1, int(lc["depth_stride"])))     # the camera node sent it reduced
        web = bool(self.get_parameter("dashboard").value)
        ov.setdefault("depth", {})["stride"] = cfg["depth"]["stride"] = stride              # in `ov` too: a dashboard rebuild keeps them
        ov.setdefault("dashboard", {})["enabled"] = web
        cfg["dashboard"]["enabled"] = web
        self.cfg = cfg
        self.ros_cfg = cfg["ros"]                  # GUI bridge settings (ros: block)
        self.bridge_cfg = cfg["ros_bridge"]        # drawing / odometry settings (ros_bridge: block)
        self.state_timeout = float(lc["state_timeout_s"])
        from autonomy import simspeed
        self.speed = simspeed.speed_factor(cfg)    # Webots at 1.5x, 2x ...; 1.0 on the rover: then every line below is as before
        self.now = simspeed.clock(self.speed)      # waits that mean the rover's time (time.monotonic() at 1.0)
        self.frame_t = None
        self._goal = None
        self.last_cmd = DriveCommand()
        self.factory = None            # (w, h, fx, fy, cx, cy) from /camera/factory_info
        self.depth_k = None            # (fx, fy, cx, cy) from /camera/depth/camera_info
        self.dets = collections.deque(maxlen=30)     # (t, rows) from /camera/sim_detections
        self.stopping = False
        self.fatal = None
        self._hint_seen = False
        from adapters.ros_io import RosIO
        from autonomy.app import App
        self.io = RosIO(cfg, self._publish_cmd, estop_state=self._estop, state_timeout_s=self.state_timeout, wall=self.now,
                        stream_timeouts=lc["stream_timeout_s"], log=lambda m: self.get_logger().info(m),
                        real_rover=self.source == "hw", arm_send=self._send_arm if self.source == "hw" else None)
        from autonomy.runinfo import start_lines
        for line in start_lines(cfg):
            self.get_logger().info(line)
        self.app = App(cfg, self.io, profile=cfg["profile"], overrides=ov)
        self._wire()
        self._start_dashboard(web)
        self.control = threading.Thread(target=self._control, daemon=True, name="control")
        self.control.start()
        self.get_logger().info(f"brain up: source {self.source}, nav {self.nav}, stage {self.cfg['stage']}; "
                               f"waiting for the first state. Nothing moves until GUI Start.")

    def _start_dashboard(self, on):
        """The calibration / setup website of main_real.py, served from this process (WSL forwards 127.0.0.1 to Windows)."""
        if self.nav == "nav2":                       # one Start for every front end: it goes to mission_node, not to the core's mission
            self.app.command = Proxy(self.app, self._publish_mission).command
        if self.source == "hw":
            from autonomy.ros_profile import dashboard_refusal
            from autonomy.selftest import META
            self.app.dashboard_refuses = lambda path, body: dashboard_refusal(path, body, META)
        if not on:
            return
        try:
            self.app.start_dashboard()
        except OSError as e:
            self.get_logger().warn(f"web dashboard not started (is another one using the port?): {e}")

    # ------------------------------------------------------------------ wiring
    def _wire(self):
        self.pub_drive = self.create_publisher(DriveCommand, "/drive_cmd", RELIABLE1)
        self.pub_arm = self.create_publisher(String, "/rover/arm", RELIABLE)
        self.pub_odom = self.create_publisher(Odometry, "/odom", RELIABLE5)
        explorer = self.nav == "explorer"             # RTAB-Map owns /map and /plan is Nav2's planner's; the core's grid and plan get their own names
        self.pub_map = self.create_publisher(OccupancyGrid, "/core/map" if explorer else "/map", MAP_QOS)
        self.pub_plan = self.create_publisher(Path, "/core/plan" if explorer else "/plan", RELIABLE5)
        self.pub_markers = self.create_publisher(MarkerArray, "/markers", RELIABLE5)
        self.pub_hard = self.create_publisher(PointCloud2, "/hazards_hard", RELIABLE2) if explorer else None    # for the global costmap (cleanmap)
        self.pub_hazards = self.create_publisher(PointCloud2, "/hazards", RELIABLE2)   # reliable serves both kinds of subscriber (RViz, costmaps)
        self.tf = TransformBroadcaster(self)
        # The motor state and the IMU have a node, an executor and a thread of their own (_spin_fast). In the common executor one message is handled per
        # round; with rounds of 90 ms that is 11 of the 31 IMU messages per second: the queue never drained, the IMU counted as silent and the rover
        # was held for 88 s (Webots medium, 2026-12-25). use_global_arguments False: else the __node remap would give it this node's name.
        self.fast = Node("brain_fast", use_global_arguments=False)
        self.fast.create_subscription(RoverState, "/rover/state", self._on_state, RELIABLE)
        self.fast.create_subscription(ImuRaw, "/imu/raw", self._on_imu, RELIABLE100)
        self._fast_run = True
        self._fast_thread = threading.Thread(target=self._spin_fast, daemon=True, name="brain fast")
        self._fast_thread.start()
        self.create_subscription(PointCloud2, "/scan_points", self._on_scan, RELIABLE5)
        self.create_subscription(CompressedImage, "/camera/image_raw/compressed", self._on_image, RELIABLE2)
        self.create_subscription(CameraInfo, "/camera/factory_info", self._on_factory, RELIABLE)
        self.create_subscription(String, "/camera/sim_detections", self._on_detections, RELIABLE)
        self.create_subscription(Image, "/camera/depth/image_rect_raw", self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera/depth/camera_info", self._on_depth_info, qos_profile_sensor_data)
        self.create_subscription(String, "/ai/hint", self._on_hint, RELIABLE5)
        self._timer(1.0 / MAP_HZ, self._tick_map)
        if self.nav in ("native", "explorer"):       # in nav2 mode /plan is Nav2's planner's
            self._timer(1.0 / PLAN_HZ, self._tick_plan)
        self.create_timer(1.0 / MARKER_HZ, self._tick_markers, clock=STEADY)
        self._timer(1.0 / HAZARD_HZ, self._tick_hazards)
        self._wire_gui()
        if self.nav == "nav2":
            self.pub_mission = self.create_publisher(String, "/mission/command", RELIABLE5)
            self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, RELIABLE5)
        if explorer:
            self._wire_explorer()

    def _timer(self, period_s, fn):
        """A steady timer every `period_s` seconds of the rover's time."""
        self.create_timer(period_s / self.speed, fn, clock=STEADY)

    def _wire_explorer(self):
        """nav == explorer: the core's ExternalDrive goes to Nav2 (NavigateToPose) and Nav2's velocity comes back into the core. Timers
        run on the executor; TF lookups there never wait (the TF listener is fed by this same executor), so a missing transform is
        simply retried on the next tick."""
        ex = self.cfg["explorer"]
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, NAV2_ACTION)
        from autonomy.explorer import ActionChooser, ActionSlot, MapWatch, NavWatch
        self.navwatch = NavWatch(self.cfg)
        self.cli_active = self.create_client(Trigger, "/lifecycle_manager_navigation/is_active")
        self.cli_manage = self.create_client(ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes")
        self._nav_answer = None          # the last answer of is_active not used yet
        self.app.core.ext.ready = False
        self._timer(1.0, self._tick_navwatch)
        self.mapwatch = MapWatch(self.cfg) if self.plan_frame == "map" else None      # else nothing drives on RTAB-Map: it may die, it is only started again
        if self.mapwatch is not None:
            self._timer(0.2, self._tick_mapwatch)
        self.follow_client = ActionClient(self, FollowPath, FOLLOW_ACTION)
        # Our route is in the arena frame = odom only with odom_source fused; otherwise NavigateToPose always (ActionChooser.use_route)
        self.chooser = ActionChooser(self.cfg, use_route=self.odom_fused)
        self.slot = ActionSlot(float(ex["cancel_wait_s"]))      # one Nav2 action in flight at most
        self._want = None                # what the chooser wants sent and is not sent yet (no TF yet, Nav2 not up, a cancel to wait for)
        self._handles = {}               # send_id -> goal handle (accepted goals)
        self._clear_clients = {}         # service name -> client (_clear_costmaps)
        self._once = set()               # messages logged once (a stale / missing route or costs never repeats a warning)
        self._nav2_vw = (0.0, 0.0)       # Nav2's last command that moved: the arc of a "collision ahead" (_why_collision)
        self._costs_wall = None          # (n, 2) lethal cells of the last /terrain/costs, frame odom
        self._local_map = None           # the last local costmap as Nav2 publishes it
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap", lambda m: setattr(self, "_local_map", m), MAP_QOS)
        from autonomy.costmap_why import clearing_ring
        self._ring = clearing_ring(z=HAZARD_Z_M) if self.cfg["explorer"].get("hazard_clear", True) else None
        self._costs_key = None           # (classes rev, elevation rev) of the last /terrain/costs published
        self.pub_costs = None
        self._pose_epoch = 0             # core.pose_epoch the maps belong to
        self._map_wait = 0.0             # no goal before this time (monotonic): RTAB-Map was just started again
        self.align = {}                  # last alignment numbers (also in the "ALIGN" log line)
        self.create_subscription(Twist, "/cmd_vel", self._on_explorer_cmd_vel, RELIABLE5)
        self._timer(1.0 / float(ex["goal_hz"]), self._tick_explorer)
        self._timer(1.0 / float(ex["align_log_hz"]), self._tick_align)
        if self.odom_fused:                  # frame odom is exact only then (see _tick_costs); another odom_source: nothing is published
            self.pub_costs = self.create_publisher(OccupancyGrid, TERRAIN_COSTS_TOPIC, MAP_QOS)
            self._timer(1.0 / float(ex["terrain_costs"]["hz"]), self._tick_costs)

    def _wire_gui(self):
        # the stack's ros/ package (GUI bridge, topic names, QoS): the same objects ros/wrapper_node.py uses
        from ros import messages as M
        from ros.bridge import Bridge
        from ros.rosutil import QOS
        ns = self.ros_cfg["namespace"]
        self.bridge = Bridge(self.app, self.ros_cfg, clock=time.monotonic)
        self.gui_pub_tel = self.create_publisher(String, M.topic(ns, M.TOPIC_TELEMETRY), QOS["telemetry"])
        self.gui_pub_world = self.create_publisher(String, M.topic(ns, M.TOPIC_WORLD), QOS["world"])
        self.gui_pub_cam = self.create_publisher(CompressedImage, M.topic(ns, M.TOPIC_CAMERA), QOS["camera"])
        self.gui_pub_ack = self.create_publisher(String, M.topic(ns, M.TOPIC_ACK), QOS["ack"])
        self.create_subscription(String, M.topic(ns, M.TOPIC_COMMAND), self._on_gui_command, QOS["command"])
        self.create_subscription(String, M.topic(ns, M.TOPIC_HEARTBEAT), self._on_gui_heartbeat, QOS["heartbeat"])
        self.create_timer(1.0 / float(self.ros_cfg["telemetry_hz"]), self._tick_gui_telemetry, clock=STEADY)
        self.create_timer(1.0 / float(self.ros_cfg["world_hz"]), self._tick_gui_world, clock=STEADY)
        self.create_timer(1.0 / float(self.ros_cfg["camera_hz"]), self._tick_gui_camera, clock=STEADY)
        self.create_timer(1.0 / GUARD_HZ, self._tick_gui_guard, clock=STEADY)
        self.create_timer(float(self.ros_cfg["report_log_s"]), self._gui_report, clock=STEADY)

    # ------------------------------------------------------------------ RosIO side: from ROS to the core (executor thread)
    def _spin_fast(self):
        ex = SingleThreadedExecutor()
        ex.add_node(self.fast)
        try:
            from autonomy.workers import keep_alive      # one bad message must not stop state and IMU for the rest of the run
            keep_alive(lambda: ex.spin_once(timeout_sec=0.1), lambda: self._fast_run and rclpy.ok(),
                       lambda m: self.get_logger().error("state / IMU " + m))
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        except Exception as e:                           # noqa: BLE001  no state and no IMU any more: ros_io calls both stale and the rover holds
            self.get_logger().error(f"state / IMU thread ended: {e!r}")

    def _stop_fast(self):
        self._fast_run = False
        self._fast_thread.join(timeout=1.0)
        self.fast.destroy_node()

    def _on_state(self, m):
        extra = {}
        try:
            extra = json.loads(m.extra_json or "{}")
        except ValueError as e:
            self.get_logger().warn(f"state extra_json unreadable: {e!r}")
        imu_yaw = None if math.isnan(m.imu_yaw) else float(m.imu_yaw)
        state = dict(manual=m.manual, link_ok=m.link_ok, estop=m.estop, imu_ok=m.imu_ok, imu_yaw=imu_yaw,
                     wheels=list(m.wheels) or None, wheel_pos=list(m.wheel_pos) or None)
        state.update(extra)
        self.io.on_state(common.seconds(m.header.stamp), state)

    def _on_imu(self, m):
        from autonomy.roslink import unpack_imu
        self.io.on_imu(unpack_imu(list(m.sample)))

    def _on_scan(self, m):
        from autonomy.types import LidarScan
        arr = common.cloud_array(m, SCAN_FIELDS)
        t = common.seconds(m.header.stamp)
        xy = arr[:, :2].astype(float)
        frac = arr[:, 3].astype(float)
        frac = frac if np.isfinite(frac).any() else None
        t_rel = float(arr[0, 4]) if len(arr) else math.nan
        t0 = t + t_rel if math.isfinite(t_rel) else None
        self.io.on_scan(LidarScan(t=t, xy=xy, n_raw=len(xy), frac=frac, t0=t0))

    def _on_image(self, m):
        import cv2
        img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_UNCHANGED)
        if img is None:
            return
        t = common.seconds(m.header.stamp)
        self.io.on_image(t, img, intr=self.factory, detect=self._detections_for(t))

    def _on_factory(self, m):
        self.factory = (float(m.width), float(m.height), float(m.k[0]), float(m.k[4]), float(m.k[2]), float(m.k[5]))

    def _on_detections(self, m):
        try:
            d = json.loads(m.data)
            self.dets.append((float(d["t"]), d["d"]))
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warn(f"bad detections message: {e!r}", throttle_duration_sec=5.0)

    def _detections_for(self, t):
        from autonomy.roslink import unpack_detections
        for i, (td, rows) in enumerate(self.dets):
            if abs(td - t) <= DETECT_MATCH_S:
                del self.dets[i]
                return unpack_detections(rows)
        return None

    def _on_depth_info(self, m):
        self.depth_k = (float(m.k[0]), float(m.k[4]), float(m.k[2]), float(m.k[5]))

    def _on_depth(self, m):
        from autonomy.types import DepthFrame
        if self.depth_k is None or m.encoding != "16UC1":
            return
        mm = np.frombuffer(bytes(m.data), "<u2").reshape(int(m.height), int(m.width))
        fx, fy, cx, cy = self.depth_k
        self.io.on_depth(DepthFrame(t=common.seconds(m.header.stamp), depth=mm.astype(np.float32) * 0.001, fx=fx, fy=fy, cx=cx, cy=cy))

    def _on_hint(self, m):
        try:
            res = self.app.core.ai_inject(json.loads(m.data))
            if res == "accepted" and not self._hint_seen:
                self._hint_seen = True
                self.get_logger().info("ai hints are arriving and accepted (advisory only)")
            if res == "ignored":
                self.get_logger().warn("ai hint ignored: set ai.enabled: true and ai.backend: ground_station for the brain", throttle_duration_sec=30.0)
            elif res != "accepted":
                self.get_logger().info(f"ai hint {res}", throttle_duration_sec=5.0)
        except ValueError as e:
            self.get_logger().warn(f"bad ai hint: {e!r}")

    def _on_cmd_vel(self, m):
        v, w = float(m.linear.x), float(m.angular.z)
        if abs(v) + abs(w) > 1e-3:
            self.app.command("drive", dict(v=v, w=w, sec=NAV2_GOAL_TTL_S))
        else:
            with self.app.lock:
                self.app.core.override = None

    def _publish_mission(self, text):
        self.pub_mission.publish(String(data=text))

    # ------------------------------------------------------------------ explorer: Nav2 velocity in, goals out
    def _on_explorer_cmd_vel(self, m):
        """Nav2's velocity (after the smoother) becomes the core's outside command. The core's SafetySupervisor still filters it."""
        if abs(m.linear.x) > 0.05 or abs(m.angular.z) > 0.1:
            self._nav2_vw = (float(m.linear.x), float(m.angular.z))
        with self.app.lock:
            self.app.core.ext_cmd(float(m.linear.x), float(m.angular.z))

    def _log_once(self, key, msg, level="warn"):
        if key not in self._once:
            self._once.add(key)
            getattr(self.get_logger(), level)(msg)

    def _tick_explorer(self):
        """Hands the core's goal to Nav2 and cancels the Nav2 action when the navigator no longer asks for one (executor thread). The chooser
        decides NavigateToPose or FollowPath (our route); the slot lets one action drive at a time (cancel, wait for the answer, then send)."""
        with self.app.lock:
            core = self.app.core
            g = core.ext.pending()
            clear = core.ext.take_clear()
            cancel = bool(core.ext.cancel_wanted)
            core.ext.cancel_wanted = False
            epoch = core.pose_epoch
            t = float(core.t_prev or 0.0)
            goal = g if g is not None else (dict(core.ext.goal) if (self.chooser.cur is not None and core.ext.goal is not None) else None)
            route = getattr(core, "route", None)
            result = None if route is None else route.result
            if route is not None:
                if core.ext.lad is not None and core.ext.lad.active:
                    route.hurry = True                 # the ladder waits for the next route: no waiting for the period
            core.ext.partial = bool(result and result.get("ok") and result.get("level") == "partial")
            pose_xy = [float(v) for v in core.ekf.x[:2]] if core.ekf.initialised else None
        if epoch != self._pose_epoch:
            self._pose_epoch = epoch
            if route is not None:
                route.trail = []                       # the track before the jump lies in the wrong place
            self._restart_maps()
        elif clear:
            self._clear_costmaps()
        if goal is not None:
            try:
                want = self.chooser.decide(t, goal, result, pose_xy)
            except Exception as e:                       # noqa: BLE001  a broken route must never stop the drive: Nav2's own planner then
                self._log_once("route", f"explorer: our route could not be used ({e!r}), NavigateToPose only")
                self.chooser.use_route = False
                want = self.chooser.decide(t, goal, None, pose_xy)
            if want is not None:
                self._want = want
                self.get_logger().info(f"explorer: goal {want['seq']} -> {self.chooser.why}")
        if cancel:
            self._want = None
            self.chooser.reset()
            if self.slot.cancel_now(self.now()):
                self._cancel_inflight()
        if self._want is not None and self.now() >= self._map_wait:
            self._advance_want()

    def _tick_navwatch(self):
        """Every second: ask the lifecycle manager whether Nav2 is active; restart it when it gave up. Until it is active our own driver has the legs
        (explorer.native_fallback) or the rover stands."""
        answer, self._nav_answer = self._nav_answer, None
        was, act = self.navwatch.active, self.navwatch.update(self.now(), answer)
        with self.app.lock:
            if self.app.core.ext is not None:
                self.app.core.ext.ready = self._nav2_ok()
        if self.navwatch.active != was:
            self.get_logger().info("explorer: Nav2 is " + ("active" if self.navwatch.active else "NOT active: " + ("our own driver has the legs" if self.cfg["explorer"].get("native_fallback") else "the rover stands") + " until it is back"))
        if act == "restart" and self.cli_manage.service_is_ready():
            self.get_logger().warn(f"explorer: Nav2 did not come up, starting it again (try {self.navwatch.restarts})")
            fut = self.cli_manage.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.RESET))
            fut.add_done_callback(lambda _f: self.cli_manage.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)))
        if self.cli_active.service_is_ready():
            self.cli_active.call_async(Trigger.Request()).add_done_callback(self._on_nav_active)

    def _nav2_ok(self):
        return self.navwatch.active and (self.mapwatch is None or self.mapwatch.ok)

    def _tick_mapwatch(self):
        """Nav2 plans in RTAB-Map's frame: take it off the wheel at once when map -> odom is not renewed (MapWatch). Our own driver uses our own pose."""
        try:
            st = self.tf_buffer.lookup_transform("map", "odom", Time(), timeout=Duration(seconds=0.0)).header.stamp
            stamp = (st.sec, st.nanosec)
        except TransformException:
            stamp = None
        was = self.mapwatch.ok
        with self.app.lock:
            core = self.app.core
            own = [float(v) for v in core.ekf.x[:3]] if core.ekf.initialised else None
            ok = self.mapwatch.update(self.now(), stamp, self._rtab_pose(), own)
            if core.ext is not None:
                core.ext.ready = self._nav2_ok()
        if ok != was:
            self.get_logger().warn("explorer: RTAB-Map " + ("is good again, Nav2 may drive" if ok else f"is not used ({self.mapwatch.why}): our own driver has the legs"))

    def _on_nav_active(self, fut):
        try:
            self._nav_answer = bool(fut.result().success)
        except Exception:                                # noqa: BLE001  no answer: asked again in 1 s
            self._nav_answer = None

    def _advance_want(self):
        """One step towards sending self._want: send it when nothing is in flight, else cancel what is and wait for its answer."""
        step = self.slot.step(self.now())
        if step == "cancel":
            self._cancel_inflight()
        elif step == "send":
            if self.slot.cur is None and any(self._handles):      # the slot forgot an action that never answered: do not leave it running
                self._log_once("slot", "explorer: an old Nav2 action never answered its cancel, it was forgotten")
                self._cancel_all_handles()
            w = self._want
            sent = self._send_follow(w) if w["kind"] == "follow" else self._send_explorer_goal(w["goal"], w)
            if sent:
                self._want = None

    def _clear_costmaps(self):
        """A try on this leg failed: both Nav2 costmaps start again from the maps and the sensors, before the goal is sent again (retry_s later)."""
        done = 0
        for n, types in self.get_service_names_and_types():
            if types == ["nav2_msgs/srv/ClearEntireCostmap"] and n.rsplit("/", 1)[-1].startswith("clear_entirely_"):
                if n not in self._clear_clients:
                    self._clear_clients[n] = self.create_client(ClearEntireCostmap, n)
                self._clear_clients[n].call_async(ClearEntireCostmap.Request())
                done += 1
        self.get_logger().info(f"explorer: a try failed, {done} costmaps cleared; in front: {self._what_is_in_front()}; under the footprint: {self._why_collision()}")

    def _why_collision(self):
        """For the log: which layer of the local costmap is lethal on the arc Nav2 was driving, and where (autonomy/costmap_why.py). Never raises."""
        try:
            from autonomy.costmap_why import first_hits, text as why_text
            with self.app.lock:
                core = self.app.core
                now, pose = core.t_prev or 0.0, [float(q) for q in core.ekf.x[:3]]
                L = {f"hazard_layer {k}": np.asarray(p, float).reshape(-1, 2) for k, (t, p) in core.safety.extra.items()
                     if k.startswith(self.hazard_prefixes) and len(p) and now - t < 1.0}
            if self._costs_wall is not None:
                L["terrain_layer"] = to_robot_points(pose, self._costs_wall)
            m = self._local_map
            if m is not None:                                 # what the layers together really hold; alone = raw depth (obstacle_layer) or an old mark
                iy, ix = np.nonzero(np.asarray(m.data, np.int16).reshape(m.info.height, m.info.width) >= 100)
                o = m.info.origin.position
                L["costmap"] = to_robot_points(pose, np.column_stack([o.x + (ix + 0.5) * m.info.resolution, o.y + (iy + 0.5) * m.info.resolution]))
            pad = float(self.cfg["explorer"].get("footprint_padding_m", 0.0))
            hl, hw = (0.5 * float(self.cfg["robot"][k]) + pad for k in ("length_m", "width_m"))
            return why_text(first_hits(L, *self._nav2_vw, hl, hw), *self._nav2_vw)
        except Exception as e:                           # noqa: BLE001  a log line only
            return f"unknown ({e!r})"

    def _what_is_in_front(self):
        """For the log: what each source holds in the 1.2 m ahead of the nose, so that a failed try says which layer stopped it. Never raises."""
        try:
            with self.app.lock:
                core = self.app.core
                now, pose = core.t_prev or 0.0, [float(v) for v in core.ekf.x[:3]]
                near = {k: np.asarray(p, float).reshape(-1, 2) for k, (t, p) in core.safety.extra.items() if len(p) and now - t < 1.0}
                tr = core.terrain
                if tr is not None and tr.classes is not None and tr.seen_now is not None and tr.classes.shape == (tr.emap.ny, tr.emap.nx):
                    from autonomy.terrain import classes as K
                    e = tr.emap
                    iy, ix = np.nonzero(np.isin(tr.classes, K.IMPASSABLE) & tr.seen_now)
                    near["floor map"] = to_robot_points(pose, np.column_stack([e.ox + (ix + 0.5) * e.res, e.oy + (iy + 0.5) * e.res]))
            half = 0.5 * float(self.cfg["robot"]["length_m"])
            n = {k: int(((p[:, 0] > 0.0) & (p[:, 0] < half + 1.2) & (np.abs(p[:, 1]) < 0.45)).sum()) for k, p in near.items()}
            return ", ".join(f"{k} {v}" for k, v in n.items() if v) or "nothing of ours"
        except Exception as e:                           # noqa: BLE001  a log line only
            return f"unknown ({e!r})"

    def _restart_maps(self):
        """The start position was just found from the tags: the pose jumped, and what RTAB-Map and the costmaps drew before is in the wrong place."""
        names = [(n, t) for n, t in self.get_service_names_and_types()]
        done = []
        for n, types in names:
            if types == ["std_srvs/srv/Empty"] and n in ("/reset", "/rtabmap/reset"):
                self.create_client(Empty, n).call_async(Empty.Request())
                done.append(n)
            elif types == ["nav2_msgs/srv/ClearEntireCostmap"] and n.rsplit("/", 1)[-1].startswith("clear_entirely_"):
                self.create_client(ClearEntireCostmap, n).call_async(ClearEntireCostmap.Request())
                done.append(n)
        self._map_wait = self.now() + 1.5
        if not self.lidar_only and not any("reset" in n for n in done):
            self.get_logger().error("explorer: RTAB-Map's reset service was not found: its map keeps the wrong start position")
        self.get_logger().info("explorer: start position found, maps started again: " + ", ".join(done))

    def _rtab_pose(self):
        """map->base_link (RTAB-Map's pose of the rover) as (x, y, yaw), or None. Never waits (see _wire_explorer)."""
        return self._frame_pose("map")

    def _frame_pose(self, frame):
        """frame->base_link as (x, y, yaw), or None. Never waits."""
        try:
            tf = self.tf_buffer.lookup_transform(frame, "base_link", Time(), timeout=Duration(seconds=0.0))
        except TransformException:
            return None
        q = tf.transform.rotation
        return (float(tf.transform.translation.x), float(tf.transform.translation.y), 2.0 * math.atan2(q.z, q.w))

    def _send_explorer_goal(self, g, want):
        """Sends one robot-relative goal g (ExternalDrive.pending()) to Nav2 as NavigateToPose in the frame Nav2 plans in. True when it was sent; False
        (no TF yet, or Nav2 not up) keeps it for the next tick."""
        pose = self._frame_pose(self.plan_frame)
        if pose is None:
            self.get_logger().warn(f"explorer: no {self.plan_frame}->base_link yet, goal kept", throttle_duration_sec=5.0)
            return False
        if not self.nav_client.server_is_ready():
            self.get_logger().warn("explorer: Nav2 navigate_to_pose server not ready, goal kept", throttle_duration_sec=5.0)
            return False
        bx, by, byaw = pose
        c, s = math.cos(byaw), math.sin(byaw)
        gx = bx + c * float(g["x"]) - s * float(g["y"])
        gy = by + s * float(g["x"]) + c * float(g["y"])
        if g["yaw"] is not None:
            gyaw = byaw + float(g["yaw"])
        else:                                        # no heading asked: face the goal from where the rover is
            dx, dy = gx - bx, gy - by
            gyaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-6 else byaw
        ps = PoseStamped()
        ps.header = Header(frame_id=self.plan_frame, stamp=self.get_clock().now().to_msg())
        ps.pose.position.x, ps.pose.position.y = gx, gy
        ps.pose.orientation = yaw_quat(math.atan2(math.sin(gyaw), math.cos(gyaw)))
        goal = NavigateToPose.Goal()
        goal.pose = ps
        self._start_action(self.nav_client, goal, want)
        return True

    def _send_follow(self, want):
        """Sends OUR route (want["path"], arena frame = odom) as a FollowPath action: the controller drives the path, no planner. False keeps it."""
        if not self.follow_client.server_is_ready():
            self.get_logger().warn("explorer: Nav2 follow_path server not ready, route kept", throttle_duration_sec=5.0)
            return False
        from autonomy.explorer import path_yaws
        stamp = self.get_clock().now().to_msg()
        pts = want["path"]
        path = Path()
        path.header = Header(frame_id="odom", stamp=stamp)
        for (x, y), yaw in zip(pts, path_yaws(pts)):
            ps = PoseStamped()
            ps.header = Header(frame_id="odom", stamp=stamp)
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation = yaw_quat(float(yaw))
            path.poses.append(ps)
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = FOLLOW_CONTROLLER_ID
        goal.goal_checker_id = FOLLOW_GOAL_CHECKER_ID
        goal.progress_checker_id = FOLLOW_PROGRESS_CHECKER_ID
        self._start_action(self.follow_client, goal, want)
        return True

    def _start_action(self, client, goal, want):
        send_id = int(want["send_id"])
        self.slot.started(want)
        client.send_goal_async(goal).add_done_callback(lambda f: self._on_goal_response(send_id, f))

    def _cancel_inflight(self):
        """Cancel the action in flight. One not accepted yet is cancelled in _on_goal_response. The slot waits for the answer."""
        c = self.slot.cur
        h = None if c is None else self._handles.get(c["send_id"])
        if h is not None:
            h.cancel_goal_async()

    def _cancel_all_handles(self):
        for h in list(self._handles.values()):
            h.cancel_goal_async()
        self._handles.clear()

    def _on_goal_response(self, send_id, future):
        handle = future.result()
        c = self.slot.cur
        known = c is not None and c["send_id"] == send_id
        if not handle.accepted:
            if known:
                self.slot.finished(send_id)
                self._report_send(send_id, False, "goal rejected by Nav2")
            return
        if not known:                                # forgotten (never answered its cancel) or superseded: it must not drive
            handle.cancel_goal_async()
            return
        self._handles[send_id] = handle
        handle.get_result_async().add_done_callback(lambda f: self._on_goal_result(send_id, f))
        if c["cancel_t"] is not None:                # cancelled while it was being accepted
            handle.cancel_goal_async()
            return
        with self.app.lock:
            self.app.core.ext.accepted(c["seq"])     # from now on /cmd_vel is for this goal

    def _on_goal_result(self, send_id, future):
        self._handles.pop(send_id, None)
        known, ours = self.slot.finished(send_id)
        if not known:
            return
        status = future.result().status
        if ours and status == GoalStatus.STATUS_CANCELED:
            return                                   # we cancelled it ourselves: not a failure
        text = GOAL_STATUS_TEXT.get(status, f"status {status}")
        self._report_send(send_id, status == GoalStatus.STATUS_SUCCEEDED, text)

    def _report_send(self, send_id, ok, text):
        """The result of send `send_id` goes to the core only while it is still the chooser's current send (an old action never counts for a new one)."""
        seq = self.chooser.report(send_id)
        if seq is None:
            return
        with self.app.lock:
            self.app.core.ext.on_result(seq, ok, self.app.core.t_prev or 0.0, text)

    def _tick_costs(self):
        """/terrain/costs: the core's floor map as Nav2 occupancy values (explorer.terrain_costs), on change, at most explorer.terrain_costs.hz.
        FRAME: `odom`. With explorer.odom_source fused, odom -> base_link is the core's own pose (core.ekf.x, _after_tick / _send_tf), and the
        floor map is in the core's frame (internal: x right, y up), so the map's cells are exact in `odom` and need no transform. That holds only
        while the filter is initialised (before, odom -> base_link is the raw odometry): nothing is published until then. A pose jump (tag fix)
        moves odom -> base_link, the map stays where it is; the core itself drops the cells measured since the last fix. Without the floor
        map or the filter this does nothing; an error is logged once and never reaches the drive."""
        try:
            from autonomy.explorer import terrain_cost_grid, terrain_cost_table
            with self.app.lock:
                core = self.app.core
                tr = core.terrain
                if tr is None or tr.classes is None or tr.seen_now is None or not core.ekf.initialised:
                    return
                e = tr.emap
                g = core.grid if core.f["lidar"] else None         # both sensors: walls and tall things the LiDAR sees are added to the floor map
                key = (tr.cls_rev, e.rev, None if g is None else g.rev)
                if key == self._costs_key or tr.classes.shape != (e.ny, e.nx):
                    return
                cls, seen, suspect = tr.classes.copy(), tr.seen_now.copy(), tr.suspect()
                res, ox, oy, nx, ny = float(e.res), float(e.ox), float(e.oy), int(e.nx), int(e.ny)
                solid = None
                if g is not None:
                    from autonomy.terrain.route import sample_mask
                    solid = sample_mask(g.L > g.thresh, g, e)
                trail = [] if core.route is None else list(core.route.trail)
            if trail:                                    # ground the rover stood on is no wall for Nav2 either (as for our route planner)
                from autonomy.terrain import classes as K
                from autonomy.terrain.route import own_track
                own = own_track(trail, cls.shape, res, (ox, oy), float((self.cfg["terrain"].get("route") or {}).get("trail_m", 0.18)))
                cls[own & np.isin(cls, K.IMPASSABLE)] = K.HARSH
            data = terrain_cost_grid(cls, seen, suspect, terrain_cost_table(self.cfg), solid)
            iy, ix = np.nonzero(data >= 100)
            self._costs_wall = np.column_stack([ox + (ix + 0.5) * res, oy + (iy + 0.5) * res])
            m = OccupancyGrid()
            m.header = Header(frame_id="odom", stamp=self.get_clock().now().to_msg())
            m.info.resolution = res
            m.info.width, m.info.height = nx, ny
            m.info.origin.position.x, m.info.origin.position.y = ox, oy
            m.info.origin.orientation.w = 1.0
            m.data = data.ravel().tolist()
            self.pub_costs.publish(m)
            self._costs_key = key
        except Exception as e:                       # noqa: BLE001  the costs are advisory: Nav2 keeps the last map (transient local) or none
            self._log_once("costs", f"explorer: /terrain/costs not published ({e!r}); Nav2 keeps its last floor map or none")

    def _tick_align(self):
        """The map-alignment check (ALIGN line, 1 Hz): RTAB-Map's pose of the rover, the core's own pose and the simulator's truth."""
        with self.app.lock:
            core = self.app.core
            core_pose = [float(v) for v in core.ekf.x[:3]] if core.ekf.initialised else None
            frame = self.app.last_frame
            truth = None if frame is None or frame.truth is None else [float(v) for v in frame.truth[:3]]
        rtab = self._rtab_pose()
        self.align = dict(rtab=None if rtab is None else [round(v, 3) for v in rtab],
                          core=None if core_pose is None else [round(v, 3) for v in core_pose],
                          truth=None if truth is None else [round(v, 3) for v in truth])
        self.get_logger().info("ALIGN " + json.dumps(self.align, allow_nan=False))

    # ------------------------------------------------------------------ IO adapter callbacks
    def _estop(self):
        app = getattr(self, "app", None)
        return bool(app is not None and app.core.estop)

    def _send_arm(self, d):
        """ros_io.RemoteArm -> /rover/arm -> base_node -> the hardware host, which owns the arm board."""
        if hasattr(self, "pub_arm"):
            self.pub_arm.publish(String(data=json.dumps(d)))

    def _publish_cmd(self, cmd, estop):
        """RosIO.apply / emergency_stop -> /drive_cmd. The stamp is the frame the command was made for."""
        frame = getattr(self.app, "last_frame", None) if getattr(self, "app", None) is not None else None
        t = frame.t if frame is not None else (self.frame_t or 0.0)
        m = DriveCommand()
        m.header = Header(frame_id="base_link", stamp=common.stamp(t))
        m.v, m.w = float(cmd.v), float(cmd.w)
        m.estop = bool(estop)
        m.retrace = bool(cmd.retrace)
        m.pivot_clear = bool(cmd.pivot_clear)
        m.pwm_override = int(cmd.pwm_override or 0)
        m.mech_action = cmd.mech_action or ""
        m.mech_seq = int(cmd.mech_seq or 0)
        m.arm_servo = [float(x) for x in (cmd.arm_servo or [])]
        m.arm_speed_dps = float(cmd.arm_speed_dps or 0.0)
        m.reason = str(cmd.reason or "")
        self.last_cmd = cmd
        self.pub_drive.publish(m)

    # ------------------------------------------------------------------ control thread
    def _control(self):
        """Ticks the core on every new state. A tick that raises is handled by App._tick_fail (motors zeroed, loop kept). Anything else
        that raises stops the motors and ends the thread; the node then exits with an error."""
        last = 0.0
        try:
            while not self.stopping:
                if not self.io.ready:
                    self.io.wait(0.05)
                    continue
                fresh = self.io.wait(0.05)
                now = self.now()
                if not fresh and now - last < self.state_timeout:
                    continue
                last = now
                try:
                    self.app.tick()
                except Exception as e:
                    self.app._tick_fail(e)
                self.frame_t = self.app.last_frame.t if self.app.last_frame is not None else self.frame_t
                try:
                    self._after_tick()
                except Exception as e:
                    if not self.stopping:          # a publish during shutdown fails by design: not worth a warning
                        self.get_logger().warn(f"publishing after a tick failed: {e!r}", throttle_duration_sec=5.0)
        except Exception:
            self.fatal = traceback.format_exc()
            try:
                self.io.emergency_stop()
            except Exception:
                pass

    def _after_tick(self):
        frame = self.app.last_frame
        if frame is None:
            return
        t = float(frame.t)
        stamp = common.stamp(t)
        with self.app.lock:
            core = self.app.core
            odom = [float(v) for v in core.hist.x[:3]]
            init = bool(core.ekf.initialised)
            ekf_pose = [float(v) for v in core.ekf.x[:3]] if init else None
        pose = ekf_pose if (self.odom_fused and ekf_pose is not None) else odom     # odom_source: fused = tag-corrected odometry
        self._send_tf(stamp, pose, ekf_pose)
        self._send_odom(stamp, pose)

    def _send_tf(self, stamp, odom, ekf_pose):
        self.tf.sendTransform([self._tf("odom", "base_link", stamp, odom)])
        if self.lidar_only:                          # no RTAB-Map: odom is the arena frame already (odom_fused)
            self.tf.sendTransform([self._tf("map", "odom", stamp, (0.0, 0.0, 0.0))])
            return
        if self.nav == "explorer":                   # RTAB-Map publishes map->odom
            return
        if ekf_pose is not None:
            from autonomy.roslink import map_to_odom
            mo = map_to_odom(ekf_pose, odom)
        else:
            mo = (0.0, 0.0, 0.0)
        self.tf.sendTransform([self._tf("map", "odom", stamp, mo)])

    @staticmethod
    def _tf(parent, child, stamp, pose):
        ts = TransformStamped()
        ts.header.stamp, ts.header.frame_id, ts.child_frame_id = stamp, parent, child
        ts.transform = Transform()
        ts.transform.translation.x, ts.transform.translation.y = float(pose[0]), float(pose[1])
        ts.transform.rotation = yaw_quat(float(pose[2]))
        return ts

    def _send_odom(self, stamp, odom):
        m = Odometry()
        m.header = Header(frame_id="odom", stamp=stamp)
        m.child_frame_id = "base_link"
        m.pose.pose.position.x, m.pose.pose.position.y = float(odom[0]), float(odom[1])
        m.pose.pose.orientation = yaw_quat(float(odom[2]))
        m.twist.twist.linear.x = float(self.last_cmd.v)
        m.twist.twist.angular.z = float(self.last_cmd.w)
        var_floor = float(self.bridge_cfg["odom_var_floor"])
        yaw_var = float(self.bridge_cfg["yaw_std_rad"]) ** 2
        m.pose.covariance = [max(var_floor, 0.0), 0.0, 0.0, 0.0, 0.0, 0.0,
                             0.0, max(var_floor, 0.0), 0.0, 0.0, 0.0, 0.0,
                             0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                             0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                             0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                             0.0, 0.0, 0.0, 0.0, 0.0, yaw_var]
        self.pub_odom.publish(m)

    # ------------------------------------------------------------------ steady timers: map, plan, markers, hazards
    def _tick_map(self):
        with self.app.lock:
            g = self.app.core.grid
            if g is None:
                return
            data = grid_data(g)
            res, ox, oy, nx, ny = float(g.res), float(g.ox), float(g.oy), int(g.nx), int(g.ny)
        m = OccupancyGrid()
        m.header = Header(frame_id="map", stamp=self.get_clock().now().to_msg())
        m.info.resolution = res
        m.info.width, m.info.height = nx, ny
        m.info.origin.position.x, m.info.origin.position.y = ox, oy
        m.info.origin.orientation.w = 1.0
        m.data = data.tolist()
        self.pub_map.publish(m)

    def _tick_plan(self):
        with self.app.lock:
            trace = dict(self.app.core.status.get("trace") or {})
        m = Path()
        m.header = Header(frame_id="map", stamp=self.get_clock().now().to_msg())
        for x, y in trace.get("plan") or []:
            ps = PoseStamped()
            ps.header = m.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            m.poses.append(ps)
        self.pub_plan.publish(m)
        self._goal = trace.get("goal")

    def _tick_markers(self):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        clear = Marker()
        clear.header = Header(frame_id="map", stamp=stamp)
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        bc = self.bridge_cfg
        for k, (mid, m) in enumerate(sorted(self.cfg["markers"].items(), key=lambda kv: int(kv[0]))):
            size = float(m["size_m"])
            arr.markers.append(make_marker(k, "tags", Marker.CUBE, "map", stamp, (m["x"], m["y"], m["center_z"]), m["normal_yaw"],
                                           (0.02, size, size), (1.0, 1.0, 1.0, 0.9)))
            arr.markers.append(make_marker(k, "tag_labels", Marker.TEXT_VIEW_FACING, "map", stamp,
                                           (m["x"], m["y"], float(m["center_z"]) + 0.15), 0.0, (0.0, 0.0, 0.12), (1.0, 1.0, 1.0, 1.0),
                                           text=f"tag {mid}"))
        with self.app.lock:
            items = [dict(it) for it in (self.app.core.obstacles.items if self.app.core.obstacles else [])]
        for k, it in enumerate(items):
            r = float(it.get("r", 0.1))
            crater = it.get("kind") == "crater"
            h = float(bc["crater_height_m"]) if crater else float(bc["obstacle_height_m"]) * (3.0 if it.get("dyn") else 1.0)
            rgba = (0.6, 0.4, 0.2, 0.8) if crater else (0.9, 0.2, 0.2, 0.9)
            arr.markers.append(make_marker(k, "obstacles", Marker.CYLINDER, "map", stamp, (it["x"], it["y"], h / 2.0), 0.0,
                                           (2 * r, 2 * r, h), rgba))
        goal = getattr(self, "_goal", None)
        if goal:
            arr.markers.append(make_marker(0, "goal", Marker.SPHERE, "map", stamp, (goal[0], goal[1], 0.1), 0.0, (0.2, 0.2, 0.2),
                                           (0.1, 0.9, 0.2, 1.0)))
        with self.app.lock:
            core = self.app.core
            err = core.pose_error.ellipse(core.ekf, *core.cfg["ekf"].get("ellipse_levels_m", (0.4, 0.9)))
            yaw = float(core.ekf.x[2]) if core.ekf.initialised else 0.0
        if err:                                      # in base_link: right in explorer mode too, where RTAB-Map owns the map frame
            rgba = {"green": (0.1, 0.8, 0.2, 0.30), "amber": (1.0, 0.65, 0.0, 0.35), "red": (0.95, 0.1, 0.1, 0.40)}[err["level"]]
            arr.markers.append(make_marker(0, "pose_error", Marker.CYLINDER, "base_link", Time().to_msg(), (0.0, 0.0, 0.01), err["th"] - yaw,
                                           (max(2 * err["a"], 0.02), max(2 * err["b"], 0.02), 0.01), rgba))
        self.pub_markers.publish(arr)

    def _tick_hazards(self):
        """Our safety's hazards for Nav2's costmap (topic /hazards). Native / nav2 modes: world points in frame map (the core pose).
        Explorer mode: robot-frame points in frame base_link, because RTAB-Map owns the map frame and its origin is not the core's."""
        explorer = self.nav == "explorer"
        pts, hard = [], []                 # hard: what no map holds (HAZARD_PREFIXES + craters), for the global costmap of a clean map
        with self.app.lock:
            core = self.app.core
            now = core.t_prev or 0.0
            max_age = float((core.cfg.get("safety") or {}).get("extra_max_age_s", 1.0))
            pose = [float(v) for v in core.ekf.x[:3]] if core.ekf.initialised else None
            if pose is not None:
                from autonomy.roslink import to_world
                for name, (t, p) in list(core.safety.extra.items()):
                    if name.startswith(self.hazard_prefixes) and now - t <= max_age and len(p):
                        pts.append(np.asarray(p, float).reshape(-1, 2) if explorer else to_world(pose, p))
                        if name.startswith(HAZARD_PREFIXES):
                            hard.append(pts[-1])
            for it in (core.obstacles.items if core.obstacles else []):
                if it.get("kind") == "crater" and (pose is not None or not explorer):
                    disc = crater_disc(float(it["x"]), float(it["y"]), float(it.get("r", 0.1)))
                    pts.append(to_robot_points(pose, disc) if explorer else disc)
                    hard.append(pts[-1])
        hdr = Header(frame_id="base_link" if explorer else "map", stamp=self.get_clock().now().to_msg())
        for pub, part in ((self.pub_hazards, pts), (self.pub_hard, hard)):
            if pub is None:
                continue
            flat = np.concatenate([np.asarray(p, np.float32).reshape(-1, 2) for p in part]) if part else np.zeros((0, 2), np.float32)
            arr = np.column_stack([flat, np.full(len(flat), HAZARD_Z_M, np.float32)]) if len(flat) else np.zeros((0, 3), np.float32)
            if explorer and pub is self.pub_hazards and self._ring is not None:        # what is gone is taken out of Nav2's hazard_layer again
                arr = np.vstack([arr, self._ring])
            pub.publish(common.make_cloud(hdr, ("x", "y", "z"), arr))

    # ------------------------------------------------------------------ GUI topics (as ros/wrapper_node.py)
    def _on_gui_heartbeat(self, msg):
        self.bridge.handle_heartbeat(msg.data)

    def _on_gui_command(self, msg):
        ack = self.bridge.handle_command(msg.data)
        text = self.bridge.ack_text(ack)
        self.gui_pub_ack.publish(String(data=text))
        self.bridge.note_sent(len(text))

    def _tick_gui_guard(self):
        self.bridge.step()

    def _tick_gui_telemetry(self):
        text = self.bridge.telemetry()
        self.gui_pub_tel.publish(String(data=text))
        self.bridge.note_sent(len(text))

    def _tick_gui_world(self):
        text = self.bridge.world()
        if text is not None:
            self.gui_pub_world.publish(String(data=text))
            self.bridge.note_sent(len(text))

    def _tick_gui_camera(self):
        jpg = self.bridge.camera_jpeg()
        if jpg is None:
            return
        m = CompressedImage()
        m.header = Header(frame_id="camera", stamp=self.get_clock().now().to_msg())
        m.format = "jpeg"
        m.data = array.array("B", jpg)
        self.gui_pub_cam.publish(m)
        self.bridge.note_sent(len(jpg))

    def _gui_report(self):
        kbps = self.bridge.link_kbps()
        limit = float(self.ros_cfg["max_link_kbps"])
        log = self.get_logger().warn if kbps > 0.8 * limit else self.get_logger().info
        log(f"GUI payload {kbps:.0f} kbps (limit {limit:.0f})")

    # ------------------------------------------------------------------ shutdown
    def shutdown_brain(self):
        self.stopping = True
        self.control.join(timeout=2.0)
        try:
            self.app.io.emergency_stop()
        except Exception:
            pass
        self.app.shutdown()


def main(argv=None):
    rclpy.init(args=argv)
    node = BrainNode()
    code = 0
    executor = SingleThreadedExecutor()
    executor.add_node(node)                 # added once: rclpy.spin_once(node) would rebuild the wait set for every message
    try:
        while rclpy.ok() and node.control.is_alive():
            executor.spin_once(timeout_sec=0.1)
        if node.fatal:
            node.get_logger().error("control loop died, rover stopped:\n" + node.fatal)
            code = 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown_brain()
        node._stop_fast()
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
