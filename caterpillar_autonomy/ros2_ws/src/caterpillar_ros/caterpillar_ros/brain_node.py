"""brain_node: the autonomy core (App + adapters/ros_io.py) inside ROS 2. It is the only node that thinks; the device nodes only move data.

Inputs (subscriptions) -> RosIO:  /rover/state, /imu/raw, /scan_points, /camera/image_raw/compressed (+ /camera/factory_info,
/camera/sim_detections), /camera/depth/image_rect_raw (+ /camera/depth/camera_info).
Outputs: /drive_cmd (the core's command; the base node forwards it, the hardware host's motor gate is the last check),
TF odom->base_link (odometry, never jumps) and map->odom (pose-filter correction), /odom, and the GUI topics (the same ones
ros/wrapper_node.py publishes: telemetry, world, camera, ack; commands and heartbeat come in).
Map / plan / markers / hazards are published at a steady-clock rate.

nav == "native": the core's own navigator drives the rover. nav == "nav2": Nav2 drives; its /cmd_vel goes in as the core's drive override
(the core's SafetySupervisor stays the last check), and GUI start / stop go to mission_node over /mission/command.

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
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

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
HAZARD_PREFIXES = ("crater", "depth", "edge", "fence", "yolo", "monodepth")
HAZARD_Z_M = 0.2
DETECT_MATCH_S = 1e-6          # a detection message and its image carry the same time (rounding of the stamp only)
MAP_HZ, PLAN_HZ, MARKER_HZ, HAZARD_HZ, GUARD_HZ = 2.0, 2.0, 2.0, 5.0, 10.0
TERRAIN_HZ = 1.0
NAV2_GOAL_TTL_S = 0.4          # Nav2 cmd_vel: each command drives this long (the core's own clamp applies on top)


def yaw_quat(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def crater_disc(x, y, r, spacing=0.1):
    """Filled disc of points (world, metres) for a crater footprint: a grid `spacing` apart, inside radius r."""
    k = np.arange(-r, r + spacing / 2, spacing)
    X, Y = np.meshgrid(k, k)
    keep = X * X + Y * Y <= r * r
    return np.stack([x + X[keep], y + Y[keep]], axis=1)


def grid_data(grid):
    """OccupancyGrid cells from the core's grid: 100 occupied (evidence, prior, blind or terrain), 0 free, -1 unknown."""
    occ = (grid.L > grid.thresh) | grid.prior | grid.blind | grid.terrain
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
        self._app = app
        self._publish_mission = publish_mission

    def command(self, name, arg=None):
        if name in ("start", "retry"):
            if self._app.core.estop or (self._app.last_frame is not None and self._app.last_frame.manual):
                self._app.core._event("Nav2 start refused: manual control or E-stop is active", "WARN", "mission")
                return False
            self._publish_mission("start")
            return True
        if name == "drive_waypoint":
            from autonomy.mission import validate_plan
            waypoint = str(arg)
            with self._app.lock:
                c = self._app.core
                fr = self._app.last_frame
                if c.estop or (fr is not None and fr.manual):
                    c._event(f"Nav2 waypoint {waypoint}: refused (manual control or E-stop is active)", "WARN", "mission")
                    return False
                errors = validate_plan(self._app.cfg, [dict(kind="goto_waypoint", target=f"w:{waypoint}")])
                if errors:
                    c._event(f"Nav2 waypoint {waypoint}: refused: " + "; ".join(e["msg"] for e in errors), "WARN", "mission")
                    return False
            self._publish_mission(f"waypoint:{waypoint}")
            return True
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
        if self.nav not in ("native", "nav2"):
            raise ValueError(f"nav must be native or nav2, got {self.nav!r}")
        cfg, ov, lc = common.load_for(self.source, stage)
        self.lc = lc
        stride = max(1, int(cfg["depth"]["stride"]) // max(1, int(lc["depth_stride"])))     # the camera node sent it reduced
        web = bool(self.get_parameter("dashboard").value)
        ov.setdefault("depth", {})["stride"] = cfg["depth"]["stride"] = stride              # in `ov` too: a dashboard rebuild keeps them
        ov["dashboard"] = {"enabled": web}
        cfg["dashboard"]["enabled"] = web
        self.cfg = cfg
        self.ros_cfg = cfg["ros"]                  # GUI bridge settings (ros: block)
        self.bridge_cfg = cfg["ros_bridge"]        # drawing / odometry settings (ros_bridge: block)
        self.state_timeout = float(lc["state_timeout_s"])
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
        self.io = RosIO(cfg, self._publish_cmd, estop_state=self._estop, state_timeout_s=self.state_timeout,
                        stream_timeouts=lc["stream_timeout_s"], log=lambda m: self.get_logger().info(m),
                        real_rover=self.source == "hw")
        self.app = App(cfg, self.io, profile=cfg["profile"], overrides=ov)
        if self.nav == "nav2" and self.app.core.terrain is None:
            raise RuntimeError("Nav2 requires the global terrain runtime; enable depth and terrain in the active profile")
        self._wire()
        self._start_dashboard(web)
        self.control = threading.Thread(target=self._control, daemon=True, name="control")
        self.control.start()
        self.get_logger().info(f"brain up: source {self.source}, nav {self.nav}, stage {self.cfg['stage']}; "
                               f"depth {bool(self.cfg['features'].get('depth'))}, global terrain {'on' if self.app.core.terrain else 'off'}; "
                               "waiting for the first state. Nothing moves until GUI Start.")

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
        self.pub_odom = self.create_publisher(Odometry, "/odom", RELIABLE5)
        self.pub_map = self.create_publisher(OccupancyGrid, "/map", MAP_QOS)
        self.pub_terrain_cost = self.create_publisher(OccupancyGrid, "/terrain/costmap", MAP_QOS)
        self.pub_terrain_reason = self.create_publisher(OccupancyGrid, "/terrain/reason", MAP_QOS)
        self.pub_terrain_surface = self.create_publisher(PointCloud2, "/terrain/elevation", RELIABLE2)
        self.pub_plan = self.create_publisher(Path, "/plan", RELIABLE5)
        self.pub_markers = self.create_publisher(MarkerArray, "/markers", RELIABLE5)
        self.pub_hazards = self.create_publisher(PointCloud2, "/hazards", RELIABLE2)   # reliable serves both kinds of subscriber (RViz, costmaps)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(RoverState, "/rover/state", self._on_state, RELIABLE)
        self.create_subscription(ImuRaw, "/imu/raw", self._on_imu, RELIABLE100)
        self.create_subscription(PointCloud2, "/scan_points", self._on_scan, RELIABLE5)
        self.create_subscription(CompressedImage, "/camera/image_raw/compressed", self._on_image, RELIABLE2)
        self.create_subscription(CameraInfo, "/camera/factory_info", self._on_factory, RELIABLE)
        self.create_subscription(String, "/camera/sim_detections", self._on_detections, RELIABLE)
        self.create_subscription(Image, "/camera/depth/image_rect_raw", self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera/depth/camera_info", self._on_depth_info, qos_profile_sensor_data)
        self.create_subscription(String, "/ai/hint", self._on_hint, RELIABLE5)
        self.create_timer(1.0 / MAP_HZ, self._tick_map, clock=STEADY)
        if self.nav == "nav2":
            self.create_timer(1.0 / TERRAIN_HZ, self._tick_terrain, clock=STEADY)
        if self.nav == "native":                      # in nav2 mode /plan is Nav2's planner's
            self.create_timer(1.0 / PLAN_HZ, self._tick_plan, clock=STEADY)
        self.create_timer(1.0 / MARKER_HZ, self._tick_markers, clock=STEADY)
        self.create_timer(1.0 / HAZARD_HZ, self._tick_hazards, clock=STEADY)
        self._wire_gui()
        if self.nav == "nav2":
            self.pub_mission = self.create_publisher(String, "/mission/command", RELIABLE5)
            self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, RELIABLE5)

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

    # ------------------------------------------------------------------ IO adapter callbacks
    def _estop(self):
        app = getattr(self, "app", None)
        return bool(app is not None and app.core.estop)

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
                now = time.monotonic()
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
        self._send_tf(stamp, odom, ekf_pose)
        self._send_odom(stamp, odom)

    def _send_tf(self, stamp, odom, ekf_pose):
        self.tf.sendTransform([self._tf("odom", "base_link", stamp, odom)])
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

    def _tick_terrain(self):
        """Publish the world-frame elevation surface plus its graded Nav2 costmap overlay."""
        from .nav2_terrain import elevation_points, terrain_costs, terrain_reasons
        with self.app.lock:
            terrain = getattr(self.app.core, "terrain", None)
            if terrain is None:
                return
            emap = terrain.emap
            data = terrain_costs(terrain)
            reasons = terrain_reasons(terrain)
            stride = int((self.cfg.get("ros_bridge") or {}).get("terrain_stride", 2))
            points = elevation_points(emap, stride)
            res, ox, oy, nx, ny = float(emap.res), float(emap.ox), float(emap.oy), int(emap.nx), int(emap.ny)
        stamp = self.get_clock().now().to_msg()
        m = OccupancyGrid()
        m.header = Header(frame_id="map", stamp=stamp)
        m.info.resolution = res
        m.info.width, m.info.height = nx, ny
        m.info.origin.position.x, m.info.origin.position.y = ox, oy
        m.info.origin.orientation.w = 1.0
        m.data = data.ravel().tolist()
        self.pub_terrain_cost.publish(m)
        r = OccupancyGrid()
        r.header = Header(frame_id="map", stamp=stamp)
        r.info.resolution = res
        r.info.width, r.info.height = nx, ny
        r.info.origin.position.x, r.info.origin.position.y = ox, oy
        r.info.origin.orientation.w = 1.0
        r.data = reasons.ravel().tolist()
        self.pub_terrain_reason.publish(r)
        self.pub_terrain_surface.publish(common.make_cloud(Header(frame_id="map", stamp=stamp), ("x", "y", "z"), points))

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
        self.pub_markers.publish(arr)

    def _tick_hazards(self):
        pts = []
        with self.app.lock:
            core = self.app.core
            now = core.t_prev or 0.0
            max_age = float((core.cfg.get("safety") or {}).get("extra_max_age_s", 1.0))
            if core.ekf.initialised:
                pose = [float(v) for v in core.ekf.x[:3]]
                from autonomy.roslink import to_world
                for name, (t, p) in list(core.safety.extra.items()):
                    if name.startswith(HAZARD_PREFIXES) and now - t <= max_age and len(p):
                        pts.append(to_world(pose, p))
            for it in (core.obstacles.items if core.obstacles else []):
                if it.get("kind") == "crater":
                    pts.append(crater_disc(float(it["x"]), float(it["y"]), float(it.get("r", 0.1))))
        flat = np.concatenate([np.asarray(p, np.float32).reshape(-1, 2) for p in pts]) if pts else np.zeros((0, 2), np.float32)
        arr = np.column_stack([flat, np.full(len(flat), HAZARD_Z_M, np.float32)]) if len(flat) else np.zeros((0, 3), np.float32)
        self.pub_hazards.publish(common.make_cloud(Header(frame_id="map", stamp=self.get_clock().now().to_msg()), ("x", "y", "z"), arr))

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
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
