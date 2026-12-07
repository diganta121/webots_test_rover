#!/usr/bin/env python3
"""Jetson side: run the autonomy stack and expose it over ROS 2 (Jazzy). See ros/README.md and docs/ROS_GUI_PLAN.md.

    python3 -m ros.wrapper_node --source sim                        # kinematic simulator (dev machine, phase 1-2)
    python3 -m ros.wrapper_node --source real --stage 5             # the REAL rover: wheels up, power cut-off in reach!

Run from caterpillar_autonomy/ with ROS sourced (`source /opt/ros/jazzy/setup.bash`) and the venv made with
--system-site-packages (ros/setup/install_ubuntu.sh does both). The rover never starts moving by itself: a GUI must send `start` or
`attempt_start` over a live heartbeat. There is no --autostart here on purpose.

This file only moves strings between DDS and ros/bridge.py (all the rules are in guard.py / bridge.py and tested without ROS).
"""
import argparse
import os
import sys
import threading
import time
import traceback

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from autonomy.app import App  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from ros import messages as M  # noqa: E402
from ros.bridge import Bridge  # noqa: E402
from ros.rosutil import QOS, apply_domain_id  # noqa: E402


class WrapperNode(Node):
    def __init__(self, app, ros_cfg):
        super().__init__("caterpillar_wrapper")
        self.app = app
        self.cfg = ros_cfg
        self.bridge = Bridge(app, ros_cfg)
        ns = ros_cfg["namespace"]
        self.pub_tel = self.create_publisher(String, M.topic(ns, M.TOPIC_TELEMETRY), QOS["telemetry"])
        self.pub_world = self.create_publisher(String, M.topic(ns, M.TOPIC_WORLD), QOS["world"])
        self.pub_cam = self.create_publisher(CompressedImage, M.topic(ns, M.TOPIC_CAMERA), QOS["camera"])
        self.pub_ack = self.create_publisher(String, M.topic(ns, M.TOPIC_ACK), QOS["ack"])
        self.create_subscription(String, M.topic(ns, M.TOPIC_COMMAND), self._on_command, QOS["command"])
        self.create_subscription(String, M.topic(ns, M.TOPIC_HEARTBEAT), self._on_heartbeat, QOS["heartbeat"])
        self.create_timer(1.0 / float(ros_cfg["telemetry_hz"]), self._tick_telemetry)
        self.create_timer(1.0 / float(ros_cfg["world_hz"]), self._tick_world)
        self.create_timer(1.0 / float(ros_cfg["camera_hz"]), self._tick_camera)
        self.create_timer(0.1, self._tick_guard)                     # link loss and end-of-attempt are checked at 10 Hz
        self.create_timer(float(ros_cfg["report_log_s"]), self._report)
        self.get_logger().info(f"wrapper up on {ns}; domain {os.environ.get('ROS_DOMAIN_ID')}; waiting for the GUI heartbeat. "
                               f"Nothing moves until a GUI sends start.")

    # ------------------------------------------------------------------ subscriptions
    def _on_heartbeat(self, msg):
        self.bridge.handle_heartbeat(msg.data)

    def _on_command(self, msg):
        ack = self.bridge.handle_command(msg.data)
        text = self.bridge.ack_text(ack)
        self.pub_ack.publish(String(data=text))
        self.bridge.note_sent(len(text))
        if not ack["accepted"]:
            self.get_logger().warn(f"command refused: {ack['cmd']} ({ack['reason']})")

    # ------------------------------------------------------------------ timers
    def _tick_guard(self):
        self.bridge.step()

    def _tick_telemetry(self):
        text = self.bridge.telemetry()
        self.pub_tel.publish(String(data=text))
        self.bridge.note_sent(len(text))

    def _tick_world(self):
        text = self.bridge.world()
        if text is not None:
            self.pub_world.publish(String(data=text))
            self.bridge.note_sent(len(text))

    def _tick_camera(self):
        jpg = self.bridge.camera_jpeg()
        if jpg is None:
            return
        m = CompressedImage()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "camera"
        m.format = "jpeg"
        m.data = jpg
        self.pub_cam.publish(m)
        self.bridge.note_sent(len(jpg))

    def _report(self):
        kbps = self.bridge.link_kbps()
        limit = float(self.cfg["max_link_kbps"])
        log = self.get_logger().warn if kbps > 0.8 * limit else self.get_logger().info
        log(f"payload rate {kbps:.0f} kbps (limit {limit:.0f}); link ok: {self.bridge.guard.link_ok(self.bridge.clock())}")


def build_app(args):
    ov = {}
    if args.source == "sim":
        from autonomy.sim.kinsim import SimIO
        if args.clean:
            ov["sim"] = {"obstacles": [], "craters": []}
        ov["dashboard"] = {"enabled": False}
        cfg = load_config(profile="webots", stage=args.stage if args.stage is not None else 6, overrides=ov)
        return App(cfg, SimIO(cfg, seed=args.seed), profile="webots", overrides=ov)
    from adapters.hardware import HardwareIO
    ov = {"hardware": {}, "dashboard": {"enabled": False}}
    for flag, key in ((args.motor_port, "motor_port"), (args.lidar, "lidar_port"), (args.imu_port, "imu_port"), (args.mech_port, "mechanism_port")):
        if flag:
            ov["hardware"][key] = flag
    if args.camera is not None:
        ov["hardware"]["camera_index"] = args.camera
    if args.camera_source:
        ov["camera"] = {"source": args.camera_source}
    for flag, key in ((args.depth, "depth"), (args.yolo, "yolo"), (args.vo, "vo")):
        if flag:
            ov[key] = {"enabled": True}
    cfg = load_config(profile="hardware", stage=args.stage, overrides=ov)
    io = HardwareIO(cfg).connect()
    for p in io.problems:
        print("[warn]", p, flush=True)
    return App(cfg, io, profile=cfg["profile"], overrides=ov)


class ControlThread(threading.Thread):
    """Runs the control loop. If it ever dies the rover is stopped and the node shuts down: nothing may keep driving on a dead loop."""

    def __init__(self, app, source, speed, dt):
        super().__init__(daemon=True, name="control")
        self.app, self.source, self.speed, self.dt = app, source, speed, dt
        self.error = None
        self._stop_flag = False

    def run(self):
        try:
            if self.source == "sim":
                io = self.app.io
                while not self._stop_flag:
                    t0 = time.time()
                    io.advance(self.dt)
                    self.app.tick()
                    time.sleep(max(0.0, self.dt / self.speed - (time.time() - t0)))
            else:
                self.app.run_forever()
        except Exception:
            self.error = traceback.format_exc()
        finally:
            try:
                self.app.io.emergency_stop()
            except Exception:
                pass

    def stop(self):
        self._stop_flag = True
        self.app._run = False


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", choices=["sim", "real"], default="sim")
    ap.add_argument("--stage", type=int, default=None)
    ap.add_argument("--speed", type=float, default=1.0, help="sim only: run faster than real time")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--clean", action="store_true", help="sim only: no rocks or craters")
    ap.add_argument("--motor-port"), ap.add_argument("--lidar"), ap.add_argument("--imu-port"), ap.add_argument("--mech-port")
    ap.add_argument("--camera", type=int, default=None)
    ap.add_argument("--camera-source", choices=["webcam", "realsense"], default=None)
    ap.add_argument("--depth", action="store_true"), ap.add_argument("--yolo", action="store_true"), ap.add_argument("--vo", action="store_true")
    ap.add_argument("--hz", type=float, default=None, help="real only: control loop rate")
    args = ap.parse_args(argv)

    app = build_app(args)
    ros_cfg = app.cfg["ros"]
    apply_domain_id(ros_cfg)
    if args.hz and args.source == "real":
        app.set_control_hz(args.hz, persist=False)
    ctl = ControlThread(app, args.source, args.speed, dt=0.05)
    ctl.start()
    rclpy.init()
    node = WrapperNode(app, ros_cfg)
    try:
        while rclpy.ok() and ctl.is_alive():
            rclpy.spin_once(node, timeout_sec=0.1)
        if ctl.error:
            node.get_logger().error("control loop died, rover stopped:\n" + ctl.error)
    except KeyboardInterrupt:
        pass
    finally:
        ctl.stop()
        try:
            app.io.emergency_stop()
        except Exception:
            pass
        app.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 1 if ctl.error else 0


if __name__ == "__main__":
    sys.exit(main())
