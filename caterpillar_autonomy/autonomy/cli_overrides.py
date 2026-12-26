"""The command-line flags that shape the configuration, shared by main_real.py and tools/rover_preflight.py.

The preflight must judge the SAME configuration the rover is about to start with, so both tools build their code overrides here:
paste the flags of `python main_real.py ...` after `python tools/rover_preflight.py` and the check runs on exactly that setup.
Standard library only (no stack imports)."""
import os

MODES = ("debug", "competition")           # autonomy.mode values (recovery.py: anything but "competition" behaves as debug)


def add_config_args(ap):
    """Add the flags that change the configuration (everything but run-time switches such as --autostart / --record / --hz)."""
    ap.add_argument("--stage", type=int, default=None)
    ap.add_argument("--profile", default="hardware")
    ap.add_argument("--bot", default=None, help="another robot of robot.yaml `bots:`, e.g. testbot (default: the rover)")
    ap.add_argument("--mode", choices=MODES, default=None,
                    help="autonomy.mode: debug = a fault stops and waits for you (use for first runs), competition = bounded self-recovery "
                         "(default: autonomy.mode in config/robot.yaml)")
    ap.add_argument("--motor-port"), ap.add_argument("--lidar"), ap.add_argument("--imu-port"), ap.add_argument("--mech-port")
    ap.add_argument("--camera", type=int, default=None, help="webcam index")
    ap.add_argument("--camera-source", choices=["webcam", "realsense"], default=None)
    ap.add_argument("--depth", action="store_true", help="enable the depth camera (RealSense)")
    ap.add_argument("--yolo", action="store_true", help="enable YOLO rock / crater detection")
    ap.add_argument("--vo", action="store_true", help="enable visual odometry (measured; see vo.use_for_odometry)")
    ap.add_argument("--host", default=None, help="dashboard bind address, e.g. 0.0.0.0 for phone access")
    ap.add_argument("--no-walls", action="store_true", help="competition run: the arena walls are used for nothing (CAC 2027 autonomy rules 3 and 4)")
    ap.add_argument("--port", type=int, default=None, help="dashboard port (default 8765; another one when a simulator run uses it)")
    ap.add_argument("--telemetry", action="store_true", help="stream the data to ground stations (telemetry.* in robot.yaml, TELEMETRY.md)")
    ap.add_argument("--telemetry-host", default=None, help="telemetry bind address (default 127.0.0.1; 0.0.0.0 = the LAN, trusted network only)")
    ap.add_argument("--telemetry-port", type=int, default=None)
    ap.add_argument("--no-dashboard", action="store_true", help="no local web dashboard (use with --telemetry and ground_station.py)")
    return ap


def overrides_from_args(a):
    """Parsed flags -> the `overrides` dict of autonomy.config.load_config."""
    if getattr(a, "bot", None):
        os.environ["CATERPILLAR_BOT"] = a.bot                # read by load_config, also in every later reload and child process
    if getattr(a, "no_walls", False):
        os.environ["CATERPILLAR_NO_WALLS"] = "1"
    ov = {"hardware": {}, "dashboard": {}}
    if a.motor_port:
        ov["hardware"]["motor_port"] = a.motor_port
    if a.lidar:
        ov["hardware"]["lidar_port"] = a.lidar
    if a.imu_port:
        ov["hardware"]["imu_port"] = a.imu_port
    if a.mech_port:
        ov["hardware"]["mechanism_port"] = a.mech_port
    if a.camera is not None:
        ov["hardware"]["camera_index"] = a.camera
    if a.host:
        ov["dashboard"]["host"] = a.host
    if getattr(a, "port", None):
        ov["dashboard"]["port"] = a.port
    if a.telemetry or a.telemetry_host or a.telemetry_port:
        ov.setdefault("telemetry", {})["enabled"] = True
    if a.telemetry_host:
        ov["telemetry"]["host"] = a.telemetry_host
    if a.telemetry_port:
        ov["telemetry"]["port"] = a.telemetry_port
    if a.no_dashboard:
        ov.setdefault("dashboard", {})["enabled"] = False
    if a.camera_source:
        ov["camera"] = {"source": a.camera_source}
    if a.mode:
        ov["autonomy"] = {"mode": a.mode}
    for flag, key in ((a.depth, "depth"), (a.yolo, "yolo"), (a.vo, "vo")):
        if flag:
            ov[key] = {"enabled": True}
    return ov
