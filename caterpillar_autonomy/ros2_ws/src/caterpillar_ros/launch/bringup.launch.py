"""Bring up the Caterpillar rover's ROS 2 stack.

    ros2 launch caterpillar_ros bringup.launch.py source:=sim                 # kinematic simulator (io_server.py --source sim running)
    ros2 launch caterpillar_ros bringup.launch.py source:=webots              # Webots (its controller runs the IoServer)
    ros2 launch caterpillar_ros bringup.launch.py source:=hw stage:=5 nav:=nav2   # the REAL rover: wheels up, power cut-off in reach

Arguments: source (sim | webots | hw, default sim), nav (native | nav2 | explorer, default explorer), rviz (true), gui (true), stage (-1 = default).
    ros2 launch caterpillar_ros bringup.launch.py source:=sim nav:=explorer    # RTAB-Map maps, Nav2 drives, the brain picks the goals
use_sim_time is true for sim and webots (the /clock comes from the source), false for hw. Every node gets it.

Nodes: base, lidar, imu, camera, depth_cloud, brain (always); the robot description (caterpillar_description, when it is installed);
RViz and the operator GUI (ros.gui, run from the stack folder); nav == native: a costmap for RViz only + its lifecycle manager;
nav == nav2: nav2.launch.py and mission_node. nav == explorer: explorer.launch.py (RTAB-Map + Nav2), no mission_node. If the base or the brain node exits, the whole launch shuts down; in nav2 mode also when the mission node exits, and in nav2 and explorer mode when depth_cloud, the robot
state publisher or any Nav2 server exits. A dead lidar / imu / camera node is caught by the hardware host (motors stop at once). RViz,
its display costmap and the GUI are viewers: their death does not stop an autonomy run.

The stack folder is taken from the CATERPILLAR_STACK environment variable (the start script exports it).
"""
import os
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SOURCES = ("sim", "webots", "hw")
NAVS = ("native", "nav2", "explorer")
DRIVEN_NAVS = ("nav2", "explorer")            # modes in which a planner (Nav2) drives the rover


def share_of(package):
    try:
        return get_package_share_directory(package)
    except PackageNotFoundError:
        return None


def brain_yolo_env(stack):
    """Expose the optional isolated YOLO environment only to brain_node, never all ROS processes."""
    if not stack:
        return None
    venv = os.environ.get("CATERPILLAR_YOLO_ENV", os.path.join(os.path.expanduser("~"), ".local", "share", "caterpillar-yolo"))
    site = os.path.join(venv, "lib", f"python{sys.version_info.major}.{sys.version_info.minor}", "site-packages")
    if not os.path.isdir(site):
        return None
    paths = [p for p in os.environ.get("PYTHONPATH", "").split(os.pathsep) if p]
    if paths and "caterpillar-pylib" in paths[0]:
        paths.insert(1, site)              # keep the stack's compatible OpenCV ahead of the YOLO venv
    else:
        paths.insert(0, site)
    return {"PYTHONPATH": os.pathsep.join(paths)}


def device_node(name, exe, params, shutdown_on_exit=False, additional_env=None, respawn=False, respawn_delay=1.0):
    kw = dict(package="caterpillar_ros", executable=exe, name=name, output="screen", parameters=params)
    if shutdown_on_exit:
        kw["on_exit"] = EmitEvent(event=Shutdown(reason=f"{name} exited: the rover's ROS stack is down"))
    if respawn:
        kw.update(respawn=True, respawn_delay=float(respawn_delay))
    if additional_env:
        kw["additional_env"] = additional_env
    return Node(**kw)


def build(context):
    source = LaunchConfiguration("source").perform(context)
    nav = LaunchConfiguration("nav").perform(context)
    if source not in SOURCES:
        raise ValueError(f"source must be one of {SOURCES}, got {source!r}")
    if nav not in NAVS:
        raise ValueError(f"nav must be one of {NAVS}, got {nav!r}")
    stage = int(LaunchConfiguration("stage").perform(context))
    use_sim = source in ("sim", "webots")
    rviz = LaunchConfiguration("rviz").perform(context) == "true"
    gui = LaunchConfiguration("gui").perform(context) == "true"
    common = dict(source=source, stage=stage, use_sim_time=use_sim)
    stack = os.environ.get("CATERPILLAR_STACK", "")
    actions = [LogInfo(msg=f"caterpillar: source {source}, nav {nav}, stage {stage}, use_sim_time {use_sim}")]

    actions.append(device_node("base_node", "base_node", [common], shutdown_on_exit=True))
    actions.append(device_node("lidar_node", "lidar_node", [common], respawn=True, respawn_delay=1.0))
    actions.append(device_node("imu_node", "imu_node", [common], respawn=True, respawn_delay=1.0))
    # explorer: RTAB-Map needs a colour-like image registered to the depth (/camera/registered/*), published only in that mode
    actions.append(device_node("camera_node", "camera_node", [dict(common, registered_gray=(nav == "explorer"))]))
    drives = nav in DRIVEN_NAVS                   # nav2 and explorer: a planner drives the rover, the depth cloud is its obstacle input
    # Nav2 sees through it. nav2: its loss ends the run. explorer: only Nav2's obstacle layer uses it; brain_node reads the depth pictures itself (floor map, safety),
    # so it is started again and the rover drives on. A dead camera is another matter: then the core holds the rover (core._depth_stale).
    actions.append(device_node("depth_cloud_node", "depth_cloud_node", [common], shutdown_on_exit=nav == "nav2", respawn=nav == "explorer"))
    web = LaunchConfiguration("dashboard").perform(context) == "true"
    actions.append(device_node("brain_node", "brain_node", [dict(common, nav=nav, dashboard=web)], shutdown_on_exit=True,
                               additional_env=brain_yolo_env(stack)))

    desc = share_of("caterpillar_description")
    if desc is not None:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(desc, "launch", "description.launch.py")),
            launch_arguments={"source": source, "use_sim_time": str(use_sim).lower(), "critical": str(nav == "nav2").lower()}.items()))
    else:
        actions.append(LogInfo(msg="caterpillar_description is not installed: no robot model in RViz or TF from the model"))

    if rviz:
        cfg = os.path.join(desc, "rviz", "rover.rviz") if desc is not None else None
        args = ["-d", cfg] if cfg and os.path.exists(cfg) else []
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="screen", arguments=args,
                            parameters=[{"use_sim_time": use_sim}]))

    if gui:
        if stack:
            actions.append(ExecuteProcess(cmd=["python3", "-u", "-m", "ros.gui"], cwd=stack, output="screen", name="operator_gui"))
        else:
            actions.append(LogInfo(msg="gui:=true needs CATERPILLAR_STACK; the operator GUI is not started"))

    if nav == "native":
        actions += native_costmap(source, stage, use_sim)
    elif nav == "nav2":
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share_of("caterpillar_ros"), "launch", "nav2.launch.py")),
            launch_arguments={"source": source, "stage": str(stage), "use_sim_time": str(use_sim).lower()}.items()))
        actions.append(device_node("mission_node", "mission_node", [common], shutdown_on_exit=True))   # Nav2 must not drive on without it
    else:                                         # explorer: RTAB-Map + Nav2 drive; our brain picks the goals (no mission_node)
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share_of("caterpillar_ros"), "launch", "explorer.launch.py")),
            launch_arguments={"source": source, "stage": str(stage), "use_sim_time": str(use_sim).lower()}.items()))
    return actions


def native_costmap(source, stage, use_sim):
    """RViz-only local costmap (STVL + LiDAR) and the lifecycle manager that starts it. The rover is not driven from it."""
    from caterpillar_ros import params
    from caterpillar_ros.common import load_for
    cfg, _ov, _lc = load_for(source, stage)
    template = os.path.join(share_of("caterpillar_ros"), "config", "costmap_viz.yaml")
    path = params.fill_file(template, params.values(cfg, use_sim))
    return [
        Node(package="nav2_costmap_2d", executable="nav2_costmap_2d", namespace="local_costmap", name="local_costmap", output="screen",
             parameters=[path]),
        # bond_timeout 0: this costmap is for RViz only. It waits for the odom transform, which the brain makes after the first state
        # from the hardware host; a slower start must not abort the bring-up (the bond check would, after 4 s).
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", namespace="local_costmap", name="lifecycle_manager_viz",
             output="screen",
             parameters=[{"use_sim_time": use_sim, "autostart": True, "node_names": ["local_costmap"], "bond_timeout": 0.0}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="sim", description="sim | webots | hw"),
        DeclareLaunchArgument("nav", default_value="explorer", description="native | nav2 | explorer"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("dashboard", default_value="true", description="the calibration website at http://127.0.0.1:8765"),
        DeclareLaunchArgument("stage", default_value="-1", description="-1 = the source's default stage"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="set by source; kept for included launch files"),
        OpaqueFunction(function=build),
    ])
