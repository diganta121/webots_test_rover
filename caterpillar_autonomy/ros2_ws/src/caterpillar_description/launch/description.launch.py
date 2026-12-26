"""Robot description for RViz and TF: runs xacro on urdf/rover.urdf.xacro and starts robot_state_publisher.

    ros2 launch caterpillar_description description.launch.py source:=sim
    ros2 launch caterpillar_description description.launch.py source:=hw use_sim_time:=false

source:        sim | webots | hw. hw uses the hardware profile of robot.yaml, the others the webots profile.
use_sim_time:  true | false (default false)

The sensor poses are NOT typed here: they come from the stack's config/robot.yaml, the same numbers the autonomy uses:
    lidar.x_m, lidar.y_m, lidar.yaw_deg       laser frame
    ros_bridge.lidar_z_m                      laser height
    camera.x_m, camera.y_m, camera.z_m, camera.pitch_deg, camera.yaw_deg   camera_link
The stack folder comes from the environment variable CATERPILLAR_STACK (scripts/rover.sh sets it).
"""
import math
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.actions import EmitEvent
from launch.events import Shutdown
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = "caterpillar_description"
STACK_ENV = "CATERPILLAR_STACK"
SOURCES = ("sim", "webots", "hw")


def stack_config(source):
    """The stack's config (robot.yaml + profile overlay), read the same way the autonomy reads it. No ROS import."""
    stack = os.environ.get(STACK_ENV, "")
    if not os.path.isfile(os.path.join(stack, "autonomy", "config.py")):
        raise RuntimeError(f"{STACK_ENV} must be the caterpillar_autonomy folder (got {stack!r}); scripts/rover.sh sets it")
    if stack not in sys.path:
        sys.path.insert(0, stack)
    from autonomy.config import load_config
    return load_config(profile="hardware" if source == "hw" else "webots")


def sensor_arguments(cfg):
    """xacro arguments for the sensor frames (metres and radians)."""
    lid, cam, rb, rear = cfg["lidar"], cfg["camera"], cfg["ros_bridge"], cfg["camera_rear"]
    pairs = [
        ("lidar_x", lid["x_m"]), ("lidar_y", lid["y_m"]), ("lidar_z", rb["lidar_z_m"]), ("lidar_yaw", math.radians(lid["yaw_deg"])),
        ("cam_x", cam["x_m"]), ("cam_y", cam["y_m"]), ("cam_z", cam["z_m"]),
        ("cam_pitch", math.radians(cam["pitch_deg"])), ("cam_yaw", math.radians(cam["yaw_deg"])),
        ("rear_x", rear["x_m"]), ("rear_y", rear["y_m"]), ("rear_z", rear["z_m"]),
        ("rear_pitch", math.radians(rear["pitch_deg"])), ("rear_yaw", math.radians(rear["yaw_deg"])),
    ]
    return " ".join(f"{name}:={float(value):.6f}" for name, value in pairs)


def launch_setup(context, *args, **kwargs):
    source = LaunchConfiguration("source").perform(context)
    if source not in SOURCES:
        raise RuntimeError(f"source must be one of {SOURCES}, got {source!r}")
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).strip().lower() == "true"
    share = os.path.join(_share_dir(), "urdf", "rover.urdf.xacro")
    cfg = stack_config(source)
    xacro_command = Command([FindExecutable(name="xacro"), f" {share} {sensor_arguments(cfg)}"])
    description = ParameterValue(xacro_command, value_type=str)
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": description, "use_sim_time": use_sim_time}],
        # nav2 mode: the costmaps place the sensors with these transforms, so the stack goes down with this node
        **(dict(on_exit=EmitEvent(event=Shutdown(reason="robot_state_publisher exited"))) if LaunchConfiguration("critical").perform(context) == "true"
           else dict(respawn=True, respawn_delay=1.0)),            # it only repeats fixed mounts, TF keeps the last ones: started again, the rover drives on
    )
    return [rsp]


def _share_dir():
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory(PACKAGE)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="sim", choices=list(SOURCES),
                              description="sim | webots | hw: which robot.yaml profile supplies the sensor poses"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="true when a simulator publishes /clock"),
        DeclareLaunchArgument("critical", default_value="false", description="true: shut the launch down if the publisher exits"),
        OpaqueFunction(function=launch_setup),
    ])
