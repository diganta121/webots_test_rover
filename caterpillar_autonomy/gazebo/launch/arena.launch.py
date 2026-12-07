"""Open the CAC 2027 arena in Gazebo Harmonic through ros_gz_sim (ROS 2 Jazzy). This is a plain launch file, not part of a ROS package:

    ros2 launch gazebo/launch/arena.launch.py                       # from caterpillar_autonomy/, with ROS sourced
    ros2 launch gazebo/launch/arena.launch.py headless:=true        # server only (no window), e.g. for tests over SSH
    ros2 launch gazebo/launch/arena.launch.py run:=false            # start paused
    ros2 launch gazebo/launch/arena.launch.py world:=/path/to/other.sdf

GZ_SIM_RESOURCE_PATH is set to this gazebo/ folder so the mesh and tag textures resolve. Needs ros-jazzy-ros-gz
(`bash ros/setup/install_ubuntu.sh --with-gazebo`). Without ROS you can run the same world with:  gz sim -r gazebo/worlds/cac2027_arena.sdf
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

HERE = os.path.dirname(os.path.abspath(__file__))
GAZEBO_DIR = os.path.dirname(HERE)
DEFAULT_WORLD = os.path.join(GAZEBO_DIR, "worlds", "cac2027_arena.sdf")


def generate_launch_description():
    gz_sim = os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
    world = LaunchConfiguration("world")
    run_flag = PythonExpression(["'-r ' if '", LaunchConfiguration("run"), "' == 'true' else ''"])
    headless = LaunchConfiguration("headless")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=DEFAULT_WORLD, description="SDF world file"),
        DeclareLaunchArgument("run", default_value="true", description="start the simulation running (false = paused)"),
        DeclareLaunchArgument("headless", default_value="false", description="server only, no GUI window"),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", GAZEBO_DIR),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_sim), condition=UnlessCondition(headless),
                                 launch_arguments={"gz_args": [run_flag, world]}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_sim), condition=IfCondition(headless),
                                 launch_arguments={"gz_args": ["-s ", run_flag, world]}.items()),
    ])
