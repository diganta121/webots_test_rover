"""ros2 launch ros_bridge/launch/bridge.launch.py host:=172.24.16.1 [port:=8770] [rviz:=true]
Starts the bridge node (the Python that runs ros2 launch, `-m ros_bridge.node`, run from the caterpillar_autonomy folder; `python3` does not exist on Windows) and optionally RViz with
ros_bridge/rviz/caterpillar.rviz. Only evaluated by ros2 launch, so it is not imported by anything else."""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))                  # caterpillar_autonomy/


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("host", default_value="127.0.0.1", description="rover / simulator telemetry host"),
        DeclareLaunchArgument("port", default_value="8770"),
        DeclareLaunchArgument("rviz", default_value="false"),
        ExecuteProcess(cmd=[sys.executable, "-m", "ros_bridge.node", "--ros-args", "-p", ["host:=", LaunchConfiguration("host")],
                            "-p", ["port:=", LaunchConfiguration("port")]], cwd=ROOT, output="screen"),
        ExecuteProcess(cmd=["rviz2", "-d", os.path.join(ROOT, "ros_bridge", "rviz", "caterpillar.rviz")], output="screen",
                       condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
