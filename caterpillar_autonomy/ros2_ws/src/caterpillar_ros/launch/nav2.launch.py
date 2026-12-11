"""Nav2 for the rover (nav:=nav2): planner, controller, behaviours, BT navigator, velocity smoother, collision monitor, lifecycle manager.

The parameter file is config/nav2_params.yaml with its tokens filled from robot.yaml (footprint, speeds, accelerations, arena size) and
written to a temp file at launch. Velocity chain: controller / behaviours -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed ->
collision_monitor -> cmd_vel (the brain takes it as the drive override; the brain's supervisor stays last).

    ros2 launch caterpillar_ros nav2.launch.py source:=sim        # normally included by bringup.launch.py with nav:=nav2
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV2_NODES = ["controller_server", "planner_server", "behavior_server", "bt_navigator", "velocity_smoother", "collision_monitor"]


def build(context):
    from caterpillar_ros import params
    from caterpillar_ros.common import load_for
    source = LaunchConfiguration("source").perform(context)
    stage = int(LaunchConfiguration("stage").perform(context))
    use_sim = LaunchConfiguration("use_sim_time").perform(context) == "true"
    cfg, _ov, _lc = load_for(source, stage)
    vals = params.values(cfg, use_sim)
    share = get_package_share_directory("caterpillar_ros")
    nav2 = params.fill_file(os.path.join(share, "config", "nav2_params.yaml"), vals)
    monitor = params.fill_file(os.path.join(share, "config", "collision_monitor.yaml"), vals)
    # the collision monitor's own parameters live in its file; the rest of the Nav2 parameters in nav2 (both are read at start)
    nodes = [
        Node(package="nav2_controller", executable="controller_server", name="controller_server", output="screen",
             parameters=[nav2], remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", output="screen", parameters=[nav2]),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="screen", parameters=[nav2]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen", parameters=[nav2]),
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother", output="screen",
             parameters=[nav2], remappings=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel_smoothed")]),
        Node(package="nav2_collision_monitor", executable="collision_monitor", name="collision_monitor", output="screen",
             parameters=[monitor]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation", output="screen",
             parameters=[{"use_sim_time": use_sim, "autostart": True, "node_names": NAV2_NODES}]),
    ]
    # Nothing in this chain may die and leave the rest driving: any exit takes the whole stack (and so the motors) down.
    watchers = [RegisterEventHandler(OnProcessExit(target_action=n, on_exit=[EmitEvent(event=Shutdown(reason="a Nav2 server exited"))]))
                for n in nodes]
    return watchers + nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="sim"),
        DeclareLaunchArgument("stage", default_value="-1"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=build),
    ])
