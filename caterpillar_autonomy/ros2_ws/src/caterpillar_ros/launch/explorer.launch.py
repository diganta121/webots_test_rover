"""Explorer navigation (nav:=explorer): RTAB-Map builds the 2-D map from the depth camera, Nav2 drives, and the brain decides the goals.

    ros2 launch caterpillar_ros explorer.launch.py source:=sim        # normally included by bringup.launch.py with nav:=explorer

Nodes: rtabmap (rtabmap_slam; grid on /map, map -> odom; its image is /camera/registered/image_raw, made by camera_node),
and the Nav2 servers without a collision monitor (controller DWB or Regulated Pure Pursuit by explorer.controller, planner, behaviours, BT navigator, velocity smoother, lifecycle
manager). The Nav2 velocity goes cmd_vel_nav -> velocity_smoother -> /cmd_vel, which brain_node takes as the core's outside command.

The parameter files are config/rtabmap_explorer.yaml and config/nav2_explorer.yaml, with their tokens filled from robot.yaml at launch
time. A Nav2 node that exits is started again and the lifecycle manager brings Nav2 up; meanwhile our own driver has the legs (autonomy/native.py).
That is safe: Nav2 only ever gives a velocity to brain_node, which drops it after explorer.cmd_ttl_s, and the SafetySupervisor is in brain_node.
Any exit of RTAB-Map still shuts the whole launch down.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV2_NODES = ["controller_server", "planner_server", "behavior_server", "bt_navigator", "velocity_smoother"]


def build(context):
    from caterpillar_ros import params
    from caterpillar_ros.common import load_for
    from autonomy.simspeed import speed_factor
    source = LaunchConfiguration("source").perform(context)
    stage = int(LaunchConfiguration("stage").perform(context))
    use_sim = LaunchConfiguration("use_sim_time").perform(context) == "true"
    cfg, _ov, _lc = load_for(source, stage)
    vals = params.values(cfg, use_sim)
    share = get_package_share_directory("caterpillar_ros")
    # explorer.controller (dwb | pursuit) and the floor-map layer choose the "#@if" blocks of the template (params.explorer_blocks)
    nav2 = params.fill_file(os.path.join(share, "config", "nav2_explorer.yaml"), vals, blocks=params.explorer_blocks(cfg), speed=speed_factor(cfg))
    rtab = None if params.lidar_only(cfg) else params.fill_file(os.path.join(share, "config", "rtabmap_explorer.yaml"), vals)
    rtabmap = [] if rtab is None else [        # LiDAR only: no depth, so no RTAB-Map; the core's SLAM grid (/core/map) is the map
        # RTAB-Map needs rgb and depth of the same size ratio, aligned. The rgb image is registered to the depth by construction: the
        # camera node makes it from the depth (Webots: the colour camera is not registered to the depth in the v7_terrain worlds, its
        # 640x480 colour and 53x30 RangeFinder fail RTAB-Map's size check) or uses the D435 IR / gray image registered to the depth.
        Node(package="rtabmap_slam", executable="rtabmap", name="rtabmap", output="screen", parameters=[rtab], arguments=["-d"],
             remappings=[("rgb/image", "/camera/registered/image_raw"), ("rgb/camera_info", "/camera/registered/camera_info"),
                         ("depth/image", "/camera/depth/image_rect_raw"), ("depth/camera_info", "/camera/depth/camera_info"),
                         ("odom", "/odom")]),
    ]
    again = dict(output="screen", respawn=True, respawn_delay=2.0)
    nodes = [
        Node(package="nav2_controller", executable="controller_server", name="controller_server", **again,
             parameters=[nav2], remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", **again, parameters=[nav2]),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", **again, parameters=[nav2]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", **again, parameters=[nav2]),
        # no collision monitor in this mode: the smoother's output is the drive command itself
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother", **again,
             parameters=[nav2], remappings=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "/cmd_vel")]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation", **again,
             parameters=[{"use_sim_time": use_sim, "autostart": True, "node_names": NAV2_NODES}]),
    ]
    # The map must not die unnoticed: its exit takes the whole stack (and so the motors) down.
    watchers = [RegisterEventHandler(OnProcessExit(target_action=n, on_exit=[EmitEvent(event=Shutdown(reason="an explorer node exited"))]))
                for n in rtabmap]
    return watchers + rtabmap + nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="sim"),
        DeclareLaunchArgument("stage", default_value="-1"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=build),
    ])
