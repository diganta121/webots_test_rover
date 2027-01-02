"""Starts the rover stack: both ESP32 bridges, the command mux and the hardware monitor.

    ros2 launch rover_control rover.launch.py
    ros2 launch rover_control rover.launch.py drive_port:=/dev/rover_drive mech_port:=/dev/rover_mech
    ros2 launch rover_control rover.launch.py gui:=true        # also open the control panel here

Sensor drivers (RealSense, RPLIDAR, IMU) are NOT started here: run them as you do today. The
hardware monitor only reports whether their topics are alive.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('rover_control'), 'config', 'rover.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('drive_port', default_value='auto',
                              description="ESP32 #1 serial port, or 'auto' to find the board that answers ESP32_ROVER"),
        DeclareLaunchArgument('mech_port', default_value='auto',
                              description="ESP32 #2 serial port, or 'auto' to find the board that answers ESP32_MECHANISM"),
        DeclareLaunchArgument('gui', default_value='false', description='also open the control GUI (needs a display)'),

        Node(package='rover_control', executable='drive_bridge', name='drive_bridge', output='screen',
             parameters=[params, {'port': LaunchConfiguration('drive_port')}]),
        Node(package='rover_control', executable='mechanism_bridge', name='mechanism_bridge', output='screen',
             parameters=[params, {'port': LaunchConfiguration('mech_port')}]),
        Node(package='rover_control', executable='cmd_vel_mux', name='cmd_vel_mux', output='screen',
             parameters=[params]),
        Node(package='rover_control', executable='hardware_monitor', name='hardware_monitor', output='screen',
             parameters=[params]),
        Node(package='rover_control', executable='rover_gui', name='rover_gui', output='screen',
             condition=IfCondition(LaunchConfiguration('gui'))),
    ])
