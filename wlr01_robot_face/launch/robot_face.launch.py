"""Phone bridge and robot face together:

    ros2 launch wlr01_robot_face robot_face.launch.py host:=100.123.140.62
    ros2 launch wlr01_robot_face robot_face.launch.py            # find the phone (USB, then Wi-Fi)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    host = LaunchConfiguration('host')
    ns = LaunchConfiguration('namespace')
    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='', description='phone address (empty = find it)'),
        DeclareLaunchArgument('namespace', default_value='iphone', description='device name set in the app'),
        DeclareLaunchArgument('fps', default_value='20.0'),
        Node(package='wlr01_phone_bridge', executable='phone_bridge', output='screen',
             parameters=[{'host': ParameterValue(host, value_type=str)}]),
        Node(package='wlr01_robot_face', executable='robot_face', output='screen',
             parameters=[{'namespace': ParameterValue(ns, value_type=str),
                          'fps': ParameterValue(LaunchConfiguration('fps'), value_type=float)}]),
    ])
