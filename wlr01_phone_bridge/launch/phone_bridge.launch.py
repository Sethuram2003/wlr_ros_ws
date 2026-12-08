"""ros2 launch wlr01_phone_bridge phone_bridge.launch.py [host:=192.168.1.23] [transport:=usb]"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('wlr01_phone_bridge'), 'config', 'phone_bridge.yaml')
    args = [
        DeclareLaunchArgument('transport', default_value='auto', description='auto | wifi | usb'),
        DeclareLaunchArgument('host', default_value='', description='phone address for Wi-Fi (empty = find it)'),
        DeclareLaunchArgument('port', default_value='5678'),
        DeclareLaunchArgument('namespace', default_value='', description='empty = the one set in the app'),
    ]
    node = Node(
        package='wlr01_phone_bridge',
        executable='phone_bridge',
        name='phone_bridge',
        output='screen',
        parameters=[config, {
            # typed, so an empty host stays a string and the port an integer
            'transport': ParameterValue(LaunchConfiguration('transport'), value_type=str),
            'host': ParameterValue(LaunchConfiguration('host'), value_type=str),
            'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
            'namespace': ParameterValue(LaunchConfiguration('namespace'), value_type=str),
        }],
    )
    return LaunchDescription(args + [node])
