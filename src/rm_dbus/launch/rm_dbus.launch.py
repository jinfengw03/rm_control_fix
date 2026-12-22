import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('rm_dbus'),
        'config',
        'dbus.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='Path to rm_dbus YAML parameter file.',
        ),
        Node(
            package='rm_dbus',
            executable='rm_dbus_node',
            name='rm_dbus',
            parameters=[LaunchConfiguration('config_file')],
            output='screen',
        ),
    ])
