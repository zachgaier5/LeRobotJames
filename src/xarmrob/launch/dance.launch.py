"""Launch a single ten-second dance and keep the arm holding its final pose."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Start the calibrated controller and the dance publisher together."""
    params = os.path.join(
        get_package_share_directory('xarmrob'),
        'config', 'robot_xarm_info.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_hardware', default_value='true',
            description='Set false to preview commands without USB.'),
        Node(
            package='xarmrob', executable='command_xarm', name='command_xarm',
            output='screen', parameters=[params, {
                'command_frequency': 20,
                'use_hardware': ParameterValue(
                    LaunchConfiguration('use_hardware'), value_type=bool),
            }]),
        Node(
            package='xarmrob', executable='dance', name='dance',
            output='screen', parameters=[params, {'command_frequency': 20}]),
    ])
