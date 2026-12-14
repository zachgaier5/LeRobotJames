# SPDX-License-Identifier: Apache-2.0
"""Run proximity control, optionally starting the existing sensor pipeline."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        'close_reading': '13', 'far_reading': '300',
        'min_speed': '0.1', 'max_speed': '1.0',
        'neutral_us': '1500.0', 'max_offset_us': '400.0',
        'direction': '1', 'channel': '0',
        'start_sensors': 'false', 'hardware': 'true',
    }
    arguments = [DeclareLaunchArgument(name, default_value=value)
                 for name, value in defaults.items()]

    def value(name, kind=float):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)

    return LaunchDescription(arguments + [
        Node(package='basic_motors_and_sensors', executable='sensors_node',
             condition=IfCondition(LaunchConfiguration('start_sensors')), output='screen'),
        Node(package='ultrasonic_servo', executable='sensors_to_servo_command',
             parameters=[{'close_reading': value('close_reading', int),
                          'far_reading': value('far_reading', int),
                          'min_speed': value('min_speed'),
                          'max_speed': value('max_speed')}],
             output='screen'),
        Node(package='ultrasonic_servo', executable='continuous_servo_executor',
             condition=IfCondition(LaunchConfiguration('hardware')),
             parameters=[{'neutral_us': value('neutral_us'),
                          'max_offset_us': value('max_offset_us'),
                          'direction': value('direction', int),
                          'channel': value('channel', int)}],
             output='screen'),
    ])
