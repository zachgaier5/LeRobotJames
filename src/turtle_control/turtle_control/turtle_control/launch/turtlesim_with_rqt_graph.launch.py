#! /usr/bin/python3
# -*- coding: utf-8 -*-
"""
Created on Wed Oct  2 23:34:22 2024

@author: pgadamczyk
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Start a stationary turtlesim and the ROS graph viewer."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='turtlesim1',
            description='Namespace for turtlesim; send commands here too.'
        ),
        Node(
            package='turtlesim',
            namespace=LaunchConfiguration('namespace'),
            executable='turtlesim_node',
            name='sim',
            output='screen',
            on_exit=[Shutdown(reason='Turtlesim closed.')]
        ),
        Node(
            package='rqt_graph',
            executable='rqt_graph',
            name='rqt_graph',
            output='screen'
        )
    ])
