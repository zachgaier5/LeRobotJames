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
    """Start turtlesim and one controller in the same namespace."""
    namespace = LaunchConfiguration('namespace')
    controller = LaunchConfiguration('controller')
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Namespace shared by turtlesim and its controller.'
        ),
        DeclareLaunchArgument(
            'controller', default_value='varying',
            choices=['constant', 'varying'],
            description='Velocity command pattern.'
        ),
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            namespace=namespace,
            name='sim',
            output='screen',
            on_exit=[Shutdown(reason='Turtlesim closed.')]
        ),
        Node(
            package='turtle_control',
            executable=['turtle_commander_', controller],
            namespace=namespace,
            name=['turtle_commander_', controller],
            output='screen'
        )
    ])
