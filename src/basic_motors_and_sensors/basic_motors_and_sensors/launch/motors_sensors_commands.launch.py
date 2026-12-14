#! /usr/bin/python3
# -*- coding: utf-8 -*-
"""
Created on Wed Oct  2 23:34:22 2024

@author: pgadamczyk
"""

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='basic_motors_and_sensors',
            executable='motors_executor',
            name='motors_executor',
            output='screen'
        ),
        Node(
            package='basic_motors_and_sensors',
            executable='sensors_node',
            name='sensors_node'
        ),
        Node(
            package='basic_motors_and_sensors',
            executable='sensors_processor',
            name='sensors_processor'
        ),
        Node(
            package='basic_motors_and_sensors',
            executable='sensors_to_motor_commands',
            name='sensors_to_motor_commands'
        )        
    ])