"""Simulate the same path and feed simulated encoders to dead reckoning."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch simulation and route its encoder distances to the estimator."""
    params_file = PathJoinSubstitution([
        FindPackageShare('mobrob'), 'config', 'mobrob_params.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('path_name', default_value='rounded_square',
                              choices=['rounded_square', 'square', 'figure_eight',
                                       'out_and_back']),
        DeclareLaunchArgument('initial_delay', default_value='5.0'),
        DeclareLaunchArgument('animate', default_value='true'),
        Node(package='mobrob', executable='mobile_robot_kinematic_simulator',
             name='mobile_robot_simulator', namespace='robot_simulate',
             parameters=[params_file], output='screen'),
        Node(package='mobrob', executable='mobile_robot_animator',
             name='mobile_robot_animator', namespace='robot_simulate',
             parameters=[params_file],
             condition=IfCondition(LaunchConfiguration('animate'))),
        Node(package='mobrob', executable='set_desired_wheel_speeds_by_path_specs',
             name='set_desired_wheel_speeds_by_path_specs', namespace='robot_control',
             parameters=[params_file, {
                 'path_name': LaunchConfiguration('path_name'),
                 'initial_delay': ParameterValue(LaunchConfiguration('initial_delay'),
                                                 value_type=float),
             }], output='screen'),
        Node(package='mobrob', executable='dead_reckoning', name='dead_reckoning',
             namespace='robot_estimate', parameters=[params_file],
             remappings=[('/wheel_displacements', '/wheel_displacements_simulated')],
             output='screen'),
        Node(package='mobrob', executable='mobile_robot_animator',
             name='animator_estimated', namespace='robot_estimate',
             parameters=[params_file],
             remappings=[('/robot_pose_simulated', '/robot_pose_estimated')],
             condition=IfCondition(LaunchConfiguration('animate'))),
    ])
