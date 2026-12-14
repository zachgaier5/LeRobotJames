"""Run the physical robot along a planned path with encoder dead reckoning."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch GPIO wheel control, path commands, and the DR estimate."""
    params_file = PathJoinSubstitution([
        FindPackageShare('mobrob'), 'config', 'mobrob_params.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('path_name', default_value='out_and_back',
                              choices=['rounded_square', 'square', 'figure_eight',
                                       'out_and_back']),
        DeclareLaunchArgument('initial_delay', default_value='5.0'),
        DeclareLaunchArgument('animate', default_value='true'),
        # Serial/Arduino sensors are optional; wheel_control reads GPIO encoders.
        DeclareLaunchArgument('use_serial_sensors', default_value='false'),
        Node(package='mobrob', executable='sensors_raw', name='sensors_raw',
             namespace='robot_operate', parameters=[params_file],
             condition=IfCondition(LaunchConfiguration('use_serial_sensors'))),
        Node(package='mobrob', executable='sensors_processor', name='sensors_processor',
             namespace='robot_operate', parameters=[params_file],
             condition=IfCondition(LaunchConfiguration('use_serial_sensors'))),
        Node(package='mobrob', executable='wheel_control', name='wheel_control',
             namespace='robot_operate', parameters=[params_file], output='screen'),
        Node(package='mobrob', executable='set_desired_wheel_speeds_by_path_specs',
             name='set_desired_wheel_speeds_by_path_specs', namespace='robot_control',
             parameters=[params_file, {
                 'path_name': LaunchConfiguration('path_name'),
                 'initial_delay': ParameterValue(LaunchConfiguration('initial_delay'),
                                                 value_type=float),
             }], output='screen'),
        Node(package='mobrob', executable='dead_reckoning', name='dead_reckoning',
             namespace='robot_estimate', parameters=[params_file], output='screen'),
        Node(package='mobrob', executable='mobile_robot_animator',
             name='animator_estimated', namespace='robot_estimate',
             parameters=[params_file],
             remappings=[('/robot_pose_simulated', '/robot_pose_estimated')],
             condition=IfCondition(LaunchConfiguration('animate'))),
    ])
