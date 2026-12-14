"""Start the robot simulator and DR for a separately run keyboard node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch the simulated encoder-to-DR pipeline without automatic driving."""
    params = PathJoinSubstitution([FindPackageShare('mobrob'), 'config', 'mobrob_params.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('animate', default_value='false'),
        Node(package='mobrob', executable='mobile_robot_kinematic_simulator',
             name='mobile_robot_simulator', namespace='robot_simulate',
             parameters=[params], output='screen'),
        Node(package='mobrob', executable='dead_reckoning', name='dead_reckoning',
             namespace='robot_estimate', parameters=[params], output='screen',
             remappings=[('/wheel_displacements', '/wheel_displacements_simulated')]),
        Node(package='mobrob', executable='mobile_robot_animator',
             name='animator_estimated', namespace='robot_estimate', parameters=[params],
             remappings=[('/robot_pose_simulated', '/robot_pose_estimated')],
             condition=IfCondition(LaunchConfiguration('animate'))),
    ])
