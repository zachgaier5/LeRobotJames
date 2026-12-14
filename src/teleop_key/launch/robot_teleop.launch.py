"""Start physical wheel control and DR; run keyboard input in another terminal."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch the robot backend without an automatic path-speed publisher."""
    params = PathJoinSubstitution([FindPackageShare('mobrob'), 'config', 'mobrob_params.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('animate', default_value='false'),
        Node(package='mobrob', executable='wheel_control', name='wheel_control',
             namespace='robot_operate', parameters=[params], output='screen'),
        Node(package='mobrob', executable='dead_reckoning', name='dead_reckoning',
             namespace='robot_estimate', parameters=[params], output='screen'),
        Node(package='mobrob', executable='mobile_robot_animator',
             name='animator_estimated', namespace='robot_estimate', parameters=[params],
             remappings=[('/robot_pose_simulated', '/robot_pose_estimated')],
             condition=IfCondition(LaunchConfiguration('animate'))),
    ])
