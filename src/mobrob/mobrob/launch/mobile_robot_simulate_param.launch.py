from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    params_file = PathJoinSubstitution([
                FindPackageShare('mobrob'), 'config', 'mobrob_params.yaml'])
                # Should end up equivalent to: 
                # '/home/pi/ros2_ws/install/mobrob/share/mobrob/config/mobrob_params.yaml'
                # which is a symbolic link to: 
                # '/home/pi/ros2_ws/src/mobrob/config/mobrob_params.yaml'

    return LaunchDescription([
        Node(
            package='mobrob',
            executable='mobile_robot_kinematic_simulator',
            name='mobile_robot_simulator',
            namespace='robot_simulate',
            parameters=[params_file]
        ),
        Node(
            package='mobrob',
            executable='mobile_robot_animator',
            name='mobile_robot_animator',
            namespace='robot_simulate',
            parameters=[params_file]
        ),
        Node(
            package='mobrob',
            executable='set_desired_wheel_speeds',
            name='set_desired_wheel_speeds',
            namespace='robot_control',
            parameters=[params_file]
        )
    ])
