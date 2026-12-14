"""Drive the differential base toward the ball on its stand and stop 5 cm in front of it.

Also starts camera_monitor: a window on the Pi's desktop, and http://<pi-ip>:8080 in a
browser, showing what the camera sees.

  ros2 launch mobrob blob_follow.launch.py camera_to_front:=0

object_width     real diameter of the ball (m), default 0.0465 (blue-taped 1.75 in ball)
camera_to_front  how far the car's front sticks out ahead of the camera lens (m)
camera_ahead_of_axle  camera lens distance ahead of the drive-wheel axle (m), used for the
                 car-relative object coordinates on /blob/robot and for steering
stop_distance    gap between the car's front and the object when stopped (m)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('mobrob'), 'config', 'mobrob_params.yaml'])
    arg = LaunchConfiguration
    arguments = [
        DeclareLaunchArgument('camera_device', default_value='/dev/video0'),
        DeclareLaunchArgument('object_width', default_value='0.0465',
                              description='Real diameter of the ball in meters'),
        DeclareLaunchArgument('stop_distance', default_value='0.05',
                              description='Gap between the car front and the object, meters'),
        DeclareLaunchArgument('camera_to_front', default_value='0.0',
                              description='Car front ahead of the camera lens, meters'),
        DeclareLaunchArgument('camera_ahead_of_axle', default_value='0.19',
                              description='Camera lens ahead of the drive-wheel axle, meters'),
        DeclareLaunchArgument('monitor', default_value='true', description='Start the camera monitor'),
        DeclareLaunchArgument('monitor_port', default_value='8080'),
    ]

    def robot_node(executable, **kwargs):
        return Node(package='mobrob', executable=executable, output='screen',
                    on_exit=Shutdown(reason=f'{executable} exited'), **kwargs)

    return LaunchDescription(arguments + [
        robot_node('blob_tracker', parameters=[{
            'camera_device': ParameterValue(arg('camera_device'), value_type=str),
            'object_width': ParameterValue(arg('object_width'), value_type=float),
        }]),
        robot_node('wheel_control', namespace='robot_operate', parameters=[params]),
        robot_node('dead_reckoning', namespace='robot_estimate', parameters=[params]),
        robot_node('blob_follower', parameters=[params, {
            'mobrob_base': True,
            'stop_distance': ParameterValue(arg('stop_distance'), value_type=float),
            'camera_to_front': ParameterValue(arg('camera_to_front'), value_type=float),
            'cam_offset_fwd': ParameterValue(arg('camera_ahead_of_axle'), value_type=float),
            'v_max': 0.05,
        }]),
        # Monitor is optional: if it dies the robot keeps running.
        Node(package='mobrob', executable='camera_monitor', output='screen',
             condition=IfCondition(arg('monitor')),
             parameters=[{'port': ParameterValue(arg('monitor_port'), value_type=int)}]),
    ])
