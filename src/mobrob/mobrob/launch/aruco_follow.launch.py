"""Pick up at tag 4, then navigate to tag 5 and release the ball.

Staged approach: stand still and measure the tag, drive on odometry to a point
approach_distance (camera lens to tag) in front of it, stop and measure again, turn to face
the tag, drive blind until the camera lens is stop_distance from it. Tag detection is paused
while driving. approach:=continuous gives the old track-while-driving behaviour.
For a staged approach to tag 4, wait briefly for a fix, then sweep 45 degrees
either side of the starting heading until the tag can be measured while stopped.

Also starts camera_monitor: a window on the Pi's desktop and http://<pi-ip>:8080 in a browser
show the camera with the tag, its distance and the follower's mode (monitor_window:=false
drops the window, which saves CPU).

Every run is recorded to ~/ros2_ws/bags/aruco_<date>_<time> (record:=false to skip):
wheel commands/speeds/displacements, pose, tag sightings, follower status and all log
messages (/rosout, including wheel_control's RUNAWAY CUT-OFF).

  ros2 launch mobrob aruco_follow.launch.py

target_id             ArUco ID to follow (6x6_250 dictionary), default 5
marker_side_length    black square side of the printed tag (m), default 0.061
stop_distance         camera lens to tag when stopped (m), default 0.03
approach_distance     camera lens to tag at the re-measure point (m), default 0.25
approach              staged (default) or continuous
camera_ahead_of_axle  camera lens distance ahead of the drive-wheel axle (m) - measure it
focal_correction      scales the calibrated focal length; 1.10 = the ruler check from the
                      blob work (calibration read ~10% short). Check with a ruler.
v_max                 top forward speed (m/s)
lost_timeout          (continuous only) keep going this long (s) after losing the tag
scan_on_start         search in place for tag 4 when starting a staged approach (default true)
monitor               start the camera monitor (true/false), monitor_port its web port
monitor_window        also open a window on the Pi's desktop (default false)
record                record the run with ros2 bag (default true)
route_file            JSON settings for tag 4 -> reverse -> tag 5 (default ~/ros2_ws/aruco_route.json)
                      (see ARUCO_ROUTE.md in the mobrob package source)
arm_pickup            enable the taught xArm pickup at tag 4 and release at tag 5 (default true)
"""
import os
from datetime import datetime

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


RECORD_TOPICS = ['/wheel_speeds_desired', '/motor_commands', '/wheel_displacements',
                 '/robot_pose_estimated', '/aruco', '/aruco_follower/status', '/rosout']


def generate_launch_description():
    bag_dir = os.path.expanduser('~/ros2_ws/bags')
    os.makedirs(bag_dir, exist_ok=True)
    bag_path = os.path.join(bag_dir, datetime.now().strftime('aruco_%Y%m%d_%H%M%S'))
    params = PathJoinSubstitution([FindPackageShare('mobrob'), 'config', 'mobrob_params.yaml'])
    arg = LaunchConfiguration
    arguments = [
        DeclareLaunchArgument('camera_device', default_value='/dev/video0'),
        DeclareLaunchArgument('target_id', default_value='5'),
        DeclareLaunchArgument('marker_side_length', default_value='0.061',
                              description='Black square side in meters'),
        DeclareLaunchArgument('approach', default_value='staged'),
        DeclareLaunchArgument('approach_distance', default_value='0.25'),
        DeclareLaunchArgument('stop_distance', default_value='0.02',
                              description='Camera lens to tag when stopped, meters'),
        DeclareLaunchArgument('camera_ahead_of_axle', default_value='0.19',
                              description='Camera lens ahead of the drive-wheel axle, meters'),
        DeclareLaunchArgument('focal_correction', default_value='1.10'),
        DeclareLaunchArgument('v_max', default_value='0.10'),
        DeclareLaunchArgument('lost_timeout', default_value='0.5'),
        DeclareLaunchArgument('monitor', default_value='true', description='Start the camera monitor'),
        DeclareLaunchArgument('monitor_port', default_value='8080'),
        DeclareLaunchArgument('monitor_window', default_value='false'),
        DeclareLaunchArgument('record', default_value='true'),
        DeclareLaunchArgument('scan_on_start', default_value='true',
                              description='Sweep in place for tag 4 at the start of a staged approach'),
        DeclareLaunchArgument('route_file', default_value=os.path.expanduser('~/ros2_ws/aruco_route.json'),
                              description='JSON settings for ID 4 to ID 5 navigation'),
        DeclareLaunchArgument('arm_pickup', default_value='true',
                              description='Pick up at tag 4 and release at tag 5'),
    ]

    def robot_node(executable, output='screen', **kwargs):
        return Node(package='mobrob', executable=executable, output=output,
                    on_exit=Shutdown(reason=f'{executable} exited'), **kwargs)

    def number(name):
        return ParameterValue(arg(name), value_type=float)

    def robot_nodes(context):
        route = bool(arg('route_file').perform(context))
        arm_pickup = IfCondition(arg('arm_pickup')).evaluate(context)
        if arm_pickup and (not route or arg('approach').perform(context) != 'staged'):
            raise ValueError('arm_pickup requires a route_file and the staged approach')
        pickup = route or int(arg('target_id').perform(context)) == 4
        scan = (pickup and arg('approach').perform(context) == 'staged'
                and IfCondition(arg('scan_on_start')).evaluate(context))
        require_odom = route or scan
        nodes = [
            robot_node('aruco', parameters=[{
                'camera_device': ParameterValue(arg('camera_device'), value_type=str),
                'marker_side_length': number('marker_side_length'),
                'focal_correction': number('focal_correction'),
                'target_id': -1 if route else ParameterValue(arg('target_id'), value_type=int),
                'show_video': False,
            }]),
            robot_node('wheel_control', output='both', namespace='robot_operate', parameters=[params, {
                'wheel_command_timeout': 0.25,
            }] if require_odom else [params]),
            robot_node('dead_reckoning', namespace='robot_estimate', parameters=[params, {
                'encoder_timeout': 0.35,
            }] if require_odom else [params]),
            robot_node('aruco_follower', parameters=[params, {
                'mobrob_base': True,
                'target_id': ParameterValue(arg('target_id'), value_type=int),
                'stop_distance': number('stop_distance'),
                'approach': ParameterValue(arg('approach'), value_type=str),
                'approach_distance': number('approach_distance'),
                'cam_offset_fwd': number('camera_ahead_of_axle'),
                'v_max': number('v_max'),
                'v_max_reverse': 0.0,  # never back up during a tag approach
                'lost_timeout': number('lost_timeout'),
                'route_file': ParameterValue(arg('route_file'), value_type=str),
                'arm_pickup': arm_pickup,
                'startup_scan_degrees': 45.0 if scan else 0.0,
            }]),
        ]
        if arm_pickup:
            nodes.append(Node(package='xarmrob', executable='pick', arguments=['--route-pickup'],
                              output='both', on_exit=Shutdown(reason='xArm pickup exited')))
        return nodes

    return LaunchDescription(arguments + [
        OpaqueFunction(function=robot_nodes),
        # Monitor is optional: if it dies the robot keeps running.
        Node(package='mobrob', executable='camera_monitor', output='screen',
             condition=IfCondition(arg('monitor')),
             parameters=[{'image_topic': '/aruco/image/compressed',
                          'show_window': ParameterValue(arg('monitor_window'), value_type=bool),
                          'port': ParameterValue(arg('monitor_port'), value_type=int)}]),
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', bag_path] + RECORD_TOPICS,
            output='log', condition=IfCondition(arg('record'))),
    ])
