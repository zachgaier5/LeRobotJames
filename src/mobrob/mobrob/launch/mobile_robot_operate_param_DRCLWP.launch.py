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
#        Node(
#            package='mobrob',
#            executable='sensors_raw',
#            name='sensors_raw',
#            namespace='robot_operate',
#            parameters=[params_file]
#        ),
#        Node(
#            package='mobrob',
#            executable='sensors_processor',
#            name='sensors_processor',
#            namespace='robot_operate',
#            parameters=[params_file]
#        ),
        Node(
            package='mobrob',
            executable='wheel_control',
            name='wheel_control',
            namespace='robot_operate',
            parameters=[params_file]
        ),

        
# "dead_reckoning" node in the namespace "robot_estimate" 
        Node( 
            package='mobrob',
            executable='dead_reckoning',
            name='dead_reckoning',
            namespace='robot_estimate',
            parameters=[params_file]
        ),
        Node( 
            package='mobrob',
            executable='mobile_robot_animator',
            name='animator_estimated',
            namespace='robot_estimate',
            parameters=[params_file],
            remappings=[('/robot_pose_simulated','/robot_pose_estimated')]
        ), 
        
# Now change the "robot_control" section to use Waypoint Seeking, which uses a series of target points and sends line segments to be followed by "closed_loop_path_follower". 
# Three Nodes: "closed_loop_path_follower", "waypoint_seeker" and "set_waypoints" 
# Set the last two to send output to the screen (output='screen'). 
        Node(
            package='mobrob',
            executable='closed_loop_path_follower',
            name='closed_loop_path_follower',
            namespace='robot_control',
            parameters=[params_file]
        ),
        Node(
            package='mobrob',
            executable='waypoint_seeker',
            name='waypoint_seeker',
            namespace='robot_control',
            parameters=[params_file],
            output='screen'
        ),
        Node(
            package='mobrob',
            executable='set_waypoints',
            name='set_waypoints',
            namespace='robot_control',
            parameters=[params_file],
            output='screen'
        )    
    ])
