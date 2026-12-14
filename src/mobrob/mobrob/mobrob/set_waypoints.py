#!/usr/bin/env python3

# =============================================================================
# Peter G. Adamczyk 
# Updated 2025-07-01
# =============================================================================
 
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
import traceback 
import numpy as np

import os  # Operating System functions - used to handle path definitions. 

# Import the mobiile robot model
# REMEMBER to call the right file (version, or use the _HWK if needed)
import mobrob.me439_mobile_robot_class_v02 as m439rbt  

# Import an Action definition
from mobrob_interfaces.action import ME439SeekWaypoint

from action_msgs.msg import GoalStatus


# =============================================================================
# # Set waypoints to hit along the path 
# =============================================================================
# Get parameters from rosparam
## none needed for waypoint setting ##

# Waypoints to hit: a "numpy.array" of [x,y] coordinates. 
# Example: Square
waypoints = np.array([[0.5, 0.],[0.5,0.5],[0.,0.5],[0.,0.]]) 
# Example: Star
waypoints = np.array([[0.25, 0.5],[0.5,0.0],[0.0,0.3],[0.5,0.3],[0.0,0.0]]) 
# Spiral: 
s = np.linspace(0,0.25,num=50)
x = 0.25+s*np.cos(s/0.25*4*np.pi)
y = 0.25+s*np.sin(s/0.25*4*np.pi)
waypoints = np.column_stack( (x,y) )
####    CODE HERE -- any custom sequence of points to hit. Also **Comment out the Alternative section just below.** 

####    END CODE

# # Alternative: get waypoints from an SVG file: 
# #   uses "parse_svg_for_path_following", a program that reads SVG images and converts the lines to waypoints. 
# import mobrob.parse_svg_for_path_following as parsesvg    # This is a program that sorts out SVG files to find their waypoints. 
# ####    CODE HERE 
# # Update the filename to point to the full path of your SVG file
# path_file_svg = os.path.expanduser("~") + '/ros2_ws/src/mobrob/mobrob/SVGtest.svg'
# waypoints = parsesvg.convert_svg_to_waypoints(path_file_svg, xlength=1., ylength=1.)    
# ####    END CODE


# =============================================================================
# # END of section on waypoint setting
# =============================================================================


########
# Here the actual SetWaypoints node class.
########
    
class SetWaypoints(Node): 
    def __init__(self):
        super().__init__('set_waypoints')
        
        # Action Client for the "ME439SeekWaypoint" Action in "waypoint_seeker.py".
        self.WP_action_client = ActionClient(self, ME439SeekWaypoint, 'seek_waypoint')  ## Name and Type have to match the Action Server. 
        self.status = GoalStatus.STATUS_EXECUTING
        
        # Set a "distance_remaining" asset to keep track of how complete the path segment is. 
        self.distance_remaining = np.nan
        
        
    # This is the member function that packs a Goal and sends it. 
    def send_path(self, wp):
        self.status = GoalStatus.STATUS_EXECUTING

        waypoint = ME439SeekWaypoint.Goal()
        waypoint.x = float(wp[0])
        waypoint.y = float(wp[1])
        
        # Wait for a server to be ready
        self.WP_action_client.wait_for_server()
        # Send a path segment spec
        send_goal_future = self.WP_action_client.send_goal_async(waypoint, feedback_callback=self.feedback_callback)
        # Add a callback to receive the response on whether the goal was accepted or not. 
        send_goal_future.add_done_callback(self.goal_response_callback)
        
        # reset "distance_remaining" asset 
        self.distance_remaining = np.nan
        
        return send_goal_future
        
    def goal_response_callback(self, response_future):
        goal_response_handle = response_future.result()
        self.get_logger().info('Goal Response: {}'.format(goal_response_handle.accepted))
        if not goal_response_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            rclpy.shutdown()
            
        # If it gets here, the Goal was accepted
        self.get_logger().info('Goal accepted :)')
        # print(goal_response_handle)
        
        # Therefore request a result (to arrive sometime in the future)...
        get_result_future = goal_response_handle.get_result_async()
        # and add a Result callback to receive it when it arrives. 
        get_result_future.add_done_callback(self.get_result_callback)
        
    def get_result_callback(self, action_result_future):
        # A confusing line that uses "result" too many times, each meaning something different, as part of unpacking the Action's Result. 
        result = action_result_future.result().result
        self.xf = result.xf    # Here the Result should be xf and yf coordinates. 
        self.yf = result.yf
        self.status = GoalStatus.STATUS_SUCCEEDED        
        self.get_logger().info('Result: ({0},{1})'.format(result.xf, result.yf))
    
    # A more straightforward callback to report the Fraction Complete (continuing feedback from the Action):
    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.distance_remaining = feedback.distance_remaining
        self.get_logger().info('Received feedback: Distance Remaining: {0}'.format(feedback.distance_remaining))
        

## Here there is a bit more logic: 
def main(args=None):
    rclpy.init(args=args)
    set_waypoints_instance = SetWaypoints()
    
    # Extra logic to step through "waypoints" that were created above. 
    for ii, waypoint in zip(range(len(waypoints)), waypoints):
        
        ### This one works! With rclpy.init and creation of the Instance above the For loop. 
        future = set_waypoints_instance.send_path(waypoint)  # Actually send the goal. 
        set_waypoints_instance.get_logger().info('waypoint number {}'.format(ii))
        set_waypoints_instance.get_logger().info('waypoint: {}'.format(waypoint))
        rclpy.spin_until_future_complete(set_waypoints_instance, future)  # Wait (spin) here until it comes back complete. 
        # At this point the future should be complete, and rclpy should shut down. 
        while set_waypoints_instance.status != GoalStatus.STATUS_SUCCEEDED:
            rclpy.spin_once(set_waypoints_instance)
        # ### Example of breaking this by exiting early. 
        # while set_waypoints_instance.distance_remaining > 0.2:
            # rclpy.spin_once(set_waypoints_instance)
    
    # When the for loop is complete, destroy the node. 
    set_waypoints_instance.destroy_node()    
    print('Specified Waypoints Complete')


    

if __name__ == '__main__':
    main() 

