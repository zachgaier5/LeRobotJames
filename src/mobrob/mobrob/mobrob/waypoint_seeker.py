#!/usr/bin/env python3

# =============================================================================
# Peter G. Adamczyk 
# 2018-10
# Updated 2025-07-01
# =============================================================================

import rclpy
from rclpy.node import Node
import rclpy.action, rclpy.node, rclpy.executors
from rclpy.callback_groups import ReentrantCallbackGroup #, MutuallyExclusiveCallbackGroup 
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.executors import MultiThreadedExecutor

import traceback 
import numpy as np
# IMPORT the custom message: 
# we import it "from" the ROS package we created it in (here "mobrob_interfaces") with an extension of .msg ...
# and actually import the message types by name 
from mobrob_interfaces.msg import ME439WheelSpeeds 
from geometry_msgs.msg import Pose2D
import mobrob.me439_mobile_robot_class_v02 as m439rbt  # REMEMBER to call the right file (version, or use the _HWK if needed)

# Import an Action definition
from mobrob_interfaces.action import ME439SeekWaypoint, ME439FollowPath
# Two utilities for making the whole program work. 
import threading # Allows multiple Threads within one program. 
import time # allows a blocking "sleep" call - could be replaced by node.create_rate(f_Hz) at some point

# Import an Action Client that can set paths: 
from mobrob.set_path_to_follow import SetPathToFollow


# =============================================================================
#     Set up a waypoint seeker
#     Use an Action to actually do the seeking. 
#     Subscribe to "robot_pose_estimated" (Pose2D) for updates on robot position. 
#     Repeatedly call the "closed loop path following" using the Action ME439FollowPath, ('follow_path'), using a straight line from where the robot is now to where it is going. 
# =============================================================================

class WaypointSeeker(Node):
    def __init__(self):
        super().__init__('waypoint_seeker')
        
        self._goal_handle = None
        self._goal_lock = threading.Lock()     
        
        ####    CODE HERE: Create a Subscriber as described
        # Create a Subscriber to the robot's current estimated position '/robot_pose_estimated', message type Pose2D
        # with a callback to "self.update_pose"
        self.sub_robot_pose_estimated = self.create_subscription(Pose2D, '/robot_pose_estimated', self.update_pose, 1)
        ####    CODE END
        
        # Create an Action Server to seek the designated waypoint
        # With a callback to "set_waypoint"
        # Note several additional forms of callback to allow this ActionServer to nicely handle a sequence of callbacks. 
        self.WP_action_server = ActionServer(
            self,
            ME439SeekWaypoint,
            'seek_waypoint',
            execute_callback=self.set_waypoint,
            callback_group = ReentrantCallbackGroup(),
            goal_callback = self.goal_callback, 
            handle_accepted_callback = self.handle_accepted_callback, 
            cancel_callback = self.cancel_callback)
        
        # Set an "initializing" variable to prevent waypoint seeking before the node gets a waypoint. 
        self.initializing = True
            
        # Create state variables. 
        self.estimated_pose = Pose2D()
        
        ####    CODE HERE
        # Declare the parameter that determines how close to a waypoint the robot must be to call it "arrived". 
        # Give it a default value of 0.1 m
        self.waypoint_tolerance = self.declare_parameter('waypoint_tolerance',0.1).value
        ####    END CODE
        
        ## Also set up an Action Client to call the action in ClosedLoopPathFollower.  
        self.set_path_to_follow_instance = SetPathToFollow()
    
    
    # Callback to handle new incoming Goal requests. 
    # Note: here it just gives ACCEPT response to all requests. The other option is to REJECT them if desired. 
    # Those are both just for bookkeeping. If you ACCEPT, that sends a signal to the Action Client and also calls the "handle_accepted_callback" below to actually do something with it.
    def goal_callback(self, goal_request:ME439SeekWaypoint):
        self.get_logger().info('Received goal request')
        return GoalResponse.ACCEPT
    
    # Callback to handle newly Accepted Goal requests. 
    # This is set up as a single-goal system: if a new one is accepted, the old one has to be aborted. 
    def handle_accepted_callback(self, goal_handle:rclpy.action.server.ServerGoalHandle):
        self.get_logger().info('entered Handle Accepted Callback')
        
        with self._goal_lock:
            # This server only allows one goal at a time
            if self._goal_handle is not None and self._goal_handle.is_active:
                self.get_logger().info('Aborting previous goal')
                # Abort the existing goal
                self._goal_handle.abort()
            self._goal_handle = goal_handle
        
        # Here actually send the goal to the "execution" callback down below. 
        self.get_logger().info('Starting new goal')
        goal_handle.execute()
    

    # Callback to handle Cancel requests. 
    # Note: here it gives an ACCEPT response to all cancel requests. 
    def cancel_callback(self, goal_handle:rclpy.action.server.ServerGoalHandle):
        self.get_logger().info('Cancel request')
        return CancelResponse.ACCEPT
    
    
    # "execution" Callback - sets a new target waypoint and monitors progress, publishing feedback. 
    # Also sets "succeed" when completed.  
    def set_waypoint(self, goal_handle): 
#        # First assign the incoming action's goal request contents
#        # self._goal_handle = goal_handle
        self.get_logger().info('setting new goal')
        self.distance_remaining = np.inf
        self.initializing = False

        while self.distance_remaining > self.waypoint_tolerance:
            self.update_path()
            # Publish Feedback: Distance Remaining
            feedback_msg = ME439SeekWaypoint.Feedback()
            feedback_msg.distance_remaining = self.distance_remaining
            goal_handle.publish_feedback(feedback_msg)        # Publish Feedback
            time.sleep(0.5)  # Could perhaps be replaced with a node.create_rate(f_Hz) object. 
        
        # # Finally, if we get here, the waypoint is complete. 
        with self._goal_lock:
            if not goal_handle.is_active:
                self.get_logger().info('Goal aborted')
                return ME439SeekWaypoint.Result()

            # Declare success in the Action  
            goal_handle.succeed() 
        # And Return the Result 
        result = ME439SeekWaypoint.Result() 
        result.xf = self.estimated_pose.x
        result.yf = self.estimated_pose.y
        # self.get_logger().info('sending result') 
        return result        
    
    
    # =============================================================================
    # Subscriber Callback to update the pose and compute waypoint seeking output path.
    # This is not part of the Action server - it subscribes to an ordinary topic and uses that as a trigger to compute control. 
    # As part of the operation, it sets a new path to be sought by the "closed_loop_path-follower" node, and calls the Action "ME439FollowPath" to follow that. 
    # =============================================================================
    def update_pose(self, pose_msg_in):
        # assign the incoming message 
        self.estimated_pose = pose_msg_in
    
    def update_path(self):
        # If there is no waypoint yet, do nothing (cannot seek it)
        if self.initializing: 
            return
        
        # First assign the action's goal request contents
        waypoint = self._goal_handle.request
        
    ####    CODE HERE: Change values of 0 to meaningful expressions. 
        # Find the dx and dy: distances from the current position 'self.estimated_pose' to the active waypoint 'waypoint'. 
        # Also set 'self.distance_remaining' as the Euclidean distance from current pose to the active waypoint. 
        dx = waypoint.x - self.estimated_pose.x     # distance in X coords
        dy = waypoint.y - self.estimated_pose.y     # distance in Y coords
        self.distance_remaining = np.sqrt(dx**2+dy**2)  # Euclidean distance
    ####    END CODE

        # If the "distance_remaining" is not yet within tolerance, update the path. 
        if self.distance_remaining > self.waypoint_tolerance:
            
        ####    CODE HERE: Change values of 0 to meaningful expressions. 
            # Calculate a set of path specs for a straight line directly from the current location (stored in self.estimated_pose) to the intended waypoint location. 
            x0 = self.estimated_pose.x    # Current Location x
            y0 = self.estimated_pose.y    # Current Location y
            theta0 = np.arctan2(-dx, dy)    # Angle to the waypoint, using the customary y-forward coordinates. Use arctan2. Remember that the dx and dy will be different than in typical trigonometry because angle is measured relative to the +y axis. 
            radius = np.inf    # Radius of a Straight Line
            length = self.distance_remaining    # Distance to the waypoint
            
            path_segment_spec = [x0, y0, theta0, radius, length]
        ####    CODE END   

            # Now Call the action server with that PathSpec:
            future = self.set_path_to_follow_instance.send_path(path_segment_spec)  # Actually send the goal. 
            rclpy.spin_until_future_complete(self.set_path_to_follow_instance, future)  # Wait (spin) here until the "send_path" acceptance comes back complete. 

        # Else the "distance_remaining" is less than the tolerance, so we quit updating the path to follow. 



def main(args=None):
    rclpy.init(args=args)
    waypoint_seeker_instance = WaypointSeeker()
    executor = MultiThreadedExecutor()
    rclpy.spin(waypoint_seeker_instance,executor=executor)
    

if __name__ == '__main__':
    main() 

