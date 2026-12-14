#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
title: Turtle Varying Command Node - ME439 Intro to robotics
padamczyk2@wisc.edu
"""

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
import numpy as np

from geometry_msgs.msg import Twist


class TurtleCommander(Node): 
    
    def __init__(self): 
        super().__init__('turtle_commander')
        self.publisher_ = self.create_publisher(Twist, 'turtle1/cmd_vel', 10)
        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.timed_command_callback)
        
    def timed_command_callback(self): 
        msg_out = Twist()
        time = self.get_clock().now()
        timefloat = time.nanoseconds*1e-9
        msg_out.linear.x = 1.0*np.sin(1.0*timefloat)+0.5 # unit/s 
        # msg_out.linear.y = 0. # unit/s 
        # msg_out.linear.z = 0. # unit/s 
        # msg_out.angular.x = 0. # rad/s
        # msg_out.angular.y = 0. # rad/s
        msg_out.angular.z = 1.5*np.cos(2.0*timefloat) # rad/s
        self.publisher_.publish(msg_out)
        # self.get_logger().info(msg_out)
        self.get_logger().debug(str(msg_out))
        
def main(args=None): 
    rclpy.init(args=args)
    
    turtle_commander_instance = TurtleCommander()
    
    try:
        rclpy.spin(turtle_commander_instance)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        turtle_commander_instance.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
