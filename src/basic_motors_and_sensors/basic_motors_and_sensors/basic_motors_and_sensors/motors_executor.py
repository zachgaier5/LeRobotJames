#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created 2024-09-17
Updated 2026-06-16 -- adapt to Sparkfun AutoPHat

@author: Peter Adamczyk
"""

import rclpy
from rclpy.node import Node
import traceback

from example_interfaces.msg import Int32
import qwiic_scmd


class MotorsExecutor(Node):

    def __init__(self):
        super().__init__('motor_executor')
        # Initialize Motors
        self.myMotors = qwiic_scmd.QwiicScmd()
        self.myMotors.begin()
        self.myMotors.set_drive(0,0,0) # zero speed motor 0
        self.myMotors.set_drive(1,0,0) # zero speed motor 1
        self.myMotors.enable()
        
        # Create a Subscription to "motor_command_left" and call "self.set_motor_command_left" with the data
        self.subscription = self.create_subscription(Int32, 'motor_command_left', self.set_motor_command_left, 1)        

        # Create a Subscription to "motor_command_right" and call "self.set_motor_command_right" with the data
        self.subscription = self.create_subscription(Int32, 'motor_command_right', self.set_motor_command_right, 1)        


    def set_motor_command_left(self, msg_in): 
        motor_command_left = int(msg_in.data)
        self.get_logger().info('Received: %3d' % msg_in.data)
        self.myMotors.set_drive(0,0,motor_command_left)
            
    def set_motor_command_right(self, msg_in): 
        motor_command_right = int(msg_in.data)
        self.get_logger().info('Received: %3d' % msg_in.data)
        self.myMotors.set_drive(1,0,motor_command_right)
            
    def stop_motors(self): 
        self.myMotors.set_drive(0,0,0) # zero speed motor 0
        self.myMotors.disable()


def main(args=None):
    rclpy.init(args=args)

    motors_executor = MotorsExecutor()

    try:
        # "spin" will block the program until an error occurs, e.g. keyboard break Ctrl+C. 
        rclpy.spin(motors_executor)
    except: 
        # When an error occurs, catch it with "except" and stop the motors
        motors_executor.stop_motors()
        motors_executor.get_logger().info('Stopping Motors') 
        traceback.print_exc()
        
    rclpy.shutdown()


# Section to start the execution.  
if __name__ == "__main__":
    main()
