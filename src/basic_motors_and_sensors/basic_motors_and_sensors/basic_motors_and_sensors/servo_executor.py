#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
title: Servo Node - ME439 Intro to robotics, wisc.edu
Author: Peter Adamczyk 
Updated 2024-09-24

servo_node.py
ROS Node to set servo pulses received on input topics (e.g. "/servo_command_0"). 
"""

import rclpy
from rclpy.node import Node
import traceback 
import numpy as np

# Import the needed message type(s)
from example_interfaces.msg import Int32

# for Sparkfun AutoPHat
import pi_servo_hat


class ServoExecutor(Node):

    def __init__(self):
        super().__init__('servo_executor')
        self.subscription = self.create_subscription(Int32, 'servo_command_0', self.command_servo_0, 1)     
        self.servos = pi_servo_hat.PiServoHat()
        # Restart Servo Hat (in case Hat is frozen/locked)
        self.servos.restart()

    #   # Callback function: receives a desired joint angle
    def command_servo_0(self,msg_in): 
        # unpack the command
        cmd_0 = msg_in.data
        self.servos.move_servo_position(0,cmd_0)
 
    # Function to command any servo with a given pulse width in microseconds
    def interp_servo(cal_angle_range,cmd_range,angle):
        # just use the same function arguments to call an Interpolation function np.interp
        return np.interp(angle,cal_angle_range,cmd_range)  

# =============================================================================
#   # Main function
# =============================================================================
def main(args=None):
    rclpy.init(args=args)

    servo_executor = ServoExecutor()

    try:
        # "spin" will block the program until an error occurs, e.g. keyboard break Ctrl+C. 
        rclpy.spin(servo_executor)
    except: 
        # When an error occurs, catch it with "except" and stop the motors
        servo_executor.servos.sleep() 
        servo_executor.get_logger().info('Stopping Motor') 

    rclpy.shutdown()

# =============================================================================

    
# Startup stuff. 
if __name__ == '__main__':
    try: 
        main()
    except: 
        traceback.print_exc()

