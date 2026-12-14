#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
title: Sensors to Motor Command Node - ME439 Intro to robotics, wisc.edu
Author: Peter Adamczyk 
Updated 2026-06-16

sensors_to_motor_command_node.py
ROS2 Node to accept commands of "motor_command_left" and "motor_command_right" and make the motors run on a robot 
"""

import rclpy
from rclpy.node import Node
# "traceback" is a library that lets you track down errors. 
import traceback
# Import the message types we will need
from example_interfaces.msg import Int32, Float32



class SensorsToMotorCommands(Node):
    def __init__(self): 
        super().__init__('sensors_to_motor_commands')
            
        # Set up callable Publishers and messages
        self.pub_motor_command_left = self.create_publisher(Int32,'/motor_command_left',1)
        self.pub_motor_command_right = self.create_publisher(Int32,'/motor_command_right',1)
        
        # Set up a Subscriber to "sensors_A0_proc"
        self.sub_sensors_A0_proc = self.create_subscription(Float32,'/sensors_A0_proc',self.sensors_A0_proc_to_motor_commands,1)

    # Callback for when a message comes in 
    def sensors_A0_proc_to_motor_commands(self,msg_in):
    
        # unpack the message
        A0_proc = msg_in.data
        
        #determine the left wheel speed
    ##### CODE HERE 
        # Here a random example:  Scale wheel command according to the sensor input, with some limits. 
        motor_command_left = 0.5*A0_proc * 255
        if motor_command_left > 255:
            motor_command_left = 255
        if motor_command_left < -255:
            motor_command_left = -255
        motor_command_left = int(motor_command_left)
    ##### 
            
        # pack and publish
        motor_command_left_msg = Int32()
        motor_command_left_msg.data = motor_command_left
        self.pub_motor_command_left.publish(motor_command_left_msg)
        self.get_logger().info("left {0}".format(motor_command_left_msg.data)) 
        
    ##### CODE HERE    
        # Dummy code for the right: 
        motor_command_right = motor_command_left * -1 
    #####
        
        # pack and publish
        motor_command_right_msg = Int32()
        motor_command_right_msg.data = motor_command_right
        self.pub_motor_command_right.publish(motor_command_right_msg)
        self.get_logger().info("right {0}".format(motor_command_right_msg.data))    

    # here a safety function: if an error happens, stop the motors. 
    def send_stop_commands(self): 
        stop_msg = Int32()
        stop_msg.data = 0
        self.pub_motor_command_left.publish(stop_msg)
        self.pub_motor_command_right.publish(stop_msg)
        
    
def main(args=None): 
    rclpy.init(args=args)    
    
    sensors_to_motor_cmd_instance = SensorsToMotorCommands()
    
    try: 
        rclpy.spin(sensors_to_motor_cmd_instance)
    except: 
        traceback.print_exc()
        sensors_to_motor_cmd_instance.send_stop_commands()
        
    rclpy.shutdown()
    
    
# Section to start the execution if called from a regular user, with Exception handling. 
if __name__ == "__main__": 
    main()
