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


class MotorsCommander(Node):
    
    def __init__(self):
        super().__init__('motor_commander')
        self.publisher_left = self.create_publisher(Int32, 'motor_command_left', 1)
        self.publisher_right = self.create_publisher(Int32, 'motor_command_right', 1)
        
    def operate(self):
        msg_out_left = Int32()
        msg_out_right = Int32()
        try:
            while True:
                cmdL, cmdR = map(int,input('Enter two motor commands (-255 to +255): cmdL, cmdR: ').strip().split(','))
                print(cmdL, cmdR)
                msg_out_left.data = cmdL
                msg_out_right.data = cmdR
                self.publisher_left.publish(msg_out_left)
                self.publisher_right.publish(msg_out_right)
                self.get_logger().info('Publishing: {0: 3d}, {1: 3d}'.format(msg_out_left.data, msg_out_right.data))
        except:
            traceback.print_exc()
        

def main(args=None):
    rclpy.init(args=args)

    motors_commander_instance = MotorsCommander()
    motors_commander_instance.operate()
        
    
if __name__ == '__main__':
    main()
    