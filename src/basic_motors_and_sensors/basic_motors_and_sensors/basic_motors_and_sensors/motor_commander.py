#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created 2025-06-19
Updated 2026-06-16 -- adapt to Sparkfun AutoPHat

@author: Peter Adamczyk
"""

import rclpy
from rclpy.node import Node
import traceback

from example_interfaces.msg import Int32


class MotorCommander(Node):

    def __init__(self):
        super().__init__('motor_commander')
        self.publisher_ = self.create_publisher(Int32, 'motor_command_left', 1)

    def operate(self):
        msg_out = Int32()
        try:
            while True:
                cmd = int(input('Enter left motor command (-255 to +255):  ').strip())
                msg_out.data = cmd
                self.publisher_.publish(msg_out)
                self.get_logger().info('Publishing: %3d' % msg_out.data)
        except:
            traceback.print_exc()


def main(args=None):
    rclpy.init(args=args)

    motor_commander_instance = MotorCommander()
    motor_commander_instance.operate()
    # NOTE that this instance has an infinite loop in it, so we don't have to "spin" the node to keep it from ending.
#    rclpy.spin(motor_commander_instance)

    rclpy.shutdown()





if __name__ == '__main__':
    main()
    
    
    