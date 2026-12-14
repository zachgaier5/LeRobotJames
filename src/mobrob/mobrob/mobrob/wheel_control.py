#!/usr/bin/env python3

# =============================================================================
# Peter G. Adamczyk
# 2018-10
# Updated 2025-02-22
# Updated 2026-06-12 Ashvin Anilkumar
# Updated 2026-07-01 Peter Adamczyk
# =============================================================================

# This program is a ROS2 node for setting up closed-loop control of DC motors with quadrature encoders.
## Wheel Control using SparkFun Auto PHat

import sys
import time
import qwiic_scmd
import qwiic_dual_encoder_reader # for encoder signals from AutoPHat
from gpiozero import RotaryEncoder # for encoder signals from GPIOZero

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

# IMPORT the custom messages: 
# we import it from the ROS package we created it in (here "mobrob_interfaces") with an extension of .msg ...
# and actually import the message type by name (here "ME439SensorsRaw" and others)
from mobrob_interfaces.msg import ME439SensorsRaw, ME439WheelSpeeds, ME439MotorCommands, ME439WheelAngles, ME439WheelDisplacements

# IMPORT the "encoders_and_motors" module so we can call its pieces as functions. 
import mobrob.encoders_and_motors as encmot
from mobrob.runaway_guard import RunawayGuard
        
# Choose where to get Encoder signals
use_AutoPHat = False
use_GPIOZero = True

class WheelControlNode(Node): 
    def __init__(self): 
        super().__init__('wheel_control_phat')
        
        # Subscribe to "wheel_speeds_desired" to get values for the controller. 
        self.sub_wheel_speeds = self.create_subscription(ME439WheelSpeeds, '/wheel_speeds_desired', self.set_wheel_speed_targets, 1)
        #   NOTE the Callback to the "self.set_wheel_speed_targets" method, which will update the setting of a motor controller that is called from the main loop below. 
       
        # Encoders and Motors via SparkFun AutoPHAT (Qwiic I2C)
        self.myMotors = qwiic_scmd.QwiicScmd()        
        self.myMotors.begin()        
        self.myMotors.set_drive(0,0,0) # args: (motorID, dir, cmd)  
        self.myMotors.set_drive(1,0,0) # args: (motorID, dir, cmd)  
        self.myMotors.enable()
        
        # Determine which encoders to use
        if use_AutoPHat:
            self.myEncoders = qwiic_dual_encoder_reader.QwiicDualEncoderReader()
            self.myEncoders.begin()     
        
        elif use_GPIOZero:
            self.e0 = RotaryEncoder(17,27,max_steps=0,bounce_time=None)
            self.e1 = RotaryEncoder(23,24,max_steps=0,bounce_time=None)
        
        else: 
            raise("No Encoder Selected")
        
        # This Publish Wheel Displacements for use in Dead Reckoning
        self.pub_motor_commands = self.create_publisher(ME439MotorCommands, '/motor_commands', 1)
        self.pub_wheel_displacements = self.create_publisher(ME439WheelDisplacements, '/wheel_displacements', 1)
        ### Consider also ME439MotorCommands and ME439WheelAngles

        # Attributes to keep track of time rate and times through the loop
        self.t_previous = self.get_clock().now()
        self.publishCount=0
        
        # Parameters
        self.counts_per_encoder_revolution = self.declare_parameter('counts_per_encoder_revolution', 12.0).value
        self.gear_ratio = self.declare_parameter('gear_ratio', 120.0).value
        self.wheel_radius = self.declare_parameter('wheel_radius_model', 0.030).value 
        
        self.encoder_update_rate_hz = self.declare_parameter('encoder_update_rate_hz', 100.0).value 
        
        self.e0_direction_sign = self.declare_parameter('left_encoder_sign', 1).value 
        self.e1_direction_sign = self.declare_parameter('right_encoder_sign', -1).value 
        
        self.m0_direction_sign = self.declare_parameter('left_motor_sign', 1).value 
        self.m1_direction_sign = self.declare_parameter('right_motor_sign', -1).value 
        
        self.integral_error_max = self.declare_parameter('vel_integral_limit', 0.2).value 
        self.integral_resetting = self.declare_parameter('integral_resetting', False).value 
        self.cmd_rate_of_change_max = self.declare_parameter('cmd_rate_of_change_max', 200.0).value 
        self.motor_command_max = self.declare_parameter('motor_command_max', 1.0).value 
        self.motor_driver_full_scale = self.declare_parameter('motor_driver_full_scale', 255).value 
        
        self.Kf0 = self.declare_parameter('vel_left_f', 0.).value 
        self.Kp0 = self.declare_parameter('vel_left_p', 2.).value 
        self.Ki0 = self.declare_parameter('vel_left_i', 20.0).value 
        self.Kd0 = self.declare_parameter('vel_left_d', 0.01).value 
        self.Kf1 = self.declare_parameter('vel_right_f', 0.).value 
        self.Kp1 = self.declare_parameter('vel_right_p', 2.).value 
        self.Ki1 = self.declare_parameter('vel_right_i', 20.0).value 
        self.Kd1 = self.declare_parameter('vel_right_d', 0.01).value 
        
        # Max encoder increment (full speed) - useful for eliminating errors
        self.max_enc_incr = self.declare_parameter('max_enc_incr', 100.0).value

        # Runaway cut-off (see runaway_guard.py): latches the motors off until restart.
        p = lambda name, default: self.declare_parameter(name, default).value
        self.runaway_guard_enabled = p('runaway_guard_enabled', True)
        guard_args = dict(overspeed=p('runaway_overspeed', 0.35),
                          wrong_way_speed=p('runaway_wrong_way_speed', 0.06),
                          idle_speed=p('runaway_idle_speed', 0.10),
                          trip_time=p('runaway_trip_time', 0.3),
                          saturation=p('runaway_saturation', 0.95),
                          saturation_time=p('runaway_saturation_time', 1.0),
                          stall_command=p('runaway_stall_command', 0.5),
                          stall_speed=p('runaway_stall_speed', 0.02),
                          stall_time=p('runaway_stall_time', 1.0))
        self.runaway_guards = [RunawayGuard(**guard_args), RunawayGuard(**guard_args)]
        self.runaway = None 
        self.wheel_command_timeout = p('wheel_command_timeout', 0.0)
        self.last_wheel_command = -float('inf')
        self.wheel_command_expired = False


        #Make messages to fill later.
        self.msg_motor_commands = ME439MotorCommands()
        self.msg_motor_commands.cmd0 = 0
        self.msg_motor_commands.cmd1 = 0
        
        self.msg_wheel_angles = ME439WheelAngles()
        self.msg_wheel_angles.ang0 = 0. 
        self.msg_wheel_angles.ang1 = 0. 
        
        self.msg_wheel_displacements = ME439WheelDisplacements()
        self.msg_wheel_displacements.disp0 = 0.
        self.msg_wheel_displacements.disp1 = 0.

        #==============================================================================
        #     # Create two Quadrature Encoder instances, one for each wheel 
        #==============================================================================
        #   constructor function call: new_variable = encmot.quadrature_encoder(serial_string_identifier, counts_per_encoder_revolution, gear_ratio, wheel_radius, forward_encoder_rotation_sign)
        self.qe0 = encmot.quadrature_encoder(self.counts_per_encoder_revolution,self.gear_ratio, self.wheel_radius, self.e0_direction_sign, self.max_enc_incr)
        self.qe1 = encmot.quadrature_encoder(self.counts_per_encoder_revolution,self.gear_ratio, self.wheel_radius, self.e1_direction_sign, self.max_enc_incr)
        
        #==============================================================================
        #     # Create two motor controller instances, one for each wheel
        #==============================================================================
        #   constructor function call: FPID_controller (): new_object = encmot.FPID_controller(motor,Kf, Kp,Ki,Kd, error_integral_limit=np.inf, integral_resetting = True, motor_command_max_rate_of_change=1500., forward_motor_command_sign=1)
        self.mc0 = encmot.FPID_controller(Kf=self.Kf0, Kp=self.Kp0, Ki=self.Ki0, Kd=self.Kd0, error_integral_limit = self.integral_error_max, integral_resetting = self.integral_resetting, motor_command_max_rate_of_change = self.cmd_rate_of_change_max, motor_command_max = self.motor_command_max, forward_motor_command_sign = self.m0_direction_sign)
        self.mc1 = encmot.FPID_controller(Kf=self.Kf1, Kp=self.Kp1, Ki=self.Ki1, Kd=self.Kd1, error_integral_limit = self.integral_error_max, integral_resetting = self.integral_resetting, motor_command_max_rate_of_change = self.cmd_rate_of_change_max, motor_command_max = self.motor_command_max, forward_motor_command_sign = self.m1_direction_sign)

        self.update_all()
        
        self.timer = self.create_timer(1.0/self.encoder_update_rate_hz, self.update_all)

    #==============================================================================
    # # Function to send updated Commands directly to the motor controllers.
    #==============================================================================
    #   These commands come from the Subscriber above. 
    def set_wheel_speed_targets(self, msg_in):
        if self.runaway or self.check_wheel_command_timeout():
            return  # motors latched off after a runaway
        self.last_wheel_command = time.monotonic()
        self.mc0.update_target_value(msg_in.v0)
        self.mc1.update_target_value(msg_in.v1)
        
    def check_wheel_command_timeout(self):
        if (not self.wheel_command_expired and self.wheel_command_timeout > 0
                and (self.mc0.target != 0.0 or self.mc1.target != 0.0)
                and time.monotonic() - self.last_wheel_command >= self.wheel_command_timeout):
            self.wheel_command_expired = True
            self.mc0.update_target_value(0.0)
            self.mc1.update_target_value(0.0)
            self.get_logger().error('Wheel commands timed out. Motors locked until wheel_control restarts.')
        return self.wheel_command_expired

    def update_all(self):  
        self.check_wheel_command_timeout()
        
        # Get Encoder Readings
        if use_AutoPHat:
            #read the encoders - SparkFun Auto PHat:
            leftEnc = self.myEncoders.count1 
            rightEnc = self.myEncoders.count2 
        elif use_GPIOZero: 
            #read the encoders - GPIOZero:
            leftEnc = self.e0.steps * 4  # *4 is because the GPIOZero version divided by 4, it's weird. 
            rightEnc = self.e1.steps * 4 # *4 is because the GPIOZero version divided by 4, it's weird.
        
        
        # get the time basis
        t = self.get_clock().now() 
        dt = (t-self.t_previous).nanoseconds*1e-9
        self.t_previous = t # store it for the next round

        #processing for left encoder #0.
        #update PID loops
        self.qe0.update(leftEnc, dt)
        # print("wheel0: {} mps".format(self.qe0.meters_per_second))
        self.mc0.update_current_value(self.qe0.meters_per_second, dt) 
        if self.runaway:
            self.mc0.motor_command = 0.  # latched off after a runaway
        elif self.mc0.target == 0.:
            # Stop means stop: otherwise a wound-up integral keeps the motor powered
            # (2026-12-10: 73-100 % on the right motor while the follower asked for 0).
            self.mc0.error_integral = 0.
            self.mc0.motor_command = 0.
        self.myMotors.set_drive(0,0,int(self.mc0.motor_command*self.motor_driver_full_scale)) # args: (motorID, dir, cmd) 
        # print("wheel0: {}".format(int(self.mc0.motor_command*self.motor_driver_full_scale)))
                                      
        #processing for right encoder #1.
        #update PID loops
        self.qe1.update(rightEnc, dt)
        # print("wheel1: {} mps".format(self.qe1.meters_per_second))
        self.mc1.update_current_value(self.qe1.meters_per_second, dt) 
        if self.runaway:
            self.mc1.motor_command = 0.  # latched off after a runaway
        elif self.mc1.target == 0.:
            # Stop means stop: otherwise a wound-up integral keeps the motor powered
            # (2026-12-10: 73-100 % on the right motor while the follower asked for 0).
            self.mc1.error_integral = 0.
            self.mc1.motor_command = 0.
        self.myMotors.set_drive(1,0,int(self.mc1.motor_command*self.motor_driver_full_scale)) # args: (motorID, dir, cmd) 

        if self.runaway_guard_enabled:
            self.check_runaway(dt)
        # print("wheel1: {}".format(int(self.mc1.motor_command*self.motor_driver_full_scale)))

        
        #only publish every 10 loops to avoid overloading ROS (should be ~10Hz)
        self.publishCount = self.publishCount +1
        if (self.publishCount % 10 == 0):
            # Pack and send messages
            self.msg_motor_commands.cmd0 = self.mc0.motor_command
            self.msg_wheel_angles.ang0 = self.qe0.radians
            self.msg_wheel_displacements.disp0 = self.qe0.meters
            self.msg_motor_commands.cmd1 = self.mc1.motor_command
            self.msg_wheel_angles.ang1 = self.qe1.radians
            self.msg_wheel_displacements.disp1 = self.qe1.meters
        
            self.pub_motor_commands.publish(self.msg_motor_commands)
            # Publish a message to the "/robot_wheel_angles" topic
            # self.pub_wheel_angles.publish(self.msg_wheel_angles)
            # Publish a message to the "/robot_wheel_displacements" topic
            self.pub_wheel_displacements.publish(self.msg_wheel_displacements)



    def check_runaway(self, dt):
        if self.runaway:
            return
        for name, guard, qe, mc in (('left', self.runaway_guards[0], self.qe0, self.mc0),
                                    ('right', self.runaway_guards[1], self.qe1, self.mc1)):
            reason = guard.update(mc.target, qe.meters_per_second, mc.motor_command, dt)
            if reason:
                self.runaway = f'{name} wheel {reason}'
                break
        if not self.runaway:
            return
        for mc in (self.mc0, self.mc1):
            mc.target = 0.
            mc.error_integral = 0.
            mc.motor_command = 0.
        self.myMotors.set_drive(0, 0, 0)
        self.myMotors.set_drive(1, 0, 0)
        self.get_logger().error(
            f'RUNAWAY CUT-OFF: {self.runaway}. Motors stopped and locked until wheel_control '
            'restarts. Check the battery (dmesg | grep -i undervolt) and CPU load.')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WheelControlNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is None:
                motors = qwiic_scmd.QwiicScmd()
            else:
                motors = node.myMotors
            for action, args in ((motors.set_drive, (0, 0, 0)),
                                 (motors.set_drive, (1, 0, 0)), (motors.disable, ())):
                try:
                    action(*args)
                except OSError as exc:
                    print(f'Motor shutdown {action.__name__}{args} failed: {exc}', file=sys.stderr)
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()



if __name__ == '__main__':
    try: 
        main()
    except KeyboardInterrupt : 
        pass

