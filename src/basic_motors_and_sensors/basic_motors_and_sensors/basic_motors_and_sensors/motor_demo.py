#!/usr/bin/python3

"""
ME 439 Intro to robotics
title:lab 1 - DC Motors

Peter Adamczyk 
Updated 2026-06-16
"""

#------------imports----------------
import time
import numpy as np
import qwiic_scmd

# Set up the motors 
myMotors = qwiic_scmd.QwiicScmd()
myMotors.begin()
myMotors.set_drive(0,0,0) # zero speed motor 0
myMotors.set_drive(1,0,0) # zero speed motor 1
myMotors.enable()

# Set max command (absolute max is 255, forward or backward)
max_cmd = 255

# Motor Demo -- dc - "duty cycle"
print("Ramp Up, 0 to 1.0 (100%) duty cycle forward\n")
for dc in np.arange(0,1.01,0.01):
    dc = np.clip(dc,-1.,1.)
    cmd = int(dc*max_cmd)
    myMotors.set_drive(0,0,cmd)
    myMotors.set_drive(1,0,cmd)
    time.sleep(0.05)
    
print("Ramp Down, 1.0 (100%) duty cycle forward to 0, to 1.0 (100%) duty cycle backward\n")    
for dc in np.arange(1,-1.01,-0.01):
    dc = np.clip(dc,-1.,1.)
    cmd = int(dc*max_cmd)
    myMotors.set_drive(0,0,cmd)
    myMotors.set_drive(1,0,cmd)
    time.sleep(0.05)
    
print("Ramp Up, 1.0 (100%) duty cycle backward to 0\n")    
for dc in np.arange(-1,0.01,0.01): # stops before it gets to 1
    dc = np.clip(dc,-1.,1.)
    cmd = int(dc*max_cmd)
    myMotors.set_drive(0,0,cmd)
    myMotors.set_drive(1,0,cmd)
    time.sleep(0.05)
    
myMotors.set_drive(0,0,0) # zero speed motor 0
myMotors.set_drive(1,0,0) # zero speed motor 1
myMotors.disable()


print( 'Final Duty Cycle: {0}'.format(0) )



