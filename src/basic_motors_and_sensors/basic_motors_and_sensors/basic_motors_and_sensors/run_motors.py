#!/usr/bin/env python3
"""
Peter Adamczyk 
Updated 2026-06-16
"""

import time
import qwiic_scmd

# set up the motors
myMotors = qwiic_scmd.QwiicScmd()
myMotors.begin()
myMotors.enable()

myMotors.set_drive(0,0,100) # zero speed motor 0
myMotors.set_drive(1,0,100)

time.sleep(2)

myMotors.set_drive(0,0,0) # zero speed motor 0
myMotors.set_drive(1,0,0)
