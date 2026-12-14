#!/usr/bin/python3

"""
ME 439 Intro to robotics

Move a set of 4 servos with a computer program. 
Peter Adamczyk, University of Wisconsin - Madison
Updated 2026-06-16 -- Sparkfun AutoPHat
""" 

import numpy as np
import time 
import traceback

# for Sparkfun AutoPHat
import pi_servo_hat

# Initialize Constructor
myServos = pi_servo_hat.PiServoHat()
# Restart Servo Hat (in case Hat is frozen/locked)
myServos.restart()


def interp_servo(cal_angle_range,cmd_range,angle):
    # just use the same function arguments to call an Interpolation function np.interp
    return np.interp(angle,cal_angle_range,cmd_range)    

servo_command_frequency = 30


# Shut down servos until they get a real command (temporary)
myServos.sleep()

#%% Section to set up a nice trajectory 
def main():
    
    # wake them up. 
    myServos.wake()
    
# =============================================================================
#     Simple oscillation demo - a fixed number of cycles between two commands
#        # For two chosen Microsecond values 
#        # Command the servo
#        # Sleep for 1 second
#        # Switch values and repeat
# =============================================================================
    # which servo? 
    servo_num = 0
    angle_values = np.array( [70, 90] )  # selected pair of angles to oscillate between
    for ii in range(5):   # 5 cycles
        myServos.move_servo_position(servo_num, angle_values[0])   # Command 
        time.sleep(1)  # Sleep
        
        myServos.move_servo_position(servo_num, angle_values[1])   # Command 
        time.sleep(1)  # Sleep
    
    
# =============================================================================
#     Interpolation setup - Calibrate angles
#     and use Angle commands instead of direct microseconds
# =============================================================================
    # Calibrated Angles for that servo - Increasing order
    calibrated_angle_range = np.array([-90.,90.])
    # Calibrated commands that match 
    command_range = np.array([-90,90]) # here the same because the library already has its own conversions. BUT we could still make corrections if needed. 
    
# =============================================================================
#     Interpolated oscillation demo - a fixed number of cycles between two angles
#        # For two chosen angles (30% and 70% of the way through the range above)
#        # Interpolate to find the microsecond command associated with the desired angle
#        # Command the servo
#        # Sleep for 1 second
#        # Switch angles and repeat
# =============================================================================
     # which servo? 
    servo_num = 0
    angles = calibrated_angle_range[0] + np.array( [0.3, 0.7])*(max(calibrated_angle_range)-min(calibrated_angle_range) ) 
    for ii in range(5):
        command = interp_servo(calibrated_angle_range,command_range,angles[0])  # Interpolate
        myServos.move_servo_position(servo_num, command)   # Command 
        time.sleep(1)  # Sleep
        
        command = interp_servo(calibrated_angle_range,command_range,angles[1])  # Interpolate
        myServos.move_servo_position(servo_num, command)   # Command 
        time.sleep(1)  # Sleep
        

    
# =============================================================================
#     Trajectory demo
#     command a series of angles (a Trajectory)
#     And use the interpolation above to determine microsecond commands
# =============================================================================
    # duration of trajectory
    t_max = 5.
    # How often can you send a command to the servo? 
    dt_traj = 1./servo_command_frequency
    # Time array for the trajectory
    traj_time = np.linspace(0.,t_max,int(np.ceil(t_max/dt_traj)))
    n = len(traj_time)
    # ANGLES array for the trajectory 
    traj_ang = np.linspace(-90.,90.,n)

    # which servo? 
    servo_num = 0
    
    myServos.wake()
    tstart = time.time()
    while time.time()-tstart < t_max:
        t_elapsed = time.time() - tstart
        # Find entries in the trajectory defined for times prior to (or equal to) the present time
        entries_past_or_present = traj_time <= t_elapsed
        # With the trajectory limited to those, select the last (latest) one (end of the array = index [-1])
        angle_to_command = traj_ang[entries_past_or_present][-1]
        # Interpolate to find the microsecond command associated with the desired angle
        command = interp_servo(calibrated_angle_range,command_range,angle_to_command)
        # Command the servo
        myServos.move_servo_position(servo_num, command)
        # Report to the screen
        print(angle_to_command)
        # Sleep for a short time. 
        time.sleep(dt_traj/10.)
    
    print('Success')
    
    # Shut the servos down if the window closes 
    myServos.sleep()


if __name__=="__main__":
    try:
        main()

    except:
        traceback.print_exc()
        myServos.sleep()
        pass
