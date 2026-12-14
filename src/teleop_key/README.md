# Keyboard steps for mobrob

Use arrow keys like turtlesim, or W/A/S/D. Forward and reverse each request one
**0.05 m step**, measured from the average change in the two wheel encoders.
Left/right each request a **15 degree pivot**. Space stops immediately;
Q or Ctrl+C stops and exits. Other unrecognized keys also stop.

Each movement key immediately replaces the current step, using the latest wheel
encoder reading as its new starting point. You can change direction without
waiting for a step to finish, and there is no delay between accepted keypresses.
For example, W then A starts a forward step, cancels its unfinished portion, and
immediately requests a left pivot. Moves are never queued.

Pressing W again while moving requests another 0.05 m from the latest encoder
position. Holding a key generates keyboard autorepeat, which continually renews
the target; the last received key defines the final step. Tap keys for individual
steps, or use Space to stop immediately.

Build and source the packages:

```bash
cd /home/pi/ros2_ws/src
colcon build --base-paths mobrob teleop_key --packages-select mobrob teleop_key --symlink-install --build-base build_dr --install-base install_dr
source /home/pi/ros2_ws/src/install_dr/setup.bash
```

In terminal 1, start the physical robot's wheel controller and dead reckoning:

```bash
ros2 launch teleop_key robot_teleop.launch.py
```

In terminal 2, source the same overlay and run the keyboard node:

```bash
source /home/pi/ros2_ws/src/install_dr/setup.bash
ros2 run teleop_key teleop_key --ros-args --params-file /home/pi/ros2_ws/src/mobrob/config/mobrob_params.yaml
```

Keep keyboard focus in terminal 2. This node needs an interactive terminal, so it
runs separately from the backend launch. The backend starts no automatic path
controller. Use it instead of `mobile_robot_operate_param_DR.launch.py`, since
running two publishers on `/wheel_speeds_desired` would compete for motor control.
Append `animate:=true` to the backend launch to display the DR path on a desktop.

For simulation, terminal 1 runs:

```bash
ros2 launch teleop_key simulate_teleop.launch.py
```

Terminal 2 runs the keyboard node with its encoder subscription remapped:

```bash
ros2 run teleop_key teleop_key --ros-args -r /wheel_displacements:=/wheel_displacements_simulated
```

The node publishes `mobrob_interfaces/msg/ME439WheelSpeeds` on
`/wheel_speeds_desired` and subscribes to cumulative wheel distances on
`/wheel_displacements`. DR independently consumes those same encoder distances
and publishes `/robot_pose_estimated`; the keyboard controller does not use DR.

If you want to record the hardware experiment in a third terminal:

```bash
ros2 bag record -o teleop_dr /wheel_speeds_desired /wheel_displacements /robot_pose_estimated
```

For simulation, replace `/wheel_displacements` with
`/wheel_displacements_simulated` in the recording command.

Defaults are 0.05 m/s translation, 0.5 rad/s turning, and a 0.15 m/s wheel speed
cap. Change settings with ROS parameters, for example `-p linear_speed:=0.04` or
`-p turn_angle:=0.174532925` (10 degrees in radians). Movement stops if encoder
messages disappear for 0.5 seconds, or if a step takes longer than 5 seconds.
It slows near the endpoint and commands zero within 1 mm of the translation
target. Actual travel can differ due to inertia, wheel slip, and encoder sampling;
0.05 m is the encoder-measured target, rather than an external position measurement.

Stop teleop with Q or Ctrl+C, then stop the backend launch with Ctrl+C.
