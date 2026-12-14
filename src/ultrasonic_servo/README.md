# sensors_to_servo_command

Keep the continuous-rotation servo spinning in one direction while this node is
running. Lower raw `sensors_A0` readings increase the speed command.

| Raw sensor reading | Speed command |
| --- | --- |
| 13 or closer (positive) | 1.0: maximum configured drive |
| 100 | about 0.727 |
| 200 | about 0.414 |
| 300 through 500, and higher | 0.1: low drive |

The sensor's observed range is 13–500. Following the requested low-speed point,
the command decreases linearly from 13 to 300, then stays low from 300 onward.
All normal commands are positive, so the requested direction stays the same.
The node starts at low drive before the first reading. Invalid readings or no
fresh readings for 0.5 seconds also use low drive, rather than a stop command.
These values are raw sensor readings, not distances in meters.

```text
sensors_node
  -> sensors_A0 (example_interfaces/msg/Int32)
  -> sensors_to_servo_command
  -> servo_speed_command_0 (example_interfaces/msg/Float32)
  -> continuous_servo_executor
  -> SparkFun servo HAT channel 0
```

## Copy and build

On the PC in the VS Code WSL terminal:

```bash
scp ~/ros2_ws/ultrasonic_servo_source.tar.gz pi@10.141.113.143:~/
ssh pi@10.141.113.143
```

On the Pi, stop the previous servo launch, then:

```bash
mkdir -p ~/ros2_ws/src
tar -xzf ~/ultrasonic_servo_source.tar.gz -C ~/ros2_ws/src
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ultrasonic_servo
source install/setup.bash
```

## Run

With your working Arduino sensor reader running:

```bash
ros2 launch ultrasonic_servo proximity_servo.launch.py
```

This launches the sensor-to-speed node and the matching continuous-servo executor.
If the sensor reader is not already running, add `start_sensors:=true`.
The original angle-based `servo_executor`, `servo_commander`, and servo examples
should be stopped so they do not compete with this control. The Pi needs the same
`pi_servo_hat` library used by the existing class servo examples.

To run only the requested controller node with the new executor already running:

```bash
ros2 run ultrasonic_servo sensors_to_servo_command
```

## Settings

Stop and relaunch to change settings, for example:

```bash
ros2 launch ultrasonic_servo proximity_servo.launch.py min_speed:=0.2 max_speed:=0.8
```

- `close_reading` (13): reading that requests maximum drive.
- `far_reading` (300): reading that reaches low drive; higher readings stay low.
  Set `far_reading:=500` if you want the decrease to continue all the way to 500.
- `min_speed` (0.1) and `max_speed` (1.0): normalized drive bounds, with
  `0 <= min_speed <= max_speed <= 1`.
- `direction` (1): fixed rotation direction; set to -1 to reverse it for the run.
- `neutral_us` (1500.0), `max_offset_us` (400.0), `channel` (0): servo HAT settings.

Commands specify pulse offset, not measured RPM. With the default direction,
neutral and offset, low drive gives 1540 microseconds and maximum gives 1900
microseconds. A calibrated neutral is needed for these to represent one direction
on your actual servo. The driver API is documented in the
[SparkFun PiServoHat reference](https://docs.sparkfun.com/piservohat_py/classpi__servo__hat_1_1_pi_servo_hat.html).

If the servo reverses physically, confirm only this launch is controlling it and
check its neutral. To request neutral for calibration, run:

```bash
ros2 launch ultrasonic_servo proximity_servo.launch.py min_speed:=0.0 max_speed:=0.0
```

Adjust `neutral_us` until it stops, then reuse that value during normal operation.
Normal operation keeps spinning even without sensor readings. Ctrl+C stops the
executor, which requests neutral; it also requests neutral if controller commands
cease for 0.75 seconds while the executor is still running.

## PC check without hardware

Run in a sourced PC terminal:

```bash
ros2 launch ultrasonic_servo proximity_servo.launch.py hardware:=false
```

In separate sourced PC terminals:

```bash
ros2 topic pub -r 10 /sensors_A0 example_interfaces/msg/Int32 '{data: 100}'
ros2 topic echo /servo_speed_command_0
```

Expect about 0.727 at 100, 1.0 at 13, and 0.1 at 300–500. Before readings arrive,
or after stopping the test publisher, the command is 0.1.

```bash
colcon test --packages-select ultrasonic_servo --event-handlers console_direct+
colcon test-result --test-result-base build/ultrasonic_servo
```
