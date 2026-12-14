# Paths with encoder dead reckoning

Build this source tree and source its overlay (the DR entry point and launch files
must be installed before launching):

```bash
cd /home/pi/ros2_ws/src
colcon build --base-paths mobrob --packages-select mobrob --symlink-install --build-base build_dr --install-base install_dr
source install_dr/setup.bash
```

Run the physical robot:

```bash
ros2 launch mobrob mobile_robot_operate_param_DR.launch.py path_name:=rounded_square
```

For a terminal without a graphical display, append `animate:=false`. Serial
Arduino sensors are optional and disabled by default because the wheel controller
reads its encoders directly through GPIO. Enable them with
`use_serial_sensors:=true` if needed.

Run the same path in simulation:

```bash
ros2 launch mobrob mobile_robot_simulate_param_DR.launch.py path_name:=figure_eight animate:=false
```

Available `path_name` values:

| Path | Planned motion |
| --- | --- |
| `rounded_square` (default) | Four 0.30 m lines with 0.20 m radius quarter-circle corners |
| `square` | Four 0.30 m lines, pauses, and 90 degree pivots |
| `figure_eight` | One 0.20 m radius left circle, then one right circle |
| `out_and_back` | Forward 0.30 m, pause, reverse 0.30 m |

Plans are defined with `plan_line`, `plan_arc`, `plan_pivot`, and `plan_pause` in
`mobrob/set_desired_wheel_speeds_by_path_specs.py`. Forward speed is 0.10 m/s and
pivot speed is 1.0 rad/s. The startup delay defaults to 5 seconds; override it
with `initial_delay:=5.0`. All plans finish with a 2 second pause and then hold
zero wheel speed commands until the launch is stopped with Ctrl+C.

The physical data flow is:

`path functions → /wheel_speeds_desired → wheel_control → GPIO encoder counts
→ /wheel_displacements → dead_reckoning → /robot_pose_estimated → animator`

Simulation feeds `/wheel_displacements_simulated` into the same DR subscription
using a launch remapping. Distances are cumulative meters. Dead reckoning uses
wheel-distance increments and `wheel_width_model` to estimate position and
heading. In this project's coordinate convention, heading zero points along +y
and positive heading turns left toward −x.

These are timed, open-loop path commands with wheel speed feedback; the estimated
pose does not steer the path. Real-world path comparison is left to measurement.

Check the estimates in another sourced terminal:

```bash
ros2 topic echo /robot_pose_estimated
```
