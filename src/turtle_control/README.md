# Turtlesim tutorials

Build once from the workspace root, then source the workspace in each terminal:

```bash
cd /home/pi/ros2_ws
source /home/pi/ros2_jazzy/install/setup.bash
colcon build --packages-select turtle_control
source install/setup.bash
```

Run graphical commands from a desktop terminal or a session with working X forwarding.
Stop a launch with Ctrl+C. Closing the turtlesim window also stops the other nodes
started by that launch.

## Automatic movement

```bash
ros2 launch turtle_control turtlesim_with_control.launch.py
```

Starts `/sim` and `/turtle_commander_varying`. The controller publishes
`geometry_msgs/msg/Twist` on `/turtle1/cmd_vel` every 0.1 seconds. Forward velocity
is `sin(t) + 0.5` units/s and turn rate is `1.5*cos(2*t)` radians/s, where `t` is
the ROS clock time in seconds. The turtle follows a changing curved path, sometimes
reversing; this controller does not avoid walls.

To use the other existing controller:

```bash
ros2 launch turtle_control turtlesim_with_control.launch.py controller:=constant
```

It publishes every 0.5 seconds with forward velocity 1 unit/s and turn rate
1.5 radians/s, producing a counterclockwise circle of radius about 0.67 units.

Both simulator and controller accept the same namespace, for example:

```bash
ros2 launch turtle_control turtlesim_with_control.launch.py namespace:=demo
```

Commands then go to `/demo/turtle1/cmd_vel`.

## Inspect the ROS graph

```bash
ros2 launch turtle_control turtlesim_with_rqt_graph.launch.py
```

Starts `/turtlesim1/sim` and the `rqt_graph` window. It does not start a controller,
so the turtle initially stays still. In another sourced terminal, start keyboard
control in the matching namespace:

```bash
ros2 run turtlesim turtle_teleop_key --ros-args -r __ns:=/turtlesim1
```

Keep focus in the teleop terminal and use the arrow keys. Alternatively, start
one automatic controller:

```bash
ros2 run turtle_control turtle_commander_varying --ros-args -r __ns:=/turtlesim1
```

Refresh `rqt_graph` after starting the controller to see the publisher connected
to the simulator through `/turtlesim1/turtle1/cmd_vel`. Idle nodes or topics may
be hidden by the viewer's filters. The graph launch accepts `namespace:=demo`
too; use that same namespace for the controller. Separately started controllers
must be stopped in their own terminal.

The original file paths still work after building and sourcing:

```bash
ros2 launch src/tut/turtlesim_with_control.launch.py
ros2 launch src/tut/turtlesim_with_rqt_graph.launch.py
```

The canonical launch files live inside the package at
`turtle_control/turtle_control/launch/` and are installed with it.
