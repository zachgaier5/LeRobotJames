#!/usr/bin/env python3
"""Command open-loop paths built from lines, arcs, pivots, and pauses."""

from mobrob.me439_mobile_robot_class_v01 import robot

from mobrob_interfaces.msg import ME439WheelSpeeds

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

PATH_NAMES = ('rounded_square', 'square', 'figure_eight', 'out_and_back')


def plan_path(planner, path_name):
    """Return stages of [duration (s), left speed (m/s), right speed (m/s)]."""
    speed = 0.10
    stages = [planner.plan_pause(0.5)]
    if path_name == 'rounded_square':
        # Four straight sides with smooth, counterclockwise quarter-circle turns.
        for _ in range(4):
            stages.extend([
                planner.plan_line(speed, 0.30),
                planner.plan_arc(0.20, speed, np.pi / 2),
            ])
    elif path_name == 'square':
        # Stop at each corner, then pivot counterclockwise by 90 degrees.
        for _ in range(4):
            stages.extend([
                planner.plan_line(speed, 0.30),
                planner.plan_pause(0.5),
                planner.plan_pivot(1.0, np.pi / 2),
            ])
    elif path_name == 'figure_eight':
        # Left loop followed by right loop; signs of radius and angle agree.
        stages.extend([
            planner.plan_arc(0.20, speed, 2 * np.pi),
            planner.plan_arc(-0.20, speed, -2 * np.pi),
        ])
    elif path_name == 'out_and_back':
        stages.extend([
            planner.plan_line(speed, 0.30),
            planner.plan_pause(0.5),
            planner.plan_line(-speed, -0.30),
        ])
    else:
        raise ValueError(f'Unknown path {path_name!r}; choose from {PATH_NAMES}')
    stages.append(planner.plan_pause(2.0))
    return np.asarray(stages, dtype=float)


class SetDesiredWheelSpeedsByPathSpecsNode(Node):
    """Publish the current stage repeatedly, including a stop after completion."""

    def __init__(self):
        """Load a path and begin publishing its timed wheel targets."""
        super().__init__('set_desired_wheel_speeds_by_path_specs')
        self.pub_speeds = self.create_publisher(
            ME439WheelSpeeds, '/wheel_speeds_desired', 1)
        self.msg_out = ME439WheelSpeeds()
        self.stage = -1  # Ensures the first stage is sent, even if it is motion.
        self.completed = False
        self.initial_delay = self.declare_parameter('initial_delay', 5.0).value
        self.path_name = self.declare_parameter('path_name', 'rounded_square').value
        self.set_stage_settings()
        self.tstart = self.get_clock().now()
        self.timer = self.create_timer(0.05, self.timer_command_callback)
        self.get_logger().info(
            f'Path: {self.path_name}; startup delay: {self.initial_delay:.1f} s; '
            f'path duration: {self.stage_settings_array[-1, 0]:.1f} s')

    def set_stage_settings(self):
        """Use nominal geometry to plan the wheel commands."""
        self.wheel_width = self.declare_parameter('wheel_width_model', 0.151).value
        self.body_length = self.declare_parameter('body_length', 0.235).value
        self.wheel_radius = self.declare_parameter('wheel_radius_model', 0.030).value
        geometry = [self.wheel_width, self.body_length, self.wheel_radius]
        if not np.all(np.isfinite(geometry)) or min(geometry) <= 0:
            raise ValueError('Robot dimensions must be finite and positive')
        if not np.isfinite(self.initial_delay) or self.initial_delay < 0:
            raise ValueError('initial_delay must be finite and nonnegative')
        planner = robot(*geometry)
        self.stage_settings_array = plan_path(planner, self.path_name)
        if (not np.all(np.isfinite(self.stage_settings_array))
                or np.any(self.stage_settings_array[:, 0] <= 0)):
            raise ValueError('Path stages must be finite with positive durations')
        # First column becomes elapsed times at which each stage ends.
        self.stage_settings_array[:, 0] = np.cumsum(self.stage_settings_array[:, 0])

    def stop(self):
        """Send zero wheel speed targets."""
        self.msg_out.v0 = 0.0
        self.msg_out.v1 = 0.0
        self.pub_speeds.publish(self.msg_out)

    def timer_command_callback(self):
        """Send the target for the current time, or stop outside the path."""
        elapsed = ((self.get_clock().now() - self.tstart).nanoseconds * 1e-9
                   - self.initial_delay)
        if elapsed < 0:
            self.stop()
            return
        stage = int(np.searchsorted(self.stage_settings_array[:, 0], elapsed,
                                    side='right'))
        if stage >= len(self.stage_settings_array):
            self.stop()
            if not self.completed:
                self.completed = True
                self.get_logger().info('All stages complete; holding zero wheel speeds')
            return
        if stage != self.stage:
            self.stage = stage
            self.get_logger().info(f'Stage {stage + 1}/{len(self.stage_settings_array)}')
        self.msg_out.v0 = float(self.stage_settings_array[stage, 1])
        self.msg_out.v1 = float(self.stage_settings_array[stage, 2])
        # Repeated publication also reaches subscribers that join after a transition.
        self.pub_speeds.publish(self.msg_out)


def main(args=None):
    """Run the command node and stop on normal shutdown or an error."""
    # Keep the context alive through KeyboardInterrupt so finally can send a stop.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = SetDesiredWheelSpeedsByPathSpecsNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
