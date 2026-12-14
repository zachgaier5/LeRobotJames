"""Turtlesim-style arrow controls with encoder-measured robot steps."""

import math
import os
import select
import signal
import sys
import termios
import time
import tty

from mobrob_interfaces.msg import ME439WheelDisplacements, ME439WheelSpeeds

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from teleop_key.step_controller import KeyDecoder, StepController


class TeleopKey(Node):
    """Publish wheel targets for finite moves and stop when each move finishes."""

    def __init__(self):
        """Load movement settings and subscribe directly to wheel encoders."""
        super().__init__('teleop_key')
        defaults = {
            'wheel_width_model': 0.151, 'step_distance': 0.05,
            'turn_angle': math.pi / 12, 'linear_speed': 0.05, 'angular_speed': 0.5,
            'max_wheel_speed': 0.15, 'encoder_timeout': 0.5,
            'motion_timeout': 5.0,
        }
        settings = {name: self.declare_parameter(name, value).value
                    for name, value in defaults.items()}
        settings['wheel_width'] = settings.pop('wheel_width_model')
        self.controller = StepController(**settings)
        self.publisher = self.create_publisher(ME439WheelSpeeds, '/wheel_speeds_desired', 1)
        self.encoder_subscription = self.create_subscription(
            ME439WheelDisplacements, '/wheel_displacements', self.on_encoders, 10)
        self.timer = self.create_timer(0.05, self.publish_command)

    def on_encoders(self, message):
        """Update wheel travel and immediately check whether the step is done."""
        self.controller.update_encoders(message.disp0, message.disp1, time.monotonic())
        self.publish_command()

    def handle_key(self, key):
        """Replace the current step immediately or send a stop command."""
        started = self.controller.request(key, time.monotonic())
        if started:
            self.get_logger().info(f'New step: {key}')
        elif self.controller.stop_reason == 'waiting for fresh wheel encoder data':
            self.get_logger().warning(self.controller.stop_reason)
        self.publish_command()

    def publish_command(self):
        """Publish current targets, including repeated zeros while idle."""
        was_active = self.controller.active is not None
        left, right = self.controller.command(time.monotonic())
        message = ME439WheelSpeeds()
        message.v0 = float(left)
        message.v1 = float(right)
        self.publisher.publish(message)
        if was_active and self.controller.active is None:
            self.get_logger().info(self.controller.stop_reason)

    def stop(self):
        """Publish an immediate stop command."""
        self.controller.stop()
        self.publish_command()


def main(args=None):
    """Read keys in a real terminal and restore terminal settings on exit."""
    if not sys.stdin.isatty():
        print('Run teleop_key in an interactive terminal: ros2 run teleop_key teleop_key',
              file=sys.stderr)
        return 1
    # Retain the ROS context long enough to publish a stop in finally.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    terminal_settings = None
    previous_sigterm = signal.getsignal(signal.SIGTERM)

    def terminate(signum, frame):
        raise SystemExit(0)

    try:
        node = TeleopKey()
        fd = sys.stdin.fileno()
        terminal_settings = termios.tcgetattr(fd)
        tty.setcbreak(fd)
        signal.signal(signal.SIGTERM, terminate)
        print(
            '\nArrow keys or W/A/S/D: up/forward, down/reverse, left/right pivot.\n'
            f'Each forward/reverse press: {node.controller.step_distance:.3f} m; '
            f'each turn: {math.degrees(node.controller.turn_angle):.1f} degrees.\n'
            'Each movement key immediately replaces the current step.\n'
            'Space: stop immediately. Q or Ctrl+C: stop and quit.\n', flush=True)
        decoder = KeyDecoder()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            readable, _, _ = select.select([fd], [], [], 0.02)
            if readable:
                data = os.read(fd, 64)
                if not data:
                    break
                for key in decoder.feed(data):
                    if key in ('q', '\x03', '\x04'):
                        return 0
                    node.handle_key(key)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node is not None:
                if rclpy.ok():
                    node.stop()
                node.destroy_node()
        finally:
            if terminal_settings is not None:
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, terminal_settings)
            signal.signal(signal.SIGTERM, previous_sigterm)
            if rclpy.ok():
                rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
