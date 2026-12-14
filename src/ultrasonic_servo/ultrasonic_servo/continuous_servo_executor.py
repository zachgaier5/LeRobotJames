# SPDX-License-Identifier: Apache-2.0
"""Drive a continuous-rotation servo through the existing SparkFun servo HAT."""

import math
import time

from example_interfaces.msg import Float32
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def speed_to_pulse_us(speed, neutral_us, max_offset_us, direction):
    """Convert normalized drive to pulse width; invalid commands mean stop."""
    if not math.isfinite(speed) or not -1.0 <= speed <= 1.0:
        return neutral_us
    return neutral_us + direction * max_offset_us * speed


class ContinuousServoExecutor(Node):
    """Stop on command loss even if the distance-controller process exits."""

    def __init__(self, driver=None, **kwargs):
        super().__init__('continuous_servo_executor', **kwargs)
        descriptor = ParameterDescriptor(read_only=True)
        defaults = {
            'channel': 0, 'neutral_us': 1500.0, 'max_offset_us': 400.0,
            'direction': 1, 'command_timeout_s': 0.75,
        }
        for name, value in defaults.items():
            setattr(self, name, self.declare_parameter(name, value, descriptor).value)
        if not all(math.isfinite(getattr(self, name)) for name in defaults):
            raise ValueError('All servo parameters must be finite.')
        if not 0 <= self.channel <= 15 or self.direction not in (-1, 1):
            raise ValueError('channel must be 0..15; direction must be -1 or 1.')
        if self.max_offset_us <= 0.0 or self.command_timeout_s <= 0.0:
            raise ValueError('max_offset_us and command_timeout_s must be positive.')
        if (self.neutral_us - self.max_offset_us < 1000.0
                or self.neutral_us + self.max_offset_us > 2000.0):
            raise ValueError('neutral_us +/- max_offset_us must stay within 1000..2000 us.')
        # Import only for hardware use, so ROS logic can be tested on this PC.
        if driver is None:
            import pi_servo_hat
            driver = pi_servo_hat.PiServoHat()
        self.driver = driver
        self.driver.restart()
        if self.driver.set_pwm_frequency(50) is False:
            raise RuntimeError('Could not set servo HAT PWM frequency to 50 Hz.')
        self._received_at = None
        self.stop()
        self.subscription = self.create_subscription(
            Float32, 'servo_speed_command_0', self.on_command, 1)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.check_timeout, clock=self._steady_clock)
        self.get_logger().info(
            f'Channel {self.channel}; neutral {self.neutral_us:.1f} us; '
            f'command timeout {self.command_timeout_s:.2f} s.')

    def write_pulse(self, pulse_us):
        """At 50 Hz, 1500 us is 7.5 percent duty cycle, not 1500 percent."""
        duty_percent = pulse_us * 50.0 / 10000.0
        self.driver.set_duty_cycle(self.channel, duty_percent)

    def on_command(self, message):
        """Receive normalized speed, with zero as the calibrated neutral."""
        speed = float(message.data)
        if not math.isfinite(speed) or not -1.0 <= speed <= 1.0:
            self._received_at = None
            self.stop()
            self.get_logger().warning('Invalid servo command: stopping.', throttle_duration_sec=2.0)
            return
        pulse = speed_to_pulse_us(
            speed, self.neutral_us, self.max_offset_us, self.direction)
        self.write_pulse(pulse)
        self._received_at = time.monotonic()

    def check_timeout(self):
        """Remove a stale drive request while this executor is running."""
        if (self._received_at is not None
                and time.monotonic() - self._received_at >= self.command_timeout_s):
            self.stop()
            self._received_at = None
            self.get_logger().warning('Servo command timed out: stopping.')

    def stop(self):
        """Leave this channel generating its calibrated neutral pulse."""
        self.write_pulse(self.neutral_us)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ContinuousServoExecutor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.stop()
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
