# SPDX-License-Identifier: Apache-2.0
"""Turn raw sensors_A0 readings into continuous-rotation servo speed commands."""

import math
import time

from example_interfaces.msg import Float32, Int32
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def sensor_to_speed(reading, close_reading=13, far_reading=300,
                    max_speed=1.0, min_speed=0.1):
    """Map close to maximum drive and far to low drive in the same direction."""
    if not math.isfinite(reading) or reading <= 0:
        return min_speed
    # 13 -> maximum; 300 and above (including 500) -> minimum.
    fraction = (far_reading - reading) / (far_reading - close_reading)
    return min_speed + (max_speed - min_speed) * max(0.0, min(1.0, fraction))


class SensorsToServoCommand(Node):
    """Keep spinning in one direction; closer readings increase the command."""

    def __init__(self, **kwargs):
        super().__init__('sensors_to_servo_command', **kwargs)
        descriptor = ParameterDescriptor(read_only=True)
        defaults = {
            'close_reading': 13, 'far_reading': 300,
            'min_speed': 0.1, 'max_speed': 1.0,
            'sensor_timeout_s': 0.5, 'publish_rate_hz': 20.0,
        }
        for name, value in defaults.items():
            setattr(self, name, self.declare_parameter(name, value, descriptor).value)
        if not all(math.isfinite(getattr(self, name)) for name in defaults):
            raise ValueError('All controller parameters must be finite.')
        if not 0 < self.close_reading < self.far_reading:
            raise ValueError('Require 0 < close_reading < far_reading.')
        if not 0.0 <= self.min_speed <= self.max_speed <= 1.0:
            raise ValueError('Require 0 <= min_speed <= max_speed <= 1.')
        if self.sensor_timeout_s <= 0.0 or not 1.0 <= self.publish_rate_hz <= 100.0:
            raise ValueError('Timeout must be positive and rate must be 1..100 Hz.')
        self._reading = None
        self._received_at = None
        self.publisher = self.create_publisher(Float32, 'servo_speed_command_0', 1)
        self.subscription = self.create_subscription(
            Int32, 'sensors_A0', self.on_reading, 1)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(
            1.0 / self.publish_rate_hz, self.publish_command,
            clock=self._steady_clock)
        self.get_logger().info(
            f'sensors_A0: maximum {self.max_speed:.2f} at {self.close_reading}, '
            f'low {self.min_speed:.2f} at {self.far_reading} and above; '
            'starting at low speed.')

    def on_reading(self, message):
        """Store raw sensor data; invalid readings fall back to low speed."""
        reading = message.data
        if reading <= 0:
            self._reading = None
            self._received_at = None
            self.publisher.publish(Float32(data=float(self.min_speed)))
            return
        self._reading = reading
        self._received_at = time.monotonic()

    def publish_command(self):
        """Start and fall back to low speed; use fresh readings to speed up."""
        speed = self.min_speed
        if (self._received_at is not None
                and time.monotonic() - self._received_at < self.sensor_timeout_s):
            speed = sensor_to_speed(
                self._reading, self.close_reading, self.far_reading,
                self.max_speed, self.min_speed)
        message = Float32()
        message.data = float(speed)
        self.publisher.publish(message)

    def publish_stop(self):
        """Publish the normalized stop value."""
        self.publisher.publish(Float32(data=0.0))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SensorsToServoCommand()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish_stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
