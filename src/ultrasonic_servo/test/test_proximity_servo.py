"""Exercise the sensor mapping and ROS pipeline without a physical servo HAT."""

import os
import time

from example_interfaces.msg import Float32, Int32
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from ultrasonic_servo.continuous_servo_executor import (
    ContinuousServoExecutor, speed_to_pulse_us,
)
from ultrasonic_servo.sensors_to_servo_command import (
    SensorsToServoCommand, sensor_to_speed,
)


@pytest.mark.parametrize('reading, expected', [
    (13, 1.0), (100, 0.7271777003484321), (300, 0.1),
    (500, 0.1), (1, 1.0), (1023, 0.1), (0, 0.1), (-1, 0.1),
])
def test_raw_sensor_range_and_invalid_readings(reading, expected):
    assert sensor_to_speed(reading) == pytest.approx(expected)


def test_tuning_and_direction():
    assert sensor_to_speed(13, max_speed=0.0, min_speed=0.0) == 0.0
    assert sensor_to_speed(13, max_speed=0.75) == 0.75
    commands = [sensor_to_speed(value) for value in range(13, 501)]
    assert all(a >= b for a, b in zip(commands, commands[1:]))
    assert all(0.1 <= command <= 1.0 for command in commands)
    assert speed_to_pulse_us(0.5, 1500.0, 400.0, 1) == 1700.0
    assert speed_to_pulse_us(0.5, 1495.0, 400.0, -1) == 1295.0
    for invalid in [float('nan'), float('inf'), -2.0, 2.0]:
        assert speed_to_pulse_us(invalid, 1495.0, 400.0, 1) == 1495.0


class FakeHat:
    def __init__(self):
        self.history = []
        self.frequency = None
        self.restarted = False

    def restart(self):
        self.restarted = True

    def set_pwm_frequency(self, frequency):
        self.frequency = frequency
        return True

    def set_duty_cycle(self, channel, duty_percent):
        self.history.append((channel, duty_percent))


def test_ros_sensor_to_servo_and_both_timeouts():
    # Dedicated DDS domain and namespace keep test messages off robot topics.
    context = Context()
    rclpy.init(context=context, domain_id=197)
    executor = SingleThreadedExecutor(context=context)
    nodes = []
    hat = FakeHat()
    try:
        common = {'context': context, 'namespace': f'/servo_test_{os.getpid()}'}
        controller = SensorsToServoCommand(
            **common, parameter_overrides=[Parameter('sensor_timeout_s', value=0.2)])
        nodes.append(controller)
        servo = ContinuousServoExecutor(
            driver=hat, **common,
            parameter_overrides=[Parameter('command_timeout_s', value=0.3)])
        nodes.append(servo)
        probe = Node('probe', **common)
        nodes.append(probe)
        sensor_pub = probe.create_publisher(Int32, 'sensors_A0', 1)
        command_pub = probe.create_publisher(Float32, 'servo_speed_command_0', 1)
        received = []
        probe.create_subscription(
            Float32, 'servo_speed_command_0', lambda msg: received.append(msg.data), 1)
        for node in nodes:
            executor.add_node(node)

        def until(predicate, publish=None):
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                if publish is not None:
                    publish()
                executor.spin_once(timeout_sec=0.02)
                if predicate():
                    return
            pytest.fail('ROS pipeline did not reach the expected state within 4 seconds')

        def duty_is(expected):
            return hat.history[-1] == pytest.approx((0, expected), abs=1e-5)

        def reading_reaches(reading, expected_speed, expected_duty):
            received.clear()
            previous_writes = len(hat.history)
            until(lambda: len(hat.history) > previous_writes
                  and duty_is(expected_duty)
                  and received and received[-1] == pytest.approx(expected_speed),
                  lambda: sensor_pub.publish(Int32(data=reading)))

        assert hat.restarted and hat.frequency == 50
        assert duty_is(7.5)  # Neutral at startup.
        until(lambda: sensor_pub.get_subscription_count() == 1
              and command_pub.get_subscription_count() == 2)
        # The controller begins spinning at low speed before the first reading.
        until(lambda: duty_is(7.7) and received and received[-1] == pytest.approx(0.1))
        reading_reaches(500, 0.1, 7.7)
        reading_reaches(300, 0.1, 7.7)
        reading_reaches(100, 0.7271777003484321, 8.954355400696864)
        reading_reaches(13, 1.0, 9.5)
        reading_reaches(0, 0.1, 7.7)  # Invalid input falls back to low drive.
        reading_reaches(13, 1.0, 9.5)
        # Missing sensor messages return to low drive, without reversing/stopping.
        until(lambda: duty_is(7.7) and received[-1] == pytest.approx(0.1))

        # Remove the controller, then drive through the real command subscription.
        executor.remove_node(controller)
        controller.destroy_node()
        nodes.remove(controller)
        until(lambda: duty_is(8.5), lambda: command_pub.publish(Float32(data=0.5)))
        until(lambda: duty_is(7.5))  # Executor's own command watchdog.
        until(lambda: duty_is(8.5), lambda: command_pub.publish(Float32(data=0.5)))
        until(lambda: duty_is(7.5), lambda: command_pub.publish(Float32(data=float('nan'))))
        until(lambda: duty_is(8.5), lambda: command_pub.publish(Float32(data=0.5)))
        servo.stop()
        assert duty_is(7.5)
    finally:
        executor.shutdown()
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.try_shutdown(context=context)
