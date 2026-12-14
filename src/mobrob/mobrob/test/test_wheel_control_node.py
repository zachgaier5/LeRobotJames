"""Build the real WheelControlNode with fake motor driver/encoders and trip the runaway cut-off.

No hardware is touched (qwiic_scmd, qwiic_dual_encoder_reader and gpiozero are replaced by
fakes) and the node runs on its own ROS domain, so it can't hear a real car's topics.
Run:  python3 -m pytest test/test_wheel_control_node.py
"""
import os
import sys
import types

os.environ['ROS_DOMAIN_ID'] = '87'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import pytest  # noqa: E402


class FakeMotors:
    def __init__(self):
        self.drive = {0: 0, 1: 0}

    def begin(self):
        pass

    def enable(self):
        pass

    def disable(self):
        pass

    def set_drive(self, motor, direction, cmd):
        self.drive[motor] = cmd


class FakeEncoder:
    def __init__(self, *args, **kwargs):
        self.steps = 0


sys.modules['qwiic_scmd'] = types.SimpleNamespace(QwiicScmd=FakeMotors)
sys.modules['qwiic_dual_encoder_reader'] = types.SimpleNamespace(QwiicDualEncoderReader=None)
sys.modules['gpiozero'] = types.SimpleNamespace(RotaryEncoder=FakeEncoder)

import rclpy  # noqa: E402
from mobrob_interfaces.msg import ME439WheelSpeeds  # noqa: E402

from mobrob import wheel_control  # noqa: E402


@pytest.fixture
def node():
    rclpy.init()
    n = wheel_control.WheelControlNode()
    n.destroy_timer(n.timer)  # drive update_all() by hand
    yield n
    n.destroy_node()
    rclpy.shutdown()


def step(n, seconds, dt=0.01):
    for _ in range(round(seconds / dt)):
        n.t_previous = n.t_previous - rclpy.duration.Duration(nanoseconds=int(dt * 1e9))
        n.update_all()


def test_node_starts_and_holds_still(node):
    step(node, 0.5)
    assert node.runaway is None
    assert node.myMotors.drive == {0: 0, 1: 0}


def test_wheel_spinning_backwards_against_command_trips_and_latches(node):
    node.set_wheel_speed_targets(ME439WheelSpeeds(v0=0.08, v1=0.08))
    # Left wheel runs backwards ~0.15 m/s (encoder counts falling) no matter the command.
    counts_per_meter = (node.counts_per_encoder_revolution * node.gear_ratio
                        / (2 * 3.141592653589793 * node.wheel_radius))
    for _ in range(50):
        node.e0.steps -= round(0.15 * 0.01 * counts_per_meter / 4)
        step(node, 0.01)
    assert node.runaway and node.runaway.startswith('left wheel wrong way')
    assert node.myMotors.drive == {0: 0, 1: 0}
    # New commands are ignored while latched.
    node.set_wheel_speed_targets(ME439WheelSpeeds(v0=0.1, v1=0.1))
    step(node, 0.2)
    assert node.myMotors.drive == {0: 0, 1: 0}


def test_target_zero_means_zero_power(node):
    # Wind the integral up with a target the (stuck) encoder never reaches, then ask for 0.
    node.set_wheel_speed_targets(ME439WheelSpeeds(v0=0.1, v1=0.1))
    step(node, 0.5)
    assert node.myMotors.drive[1] != 0
    node.set_wheel_speed_targets(ME439WheelSpeeds(v0=0.0, v1=0.0))
    step(node, 0.05)
    assert node.myMotors.drive == {0: 0, 1: 0}


def test_dead_encoder_trips_no_motion(node):
    node.set_wheel_speed_targets(ME439WheelSpeeds(v0=0.1, v1=0.1))
    step(node, 1.5)  # encoders never move
    assert node.runaway and 'no motion' in node.runaway
    assert node.myMotors.drive == {0: 0, 1: 0}


def test_expired_command_cuts_power_and_cannot_restart_motion(node, monkeypatch):
    now = 10.0
    monkeypatch.setattr(wheel_control, 'time', types.SimpleNamespace(monotonic=lambda: now))
    node.wheel_command_timeout = 0.25
    node.set_wheel_speed_targets(ME439WheelSpeeds(v0=0.06, v1=0.06))
    step(node, 0.02)
    assert any(node.myMotors.drive.values())
    now += 0.26
    node.set_wheel_speed_targets(ME439WheelSpeeds(v0=0.06, v1=0.06))
    step(node, 0.02)
    assert node.wheel_command_expired
    assert node.myMotors.drive == {0: 0, 1: 0}


def test_runtime_io_failure_still_attempts_motor_shutdown(monkeypatch, capsys):
    calls = []

    def set_drive(motor, direction, command):
        calls.append((motor, direction, command))
        if motor == 0:
            raise OSError('left write failed')

    def failed_spin(node):
        raise OSError('motor bus disconnected while driving')

    motors = types.SimpleNamespace(set_drive=set_drive, disable=lambda: calls.append('disabled'))
    node = types.SimpleNamespace(myMotors=motors, destroy_node=lambda: calls.append('destroyed'))
    monkeypatch.setattr(wheel_control, 'WheelControlNode', lambda: node)
    monkeypatch.setattr(rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(rclpy, 'spin', failed_spin)
    monkeypatch.setattr(rclpy, 'try_shutdown', lambda: None)

    with pytest.raises(OSError, match='motor bus disconnected while driving'):
        wheel_control.main()

    assert calls == [(0, 0, 0), (1, 0, 0), 'disabled', 'destroyed']
    assert 'left write failed' in capsys.readouterr().err
