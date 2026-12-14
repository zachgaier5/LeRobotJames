"""Verify closed paths, command transitions, and encoder-based integration."""

from types import SimpleNamespace

from mobrob.dead_reckoning import DeadReckoning
from mobrob.me439_mobile_robot_class_v01 import robot
from mobrob.set_desired_wheel_speeds_by_path_specs import (
    PATH_NAMES, SetDesiredWheelSpeedsByPathSpecsNode, plan_path)

import numpy as np

import pytest


@pytest.mark.parametrize('path_name', PATH_NAMES)
def test_planned_paths_return_to_origin(path_name):
    """Check every path closes in both position and heading."""
    width = 0.151
    stages = plan_path(robot(width, 0.235, 0.030), path_name)
    assert np.all(np.isfinite(stages))
    assert np.all(stages[:, 0] > 0)
    assert np.max(np.abs(stages[:, 1:])) < 0.15
    x = y = theta = 0.0
    # Exact constant-curvature integration, independent of the robot's integrator.
    for duration, left, right in stages:
        speed = (left + right) / 2
        omega = (right - left) / width
        final_theta = theta + omega * duration
        if abs(omega) < 1e-12:
            x -= np.sin(theta) * speed * duration
            y += np.cos(theta) * speed * duration
        else:
            x += speed / omega * (np.cos(final_theta) - np.cos(theta))
            y += speed / omega * (np.sin(final_theta) - np.sin(theta))
        theta = final_theta
    assert np.hypot(x, y) < 1e-12
    assert abs(np.arctan2(np.sin(theta), np.cos(theta))) < 1e-12
    assert np.all(stages[-1, 1:] == 0)


def test_unknown_path_rejected():
    """Reject misspelled paths instead of silently commanding another path."""
    with pytest.raises(ValueError, match='Unknown path'):
        plan_path(robot(0.151, 0.235, 0.030), 'unknown')


def test_commands_cover_first_stage_boundaries_delay_and_completion():
    """Check startup, republishing, transitions, and repeated terminal stops."""
    messages = []
    logs = []

    class Time:

        def __init__(self, seconds):
            self.nanoseconds = int(seconds * 1e9)

        def __sub__(self, other):
            return Time((self.nanoseconds - other.nanoseconds) * 1e-9)

    clock = SimpleNamespace(seconds=0.0)
    node = SimpleNamespace(
        initial_delay=1.0, tstart=Time(0), stage=-1, completed=False,
        stage_settings_array=np.array([[2.0, 0.1, 0.1], [3.0, -0.1, -0.1]]),
        msg_out=SimpleNamespace(v0=0.0, v1=0.0),
        pub_speeds=SimpleNamespace(publish=lambda msg: messages.append((msg.v0, msg.v1))),
        get_clock=lambda: SimpleNamespace(now=lambda: Time(clock.seconds)),
        get_logger=lambda: SimpleNamespace(info=logs.append),
    )
    node.stop = lambda: SetDesiredWheelSpeedsByPathSpecsNode.stop(node)
    for seconds in [0.0, 1.0, 1.1, 3.0, 4.0, 5.0]:
        clock.seconds = seconds
        SetDesiredWheelSpeedsByPathSpecsNode.timer_command_callback(node)
    assert messages == [(0, 0), (0.1, 0.1), (0.1, 0.1), (-0.1, -0.1), (0, 0), (0, 0)]
    assert node.completed
    assert sum('complete' in message for message in logs) == 1


def test_dead_reckoning_uses_incremental_encoder_distances():
    """Check distance increments and the project's heading convention."""
    node = SimpleNamespace(
        r_center_world_estimated=np.zeros(2), theta_estimated=0.0,
        d_left_previous=0.0, d_right_previous=0.0, wheel_width=0.151)
    for distance in [0.1, 0.3, 0.3]:
        DeadReckoning.dead_reckoning(node, SimpleNamespace(disp0=distance, disp1=distance))
    np.testing.assert_allclose(node.r_center_world_estimated, [0, 0.3], atol=1e-12)
    # Pivot in place: one wheel reverses, the other advances.
    half_turn_distance = node.wheel_width * np.pi / 4
    DeadReckoning.dead_reckoning(node, SimpleNamespace(
        disp0=0.3 - half_turn_distance, disp1=0.3 + half_turn_distance))
    np.testing.assert_allclose(node.r_center_world_estimated, [0, 0.3], atol=1e-12)
    assert node.theta_estimated == pytest.approx(np.pi / 2)
    # A straight segment now travels toward negative x (theta=0 is forward +y).
    DeadReckoning.dead_reckoning(node, SimpleNamespace(
        disp0=0.5 - half_turn_distance, disp1=0.5 + half_turn_distance))
    np.testing.assert_allclose(node.r_center_world_estimated, [-0.2, 0.3], atol=1e-12)
