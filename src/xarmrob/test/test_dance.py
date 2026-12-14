"""Check the complete dance against the arm's actual calibration."""

import math
from pathlib import Path

import pytest

from xarmrob.dance import dance_pose

import yaml


@pytest.fixture
def calibration():
    """Load the same configuration used by the launch file."""
    path = Path(__file__).parents[1] / 'config' / 'robot_xarm_info.yaml'
    return yaml.safe_load(path.read_text())['/**']['ros__parameters']


def test_dance_starts_and_ends_at_home(calibration):
    """Bound the routine to ten seconds and leave the gripper unchanged."""
    home = calibration['joint_startup_angs_base_to_tip']
    for elapsed in (-1.0, 0.0, 10.0, 11.0):
        assert dance_pose(elapsed, home) == home
    poses = [dance_pose(index / 100, home) for index in range(1001)]
    assert all(pose[6] == home[6] for pose in poses)
    assert all(max(abs(pose[joint] - home[joint]) for pose in poses) > 0.05
               for joint in range(6))


def test_entire_dance_respects_joint_and_servo_limits(calibration):
    """Reject any trajectory that would be clipped by command_xarm."""
    home = calibration['joint_startup_angs_base_to_tip']
    for sample in range(1001):
        pose = dance_pose(sample / 100, home)
        for joint, angle in enumerate(pose):
            assert math.isfinite(angle)
            assert calibration['angle_mins_0_to_6'][joint] <= angle
            assert angle <= calibration['angle_maxs_0_to_6'][joint]
            command = int(
                (angle - calibration['reference_angles_0_to_6'][joint])
                * calibration['calibration_gains_rad_to_cmd_0_to_6'][joint]
                * calibration['calibration_signs_rad_to_cmd_0_to_6'][joint]
                + calibration['reference_commands_0_to_6'][joint])
            assert calibration['command_mins_0_to_6'][joint] <= command
            assert command <= calibration['command_maxs_0_to_6'][joint]


def test_dance_has_no_abrupt_jumps(calibration):
    """Keep adjacent 20 Hz commands below 0.08 radians per joint."""
    home = calibration['joint_startup_angs_base_to_tip']
    previous = dance_pose(0.0, home)
    for sample in range(1, 201):
        pose = dance_pose(sample / 20, home)
        assert max(abs(a - b) for a, b in zip(pose, previous)) < 0.08
        previous = pose
