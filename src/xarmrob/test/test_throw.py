"""Check the throw poses against the arm's real calibration, with a fake arm (no USB)."""
from pathlib import Path

import pytest

from xarmrob import throw


@pytest.fixture
def cal():
    return throw.load_calibration(Path(__file__).parents[1] / 'config' / 'robot_xarm_info.yaml')


class FakeArm:
    def __init__(self):
        self.calls = []

    def setPosition(self, servos, duration=1000, wait=False):
        self.calls.append((servos, duration))


def test_reference_angles_give_reference_commands(cal):
    cmds = throw.angles_to_commands(cal['reference_angles_0_to_6'], cal)
    assert cmds == cal['reference_commands_0_to_6']


@pytest.mark.parametrize('pose', [throw.HOME, throw.COCKED, throw.RELEASE])
def test_poses_inside_angle_and_command_limits(cal, pose):
    throw.angles_to_commands(pose, cal)  # raises if outside


def test_out_of_range_pose_is_refused(cal):
    bad = list(throw.COCKED)
    bad[2] = 0.0  # elbow command would be 125 < 140 minimum
    with pytest.raises(ValueError):
        throw.angles_to_commands(bad, cal)


def test_throw_sequence(cal):
    arm = FakeArm()
    t = throw.Thrower(arm, cal, sleep=lambda s: None)
    t.cock()
    used = t.throw(350)
    assert used == 350
    (cocked, d0), (release, d1), (back, d2) = arm.calls
    assert d0 == throw.SLOW_MS and d1 == 350 and d2 == throw.SLOW_MS
    assert release == [[sid, c] for sid, c in zip(cal['bus_servo_IDs_base_to_tip'],
                                                   throw.angles_to_commands(throw.RELEASE, cal))]
    assert back == cocked  # ready for the next ball


def test_throw_speed_has_a_floor(cal):
    t = throw.Thrower(FakeArm(), cal, sleep=lambda s: None)
    assert t.throw(10) == throw.MIN_THROW_MS


def test_swing_goes_forward(cal):
    # Release must lean the arm forward of the cocked pose (shoulder less negative).
    assert throw.RELEASE[1] > throw.COCKED[1]
