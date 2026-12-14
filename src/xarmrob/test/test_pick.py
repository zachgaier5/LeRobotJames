"""Pick kinematics and sequence against the real arm calibration, with a fake arm (no USB)."""
from pathlib import Path

import numpy as np
import pytest

from xarmrob import pick, throw
from xarmrob.route_pickup import CARRY, GRASP, TaughtPickup


@pytest.fixture
def cal():
    return throw.load_calibration(Path(__file__).parents[1] / 'config' / 'robot_xarm_info.yaml')


class FakeArm:
    def __init__(self):
        self.calls = []

    def setPosition(self, servos, duration=1000, wait=False):
        self.calls.append((servos, duration))


def test_taught_pickup_approaches_open_grips_carries_and_releases(cal):
    arm = FakeArm()
    pickup = TaughtPickup(arm, cal)
    pickup.home()
    pickup.pick_and_lift()
    pickup.release()
    ids = (6, 5, 4, 7, 3, 2, 1)
    approach = (*GRASP[:6], 90)
    assert arm.calls == [
        ([[6, 500], [5, 500], [4, 500], [7, 500], [3, 500], [2, 500], [1, 90]], 2000),
        ([list(pair) for pair in zip(ids, approach)], 2500),
        ([[1, GRASP[6]]], 1000),
        ([list(pair) for pair in zip(ids, CARRY)], 2500),
        ([[1, 90]], 1000),
    ]


def test_route_dance_reuses_arm_and_keeps_gripper_open(cal):
    arm = FakeArm()
    pickup = TaughtPickup(arm, cal)
    pickup.release()
    pickup.dance(lambda: True)
    assert arm.calls[0] == ([[1, 90]], 1000)
    assert len(arm.calls) == 102  # release, return to startup, and 100 dance frames
    assert all(duration == 70 for _, duration in arm.calls[2:])
    assert all(servos[-1] == [1, 90] for servos, _ in arm.calls)
    assert arm.calls[-1][0] == arm.calls[1][0]
    assert any(servos != arm.calls[-1][0] for servos, _ in arm.calls[2:-1])


@pytest.mark.parametrize('xyz,pitch,grip', [((0.18, 0, 0.15), 45, 0.0), ((0.2, 0, 0.05), 45, 0.9),
                                            ((0.25, 0.03, 0.0), 30, 0.5), ((0.15, -0.02, 0), 90, 0)])
def test_ik_fk_round_trip(cal, xyz, pitch, grip):
    geo = pick.Geometry(cal)
    ang = pick.ik(xyz, pitch, grip, geo)
    assert pick.reachable(ang, cal)
    assert np.allclose(pick.fk(ang, geo), xyz, atol=1e-6)
    assert ang[1] + ang[2] + ang[4] == pytest.approx(np.radians(pitch))  # gripper pitch


def test_out_of_reach_is_none(cal):
    assert pick.ik((0.60, 0, 0), 45, 0, pick.Geometry(cal)) is None


def test_ready_and_default_target_reachable(cal):
    p = pick.Picker(FakeArm(), cal, sleep=lambda s: None)
    p.ready()
    p.check_pick()


def test_pick_sequence_ends_closed_and_lifted(cal):
    arm = FakeArm()
    p = pick.Picker(arm, cal, sleep=lambda s: None)
    p.ready()
    seen = []
    send = p.send
    p.send = lambda ang, ms: (seen.append(list(ang)), send(ang, ms))
    p.pick()
    geo = p.geo
    ball = np.array([p.target['x'], p.target['y'], p.target['z']])
    closed = p.target['grip_closed']
    tips = [pick.fk(a, geo) for a in seen]
    # gripper open when it reaches the ball, then closes there, then rises, then goes home
    i_ball = next(i for i, t in enumerate(tips) if np.allclose(t, ball, atol=1e-6))
    assert seen[i_ball][6] == 0.0
    i_close = next(i for i, a in enumerate(seen) if a[6] == closed)
    assert i_close > i_ball
    assert all(a[6] == closed for a in seen[i_close:])
    lifted = max(t[2] for t in tips[i_close:-1])
    assert lifted == pytest.approx(ball[2] + p.target['lift'], abs=0.01)
    assert seen[-1][:6] == pick.HOME[:6]


def test_straight_line_approach(cal):
    p = pick.Picker(FakeArm(), cal, sleep=lambda s: None)
    p.move_to((0.15, 0, 0.08), 45)
    seen = []
    send = p.send
    p.send = lambda ang, ms: (seen.append(list(ang)), send(ang, ms))
    p.line_to((0.22, 0, 0.05), 1000)
    for a in seen:  # every intermediate point lies on the segment
        t = pick.fk(a, p.geo)
        assert abs((t[2] - 0.08) - (t[0] - 0.15) * (-0.03 / 0.07)) < 1e-6


def test_unreachable_pick_moves_nothing(cal):
    arm = FakeArm()
    p = pick.Picker(arm, cal, target={'x': 0.5}, sleep=lambda s: None)
    with pytest.raises(ValueError):
        p.pick()
    assert arm.calls == []


def test_save_round_trip(cal, tmp_path):
    p = pick.Picker(FakeArm(), cal, sleep=lambda s: None)
    p.move_to((0.21, 0.01, 0.04), 50)
    f = tmp_path / 't.yaml'
    p.save(f)
    t = pick.load_target(f)
    assert t['x'] == pytest.approx(0.21) and t['pitch'] == 50


class FakeTags:
    def __init__(self, xy=None):
        self.xy = xy

    def latest(self):
        return self.xy


def taught_picker(cal, tags, tmp_path):
    p = pick.Picker(FakeArm(), cal, sleep=lambda s: None, tag_source=tags)
    p.move_to((0.21, 0.0, 0.04), 45)
    p.save(tmp_path / 't.yaml')
    return p


def test_save_records_tag(cal, tmp_path):
    p = taught_picker(cal, FakeTags((0.23, 0.01)), tmp_path)
    t = pick.load_target(tmp_path / 't.yaml')
    assert (t['tag_x'], t['tag_y']) == (0.23, 0.01)
    assert p.target['tag_x'] == 0.23


def test_pick_follows_the_tag(cal, tmp_path):
    tags = FakeTags((0.23, 0.01))
    p = taught_picker(cal, tags, tmp_path)
    tags.xy = (0.245, -0.005)     # car stopped 1.5 cm short and 1.5 cm too far left
    assert np.allclose(p.ball(), [0.225, -0.015, 0.04])
    seen = []
    send = p.send
    p.send = lambda ang, ms: (seen.append(list(ang)), send(ang, ms))
    p.pick(use_tag=True)
    tips = [pick.fk(a, p.geo) for a in seen]
    assert any(np.allclose(t, [0.225, -0.015, 0.04], atol=1e-6) for t in tips)


def test_pick_refuses_without_tag(cal, tmp_path):
    tags = FakeTags((0.23, 0.01))
    p = taught_picker(cal, tags, tmp_path)
    tags.xy = None
    arm_calls = len(p.arm.calls)
    with pytest.raises(ValueError, match='no tag'):
        p.pick(use_tag=True)
    assert len(p.arm.calls) == arm_calls          # nothing moved
    p.pick(use_tag=False)                         # pick! still works


def test_pick_refuses_big_tag_jump(cal, tmp_path):
    tags = FakeTags((0.23, 0.01))
    p = taught_picker(cal, tags, tmp_path)
    tags.xy = (0.30, 0.01)
    with pytest.raises(ValueError, match='moved'):
        p.pick(use_tag=True)


def test_saved_without_tag_needs_pick_bang(cal, tmp_path):
    p = taught_picker(cal, FakeTags(None), tmp_path)
    assert 'tag_x' not in p.target
    with pytest.raises(ValueError, match='no tag reading'):
        p.pick(use_tag=True)


class HandArm(FakeArm):
    """Arm the user has moved by hand: getPosition reports `pose` (joint angles)."""

    def __init__(self, cal, pose):
        super().__init__()
        self.cal, self.off = cal, None
        self.pos = dict(zip(cal['bus_servo_IDs_base_to_tip'], throw.angles_to_commands(pose, cal)))

    def servoOff(self, servos=None):
        self.off = servos

    def getPosition(self, servo, degrees=False):
        return None if servo in getattr(self, 'mute', ()) else self.pos[servo]


def test_commands_to_angles_inverts(cal):
    pose = [0.1, -1.2, 2.0, 0.0, -0.3, 0.0, 0.4]
    back = pick.commands_to_angles(throw.angles_to_commands(pose, cal), cal)
    assert np.allclose(back, pose, atol=0.005)       # 1 servo count ~ 0.004 rad


def test_free_switches_off_all_arm_servos_but_not_gripper(cal):
    arm = HandArm(cal, pick.HOME)
    pick.Picker(arm, cal, sleep=lambda s: None).free()
    ids = cal['bus_servo_IDs_base_to_tip']
    assert sorted(arm.off) == sorted(ids[:6]) and ids[6] not in arm.off


def test_here_reads_hand_placed_pose(cal, tmp_path):
    geo = pick.Geometry(cal)
    placed = pick.ik((0.22, -0.02, 0.03), 50, 0.0, geo)   # where the user put the gripper
    arm = HandArm(cal, placed)
    p = pick.Picker(arm, cal, sleep=lambda s: None)
    p.free()
    assert p.here() is None
    assert np.allclose(p.xyz, [0.22, -0.02, 0.03], atol=0.003)   # servo resolution
    assert p.pitch == pytest.approx(50, abs=1)
    assert len(arm.calls) == 1                                    # holds there, once
    p.save(tmp_path / 't.yaml')
    assert pick.load_target(tmp_path / 't.yaml')['x'] == pytest.approx(0.22, abs=0.003)


def test_here_warns_about_twisted_forearm(cal):
    geo = pick.Geometry(cal)
    placed = pick.ik((0.22, 0.0, 0.03), 45, 0.0, geo)
    placed[3] = 0.4
    p = pick.Picker(HandArm(cal, placed), cal, sleep=lambda s: None)
    p.free()
    assert 'twisted' in p.here()


def test_here_without_free_refuses(cal):
    p = pick.Picker(HandArm(cal, pick.HOME), cal, sleep=lambda s: None)
    with pytest.raises(ValueError, match='free first'):
        p.here()


def test_servo_that_cannot_report_stays_stiff(cal):
    # Real arm 2026-12-10: wrist servo (ID 3) never answers position requests.
    geo = pick.Geometry(cal)
    p = pick.Picker(None, cal, sleep=lambda s: None)
    p.arm = FakeArm()
    p.ready()                                   # wrist commanded here
    placed = list(p.angles)
    placed[1] += 0.2                            # user moved the shoulder by hand
    arm = HandArm(cal, placed)
    arm.mute = {3}
    p.arm = arm
    assert p.free() == ['wrist']
    assert 3 not in arm.off
    p.here()
    expect = pick.fk(placed[:6] + [0.0], geo)
    assert np.allclose(p.xyz, expect, atol=0.004)
