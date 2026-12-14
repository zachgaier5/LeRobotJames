"""Hand-teach record / playback with a fake arm (no USB)."""
from pathlib import Path

import pytest

from xarmrob import pick, teach, throw


@pytest.fixture
def cal():
    return throw.load_calibration(Path(__file__).parents[1] / 'config' / 'robot_xarm_info.yaml')


class HandArm:
    """Servos hold what they were sent; limp ones can be moved by 'hand' (place)."""

    def __init__(self, cal, mute=(3, 1)):
        self.cal, self.mute = cal, set(mute)
        self.ids = cal['bus_servo_IDs_base_to_tip']
        self.pos = dict(zip(self.ids, throw.angles_to_commands(pick.HOME, cal)))
        self.limp, self.calls = set(), []

    def setPosition(self, servos, duration=1000, wait=False):
        self.calls.append((servos, duration))
        for sid, c in servos:
            self.pos[sid] = c
            self.limp.discard(sid)

    def servoOff(self, servos):
        self.limp |= set(servos)

    def getPosition(self, sid, degrees=False):
        return None if sid in self.mute else self.pos[sid]

    def place(self, angles):
        """User moves the limp joints by hand."""
        cmds = throw.angles_to_commands(angles, self.cal)
        for i, sid in enumerate(self.ids[:6]):
            if sid in self.limp:
                self.pos[sid] = cmds[i]

    def pose(self):
        return pick.commands_to_angles([self.pos[s] for s in self.ids], self.cal)


A = [0.3, -1.2, 2.2, 0.0, 0.0, 0.0, 0.0]
B = [0.3, -0.9, 2.5, 0.0, 0.0, 0.0, 0.0]


def teacher(cal, arm):
    return teach.Teacher(arm, cal, slow=1.0, sleep=lambda s: None)


def test_free_keeps_wrist_and_gripper_stiff(cal):
    arm = HandArm(cal)
    t = teacher(cal, arm)
    assert t.free() == ['wrist']
    assert 3 not in arm.limp and 1 not in arm.limp
    assert arm.limp == {6, 5, 4, 7, 2}


def test_record_while_limp_and_play_back(cal, tmp_path):
    arm = HandArm(cal)
    t = teacher(cal, arm)
    t.free()
    arm.place(A)
    t.record('t1')
    t.gripper(0.9)
    arm.place(B)
    t.record('t2')
    assert list(t.poses) == ['t1', 't2']
    assert t.poses['t1'][1] == pytest.approx(-1.2, abs=0.005)
    assert t.poses['t1'][6] == 0.0 and t.poses['t2'][6] == 0.9
    assert arm.limp                                   # recording does not lock

    f = tmp_path / 'p.yaml'
    t.save(f)
    t2 = teacher(cal, arm)
    t2.poses = teach.load_poses(f)
    t2.home()
    t2.play()
    assert arm.pose()[:6] == pytest.approx(B[:6], abs=0.01)   # 2 roundings of 0.004 rad
    assert arm.pose()[6] == pytest.approx(0.9, abs=0.005)


def test_arm_moves_before_gripper_closes(cal):
    arm = HandArm(cal)
    t = teacher(cal, arm)
    t.poses = {'t1': A[:6] + [0.0], 't2': B[:6] + [0.9]}
    t.play()
    grip_id = cal['bus_servo_IDs_base_to_tip'][6]
    last_two = arm.calls[-2:]
    assert all(sid != grip_id for sid, _ in last_two[0][0])   # arm move
    assert last_two[1][0] == [[grip_id, throw.angles_to_commands(B[:6] + [0.9], cal)[6]]]


def test_wrist_moves_alone_while_limp(cal):
    arm = HandArm(cal)
    t = teacher(cal, arm)
    t.free()
    t.wrist(-0.17)
    assert arm.calls[-1][0][0][0] == 3 and len(arm.calls[-1][0]) == 1
    assert 6 in arm.limp                                       # base still limp


def test_lock_holds_hand_pose(cal):
    arm = HandArm(cal)
    t = teacher(cal, arm)
    t.free()
    arm.place(A)
    t.lock()
    assert not arm.limp - {1, 3} and t.freed == []
    assert arm.pose()[:3] == pytest.approx(A[:3], abs=0.005)


def test_playback_speed_from_real_position_when_limp(cal):
    arm = HandArm(cal)
    t = teacher(cal, arm)
    t.poses = {'t1': A}
    t.free()
    arm.place(A)            # arm already at t1 by hand: short move, not a 1+ rad sprint
    t.go('t1')
    assert arm.calls[-1][1] == teach.MIN_MOVE_MS


def test_move_duration_scales_with_slow():
    a, b = [0.0] * 7, [0.0, 1.2, 0, 0, 0, 0, 0]
    assert teach.move_ms(a, b, 1.0) == 2000 and teach.move_ms(a, b, 2.0) == 4000


def test_rerecording_keeps_order_and_unknown_label_refused(cal):
    t = teacher(cal, HandArm(cal))
    t.record('t1')
    t.record('t2')
    t.record('t1')
    assert list(t.poses) == ['t1', 't2']
    with pytest.raises(ValueError):
        t.play(['t9'])


def test_gripper_little_by_little(cal):
    arm = HandArm(cal)
    t = teacher(cal, arm)
    t.free()
    t.grip_step(0.1)
    t.grip_step(0.1)
    assert t.angles[6] == pytest.approx(0.2)
    assert 6 in arm.limp                       # arm stays limp while squeezing
    t.grip_step(-0.5)
    assert t.angles[6] == 0.0                  # stops at fully open
    t.gripper(1.5)
    t.grip_step(0.2)
    assert t.angles[6] == pytest.approx(1.57)  # stops at fully closed


def test_rest_pose_set_by_hand_saved_and_used(cal, tmp_path, monkeypatch):
    arm = HandArm(cal)
    monkeypatch.setattr(teach, 'read_position', lambda a, sid: a.getPosition(sid))
    t = teach.Teacher(arm, cal, sleep=lambda s: None)
    t.free()
    folded = [0.3, -2.0, 2.2, 0.0, 0.0, 0.0, 0.0]
    arm.place(folded)
    rest = t.set_rest()
    assert rest[:4] == pytest.approx(folded[:4], abs=0.02)

    f = tmp_path / 'rest_pose.yaml'
    throw.save_rest(rest, f)
    assert throw.load_rest(f) == pytest.approx(rest)
    assert throw.load_rest(tmp_path / 'missing.yaml') == throw.DEFAULT_HOME

    t.lock()
    t.move_to(throw.DEFAULT_HOME)
    t.home()                                    # h goes to the new resting pose
    assert arm.pose()[:6] == pytest.approx(rest[:6], abs=0.02)


def test_pose_just_past_shoulder_limit_snaps_to_limit(cal, monkeypatch):
    arm = HandArm(cal)
    monkeypatch.setattr(teach, 'read_position', lambda a, sid: a.getPosition(sid))
    t = teach.Teacher(arm, cal, sleep=lambda s: None)
    t.free()
    arm.pos[arm.ids[1]] = 120            # shoulder against its stop: reads ~0.02 rad
    assert t.set_rest()[1] == 0.0        # max shoulder angle
    arm.pos[arm.ids[1]] = 60             # far past the limit: still refused
    with pytest.raises(ValueError):
        t.set_rest()
