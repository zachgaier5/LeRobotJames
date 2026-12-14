"""Check finite encoder moves, key decoding, and timeout stops."""

import math

import pytest

from teleop_key.step_controller import KeyDecoder, StepController


@pytest.mark.parametrize('key,direction', [('up', 1), ('w', 1), ('down', -1), ('s', -1)])
def test_each_translation_is_a_five_centimeter_step(key, direction):
    """Measure each step from its own cumulative encoder baseline."""
    control = StepController()
    control.update_encoders(2.0, 3.0, 0.0)
    assert control.request(key, 0.0)
    assert control.command(0.0) == (direction * 0.05, direction * 0.05)
    control.update_encoders(2.0 + direction * 0.03, 3.0 + direction * 0.03, 0.2)
    left, right = control.command(0.2)
    assert 0 < direction * left < 0.05
    assert left == right
    control.update_encoders(2.0 + direction * 0.05, 3.0 + direction * 0.05, 0.4)
    assert control.command(0.4) == (0.0, 0.0)
    assert control.stop_reason == 'step complete'
    assert control.request(key, 0.8)
    assert control.command(0.8) == (direction * 0.05, direction * 0.05)
    control.update_encoders(2.0 + direction * 0.10, 3.0 + direction * 0.10, 1.0)
    assert control.command(1.0) == (0.0, 0.0)


@pytest.mark.parametrize('key,direction', [('left', 1), ('a', 1), ('right', -1), ('d', -1)])
def test_turn_is_a_bounded_fifteen_degree_pivot(key, direction):
    """Check wheel signs and angular progress for both pivot directions."""
    control = StepController()
    control.update_encoders(0.0, 0.0, 0.0)
    assert control.request(key, 0.0)
    left, right = control.command(0.0)
    assert direction * left < 0 < direction * right
    distance = direction * control.turn_angle * control.wheel_width / 2
    control.update_encoders(-distance, distance, 0.1)
    assert control.command(0.1) == (0.0, 0.0)
    assert control.stop_reason == 'turn complete'


def test_encoder_data_is_required_and_stale_data_stops_motion():
    """Never start without feedback or continue after feedback disappears."""
    control = StepController()
    assert not control.request('w', 0.0)
    control.update_encoders(0, 0, 1.0)
    assert control.request('w', 1.0)
    assert control.command(1.6) == (0.0, 0.0)
    assert control.stop_reason == 'wheel encoder data timed out'
    assert not control.request('w', 2.0)


def test_timeout_stops_a_stalled_robot_even_with_live_encoders():
    """Fresh but stationary encoder messages cannot sustain a move forever."""
    control = StepController()
    control.update_encoders(0, 0, 0.0)
    assert control.request('w', 0.0)
    control.update_encoders(0, 0, 5.0)
    assert control.command(5.0) == (0.0, 0.0)
    assert control.stop_reason == 'movement timed out'


def test_new_direction_immediately_replaces_current_move():
    """A turn interrupts translation and reverse interrupts the turn."""
    control = StepController()
    control.update_encoders(0, 0, 0.0)
    assert control.request('w', 0.0)
    control.update_encoders(0.02, 0.02, 0.1)
    assert control.request('a', 0.1)
    left, right = control.command(0.1)
    assert left < 0 < right
    assert control.active[2] == (0.02, 0.02)
    assert control.request('s', 0.11)
    assert control.command(0.11) == (-0.05, -0.05)
    control.update_encoders(-0.03, -0.03, 0.2)
    assert control.command(0.2) == (0.0, 0.0)
    assert control.active is None


def test_repeating_the_same_key_renews_target_from_latest_position():
    """A repeated forward press targets five centimeters beyond the new baseline."""
    control = StepController()
    control.update_encoders(0, 0, 0.0)
    assert control.request('w', 0.0)
    control.update_encoders(0.02, 0.02, 0.1)
    assert control.request('w', 0.1)
    control.update_encoders(0.05, 0.05, 0.2)
    assert control.command(0.2)[0] > 0
    control.update_encoders(0.07, 0.07, 0.3)
    assert control.command(0.3) == (0.0, 0.0)


def test_a_new_step_can_start_immediately_after_a_stop():
    """No quiet interval delays the next movement press."""
    control = StepController()
    control.update_encoders(0, 0, 0.0)
    assert control.request('w', 0.0)
    assert not control.request(' ', 0.01)
    assert control.command(0.01) == (0.0, 0.0)
    assert control.request('s', 0.02)
    assert control.command(0.02) == (-0.05, -0.05)


def test_direction_change_with_stale_encoders_stops_the_current_move():
    """Reject a replacement based on stale feedback and clear the old target."""
    control = StepController()
    control.update_encoders(0, 0, 0.0)
    assert control.request('w', 0.0)
    assert not control.request('a', 0.6)
    assert control.active is None
    assert control.command(0.6) == (0.0, 0.0)


@pytest.mark.parametrize('key', [' ', 'x'])
def test_stop_key_clears_the_active_move(key):
    """Space and unrecognized keys immediately stop wheel commands."""
    control = StepController()
    control.update_encoders(0, 0, 0.0)
    assert control.request('w', 0.0)
    assert not control.request(key, 0.1)
    assert control.command(0.1) == (0.0, 0.0)


def test_invalid_encoder_reading_stops_motion():
    """Reject nonfinite cumulative distances."""
    control = StepController()
    control.update_encoders(0, 0, 0.0)
    assert control.request('w', 0.0)
    control.update_encoders(math.nan, 0, 0.1)
    assert control.command(0.1) == (0.0, 0.0)
    assert not control.request('w', 1.0)


def test_wheel_speed_cap_is_respected():
    """Bound targets even when users select higher linear or angular speeds."""
    control = StepController(linear_speed=1.0, angular_speed=10.0, max_wheel_speed=0.02)
    control.update_encoders(0, 0, 0.0)
    assert control.request('a', 0.0)
    left, right = control.command(0.0)
    assert abs(left) <= 0.02 and abs(right) <= 0.02
    assert left == -right


@pytest.mark.parametrize('setting,value', [
    ('step_distance', 0), ('turn_angle', -1), ('linear_speed', math.nan),
    ('wheel_width', math.inf), ('motion_timeout', 0),
])
def test_invalid_parameters_are_rejected(setting, value):
    """Do not accept parameters that cannot describe a bounded move."""
    with pytest.raises(ValueError, match='finite and positive'):
        StepController(**{setting: value})


def test_split_arrow_sequences_and_ordinary_keys():
    """Decode arrows across terminal reads without issuing stray stop keys."""
    decoder = KeyDecoder()
    assert decoder.feed(b'\x1b') == []
    assert decoder.feed(b'[') == []
    assert decoder.feed(b'Aw \x1b[B\x1b[C\x1bODq') == [
        'up', 'w', ' ', 'down', 'right', 'left', 'q']
