"""RunawayGuard (wheel_control's runaway cut-off). Run: python3 -m pytest test/test_runaway_guard.py"""
from mobrob.runaway_guard import RunawayGuard

DT = 0.01


def run(guard, target, measured, command, seconds):
    reason = None
    for _ in range(round(seconds / DT)):
        reason = guard.update(target, measured, command, DT) or reason
    return reason


def test_normal_driving_never_trips():
    g = RunawayGuard()
    assert run(g, 0.10, 0.10, 0.4, 5.0) is None      # cruising forward
    assert run(g, -0.05, -0.05, -0.3, 5.0) is None   # backing up
    assert run(g, 0.0, 0.0, 0.0, 5.0) is None        # parked
    assert run(g, 0.15, 0.25, 0.5, 5.0) is None      # fast but below overspeed


def test_brief_glitches_do_not_trip():
    g = RunawayGuard()
    for _ in range(20):  # 0.2 s spikes, separated by normal readings
        assert run(g, 0.10, 0.9, 0.4, 0.2) is None
        assert run(g, 0.10, -0.2, 0.4, 0.2) is None
        assert run(g, 0.10, 0.10, 0.4, 0.1) is None


def test_overspeed_trips_and_latches():
    g = RunawayGuard()
    assert 'overspeed' in run(g, 0.10, 0.44, 1.0, 0.4)
    assert g.update(0.0, 0.0, 0.0, DT) is not None   # stays tripped


def test_backwards_runaway_while_commanded_forward_trips():
    # 2026-12-10: car went backwards ~44 cm/s while the follower asked for forward/stop.
    assert 'wrong way' in run(RunawayGuard(), 0.08, -0.15, 0.5, 0.4)


def test_moving_while_told_to_stop_trips():
    assert 'not idle' in run(RunawayGuard(), 0.0, -0.2, -0.6, 0.4)


def test_coasting_to_a_stop_does_not_trip():
    g = RunawayGuard()
    v = 0.15
    for _ in range(100):  # target 0, wheel decelerates over ~0.15 s
        assert g.update(0.0, v, 0.0, DT) is None
        v = max(0.0, v - 0.01)


def test_pinned_motor_command_trips_after_saturation_time():
    g = RunawayGuard()
    assert run(g, 0.10, 0.0, 1.0, 0.9) is None       # encoders see nothing, command pinned
    assert 'saturated' in run(g, 0.10, 0.0, 1.0, 0.2)


def test_dead_encoder_with_motor_powered_trips():
    # 2026-12-10: right encoder stuck at 0 while its command wavered 0.73-1.0.
    g = RunawayGuard()
    reason = None
    for i in range(150):
        reason = g.update(0.1, 0.0, 0.73 + 0.27 * (i % 3) / 2, DT) or reason
    assert reason and 'no motion' in reason


def test_starting_from_rest_does_not_trip_no_motion():
    g = RunawayGuard()
    for i in range(300):  # command ramps up, wheel starts moving after 0.3 s
        v = 0.0 if i < 30 else 0.10
        assert g.update(0.10, v, min(0.6, i * 0.02), DT) is None
