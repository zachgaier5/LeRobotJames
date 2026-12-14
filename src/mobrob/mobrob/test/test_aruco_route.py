"""Exercise the navigation-only route with synthetic camera and encoder data."""

import math

import pytest

from mobrob.aruco_follower import DEFAULTS, wrap_angle
from mobrob.aruco_route import ArucoRoute, RouteLayout


# Test geometry. Origin of odometry is the initial axle position. The camera
# starts 20 cm from tag 4 at 15 degrees left, and tag 5 is 115 cm straight ahead.
TAG4 = (0.19 + 0.20 * math.cos(math.radians(15)), 0.20 * math.sin(math.radians(15)))
TAG5 = (0.19 + 1.15, 0.0)
LAYOUT = RouteLayout(reverse_distance=0.15, tag5_stop_distance=0.05)


def simulate(layout=LAYOUT, show_tag5=True, lose_odom=False, drop_tag=TAG5, pick_tag=TAG4,
             tag5_height=0.0, startup_scan_degrees=0.0):
    controller = ArucoRoute(dict(DEFAULTS, cam_offset_fwd=0.19, stop_distance=0.03,
                                 startup_scan_degrees=startup_scan_degrees), layout)
    dt = 0.05
    seen = set()
    phases = []
    for tick in range(2600):
        now = tick * dt
        phase = controller.phase
        if not phases or phase != phases[-1]:
            phases.append(phase)
        if controller.wants_camera and (controller.target_id == 4 or show_tag5):
            tag = pick_tag if controller.target_id == 4 else drop_tag
            pose = controller.pose
            x, y, theta = pose.pose_at(now - DEFAULTS['camera_latency'])
            dx, dy = tag[0] - x, tag[1] - y
            c, s = math.cos(theta), math.sin(theta)
            forward = c * dx + s * dy - 0.19
            left = -s * dx + c * dy
            height = tag5_height if controller.target_id == 5 else 0.0
            if forward >= 0.12 and abs(left / forward) < 0.40 and height + 0.0305 < forward * 240 / 791:
                seen.add(controller.target_id)
                controller.tag_seen(-left, forward, now)
        have_odom = not (lose_odom and phase == 'reverse' and controller.Vc < 0.0)
        v, w = controller.step(dt, now, have_odom)
        if phase in ('pickup_pause', 'complete', 'aborted'):
            assert (v, w) == (0.0, 0.0)
        if phase == 'aborted':
            assert controller.step(dt, now + dt, True) == (0.0, 0.0)
            break
        if phase == 'reverse':
            assert v <= 0.0 and w == 0.0
            if controller.phase == 'dropoff':
                x0, y0, heading = controller.reverse_start
                reversed_distance = ((x0 - controller.pose.x) * math.cos(heading)
                                     + (y0 - controller.pose.y) * math.sin(heading))
                assert reversed_distance == pytest.approx(layout.reverse_distance, abs=0.006)
        if phase == 'dropoff' and not show_tag5:
            assert v == 0.0
        controller.pose.dead_reckon(v, w, dt, now + dt)
    return controller, phases, seen


def test_reverse_then_camera_approach_to_tag5():
    controller, phases, seen = simulate()
    assert phases == ['pickup', 'pickup_pause', 'reverse', 'dropoff', 'complete'], controller.mode
    assert seen == {4, 5}
    x, y, theta = controller.pose.x, controller.pose.y, controller.pose.theta
    lens = (x + 0.19 * math.cos(theta), y + 0.19 * math.sin(theta))
    assert math.dist(lens, TAG5) == pytest.approx(0.05, abs=0.01)
    assert abs(wrap_angle(theta)) < 0.10


def test_pickup_stop_holds_three_seconds_before_reversing():
    controller = ArucoRoute(dict(DEFAULTS, cam_offset_fwd=0.19, stop_distance=0.03), LAYOUT)
    controller.start_heading = 0.0
    controller.tag = (0.0, 0.0)
    controller.target = (-0.22, 0.0)
    controller.state = 'drive_final'
    controller.pose.set_from_odom(-0.22, 0.0, 0.0, 10.0)
    assert controller.step(0.05, 10.0, True) == (0.0, 0.0)
    assert controller.phase == 'pickup_pause'
    assert controller.step(0.05, 12.99, True) == (0.0, 0.0)
    assert controller.phase == 'pickup_pause'
    assert controller.step(0.05, 13.0, True) == (0.0, 0.0)
    assert controller.phase == 'reverse'
    v, w = controller.step(0.05, 13.05, True)
    assert v < 0.0 and w == 0.0
    assert controller.target_id == 4


@pytest.mark.parametrize('result', [True, False, None])
def test_base_waits_for_arm_before_reversing(result):
    controller = ArucoRoute(dict(DEFAULTS), LAYOUT, arm_pickup=True)
    controller.start_heading = 0.0
    controller.phase = 'pickup_pause'
    controller.pause_until = 3.0
    assert controller.step(0.05, 3.0, True) == (0.0, 0.0)
    assert controller.phase == 'arm_pickup'
    assert controller.step(0.05, 8.0, True) == (0.0, 0.0)

    if result is None:
        assert controller.step(0.05, 23.0, True) == (0.0, 0.0)
        controller.finish_arm_action(24.0, True, 'late reply')
    else:
        controller.finish_arm_action(8.0, result, 'xArm result')

    v, w = controller.step(0.05, 24.05 if result is None else 8.05, True)
    if result:
        assert controller.phase == 'reverse'
        assert v < 0.0 and w == 0.0
    else:
        assert controller.phase == 'aborted'
        assert (v, w) == (0.0, 0.0)


def test_tag5_arrival_holds_base_through_release():
    controller = ArucoRoute(dict(DEFAULTS), LAYOUT, arm_pickup=True)
    controller.start_heading = 0.0
    controller._begin_tag5(0.0)
    controller.tag = (0.05, 0.0)
    controller.target = (0.0, 0.0)
    controller.state = 'drive_final'
    assert controller.step(0.05, 1.0, True) == (0.0, 0.0)
    assert controller.phase == 'arm_release'
    assert controller.step(0.05, 2.0, True) == (0.0, 0.0)
    controller.finish_arm_action(2.0, True, 'Released')
    assert controller.phase == 'complete'
    assert controller.step(0.05, 3.0, True) == (0.0, 0.0)
    assert 'ball released' in controller.mode


def test_angled_pickup_and_higher_dropoff_tag():
    controller, phases, _ = simulate(
        pick_tag=(0.7198, 0.1848), drop_tag=(1.3461, -0.0348),
        tag5_height=0.091, startup_scan_degrees=45.0,
    )
    assert phases == ['pickup', 'pickup_pause', 'reverse', 'dropoff', 'complete'], controller.mode
    assert controller._camera_to_tag() == pytest.approx(LAYOUT.tag5_stop_distance, abs=0.01)
    assert controller.mode == 'ID 5 ARRIVED | holding position'
    controller.tag_seen(0.0, 1.0, 150.0)
    assert controller.step(0.05, 150.0, True) == (0.0, 0.0)
    assert controller.phase == 'complete'


def test_clear_tag5_sighting_starts_direct_approach():
    controller = ArucoRoute(dict(DEFAULTS, cam_offset_fwd=0.19, stop_distance=0.03), LAYOUT)
    controller.start_heading = 0.0
    controller.pose.set_from_odom(-0.37, 0.0, -math.pi / 2, 0.0)
    controller._begin_tag5(0.0)
    for i in range(5):
        controller.tag_seen(0.0, 0.75, 1.0 + 0.05 * i)
    assert controller.step(0.05, 1.3, True) == (0.0, 0.0)
    assert controller.phase == 'dropoff'
    assert controller.state == 'turn'
    assert controller.next_after_turn == 'drive_final'


def test_no_tag5_sweeps_in_place_after_reversing():
    controller, phases, seen = simulate(show_tag5=False)
    assert phases == ['pickup', 'pickup_pause', 'reverse', 'dropoff'], controller.mode
    assert seen == {4}
    assert controller.tag5_scan_travel == pytest.approx(math.tau, abs=0.04)
    assert controller.state == 'measure'
    assert controller.startup_scan_angle == 0.0
    assert (controller.Vc, controller.omega) == (0.0, 0.0)


def test_tag5_sighting_interrupts_the_full_circle_before_approach():
    controller = ArucoRoute(dict(DEFAULTS), LAYOUT)
    controller.start_heading = 0.0
    controller._begin_tag5(0.0)
    controller.step(0.05, 3.0, True)
    assert controller.step(0.05, 3.05, True)[1] < 0.0

    controller.tag_seen(0.0, 0.45, 3.08)
    assert controller.step(0.05, 3.10, True) == (0.0, 0.0)
    assert controller.state == 'measure'
    assert controller.tag is None


def test_encoder_loss_latches_a_stop_while_reversing():
    controller, phases, _ = simulate(lose_odom=True)
    assert phases == ['pickup', 'pickup_pause', 'reverse', 'aborted']
    assert 'encoder odometry' in controller.fault
