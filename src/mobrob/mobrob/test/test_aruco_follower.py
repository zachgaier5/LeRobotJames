"""Closed-loop simulation of aruco_follower's controller with a realistic ArUco camera model.

The camera (fx = 720 px at 640x480) only detects the tag while the whole 6.1 cm square is in
the image: below ~9 cm it no longer fits vertically. The follower only moves while it sees the
tag (no search spin, no blind approach), so it stops shortly after the tag drops out.
Run:  python3 -m pytest test/test_aruco_follower.py
"""
import math
import sys

import pytest

from mobrob.aruco_follower import DEFAULTS, FollowController, wrap_angle

FX, WIDTH_PX, HEIGHT_PX, TAG = 720.0, 640, 480, 0.061
CAM_AHEAD_OF_AXLE = 0.19  # aruco_follow.launch.py default


def tag_visible(x, z):
    """Whole tag inside the frame (detectMarkers needs all four corners)."""
    if z <= 0.0:
        return False
    half = TAG / 2
    u_lo, u_hi = WIDTH_PX / 2 + FX * (x - half) / z, WIDTH_PX / 2 + FX * (x + half) / z
    v_half = FX * half / z
    return u_lo > 1 and u_hi < WIDTH_PX - 1 and v_half < HEIGHT_PX / 2 - 1


def simulate(tag_fwd, tag_left, seconds=40.0, start_theta=0.0, latency=0.0, hide_after=None,
             **overrides):
    """Robot starts at the origin; the tag is covered from hide_after (s) on.
    Returns (lens-to-tag distance, controller)."""
    params = dict(DEFAULTS, cam_offset_fwd=CAM_AHEAD_OF_AXLE, camera_latency=latency, **overrides)
    c = FollowController(params)
    dt, frame_period = 0.05, 1 / 15
    t = next_frame = 0.0
    c.pose.set_from_odom(0.0, 0.0, start_theta, t)
    frames = []  # (time the image was taken, x, z)
    while t < seconds:
        if t >= next_frame:
            next_frame += frame_period
            dx, dy = tag_fwd - c.pose.x, tag_left - c.pose.y
            co, si = math.cos(c.pose.theta), math.sin(c.pose.theta)
            z = co * dx + si * dy - CAM_AHEAD_OF_AXLE
            x = -(-si * dx + co * dy)
            if tag_visible(x, z) and (hide_after is None or t < hide_after):
                frames.append((t, x, z))
        while frames and t - frames[0][0] >= latency:  # delivered camera_latency later
            _, x, z = frames.pop(0)
            c.tag_seen(x, z, t)
        v, w = c.step(dt, t)
        t += dt
        c.pose.dead_reckon(v, w, dt, t)  # perfect odometry
    dx, dy = tag_fwd - c.pose.x, tag_left - c.pose.y
    co, si = math.cos(c.pose.theta), math.sin(c.pose.theta)
    return math.hypot(co * dx + si * dy - CAM_AHEAD_OF_AXLE, -si * dx + co * dy), c


def test_tag_cannot_be_seen_at_5cm():
    assert not tag_visible(0.0, 0.05)
    assert tag_visible(0.0, 0.10)


def is_still(c, t0=100.0):
    return all(c.step(0.05, t0 + i * 0.05) == (0.0, 0.0) for i in range(40))


@pytest.mark.parametrize('fwd,left', [(1.2, 0.0), (0.9, 0.2), (0.8, -0.15), (0.5, 0.05)])
def test_drives_until_tag_is_lost_then_stops(fwd, left):
    dist, c = simulate(fwd, left)
    assert 0.05 < dist < 0.10      # stopped close, where the camera lost the tag
    assert c.goal is None          # forgot it: not driving blind
    assert is_still(c)


def test_camera_latency_is_compensated():
    dist, c = simulate(0.9, 0.2, latency=0.15)
    assert 0.05 < dist < 0.10
    assert is_still(c)


def test_tag_outside_view_never_moves():
    # Tag 90 deg to the left, outside the ~48 deg field of view: no spinning to find it.
    _, c = simulate(0.0, 0.8, seconds=10.0)
    assert (c.pose.x, c.pose.y, c.pose.theta) == (0.0, 0.0, 0.0)


def test_never_seen_holds_still():
    c = FollowController(dict(DEFAULTS, cam_offset_fwd=CAM_AHEAD_OF_AXLE))
    assert is_still(c, 0.0)


def test_covering_the_tag_stops_the_car_quickly():
    dist, c = simulate(1.2, 0.0, hide_after=3.0, seconds=10.0)
    assert dist > 0.5               # stopped far from the tag
    assert is_still(c)


def test_drives_again_when_tag_reappears():
    c = FollowController(dict(DEFAULTS, cam_offset_fwd=CAM_AHEAD_OF_AXLE, camera_latency=0.0))
    c.pose.set_from_odom(0.0, 0.0, 0.0, 0.0)
    assert is_still(c, 0.0)         # nothing seen yet
    for i in range(20):
        t = 2.0 + i * 0.05
        c.tag_seen(0.0, 0.6, t)     # tag (re)appears 60 cm ahead
        v, _ = c.step(0.05, t)
    assert v > 0.0


# ---------------------------------------------------------------------------------------------
# Staged approach (launch default): look while standing still, drive blind, re-measure at 25 cm.

from mobrob.aruco_follower import StagedApproachController  # noqa: E402

STAGED = dict(DEFAULTS, approach='staged', cam_offset_fwd=CAM_AHEAD_OF_AXLE,
              stop_distance=0.03, approach_distance=0.25, v_max=0.10, v_max_reverse=0.0)


def simulate_staged(tag_fwd, tag_left, seconds=60.0, latency=0.15, scale_error=1.0,
                    wheel_error=1.0, move_tag=None, **overrides):
    """True robot pose vs. odometry: the wheels really move wheel_error x what odometry thinks.
    The camera reports positions scaled by scale_error (focal length error).
    Returns (true lens-to-tag distance, true lateral offset of the tag, controller, camera_frames_used).
    """
    c = StagedApproachController(dict(STAGED, camera_latency=latency, **overrides))
    dt, frame_period = 0.05, 1 / 15
    t = next_frame = 0.0
    tx, ty, tth = 0.0, 0.0, 0.0          # true pose
    c.pose.set_from_odom(0.0, 0.0, 0.0, t)
    frames, used = [], 0
    while t < seconds:
        if move_tag and t >= move_tag[0]:
            tag_fwd, tag_left = move_tag[1]
            move_tag = None
        if t >= next_frame:
            next_frame += frame_period
            dx, dy = tag_fwd - tx, tag_left - ty
            co, si = math.cos(tth), math.sin(tth)
            z = co * dx + si * dy - CAM_AHEAD_OF_AXLE
            x = -(-si * dx + co * dy)
            if tag_visible(x, z):
                frames.append((t, x * scale_error, z * scale_error))
        while frames and t - frames[0][0] >= latency:
            _, x, z = frames.pop(0)
            if c.wants_camera:
                used += 1
            c.tag_seen(x, z, t)
        v, w = c.step(dt, t)
        t += dt
        c.pose.dead_reckon(v, w, dt, t)                    # odometry
        thm = tth + 0.5 * w * wheel_error * dt             # reality
        tx += v * wheel_error * math.cos(thm) * dt
        ty += v * wheel_error * math.sin(thm) * dt
        tth += w * wheel_error * dt
    dx, dy = tag_fwd - tx, tag_left - ty
    co, si = math.cos(tth), math.sin(tth)
    fwd, left = co * dx + si * dy - CAM_AHEAD_OF_AXLE, -si * dx + co * dy
    return math.hypot(fwd, left), left, c, used


@pytest.mark.parametrize('fwd,left', [(1.2, 0.0), (0.9, 0.25), (0.8, -0.2), (0.6, 0.05)])
def test_staged_stops_3cm_from_tag_and_faces_it(fwd, left):
    dist, lateral, c, _ = simulate_staged(fwd, left)
    assert c.arrived
    assert c.measurements == 2              # far fix + re-measure at the staging point
    assert dist == pytest.approx(0.03, abs=0.01)
    assert abs(lateral) < 0.01
    assert is_still(c)


def test_staged_close_start_skips_staging_leg():
    dist, _, c, _ = simulate_staged(0.19 + 0.20, 0.0)   # camera 20 cm from the tag
    assert c.arrived and c.measurements == 1
    assert dist == pytest.approx(0.03, abs=0.01)


@pytest.mark.parametrize('scale_error,wheel_error', [(1.03, 1.0), (0.97, 1.0), (1.0, 1.05), (1.0, 0.95)])
def test_staged_tolerates_small_calibration_errors(scale_error, wheel_error):
    # The re-measure at 25 cm corrects the far-fix error; only the 22 cm blind final leg
    # carries the odometry error (5% of 22 cm ~ 1.1 cm, plus braking).
    dist, _, c, _ = simulate_staged(1.0, 0.15, scale_error=scale_error, wheel_error=wheel_error)
    assert c.arrived
    assert dist == pytest.approx(0.03, abs=0.02)


def test_staged_never_moves_without_tag():
    _, _, c, _ = simulate_staged(0.0, 0.8, seconds=10.0)   # tag outside the field of view
    assert (c.pose.x, c.pose.y, c.pose.theta) == (0.0, 0.0, 0.0)
    assert c.mode == 'waiting for tag'


def test_startup_scan_turns_right_then_left_relative_to_start_heading():
    c = StagedApproachController(dict(STAGED, startup_scan_degrees=45.0))
    start_heading = -3.0  # right scan crosses the odometry wrap at -pi
    c.pose.set_from_odom(0.0, 0.0, start_heading, 0.0)
    dt = 0.05
    angles = []
    first_turn = None
    for tick in range(560):
        now = tick * dt
        v, w = c.step(dt, now)
        assert v == 0.0
        assert abs(w) <= 0.25
        if w and first_turn is None:
            first_turn = w
        c.pose.dead_reckon(v, w, dt, now + dt)
        angles.append(wrap_angle(c.pose.theta - start_heading))
    assert first_turn < 0.0
    assert min(angles) == pytest.approx(-math.pi / 4, abs=c.parameters['turn_tolerance'])
    assert max(angles) == pytest.approx(math.pi / 4, abs=c.parameters['turn_tolerance'])


def test_startup_scan_finds_tag_to_the_left_then_completes_staged_approach():
    assert not tag_visible(-0.12, 0.38 - CAM_AHEAD_OF_AXLE)
    distance, _, c, _ = simulate_staged(0.38, 0.12, startup_scan_degrees=45.0)
    assert c.arrived
    assert c.measurements == 1
    assert distance == pytest.approx(0.03, abs=0.01)


def test_startup_scan_continues_after_one_unconfirmed_sighting():
    c = StagedApproachController(dict(STAGED, startup_scan_degrees=45.0))
    c.step(0.05, 0.0)
    c.step(0.05, 2.2)
    assert c.step(0.05, 2.25)[1] < 0.0
    c.tag_seen(0.04, 0.24, 2.26)
    assert c.step(0.05, 2.30) == (0.0, 0.0)
    assert c.samples == []
    assert c.tag is None
    c.step(0.05, 4.40)
    assert c.step(0.05, 4.45)[1] < 0.0


def test_staged_ignores_camera_while_driving():
    c = StagedApproachController(dict(STAGED, camera_latency=0.0))
    c.state = 'drive_stage'
    c.tag_seen(0.0, 0.5, 1.0)
    assert not c.wants_camera and c.samples == []


def test_staged_starts_over_when_tag_is_moved_after_arriving():
    # Arrives, then the tag is moved 40 cm farther: it measures again and drives up to it.
    dist, _, c, _ = simulate_staged(0.9, 0.0, seconds=90.0, move_tag=(45.0, (1.4, 0.1)))
    assert c.arrived and c.measurements >= 3
    assert dist == pytest.approx(0.03, abs=0.01)


def test_tag_3_5cm_above_camera_axis_fits_at_remeasure_point():
    # 2026-12-10 run: tag centre 3.5 cm above the camera axis was cut off at 20 cm.
    half, fx_real = TAG / 2, 791.0  # focal length measured with a ruler (calibration says 720)
    def fits_vertically(y, z):
        return fx_real * (abs(y) + half) / z < HEIGHT_PX / 2 - 1
    assert not fits_vertically(0.035, 0.20)
    assert fits_vertically(0.035, STAGED['approach_distance'])


@pytest.mark.parametrize('fwd,left,wheel_error', [(1.0, 0.0, 1.0), (0.9, 0.2, 1.0),
                                                  (0.8, -0.15, 1.05), (1.0, 0.1, 0.95)])
def test_tag_in_robot_after_arriving_matches_reality(fwd, left, wheel_error):
    # What the arm will use: the follower's tag estimate in the robot frame at the stop must
    # match where the tag really is, within the odometry error of the blind leg.
    dist, lateral, c, _ = simulate_staged(fwd, left, wheel_error=wheel_error)
    assert c.arrived
    est_fwd, est_left = c.tag_in_robot()
    true_fwd = math.sqrt(max(dist**2 - lateral**2, 0.0)) + CAM_AHEAD_OF_AXLE
    tol = 0.003 if wheel_error == 1.0 else 0.015
    assert est_fwd == pytest.approx(true_fwd, abs=tol)
    assert est_left == pytest.approx(lateral, abs=tol)


def test_tag_in_robot_none_before_measuring():
    assert StagedApproachController(STAGED).tag_in_robot() is None
