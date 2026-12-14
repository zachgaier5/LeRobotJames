"""Closed-loop simulation of blob_follower's controller with a realistic camera model.

The camera (fx = 720 px at 640x480) loses the 10 cm object once it fills the image width
(~11 cm away), so the last few centimeters must be driven blind on odometry.
Run:  python3 -m pytest test/test_blob_follower.py
"""
import math

import pytest

from mobrob.aruco_follower import FollowController
from mobrob.blob_follower import BLOB_DEFAULTS

FX, WIDTH_PX, OBJECT_WIDTH = 720.0, 640, 0.10


def simulate(obj_fwd, obj_left, camera_to_front=0.0, cam_offset_fwd=0.08, seconds=30.0):
    """Robot starts at the origin facing +x. Returns (gap from car front to object, controller)."""
    params = dict(BLOB_DEFAULTS, cam_offset_fwd=cam_offset_fwd, camera_latency=0.0)
    params['stop_distance'] += camera_to_front
    c = FollowController(params)
    dt, frame_period = 0.05, 1 / 15
    t = next_frame = 0.0
    c.pose.set_from_odom(0.0, 0.0, 0.0, t)
    while t < seconds:
        if t >= next_frame:  # camera frame: object in camera coordinates
            next_frame += frame_period
            dx, dy = obj_fwd - c.pose.x, obj_left - c.pose.y
            co, si = math.cos(c.pose.theta), math.sin(c.pose.theta)
            z = co * dx + si * dy - cam_offset_fwd   # forward from the lens
            x = -(-si * dx + co * dy)                 # right of the lens
            if z > 0.02:
                w = FX * OBJECT_WIDTH / z
                u = WIDTH_PX / 2 + FX * x / z
                if u - w / 2 > 1 and u + w / 2 < WIDTH_PX - 1:  # tracker drops edge blobs
                    c.tag_seen(x, z, t)
        v, w = c.step(dt, t)
        t += dt
        c.pose.dead_reckon(v, w, dt, t)  # perfect odometry
    # distance from the lens to the object, minus how far the front sticks out
    dx, dy = obj_fwd - c.pose.x, obj_left - c.pose.y
    co, si = math.cos(c.pose.theta), math.sin(c.pose.theta)
    lens_to_obj = math.hypot(co * dx + si * dy - cam_offset_fwd, -si * dx + co * dy)
    return lens_to_obj - camera_to_front, c


@pytest.mark.parametrize('fwd,left', [(1.0, 0.0), (0.8, 0.15), (0.7, -0.12), (0.4, 0.05)])
def test_stops_5cm_from_object(fwd, left):
    gap, c = simulate(fwd, left)
    assert c.arrived
    assert gap == pytest.approx(0.05, abs=0.015)


def test_camera_to_front_is_subtracted():
    gap, c = simulate(1.0, 0.0, camera_to_front=0.03)
    assert c.arrived
    assert gap == pytest.approx(0.05, abs=0.015)


def test_object_never_seen_holds_still():
    c = FollowController(dict(BLOB_DEFAULTS))
    for i in range(40):
        assert c.step(0.05, i * 0.05) == (0.0, 0.0)


def test_far_object_lost_stops_instead_of_blind_driving():
    c = FollowController(dict(BLOB_DEFAULTS))
    c.tag_seen(0.0, 1.0, 0.0)          # seen 1 m away, beyond blind_range
    c.step(0.05, 0.05)
    v, w = c.step(0.05, 1.0)           # then lost for longer than lost_timeout
    assert (v, w) == (0.0, 0.0) and c.mode == 'searching'
