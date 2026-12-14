"""Navigation from tag 4 to tag 5."""

import json
import math
from dataclasses import dataclass
from pathlib import Path

from mobrob.aruco_follower import StagedApproachController, rate_limit, wrap_angle


@dataclass(frozen=True)
class RouteLayout:
    """Distances and pause for the tag-to-tag route."""

    reverse_distance: float
    tag5_stop_distance: float
    pickup_pause: float = 3.0
    tag5_approach_distance: float | None = None

    @classmethod
    def read(cls, filename):
        with Path(filename).expanduser().open() as stream:
            config = json.load(stream)
        # Older route files may still contain geometry for the former waypoint route.
        for key in ('pillar', 'footprint', 'clearance', 'waypoints', 'tag5_heading_degrees'):
            config.pop(key, None)
        return cls(**config)

    def __post_init__(self):
        if any(not math.isfinite(value) or value <= 0 for value in (
            self.reverse_distance, self.tag5_stop_distance, self.pickup_pause,
        )):
            raise ValueError('Reverse distance, stop distance and pause must be finite and positive')
        if self.tag5_approach_distance is not None and (
            not math.isfinite(self.tag5_approach_distance)
            or self.tag5_approach_distance <= self.tag5_stop_distance
        ):
            raise ValueError('Tag 5 approach distance must exceed its stop distance')


class ArucoRoute(StagedApproachController):
    """Approach tag 4, reverse on encoder odometry, and approach and hold at tag 5."""

    def __init__(self, parameters, layout, arm_pickup=False):
        super().__init__(dict(parameters))
        self.layout = layout
        self.arm_pickup = arm_pickup
        self.target_id = 4
        self.phase = 'pickup'
        self.start_heading = None
        self.deadline = None
        self.pause_until = None
        next_step = 'pickup' if arm_pickup else 'reverse'
        self.pickup_status = f'ID 4 ARRIVED | holding {layout.pickup_pause:g} s before {next_step}'
        self.complete_status = ('ID 5 ARRIVED | ball released, holding position' if arm_pickup
                                else 'ID 5 ARRIVED | holding position')
        self.reverse_start = None
        self.fault = None
        self.tag5_scan_heading = 0.0
        self.tag5_scan_travel = 0.0

    @property
    def wants_camera(self):
        return self.phase in ('pickup', 'dropoff') and super().wants_camera

    def tag_seen(self, cam_x, cam_z, now):
        if (self.start_heading is not None and math.isfinite(cam_x)
                and math.isfinite(cam_z) and cam_z > 0):
            super().tag_seen(cam_x, cam_z, now)

    def tag_in_robot(self):
        if self.phase in ('pickup_pause', 'arm_pickup'):
            return super().tag_in_robot()
        return None

    def _halt(self, mode):
        self.mode = mode
        self.Vc = self.omega = 0.0
        return 0.0, 0.0

    def _abort(self, reason):
        self.phase = 'aborted'
        self.arrived = False
        self.distance_error = None
        self.fault = f'ROUTE STOPPED: {reason}'
        return self._halt(self.fault)

    def _follow_tag(self, dt, now):
        if self.phase == 'dropoff' and self.measurements == 0:
            heading = self.pose.theta
            self.tag5_scan_travel -= wrap_angle(heading - self.tag5_scan_heading)
            self.tag5_scan_heading = heading
            if self.state == 'scan' and not self.scan_saw_tag:
                return self._scan_tag5(dt, now)
        command = super().step(dt, now)
        pickup = self.phase == 'pickup'

        if self.arrived:
            if math.dist((self.pose.x, self.pose.y), self.target) > 0.02:
                return self._abort(f'passed the stop point for tag {self.target_id} without reaching it')
            if pickup:
                self.phase = 'pickup_pause'
                self.pause_until = now + self.layout.pickup_pause
                return self._halt(self.pickup_status)
            if self.arm_pickup:
                self.phase = 'arm_release'
                self.deadline = now + 10.0
                return self._halt('ID 5 ARRIVED | waiting for xArm release')
            self.phase = 'complete'
            return self._halt(self.complete_status)
        self.mode = f'ID {self.target_id} | {self.mode}'
        return command

    def _scan_tag5(self, dt, now):
        remaining = math.tau - self.tag5_scan_travel
        if remaining <= self.parameters['turn_tolerance']:
            self.startup_scan_angle = 0.0
            self._enter('measure', now)
            return self._halt('ID 5 | full sweep complete, waiting for tag')

        self.mode = 'ID 5 | scanning right for tag'
        acceleration = self.parameters['alpha_max']
        speed = min(0.25, self.parameters['w_max'], math.sqrt(2 * acceleration * remaining))
        self.omega = rate_limit(-speed, self.omega, acceleration, dt)
        return 0.0, self.omega

    def _start_reverse(self, now):
        self.reverse_start = (self.pose.x, self.pose.y, self.pose.theta)
        self.phase = 'reverse'
        self.arrived = False
        self.distance_error = None
        self.parameters['v_max'] = min(self.parameters['v_max'], 0.06)
        self.deadline = now + 15.0
        return self._halt('ID 4 | preparing to reverse')

    def finish_arm_action(self, now, success, message):
        if self.phase == 'arm_pickup':
            if success:
                self._start_reverse(now)
            else:
                self._abort(message)
        elif self.phase == 'arm_release':
            if success:
                self.phase = 'complete'
                self.deadline = None
                self._halt(self.complete_status)
            else:
                self._abort(message)

    def _reverse(self, dt, now):
        x0, y0, heading = self.reverse_start
        dx, dy = self.pose.x - x0, self.pose.y - y0
        c, s = math.cos(heading), math.sin(heading)
        yaw_error = wrap_angle(self.pose.theta - heading)
        if abs(yaw_error) > math.radians(8) or abs(-dx * s + dy * c) > 0.02:
            return self._abort('the robot drifted off the straight reverse')

        remaining = self.layout.reverse_distance + dx * c + dy * s
        self.mode = f'ID 4 | backing up {self.layout.reverse_distance * 100:g} cm'
        if remaining <= self.parameters['position_tolerance']:
            if self._stop(dt):
                self._begin_tag5(now)
                return self._halt('ID 5 | looking for tag')
        else:
            self.Vc = rate_limit(-self._drive_speed(remaining), self.Vc, self.parameters['a_max'], dt)
        return self.Vc, 0.0

    def _begin_tag5(self, now):
        self.phase = 'dropoff'
        self.target_id = 5
        self.parameters['stop_distance'] = self.layout.tag5_stop_distance
        self.stage_approach = self.layout.tag5_approach_distance is not None
        if self.stage_approach:
            self.parameters['approach_distance'] = self.layout.tag5_approach_distance
        self.tag = self.target = None
        self.measurements = 0
        self.startup_scan_angle = math.tau
        self.tag5_scan_heading = self.pose.theta
        self.tag5_scan_travel = 0.0
        self.scan_direction = -1
        self.scan_saw_tag = False
        self.last_seen_dist = float('inf')
        self._enter('measure', now)
        self.deadline = None

    def step(self, dt, now, have_odom):
        if self.phase == 'aborted':
            return self._halt(self.fault)
        if self.phase == 'complete':
            return self._halt(self.complete_status)
        if not have_odom or not all(math.isfinite(v) for v in (self.pose.x, self.pose.y, self.pose.theta)):
            if self.start_heading is None:
                return self._halt('Waiting for encoder odometry')
            return self._abort('encoder odometry is unavailable')
        if self.start_heading is None:
            self.start_heading = self.pose.theta
        elif dt >= self.parameters['odom_timeout']:
            return self._abort('navigation loop stalled')
        if self.deadline is not None and now >= self.deadline:
            if self.phase == 'arm_pickup':
                return self._abort('timed out waiting for xArm pickup')
            if self.phase == 'arm_release':
                return self._abort('timed out waiting for xArm release')
            return self._abort('timed out driving or turning')
        if self.phase == 'pickup_pause':
            if now >= self.pause_until:
                if self.arm_pickup:
                    self.phase = 'arm_pickup'
                    self.deadline = now + 20.0
                    return self._halt('ID 4 | waiting for xArm pickup')
                return self._start_reverse(now)
            return self._halt(self.pickup_status)
        if self.phase == 'arm_pickup':
            return self._halt('ID 4 | waiting for xArm pickup')
        if self.phase == 'arm_release':
            return self._halt('ID 5 ARRIVED | waiting for xArm release')
        if self.phase == 'reverse':
            return self._reverse(dt, now)
        return self._follow_tag(dt, now)
