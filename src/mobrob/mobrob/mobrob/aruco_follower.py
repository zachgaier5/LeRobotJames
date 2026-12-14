#! /usr/bin/python3
"""
aruco_follower.py -- closed-loop control + odometry: drive the car to one ArUco tag and stop.
How it works
------------
ODOMETRY gives the car's pose (x, y, theta) in a fixed "odom" frame, updated fast (every loop).
Source A (preferred): nav_msgs/Odometry on /odom (from wheel encoders / your car's driver)
Source B (fallback): dead-reckoning from the commands this node sends, if no /odom arrives.
CAMERA (aruco.py, /aruco topic) sees the tag relative to the camera. Using the pose the car
had WHEN THE PICTURE WAS TAKEN (pose history - camera_latency), the tag is placed into the
odom frame. That fixed world point is the goal. New sightings refine it (low-pass filtered).
CONTROL every loop (20 Hz): goal (odom frame) - current pose (odometry) -> errors -> PID.
Between frames the controller updates the bearing from odometry. After lost_timeout
seconds without the target it stops (or turns counterclockwise if search_omega > 0).
Frames
------
camera (from aruco.py): x = right, y = down, z = forward out of the lens
robot: forward = +x, left = +y, angle counter-clockwise = + (ROS standard)
camera mount: cam_offset_fwd / cam_offset_left = camera position relative to the robot's
center of rotation (midpoint of the drive wheels). Camera assumed facing forward.
Control loops (both PID)
------------------------
Heading: error = bearing to the tag (rad, + = tag to the LEFT) -> omega (+ = turn left)
Distance: error = (camera-to-tag distance) - stop_distance (m) -> v (forward speed)
Run
ros2 run <your_pkg> aruco
ros2 run <your_pkg> aruco_follower --ros-args -p target_id:=3 -p stop_distance:=0.30 \
-p odom_topic:=/odom -p cam_offset_fwd:=0.10
"""
import math
import time
from collections import deque
import rclpy
from rclpy.node import Node
from example_interfaces.msg import String
from example_interfaces.srv import Trigger
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

# helpers
def parse_aruco(data):
    """Turn 'ID:4,x,y,z,rx,ry,rz ID:2,...' into {id: (x, y, z, rx, ry, rz)}."""
    tag_locs = {}
    for tag in data.split("ID:")[1:]:
        try:
            values = [float(v) for v in tag.strip().split(",")]
            if len(values) == 7:
                tag_locs[int(values[0])] = tuple(values[1:])
        except ValueError:
            pass # ignore a garbled record rather than crash
    return tag_locs

def clamp(val, lo, hi):
    return max(lo, min(hi, val))

def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

def rate_limit(target, current, max_rate, dt):
    """Limit how fast a command can change (acceleration limit)."""
    step = max_rate * dt
    return current + clamp(target - current, -step, step)

# PID
class PID:
    """PID with integral clamp (anti-windup), filtered derivative and output clamp."""
    def __init__(self, kp, ki, kd, out_min, out_max, i_limit, d_filter_tau=0.1):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        self.i_limit = i_limit
        self.tau = d_filter_tau
        self.reset()
    def reset(self):
        self.integral = 0.0
        self.prev_err = None
        self.d_filt = 0.0
    def update(self, err, dt):
        dt = max(dt, 1e-3)
        self.integral = clamp(self.integral + err * dt, -self.i_limit, self.i_limit)
        d_raw = 0.0 if self.prev_err is None else (err - self.prev_err) / dt
        self.d_filt += dt / (self.tau + dt) * (d_raw - self.d_filt)
        self.prev_err = err
        out = self.kp * err + self.ki * self.integral + self.kd * self.d_filt
        return clamp(out, self.out_min, self.out_max)

# odometry
class PoseTracker:
    """Keeps the car's current pose plus a short history (to undo camera latency).
    Fed either by /odom messages or by dead-reckoning the commanded velocities."""
    def __init__(self, history_s=2.0):
        self.x = self.y = self.theta = 0.0
        self.history = deque()
        self.history_s = history_s
    def set_from_odom(self, x, y, theta, t):
        self.x, self.y, self.theta = x, y, theta
        self._record(t)
    def dead_reckon(self, Vc, omega, dt, t):
        """Integrate (Vc, omega) over dt - midpoint (2nd-order) unicycle model."""
        theta_mid = self.theta + 0.5 * omega * dt
        self.x += Vc * math.cos(theta_mid) * dt
        self.y += Vc * math.sin(theta_mid) * dt
        self.theta = wrap_angle(self.theta + omega * dt)
        self._record(t)
    def _record(self, t):
        self.history.append((t, self.x, self.y, self.theta))
        while self.history and t - self.history[0][0] > self.history_s:
            self.history.popleft()
    def pose_at(self, t):
        """Pose at time t (linear interpolation in the history); current pose if t is newer."""
        if not self.history or t >= self.history[-1][0]:
            return self.x, self.y, self.theta
        if t <= self.history[0][0]:
            return self.history[0][1:]
        prev = self.history[0]
        for h in self.history:
            if h[0] >= t:
                a = (t - prev[0]) / max(h[0] - prev[0], 1e-6)
                delta_theta = wrap_angle(h[3] - prev[3])
                return (prev[1] + a * (h[1] - prev[1]),
                    prev[2] + a * (h[2] - prev[2]),
                    wrap_angle(prev[3] + a * delta_theta))
            prev = h
        return self.x, self.y, self.theta

# controller
class FollowController:
    """All the logic, no ROS, so it can be simulated off the robot.
    Call: odom_update()/dead_reckon via self.pose, tag_seen(), step()."""
    def __init__(self, parameters):
        self.parameters = parameters
        self.pose = PoseTracker()
        self.pid_dist = PID(parameters['kp_dist'], parameters['ki_dist'], parameters['kd_dist'],
            -parameters['v_max_reverse'], parameters['v_max'], parameters['i_limit_dist'])
        self.pid_head = PID(parameters['kp_head'], parameters['ki_head'], parameters['kd_head'],
            -parameters['w_max'], parameters['w_max'], parameters['i_limit_head'])
        self.goal = None # tag position in odom frame (x, y)
        self.last_seen = -1e9 # time of last camera sighting
        self.last_seen_dist = float('inf') # camera-to-target distance at that sighting
        self.Vc = self.omega = 0.0
        self.settled_since = None
        self.arrived = False
        self.arrival_state = None # (goal x, goal y, heading error) when ARRIVED was reached
        self.mode = 'waiting'
        self.distance_error = None # camera distance - stop_distance, None when no goal
    # --- camera measurement -> goal in odom frame
    def tag_seen(self, cam_x, cam_z, now):
        parameters = self.parameters
        image_time = now - parameters['camera_latency']
        pose_x, pose_y, pose_theta = self.pose.pose_at(image_time)
        # tag in robot frame (forward, left)
        fwd = cam_z + parameters['cam_offset_fwd']
        left = -cam_x + parameters['cam_offset_left']
        # robot frame -> odom frame
        goal_x = pose_x + fwd * math.cos(pose_theta) - left * math.sin(pose_theta)
        goal_y = pose_y + fwd * math.sin(pose_theta) + left * math.cos(pose_theta)
        if self.goal is None or math.hypot(goal_x - self.goal[0], goal_y - self.goal[1]) > parameters['goal_jump_reset']:
            self.goal = (goal_x, goal_y) # first sighting or tag moved: take it as-is
        else:
            b = parameters['goal_filter'] # smooth camera noise
            self.goal = (self.goal[0] + b * (goal_x - self.goal[0]),
                self.goal[1] + b * (goal_y - self.goal[1]))
        self.last_seen = now
        self.last_seen_dist = math.hypot(cam_x, cam_z)
    # --- one control step
    def step(self, dt, now):
        parameters = self.parameters
        lost = self.goal is None or now - self.last_seen >= parameters['lost_timeout']
        # Blind final approach: the target was last seen close (it may now fill the image or
        # be too near to focus), so keep driving to the remembered goal on odometry alone.
        blind = (lost and self.goal is not None and parameters['blind_range'] > 0
                 and self.last_seen_dist <= parameters['blind_range']
                 and (self.arrived or now - self.last_seen < parameters['blind_timeout']))
        if lost and not blind:
            self.mode = 'searching'
            self.goal = None
            self.arrived = False
            self.settled_since = None
            self.pid_dist.reset()
            self.pid_head.reset()
            self.distance_error = None
            self.Vc = 0.0
            self.omega = rate_limit(parameters['search_omega'], max(0.0, self.omega),
                                    parameters['alpha_max'], dt)
            return self.Vc, self.omega
        self.mode = 'blind (odometry only)' if blind else 'camera+odom'
        # goal relative to the robot RIGHT NOW (from odometry)
        dx = self.goal[0] - self.pose.x
        dy = self.goal[1] - self.pose.y
        c, s = math.cos(self.pose.theta), math.sin(self.pose.theta)
        fwd = c * dx + s * dy
        left = -s * dx + c * dy
        camera_forward = fwd - parameters['cam_offset_fwd']
        camera_left = left - parameters['cam_offset_left']
        heading_error = math.atan2(camera_left, camera_forward)
        camera_distance = math.hypot(camera_forward, camera_left)
        if camera_forward < 0:
            camera_distance = -camera_distance
        distance_error = camera_distance - parameters['stop_distance']
        self.distance_error = distance_error
        if self.arrived:
            # Optionally wake up again if the target moved since arriving (0 = stay stopped).
            # Compare against the arrival state: up close even a 1 cm offset is a big angle.
            gx, gy, arrival_heading = self.arrival_state
            moved = ((parameters['resume_distance'] > 0 and
                      math.hypot(self.goal[0] - gx, self.goal[1] - gy) > parameters['resume_distance']) or
                     (parameters['resume_heading'] > 0 and
                      abs(wrap_angle(heading_error - arrival_heading)) > parameters['resume_heading']))
            if not moved:
                self.Vc = self.omega = 0.0
                return 0.0, 0.0
            self.arrived = False
            self.settled_since = None
        # Up close a small sideways offset is a large angle; lateral_tolerance (m) avoids
        # endless re-aligning there (0 = angle only).
        centered = (abs(heading_error) <= parameters['heading_tolerance'] or
                    abs(camera_left) <= parameters['lateral_tolerance'])
        at_distance = abs(distance_error) < parameters['stop_tolerance']
        if centered:
            self.pid_head.reset()
            # Gentle steering while driving keeps the heading inside the tolerance, so the car
            # doesn't stop to re-align every time it drifts (steer_gain 0 = drive straight).
            omega_desired = 0.0
            if abs(heading_error) <= parameters['heading_tolerance'] and abs(camera_left) > parameters['lateral_tolerance']:
                omega_desired = parameters['steer_gain'] * heading_error
            self.omega = rate_limit(omega_desired, self.omega, parameters['alpha_max'], dt)
            Vc_desired = self.pid_dist.update(distance_error, dt)
            if at_distance:
                Vc_desired = 0.0
            self.Vc = rate_limit(Vc_desired, self.Vc, parameters['a_max'], dt)
        else:
            self.mode = 'aligning' + (' (blind)' if blind else '')
            self.pid_dist.reset()
            self.Vc = 0.0
            omega_desired = self.pid_head.update(heading_error, dt)
            self.omega = rate_limit(omega_desired, self.omega, parameters['alpha_max'], dt)
        if at_distance and centered:
            if self.settled_since is None:
                self.settled_since = now
            elif now - self.settled_since >= parameters['settle_time']:
                self.arrived = True
                self.arrival_state = (self.goal[0], self.goal[1], heading_error)
                self.Vc = self.omega = 0.0
        else:
            self.settled_since = None
        return self.Vc, self.omega

class StagedApproachController:
    """Look, then drive blind: measure the tag only while standing still, drive on odometry.

    1. WAIT/MEASURE  stand still; once measure_frames consistent sightings arrive (spread
                     < measure_spread), take their median as the tag position (odom frame).
    2. TURN + DRIVE  turn in place toward a staging point approach_distance (camera lens to
                     tag) in front of the tag, then drive there on odometry only.
                     Skipped if the camera is already within approach_distance + skip_margin.
    3. RE-MEASURE    stop, wait settle_time (no motion blur), measure again: corrects the
                     first estimate, which was taken from farther away.
    4. ALIGN + GO    turn in place to face the tag, drive blind until the camera lens is
                     stop_distance from the tag, stop: ARRIVED.
    5. After ARRIVED it stays put; if the tag is seen again farther than
       stop_distance + restart_distance (it was moved), it starts over at step 1.
    The camera is only needed in steps 1, 3 and 5 (wants_camera), so detection can pause
    while driving. Same interface as FollowController: pose, tag_seen(), step().
    """
    def __init__(self, parameters):
        self.parameters = parameters
        self.pose = PoseTracker()
        self.Vc = self.omega = 0.0
        self.tag = None                 # tag position (odom frame) from the last measurement
        self.target = None              # point the robot center drives to
        self.samples = []               # (image_time, tag x, tag y) in odom frame
        self.state = 'measure'
        self.state_since = None
        self.next_after_turn = None
        self.arrived = False
        self.mode = 'waiting for tag'
        self.distance_error = None      # camera->tag distance minus stop_distance
        self.last_seen_dist = float('inf')
        self.measurements = 0           # how many tag fixes have been taken
        self.startup_scan_angle = math.radians(parameters.get('startup_scan_degrees', 0.0))
        self.startup_heading = None
        self.scan_direction = -1
        self.scan_saw_tag = False
        self.stage_approach = True

    @property
    def wants_camera(self):
        return self.state in ('measure', 'scan', 'remeasure', 'arrived')

    def _enter(self, state, now):
        self.state = state
        self.state_since = now
        self.samples = []

    # --- geometry helpers
    def _camera_xy(self):
        p = self.parameters
        c, s = math.cos(self.pose.theta), math.sin(self.pose.theta)
        return (self.pose.x + p['cam_offset_fwd'] * c - p['cam_offset_left'] * s,
                self.pose.y + p['cam_offset_fwd'] * s + p['cam_offset_left'] * c)

    def _camera_to_tag(self):
        cx, cy = self._camera_xy()
        return math.hypot(self.tag[0] - cx, self.tag[1] - cy)

    def _point_before_tag(self, camera_gap):
        """Robot-center point on the line robot->tag where the lens is camera_gap from the tag."""
        dx, dy = self.tag[0] - self.pose.x, self.tag[1] - self.pose.y
        d = math.hypot(dx, dy)
        back = camera_gap + self.parameters['cam_offset_fwd']
        return (self.tag[0] - back * dx / d, self.tag[1] - back * dy / d)

    def tag_in_robot(self):
        """Tag position relative to the robot (wheel-axle midpoint), x forward, y left (m).

        Last camera fix carried forward on odometry, so it is still valid after the blind
        leg, where the camera is too close to see the tag. None until the tag is measured.
        """
        if self.tag is None:
            return None
        dx, dy = self.tag[0] - self.pose.x, self.tag[1] - self.pose.y
        c, s = math.cos(self.pose.theta), math.sin(self.pose.theta)
        return c * dx + s * dy, -s * dx + c * dy

    # --- camera
    def tag_seen(self, cam_x, cam_z, now):
        if not math.isfinite(cam_x) or not math.isfinite(cam_z) or cam_z <= 0.0:
            return
        p = self.parameters
        self.last_seen_dist = math.hypot(cam_x, cam_z)
        if self.state == 'scan':
            self.scan_saw_tag = True
            return  # stop to get a fresh fix before using this tag for navigation
        image_time = now - p['camera_latency']
        if not self.wants_camera or (self.state_since is not None
                                     and image_time < self.state_since + p['measure_settle'] ):
            return  # moving, or the image may predate the stop (blur / latency)
        px, py, pth = self.pose.pose_at(image_time)
        fwd = cam_z + p['cam_offset_fwd']
        left = -cam_x + p['cam_offset_left']
        self.samples.append((image_time,
                             px + fwd * math.cos(pth) - left * math.sin(pth),
                             py + fwd * math.sin(pth) + left * math.cos(pth)))

    def _measurement(self, now):
        """Median tag position once enough recent, consistent sightings exist, else None."""
        p = self.parameters
        recent = [s for s in self.samples if now - s[0] <= p['measure_window']]
        self.samples = recent
        if len(recent) < p['measure_frames']:
            return None
        xs = sorted(s[1] for s in recent)
        ys = sorted(s[2] for s in recent)
        mx, my = xs[len(xs) // 2], ys[len(ys) // 2]
        if max(math.hypot(s[1] - mx, s[2] - my) for s in recent) > p['measure_spread']:
            self.samples = recent[1:]  # inconsistent (tag moving / noisy): keep collecting
            return None
        return mx, my

    # --- motion primitives (odometry only)
    def _stop(self, dt):
        p = self.parameters
        self.Vc = rate_limit(0.0, self.Vc, p['a_max'], dt)
        self.omega = rate_limit(0.0, self.omega, p['alpha_max'], dt)
        return abs(self.Vc) < 1e-3 and abs(self.omega) < 1e-3

    def _turn_toward(self, point, dt):
        """Turn in place to face point. Returns True when facing it."""
        heading = math.atan2(point[1] - self.pose.y, point[0] - self.pose.x)
        return self._turn_to_heading(heading, dt, self.parameters['w_max'])

    def _turn_to_heading(self, heading, dt, max_speed):
        p = self.parameters
        err = wrap_angle(heading - self.pose.theta)
        if abs(err) <= p['turn_tolerance']:
            return self._stop(dt)
        w = math.copysign(clamp(p['kp_turn'] * abs(err), min(p['w_min'], max_speed), max_speed), err)
        self.Vc = rate_limit(0.0, self.Vc, p['a_max'], dt)
        self.omega = rate_limit(w, self.omega, p['alpha_max'], dt)
        return False

    def _drive_to(self, point, dt):
        """Drive to point, steering on odometry. Returns True when there (stopped)."""
        p = self.parameters
        dx, dy = point[0] - self.pose.x, point[1] - self.pose.y
        c, s = math.cos(self.pose.theta), math.sin(self.pose.theta)
        fwd, left = c * dx + s * dy, -s * dx + c * dy
        if fwd <= p['position_tolerance']:
            return self._stop(dt)
        v = self._drive_speed(fwd)
        heading_err = math.atan2(left, fwd) if fwd > 0.02 else 0.0
        self.Vc = rate_limit(v, self.Vc, p['a_max'], dt)
        self.omega = rate_limit(clamp(p['k_heading'] * heading_err, -p['w_max'], p['w_max']),
                                self.omega, p['alpha_max'], dt)
        return False

    def _drive_speed(self, distance):
        p = self.parameters
        speed = clamp(p['kp_drive'] * distance, p['v_min'], p['v_max'])
        return min(speed, math.sqrt(2 * p['a_max'] * distance))

    # --- one control step
    def step(self, dt, now):
        p = self.parameters
        if self.state_since is None:
            self.state_since = now
        if self.startup_heading is None:
            self.startup_heading = self.pose.theta
        self.distance_error = (self._camera_to_tag() - p['stop_distance']) if self.tag else None

        if self.state in ('measure', 'remeasure'):
            self._stop(dt)
            tag = self._measurement(now)
            self.mode = 'waiting for tag' if self.state == 'measure' and not self.samples else (
                'measuring tag' if self.state == 'measure' else 're-measuring tag')
            if tag is not None:
                self.tag = tag
                self.measurements += 1
                if (self.state == 'measure' and self.stage_approach
                        and self._camera_to_tag() > p['approach_distance'] + p['skip_margin']):
                    self.target = self._point_before_tag(p['approach_distance'])
                    self.next_after_turn = 'drive_stage'
                    self._enter('turn', now)
                else:
                    self.target = self.tag  # face the tag itself, then final approach
                    self.next_after_turn = 'drive_final'
                    self._enter('turn', now)
            elif (self.startup_scan_angle > 0 and self.measurements == 0
                  and now - self.state_since >= p['measure_settle'] + p['camera_latency'] + p['measure_window']):
                self.scan_saw_tag = False
                self._enter('scan', now)
        elif self.state == 'scan':
            direction = 'right' if self.scan_direction < 0 else 'left'
            self.mode = f'scanning {direction} for target tag'
            heading = self.startup_heading + self.scan_direction * self.startup_scan_angle
            if self.scan_saw_tag:
                self.Vc = self.omega = 0.0
                self.mode = 'confirming target tag'
                self._enter('measure', now)
            elif self._turn_to_heading(heading, dt, min(0.25, p['w_max'])):
                self.scan_direction *= -1
                self._enter('measure', now)
        elif self.state == 'turn':
            self.mode = 'turning to staging point' if self.next_after_turn == 'drive_stage' else 'aligning to tag'
            if self._turn_toward(self.target, dt):
                if self.next_after_turn == 'drive_final':
                    self.target = self._point_before_tag(p['stop_distance'])
                self._enter(self.next_after_turn, now)
        elif self.state == 'drive_stage':
            self.mode = 'driving to staging point (blind)'
            if self._drive_to(self.target, dt):
                self._enter('remeasure', now)
        elif self.state == 'drive_final':
            self.mode = 'final approach (blind)'
            if self._drive_to(self.target, dt):
                self.arrived = True
                self._enter('arrived', now)
        elif self.state == 'arrived':
            self._stop(dt)
            self.mode = 'ARRIVED'
            fresh = [s for s in self.samples if now - s[0] <= p['measure_window']]
            self.samples = fresh
            far = [s for s in fresh if math.hypot(s[1] - self._camera_xy()[0], s[2] - self._camera_xy()[1])
                   > p['stop_distance'] + p['restart_distance']]
            if len(far) >= p['measure_frames']:
                self.arrived = False
                self.tag = None
                self._enter('measure', now)
        return self.Vc, self.omega


STAGED_DEFAULTS = {
    # m, camera lens to tag at the staging (re-measure) point. 25 cm: the camera sees ~8 cm
    # above/below its centre there, so the tag 3.5 cm above the camera axis still fits (at
    # 20 cm it was cut off, 2026-12-10). The ~22 cm blind final leg carries the odometry
    # error (5% wheel error -> ~1 cm); the arm's pick corrects for it via tag_in_robot.
    'approach_distance': 0.25,
    'skip_margin': 0.05,        # m; closer than approach_distance + this: skip the staging leg
    'measure_frames': 5,        # sightings needed for a fix
    'measure_window': 1.5,      # s; only sightings this recent count
    'measure_spread': 0.03,     # m; all sightings within this of the median, else keep looking
    'measure_settle': 0.4,      # s after stopping before images count (blur, latency)
    'turn_tolerance': 0.03,     # rad (~1.7 deg)
    'kp_turn': 2.0,             # rad/s per rad
    'w_min': 0.15,              # rad/s; slower turns stall in the wheel deadband
    'kp_drive': 1.0,            # m/s per m remaining
    'v_min': 0.03,              # m/s
    'k_heading': 2.0,           # rad/s per rad while driving (odometry steering)
    'position_tolerance': 0.005,  # m
    'restart_distance': 0.10,   # m; after ARRIVED, tag seen this much farther -> start over
    'startup_scan_degrees': 0.0,  # 0 holds position, positive is the angle on each side
}


DEFAULTS = {
    'approach': 'staged',  # 'staged' (look, then drive blind) or 'continuous' (FollowController)
    **STAGED_DEFAULTS,
    'target_id': 5,
    'stop_distance': 0.05, # m, camera-to-tag distance to stop at
    'stop_tolerance': 0.01, # m
    'heading_tolerance': 0.05, # rad (~3 deg)
    'lateral_tolerance': 0.015, # m; also "centered" if the target is this close to the camera axis
    'steer_gain': 2.0, # rad/s per rad of heading error while driving (0 = drive straight)
    'settle_time': 0.3, # s inside tolerance before "arrived"
    # Distance PID (output: forward speed m/s)
    'kp_dist': 0.8, 'ki_dist': 0.1, 'kd_dist': 0.05, 'i_limit_dist': 0.5,
    # Heading PID (output: turn rate rad/s)
    'kp_head': 2.0, 'ki_head': 0.2, 'kd_head': 0.1, 'i_limit_head': 0.5,
    # w_max 0.5: at 1.0 rad/s the C270 image blurs and the target is lost mid-turn
    'v_max': 0.10, 'v_max_reverse': 0.05, 'w_max': 0.5,
    'a_max': 0.3, 'alpha_max': 3.0,
    # Camera mount & timing
    'cam_offset_fwd': 0.0, # m, camera ahead of wheel axle midpoint
    'cam_offset_left': 0.0, # m, camera left of center
    'camera_latency': 0.15, # s, image capture -> /aruco message (measure it!)
    # Goal estimate
    'goal_filter': 0.3, # 0..1, weight of each new sighting
    'goal_jump_reset': 0.5, # m; a sighting this far off replaces the goal (tag moved)
    # Tag loss handling
    'lost_timeout': 0.5, # seconds without a target sighting before stopping
    'search_omega': 0.0, # rad/s CCW spin while no target is seen (0 = hold still)
    # Blind final approach (0 = off): if the target was last seen within blind_range (m),
    # keep driving to it on odometry for up to blind_timeout (s) after it disappears.
    # Off: the car only moves while it sees the tag. The 6.1 cm tag stops being detected
    # at ~9-10 cm, so with stop_distance below that the car stops where the tag is lost.
    'blind_range': 0.0,
    'blind_timeout': 0.0,
    # After ARRIVED: resume if the target moves this far / this much off-center (0 = never resume)
    'resume_distance': 0.06, # m
    'resume_heading': 0.15, # rad (~9 deg)
    # ROS
    'rate_hz': 20.0,
    'cmd_topic': '/cmd_vel',
    'odom_topic': '/odom',
    'odom_timeout': 0.5, # s; no /odom for this long -> dead-reckon from commands
}

# node
class ArucoFollower(Node):
    def __init__(self, node_name='aruco_follower', defaults=DEFAULTS):
        super().__init__(node_name)
        self.parameters = {name: self.declare_parameter(name, default).value for name, default in defaults.items()}
        self.mobrob_base = self.declare_parameter('mobrob_base', False).value
        route_file = self.declare_parameter('route_file', '').value
        self.route_enabled = bool(route_file)
        arm_pickup = self.declare_parameter('arm_pickup', False).value
        if arm_pickup and not self.route_enabled:
            raise ValueError('arm_pickup requires a route_file')
        self.arm_clients = {
            'arm_pickup': self.create_client(Trigger, '/xarm/pickup_at_tag4'),
            'arm_release': self.create_client(Trigger, '/xarm/release_at_tag5'),
        } if arm_pickup else {}
        self.arm_future = None
        if self.route_enabled:
            from mobrob.aruco_route import ArucoRoute, RouteLayout

            if not self.mobrob_base or self.parameters.get('approach') != 'staged':
                raise ValueError('route_file requires the mobrob base and staged approach')
            self.controller = ArucoRoute(self.parameters, RouteLayout.read(route_file), arm_pickup)
        elif self.parameters.get('approach', 'continuous') == 'staged':
            self.controller = StagedApproachController(self.parameters)
        else:
            self.controller = FollowController(self.parameters)
        self.require_encoder_odom = self.route_enabled or (
            isinstance(self.controller, StagedApproachController) and self.controller.startup_scan_angle > 0
        )
        self.subscribe_target()
        if self.mobrob_base:
            from geometry_msgs.msg import Pose2D
            from mobrob_interfaces.msg import ME439WheelSpeeds

            self.wheel_width = self.declare_parameter('wheel_width_model', 0.151).value
            self.msg_speeds = ME439WheelSpeeds()
            self.pub_wheel_speeds = self.create_publisher(ME439WheelSpeeds, '/wheel_speeds_desired', 1)
            self.sub_odom = self.create_subscription(Pose2D, '/robot_pose_estimated', self.mobrob_pose_cb, 1)
        else:
            self.pub_cmd_vel = self.create_publisher(Twist, self.parameters['cmd_topic'], 1)
            self.sub_odom = self.create_subscription(Odometry, self.parameters['odom_topic'], self.odom_cb, 10)
        self.last_odom = -1e9
        self.last_loop = time.monotonic()
        self.last_mode = None
        self.odom_source = None
        self.create_timer(1.0 / self.parameters['rate_hz'], self.control_loop)

    def subscribe_target(self):
        """Where target sightings come from. Subclasses (e.g. blob_follower) override this."""
        self.sub_aruco = self.create_subscription(String, '/aruco', self.aruco_cb, 1)
        # One-line status, drawn into the camera monitor image by aruco.py.
        self.pub_aruco_status = self.create_publisher(String, '/aruco_follower/status', 1)
        # Pause tag detection while driving blind (saves CPU for wheel_control).
        from example_interfaces.msg import Bool
        self.Bool = Bool
        self.pub_camera_enable = self.create_publisher(Bool, '/aruco/enable', 1)
        self.camera_enable_sent = (None, -1e9)
        # Where the follower thinks the tag is, relative to the robot, once ARRIVED (for the
        # arm's pick: xarmrob pick). Pose2D x forward, y left (m) from the wheel-axle midpoint.
        from geometry_msgs.msg import Pose2D
        self.Pose2D = Pose2D
        self.pub_tag_in_robot = self.create_publisher(Pose2D, '/aruco_follower/tag_in_robot', 1)
        if self.route_enabled:
            self.get_logger().info('Navigation route: tag 4, straight reverse, then tag 5.')
            return
        how = (f"look, then drive blind via a point {self.parameters['approach_distance']} m out"
               if self.parameters.get('approach') == 'staged' else 'continuous tracking')
        self.get_logger().info(
            f"Following tag {self.parameters['target_id']} ({how}), "
            f"stop with the camera {self.parameters['stop_distance']} m from it.")

    def mobrob_pose_cb(self, msg):
        # Rotate mobrob's +y-forward world into the follower's +x-forward world.
        now = time.monotonic()
        self.controller.pose.set_from_odom(msg.y, -msg.x, msg.theta, now)
        self.last_odom = now

    def odom_cb(self, odom_msg_in):
        now = time.monotonic()
        position = odom_msg_in.pose.pose.position
        self.controller.pose.set_from_odom(position.x, position.y, yaw_from_quaternion(odom_msg_in.pose.pose.orientation), now)
        self.last_odom = now
    def aruco_cb(self, aruco_msg_in):
        tag_locs = parse_aruco(aruco_msg_in.data)
        target_id = self.controller.target_id if self.route_enabled else self.parameters['target_id']
        if target_id in tag_locs:
            x, _, z = tag_locs[target_id][:3]
            self.controller.tag_seen(x, z, time.monotonic())

    def poll_arm_action(self, now):
        client = self.arm_clients.get(self.controller.phase)
        if client is None:
            return
        try:
            if self.arm_future is None:
                if client.service_is_ready():
                    self.arm_future = client.call_async(Trigger.Request())
            elif self.arm_future.done():
                result = self.arm_future.result()
                self.arm_future = None
                self.controller.finish_arm_action(now, result.success, result.message)
        except Exception as exc:
            self.controller.finish_arm_action(now, False, f'xArm service failed: {exc}')

    def control_loop(self):
        now = time.monotonic()
        dt = now - self.last_loop
        self.last_loop = now
        # Odometry source: real /odom if it's arriving, otherwise dead-reckon our own commands
        have_odom = (now - self.last_odom) < self.parameters['odom_timeout']
        pose_topic = '/robot_pose_estimated' if self.mobrob_base else self.parameters['odom_topic']
        src = pose_topic if have_odom else ('waiting for odometry' if self.require_encoder_odom
                                           else 'command dead-reckoning')
        if src != self.odom_source:
            self.get_logger().info(f'Odometry source: {src}')
            self.odom_source = src
        if self.route_enabled:
            if (self.arm_clients and self.controller.start_heading is None
                    and not all(client.service_is_ready() for client in self.arm_clients.values())):
                Vc, omega = 0.0, 0.0
                mode = 'Waiting for the xArm startup pose'
            else:
                Vc, omega = self.controller.step(dt, now, have_odom)
                self.poll_arm_action(now)
                mode = self.controller.mode
        elif self.require_encoder_odom and (not have_odom or dt >= self.parameters['odom_timeout']):
            self.controller.Vc = self.controller.omega = 0.0
            Vc, omega = 0.0, 0.0
            mode = 'Waiting for encoder odometry'
        else:
            if not have_odom:
                self.controller.pose.dead_reckon(self.controller.Vc, self.controller.omega, dt, now)
            Vc, omega = self.controller.step(dt, now)
            mode = 'ARRIVED' if self.controller.arrived else self.controller.mode
        if mode == 'searching' and self.parameters['search_omega'] == 0.0:
            mode = 'NO TAG - stopped'
        if mode != self.last_mode:
            seen = self.controller.last_seen_dist
            where = f' (tag last seen {seen * 100:.1f} cm from camera)' if seen != float('inf') else ''
            self.get_logger().info(f'Mode: {mode}{where}')
            self.last_mode = mode
        self.send_command(Vc, omega)
        if hasattr(self, 'pub_camera_enable'):
            want = getattr(self.controller, 'wants_camera', True)
            if want != self.camera_enable_sent[0] or now - self.camera_enable_sent[1] > 1.0:
                self.pub_camera_enable.publish(self.Bool(data=bool(want)))
                self.camera_enable_sent = (want, now)
        if hasattr(self, 'pub_aruco_status'):
            text = mode
            if self.controller.distance_error is not None:
                stop_distance = self.controller.parameters['stop_distance']
                cam_dist = self.controller.distance_error + stop_distance
                text += f' | camera->tag {cam_dist * 100:.1f} cm | v {Vc * 100:.1f} cm/s'
            self.pub_aruco_status.publish(String(data=text))
        if hasattr(self, 'pub_tag_in_robot') and self.controller.arrived:
            tag = getattr(self.controller, 'tag_in_robot', lambda: None)()
            if tag is not None:
                self.pub_tag_in_robot.publish(self.Pose2D(x=float(tag[0]), y=float(tag[1]),
                                                          theta=float(math.atan2(tag[1], tag[0]))))
    def send_command(self, Vc, omega):
        if self.mobrob_base:
            self.msg_speeds.v0 = Vc - omega * self.wheel_width / 2
            self.msg_speeds.v1 = Vc + omega * self.wheel_width / 2
            self.pub_wheel_speeds.publish(self.msg_speeds)
            return
        msg_cmd_vel = Twist()
        msg_cmd_vel.linear.x = float(Vc)
        msg_cmd_vel.angular.z = float(omega)
        self.pub_cmd_vel.publish(msg_cmd_vel)
    def stop(self):
        self.send_command(0.0, 0.0)

def main(args=None):
    rclpy.init(args=args)
    node = ArucoFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
