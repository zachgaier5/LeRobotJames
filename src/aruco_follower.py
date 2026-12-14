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

DEFAULTS = {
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
        self.controller = FollowController(self.parameters)
        self.mobrob_base = self.declare_parameter('mobrob_base', False).value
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
        self.pub_status = self.create_publisher(String, '/aruco_follower/status', 1)
        self.get_logger().info(
            f"Following tag {self.parameters['target_id']}, stop at {self.parameters['stop_distance']} m.")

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
        if self.parameters['target_id'] in tag_locs:
            trans_vec = tag_locs[self.parameters['target_id']][:3]
            self.controller.tag_seen(trans_vec[0], trans_vec[2], time.monotonic())
    def control_loop(self):
        now = time.monotonic()
        dt = now - self.last_loop
        self.last_loop = now
        # Odometry source: real /odom if it's arriving, otherwise dead-reckon our own commands
        have_odom = (now - self.last_odom) < self.parameters['odom_timeout']
        pose_topic = '/robot_pose_estimated' if self.mobrob_base else self.parameters['odom_topic']
        src = pose_topic if have_odom else 'command dead-reckoning'
        if src != self.odom_source:
            self.get_logger().info(f'Odometry source: {src}')
            self.odom_source = src
        if not have_odom:
            self.controller.pose.dead_reckon(self.controller.Vc, self.controller.omega, dt, now)
        Vc, omega = self.controller.step(dt, now)
        mode = 'ARRIVED' if self.controller.arrived else self.controller.mode
        if mode == 'searching' and self.parameters['search_omega'] == 0.0:
            mode = 'NO TAG - stopped'
        if mode != self.last_mode:
            self.get_logger().info(f'Mode: {mode}')
            self.last_mode = mode
        self.send_command(Vc, omega)
        if hasattr(self, 'pub_status'):
            text = mode
            if self.controller.distance_error is not None:
                cam_dist = self.controller.distance_error + self.parameters['stop_distance']
                text += f' | camera->tag {cam_dist * 100:.1f} cm | v {Vc * 100:.1f} cm/s'
            self.pub_status.publish(String(data=text))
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
