#! /usr/bin/python3
"""Drive to the red ball seen by blob_tracker and stop stop_distance (5 cm) in front of it.

stop_distance is the gap between the FRONT of the car and the object. camera_to_front is how
far the front bumper sticks out ahead of the camera lens (measure it; 0 if the lens is the
frontmost point), so the camera stops at stop_distance + camera_to_front from the object.

Same controller as aruco_follower (odometry-anchored goal + heading/distance PIDs), with
these differences:
  * target comes from /blob (geometry_msgs/PointStamped, camera frame) instead of /aruco
  * nothing seen -> the car holds still (no search spin)
  * between camera frames the goal is held in the odometry frame, so the car keeps
    tracking it smoothly; after lost_timeout without a sighting it stops
  * BLIND FINAL APPROACH: close up the object fills the whole image and can't be measured
    (the 4.45 cm ball fills the frame at ~6 cm). If it was last seen within blind_range,
    the car keeps driving to the remembered position on wheel odometry and stops there.
  * after ARRIVED it starts again if the object moves (resume_distance / resume_heading)

Publishes (every control loop, 20 Hz)
  /blob/robot            geometry_msgs/PointStamped: the object relative to the CAR, frame
                         'base_link' = center between the drive wheels, x = forward, y = left,
                         meters. Kept up to date from odometry between camera frames and while
                         the object is too close to see. Silent when no object is known.
  /blob_follower/status  example_interfaces/String - shown in the camera monitor.
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from example_interfaces.msg import String
from geometry_msgs.msg import PointStamped

from mobrob.aruco_follower import ArucoFollower, DEFAULTS

BLOB_DEFAULTS = dict(
    DEFAULTS,
    approach='continuous',  # tracks the ball continuously (FollowController)
    stop_distance=0.05,     # m, gap between the car's FRONT and the object to stop at
    stop_tolerance=0.01,    # m
    lateral_tolerance=0.015,  # m, close up: centered if within 1.5 cm sideways
    steer_gain=2.0,         # steer while driving instead of stop-and-turn
    w_max=0.5,              # rad/s; at 1.0 the image blurred and the ball jumped ~50 px
                            # per frame (~16 fps), so the tracker kept losing it mid-turn
    search_omega=0.0,       # do NOT move when the object isn't seen
    lost_timeout=0.5,       # s without a sighting -> stop (unless blind approach applies)
    blind_range=0.35,       # m, last seen this close -> may finish the approach blind
    blind_timeout=10.0,     # s, give up the blind approach after this long
    resume_distance=0.06,   # m, object moved this far after arriving -> follow again
    resume_heading=0.15,    # rad (~9 deg), object moved sideways this much -> follow again
)


class BlobFollower(ArucoFollower):
    def __init__(self):
        super().__init__('blob_follower', BLOB_DEFAULTS)
        self.camera_to_front = self.declare_parameter('camera_to_front', 0.0).value
        self.gap = self.parameters['stop_distance']
        # The controller measures from the camera lens; the shared dict is the controller's.
        self.parameters['stop_distance'] = self.gap + self.camera_to_front
        self.get_logger().info(
            f'Following red ball: stop with the car front {self.gap * 100:.1f} cm from it '
            f'(camera {self.parameters["stop_distance"] * 100:.1f} cm from it).')
        self.pub_status = self.create_publisher(String, '/blob_follower/status', 1)
        self.status_msg = String()
        self.pub_robot = self.create_publisher(PointStamped, '/blob/robot', 1)

    def subscribe_target(self):
        self.sub_blob = self.create_subscription(PointStamped, '/blob', self.blob_cb, 1)

    def blob_cb(self, msg):
        self.controller.tag_seen(msg.point.x, msg.point.z, time.monotonic())

    def control_loop(self):
        super().control_loop()
        c = self.controller
        mode = 'ARRIVED' if c.arrived else c.mode
        if c.goal is None or c.distance_error is None:
            self.status_msg.data = f'{mode}'
        else:
            # Object relative to the car now: goal (odom frame) minus current pose (odometry).
            dx, dy = c.goal[0] - c.pose.x, c.goal[1] - c.pose.y
            cos_t, sin_t = math.cos(c.pose.theta), math.sin(c.pose.theta)
            msg = PointStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.point.x = cos_t * dx + sin_t * dy   # forward
            msg.point.y = -sin_t * dx + cos_t * dy  # left
            self.pub_robot.publish(msg)
            gap = c.distance_error + self.gap  # current front-of-car to object distance
            self.status_msg.data = (f'{mode} | car->obj fwd {msg.point.x * 100:.1f} '
                                    f'left {msg.point.y * 100:+.1f} cm | gap {gap * 100:.1f} cm')
            self.get_logger().info(
                f'object rel. car: forward {msg.point.x:.3f} m, left {msg.point.y:+.3f} m, '
                f'gap {gap:.3f} m [{mode}]', throttle_duration_sec=0.5)
        self.pub_status.publish(self.status_msg)


def main(args=None):
    rclpy.init(args=args)
    node = BlobFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
