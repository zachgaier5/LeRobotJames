"""Give the xArm a small, ten-second shimmy around its startup pose."""

import math
import time

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState


DURATION = 10.0
JOINT_NAMES = [
    'base_joint', 'shoulder_joint', 'elbow_joint', 'forearm_joint',
    'wrist_joint', 'fingers_joint', 'gripper',
]
AMPLITUDES = (0.30, 0.10, 0.14, 0.25, 0.18, 0.30, 0.0)


def dance_pose(elapsed, startup):
    """Ease into a shimmy, bob and wrist wave, then return exactly home."""
    if elapsed <= 0.0 or elapsed >= DURATION:
        return list(startup)
    envelope = math.sin(math.pi * elapsed / DURATION) ** 2
    beat = 2.0 * math.pi * 0.4 * elapsed
    offsets = (
        math.sin(beat), math.sin(2.0 * beat), -math.sin(2.0 * beat),
        math.cos(beat), math.cos(2.0 * beat), math.sin(2.0 * beat), 0.0,
    )
    return [
        home + envelope * amplitude * offset
        for home, amplitude, offset in zip(startup, AMPLITUDES, offsets)
    ]


class Dance(Node):
    """Publish one dance through the existing calibrated arm controller."""

    def __init__(self):
        """Load calibrated poses and wait for the controller before dancing."""
        super().__init__('dance')
        self.startup = self.declare_parameter(
            'joint_startup_angs_base_to_tip',
            [0.0, -1.5707, 1.5707, 0.0, 0.0, 0.0, 0.0],
        ).value
        minimums = self.declare_parameter(
            'angle_mins_0_to_6',
            [-2.62, -3.14, 0.0, -1.92, -1.75, -1.92, 0.0],
        ).value
        maximums = self.declare_parameter(
            'angle_maxs_0_to_6',
            [2.62, 0.0, 3.14, 1.92, 1.75, 1.92, 1.57],
        ).value
        if any(len(v) != 7 for v in (self.startup, minimums, maximums)):
            raise ValueError(
                'Dance requires seven startup angles and joint limits.')
        for home, amplitude, low, high in zip(
                self.startup, AMPLITUDES, minimums, maximums):
            if not all(math.isfinite(value) for value in (home, low, high)):
                raise ValueError('Dance angles and limits must be finite.')
            if home - amplitude < low or home + amplitude > high:
                raise ValueError(
                    'Dance would exceed configured joint angle limits.')
        frequency = self.declare_parameter('command_frequency', 20).value
        if not math.isfinite(frequency) or frequency <= 0:
            raise ValueError('command_frequency must be finite and positive.')
        self.period = 1.0 / frequency
        self.publisher = self.create_publisher(
            JointState, '/joint_angles_desired', 1)
        self.subscription = self.create_subscription(
            JointState, '/joint_states', self.controller_ready, 1)
        self.created_at = time.monotonic()
        self.ready_at = None
        self.started_at = None
        self.finished_at = None
        self.done = False
        self.timer = self.create_timer(self.period, self.update)
        self.get_logger().info('Waiting for the arm controller to settle...')

    def controller_ready(self, message):
        """Allow one second for the controller's startup move to settle."""
        if self.ready_at is None and len(message.position) == 7:
            self.ready_at = time.monotonic() + 1.0

    def update(self):
        """Stream the dance once, then leave the controller holding home."""
        now = time.monotonic()
        if self.started_at is None:
            if (self.ready_at is None or now < self.ready_at
                    or self.publisher.get_subscription_count() == 0):
                if now - self.created_at > 10.0:
                    raise RuntimeError(
                        'Arm controller did not become ready in 10 seconds.')
                return
            self.started_at = now
            self.get_logger().info(
                'Dancing for 10 seconds: shimmy, bob, wiggle!')

        elapsed = now - self.started_at
        message = JointState()
        message.name = JOINT_NAMES
        message.position = dance_pose(elapsed, self.startup)
        message.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(message)
        if elapsed >= DURATION:
            if self.finished_at is None:
                self.finished_at = now
            # Repeat home briefly so the controller applies the final pose
            # before this publisher exits. Keep servo torque enabled.
            if now - self.finished_at >= max(0.25, 3.0 * self.period):
                self.done = True
                self.timer.cancel()
                self.get_logger().info(
                    'Dance complete! Holding the startup pose.')


def main(args=None):
    """Run the dance publisher until its single routine finishes."""
    rclpy.init(args=args)
    node = None
    try:
        node = Dance()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
