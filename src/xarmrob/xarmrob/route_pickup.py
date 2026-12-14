"""Replay the taught pickup and release using the xArm's raw servo commands."""

from xarmrob.dance import DURATION, dance_pose
from xarmrob.throw import angles_to_commands, load_calibration


GRASP = (470, 315, 584, 468, 678, 500, 549)
CARRY = (540, 366, 461, 486, 682, 522, 586)


class TaughtPickup:
    def __init__(self, arm, calibration):
        self.arm = arm
        self.calibration = calibration
        self.ids = calibration['bus_servo_IDs_base_to_tip']
        self.startup = calibration['bus_servo_startup_cmds_base_to_tip']
        self.open_gripper = self.startup[6]
        self.approach = (*GRASP[:6], self.open_gripper)
        for pose in (self.startup, self.approach, GRASP, CARRY):
            minima = list(calibration['command_mins_0_to_6'])
            if (pose is GRASP or pose is self.approach) and pose[1] == 74:
                # The taught slider pose uses shoulder command 74 outside the general IK limits.
                minima[1] = min(minima[1], 74)
            if len(pose) != len(self.ids) or any(
                not low <= command <= high for command, low, high in zip(
                    pose, minima, calibration['command_maxs_0_to_6'], strict=True,
                )
            ):
                raise ValueError('A taught pickup pose is outside the calibrated servo limits')

    def home(self):
        self.arm.setPosition([list(pair) for pair in zip(self.ids, self.startup)],
                             duration=2000, wait=True)

    def pick_and_lift(self):
        self.arm.setPosition([list(pair) for pair in zip(self.ids, self.approach)],
                             duration=2500, wait=True)
        self.arm.setPosition([[self.ids[6], GRASP[6]]], duration=1000, wait=True)
        self.arm.setPosition([list(pair) for pair in zip(self.ids, CARRY)],
                             duration=2500, wait=True)

    def release(self):
        self.arm.setPosition([[self.ids[6], self.open_gripper]], duration=1000, wait=True)

    def dance(self, running):
        startup_angles = self.calibration['joint_startup_angs_base_to_tip']
        frames = round(DURATION / 0.1)
        poses = [angles_to_commands(dance_pose(DURATION * frame / frames, startup_angles),
                                    self.calibration) for frame in range(1, frames)]
        self.home()
        for pose in (*poses, self.startup):
            if not running():
                return
            commands = (*pose[:6], self.open_gripper)
            self.arm.setPosition([list(pair) for pair in zip(self.ids, commands)],
                                 duration=70, wait=True)


def serve_pickup(dry_run):
    import rclpy
    from example_interfaces.srv import Trigger
    from rclpy.executors import ExternalShutdownException
    from xarmrob.throw import PrintArm

    rclpy.init()
    node = rclpy.create_node('route_pickup')
    try:
        if dry_run:
            arm = PrintArm()
        else:
            import xarm
            arm = xarm.Controller('USB')
        pickup = TaughtPickup(arm, load_calibration())
        pickup.home()
        state = 'ready'
        dance_timer = None

        def run_pickup(request, response):
            nonlocal state
            if state != 'ready':
                response.message = 'Pickup already attempted. Restart the route to try again.'
                return response
            state = 'pickup failed'
            try:
                pickup.pick_and_lift()
            except Exception as exc:
                response.message = f'xArm pickup failed: {exc}'
                node.get_logger().error(response.message)
            else:
                state = 'carrying'
                response.success = True
                response.message = 'xArm pickup finished in the taught carry pose'
                node.get_logger().info(response.message)
            return response

        def dance_after_release():
            dance_timer.cancel()
            node.get_logger().info('Starting the xArm dance after release')
            try:
                pickup.dance(rclpy.ok)
            except Exception as exc:
                node.get_logger().error(f'xArm dance failed: {exc}')
            else:
                if rclpy.ok():
                    node.get_logger().info('xArm dance complete')

        def release_ball(request, response):
            nonlocal state, dance_timer
            if state != 'carrying':
                response.message = 'xArm release requires a completed pickup'
                return response
            state = 'release failed'
            try:
                pickup.release()
            except Exception as exc:
                response.message = f'xArm release failed: {exc}'
                node.get_logger().error(response.message)
            else:
                state = 'released'
                response.success = True
                response.message = 'xArm gripper opened at tag 5'
                node.get_logger().info(response.message)
                dance_timer = node.create_timer(0.01, dance_after_release)
            return response

        node.create_service(Trigger, '/xarm/pickup_at_tag4', run_pickup)
        node.create_service(Trigger, '/xarm/release_at_tag5', release_ball)
        node.get_logger().info('xArm at startup pose. Waiting for tag 4 arrival.')
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
