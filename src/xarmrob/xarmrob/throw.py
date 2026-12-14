"""Throw a light ball forward with the xArm, catapult style (no camera, no aiming).

The arm moves slowly to a COCKED pose (leaning back, gripper pointing back and slightly up),
you put the ball in a small cup held by the gripper, then the arm swings to the RELEASE pose
in one fast move of throw_ms milliseconds. The ball flies off when the arm stops.
Shorter throw_ms = faster swing = farther throw. Tune it until the ball lands ~30 cm away.

  ros2 run xarmrob throw                    # talks to the arm over USB
  ros2 run xarmrob throw --dry-run          # prints the servo commands only
  ros2 run xarmrob throw --throw-ms 500

Do NOT run command_xarm (or any xarm launch) at the same time: both would use the USB link.
Keep hands and faces out of the swing: the arm moves as fast as its servos allow.

At the prompt:
  Enter         throw at the current speed
  350           set throw_ms to 350 and throw
  g 0.8         set the gripper angle (rad) to grip the cup
  h             go to the home pose
  q             go home and quit
After each throw you can type how far the ball went (cm); it is logged to
~/ros2_ws/throw_log.csv (throw_ms, distance) for tuning and later aiming.
"""
import argparse
import csv
import os
import time
from pathlib import Path

import yaml

JOINTS = ['base', 'shoulder', 'elbow', 'forearm', 'wrist', 'fingers', 'gripper']

# Joint angles (rad), base to gripper, same convention as command_xarm / robot_xarm_info.yaml:
# shoulder -1.57 = upper arm straight up, more negative = leaning back;
# elbow 0 = forearm in line with the upper arm; wrist + = tip down.
DEFAULT_HOME = [0.0, -1.5707, 1.5707, 0.0, 0.0, 0.0, 0.0]   # arm straight up
# Resting pose set by hand in `ros2 run xarmrob teach` (command: rest). Used as HOME by
# teach, pick and throw. Delete the file (or `rest default` in teach) to go back to straight up.
REST_FILE = Path.home() / 'ros2_ws' / 'rest_pose.yaml'


def load_rest(path=REST_FILE):
    """The saved resting pose (7 joint angles), or DEFAULT_HOME if none / unreadable."""
    try:
        ang = [float(a) for a in yaml.safe_load(Path(path).read_text())['angles']]
        if len(ang) == 7:
            return ang
    except Exception:
        pass
    return list(DEFAULT_HOME)


def save_rest(angles, path=REST_FILE):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump({'angles': [round(float(a), 4) for a in angles]}))


HOME = load_rest()
COCKED = [0.0, -2.3, 0.1, 0.0, -0.6, 0.0, 0.0]    # leaning back ~40 deg, gripper pointing back
RELEASE = [0.0, -1.2, 0.5, 0.0, 0.3, 0.0, 0.0]    # swung forward, forearm ~40 deg above level

SLOW_MS = 1500          # duration of the slow positioning moves
MIN_THROW_MS = 100      # servos can't go faster than ~0.2 s per 60 deg anyway


def load_calibration(path=None):
    """Read the arm calibration (the same file command_xarm uses)."""
    if path is None:
        try:
            from ament_index_python.packages import get_package_share_directory
            path = Path(get_package_share_directory('xarmrob')) / 'config' / 'robot_xarm_info.yaml'
        except Exception:
            path = Path(__file__).resolve().parents[1] / 'config' / 'robot_xarm_info.yaml'
    params = yaml.safe_load(Path(path).read_text())['/**']['ros__parameters']
    return params


def angles_to_commands(angles, cal):
    """Joint angles (rad) -> bus servo commands, exactly like command_xarm.ang_rad_to_cmd.

    Raises ValueError if any angle or command is outside the configured limits.
    """
    if len(angles) != 7:
        raise ValueError('need 7 joint angles (base to gripper)')
    cmds = []
    for i, ang in enumerate(angles):
        if not cal['angle_mins_0_to_6'][i] <= ang <= cal['angle_maxs_0_to_6'][i]:
            raise ValueError(f'{JOINTS[i]} angle {ang:.2f} rad outside limits')
        cmd = int((ang - cal['reference_angles_0_to_6'][i])
                  * cal['calibration_gains_rad_to_cmd_0_to_6'][i]
                  * cal['calibration_signs_rad_to_cmd_0_to_6'][i]
                  + cal['reference_commands_0_to_6'][i])
        if not cal['command_mins_0_to_6'][i] <= cmd <= cal['command_maxs_0_to_6'][i]:
            raise ValueError(f'{JOINTS[i]} command {cmd} outside limits')
        cmds.append(cmd)
    return cmds


class Thrower:
    """Sequences the arm moves. `arm` is an xarm.Controller (or a fake with setPosition)."""

    def __init__(self, arm, cal, gripper=0.0, sleep=time.sleep):
        self.arm = arm
        self.cal = cal
        self.ids = cal['bus_servo_IDs_base_to_tip']
        self.gripper = gripper
        self.sleep = sleep
        for pose in (HOME, COCKED, RELEASE):  # fail before moving anything
            angles_to_commands(self.with_gripper(pose), cal)

    def with_gripper(self, pose):
        return list(pose[:6]) + [self.gripper]

    def move(self, pose, duration_ms):
        cmds = angles_to_commands(self.with_gripper(pose), self.cal)
        self.arm.setPosition([[sid, cmd] for sid, cmd in zip(self.ids, cmds)],
                             duration=int(duration_ms))
        self.sleep(duration_ms / 1000.0)

    def home(self):
        self.move(HOME, SLOW_MS)

    def cock(self):
        self.move(COCKED, SLOW_MS)

    def set_gripper(self, angle):
        angles_to_commands(self.with_gripper(COCKED)[:6] + [angle], self.cal)  # check limits
        self.gripper = angle
        self.move(COCKED, 500)

    def throw(self, throw_ms):
        throw_ms = max(MIN_THROW_MS, int(throw_ms))
        self.move(RELEASE, throw_ms)
        self.sleep(0.5)          # let the ball go and the arm settle
        self.cock()              # back, slowly, ready for the next ball
        return throw_ms


class PrintArm:
    """Dry run: print what would be sent to the servos."""

    def setPosition(self, servos, duration=1000, wait=False):
        print(f'  setPosition {servos} duration={duration} ms')


def log_throw(throw_ms, distance_cm, path=Path.home() / 'ros2_ws' / 'throw_log.csv'):
    new = not path.exists()
    with path.open('a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(['time', 'throw_ms', 'distance_cm'])
        w.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), throw_ms, distance_cm])


def main(args=None):
    parser = argparse.ArgumentParser(description='Catapult-style ball throw with the xArm.')
    parser.add_argument('--dry-run', action='store_true', help='print commands, no USB')
    parser.add_argument('--throw-ms', type=int, default=700,
                        help='swing duration in ms (shorter = farther), default 700 (gentle)')
    parser.add_argument('--gripper', type=float, default=0.0, help='gripper angle (rad)')
    opts, _ = parser.parse_known_args(args)  # ignore --ros-args from ros2 run

    cal = load_calibration()
    if opts.dry_run:
        arm = PrintArm()
    else:
        import xarm
        try:
            arm = xarm.Controller('USB')
        except Exception as e:
            print(f'Cannot open the xArm over USB ({e}). Is command_xarm running? Stop it first.')
            return
    thrower = Thrower(arm, cal, gripper=opts.gripper)
    throw_ms = max(MIN_THROW_MS, opts.throw_ms)

    print('Moving home, then to the cocked pose. KEEP CLEAR of the arm.')
    thrower.home()
    thrower.cock()
    try:
        while True:
            cmd = input(f'\nLoad the ball. Enter = throw ({throw_ms} ms), number = new ms, '
                        'g ANGLE = gripper, h = home, q = quit: ').strip().lower()
            if cmd == 'q':
                break
            if cmd == 'h':
                thrower.home()
                input('At home. Enter to go back to the cocked pose: ')
                thrower.cock()
                continue
            if cmd.startswith('g'):
                try:
                    thrower.set_gripper(float(cmd[1:]))
                except ValueError as e:
                    print(f'Not changed: {e}')
                continue
            if cmd:
                try:
                    throw_ms = max(MIN_THROW_MS, int(cmd))
                except ValueError:
                    print('Type a number of milliseconds, g ANGLE, h or q.')
                    continue
            print(f'Throwing in 1 s ({throw_ms} ms swing)...')
            time.sleep(1.0)
            thrower.throw(throw_ms)
            dist = input('How far did it go (cm)? Enter to skip: ').strip()
            if dist:
                try:
                    log_throw(throw_ms, float(dist))
                    print('Logged to ~/ros2_ws/throw_log.csv')
                except ValueError:
                    print('Not a number, not logged.')
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        print('Going home.')
        try:
            thrower.home()
        except Exception as e:
            print(f'Could not go home: {e}')


if __name__ == '__main__':
    main()
