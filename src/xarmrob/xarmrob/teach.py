"""Teach the xArm by hand and play it back: record labelled poses (t1, t2, ...), replay them.

  ros2 run xarmrob teach                 # start at home, teach / play at the prompt
  ros2 run xarmrob teach --play          # play the saved poses right away
  ros2 run xarmrob teach --slow 3        # slower playback (default 2, 1 = fastest)
  ros2 run xarmrob teach --dry-run       # no USB, prints the servo commands

Poses are joint angles, saved to ~/ros2_ws/teach_poses.yaml (kept between runs). No camera:
playback repeats exactly what you taught, so the car must stop in the same place.

Do NOT run command_xarm or `pick` at the same time: they share the USB link.

The wrist (up/down) servo cannot report its position, so it never goes limp: set it with
u / n. The gripper is set with o / c / g. Everything else you move by hand.

At the prompt (type, then Enter):
  free         arm goes limp (HOLD IT FIRST, it sags). Move it by hand.
  lock         arm holds where it is now
  rec t1       record the current pose under the label t1 (works while limp; re-using a
               label replaces that pose, keeping its place in the order)
  u / n        wrist up / down 10 deg (u 5 = 5 deg)
  + / -        close / open the gripper a little (0.1); + 0.05 = smaller step
  o / c        open / close the gripper           g 1.1   gripper angle (0 = open, 1.57 shut)
  list         show the recorded poses, in playback order
  del t1       delete a pose                      clear   delete all
  go t1        move to one pose
  play         play all poses in order            play t1 t3   only these, in this order
  rest         make the current pose the RESTING pose (home for teach, pick and throw)
  rest default back to the original resting pose (arm straight up)
  h            go to the resting pose                q       quit (arm rests first)
Playback: at each pose the arm moves first, then the gripper opens/closes to what was
recorded there. So to grab: record above the ball (open), at the ball (closed), lift (closed).
"""
import argparse
import time
from pathlib import Path

import yaml

from xarmrob.pick import DryArm, HOME, commands_to_angles, read_position
from xarmrob.throw import angles_to_commands, DEFAULT_HOME, load_calibration, save_rest

POSES_FILE = Path.home() / 'ros2_ws' / 'teach_poses.yaml'
JOINT_SPEED = 0.6       # rad/s of the fastest-moving joint during playback (before --slow)
MIN_MOVE_MS = 600
GRIP_MS = 800
WRIST = 4
GRIP = 6
LIMIT_SLACK = 0.1     # rad (~6 deg) past a joint limit that is taken as 'at the limit'


def move_ms(a, b, slow=1.0):
    """Duration so the joint that moves most goes at JOINT_SPEED / slow."""
    biggest = max(abs(x - y) for x, y in zip(a[:6], b[:6]))
    return int(max(MIN_MOVE_MS, 1000 * biggest / JOINT_SPEED) * slow)


class Teacher:
    """Hand-teach and replay. `arm` is an xarm.Controller or a fake."""

    def __init__(self, arm, cal, poses=None, slow=2.0, sleep=time.sleep):
        self.arm = arm
        self.cal = cal
        self.ids = [int(i) for i in cal['bus_servo_IDs_base_to_tip']]
        self.slow = float(slow)
        self.sleep = sleep
        self.angles = list(HOME)      # last known / commanded pose, 7 joints
        self.rest = list(HOME)        # resting pose that h / start / quit go to
        self.freed = []               # joint indices currently limp
        self.poses = dict(poses or {})   # label -> 7 angles; dict keeps the order

    # --- servo commands --------------------------------------------------------------
    def _send(self, joints, angles, ms):
        cmds = angles_to_commands(angles, self.cal)   # checks limits of all 7
        self.arm.setPosition([[self.ids[i], cmds[i]] for i in joints], duration=int(ms))
        self.sleep(ms / 1000.0)
        for i in joints:
            self.angles[i] = angles[i]

    def move_to(self, angles, ms=None):
        angles = list(angles)
        if self.freed:                 # limp: start timing from where the arm really is
            try:
                self.angles = self.read()
            except ValueError:
                ms = int(3000 * self.slow) if ms is None else ms
        ms = move_ms(self.angles, angles, self.slow) if ms is None else ms
        self._send(range(6), angles[:6] + [self.angles[GRIP]], ms)
        self.freed = []

    def home(self):
        self.move_to(self.rest[:6] + [self.angles[GRIP]], int(1500 * self.slow))

    def set_rest(self, angles=None):
        """Make the current pose (or `angles`) the resting pose, saved for teach/pick/throw."""
        self.rest = [round(float(a), 4) for a in (self.read() if angles is None else angles)]
        angles_to_commands(self.rest, self.cal)   # inside the limits?
        return self.rest

    def gripper(self, angle, ms=GRIP_MS):
        new = list(self.angles)
        new[GRIP] = float(angle)
        self._send([GRIP], new, ms * self.slow)

    def grip_step(self, delta):
        """Close (+) or open (-) the gripper a little, within its limits."""
        lo, hi = self.cal['angle_mins_0_to_6'][GRIP], self.cal['angle_maxs_0_to_6'][GRIP]
        self.gripper(min(hi, max(lo, self.angles[GRIP] + delta)), 300)

    def wrist(self, delta):
        new = list(self.angles)
        new[WRIST] += delta
        self._send([WRIST], new, 300)   # only the wrist: limp joints stay limp

    # --- hand teaching -------------------------------------------------------------------
    def free(self):
        """Limp every arm servo that can report its position. Returns the stiff joints."""
        self.freed = [i for i in range(6) if read_position(self.arm, self.ids[i]) is not None]
        if self.freed:
            self.arm.servoOff([self.ids[i] for i in self.freed])
        names = ['base', 'shoulder', 'elbow', 'forearm', 'wrist', 'fingers']
        return [names[i] for i in range(6) if i not in self.freed]

    def read(self):
        """Current pose: limp joints read from the servos, the others as commanded."""
        ang = list(self.angles)
        for i in self.freed:
            pos = read_position(self.arm, self.ids[i])
            if pos is None:
                raise ValueError(f'servo {self.ids[i]} did not answer, try again')
            cmd = [0] * 7
            cmd[i] = pos
            ang[i] = commands_to_angles(cmd, self.cal)[i]
            # Pushed by hand against an end stop reads a hair past the limit: use the limit.
            lo = self.cal['angle_mins_0_to_6'][i]
            hi = self.cal['angle_maxs_0_to_6'][i]
            if lo - LIMIT_SLACK <= ang[i] < lo:
                ang[i] = lo
            elif hi < ang[i] <= hi + LIMIT_SLACK:
                ang[i] = hi
        angles_to_commands(ang, self.cal)   # inside the limits?
        return ang

    def lock(self):
        ang = self.read()
        self._send(range(6), ang, 300)
        self.freed = []

    def record(self, label):
        self.poses[label] = [round(float(a), 4) for a in self.read()]
        return self.poses[label]

    # --- playback --------------------------------------------------------------------
    def go(self, label):
        pose = self.poses[label]
        self.move_to(pose)
        if abs(pose[GRIP] - self.angles[GRIP]) > 1e-3:
            self.gripper(pose[GRIP])

    def play(self, labels=None, on_pose=None):
        labels = list(self.poses) if not labels else labels
        missing = [lb for lb in labels if lb not in self.poses]
        if missing:
            raise ValueError(f'no pose called {", ".join(missing)}')
        for lb in labels:
            if on_pose:
                on_pose(lb)
            self.go(lb)

    # --- file ------------------------------------------------------------------------
    def save(self, path=POSES_FILE):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(yaml.safe_dump({'poses': [{'label': k, 'angles': v}
                                                  for k, v in self.poses.items()]},
                                       sort_keys=False))


def load_poses(path=POSES_FILE):
    if not path.exists():
        return {}
    data = yaml.safe_load(path.read_text()) or {}
    return {p['label']: list(p['angles']) for p in data.get('poses', [])}


def main(args=None):
    parser = argparse.ArgumentParser(description='Teach the xArm by hand, play it back.')
    parser.add_argument('--dry-run', action='store_true', help='print commands, no USB')
    parser.add_argument('--play', action='store_true', help='play the saved poses at start')
    parser.add_argument('--slow', type=float, default=2.0,
                        help='playback slow-down factor (1 = fastest), default 2')
    opts, _ = parser.parse_known_args(args)

    cal = load_calibration()
    if opts.dry_run:
        arm = DryArm()
    else:
        import xarm
        try:
            arm = xarm.Controller('USB')
        except Exception as e:
            print(f'Cannot open the xArm over USB ({e}). Is command_xarm or pick running?')
            return
    t = Teacher(arm, cal, poses=load_poses(), slow=max(0.5, opts.slow))
    if t.poses:
        print(f'Saved poses: {", ".join(t.poses)}  (play = all in order)')
    print('Moving home (gripper open). KEEP CLEAR of the arm.')
    t.gripper(0.0)
    t.home()
    show = lambda lb: print(f'  -> {lb}')  # noqa: E731
    try:
        if opts.play and t.poses:
            t.play(on_pose=show)
            print('Done.')
        while True:
            state = 'LIMP' if t.freed else 'holding'
            line = input(f'\n[{state}, wrist {t.angles[WRIST] * 57.3:+.0f} deg, '
                         f'grip {t.angles[GRIP]:.2f}, {len(t.poses)} poses] > ')
            parts = line.strip().split()
            if not parts:
                continue
            cmd, rest = parts[0].lower(), parts[1:]
            if len(cmd) > 1 and cmd[0] in 'ung+-':    # '+0.05', 'u5', 'g1.1' without a space
                try:
                    float(cmd[1:])
                    cmd, rest = cmd[0], [cmd[1:]] + rest
                except ValueError:
                    pass
            try:
                num = float(rest[0]) if rest and cmd in ('u', 'n', 'g', '+', '-') else None
                if cmd == 'q':
                    break
                elif cmd == 'free':
                    input('HOLD THE ARM with one hand (it will sag), then press Enter: ')
                    stiff = t.free()
                    print('Limp. Move it by hand; rec LABEL to record, lock to hold.')
                    if stiff:
                        print(f'  ({", ".join(stiff)} cannot report its position, stays '
                              'stiff: use u / n)')
                elif cmd == 'lock':
                    if not t.freed:
                        print('Already holding.')
                        continue
                    t.lock()
                    print('Holding, you can let go.')
                elif cmd == 'rec':
                    if not rest:
                        print('Give it a label: rec t1')
                        continue
                    new = rest[0] not in t.poses
                    t.record(rest[0])
                    t.save()
                    print(f'{"Recorded" if new else "Replaced"} {rest[0]} '
                          f'(gripper {t.angles[GRIP]:.2f}). Order: {", ".join(t.poses)}')
                elif cmd in ('u', 'n'):
                    step = 10.0 if num is None else num
                    t.wrist((-1 if cmd == 'u' else 1) * step * 3.14159 / 180)
                elif cmd in ('+', '-'):
                    step = 0.1 if num is None else abs(num)
                    t.grip_step(step if cmd == '+' else -step)
                elif cmd == 'o':
                    t.gripper(0.0)
                elif cmd == 'c':
                    t.gripper(0.9)
                elif cmd == 'g' and num is not None:
                    t.gripper(num)
                elif cmd == 'list':
                    for k, v in t.poses.items():
                        print(f'  {k:8s} grip {v[GRIP]:.2f}  joints '
                              + ' '.join(f'{a:+.2f}' for a in v[:6]))
                    if not t.poses:
                        print('  (none yet: free, move, rec t1)')
                elif cmd == 'del' and rest:
                    t.poses.pop(rest[0], None)
                    t.save()
                    print(f'Order: {", ".join(t.poses) or "(empty)"}')
                elif cmd == 'clear':
                    if input('Delete ALL poses? y/N: ').strip().lower() == 'y':
                        t.poses.clear()
                        t.save()
                elif cmd == 'go' and rest:
                    if rest[0] not in t.poses:
                        print(f'No pose called {rest[0]}.')
                        continue
                    t.go(rest[0])
                elif cmd == 'play':
                    if not t.poses:
                        print('Nothing recorded yet.')
                        continue
                    t.play(rest or None, on_pose=show)
                    print('Done.')
                elif cmd == 'rest':
                    if rest and rest[0].lower() == 'default':
                        t.set_rest(DEFAULT_HOME)
                    else:
                        t.set_rest()
                    save_rest(t.rest)
                    print('Resting pose saved (teach, pick and throw use it from now on): '
                          + ' '.join(f'{a:+.2f}' for a in t.rest[:6]))
                elif cmd == 'h':
                    t.home()
                else:
                    print(__doc__.split('At the prompt')[1])
            except ValueError as e:
                print(f'Not done: {e}')
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        print('Going home (gripper keeps its grip). Hold the arm if it is limp.')
        try:
            t.home()
        except Exception as e:
            print(f'Could not go home: {e}')


if __name__ == '__main__':
    main()
