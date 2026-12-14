"""Pick a ball off the stand in front of the car with the xArm (no camera yet).

The car stops at a repeatable spot in front of the ArUco tag, so the ball is always in about
the same place relative to the arm. Teach that place once by jogging the gripper onto the
ball, save it, and from then on `pick` does the whole move by itself:

  open -> pre-grasp (back + above the ball) -> straight in -> close -> lift -> carry pose

Tag correction: while the ArUco follower is ARRIVED it publishes where it thinks the tag is
relative to the car (/aruco_follower/tag_in_robot, measured 25 cm out, carried forward on
odometry). `save` stores that next to the ball position; every `pick` shifts the ball by how
much the tag moved since then, so it no longer matters exactly where the car stopped.
Assumes the arm's forward (base angle 0) is the car's forward. Leave the follower running
(stopped, ARRIVED) while picking; it no longer drives once ARRIVED.

  ros2 run xarmrob pick                  # talks to the arm over USB
  ros2 run xarmrob pick --dry-run        # prints the servo commands only
  ros2 run xarmrob pick --auto           # do one pick from the saved target, then wait
  ros2 run xarmrob pick --slow 3         # every move 3x the base duration (default 2)

Coordinates are metres in the ARM BASE frame: x forward, y left, z up from the bottom of the
base servo (frame 0 of xarm_kinematics). `pitch` is how far the gripper points down from
horizontal (0 = straight ahead, 90 = straight down).

Do NOT run command_xarm (or any xarm launch) at the same time: both would use the USB link.
The arm moves on its own during `pick`: keep hands clear and be ready to switch it off.

At the prompt (type the letter, then Enter; add a number to change the step, e.g. "w 3"):
  w / s      forward / back 1 cm          a / d   left / right 1 cm
  r / f      up / down 1 cm               t / b   pitch down / up 10 deg
  o / c      open / close gripper         g 0.9   gripper angle (rad, 0 = open)
  + / -      close / open the gripper a little (0.1); + 0.05 or +0.05 = smaller step
  free       servos go limp (HOLD THE ARM, it sags): move the open gripper onto the ball by hand
  here       read where you put it, servos hold again (then + / - to grip the ball)
  held       ball is gripped: save this spot + grip, lift straight up, go home with the ball
  save       remember this spot as the ball position (~/ros2_ws/pick_target.yaml)
  pick       full pick from the saved spot, corrected by the tag    pick!  same, no tag
  tag        show the tag estimate and the correction it would apply
  lift       close + lift from here
  drop       open the gripper (let go)              h      home     q  home + quit
"""
import argparse
import time
from pathlib import Path

import numpy as np
import yaml

from xarmrob.throw import angles_to_commands, HOME, load_calibration, PrintArm
READY_XYZ = (0.18, 0.0, 0.15)   # gripper in the air in front of the arm, start of jogging
READY_PITCH = 45.0

TARGET_FILE = Path.home() / 'ros2_ws' / 'pick_target.yaml'
DEFAULT_TARGET = {'x': 0.20, 'y': 0.0, 'z': 0.05, 'pitch': 45.0, 'grip_closed': 0.9,
                  'approach_back': 0.05, 'approach_up': 0.03, 'lift': 0.06}

MAX_TAG_SHIFT = 0.05    # m; a bigger correction means something is wrong: refuse
TAG_MAX_AGE = 1.0       # s; older tag estimates mean the follower is not ARRIVED

SLOW_MS = 1500
STEP_MS = 60            # one segment of a straight-line move


class Geometry:
    """Link offsets from robot_xarm_info.yaml (same numbers as xarm_kinematics)."""

    def __init__(self, cal):
        g = lambda k, d: np.array(cal.get(k, d), dtype=float)  # noqa: E731
        self.r01 = g('frame_offset_01', [0., 0., 0.074])
        self.r12 = g('frame_offset_12', [0.010, 0., 0.])
        self.r23 = g('frame_offset_23', [0.101, 0., 0.])
        self.r34 = g('frame_offset_34', [0.0627, 0., 0.0758])
        self.r6end_open = g('endpoint_offset_in_frame_6', [0.133, 0., -0.003])
        self.grip_arm = float(cal.get('gripper_arm_length', 0.030))

    def r6end(self, gripper):
        return self.r6end_open + np.array([self.grip_arm * np.sin(gripper), 0., 0.])


def _roty(b):
    return np.array([[np.cos(b), 0., np.sin(b)], [0., 1., 0.], [-np.sin(b), 0., np.cos(b)]])


def _rotz(a):
    return np.array([[np.cos(a), -np.sin(a), 0.], [np.sin(a), np.cos(a), 0.], [0., 0., 1.]])


def fk(angles, geo):
    """Gripper centre (x, y, z) for joint angles (forearm/fingers rotations assumed 0)."""
    a0, b1, b2, _, b4, _, grip = angles
    R1 = _rotz(a0)
    R2 = R1 @ _roty(b1)
    R3 = R2 @ _roty(b2)
    R5 = R3 @ _roty(b4)
    p = R1 @ geo.r01 + R1 @ geo.r12 + R2 @ geo.r23 + R3 @ geo.r34
    return p + R5 @ geo.r6end(grip)


def ik(xyz, pitch_deg, gripper, geo):
    """Joint angles putting the gripper centre at xyz, pointing pitch_deg below horizontal.

    Elbow-up solution, same method as xarm_kinematics.invkin. Returns None if out of reach.
    """
    x, y, z = xyz
    th = np.radians(pitch_deg)
    off = _roty(th) @ geo.r6end(gripper)
    a0 = np.arctan2(y, x)
    dR = np.hypot(x, y) - off[0] - geo.r12[0]
    dz = z - off[2] - geo.r01[2] - geo.r12[2]
    L1 = np.linalg.norm(geo.r23)
    L2 = np.linalg.norm(geo.r34)
    H = np.hypot(dR, dz)
    c = (L2**2 - L1**2 - H**2) / (-2 * L1 * H) if H > 1e-9 else 2.0
    if not -1.0 <= c <= 1.0:
        return None
    phi = np.arccos(c)
    b1 = -np.arctan2(dz, dR) - phi
    b2 = np.arctan2(H * np.sin(phi), H * np.cos(phi) - L1) + np.arctan2(geo.r34[2], geo.r34[0])
    b4 = -(b1 + b2) + th
    return [float(a0), float(b1), float(b2), 0.0, float(b4), 0.0, float(gripper)]


def commands_to_angles(cmds, cal):
    """Inverse of angles_to_commands: servo positions -> joint angles (rad)."""
    return [(c - cal['reference_commands_0_to_6'][i])
            / (cal['calibration_gains_rad_to_cmd_0_to_6'][i]
               * cal['calibration_signs_rad_to_cmd_0_to_6'][i])
            + cal['reference_angles_0_to_6'][i] for i, c in enumerate(cmds)]


def read_position(arm, sid, timeout=1.0):
    """Servo position (command units) or None if the servo does not answer.

    xarm.Controller.getPosition waits only 50 ms and crashes on a missing reply; on this arm
    the wrist (ID 3) and gripper (ID 1) never answer position requests (board returns 0
    servos after ~400 ms), so read the USB reply here with a longer wait.
    """
    dev = getattr(arm, '_device', None)
    if dev is None or not hasattr(arm, '_send'):
        return arm.getPosition(sid)  # fakes / dry run
    while dev.read(64, 0):
        pass                         # drop stale replies
    arm._send(0x15, bytearray([1, sid]))
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        r = dev.read(64, 50)
        if r and len(r) >= 9 and r[0] == 0x55 and r[1] == 0x55 and r[3] == 0x15:
            if r[4] >= 1 and r[5] == sid:
                return r[7] * 256 + r[6]
            return None              # board says the servo did not answer
    return None


def reachable(angles, cal):
    try:
        angles_to_commands(angles, cal)
        return True
    except ValueError:
        return False


class Picker:
    """Moves the gripper in Cartesian space. `arm` is an xarm.Controller or a fake."""

    def __init__(self, arm, cal, target=None, sleep=time.sleep, tag_source=None, slow=1.0):
        self.arm = arm
        self.slow = float(slow)  # every move takes this many times its base duration
        self.tag_source = tag_source  # .latest() -> (x fwd, y left) in the car frame, or None
        self.cal = cal
        self.geo = Geometry(cal)
        self.ids = cal['bus_servo_IDs_base_to_tip']
        self.sleep = sleep
        self.target = dict(DEFAULT_TARGET, **(target or {}))
        self.xyz = np.array(READY_XYZ, dtype=float)
        self.pitch = READY_PITCH
        self.gripper = 0.0
        self.angles = list(HOME)

    # --- low level -------------------------------------------------------------------
    def send(self, angles, duration_ms):
        duration_ms = duration_ms * self.slow
        cmds = angles_to_commands(angles, self.cal)
        self.arm.setPosition([[sid, c] for sid, c in zip(self.ids, cmds)],
                             duration=int(duration_ms))
        self.sleep(duration_ms / 1000.0)
        self.angles = list(angles)

    def solve(self, xyz, pitch, gripper):
        ang = ik(xyz, pitch, gripper, self.geo)
        if ang is None or not reachable(ang, self.cal):
            raise ValueError(f'cannot reach x={xyz[0]:.3f} y={xyz[1]:.3f} z={xyz[2]:.3f} '
                             f'pitch={pitch:.0f}')
        return ang

    # --- moves -------------------------------------------------------------------------
    def move_to(self, xyz, pitch=None, duration_ms=SLOW_MS):
        """Joint-space move (fast, path not straight). Checks reach before moving."""
        pitch = self.pitch if pitch is None else pitch
        ang = self.solve(xyz, pitch, self.gripper)
        self.send(ang, duration_ms)
        self.xyz, self.pitch = np.array(xyz, dtype=float), pitch

    def line_to(self, xyz, duration_ms=1000):
        """Straight-line move of the gripper centre (several short segments)."""
        xyz = np.array(xyz, dtype=float)
        n = max(1, int(duration_ms / STEP_MS))
        path = [self.xyz + (xyz - self.xyz) * (k / n) for k in range(1, n + 1)]
        plan = [self.solve(p, self.pitch, self.gripper) for p in path]  # all-or-nothing
        for ang in plan:
            self.send(ang, STEP_MS)
        self.xyz = xyz

    def set_gripper(self, angle, duration_ms=600):
        ang = list(self.angles)
        ang[6] = float(angle)
        cmds = angles_to_commands(ang, self.cal)  # limit check
        duration_ms = duration_ms * self.slow
        # only the gripper servo: re-sending the arm joints would stiffen a limp arm
        # (after `free`) and yank it back to its last commanded pose
        self.arm.setPosition([[self.ids[6], cmds[6]]], duration=int(duration_ms))
        self.sleep(duration_ms / 1000.0)
        self.angles[6] = float(angle)
        self.gripper = float(angle)

    def free(self):
        """Switch off the arm servos that can report their position, so the arm can be
        moved by hand. Servos that don't answer (and the gripper) keep holding. Returns the
        names of the joints that stay stiff."""
        self.freed = [i for i in range(6) if read_position(self.arm, int(self.ids[i])) is not None]
        if self.freed:
            self.arm.servoOff([int(self.ids[i]) for i in self.freed])
        names = ['base', 'shoulder', 'elbow', 'forearm', 'wrist', 'fingers']
        return [names[i] for i in range(6) if i not in self.freed]

    def here(self):
        """Read the hand-placed pose, hold it again. Returns a warning string or None."""
        if not getattr(self, 'freed', None):
            raise ValueError('type free first, then move the arm by hand')
        ang = list(self.angles[:6]) + [self.gripper]   # stiff joints: last command
        for i in self.freed:
            pos = read_position(self.arm, int(self.ids[i]))
            if pos is None:
                raise ValueError(f'servo {self.ids[i]} did not report its position; '
                                 'hold the arm and try here again')
            cmd = [0] * 7
            cmd[i] = pos
            ang[i] = commands_to_angles(cmd, self.cal)[i]
        xyz = fk(ang, self.geo)
        pitch = float(np.degrees(ang[1] + ang[2] + ang[4]))
        warn = None
        if max(abs(ang[3]), abs(ang[5])) > 0.15:
            warn = ('forearm/fingers were twisted by hand; straightened (the pick keeps the '
                    'gripper level side to side): check the position before saving')
        try:
            target = self.solve(xyz, pitch, self.gripper)
        except ValueError:
            self.send(ang, 300)  # hold where it is (limits checked); not usable for a pick
            raise
        self.send(target, 500)
        self.xyz, self.pitch = xyz, pitch
        self.freed = []
        return warn

    def jog(self, dx=0., dy=0., dz=0., dpitch=0.):
        new = self.xyz + np.array([dx, dy, dz])
        pitch = self.pitch + dpitch
        ang = self.solve(new, pitch, self.gripper)
        self.send(ang, 300)
        self.xyz, self.pitch = new, pitch

    def home(self):
        ang = list(HOME)
        ang[6] = self.gripper
        self.send(ang, SLOW_MS)
        self.xyz, self.pitch = fk(ang, self.geo), None

    def ready(self):
        self.move_to(READY_XYZ, READY_PITCH)

    # --- tag correction -------------------------------------------------------------------
    def tag_now(self):
        return self.tag_source.latest() if self.tag_source is not None else None

    def tag_shift(self):
        """(dx, dy) the tag moved, car frame, since `save`. Raises ValueError if unusable."""
        t = self.target
        if 'tag_x' not in t:
            raise ValueError('the saved ball position has no tag reading: save again with the '
                             'follower ARRIVED, or use pick! (no correction)')
        now = self.tag_now()
        if now is None:
            raise ValueError('no tag estimate from the follower (is it running and ARRIVED?). '
                             'pick! picks without correction')
        dx, dy = now[0] - t['tag_x'], now[1] - t['tag_y']
        if np.hypot(dx, dy) > MAX_TAG_SHIFT:
            raise ValueError(f'tag moved {np.hypot(dx, dy) * 100:.1f} cm since teaching (more '
                             f'than {MAX_TAG_SHIFT * 100:.0f} cm): drive up again or re-teach')
        return dx, dy

    def ball(self, use_tag=True):
        t = self.target
        ball = np.array([t['x'], t['y'], t['z']], dtype=float)
        if use_tag:
            dx, dy = self.tag_shift()
            ball += np.array([dx, dy, 0.0])
        return ball

    # --- the pick ------------------------------------------------------------------------
    def waypoints(self, use_tag=False):
        t = self.target
        ball = self.ball(use_tag)
        heading = np.array([np.cos(np.arctan2(t['y'], t['x'])),
                            np.sin(np.arctan2(t['y'], t['x'])), 0.])
        pre = ball - heading * t['approach_back'] + np.array([0., 0., t['approach_up']])
        up = ball + np.array([0., 0., t['lift']])
        return pre, ball, up

    def check_pick(self, use_tag=False):
        """Raise ValueError before moving if any part of the pick is out of reach."""
        pre, ball, up = self.waypoints(use_tag)
        p = self.target['pitch']
        for g in (0.0, self.target['grip_closed']):
            for q in (pre, ball, up):
                self.solve(q, p, g)

    def pick(self, use_tag=False):
        pre, ball, up = self.waypoints(use_tag)   # read the tag once, use it for the whole pick
        p = self.target['pitch']
        for g in (0.0, self.target['grip_closed']):
            for q in (pre, ball, up):
                self.solve(q, p, g)
        self.set_gripper(0.0)
        self.move_to(pre, self.target['pitch'])
        self.line_to(ball, 1200)
        self.set_gripper(self.target['grip_closed'], 800)
        self.line_to(up, 800)
        self.home()

    def grab_here(self):
        self.set_gripper(self.target['grip_closed'], 800)
        self.line_to(self.xyz + np.array([0., 0., self.target['lift']]), 800)

    def save(self, path=TARGET_FILE):
        """Save the gripper position as the ball; with the tag estimate if there is one."""
        self.target.update(x=float(self.xyz[0]), y=float(self.xyz[1]), z=float(self.xyz[2]),
                           pitch=float(self.pitch))
        tag = self.tag_now()
        self.target.pop('tag_x', None)
        self.target.pop('tag_y', None)
        if tag is not None:
            self.target.update(tag_x=float(tag[0]), tag_y=float(tag[1]))
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(yaml.safe_dump(self.target, sort_keys=False))
        return tag


class TagListener:
    """Latest /aruco_follower/tag_in_robot (only published while the follower is ARRIVED)."""

    def __init__(self):
        import threading

        import rclpy
        from geometry_msgs.msg import Pose2D
        rclpy.init()
        self.node = rclpy.create_node('xarm_pick')
        self.msg, self.stamp = None, -1e9
        self.node.create_subscription(Pose2D, '/aruco_follower/tag_in_robot', self._cb, 1)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        import rclpy
        try:
            rclpy.spin(self.node)
        except Exception:
            pass  # shutdown (Ctrl+C)

    def _cb(self, msg):
        self.msg, self.stamp = (msg.x, msg.y), time.monotonic()

    def latest(self):
        if self.msg is None or time.monotonic() - self.stamp > TAG_MAX_AGE:
            return None
        return self.msg

    def close(self):
        import rclpy
        rclpy.try_shutdown()


def load_target(path=TARGET_FILE):
    if path.exists():
        return yaml.safe_load(path.read_text()) or {}
    return None


class DryArm(PrintArm):
    """Dry run that remembers the commands, so `here` reads back the last pose."""

    def __init__(self):
        self.pos = {}

    def setPosition(self, servos, duration=1000, wait=False):
        super().setPosition(servos, duration, wait)
        self.pos.update({sid: c for sid, c in servos})

    def servoOff(self, servos=None):
        print(f'  servoOff {servos}')

    def getPosition(self, servo, degrees=False):
        return self.pos.get(servo, 500)


JOG = {'w': (1, 0, 0, 0), 's': (-1, 0, 0, 0), 'a': (0, 1, 0, 0), 'd': (0, -1, 0, 0),
       'r': (0, 0, 1, 0), 'f': (0, 0, -1, 0), 't': (0, 0, 0, 10), 'b': (0, 0, 0, -10)}


def main(args=None):
    parser = argparse.ArgumentParser(description='Pick the ball off the stand with the xArm.')
    parser.add_argument('--dry-run', action='store_true', help='print commands, no USB')
    parser.add_argument('--auto', action='store_true', help='pick right away from saved target')
    parser.add_argument('--route-pickup', action='store_true', help='serve the taught tag 4 pickup')
    parser.add_argument('--slow', type=float, default=2.0,
                        help='slow-down factor for every move (1 = original speed), default 2')
    parser.add_argument('--no-tag', action='store_true',
                        help="don't listen to the follower's tag estimate (no correction)")
    opts, _ = parser.parse_known_args(args)

    if opts.route_pickup:
        from xarmrob.route_pickup import serve_pickup
        return serve_pickup(opts.dry_run)

    cal = load_calibration()
    saved = load_target()
    if opts.dry_run:
        arm = DryArm()
    else:
        import xarm
        try:
            arm = xarm.Controller('USB')
        except Exception as e:
            print(f'Cannot open the xArm over USB ({e}). Is command_xarm running? Stop it first.')
            return
    tags = None
    if not opts.no_tag:
        try:
            tags = TagListener()
        except Exception as e:
            print(f'No ROS, tag correction off ({e}).')
    p = Picker(arm, cal, target=saved, tag_source=tags, slow=max(0.5, opts.slow))
    if saved is None:
        print('No saved ball position yet: jog the open gripper around the ball, then "save".')
    else:
        print(f'Saved ball position: x={p.target["x"]:.3f} y={p.target["y"]:.3f} '
              f'z={p.target["z"]:.3f} pitch={p.target["pitch"]:.0f}')

    print('Moving home, then to the ready pose. KEEP CLEAR of the arm.')
    try:
        p.home()
        if opts.auto and saved is not None:
            try:
                p.pick(use_tag=tags is not None)
                print('Picked. Holding the ball at home.')
            except ValueError as e:
                print(f'Not picked: {e}')
        else:
            p.ready()
        while True:
            pos = (f'x={p.xyz[0]*100:.1f} y={p.xyz[1]*100:.1f} z={p.xyz[2]*100:.1f} cm'
                   + (f' pitch={p.pitch:.0f}' if p.pitch is not None else ' (home)'))
            line = input(f'\n[{pos} grip={p.gripper:.2f}] > ').strip().lower()
            if not line:
                continue
            cmd, *rest = line.split()
            if len(cmd) > 1 and cmd[0] in '+-gwsadrftb':   # '+0.05', 'w3' without a space
                try:
                    float(cmd[1:])
                    cmd, rest = cmd[0], [cmd[1:]] + rest
                except ValueError:
                    pass
            try:
                num = float(rest[0]) if rest else None
                if cmd == 'q':
                    break
                if cmd in JOG:
                    if p.pitch is None:
                        p.ready()
                    k = 1.0 if num is None else num
                    dx, dy, dz, dp = JOG[cmd]
                    p.jog(dx * k / 100, dy * k / 100, dz * k / 100, dp * k)
                elif cmd == 'free':
                    input('HOLD THE ARM with one hand (it will sag), then press Enter: ')
                    stiff = p.free()
                    print('Servos off. Put the open gripper around the ball, keep holding '
                          'it there, and type: here')
                    if stiff:
                        print(f'  ({", ".join(stiff)} cannot report its position, so it '
                              'stays stiff: move the other joints; tilt later with t/b)')
                elif cmd == 'here':
                    warn = p.here()
                    print('Holding, you can let go. Grip with + / - (Enter after each), '
                          'then type: held')
                    if warn:
                        print(f'  NOTE: {warn}')
                elif cmd == 'held':
                    if p.pitch is None or getattr(p, 'freed', None):
                        print('Type here first (arm must be holding at the ball).')
                        continue
                    if p.gripper < 0.05:
                        print('Gripper is open: close it on the ball with + first.')
                        continue
                    p.target['grip_closed'] = p.gripper
                    tag = p.save()
                    print(f'Saved spot and grip {p.gripper:.2f} to {TARGET_FILE}'
                          + ('' if tag is not None else ' (no tag reading: later use pick!)'))
                    for up in (p.target['lift'], 0.04, 0.02):   # lift as far as it can reach
                        try:
                            p.line_to(p.xyz + np.array([0., 0., up]), 800)
                            break
                        except ValueError:
                            pass
                    p.home()
                    print('Home with the ball. drop = let go.')
                elif cmd == 'o':
                    p.set_gripper(0.0)
                elif cmd == 'c':
                    p.set_gripper(p.target['grip_closed'])
                elif cmd in ('+', '-'):
                    step = 0.1 if num is None else abs(num)
                    lo = p.cal['angle_mins_0_to_6'][6]
                    hi = p.cal['angle_maxs_0_to_6'][6]
                    new = min(hi, max(lo, p.gripper + (step if cmd == '+' else -step)))
                    p.set_gripper(new, 300)
                    if p.gripper >= 0.5:      # tuning how tight 'c' / pick grips
                        p.target['grip_closed'] = p.gripper
                elif cmd == 'g' and num is not None:
                    p.set_gripper(num)
                    if p.gripper > 0.05:
                        p.target['grip_closed'] = p.gripper
                elif cmd == 'save':
                    if p.pitch is None:
                        print('Jog to the ball first.')
                        continue
                    tag = p.save()
                    print(f'Saved to {TARGET_FILE}')
                    if tag is None:
                        print('  WITHOUT a tag reading (follower not ARRIVED?): pick will '
                              'refuse; use pick! or save again with the follower ARRIVED.')
                    else:
                        print(f'  with the tag at {tag[0]*100:.1f} cm ahead, '
                              f'{tag[1]*100:+.1f} cm left of the axle midpoint.')
                elif cmd == 'tag':
                    now = p.tag_now()
                    print('No tag estimate (follower not ARRIVED?).' if now is None else
                          f'Tag {now[0]*100:.1f} cm ahead, {now[1]*100:+.1f} cm left.')
                    dx, dy = p.tag_shift()
                    print(f'Correction: {dx*100:+.1f} cm forward, {dy*100:+.1f} cm left.')
                elif cmd in ('pick', 'pick!'):
                    use_tag = cmd == 'pick'
                    p.waypoints(use_tag)   # refuse before the countdown if the tag is unusable
                    print('Picking in 1 s...')
                    time.sleep(1.0)
                    p.pick(use_tag)
                elif cmd == 'lift':
                    if p.pitch is None:
                        print('Jog to the ball first.')
                        continue
                    p.grab_here()
                elif cmd == 'drop':
                    p.set_gripper(0.0)
                elif cmd == 'h':
                    p.home()
                else:
                    print(__doc__.split('At the prompt')[1])
            except ValueError as e:
                print(f'Not moved: {e}')
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        print('Going home (gripper keeps its grip).')
        try:
            p.home()
        except Exception as e:
            print(f'Could not go home: {e}')
        if tags is not None:
            tags.close()


if __name__ == '__main__':
    main()
