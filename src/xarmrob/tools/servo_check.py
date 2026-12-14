#!/usr/bin/env python3
"""Find which bus servos answer, and move one servo by ID to see if it moves.

  python3 ~/ros2_ws/src/xarmrob/tools/servo_check.py scan             # who answers (no motion)
  python3 ~/ros2_ws/src/xarmrob/tools/servo_check.py move 1 200 90    # ID 1 -> 200, then -> 90

Commands are raw servo units 0..1000 (500 = middle, ~4.2 units per degree). On this arm
ID 1 is the gripper: 90 = open, larger = closing (610 max). Stop teach / pick /
command_xarm first: only one program can use the arm's USB at a time.
"""
import sys
import time

import xarm

from xarmrob.pick import read_position


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('scan', 'move'):
        print(__doc__)
        return
    arm = xarm.Controller('USB')
    if sys.argv[1] == 'scan':
        for sid in range(1, 21):
            pos = read_position(arm, sid, timeout=0.6)
            print(f'ID {sid:2d}: ' + ('-' if pos is None else f'answers, position {pos}'))
        print('(the wrist ID 3 and gripper ID 1 never answered before; they may still move)')
        return
    sid = int(sys.argv[2])
    targets = [int(t) for t in sys.argv[3:]] or [200, 90]
    for t in targets:
        t = max(0, min(1000, t))
        print(f'ID {sid} -> {t}')
        arm.setPosition(sid, t, duration=1000)
        time.sleep(1.5)
    print('Done. Did it move?')


if __name__ == '__main__':
    main()
