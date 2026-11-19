#!/usr/bin/env python3
"""Move the leg servos one at a time, slowly, to a pose from an action file.

1. All 12 leg servos ease slowly to neutral (zero_tick: legs straight).
2. Then, in ID order (1 l_hip_yaw, 2 r_hip_yaw, ... 12 r_ankle_roll), each
   joint alone eases slowly from neutral to its tick in the target pose
   (default knee_forward/stance.txt: the knee-bent pose the walks start
   from), and the script waits for you.

At each joint, type a command and press Enter:
    (Enter)    looks right: keep it, go to the next joint
    +N / -N    nudge this joint by N ticks (e.g. +20, -5); repeat as needed
    0          send this joint back to its file tick (undo the nudges)
    n          send this joint back to neutral and go on (skip it)
    b          go back to the previous joint
    q          stop here (servos hold); offsets so far are still saved

The nudges you keep are the offset (final tick - file tick) per joint. They
are printed at the end and saved to offsets_<knee>_<action>_row<N>.yaml here,
so the action files can be corrected from them.

    python3 joint_by_joint.py                       # knee_forward stance
    python3 joint_by_joint.py --knee backward
    python3 joint_by_joint.py --action front --row 13
    python3 joint_by_joint.py --speed 0.1           # even slower (rad/s)
"""

import argparse
import math
import os
import sys

import yaml

from nino_hw import (
    use_options,
    ACTIONS,
    action_path,
    add_bus_options,
    confirm,
    ease,
    enable_torque,
    load_action,
    NinoError,
    prepare,
    ServoMap,
)

HERE = os.path.dirname(os.path.abspath(__file__))


def move_joint(bus, pose, index, tick, options, servo_map):
    """Ease one joint to tick, slowly; the others hold. Returns the new pose."""
    target = list(pose)
    target[index] = tick
    distance = abs(tick - pose[index]) / servo_map.ticks_per_rad(index)
    seconds = max(options.min_seconds, distance / options.speed)
    return ease(bus, pose, target, seconds, options.rate)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    add_bus_options(parser)
    parser.set_defaults(knee='forward')
    parser.add_argument('--action', choices=ACTIONS + ('stance',), default='stance',
                        help='File the target pose comes from (default stance, knee bent).')
    parser.add_argument('--row', type=int, default=1,
                        help='Row of that file, from 1 (default 1).')
    parser.add_argument('--speed', type=float, default=0.2,
                        help='Joint speed in rad/s (default 0.2, about 11 deg/s).')
    parser.add_argument('--min-seconds', type=float, default=1.5,
                        help='Shortest move (default 1.5 s).')
    options = parser.parse_args()
    use_options(options)
    if options.speed <= 0:
        parser.error('--speed must be positive.')

    try:
        servo_map = ServoMap(options.servo_map)
        frames, _ = load_action(action_path(options.knee, options.action), servo_map)
        if not 1 <= options.row <= len(frames):
            raise NinoError(f'--row must be 1..{len(frames)}.')
        target = frames[options.row - 1]
        neutral = list(servo_map.zero)
        bus, positions = prepare(options, servo_map, neutral)
    except (NinoError, OSError) as error:
        print(f'\nERROR: {error}')
        return 1

    order = bus.active                          # leg servos, in ID order
    name = f'knee_{options.knee}/{options.action}.txt row {options.row}'
    print(f'\nTarget: {name}')
    print(f'{"ID":>3}  {"Joint":16} {"neutral":>7} {"file":>6} {"angle":>7}')
    for i in order:
        print(f'{servo_map.ids[i]:>3}  {servo_map.names[i]:16} {neutral[i]:>7} {target[i]:>6} '
              f'{math.degrees(servo_map.angle(i, target[i])):>6.1f}d')

    offsets = {}
    try:
        confirm(options, 'Torque on, all leg servos ease slowly to neutral, then each joint '
                'moves alone to its file tick. Put the robot on a stand, feet off the ground.')
        enable_torque(bus)
        start = max(options.min_seconds * 2,
                    servo_map.distance_rad(positions, neutral) / options.speed)
        print(f'\nEasing all leg servos to neutral over {start:.1f} s...')
        pose = ease(bus, positions, neutral, start, options.rate)

        k = 0
        while k < len(order):
            i = order[k]
            joint = servo_map.names[i]
            file_tick = target[i]
            print(f'\n[{k + 1}/{len(order)}] ID {servo_map.ids[i]} {joint}: '
                  f'{pose[i]} -> {file_tick} '
                  f'({math.degrees(servo_map.angle(i, file_tick)):+.1f} deg in the URDF)')
            pose = move_joint(bus, pose, i, file_tick, options, servo_map)
            while True:
                off = pose[i] - file_tick
                answer = input(f'  {joint} at tick {pose[i]} (offset {off:+d}). '
                               'Enter=ok, +N/-N nudge, 0 file tick, n neutral, b back, q quit: '
                               ).strip().lower()
                if answer == '':
                    offsets[joint] = {'id': servo_map.ids[i], 'file_tick': file_tick,
                                      'final_tick': pose[i], 'offset': off}
                    k += 1
                    break
                if answer[0] in '+-' and answer[1:].isdigit():
                    new = pose[i] + int(answer)
                    if not 0 <= new <= servo_map.max_tick(i):
                        print(f'  tick {new} is outside 0..{servo_map.max_tick(i)}.')
                        continue
                    pose = move_joint(bus, pose, i, new, options, servo_map)
                elif answer == '0':
                    pose = move_joint(bus, pose, i, file_tick, options, servo_map)
                elif answer == 'n':
                    pose = move_joint(bus, pose, i, neutral[i], options, servo_map)
                    offsets.pop(joint, None)
                    print(f'  {joint} skipped (back at neutral).')
                    k += 1
                    break
                elif answer == 'b':
                    if k > 0:
                        pose = move_joint(bus, pose, i, neutral[i], options, servo_map)
                        k -= 1
                        prev = order[k]
                        offsets.pop(servo_map.names[prev], None)
                        pose = move_joint(bus, pose, prev, neutral[prev], options, servo_map)
                    break
                elif answer == 'q':
                    raise KeyboardInterrupt
                else:
                    print('  ?  Enter, +N, -N, 0, n, b or q')
        print('\nAll joints done; holding the pose.')
    except KeyboardInterrupt:
        print('\nStopped; servos hold their last position.')
    except (NinoError, OSError) as error:
        print(f'\nERROR: {error}')
    finally:
        bus.close()

    if offsets:
        print(f'\nOffsets kept ({name}), final tick - file tick:')
        for joint, o in offsets.items():
            print(f'  ID {o["id"]:>2} {joint:16} file {o["file_tick"]:>5}  final '
                  f'{o["final_tick"]:>5}  offset {o["offset"]:+5d} ticks '
                  f'({math.degrees(o["offset"] / servo_map.ticks_per_rad(servo_map.names.index(joint))):+.1f} deg)')
        path = os.path.join(HERE, f'offsets_{options.knee}_{options.action}_row{options.row}.yaml')
        with open(path, 'w', encoding='utf-8') as f:
            yaml.safe_dump({'pose': name, 'servo_map': servo_map.path, 'joints': offsets}, f,
                           sort_keys=False)
        print(f'Saved {path}')
    print('"python3 neutral.py" goes back to neutral; "python3 nino_hw.py relax" releases torque.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
