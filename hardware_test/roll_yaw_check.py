#!/usr/bin/env python3
"""Check the direction of the hip roll, ankle roll and hip yaw servos.

These six directions in servo_map.yaml were never checked on the robot (hip
pitch, knee and ankle pitch were). If a roll servo turns the wrong way, every
sideways weight shift of the walk goes the wrong way: the robot leans onto the
foot it is about to lift, rocks hard left and right, and steps in place.

Put the robot on a stand, feet off the ground. The legs go straight
(neutral), then each joint alone turns 10 deg out and back, slowly:

    ID  9 l_hip_roll    the LEFT leg swings OUTWARD (away from the right leg)
    ID 10 r_hip_roll    the RIGHT leg swings OUTWARD (away from the left leg)
    ID  1 l_ankle_roll  the LEFT foot's OUTER edge lifts (sole turns inward)
    ID  2 r_ankle_roll  the RIGHT foot's OUTER edge lifts (sole turns inward)
    ID 11 l_hip_yaw     the LEFT toes turn OUTWARD
    ID 12 r_hip_yaw     the RIGHT toes turn OUTWARD

After each move, answer:  o = as described,  w = the opposite way,
r = repeat the move,  s = skip (not sure).
At the end the script lists the directions to flip and, if you agree, writes
them to servo_map.yaml (a backup copy is kept). Then regenerate the walks:

    cd ~/nino && source install/setup.bash
    ros2 run nino export_actions
    colcon build --symlink-install --packages-select nino

    python3 roll_yaw_check.py
    python3 roll_yaw_check.py --degrees 15     # bigger move
"""

import argparse
import math
import re
import shutil
import sys
import time

from nino_hw import (
    use_options,
    add_bus_options,
    confirm,
    ease,
    enable_torque,
    load_neutral,
    NinoError,
    prepare,
    ServoMap,
)

# (joint, sign of the URDF angle for "outward", what the user should see).
# URDF (checked with forward kinematics): + hip roll moves the foot to the
# robot's left, + ankle roll lifts the sole's left edge, + hip yaw turns the
# toes to the left. So "outward" is + on the left leg and - on the right leg.
CHECKS = [
    ('l_hip_roll', +1, 'the LEFT leg swings OUTWARD (away from the right leg)'),
    ('r_hip_roll', -1, 'the RIGHT leg swings OUTWARD (away from the left leg)'),
    ('l_ankle_roll', +1, "the LEFT foot's OUTER edge lifts (sole turns to face the right leg)"),
    ('r_ankle_roll', -1, "the RIGHT foot's OUTER edge lifts (sole turns to face the left leg)"),
    ('l_hip_yaw', +1, 'the LEFT toes turn OUTWARD (to the robot\'s left)'),
    ('r_hip_yaw', -1, 'the RIGHT toes turn OUTWARD (to the robot\'s right)'),
]


def write_flips(path, flips):
    """Flip the direction of the joints in flips in servo_map.yaml, in place."""
    backup = f'{path}.bak-{time.strftime("%Y%m%d-%H%M%S")}'
    shutil.copy2(path, backup)
    with open(path, encoding='utf-8') as f:
        text = f.read()
    for joint in flips:
        pattern = re.compile(rf'^(\s*{joint}:\s*\{{[^}}]*direction:\s*)(-?1)', re.MULTILINE)
        text, n = pattern.subn(lambda m: m.group(1) + str(-int(m.group(2))), text)
        if n != 1:
            raise NinoError(f'could not find the direction of {joint} in {path}')
    note = (f'# Robot check {time.strftime("%Y-%m-%d")} (roll_yaw_check.py): flipped '
            + ', '.join(flips) + '.\n')
    text = text.replace('joints:\n', note + 'joints:\n', 1)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    return backup


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    add_bus_options(parser)
    parser.add_argument('--degrees', type=float, default=10.0, help='size of each move (default 10)')
    parser.add_argument('--seconds', type=float, default=1.5, help='time for each move (default 1.5)')
    options = parser.parse_args()
    use_options(options)

    try:
        servo_map = ServoMap(options.servo_map)
        neutral = load_neutral(options.knee, servo_map)
        bus, positions = prepare(options, servo_map, neutral)
    except (NinoError, OSError) as error:
        print(f'\nERROR: {error}')
        return 1

    results = {}
    try:
        confirm(options, 'Torque on, legs straight (neutral), then six joints move one at a '
                f'time by {options.degrees:.0f} deg. Robot on a stand, feet off the ground.')
        enable_torque(bus)
        print('\nEasing to neutral (legs straight)...')
        pose = ease(bus, positions, neutral, 3.0, options.rate)
        time.sleep(0.5)
        for joint, sign, expect in CHECKS:
            i = servo_map.names.index(joint)
            if i not in bus.active:
                print(f'\n{joint} is not in use (--servos); skipped.')
                continue
            target = list(neutral)
            target[i] = round(neutral[i] + servo_map.direction[i] * servo_map.ticks_per_rad(i)
                              * sign * math.radians(options.degrees))
            print(f'\nID {servo_map.ids[i]} {joint}: watch: {expect}')
            while True:
                input('  Press Enter to move it...')
                pose = ease(bus, pose, target, options.seconds, options.rate)
                time.sleep(0.8)
                pose = ease(bus, pose, neutral, options.seconds, options.rate)
                answer = input('  o = as described, w = opposite way, r = repeat, s = skip: ').strip().lower()
                if answer in ('o', 'w', 's'):
                    results[joint] = answer
                    break
    except KeyboardInterrupt:
        print('\nStopped; servos hold their last position.')
    except (NinoError, OSError) as error:
        print(f'\nERROR: {error}')
    finally:
        bus.close()

    if not results:
        return 0
    print('\nResults:')
    for joint, answer in results.items():
        i = servo_map.names.index(joint)
        word = {'o': 'correct', 'w': 'WRONG WAY: flip', 's': 'skipped'}[answer]
        print(f'  ID {servo_map.ids[i]:>2} {joint:13} direction {servo_map.direction[i]:+d}  {word}')
    flips = [j for j, a in results.items() if a == 'w']
    if not flips:
        print('\nNo direction to change in servo_map.yaml.')
        return 0
    print(f'\nFlip in {servo_map.path}: ' + ', '.join(flips))
    if input('Write these to servo_map.yaml now? Type "yes": ').strip().lower() != 'yes':
        print('Not written.')
        return 0
    backup = write_flips(servo_map.path, flips)
    print(f'Written (old file kept as {backup}). Now regenerate the walks:\n'
          '  cd ~/nino && source install/setup.bash\n'
          '  ros2 run nino export_actions\n'
          '  colcon build --symlink-install --packages-select nino')
    return 0


if __name__ == '__main__':
    sys.exit(main())
