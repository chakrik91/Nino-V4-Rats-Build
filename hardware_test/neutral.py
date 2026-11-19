#!/usr/bin/env python3
"""Ease the physical Nino robot to the neutral pose and hold it.

Neutral = every leg servo at its zero_tick from servo_map.yaml (the URDF zero
pose: legs straight, feet flat, hip yaw forward), arms down and head forward
as in neutral.txt. Only the 12 leg servos are used by default (arms, neck and
head are ignored; --servos all to include them). With --servos all --arms-out
the arms go to their zero_tick (out, level), i.e. the full URDF zero pose.

    python3 neutral.py                 # legs straight (legs only)
    python3 neutral.py --servos all    # legs straight, arms down, head forward
    python3 neutral.py --seconds 5     # slower ease

Torque stays on after the script ends; "python3 nino_hw.py relax" releases it.
"""

import argparse
import sys

from nino_hw import (
    use_options,
    add_bus_options,
    confirm,
    ease,
    ease_duration,
    enable_torque,
    load_neutral,
    NinoError,
    prepare,
    ServoMap,
    STARTUP_EASE_SECONDS,
    STARTUP_RAD_PER_SECOND,
)


def neutral_pose(servo_map, knee, arms_out):
    pose = list(servo_map.zero)
    if not arms_out:
        neutral = load_neutral(knee, servo_map)
        for i, name in enumerate(servo_map.names):
            if not name.startswith(('l_hip', 'r_hip', 'l_knee', 'r_knee', 'l_ankle', 'r_ankle')):
                pose[i] = neutral[i]      # arms, neck, head as in neutral.txt
    return pose


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    add_bus_options(parser)
    parser.add_argument('--arms-out', action='store_true',
                        help='Arms to their zero tick too (out, level).')
    parser.add_argument('--seconds', type=float, default=0.0,
                        help='Ease time (default: at least 2 s, <= 0.5 rad/s at any joint).')
    options = parser.parse_args()
    use_options(options)

    try:
        servo_map = ServoMap(options.servo_map)
        target = neutral_pose(servo_map, options.knee, options.arms_out)
        bus, positions = prepare(options, servo_map, target)
    except (NinoError, OSError) as error:
        print(f'\nERROR: {error}')
        return 1
    try:
        seconds = max(options.seconds, ease_duration(
            servo_map, positions, target, STARTUP_EASE_SECONDS, STARTUP_RAD_PER_SECOND))
        print(f'\nNeutral ticks: {target}')
        confirm(options, f'Torque on, then the robot eases to neutral '
                f'({"arms out" if options.arms_out else "arms down"}) over {seconds:.1f} s '
                'and holds it. Support it, or put it on a stand.')
        enable_torque(bus)
        ease(bus, positions, target, seconds, options.rate)
        print('Holding neutral. "python3 nino_hw.py relax" releases torque.')
    except (NinoError, OSError) as error:
        print(f'\nERROR: {error}')
        return 1
    except KeyboardInterrupt:
        print('\nStopped by user; servos hold their last position.')
        return 130
    finally:
        bus.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
