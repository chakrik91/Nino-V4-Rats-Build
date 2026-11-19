#!/usr/bin/env python3
"""One leg (or both): neutral, stance, front walk cycle, stance, neutral, ... until Ctrl+C.

Only that leg's 6 servos are pinged, powered and commanded (default the left
leg, odd IDs 1 3 5 7 9 11); the other leg is left alone. Each round:

    neutral (legs straight, hold) -> bend to stance (knee bent) -> row 1
    -> one cycle of the action file -> back to stance -> up to neutral

    python3 leg_loop.py                          # left leg, knee_backward front
    python3 leg_loop.py --knee forward
    python3 leg_loop.py --leg right
    python3 leg_loop.py --leg both               # both legs, all 12 leg servos
    python3 leg_loop.py --cycle-period 2.5       # slower cycle (default: gait.yaml, 1.6 s)
    python3 leg_loop.py --cycles 2 --hold 2      # 2 cycles per round, 2 s in neutral

Ctrl+C stops at once; the servos hold their last position. "python3 neutral.py"
then goes back to neutral, "python3 nino_hw.py relax" releases torque.
"""

import argparse
import sys
import time

from nino_hw import (
    use_options,
    ACTIONS,
    action_path,
    add_bus_options,
    check_health,
    confirm,
    ease,
    ease_duration,
    enable_torque,
    load_action,
    load_knee_set,
    load_neutral,
    NinoError,
    play_cycles,
    prepare,
    ServoMap,
    speed_report,
    STANCE_HOLD_AFTER,
    STANCE_SECONDS,
    STARTUP_EASE_SECONDS,
    STARTUP_RAD_PER_SECOND,
)

# Eases between neutral and row 1: at least this long, at most this fast.
EASE_SECONDS = 1.5
EASE_RAD_PER_SECOND = 0.8


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    add_bus_options(parser)
    parser.add_argument('--leg', choices=('left', 'right', 'both'), default='left',
                        help='Which leg (default left: odd IDs; both: all 12 leg servos).')
    parser.add_argument('--action', choices=ACTIONS, default='front',
                        help='Action file to play (default front).')
    parser.add_argument('--cycle-period', type=float, default=None,
                        help='Seconds per cycle (default from actions/gait.yaml)')
    parser.add_argument('--cycles', type=int, default=1,
                        help='Cycles of the action per round (default 1).')
    parser.add_argument('--hold', type=float, default=1.0,
                        help='Seconds in neutral between rounds (default 1).')
    options = parser.parse_args()
    use_options(options)
    options.servos = 'legs' if options.leg == 'both' else options.leg
    if options.cycle_period <= 0 or options.cycles < 1 or options.hold < 0:
        parser.error('--cycle-period must be positive, --cycles >= 1, --hold >= 0.')

    try:
        servo_map = ServoMap(options.servo_map)
        frames, packets = load_action(action_path(options.knee, options.action), servo_map)
        neutral = load_neutral(options.knee, servo_map)
        _, stance = load_knee_set(options.knee, servo_map)
        print(speed_report(options.action, frames, options.cycle_period, servo_map))
        bus, positions = prepare(options, servo_map, neutral)
    except (NinoError, OSError) as error:
        print(f'\nERROR: {error}')
        return 1

    try:
        confirm(options, f'Torque on for {"both legs" if options.leg == "both" else f"the {options.leg} leg only"}. It eases to neutral, then '
                f'loops: knee_{options.knee}/{options.action}.txt ({options.cycles} cycle(s) of '
                f'{options.cycle_period:.1f} s), via the knee-bent stance, back to neutral, until Ctrl+C. Robot on a stand.')
        enable_torque(bus)
        seconds = ease_duration(servo_map, positions, neutral, STARTUP_EASE_SECONDS,
                                STARTUP_RAD_PER_SECOND)
        print(f'Easing {"both legs" if options.leg == "both" else f"the {options.leg} leg"} to neutral over {seconds:.1f} s...')
        pose = ease(bus, positions, neutral, seconds, options.rate)
        to_stance = ease_duration(servo_map, neutral, stance, STANCE_SECONDS, 0.8)
        to_row1 = ease_duration(servo_map, stance, frames[0], EASE_SECONDS, EASE_RAD_PER_SECOND)
        checks = 0
        round_no = 0
        while True:
            round_no += 1
            time.sleep(options.hold)
            print(f'round {round_no}: {options.action}', end='', flush=True)
            pose = ease(bus, pose, stance, to_stance, options.rate)
            time.sleep(STANCE_HOLD_AFTER)
            pose = ease(bus, pose, frames[0], to_row1, options.rate)
            pose = play_cycles(bus, frames, packets, options.cycles, options.cycle_period,
                               options.rate, False)
            pose = ease(bus, pose, stance, to_row1, options.rate)
            time.sleep(STANCE_HOLD_AFTER)
            pose = ease(bus, pose, neutral, to_stance, options.rate)
            servo_id, voltage, temperature = check_health(bus, checks)
            checks += 1
            print(f' -> neutral   (servo {servo_id}: {voltage:.1f} V, {temperature} C)')
    except KeyboardInterrupt:
        print('\nStopped; servos hold their last position.')
        return 130
    except (NinoError, OSError) as error:
        print(f'\nERROR: {error}')
        return 1
    finally:
        bus.close()


if __name__ == '__main__':
    sys.exit(main())
