#!/usr/bin/env python3
"""Keyboard teleop for the physical Nino robot over a U2D2 (no ROS needed).

Same keys as the Gazebo teleop (teleop_keys) and the ESP32 firmware:

    w  front            s  back
    a  turn left        d  turn right      (on the spot)
    space / x  stop: finish the cycle, ease to the stance
    k  switch knee set (backward <-> forward), in the stance
    +  / -  cycle period +-0.1 s, in the stance
    p  status           q  stop, straighten up to neutral and quit
    Ctrl+C  stop sending at once; servos hold their last position

A walk keeps looping until another key is pressed. Like the Gazebo
action_player, a change takes effect at the end of the running cycle: a 1 s
ease from row 1 to the next file's row 1 (or 1 s back to stance.txt).
Rows are linearly interpolated and sent at --rate (100 Hz).
"""

import argparse
import select
import sys
import termios
import time
import tty

from nino_hw import (
    use_options,
    ACTIONS,
    add_bus_options,
    check_health,
    confirm,
    EASE_BACK_SECONDS,
    EASE_RAD_PER_SECOND,
    EASE_SECONDS,
    ease,
    ease_duration,
    enable_torque,
    interpolate,
    KNEES,
    load_knee_set,
    load_neutral,
    min_jerk,
    NinoError,
    prepare,
    ServoMap,
    speed_report,
    STANCE_SECONDS,
    stand_up_to,
    STARTUP_EASE_SECONDS,
    STARTUP_RAD_PER_SECOND,
)

KEYS = {'w': 'front', 's': 'back', 'a': 't_left', 'd': 't_right', ' ': None, 'x': None}
HELP = __doc__[__doc__.index('    w  front'):__doc__.index('A walk keeps')].rstrip()


def read_key(timeout):
    ready, _, _ = select.select([sys.stdin], [], [], max(0.0, timeout))
    return sys.stdin.read(1) if ready else None


class Teleop:
    """Segments: ('hold',), ('ease', start, end, seconds, next), ('cycle', action)."""

    def __init__(self, bus, servo_map, options, knee, stance_pose):
        self.bus = bus
        self.map = servo_map
        self.options = options
        self.cycle_period = options.cycle_period
        self.knee = knee
        self.actions, self.stance = load_knee_set(knee, servo_map)
        self.pose = list(stance_pose)
        self.want = None
        self.cycles = 0
        self.quit = False
        self.start(('hold',), time.monotonic())

    # -- state ---------------------------------------------------------------

    def start(self, seg, t0):
        self.seg, self.t0 = seg, t0
        if seg[0] == 'cycle':
            self.status(f'walking {seg[1]}')
        elif seg[0] == 'hold':
            self.status('stance')

    def ease_to(self, end, shortest, then, now):
        seconds = ease_duration(self.map, self.pose, end, shortest, EASE_RAD_PER_SECOND)
        self.start(('ease', list(self.pose), list(end), seconds, then), now)

    def status(self, text):
        print(f'\r\033[K[knee_{self.knee}, {self.cycle_period:.1f} s/cycle] {text}',
              end='', flush=True)

    def say(self, text):
        print(f'\r\033[K{text}')
        self.status(self.describe())

    def describe(self):
        kind = self.seg[0]
        heading = None              # the action this segment leads to
        if kind == 'cycle':
            heading = self.seg[1]
            text = f'walking {heading}'
        elif kind == 'hold':
            text = 'stance'
        else:
            nxt = self.seg[4]
            heading = nxt[1] if nxt[0] == 'cycle' else None
            text = f'easing to {heading or "stance"}'
        if self.want != heading:
            text += f' -> {self.want or "stance"} at the cycle end'
        return text

    def in_stance(self):
        return self.seg[0] == 'hold' and self.want is None

    # -- keys ----------------------------------------------------------------

    def key(self, key, now):
        if key in KEYS:
            self.want = KEYS[key]
            self.status(self.describe())
        elif key == 'q':
            self.want = None
            self.quit = True
            self.status(self.describe() + ' (quitting)')
        elif key == 'k':
            if not self.in_stance():
                self.say('k: stop first (space), then switch the knee set in the stance.')
                return
            knee = KNEES[(KNEES.index(self.knee) + 1) % len(KNEES)]
            try:
                actions, stance = load_knee_set(knee, self.map)
            except NinoError as error:
                self.say(f'k: {error}')
                return
            self.knee, self.actions, self.stance = knee, actions, stance
            seconds = ease_duration(self.map, self.pose, stance, STARTUP_EASE_SECONDS,
                                    STARTUP_RAD_PER_SECOND)
            self.start(('ease', list(self.pose), list(stance), seconds, ('hold',)), now)
            self.say(f'Knee set: knee_{knee}; easing to its stance over {seconds:.1f} s.')
        elif key in '+=-':
            if not self.in_stance():
                self.say(f'{key}: change the cycle period in the stance (space first).')
                return
            step = 0.1 if key in '+=' else -0.1
            self.cycle_period = round(min(max(self.cycle_period + step, 0.5), 4.0), 2)
            self.say(speed_report(f'{self.cycle_period:.1f} s', self.actions['front'][0],
                                  self.cycle_period, self.map))
        elif key == 'p':
            self.say(f'knee_{self.knee}, cycle {self.cycle_period:.1f} s, '
                     f'{self.cycles} cycles walked, {self.describe()}')

    # -- control step --------------------------------------------------------

    def step(self, now):
        """Send the pose for now; switch segments when one ends."""
        t = now - self.t0
        kind = self.seg[0]
        if kind == 'hold':
            self.pose = list(self.stance)
            if self.want is not None:
                self.ease_to(self.actions[self.want][0][0], EASE_SECONDS,
                             ('cycle', self.want), now)
                return self.step(now)
        elif kind == 'ease':
            _, start, end, seconds, nxt = self.seg
            s = min(t / seconds, 1.0)
            self.pose = [a + min_jerk(s) * (b - a) for a, b in zip(start, end)]
            if s >= 1.0:
                self.start(nxt, self.t0 + seconds)
        else:
            name = self.seg[1]
            frames = self.actions[name][0]
            if t < self.cycle_period:
                self.pose = interpolate(frames, self.cycle_period, t)
            else:
                self.pose = list(frames[0])
                self.cycles += 1
                self.health()
                end_time = self.t0 + self.cycle_period
                if self.want == name:
                    self.t0 = end_time          # next cycle, no drift
                elif self.want is None:
                    self.ease_to(self.stance, EASE_BACK_SECONDS, ('hold',), end_time)
                else:
                    self.ease_to(self.actions[self.want][0][0], EASE_SECONDS,
                                 ('cycle', self.want), end_time)
        self.bus.send_goals(self.pose)

    def health(self):
        try:
            check_health(self.bus, self.cycles)
        except NinoError as error:
            self.want = None
            self.say(str(error))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    add_bus_options(parser)
    parser.add_argument('--cycle-period', type=float, default=None,
                        help='Seconds per cycle (default from actions/gait.yaml)')
    options = parser.parse_args()
    use_options(options)
    if options.cycle_period <= 0 or options.rate <= 0:
        parser.error('--cycle-period and --rate must be positive.')
    if not sys.stdin.isatty():
        parser.error('run this in a terminal; it reads keys from the keyboard.')

    try:
        servo_map = ServoMap(options.servo_map)
        actions, stance = load_knee_set(options.knee, servo_map)
        for name in ACTIONS:
            print(speed_report(name, actions[name][0], options.cycle_period, servo_map))
        neutral = load_neutral(options.knee, servo_map)
        bus, positions = prepare(options, servo_map, neutral)
    except (NinoError, OSError) as error:
        print(f'\nERROR: {error}')
        return 1

    try:
        confirm(options, f'Torque on, ease to neutral (legs straight), bend down to '
                f'knee_{options.knee}/stance.txt, then follow the keyboard. First test: on a '
                'stand, feet off the ground.')
        enable_torque(bus)
        print('Neutral, then the knee-bent stance...')
        pose = stand_up_to(bus, positions, neutral, stance, options.rate)
        print(HELP)
        teleop = Teleop(bus, servo_map, options, options.knee, pose)
        period = 1.0 / options.rate
        saved = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin)
        try:
            next_tick = time.monotonic()
            while not (teleop.quit and teleop.seg[0] == 'hold'):
                key = read_key(next_tick - time.monotonic())
                now = time.monotonic()
                if key is not None:
                    teleop.key(key, now)
                if now >= next_tick:
                    teleop.step(now)
                    next_tick += period
                    if next_tick < now:             # late (slow read): skip, no burst
                        next_tick = now + period
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
            print()
        if teleop.quit:
            neutral = load_neutral(teleop.knee, servo_map)
            print('Straightening up to neutral...')
            ease(bus, teleop.pose, neutral,
                 ease_duration(servo_map, teleop.pose, neutral, STANCE_SECONDS, 0.8), options.rate)
        print('Standing in neutral. "python3 nino_hw.py relax" releases torque.')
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
