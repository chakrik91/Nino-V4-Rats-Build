#!/usr/bin/env python3
"""Connection check and walk test for the physical Nino robot over a U2D2.

Commands:
  check     Find the U2D2, ping the servos in use (--servos legs: IDs 1-12),
            report model, position, voltage,
            temperature and the offset from stance.txt. No motion.
  read      Print every servo's tick and joint angle (servo_map.yaml), again
            and again with --watch. No motion; use it with torque off to
            measure zero ticks and directions by hand.
  stance    Ease from where the servos are to neutral.txt (legs straight),
            then down to stance.txt (knee bent), and hold.
  run       neutral -> stance -> row 1 -> --cycles cycles of the action ->
            stance -> neutral, hold. The same sequence and timing as the
            Gazebo action_player.
  relax     Turn torque off on all servos (the robot will sag or fall).

The action files are the ones Gazebo plays:
  ../src/nino/config/actions/knee_<forward|backward>/<front|back|t_left|t_right|stance>.txt
Servo IDs, models and the tick <-> angle mapping come from
  ../src/nino/config/servo_map.yaml
No ROS node is started; only dynamixel_sdk (from ROS Jazzy), pyserial and
PyYAML are used.
"""

import argparse
import math
import os
import sys
import time

import serial.tools.list_ports
import yaml

try:
    import dynamixel_sdk as dxl
except ImportError:
    sys.path.append('/opt/ros/jazzy/lib/python3.12/site-packages')
    import dynamixel_sdk as dxl


WORKSPACE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_DIR = os.path.join(WORKSPACE, 'src', 'nino', 'config')
ACTIONS_DIR = os.path.join(CONFIG_DIR, 'actions')
DEFAULT_SERVO_MAP = os.path.join(CONFIG_DIR, 'servo_map.yaml')
ACTIONS = ('front', 'back', 't_left', 't_right')
KNEES = ('backward', 'forward')
# --servos legs: only these joints are pinged, checked, powered and commanded
# (arms, neck and head not connected).
LEG_PREFIXES = ('l_hip', 'r_hip', 'l_knee', 'r_knee', 'l_ankle', 'r_ankle')

# Timing, same as the Gazebo action_player (min-jerk eases, rows linearly
# interpolated and sent at --rate).
STANCE_HOLD_SECONDS = 1.0
EASE_SECONDS = 1.0            # stance (neutral) -> row 1, and between actions
EASE_BACK_SECONDS = 1.0       # last row -> stance
STARTUP_EASE_SECONDS = 2.0    # shortest ease from the present pose to neutral
STANCE_SECONDS = 1.5          # neutral <-> stance (knee bent)
STANCE_HOLD_AFTER = 0.5       # hold in stance before / after walking
# Ease speed caps (rad/s at the fastest joint), so a far-off start is slow.
STARTUP_RAD_PER_SECOND = 0.5
EASE_RAD_PER_SECOND = 1.5

# Dynamixel models on Nino, protocol 1.0. Both use the same control table
# addresses below. max_speed: no-load speed at 12 V (MX-28 55 rpm,
# AX-12A 59 rpm).
MODELS = {
    'MX-28': {'number': 29, 'max_tick': 4095, 'ticks_per_rad': 4096 / (2 * math.pi),
              'max_speed': 55 * 2 * math.pi / 60},
    'AX-12A': {'number': 12, 'max_tick': 1023, 'ticks_per_rad': 1023 / math.radians(300),
               'max_speed': 59 * 2 * math.pi / 60},
    # Same control table, ticks and protocol as the AX-12A, faster (the arms/head on Nino V3).
    'AX-18A': {'number': 18, 'max_tick': 1023, 'ticks_per_rad': 1023 / math.radians(300),
               'max_speed': 97 * 2 * math.pi / 60},
}
ADDR_STATUS_RETURN_LEVEL = 16
ADDR_TORQUE_ENABLE = 24
ADDR_GOAL_POSITION = 30
ADDR_MOVING_SPEED = 32
ADDR_PRESENT_POSITION = 36
ADDR_PRESENT_VOLTAGE = 42
ADDR_PRESENT_TEMPERATURE = 43
ERROR_BITS = (
    'input voltage', 'angle limit', 'overheating', 'range',
    'checksum', 'overload', 'instruction',
)
MIN_VOLTAGE = 9.5
MAX_TEMPERATURE = 65

# Baud rates MX-28 and AX-12A can be set to (2 Mbaud / (n + 1)). The MATLAB
# hardware script (SCRIPTS_T3/TEST0.m) uses 222222 (n = 8).
DEFAULT_BAUD = 222222
DXL_BAUD_RATES = (1000000, 500000, 400000, 250000, 222222, 200000, 117647, 57142)
U2D2_USB_ID = (0x0403, 0x6014)

WRAPPER_HEADER = (0, 0, 2, 254, 0, 0, 0, 0, 51, 0, 0, 46, 0, 0, 0, 0, 6)


class NinoError(RuntimeError):
    pass


# ----------------------------------------------------------------------------
# Servo map and action files
# ----------------------------------------------------------------------------

class ServoMap:
    """servo_map.yaml: joint names, IDs, models, zero ticks and directions."""

    def __init__(self, path):
        with open(path, encoding='utf-8') as f:
            joints = yaml.safe_load(f)['joints']
        self.path = path
        self.names = sorted(joints, key=lambda n: joints[n]['id'])
        self.ids = [joints[n]['id'] for n in self.names]
        if len(set(self.ids)) != len(self.ids):
            raise NinoError(f'{path}: servo IDs are not unique: {self.ids}')
        self.models = []
        for name in self.names:
            model = joints[name]['model']
            if model not in MODELS:
                raise NinoError(f'{path}: {name} has unknown model {model}')
            self.models.append(model)
        self.zero = [joints[n]['zero_tick'] for n in self.names]
        self.direction = [joints[n]['direction'] for n in self.names]

    def __len__(self):
        return len(self.ids)

    def select(self, which):
        """Indices of the servos in use: 'legs' or 'all'."""
        if which == 'all':
            return list(range(len(self.ids)))
        legs = [i for i, n in enumerate(self.names) if n.startswith(LEG_PREFIXES)]
        if which in ('left', 'right'):
            return [i for i in legs if self.names[i].startswith(which[0] + '_')]
        return legs

    def ticks_per_rad(self, index):
        return MODELS[self.models[index]]['ticks_per_rad']

    def max_tick(self, index):
        return MODELS[self.models[index]]['max_tick']

    def angle(self, index, tick):
        return (tick - self.zero[index]) / (self.direction[index] * self.ticks_per_rad(index))

    def distance_rad(self, a, b):
        """Largest joint distance in rad between two tick poses."""
        return max(abs(x - y) / self.ticks_per_rad(i) for i, (x, y) in enumerate(zip(a, b)))


def packet_header(n_servos):
    return (255, 255, 254, 3 * n_servos + 4, 131, ADDR_GOAL_POSITION, 2)


def sync_write_packet(ids, ticks):
    packet = list(packet_header(len(ids)))
    for servo_id, tick in zip(ids, ticks):
        packet += [servo_id, tick & 255, tick >> 8]
    packet.append(255 - (sum(packet[2:]) & 255))
    return bytes(packet)


def load_action(path, servo_map):
    """Read and check an action file. Returns (tick rows in map order, packets)."""
    ids = servo_map.ids
    n = len(ids)
    frames, packets = [], []
    with open(path, encoding='utf-8') as f:
        for number, line in enumerate(f, start=1):
            if not line.strip():
                continue
            where = f'{path}:{number}'
            try:
                values = [int(v) for v in line.split(',')]
            except ValueError:
                raise NinoError(f'{where}: not a list of integers.') from None
            if len(values) != len(WRAPPER_HEADER) + 7 + 3 * n + 1:
                raise NinoError(f'{where}: {len(values)} values, expected '
                                f'{len(WRAPPER_HEADER) + 7 + 3 * n + 1} for {n} servos.')
            if tuple(values[:len(WRAPPER_HEADER)]) != WRAPPER_HEADER:
                raise NinoError(f'{where}: wrong wrapper.')
            packet = values[len(WRAPPER_HEADER):]
            if tuple(packet[:7]) != packet_header(n):
                raise NinoError(f'{where}: wrong SYNC WRITE header.')
            if packet[-1] != 255 - (sum(packet[2:-1]) & 255):
                raise NinoError(f'{where}: bad checksum.')
            ticks = {}
            for k in range(n):
                servo_id, low, high = packet[7 + 3 * k:10 + 3 * k]
                ticks[servo_id] = low + (high << 8)
            if sorted(ticks) != sorted(ids):
                raise NinoError(f'{where}: servo IDs {sorted(ticks)} do not match '
                                f'servo_map.yaml {sorted(ids)}.')
            row = [ticks[i] for i in ids]
            for i, tick in enumerate(row):
                if not 0 <= tick <= servo_map.max_tick(i):
                    raise NinoError(f'{where}: {servo_map.names[i]} (ID {ids[i]}) tick {tick} '
                                    f'outside 0..{servo_map.max_tick(i)}.')
            frames.append(row)
            packets.append(bytes(packet))
    if not frames:
        raise NinoError(f'{path} has no rows.')
    return frames, packets


def gait_cycle_period():
    """Seconds per action file, from actions/gait.yaml (written by export_actions)."""
    try:
        with open(os.path.join(ACTIONS_DIR, 'gait.yaml'), encoding='utf-8') as f:
            return float(yaml.safe_load(f).get('cycle_period', 1.0))
    except (OSError, ValueError, AttributeError):
        return 1.0


def action_path(knee, action):
    return os.path.join(ACTIONS_DIR, f'knee_{knee}', f'{action}.txt')


def load_knee_set(knee, servo_map):
    """{action: (frames, packets)} for the four walks, and the stance pose."""
    actions = {a: load_action(action_path(knee, a), servo_map) for a in ACTIONS}
    stance = load_action(action_path(knee, 'stance'), servo_map)[0][0]
    return actions, stance


def load_neutral(knee, servo_map):
    """neutral.txt (legs straight, arms down); without it: leg zero ticks,
    other servos as in stance.txt."""
    path = action_path(knee, 'neutral')
    if os.path.exists(path):
        return load_action(path, servo_map)[0][0]
    stance = load_action(action_path(knee, 'stance'), servo_map)[0][0]
    return [servo_map.zero[i] if n.startswith(LEG_PREFIXES) else stance[i]
            for i, n in enumerate(servo_map.names)]


def stand_up_to(bus, pose, neutral, stance, rate):
    """From pose: ease to neutral (legs straight), hold, then down to stance."""
    m = bus.map
    pose = ease(bus, pose, neutral,
                ease_duration(m, pose, neutral, STARTUP_EASE_SECONDS, STARTUP_RAD_PER_SECOND), rate)
    time.sleep(STANCE_HOLD_SECONDS)
    pose = ease(bus, pose, stance, ease_duration(m, pose, stance, STANCE_SECONDS, 0.8), rate)
    time.sleep(STANCE_HOLD_AFTER)
    return pose


def peak_speeds(frames, cycle_period, servo_map):
    """Largest joint speed (rad/s) per servo over one cycle of rows."""
    dt = cycle_period / len(frames)
    speeds = [0.0] * len(servo_map)
    for a, b in zip(frames, frames[1:] + frames[:1]):
        for i, (x, y) in enumerate(zip(a, b)):
            speeds[i] = max(speeds[i], abs(y - x) / servo_map.ticks_per_rad(i) / dt)
    return speeds


def speed_report(name, frames, cycle_period, servo_map):
    """One line on how close the fastest joint gets to its servo's top speed."""
    speeds = peak_speeds(frames, cycle_period, servo_map)
    ratios = [s / MODELS[servo_map.models[i]]['max_speed'] for i, s in enumerate(speeds)]
    worst = max(range(len(ratios)), key=ratios.__getitem__)
    note = '' if ratios[worst] < 0.8 else '  <- near or above the servo no-load speed'
    return (f'{name:>8}: {len(frames)} rows, fastest {servo_map.names[worst]} '
            f'{speeds[worst]:.1f} rad/s = {100 * ratios[worst]:.0f}% of '
            f'{servo_map.models[worst]} no-load{note}')


# ----------------------------------------------------------------------------
# Bus
# ----------------------------------------------------------------------------

def describe_error(error_byte):
    return ', '.join(n for bit, n in enumerate(ERROR_BITS) if error_byte & (1 << bit))


def find_port(requested):
    if requested:
        return requested
    ports = list(serial.tools.list_ports.comports())
    for port in ports:
        if (port.vid, port.pid) == U2D2_USB_ID:
            return port.device
    usb_ports = [p.device for p in ports if p.vid is not None]
    if len(usb_ports) == 1:
        return usb_ports[0]
    raise NinoError(
        'No U2D2 found (lsusb should list 0403:6014 Future Technology Devices).'
        + (f' Other serial ports: {usb_ports}; pass one with --port.' if usb_ports else ''))


class Bus:
    def __init__(self, port_name, baud, servo_map, active):
        self.port_name = port_name
        self.map = servo_map
        self.active = list(active)                      # indices into the map
        self.active_ids = [servo_map.ids[i] for i in self.active]
        self.port = dxl.PortHandler(port_name)
        self.packet = dxl.PacketHandler(1.0)
        if not self.port.openPort():
            raise NinoError(f'Cannot open {port_name}. If permission is denied, add your '
                            'user to the dialout group and log in again.')
        # dynamixel_sdk.setBaudRate() only takes standard rates; 222222 is not
        # one. setupPort() hands the rate straight to pyserial, which sets any
        # rate on Linux (the U2D2's FT232H makes 222222 exactly: 12 MHz / 54).
        self.port.baudrate = baud
        if not self.port.setupPort(baud):
            raise NinoError(f'Cannot set {baud} baud on {port_name}.')
        self.baud = baud
        self._status_return = {}

    def close(self):
        self.port.closePort()

    def ping(self, servo_id):
        model, result, error = self.packet.ping(self.port, servo_id)
        return (model if result == dxl.COMM_SUCCESS else None), error

    def read1(self, servo_id, address):
        value, result, error = self.packet.read1ByteTxRx(self.port, servo_id, address)
        self._check(result, error, servo_id, f'read address {address}')
        return value

    def read2(self, servo_id, address):
        value, result, error = self.packet.read2ByteTxRx(self.port, servo_id, address)
        self._check(result, error, servo_id, f'read address {address}')
        return value

    def write1(self, servo_id, address, value):
        self._write(servo_id, address, value, 1)

    def write2(self, servo_id, address, value):
        self._write(servo_id, address, value, 2)

    def _write(self, servo_id, address, value, size):
        if servo_id not in self._status_return:
            self._status_return[servo_id] = self.read1(servo_id, ADDR_STATUS_RETURN_LEVEL)
        txrx = self._status_return[servo_id] >= 2   # levels 0/1 never answer writes
        if size == 1:
            fn = self.packet.write1ByteTxRx if txrx else self.packet.write1ByteTxOnly
        else:
            fn = self.packet.write2ByteTxRx if txrx else self.packet.write2ByteTxOnly
        out = fn(self.port, servo_id, address, value)
        result, error = out if txrx else (out, 0)
        self._check(result, error, servo_id, f'write address {address}')


    def send_packet(self, packet):
        self.port.clearPort()
        if self.port.writePort(packet) != len(packet):
            raise NinoError('Sending to the servos failed (U2D2 unplugged?).')

    def send_goals(self, ticks):
        """SYNC WRITE the goal ticks (full map order) of the servos in use."""
        clipped = [min(max(int(round(t)), 0), self.map.max_tick(i)) for i, t in enumerate(ticks)]
        self.send_packet(sync_write_packet(self.active_ids, [clipped[i] for i in self.active]))
        return clipped

    def _check(self, result, error, servo_id, action):
        if result != dxl.COMM_SUCCESS:
            raise NinoError(f'Servo {servo_id}: {action} failed: '
                            f'{self.packet.getTxRxResult(result)}')
        if error:
            raise NinoError(f'Servo {servo_id} reports error: {describe_error(error)}')


def check_latency_timer(port_name):
    path = f'/sys/bus/usb-serial/devices/{os.path.basename(port_name)}/latency_timer'
    try:
        with open(path) as f:
            latency = int(f.read())
    except (OSError, ValueError):
        return
    if latency > 1:
        print(f'  Note: USB latency timer is {latency} ms; 1 ms makes servo reads (and the '
              f'per-cycle health check) much faster:\n    echo 1 | sudo tee {path}')


def open_bus(options, servo_map):
    port_name = find_port(options.port)
    active = servo_map.select(options.servos)
    print(f'Port: {port_name}')
    print(f'Servos in use ({options.servos}): IDs {[servo_map.ids[i] for i in active]}')
    check_latency_timer(port_name)
    bauds = DXL_BAUD_RATES if options.scan_baud else (options.baud,)
    for baud in bauds:
        bus = Bus(port_name, baud, servo_map, active)
        if any(bus.ping(i)[0] is not None for i in bus.active_ids):
            print(f'Baud rate: {baud}')
            return bus
        bus.close()
    raise NinoError(
        f'{port_name} opened, but no servo answered at {", ".join(map(str, bauds))} baud. '
        'Check robot power, the 3-pin TTL cable on the U2D2, and try --scan-baud.')


def survey(bus, stance=None):
    """Ping and read the servos in use, print a table. Returns (all_ok,
    positions in map order, None for servos not in use)."""
    m = bus.map
    ok = True
    positions = [None] * len(m)
    print(f'\n{"ID":>3}  {"Joint":16} {"Model":6} {"Pos":>5} {"Angle":>7}  {"Volt":>5} '
          f'{"Temp":>4} {"Torque":>6}  {"-stance":>7}  Status')
    for i in bus.active:
        servo_id, name, model_name = m.ids[i], m.names[i], m.models[i]
        model, error = bus.ping(servo_id)
        if model is None:
            print(f'{servo_id:>3}  {name:16} {"-":6} {"-":>5} {"-":>7}  {"-":>5} {"-":>4} '
                  f'{"-":>6}  {"-":>7}  NO RESPONSE')
            ok = False
            continue
        try:
            position = bus.read2(servo_id, ADDR_PRESENT_POSITION)
            voltage = bus.read1(servo_id, ADDR_PRESENT_VOLTAGE) / 10.0
            temperature = bus.read1(servo_id, ADDR_PRESENT_TEMPERATURE)
            torque = bus.read1(servo_id, ADDR_TORQUE_ENABLE)
        except NinoError as read_error:
            print(f'{servo_id:>3}  {name:16} {"":6} {read_error}')
            ok = False
            continue
        problems = []
        if model != MODELS[model_name]['number']:
            problems.append(f'model number {model}, servo_map says {model_name}')
        if error:
            problems.append(describe_error(error))
        if voltage < MIN_VOLTAGE:
            problems.append('LOW VOLTAGE')
        if temperature > MAX_TEMPERATURE:
            problems.append('HOT')
        ok = ok and not problems
        positions[i] = position
        off = f'{position - stance[i]:>+7d}' if stance else f'{"":>7}'
        print(f'{servo_id:>3}  {name:16} {model_name:6} {position:>5} '
              f'{math.degrees(m.angle(i, position)):>6.1f}d  {voltage:>4.1f}V {temperature:>3}C '
              f'{"on" if torque else "off":>6}  {off}  {"; ".join(problems) or "OK"}')
    return ok, positions


def prepare(options, servo_map, target):
    """Open the bus, check the servos in use. Returns (bus, start pose); servos
    not in use start at the target (they are never commanded)."""
    bus = open_bus(options, servo_map)
    ok, positions = survey(bus, target)
    if not ok:
        bus.close()
        raise NinoError('Not all servos in use are healthy; fix the problems above first.')
    return bus, [target[i] if p is None else p for i, p in enumerate(positions)]


def confirm(options, message):
    if options.yes:
        return
    print(f'\n{message}')
    if input('Type "yes" to continue: ').strip().lower() != 'yes':
        raise NinoError('Cancelled.')


MOVING_SPEED = 0   # MX-28 Moving Speed register: 0 = no cap; set by use_options


def enable_torque(bus):
    for servo_id in bus.active_ids:
        # 0 = no cap: the script sets the pace. The old firmware walk used 200
        # (about 23 rpm), so the servos smoothed its fast trajectory themselves.
        bus.write2(servo_id, ADDR_MOVING_SPEED, MOVING_SPEED)
        bus.write1(servo_id, ADDR_TORQUE_ENABLE, 1)
    verify_torque(bus, 1)


def verify_torque(bus, expected):
    wrong = [i for i in bus.active_ids if bus.read1(i, ADDR_TORQUE_ENABLE) != expected]
    if wrong:
        raise NinoError(f'Torque {"enable" if expected else "disable"} did not take effect '
                        f'on servos {wrong}.')


def check_health(bus, index):
    """Read one servo's voltage and temperature; raise if out of limits."""
    servo_id = bus.active_ids[index % len(bus.active_ids)]
    voltage = bus.read1(servo_id, ADDR_PRESENT_VOLTAGE) / 10.0
    temperature = bus.read1(servo_id, ADDR_PRESENT_TEMPERATURE)
    if voltage < MIN_VOLTAGE or temperature > MAX_TEMPERATURE:
        raise NinoError(f'Servo {servo_id} at {voltage:.1f} V / {temperature} C; stopping. '
                        'Charge the battery or let it cool.')
    return servo_id, voltage, temperature


# ----------------------------------------------------------------------------
# Motion
# ----------------------------------------------------------------------------

def min_jerk(s):
    s = min(max(s, 0.0), 1.0)
    return s ** 3 * (10 - 15 * s + 6 * s * s)


def ease_duration(servo_map, start, end, shortest, rad_per_second):
    return max(shortest, servo_map.distance_rad(start, end) / rad_per_second)


def interpolate(frames, cycle_period, t):
    """Pose at time t into a cycle: rows evenly spread, linear in between."""
    f = (t / cycle_period) * len(frames) % len(frames)
    i = int(f)
    a = f - i
    return [x + a * (y - x) for x, y in zip(frames[i], frames[(i + 1) % len(frames)])]


def sleep_until(deadline):
    remaining = deadline - time.monotonic()
    if remaining > 0:
        time.sleep(remaining)


class Timer:
    """Fixed-rate ticks. A late tick (e.g. after a slow read) is skipped, not
    sent in a burst."""

    def __init__(self, rate):
        self.period = 1.0 / rate
        self.start = time.monotonic()
        self.k = 0

    def wait(self):
        self.k += 1
        late = int((time.monotonic() - self.start) / self.period)
        if late > self.k:
            self.k = late
        sleep_until(self.start + self.k * self.period)
        return self.k * self.period


def ease(bus, start, end, seconds, rate):
    timer = Timer(rate)
    while True:
        t = timer.wait()
        s = min(t / seconds, 1.0)
        bus.send_goals([a + min_jerk(s) * (b - a) for a, b in zip(start, end)])
        if s >= 1.0:
            return list(end)


def play_cycles(bus, frames, packets, cycles, cycle_period, rate, raw, on_cycle=None):
    """Play an action for whole cycles; returns the last pose sent (row 1)."""
    total = cycles * cycle_period
    if raw:
        # The stored packets, as-is, one per row (rows 2..50, 1, 2.. ; row 1
        # was reached by the ease before).
        if len(bus.active) != len(bus.map):
            # Same rows, only the servos in use (the stored packets name all 20).
            packets = [sync_write_packet(bus.active_ids, [f[i] for i in bus.active])
                       for f in frames]
        row_time = cycle_period / len(packets)
        started = time.monotonic()
        for k in range(1, cycles * len(packets) + 1):
            sleep_until(started + k * row_time)
            bus.send_packet(packets[k % len(packets)])
            if k % len(packets) == 0 and on_cycle:
                on_cycle(k // len(packets))
        return list(frames[0])
    timer = Timer(rate)
    done = 0
    while True:
        t = min(timer.wait(), total)
        bus.send_goals(interpolate(frames, cycle_period, t))
        if int(t / cycle_period + 1e-9) > done:
            done = int(t / cycle_period + 1e-9)
            if on_cycle:
                on_cycle(done)
        if t >= total:
            return list(frames[0])


# ----------------------------------------------------------------------------
# Commands
# ----------------------------------------------------------------------------

def command_check(options, servo_map):
    _, stance = load_knee_set(options.knee, servo_map)
    bus = open_bus(options, servo_map)
    try:
        ok, _ = survey(bus, stance)
    finally:
        bus.close()
    print(f'\n"-stance" = present tick minus knee_{options.knee}/stance.txt.')
    print(f'\nConnection OK: all {len(bus.active)} servos in use respond.' if ok
          else '\nProblems found; fix them before moving the robot.')
    return 0 if ok else 1


def command_read(options, servo_map):
    bus = open_bus(options, servo_map)
    try:
        while True:
            lines = []
            for i in bus.active:
                try:
                    tick = bus.read2(servo_map.ids[i], ADDR_PRESENT_POSITION)
                except NinoError:
                    tick = None
                angle = '   ---' if tick is None else f'{math.degrees(servo_map.angle(i, tick)):6.1f}'
                tick_s = '  ---' if tick is None else f'{tick:5d}'
                lines.append(f'{servo_map.ids[i]:>3} {servo_map.names[i]:16} {tick_s} {angle} deg')
            half = (len(lines) + 1) // 2
            out = [f'{a:<40}{b}' for a, b in zip(lines[:half], lines[half:] + [''])]
            if options.watch:
                print('\033[H\033[J' + 'tick and URDF angle (servo_map.yaml); Ctrl+C to quit\n')
            print('\n'.join(out))
            if not options.watch:
                return 0
            time.sleep(0.2)
    except KeyboardInterrupt:
        return 0
    finally:
        bus.close()


def command_stance(options, servo_map):
    _, stance = load_knee_set(options.knee, servo_map)
    neutral = load_neutral(options.knee, servo_map)
    bus, positions = prepare(options, servo_map, neutral)
    try:
        confirm(options, f'Torque on, ease to neutral (legs straight), then bend down to '
                f'knee_{options.knee}/stance.txt and hold. Support it, or put it on a stand.')
        enable_torque(bus)
        stand_up_to(bus, positions, neutral, stance, options.rate)
        print('Holding the knee-bent stance. "python3 neutral.py" straightens up, '
              '"python3 nino_hw.py relax" releases torque.')
    finally:
        bus.close()
    return 0


def command_run(options, servo_map):
    actions, stance = load_knee_set(options.knee, servo_map)
    neutral = load_neutral(options.knee, servo_map)
    frames, packets = actions[options.action]
    if options.cycle_period <= 0 or options.cycles < 1:
        raise NinoError('--cycle-period must be positive and --cycles at least 1.')
    print(f'Action: knee_{options.knee}/{options.action}.txt, {options.cycles} cycles of '
          f'{options.cycle_period:.2f} s, '
          + ('stored packets sent as-is, one per row' if options.raw
             else f'rows interpolated and sent at {options.rate:.0f} Hz'))
    print(speed_report(options.action, frames, options.cycle_period, servo_map))
    if options.dry_run:
        print(f'Neutral: {neutral}\nStance:  {stance}\nRow 1:   {frames[0]}\n'
              f'Stance is {math.degrees(servo_map.distance_rad(neutral, stance)):.1f} deg from '
              'neutral at the furthest joint.\n'
              f'Row 1 is {math.degrees(servo_map.distance_rad(stance, frames[0])):.1f} deg '
              'from the stance at the furthest joint. Dry run: nothing sent.')
        return 0

    bus, positions = prepare(options, servo_map, neutral)
    try:
        confirm(options, f'Torque on, ease to neutral, bend to the stance, walk '
                f'{options.action} for {options.cycles} cycles, back to the stance, straighten '
                'up to neutral and hold. Ctrl+C stops at once; the servos then hold their last '
                'position. First test: on a stand, feet off the ground.')
        enable_torque(bus)
        print('Neutral, then the knee-bent stance...')
        pose = stand_up_to(bus, positions, neutral, stance, options.rate)
        pose = ease(bus, pose, frames[0],
                    ease_duration(servo_map, pose, frames[0], EASE_SECONDS, EASE_RAD_PER_SECOND),
                    options.rate)

        def on_cycle(n):
            servo_id, voltage, temperature = check_health(bus, n - 1)
            print(f'  cycle {n}/{options.cycles} (servo {servo_id}: {voltage:.1f} V, '
                  f'{temperature} C)')

        print(f'Walking {options.action}...')
        pose = play_cycles(bus, frames, packets, options.cycles, options.cycle_period,
                           options.rate, options.raw, on_cycle)
        print('Back to the stance, then up to neutral...')
        pose = ease(bus, pose, stance,
                    ease_duration(servo_map, pose, stance, EASE_BACK_SECONDS, EASE_RAD_PER_SECOND),
                    options.rate)
        time.sleep(STANCE_HOLD_AFTER)
        ease(bus, pose, neutral, ease_duration(servo_map, pose, neutral, STANCE_SECONDS, 0.8),
             options.rate)
        print('Standing in neutral. "python3 nino_hw.py relax" releases torque.')
    finally:
        bus.close()
    return 0


def read_frames(path, servo_map):
    """Keyframe file (frame N / delay_ms / pause_ms / id,tick) -> [(label, delay, pause, {id: tick})]."""
    frames = []
    with open(path, encoding='utf-8') as f:
        for number, raw in enumerate(f, start=1):
            text = raw.strip()
            label = text.split('#', 1)[1].strip() if '#' in text else ''
            line = text.split('#')[0].strip()
            if not line or line.lower() == 'motor_id,position':
                continue
            where = f'{path}:{number}'
            if line.lower().startswith('frame'):
                frames.append([label or line, 0.0, 0.0, {}])
                continue
            if not frames:
                raise NinoError(f'{where}: data before the first "frame" line')
            key, _, value = line.replace(' ', '').partition(',')
            try:
                value = int(value)
            except ValueError:
                raise NinoError(f'{where}: cannot read "{line}"') from None
            if key.lower() == 'delay_ms':
                frames[-1][1] = value / 1000.0
            elif key.lower() == 'pause_ms':
                frames[-1][2] = value / 1000.0
            elif key.isdigit() and int(key) in servo_map.ids:
                i = servo_map.ids.index(int(key))
                if not 0 <= value <= servo_map.max_tick(i):
                    raise NinoError(f'{where}: tick {value} outside 0..{servo_map.max_tick(i)}')
                frames[-1][3][int(key)] = value
            else:
                raise NinoError(f'{where}: cannot read "{line}"')
    if not frames:
        raise NinoError(f'{path} has no frames')
    return [tuple(f) for f in frames]


def is_row_file(path):
    """True for the walking action format (one SYNC WRITE packet per line)."""
    with open(path, encoding='utf-8') as f:
        for raw in f:
            line = raw.split('#')[0].strip()
            if line:
                return line.count(',') > 20
    return False


def command_rows(options, servo_map):
    """Packet-per-line file (frames_to_action): one line every --row-ms."""
    rows, _ = load_action(options.file, servo_map)
    row_s = options.row_ms / 1000.0 / options.speed
    total = len(rows) * row_s
    print(f'{options.file}: {len(rows)} lines x {row_s * 1000:.0f} ms = {total:.1f} s, '
          f'servos: {options.servos}')
    print(speed_report(os.path.basename(options.file), rows, total, servo_map))
    if options.dry_run:
        print(f'Line 1:    {rows[0]}\nLast line: {rows[-1]}\nDry run: nothing sent.')
        return 0
    bus, positions = prepare(options, servo_map, rows[0])
    try:
        confirm(options, f'Torque on, ease to line 1, then send {len(rows)} lines '
                f'({total:.1f} s) and hold the last one. Support the robot.')
        enable_torque(bus)
        ease(bus, positions, rows[0], ease_duration(servo_map, positions, rows[0],
             STARTUP_EASE_SECONDS, STARTUP_RAD_PER_SECOND), options.rate)
        started = time.monotonic()
        for k, row in enumerate(rows[1:], start=1):
            sleep_until(started + k * row_s)
            bus.send_goals(row)
        print('Done; holding the last line. "python3 nino_hw.py relax" releases torque.')
    finally:
        bus.close()
    return 0


def command_frames(options, servo_map):
    if is_row_file(options.file):
        return command_rows(options, servo_map)
    frames = read_frames(options.file, servo_map)
    neutral = load_neutral(options.knee, servo_map)
    poses, pose = [], list(neutral)
    for _, _, _, ticks in frames:                 # IDs missing from a frame keep their tick
        pose = [ticks.get(servo_map.ids[i], pose[i]) for i in range(len(pose))]
        poses.append(pose)
    total = sum(d + p for _, d, p, _ in frames) / options.speed
    print(f'{options.file}: {len(frames)} frames, {total:.1f} s, servos: {options.servos}')
    used = {i for _, _, _, t in frames for i in t}
    active = {servo_map.ids[i] for i in servo_map.select(options.servos)}
    if used - active:
        print(f'  Note: IDs {sorted(used - active)} are in the file but not driven (--servos {options.servos}).')
    if options.dry_run:
        for (label, d, p, _), pz in zip(frames, poses):
            print(f'  {label:32s} move {d / options.speed:.2f} s, hold {p / options.speed:.2f} s')
        return 0
    bus, positions = prepare(options, servo_map, poses[0])
    try:
        confirm(options, f'Torque on, ease to the first frame, then play {len(frames)} frames '
                f'({total:.1f} s) and hold the last one. Support the robot.')
        enable_torque(bus)
        start = ease_duration(servo_map, positions, poses[0], STARTUP_EASE_SECONDS,
                              STARTUP_RAD_PER_SECOND)
        current = ease(bus, positions, poses[0], max(start, frames[0][1] / options.speed), options.rate)
        time.sleep(frames[0][2] / options.speed)
        for (label, delay, pause, _), target in zip(frames[1:], poses[1:]):
            print(f'  {label}')
            current = ease(bus, current, target, max(delay / options.speed, 0.05), options.rate)
            time.sleep(pause / options.speed)
        print('Done; holding the last frame. "python3 nino_hw.py relax" releases torque.')
    finally:
        bus.close()
    return 0


def command_relax(options, servo_map):
    bus = open_bus(options, servo_map)
    try:
        confirm(options, 'Torque will be turned off; the robot will sag or fall. Hold it first.')
        for servo_id in bus.active_ids:
            bus.write1(servo_id, ADDR_TORQUE_ENABLE, 0)
        verify_torque(bus, 0)
        print('Torque off on all servos.')
    finally:
        bus.close()
    return 0


def add_bus_options(parser):
    parser.add_argument('--port', help='Serial port (default: auto-detect the U2D2).')
    parser.add_argument('--baud', type=int, default=DEFAULT_BAUD,
                        help=f'Bus baud rate (default {DEFAULT_BAUD}, as in the MATLAB TEST0.m).')
    parser.add_argument('--scan-baud', action='store_true',
                        help='Try every MX-28/AX baud rate until a servo answers.')
    parser.add_argument('--servo-map', default=DEFAULT_SERVO_MAP,
                        help='servo_map.yaml (default: ../src/nino/config/servo_map.yaml).')
    parser.add_argument('--servos', choices=('legs', 'left', 'right', 'all'), default=None,
                        help='legs (default): only the 12 leg servos. left / right: one leg only '
                        '(6 servos). all: all 20 (arms, neck, head too).')
    parser.add_argument('--knee', choices=KNEES, default='forward',
                        help='Which action set: knee_forward (default) or knee_backward.')
    parser.add_argument('--rate', type=float, default=100.0,
                        help='Goal update rate in Hz (default 100, as in Gazebo).')
    parser.add_argument('-y', '--yes', action='store_true',
                        help='Skip the "type yes" safety prompt.')
    parser.add_argument('--moving-speed', type=int, default=None,
                        help='MX-28 Moving Speed register for the legs, 0-1023 (0 = no cap, '
                        'about 0.114 rpm per unit). Default: moving_speed in the action '
                        "folder's gait.yaml, else 0. The firmware walk uses 200.")
    parser.add_argument('--actions-dir', default=ACTIONS_DIR,
                        help='Folder with knee_*/ action files and gait.yaml (default: '
                        '../src/nino/config/actions; the old firmware walk: '
                        '../src/nino/config/actions_firmware).')


def use_options(options):
    """Apply --actions-dir; fill --cycle-period from that folder's gait.yaml."""
    global ACTIONS_DIR, MOVING_SPEED
    command = getattr(options, 'command', None)
    if options.servos is None:
        options.servos = 'legs'
    ACTIONS_DIR = os.path.abspath(os.path.expanduser(options.actions_dir))
    if getattr(options, 'cycle_period', 0.0) is None:
        options.cycle_period = gait_cycle_period()
    speed = options.moving_speed
    if speed is None and command == 'frames':
        speed = 0                       # gestures set their own pace (delay_ms)
    if speed is None:
        try:
            with open(os.path.join(ACTIONS_DIR, 'gait.yaml'), encoding='utf-8') as f:
                speed = int(yaml.safe_load(f).get('moving_speed', 0))
        except (OSError, ValueError, AttributeError):
            speed = 0
    if not 0 <= speed <= 1023:
        raise SystemExit('--moving-speed must be 0..1023.')
    MOVING_SPEED = speed
    if speed:
        print(f'Servo Moving Speed capped at {speed} (about {speed * 0.114:.0f} rpm).')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    add_bus_options(parser)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('check', help='Ping and read all servos; no motion.')
    read = commands.add_parser('read', help='Print ticks and joint angles; no motion.')
    read.add_argument('--watch', action='store_true', help='Refresh 5 times a second.')
    commands.add_parser('stance', help='Ease to stance.txt and hold.')
    run = commands.add_parser('run', help='Play an action file (as in Gazebo).')
    run.add_argument('action', nargs='?', choices=ACTIONS, default='front',
                     help='front (default), back, t_left or t_right.')
    run.add_argument('--cycles', type=int, default=3, help='Cycles to walk (default 3).')
    run.add_argument('--cycle-period', type=float, default=None,
                     help='Seconds per cycle (default from actions/gait.yaml: the timing the '
                     'files were generated and Gazebo-tested with)')
    run.add_argument('--raw', action='store_true',
                     help='Send the stored packets as-is, one per row, instead of '
                     'interpolating at --rate.')
    run.add_argument('--dry-run', action='store_true',
                     help='Check the files and print the plan; no bus needed.')
    frames = commands.add_parser('frames', help='Play a keyframe file (get-up etc.) or a '
                                 'packet-per-line file (frames_to_action), leg servos only '
                                 'by default.')
    frames.add_argument('file', help='e.g. ../src/nino/config/poses/both_arms_wave.txt')
    frames.add_argument('--speed', type=float, default=1.0, help='time scale: 0.5 = half speed')
    frames.add_argument('--row-ms', type=float, default=20.0,
                        help='ms per line for packet-per-line files (frames_to_action, '
                        'default 20)')
    frames.add_argument('--dry-run', action='store_true', help='Print the frames; no bus needed.')
    commands.add_parser('relax', help='Torque off on all servos.')
    options = parser.parse_args()
    use_options(options)
    if options.rate <= 0:
        parser.error('--rate must be positive.')
    if getattr(options, 'speed', 1.0) <= 0:
        parser.error('--speed must be positive.')
    handlers = {'check': command_check, 'read': command_read, 'stance': command_stance,
                'run': command_run, 'frames': command_frames, 'relax': command_relax}
    try:
        servo_map = ServoMap(options.servo_map)
        return handlers[options.command](options, servo_map)
    except (NinoError, OSError) as error:
        print(f'\nERROR: {error}')
        return 1
    except KeyboardInterrupt:
        print('\nStopped by user; servos hold their last position.')
        return 130


if __name__ == '__main__':
    sys.exit(main())
