"""Action files: the Perro text format, for Nino's 20 servos.

One line = one pose of every servo = comma-separated integers:

  values 1-17   the wrapper 0,0,2,254,0,0,0,0,51,0,0,46,0,0,0,0,6 (as on
                Perro: check it, then ignore it; never send it)
  values 18-    a ready-to-send Dynamixel protocol 1.0 SYNC WRITE packet:
                255,255, 254 (broadcast), length (= 3 * servos + 4),
                131 (SYNC WRITE), 30 (Goal Position), 2 (bytes per servo),
                then per servo: id, tick low byte, tick high byte,
                then checksum = 255 - (sum of bytes 2.. AND 255)

With 20 servos a line has 17 + 68 = 85 values. Timing is not stored: walks
are one cycle, rows evenly spaced over the cycle period.

Ticks and joint angles (URDF radians) are converted with config/servo_map.yaml:
    tick = zero_tick + direction * angle * ticks_per_rad(model)
"""

import math
import os

import yaml

WRAPPER_HEADER = (0, 0, 2, 254, 0, 0, 0, 0, 51, 0, 0, 46, 0, 0, 0, 0, 6)
SYNC_WRITE = 131
GOAL_POSITION = 30

# Dynamixel models on Nino: ticks over the full range and that range in radians.
MODELS = {
    'MX-28': {'max_tick': 4095, 'ticks_per_rad': 4096 / (2 * math.pi)},
    'AX-12A': {'max_tick': 1023, 'ticks_per_rad': 1023 / math.radians(300)},
    'AX-18A': {'max_tick': 1023, 'ticks_per_rad': 1023 / math.radians(300)},
}


def default_config_dir():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('nino'), 'config')


class ServoMap:
    """Joint <-> servo mapping from servo_map.yaml."""

    def __init__(self, path=None):
        path = path or os.path.join(default_config_dir(), 'servo_map.yaml')
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
        self.path = path
        self.joints = data['joints']
        # Rows list servos in ID order, as the Perro files do.
        self.order = sorted(self.joints, key=lambda n: self.joints[n]['id'])
        ids = [self.joints[n]['id'] for n in self.order]
        if len(set(ids)) != len(ids):
            raise ValueError(f'{path}: servo IDs are not unique: {ids}')
        for name in self.order:
            if self.joints[name]['model'] not in MODELS:
                raise ValueError(f'{path}: {name} has unknown model {self.joints[name]["model"]}')

    def ids(self):
        return [self.joints[n]['id'] for n in self.order]

    def to_ticks(self, angles):
        """{joint: rad} -> list of ticks in ID order. Raises if out of range."""
        ticks = []
        for name in self.order:
            j = self.joints[name]
            model = MODELS[j['model']]
            tick = round(j['zero_tick'] + j['direction'] * angles.get(name, 0.0) * model['ticks_per_rad'])
            if not 0 <= tick <= model['max_tick']:
                raise ValueError(f'{name} (ID {j["id"]}): tick {tick} outside 0..{model["max_tick"]}')
            ticks.append(tick)
        return ticks

    def to_angles(self, ticks):
        """List of ticks in ID order -> {joint: rad}."""
        out = {}
        for name, tick in zip(self.order, ticks):
            j = self.joints[name]
            out[name] = (tick - j['zero_tick']) / (j['direction'] * MODELS[j['model']]['ticks_per_rad'])
        return out


def packet_header(n_servos):
    return (255, 255, 254, 3 * n_servos + 4, SYNC_WRITE, GOAL_POSITION, 2)


def format_row(ids, ticks):
    """One action-file line for servo IDs and their ticks."""
    packet = list(packet_header(len(ids)))
    for servo_id, tick in zip(ids, ticks):
        packet += [servo_id, tick & 255, tick >> 8]
    packet.append(255 - (sum(packet[2:]) & 255))
    return ','.join(str(v) for v in WRAPPER_HEADER + tuple(packet))


def parse_row(line, ids):
    """Validate one line and return ticks in the order of ids."""
    values = [int(v) for v in line.strip().split(',')]
    n = len(ids)
    if len(values) != len(WRAPPER_HEADER) + 7 + 3 * n + 1:
        raise ValueError(f'expected {len(WRAPPER_HEADER) + 7 + 3 * n + 1} values, got {len(values)}')
    if tuple(values[:len(WRAPPER_HEADER)]) != WRAPPER_HEADER:
        raise ValueError('wrong wrapper')
    packet = values[len(WRAPPER_HEADER):]
    if tuple(packet[:7]) != packet_header(n):
        raise ValueError('wrong packet header')
    if packet[-1] != 255 - (sum(packet[2:-1]) & 255):
        raise ValueError('bad checksum')
    ticks = {}
    for k in range(n):
        servo_id, low, high = packet[7 + 3 * k:10 + 3 * k]
        ticks[servo_id] = low + (high << 8)
    if sorted(ticks) != sorted(ids):
        raise ValueError(f'servo IDs {sorted(ticks)} do not match the servo map {sorted(ids)}')
    return [ticks[i] for i in ids]


def write_action(path, servo_map, poses):
    """Write a list of {joint: rad} poses as an action file."""
    ids = servo_map.ids()
    with open(path, 'w', encoding='utf-8') as f:
        for pose in poses:
            f.write(format_row(ids, servo_map.to_ticks(pose)) + '\n')


def read_action(path, servo_map):
    """Read an action file into a list of {joint: rad} poses."""
    ids = servo_map.ids()
    poses = []
    with open(path, encoding='utf-8') as f:
        for number, line in enumerate(f, start=1):
            if not line.strip():
                continue
            try:
                poses.append(servo_map.to_angles(parse_row(line, ids)))
            except ValueError as error:
                raise ValueError(f'{path}:{number}: {error}') from error
    if not poses:
        raise ValueError(f'{path} has no rows')
    return poses
