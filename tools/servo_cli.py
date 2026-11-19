"""Read the Nino servos on a U2D2, move one joint, or play a walk file.

Finds the adapter on its own (FTDI 0403:6014 or ROBOTIS CDC 16d0:06a7),
prints present position for IDs 1-20, then takes lines of "id goal".
"walk" plays front_old.txt. "walk front" plays txt/front.txt.
"walk_vel" plays vel/out/knee_forward/front.txt. Each eases to line 1 over
2 s, then sends every later line as one sync-write of all 20 servos, 10 ms
apart.

    python tools/servo_cli.py
    python tools/servo_cli.py --port COM10

IDs 1-12 are MX-28 (goal 0..4095). IDs 13-20 are AX-18 (goal 0..1023).
Needs pyserial: pip install pyserial
"""

import argparse
import sys
import time
from pathlib import Path

import serial
import serial.tools.list_ports

BAUD = 222222
SERVO_IDS = range(1, 21)
MX_LAST_ID = 12
MX_LIMIT = 4095
AX_LIMIT = 1023
MOVE_SPEED = 50
ADDR_TORQUE = 24
ADDR_GOAL = 30
ADDR_SPEED = 32
ADDR_PRESENT = 36
REPO = Path(__file__).resolve().parents[1]
WALK_FILE = REPO / 'txt' / 'front.txt'
WALK_OLD_FILE = REPO / 'front_old.txt'
WALK_VEL_FILE = REPO / 'vel' / 'out' / 'knee_forward' / 'front.txt'
WALK_LINE_S = 0.010
WALK_EASE_S = 2.0
WALK_WRAP = (0, 0, 2, 254, 0, 0, 0, 0, 51, 0, 0, 46, 0, 0, 0, 0, 6)
WALK_HEADER = (255, 255, 254, 64, 131, 30, 2)
U2D2_IDS = ((0x0403, 0x6014), (0x16D0, 0x06A7))
ESP_VID = 0x303A


class BusError(RuntimeError):
    pass


def checksum(payload):
    return (~sum(payload)) & 0xFF


def instruction(servo_id, inst, params=b''):
    body = bytes((servo_id, len(params) + 2, inst)) + params
    return b'\xff\xff' + body + bytes((checksum(body),))


def limit_for(servo_id):
    return MX_LIMIT if servo_id <= MX_LAST_ID else AX_LIMIT


def parse_status(buf, servo_id):
    """Return (error, params) for the first valid status packet, or None."""
    data = buf
    while len(data) >= 6:
        if data[0] != 0xFF or data[1] != 0xFF:
            data = data[1:]
            continue
        length = data[3]
        total = length + 4
        if length < 2 or total > len(data):
            return None
        if data[2] != servo_id or checksum(data[2:total - 1]) != data[total - 1]:
            data = data[1:]
            continue
        return data[4], bytes(data[5:total - 1])
    return None


class Bus:
    def __init__(self, port_name):
        self.port_name = port_name
        self.ser = serial.Serial(port_name, BAUD, timeout=0.02, write_timeout=0.3)

    def close(self):
        self.ser.close()

    def transact(self, packet, servo_id, wait=0.08):
        self.ser.reset_input_buffer()
        self.ser.write(packet)
        self.ser.flush()
        deadline = time.monotonic() + wait
        buf = bytearray()
        while time.monotonic() < deadline:
            chunk = self.ser.read(64)
            if not chunk:
                continue
            buf += chunk
            found = parse_status(buf, servo_id)
            if found is not None:
                time.sleep(0.008)
                return found
        time.sleep(0.008)
        return None

    def ping(self, servo_id):
        return self.transact(instruction(servo_id, 0x01), servo_id) is not None

    def read_position(self, servo_id):
        reply = self.transact(instruction(servo_id, 0x02, bytes((ADDR_PRESENT, 2))), servo_id)
        if reply is None or reply[0] != 0 or len(reply[1]) < 2:
            return None
        return reply[1][0] | (reply[1][1] << 8)

    def write(self, servo_id, address, data):
        reply = self.transact(instruction(servo_id, 0x03, bytes((address,)) + data), servo_id, wait=0.04)
        if reply is None:
            return True
        return reply[0] == 0

    def move(self, servo_id, goal):
        speed = bytes((MOVE_SPEED & 0xFF, (MOVE_SPEED >> 8) & 0xFF))
        goal_bytes = bytes((goal & 0xFF, (goal >> 8) & 0xFF))
        if not self.write(servo_id, ADDR_SPEED, speed):
            return False
        if not self.write(servo_id, ADDR_GOAL, goal_bytes):
            return False
        return self.write(servo_id, ADDR_TORQUE, b'\x01')

    def send_sync(self, ticks):
        """One broadcast Goal Position write. The wrapper in the text file is not sent."""
        packet = bytearray((0xFF, 0xFF, 0xFE, 3 * len(ticks) + 4, 0x83, ADDR_GOAL, 2))
        for index, tick in enumerate(ticks):
            servo_id = index + 1
            tick = max(0, min(limit_for(servo_id), int(tick)))
            packet.append(servo_id)
            packet.append(tick & 0xFF)
            packet.append((tick >> 8) & 0xFF)
        packet.append(checksum(packet[2:]))
        self.ser.write(packet)
        self.ser.flush()


def port_rank(port):
    identity = (port.vid, port.pid)
    if identity in U2D2_IDS:
        return 0
    if port.vid == ESP_VID:
        return 2
    text = f'{port.description} {port.hwid}'.lower()
    if 'jtag' in text or 'espressif' in text:
        return 2
    return 1


def find_port(requested):
    if requested:
        bus = Bus(requested)
        if any(bus.ping(servo_id) for servo_id in (1, 2, 13)):
            return bus
        bus.close()
        raise BusError(f'{requested} opened at {BAUD}, but no servo answered.')

    ports = sorted(serial.tools.list_ports.comports(), key=port_rank)
    if not ports:
        raise BusError('No COM ports are present.')
    tried = []
    for port in ports:
        if port_rank(port) == 2:
            continue
        tried.append(port.device)
        try:
            bus = Bus(port.device)
        except serial.SerialException:
            continue
        if any(bus.ping(servo_id) for servo_id in (1, 2, 13)):
            return bus
        bus.close()
    raise BusError(
        f'No servo answered at {BAUD}.'
        + (f' Tried {", ".join(tried)}.' if tried else ' Plug in the U2D2.')
    )


def print_positions(bus):
    print('positions')
    for servo_id in SERVO_IDS:
        if not bus.ping(servo_id):
            print(f'id {servo_id} no reply')
            continue
        position = bus.read_position(servo_id)
        if position is None:
            print(f'id {servo_id} position was not read')
            continue
        print(f'id {servo_id} position {position}')


def min_jerk(s):
    s = min(1.0, max(0.0, s))
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)


def load_front(path):
    """Each line is 85 numbers: 17-number wrapper, then one SYNC WRITE of 20 servos."""
    rows = []
    text = path.read_text(encoding='utf-8')
    for number, raw in enumerate(text.splitlines(), start=1):
        line = raw.strip()
        if not line:
            continue
        try:
            values = [int(part) for part in line.split(',')]
        except ValueError:
            raise BusError(f'{path}:{number} is not a list of numbers.') from None
        if len(values) != 85 or tuple(values[:17]) != WALK_WRAP:
            raise BusError(f'{path}:{number} is not an 85-number walk line.')
        packet = values[17:]
        if tuple(packet[:7]) != WALK_HEADER:
            raise BusError(f'{path}:{number} has the wrong SYNC WRITE header.')
        if packet[-1] != (255 - (sum(packet[2:-1]) & 255)):
            raise BusError(f'{path}:{number} has a bad checksum.')
        pose = []
        for index in range(20):
            servo_id, low, high = packet[7 + 3 * index:10 + 3 * index]
            tick = low + (high << 8)
            if servo_id != index + 1 or tick > limit_for(servo_id):
                raise BusError(f'{path}:{number} servo {servo_id} tick {tick} is not valid.')
            pose.append(tick)
        rows.append(pose)
    if len(rows) < 2:
        raise BusError(f'{path} has no walk lines.')
    return rows


def ease_pose(bus, start, end, seconds):
    period = 0.01
    steps = max(1, int(round(seconds / period)))
    begun = time.perf_counter()
    for step in range(1, steps + 1):
        shaped = min_jerk(step / steps)
        pose = [int(round(a + shaped * (b - a))) for a, b in zip(start, end)]
        bus.send_sync(pose)
        remain = begun + step * period - time.perf_counter()
        if remain > 0:
            time.sleep(remain)


def prepare_walk(bus):
    """Speed 0 lets the 10 ms lines set the pace. Torque on so the goals move."""
    for servo_id in SERVO_IDS:
        bus.write(servo_id, ADDR_SPEED, b'\x00\x00')
        bus.write(servo_id, ADDR_TORQUE, b'\x01')


def present_pose(bus, fallback):
    pose = []
    for index, servo_id in enumerate(SERVO_IDS):
        position = bus.read_position(servo_id)
        pose.append(fallback[index] if position is None else position)
    return pose


def play_walk(bus, name, path):
    if not path.is_file():
        print(f'{path} is missing')
        return
    try:
        rows = load_front(path)
    except BusError as exc:
        print(exc)
        return
    print(f'{name}: {len(rows)} lines, easing to line 1 over {WALK_EASE_S:.0f} s')
    prepare_walk(bus)
    start = present_pose(bus, rows[0])
    try:
        ease_pose(bus, start, rows[0], WALK_EASE_S)
        print(f'walking every {WALK_LINE_S * 1000:.0f} ms. Ctrl+C stops')
        begun = time.perf_counter()
        sent = 1
        while True:
            deadline = begun + sent * WALK_LINE_S
            now = time.perf_counter()
            if now - deadline > WALK_LINE_S:
                late = int((now - begun) / WALK_LINE_S)
                if late > sent:
                    sent = late
                continue
            remain = deadline - now
            if remain > 0:
                time.sleep(remain)
            bus.send_sync(rows[sent % len(rows)])
            sent += 1
    except KeyboardInterrupt:
        print()
    for servo_id in SERVO_IDS:
        speed = bytes((MOVE_SPEED & 0xFF, (MOVE_SPEED >> 8) & 0xFF))
        bus.write(servo_id, ADDR_SPEED, speed)
    print(f'{name} stopped')


def parse_command(line):
    text = line.replace(',', ' ').split()
    if len(text) != 2:
        return None
    try:
        servo_id = int(text[0])
        goal = int(text[1])
    except ValueError:
        return None
    return servo_id, goal


def command_loop(bus):
    print('Enter id and goal, for example: 3 2100')
    print('walk plays front_old.txt. walk front plays txt/front.txt.')
    print('walk_vel plays vel/out/knee_forward/front.txt.')
    print('r reads again, q quits.')
    while True:
        try:
            line = input('servo> ').strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return
        if line.lower() in ('q', 'quit', 'exit'):
            return
        if line.lower() in ('r', 'read'):
            print_positions(bus)
            continue
        if line.lower() == 'walk front':
            play_walk(bus, 'walk front', WALK_FILE)
            continue
        if line.lower() == 'walk_vel':
            play_walk(bus, 'walk_vel', WALK_VEL_FILE)
            continue
        if line.lower() == 'walk':
            play_walk(bus, 'walk', WALK_OLD_FILE)
            continue
        if not line:
            continue
        command = parse_command(line)
        if command is None:
            print('Use: id goal')
            continue
        servo_id, goal = command
        if servo_id not in SERVO_IDS:
            print('id must be 1..20')
            continue
        limit = limit_for(servo_id)
        if goal < 0 or goal > limit:
            print(f'id {servo_id} goal must be 0..{limit}')
            continue
        if not bus.ping(servo_id):
            print(f'id {servo_id} no reply')
            continue
        if not bus.move(servo_id, goal):
            print(f'id {servo_id} did not take goal {goal}')
            continue
        print(f'id {servo_id} goal {goal}')


def main():
    parser = argparse.ArgumentParser(description='Read Nino servos, then move one by id and goal.')
    parser.add_argument('--port', help='COM port. Omit to scan for the U2D2.')
    args = parser.parse_args()
    try:
        bus = find_port(args.port)
    except (BusError, serial.SerialException) as exc:
        print(exc, file=sys.stderr)
        return 1
    print(f'Port: {bus.port_name} at {BAUD}')
    try:
        print_positions(bus)
        command_loop(bus)
    finally:
        bus.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
