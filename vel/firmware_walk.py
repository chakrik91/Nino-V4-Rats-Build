"""The old Nino V3 firmware walk (DMR/main.cpp), ported to action files.

The robot firmware (~/Desktop/nino_v3/DMR/main.cpp: osc, AIK, MotorData,
walkfn) walked with an oscillator, not a balance model:

  osc        each foot follows sine paths relative to its hip, per cycle Ti:
             x = A_move[0] sin(...)  forward/back (+-15 mm),
             z = A_move[2] sin(...)  lift, clipped at 0 (up to 50 mm),
             y = A_bal[1]  sin(...)  sideways sway (10 mm); the right leg is
             half a cycle behind (+pi), r = double-support share.
  AIK        planar two-link leg IK (thigh = shank = 95 mm, ankle to sole
             47.3 mm): roll T0 = atan2(y, z), ankle roll T4 = -T0, then hip
             pitch T1, knee T2, ankle pitch T3 (foot level, phi = pi/2).
  MotorData  angles -> ticks, index i = servo ID i + 1 (ankle to hip):
             ID1 TL4, ID2 -TR4, ID3 -TL3, ID4 TR3, ID5 TL2 + 4 deg,
             ID6 -TR2 - 4 deg, ID7 TL1, ID8 -TR1, ID9 TL0, ID10 TR0,
             ID11/12 centre; tick = (angle + pi) * 4096 / (2 pi).
  walkfn     BOFF = 90 ticks on hip pitch (ID7 -90, ID8 +90), arm swing on
             IDs 13/14, servo Moving Speed 200 (about 23 rpm), then the
             cycle repeats every Ti. The trajectory asks for more than the
             servos can do (knee ~190% of no-load speed); the speed cap
             smooths it, so the real lift is well below the planned 50 mm.

Defaults are the firmware's walk command: Ti 0.6 s, timestep 0.01 s, r 0.1,
A_move (15, 0, 50) mm, A_bal (0, 10, 0) mm, DIP 25 mm, BOFF 90.

The leg ticks are computed exactly as the firmware did, so the files do not
depend on servo_map.yaml (except hip yaw for the turns). The firmware had
only the forward walk: back.txt uses the negative stride (feet swing
backward), and t_left / t_right swap the forward/back foot motion for hip
yaw (same stepping).

    ros2 run nino export_firmware_walk                 # -> config/actions (the default walk)
    ros2 run nino export_firmware_walk --ti 0.8 --lift 40
"""

import argparse
import math
import os

import numpy as np

from nino.actions import ServoMap, format_row
from nino.export_actions import _source_default

PI = 3.14159265
L0, L1, L2, L3, L4 = 0.0, 95.0, 95.0, 0.0, 47.30
TICKS_PER_RAD = 11.3777 * 180 / PI


def mapfn(x, in_min, in_max, out_min, out_max):
    return ((x - in_min) * (out_max - out_min)) / (in_max - in_min) + out_min


def osc(ti, timestep, r, a_move, del_move, a_bal, del_bal, bal_offset):
    """Foot paths (x, y, z) per sample for the left (1) and right (2) leg, in mm."""
    w = 2 * PI / ti
    n = int(round(ti / timestep))
    out1, out2 = np.zeros((n, 3)), np.zeros((n, 3))
    for k in range(n):
        t = k * timestep
        if t < r * ti / 4:
            ph = 0.0
        elif t < ti / 2 - r * ti / 4:
            ph = mapfn(t, r * ti / 4, ti / 2 - r * ti / 4, 0, ti / 2)
        elif t < ti / 2 + r * ti / 4:
            ph = ti / 2
        elif t < ti - r * ti / 4:
            ph = mapfn(t, ti / 2 + r * ti / 4, ti - r * ti / 4, ti / 2, ti)
        else:
            ph = ti
        move1 = [a_move[j] * math.sin(w * ph + del_move[j]) for j in range(3)]
        move2 = [a_move[j] * math.sin(w * ph + del_move[j] + PI) for j in range(3)]
        bal1 = [a_bal[j] * math.sin(w * t + del_bal[j]) + bal_offset[j] for j in range(3)]
        bal2 = [a_bal[j] * math.sin(w * t + del_bal[j] + PI) + bal_offset[j] for j in range(3)]
        move1[2] = max(move1[2], 0.0)
        move2[2] = max(move2[2], 0.0)
        out1[k] = [move1[j] + bal1[j] for j in range(3)]
        out2[k] = [move2[j] + bal2[j] for j in range(3)]
    return out1, out2


def aik(x, y, z, phi, sig, dip):
    """Firmware AIK: [T0 roll, T1 hip pitch, T2 knee, T3 ankle pitch, T4 ankle roll]."""
    t = [0.0] * 5
    z = (L0 + L1 + L2 + L3 + L4 - dip) - L4 - z
    t[0] = math.atan2(y, z)
    t[4] = -t[0]
    z = z + (math.sqrt(z * z + y * y) - z - L0)
    x1 = x - L3 * math.cos(phi)
    z1 = z - L3 * math.sin(phi)
    rr = math.sqrt(x1 * x1 + z1 * z1)
    z2, x2 = -z1 / rr, -x1 / rr
    c = -(x1 * x1 + z1 * z1 + L1 * L1 - L2 * L2) / (2 * L1 * rr)
    t[1] = math.atan2(z2, x2) + sig * math.acos(max(-1.0, min(1.0, c)))
    z3 = (z1 - L1 * math.sin(t[1])) / L2
    x3 = (x1 - L1 * math.cos(t[1])) / L2
    t[2] = math.fmod(math.atan2(z3, x3), 2 * PI) - t[1]
    t[3] = phi - (t[1] + t[2])
    t[1] -= PI / 2
    return t


def motor_data(tl, tr, offset_roll=0.0):
    """Firmware MotorData: 12 leg ticks, index i = servo ID i + 1."""
    d4 = 4 * PI / 180
    a = [tl[4] + PI + offset_roll, -tr[4] + PI - offset_roll,
         -tl[3] + PI, tr[3] + PI,
         tl[2] + PI + d4, -tr[2] + PI - d4,
         tl[1] + PI, -tr[1] + PI,
         tl[0] + PI + offset_roll, tr[0] + PI - offset_roll,
         PI, PI]
    return [int(v * TICKS_PER_RAD) for v in a]


# The IK foot point is the ankle. The real sole center is 46 mm further
# forward, so a positive hip offset leaves the chest behind the sole and the
# body sits down backward after the first cycle. Negative boff brings the
# chest forward. These ankle ticks, added on top of -boff, put the sole flat
# again: without them the foot sits about 4 deg nose-up and rocks onto the heel.
SOLE_LEVEL_TICKS = 40


def leg_ticks(p1, p2, dip, boff):
    """Ticks for IDs 1-12 for left / right foot positions (mm), with BOFF."""
    ticks = motor_data(aik(*p1, PI / 2, 1, dip), aik(*p2, PI / 2, 1, dip))
    ticks[6] -= boff
    ticks[7] += boff
    ankle = -boff + SOLE_LEVEL_TICKS
    ticks[2] += ankle
    ticks[3] -= ankle
    ticks[10] = ticks[11] = 2047
    return ticks


def arm_ticks(phase):
    """Firmware arms (IDs 13-20): small shoulder swing, the rest fixed."""
    s = 5 * math.sin(phase + PI) * 3.413
    return [int(818 + s), int(205 + s), 818, 205, 512, 512, 512, 512]


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--out', default=_source_default('config', 'actions'),
                        help='default config/actions: the walk the players use')
    parser.add_argument('--servo-map', default=_source_default('config', 'servo_map.yaml'),
                        help='only used for the hip yaw of the turns and the ID list')
    parser.add_argument('--ti', type=float, default=0.6, help='s per cycle, 2 steps (firmware 0.6)')
    parser.add_argument('--r', type=float, default=0.1, help='double-support share (firmware 0.1)')
    parser.add_argument('--stride', type=float, default=15.0, help='mm, A_move x (firmware 15)')
    parser.add_argument('--lift', type=float, default=50.0, help='mm, A_move z (firmware 50)')
    parser.add_argument('--sway', type=float, default=25.0,
                        help='mm, A_bal y (firmware 10). Default 25: with --width 10 the body must sway '
                        'further to get over the standing foot; 25 gives the same weight shift (under '
                        'the servo speed cap) as the firmware 10 mm with the narrow stance. 10 slipped.')
    parser.add_argument('--dip', type=float, default=25.0, help='mm, DIP (firmware 25)')
    parser.add_argument('--boff', type=int, default=-40,
                        help='hip pitch offset ticks. Negative brings the chest forward over the real sole, '
                        'ankles trimmed flat. Default -40: +42 sat back after two steps, -80 fell forward '
                        'on the second step. The step still carries the chest from behind the sole to in '
                        'front of it; -40 keeps both ends inside the foot')
    parser.add_argument('--turn-boff', type=int, default=-14,
                        help='hip pitch offset ticks for t_left/t_right (default -14: about 1.5 deg more '
                        'upright than front; the turns looked bent forward with the front value)')
    parser.add_argument('--turn-left', type=float, default=0.10,
                        help='rad, hip yaw amplitude for t_left, about 4x per cycle in theory (not in the '
                        'firmware). Default 0.10: at 0.051 the robot only stamped in place (it turns '
                        'left less readily than right); soles stay >= 9 mm apart')
    parser.add_argument('--turn-right', type=float, default=0.069,
                        help='rad, hip yaw amplitude for t_right (default 0.069: turned properly on the robot)')
    parser.add_argument('--width', type=float, default=10.0,
                        help='mm, each foot further out than the firmware stance (firmware 0). The soles '
                        'were only ~6 mm apart and scraped each other; this is the firmware bal_offset y '
                        '(negative = outward), so hip and ankle roll splay the legs and the soles stay level')
    parser.add_argument('--yaw-trim', type=float, default=-2.0,
                        help='deg per cycle, + = turn left, for front: the same hip yaw stepping as '
                        'the turns (amplitude = trim / 4), to make the robot walk straight. Default -2 '
                        '(2 deg/cycle right): with it the robot walks straight (hip yaw directions fixed '
                        '2026-11-13; the earlier "+2" was this same trim with the old reversed yaw)')
    parser.add_argument('--timestep', type=float, default=0.01)
    parser.add_argument('--moving-speed', type=int, default=200,
                        help='MX-28 Moving Speed the players set (firmware 200, about 23 rpm)')
    opt = parser.parse_args(args)

    servo_map = ServoMap(opt.servo_map)
    ids = servo_map.ids()
    if ids[:12] != list(range(1, 13)):
        raise SystemExit(f'{servo_map.path}: expected leg IDs 1-12 first, got {ids[:12]}')
    yaw = {n: servo_map.joints[n] for n in ('l_hip_yaw', 'r_hip_yaw')}
    yaw_tpr = 4096 / (2 * math.pi)

    del_move = (3 * 2 * PI / 4, 0.0, 0.0)
    del_bal = (PI, PI, 0.0)
    p1, p2 = osc(opt.ti, opt.timestep, opt.r, (opt.stride, 0.0, opt.lift), del_move,
                 (0.0, opt.sway, 0.0), del_bal, (0.0, -opt.width, 0.0))
    n = len(p1)

    def rows(kind):
        out = []
        for k in range(n):
            a, b = p1[k].copy(), p2[k].copy()
            ya = yb = 0.0
            trim = math.radians(opt.yaw_trim) / 4   # hip yaw amplitude: 4 x per cycle
            if kind == 'front' and opt.yaw_trim:
                # Heading trim: hip yaw follows the stride, like a tiny turn.
                ya, yb = trim * a[0] / opt.stride, trim * b[0] / opt.stride
            if kind == 'back':
                a[0], b[0] = -a[0], -b[0]     # firmware stride -A_move[0]: feet swing backward
            if kind in ('t_left', 't_right'):
                # Turn: same stepping, the forward/back motion becomes hip yaw.
                # Each direction has its own amplitude (the robot turns left less readily).
                amp = opt.turn_left if kind == 't_left' else -opt.turn_right
                ya, yb = amp * a[0] / opt.stride, amp * b[0] / opt.stride
                a[0] = b[0] = 0.0
            boff = opt.turn_boff if kind in ('t_left', 't_right') else opt.boff
            ticks = leg_ticks(a, b, opt.dip, boff)
            if kind in ('t_left', 't_right') or (kind == 'front' and opt.yaw_trim):
                ticks[10] = round(yaw['l_hip_yaw']['zero_tick'] + yaw['l_hip_yaw']['direction'] * yaw_tpr * ya)
                ticks[11] = round(yaw['r_hip_yaw']['zero_tick'] + yaw['r_hip_yaw']['direction'] * yaw_tpr * yb)
            out.append(ticks + arm_ticks(k * 2 * PI / n))
        return out

    folder = os.path.join(opt.out, 'knee_forward')
    os.makedirs(folder, exist_ok=True)

    def write(name, table):
        with open(os.path.join(folder, f'{name}.txt'), 'w', encoding='utf-8') as f:
            for ticks in table:
                f.write(format_row(ids, ticks) + '\n')

    for kind in ('front', 'back', 't_left', 't_right'):
        write(kind, rows(kind))
    wide = (0.0, -opt.width, 0.0)
    stance = leg_ticks(wide, wide, opt.dip, opt.boff) + [818, 205, 818, 205, 512, 512, 512, 512]
    write('stance', [stance])
    # Firmware Neutral(): legs 2047 (straight), arms down.
    write('neutral', [[2047] * 12 + [818, 204, 818, 204, 511, 511, 511, 511]])
    with open(os.path.join(opt.out, 'gait.yaml'), 'w', encoding='utf-8') as f:
        f.write('# Written by export_firmware_walk (old firmware walk); players read cycle_period.\n'
                f'cycle_period: {opt.ti:.3f}   # s per file (2 steps)\nrows: {n}\nsource: firmware\n'
                f'ti: {opt.ti}\nr: {opt.r}\nstride_mm: {opt.stride}\nlift_mm: {opt.lift}\n'
                f'sway_mm: {opt.sway}\ndip_mm: {opt.dip}\nboff_ticks: {opt.boff}\n'
                f'sole_level_ticks: {SOLE_LEVEL_TICKS}   # ankle trim = -boff + this, keeps the sole flat\n'
                f'turn_boff_ticks: {opt.turn_boff}\nturn_left_rad: {opt.turn_left}\nturn_right_rad: {opt.turn_right}\n'
                f'width_mm: {opt.width}\nyaw_trim_deg_per_cycle: {opt.yaw_trim}   # front\nmoving_speed: {opt.moving_speed}   # MX-28 register the hardware scripts set\n')
    print(f'Wrote {folder}: front, back, t_left, t_right ({n} rows, {opt.ti:.2f} s cycle), '
          f'stance (DIP {opt.dip:.0f} mm + BOFF), neutral')


if __name__ == '__main__':
    main()
