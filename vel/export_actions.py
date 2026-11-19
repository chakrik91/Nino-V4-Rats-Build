"""Export the walking action files (Perro text format) from the zmp gait.

Each action is one gait cycle in steady walking, the way Perro's front.txt is
one stride: it starts at the double support before a left step and ends at
the end of the following right step, so the file loops. Rows are evenly spaced
over the cycle (2 x step_time; 1 s by default).

    front.txt    forward,  step_length +4 cm
    back.txt     backward, step_length -4 cm
    t_left.txt   turn left in place,  +turn rad per step
    t_right.txt  turn right in place, -turn rad per step
    neutral.txt  one row: the standing (home) pose: every leg joint 0, legs
                 straight, arms down. Players start and finish here.
    stance.txt   one row: the knee-bent pose the walks start from and stop
                 in: the gait's own standing pose at the walking height
                 (--dip below straight legs, both feet flat, centred).

Players go neutral -> stance -> walk -> stance -> neutral.

The walks are generated with the torso --dip below straight legs (default
10 mm). Smaller dips keep the walk closer to neutral; at 4 mm the
knee_backward IK runs out of reach, and 6 mm fell once in Gazebo. The
previous 20 mm crouch set is kept in config/actions_crouch.

Both knee branches are written, to <out>/knee_forward/ and <out>/knee_backward/.

Run from the workspace root (writes into the source tree), then rebuild:

    ros2 run nino export_actions
    ros2 run nino export_actions --rows 80 --turn 0.15
    colcon build --symlink-install
"""

import argparse
import math
import os

import numpy as np

from nino.actions import ServoMap, read_action, write_action
from nino.gait import GaitParams, WalkPattern
from nino.kinematics import COMMAND_JOINTS, NinoModel

ACTIONS = {
    # name: (step_length sign, turn sign)
    'front': (1.0, 0.0),
    'back': (-1.0, 0.0),
    't_left': (0.0, 1.0),
    't_right': (0.0, -1.0),
}
KNEES = ('forward', 'backward')
CYCLE_FIRST_STEP = 6   # steps 6 (left) and 7 (right): well past the start-up


def _source_default(*parts):
    """Path in the source tree if run from the workspace root, else installed."""
    local = os.path.join(os.getcwd(), 'src', 'nino', *parts)
    if os.path.exists(os.path.dirname(local)) or os.path.exists(local):
        return local
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('nino'), *parts)


def cycle_poses(params, model, rows):
    """One steady gait cycle as `rows` joint dicts, plus the stance pose and loop error."""
    pattern = WalkPattern(params, model)
    traj, _ = pattern.joint_trajectory()
    # Each step is a 'dsp' block then an 'ssp_*' block; find where the dsp blocks start.
    starts = [k for k in range(1, len(pattern.phase))
              if pattern.phase[k] == 'dsp' and pattern.phase[k - 1] != 'dsp']
    if pattern.phase[0] == 'dsp':
        starts.insert(0, 0)
    first = CYCLE_FIRST_STEP
    if params.first_swing != 'l':
        first += 1
    k0, k1 = starts[first], starts[first + 2]
    cycle = traj[k0:k1]
    # Resample the cycle to `rows` evenly spaced rows (row `rows` would be the next cycle's row 0).
    src = np.arange(len(cycle) + 1)
    ext = np.vstack([cycle, traj[k1]])
    pick = np.linspace(0, len(cycle), rows, endpoint=False)
    rows_q = np.column_stack([np.interp(pick, src, ext[:, j]) for j in range(ext.shape[1])])
    loop_err = np.abs(traj[k1] - traj[k0]).max()
    poses = [dict(zip(COMMAND_JOINTS, r)) for r in rows_q]
    stance = dict(zip(COMMAND_JOINTS, traj[0]))
    return poses, stance, loop_err


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--out', default=_source_default('config', 'actions_zmp'),
                        help='output folder (default: src/nino/config/actions)')
    parser.add_argument('--servo-map', default=_source_default('config', 'servo_map.yaml'))
    parser.add_argument('--rows', type=int, default=50, help='rows per cycle (Perro: 49)')
    parser.add_argument('--step-length', type=float, default=0.04,
                        help='m, front/back (default 0.04; 3 cm walked in place on the robot)')
    parser.add_argument('--turn', type=float, default=0.12, help='rad per step, t_left/t_right')
    parser.add_argument('--step-time', type=float, default=0.5,
                        help='s per step, cycle = 2 steps (default 0.5: 1.0 s cycle; static walking '
                        'needs about 1.4)')
    parser.add_argument('--dsp-ratio', type=float, default=0.15,
                        help='both-feet-down share of a step; the body moves to the other foot in it (default 0.15: more time for the 4 cm lift; static: 0.55)')
    parser.add_argument('--lift', type=float, default=0.040,
                        help='m, swing foot clearance (default 0.040; 2.5 cm did not clear the floor on the robot)')
    parser.add_argument('--zmp-y', type=float, default=0.020,
                        help='m, sideways target under the support foot (feet at +-0.040). With --static '
                        'the body itself goes there: 0.035 = over the support foot, hip roll about '
                        '-18..+15 deg; 0.040 fell in Gazebo. Dynamic walk (default): 0.020, torso sway +-1.2 cm; 0.010-0.012 fell in Gazebo (default 0.020)')
    parser.add_argument('--turn-zmp-y', type=float, default=0.020,
                        help='m, the same for t_left/t_right (default 0.020)')
    parser.add_argument('--hip-roll-comp', type=float, default=0.0,
                        help='deg, extra stance hip roll mid-swing to lift the swing side; it also '
                        'tilts the robot further over the stance foot (default 0)')
    parser.add_argument('--torso-lean-back', type=float, default=3.0,
                        help='deg, torso pitched back from upright, through the IK (mostly hip pitch, '
                        'about +5 deg for 3); the real robot leaned forward while walking (default 3)')
    parser.add_argument('--knee', choices=KNEES, nargs='*', default=list(KNEES))
    parser.add_argument('--dip', type=float, default=0.030,
                        help='m, torso below straight legs while walking (default 0.030: with 4 cm '
                        'lift and steps it keeps the fastest joint at ~86%% of MX-28 speed)')
    parser.add_argument('--static', action=argparse.BooleanOptionalAction, default=False,
                        help='static walking: body over the support foot before the other foot lifts. '
                        'Tested in Gazebo with --zmp-y 0.035 --step-time 1.4 --dsp-ratio 0.55 '
                        '--lift 0.03 --dip 0.02 (default: off, the dynamic ZMP preview walk)')
    parser.add_argument('actions', nargs='*', default=list(ACTIONS), help=f'any of {list(ACTIONS)}')
    opt = parser.parse_args(args)

    servo_map = ServoMap(opt.servo_map)
    model = NinoModel()
    print(f'Servo map: {servo_map.path}')
    for knee in opt.knee:
        folder = os.path.join(opt.out, f'knee_{knee}')
        os.makedirs(folder, exist_ok=True)
        stance = None
        for name in opt.actions:
            fwd, turn = ACTIONS[name]
            params = GaitParams(steps=12, step_length=fwd * opt.step_length, turn=turn * opt.turn,
                                step_time=opt.step_time, knee=knee, dip=opt.dip, lift=opt.lift,
                                zmp_y=opt.zmp_y if turn == 0.0 else opt.turn_zmp_y, hip_roll_comp=math.radians(opt.hip_roll_comp),
                                torso_lean_back=math.radians(opt.torso_lean_back),
                                dsp_ratio=opt.dsp_ratio, static=opt.static)
            poses, stance, loop_err = cycle_poses(params, model, opt.rows)
            path = os.path.join(folder, f'{name}.txt')
            write_action(path, servo_map, poses)
            back = read_action(path, servo_map)  # round trip through ticks
            q_err = max(abs(back[k][n] - poses[k][n]) for k in range(len(poses)) for n in poses[k])
            ticks = np.array([servo_map.to_ticks(p) for p in poses])
            step = np.abs(np.diff(np.vstack([ticks, ticks[:1]]), axis=0)).max()
            print(f'  knee_{knee}/{name}.txt: {len(poses)} rows, cycle {2 * opt.step_time:.2f} s, '
                  f'loop error {math.degrees(loop_err):.2f} deg, tick rounding '
                  f'{math.degrees(q_err):.3f} deg, max row step {step} ticks')
        write_action(os.path.join(folder, 'stance.txt'), servo_map, [stance])
        neutral = {n: 0.0 for n in COMMAND_JOINTS}
        neutral.update({n: stance[n] for n in ('l_shoulder_roll', 'r_shoulder_roll')})  # arms down
        write_action(os.path.join(folder, 'neutral.txt'), servo_map, [neutral])
        print(f'  knee_{knee}/stance.txt: 1 row, knee bent at dip {opt.dip * 1000:.0f} mm '
              f'(knee {math.degrees(stance[f"l_knee"]):+.0f} deg); neutral.txt: 1 row, legs straight')
    with open(os.path.join(opt.out, 'gait.yaml'), 'w', encoding='utf-8') as f:
        f.write('# Written by export_actions with the walk files; players read cycle_period.\n')
        f.write(f'cycle_period: {2 * opt.step_time:.3f}   # s per file (2 steps)\n'
                f'rows: {opt.rows}\nstep_time: {opt.step_time}\ndsp_ratio: {opt.dsp_ratio}\n'
                f'step_length: {opt.step_length}\n'
                f'static: {opt.static}\nturn: {opt.turn}\ndip: {opt.dip}\nlift: {opt.lift}\nzmp_y: {opt.zmp_y}\nturn_zmp_y: {opt.turn_zmp_y}\n'
                f'hip_roll_comp_deg: {opt.hip_roll_comp}\ntorso_lean_back_deg: {opt.torso_lean_back}\n')
    print(f'Wrote {opt.out} (cycle {2 * opt.step_time:.2f} s, gait.yaml). '
          'Rebuild (colcon build) so the player uses them.')


if __name__ == '__main__':
    main()
