"""Oscillator gait, as the Nino hardware walks today.

Line-for-line port of the MATLAB reference
Humanoid-Bipedal-Gait-Design-with-hardware/TRAJECTORIES/osc2.m, the
trajectory that SCRIPTS_T3/TEST0.m turns into servo packets:

* a movement oscillator moves each foot forward/back (x) and lifts it (z),
  with the double-support compensation of osc2.m;
* a balance oscillator adds sideways (y) and up/down (z) sway;
* the second leg is the first one shifted by half a cycle;
* TEST0.m solves the legs with AIK_T3_1(x, y, z, phi=90, sig=1, DIP): foot
  flat, foot placed (x, y, z) mm from its straight-leg spot, torso lowered
  by DIP mm.

The foot offsets are solved here with the Nino V3 URDF IK (knee-forward
branch) instead of AIK_T3_1, whose link lengths (72/72/43 mm) are from an
older leg. TEST0.m plots a COM path but never sends it, so there is no body
shift beyond what the foot offsets produce, same as on the robot.
"""

from dataclasses import dataclass

import numpy as np

from nino.kinematics import COMMAND_JOINTS, NinoModel

KNEE_FORWARD_SEED = (0.0, 0.0, -0.4, 0.8, -0.4, 0.0)


@dataclass
class OscParams:
    cycle_time: float = 1.0                 # T in osc2.m [s], one left + one right step
    samples: int = 80                       # points per cycle (nSamples - 1 in osc2.m)
    dsp: float = 0.35                       # r = dsp * T / 4
    a_move: tuple = (30.0, 0.0, 35.0)       # A_move [mm]: x stride, y, z lift
    a_bal: tuple = (0.0, 4.0, 10.0)         # A_bal [mm]: x, y sway, z bob
    dip: float = 20.0                       # DIP in TEST0.m [mm]
    arm_roll: float = 1.5                   # shoulder roll for arms down [rad]


def right_rotate(a, r):
    """rightRotate.m: circular shift to the right by r samples."""
    return np.roll(a, r)


def osc2(p):
    """Foot offsets for one cycle, in mm, exactly as osc2.m builds them.

    Returns (left, right), each an (N, 3) array of x, y, z per sample:
    trajtot{x,y,z} drive T1 (left leg) and trajtot{x,y,z}2 drive T2 (right).
    """
    t_cycle = p.cycle_time
    n_samples = p.samples + 1
    r = p.dsp * t_cycle / 4
    a_move = np.array(p.a_move, dtype=float)
    a_bal = np.array(p.a_bal, dtype=float)
    w = 2 * np.pi / t_cycle
    c_a = np.cos(w * r)  # compensate for DSP
    del_bal_n = np.round(np.array([np.pi / 2] * 3) * n_samples / (2 * np.pi)).astype(int)

    move = a_move.copy()
    mx, my, mz, bx, by, bz = [], [], [], [], [], []
    for t in np.arange(p.samples) * t_cycle / (n_samples - 1):
        bal = a_bal * np.cos(w * t)
        if 0 <= t < r:
            move[0] = a_move[0]
            move[2] = 0.0
        elif r <= t < t_cycle / 2 - r:
            move[0] = (a_move[0] / c_a) * np.cos(w * t)
            move[2] = a_move[2] * np.sin(w * (t - r) * t_cycle / (t_cycle - 4 * r))
        elif t_cycle / 2 - r <= t < t_cycle / 2 + r:
            move[0] = -a_move[0]
            move[2] = 0.0
        elif t_cycle / 2 + r <= t < t_cycle - r:
            move[0] = (a_move[0] / c_a) * np.cos(w * t)
            move[2] = 0.0
        else:
            move = a_move.copy()
            move[2] = 0.0
        move[1] = 0.0
        move[2] = max(move[2], 0.0)
        mx.append(move[0])
        my.append(move[1])
        mz.append(move[2])
        bx.append(bal[0])
        by.append(bal[1])
        bz.append(bal[2])

    mx, my, mz = np.array(mx), np.array(my), np.array(mz)
    bx = right_rotate(np.array(bx), del_bal_n[0])
    by = right_rotate(np.array(by), del_bal_n[1])
    bz = right_rotate(np.array(bz), del_bal_n[2])

    half = int(round((n_samples - 1) * np.pi / (2 * np.pi)))
    tx, ty, tz = mx + bx, my + by, mz + bz
    tx2, ty2, tz2 = right_rotate(tx, half), -right_rotate(ty, half), right_rotate(tz, half)

    # fliplr: run the cycle backwards so the robot walks forward.
    left = np.column_stack([tx[::-1], ty[::-1], tz[::-1]])
    right = np.column_stack([tx2[::-1], ty2[::-1], tz2[::-1]])
    return left, right


class OscillatorGait:
    """One cycle of joint angles for the hardware oscillator gait."""

    def __init__(self, params=None, model=None):
        self.p = params or OscParams()
        self.model = model or NinoModel()
        zero = self.model.fk({})
        self.foot_home = {s: zero[f'{s}_foot'][1].copy() for s in 'lr'}
        self.left_mm, self.right_mm = osc2(self.p)
        self.dt = self.p.cycle_time / self.p.samples

    def _pose(self, offsets_mm, guess=None):
        """Joint dict for foot offsets {'l': (x, y, z) mm, 'r': ...}."""
        q = {}
        for s in 'lr':
            x, y, z = np.asarray(offsets_mm[s]) / 1000.0
            target = self.foot_home[s] + np.array([x, y, self.p.dip / 1000.0 + z])
            seed = KNEE_FORWARD_SEED if guess is None else guess[s]
            ang = self.model.leg_ik(s, target, guess=seed)
            if ang[3] <= 0.0:
                ang = self.model.leg_ik(s, target, guess=KNEE_FORWARD_SEED)
            if ang[3] <= 0.0:
                raise RuntimeError(f'{s} leg IK has no knee-forward solution')
            q.update(dict(zip(self.model.leg_joint_names(s), ang)))
        q['l_shoulder_roll'] = -self.p.arm_roll
        q['r_shoulder_roll'] = self.p.arm_roll
        return q

    def _row(self, q):
        return np.array([q.get(n, 0.0) for n in COMMAND_JOINTS])

    def cycle(self):
        """(samples, 20) joint angles for one cycle, COMMAND_JOINTS order."""
        out = np.zeros((self.p.samples, len(COMMAND_JOINTS)))
        guess = None
        for k in range(self.p.samples):
            q = self._pose({'l': self.left_mm[k], 'r': self.right_mm[k]}, guess)
            guess = {s: [q[n] for n in self.model.leg_joint_names(s)] for s in 'lr'}
            out[k] = self._row(q)
        return out

    def stance(self):
        """Feet down under the hips, torso lowered by DIP, arms down."""
        return self._row(self._pose({'l': (0, 0, 0), 'r': (0, 0, 0)}))
