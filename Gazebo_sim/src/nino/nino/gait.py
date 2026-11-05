"""Straight-line walking pattern for Nino V3.

Timing, double-support share, foot lift and the knee "dip" follow the MATLAB
oscillator gait (Humanoid-Bipedal-Gait-Design-with-hardware/TRAJECTORIES/osc2.m:
T = 1 s per cycle, 35 % double support, DIP = 20 mm). Instead of the hand-tuned
balance oscillator, the lateral/forward body sway comes from ZMP preview control
(Kajita 2003) on a cart-table model, so the zero-moment point stays inside the
support foot on the real mass distribution in Gazebo.

All positions are in a world frame fixed at the start pose: x forward, y left,
z up, origin on the ground under the torso.
"""

from dataclasses import dataclass, field

import numpy as np
from scipy.linalg import solve_discrete_are

from nino.kinematics import COMMAND_JOINTS, NinoModel

GRAVITY = 9.81

# IK seed on the human branch: thigh forward (hip_pitch < 0), knee bent
# forward (knee > 0), shin back (ankle_pitch < 0). A straight-leg seed lets
# the solver fall onto the bird-like branch with the knee pointing backward.
KNEE_FORWARD_SEED = (0.0, 0.0, -0.4, 0.8, -0.4, 0.0)


@dataclass
class GaitParams:
    dt: float = 0.01               # sample time of the joint trajectory [s]
    steps: int = 16                # footsteps, not counting the closing step
    step_length: float = 0.04      # distance between successive footprints [m]
    step_time: float = 0.5         # one step = half the MATLAB cycle T [s]
    dsp_ratio: float = 0.35        # share of a step in double support
    lift: float = 0.020            # swing foot clearance [m]
    dip: float = 0.02              # torso lowered from straight legs [m]
    zmp_x: float = 0.025           # ZMP ahead of the ankle-roll frame [m]
    zmp_y: float = 0.030           # ZMP |y| under a support foot [m]
    t_start: float = 1.0           # standing in double support before step 1 [s]
    t_end: float = 1.5             # standing after the last step [s]
    preview_time: float = 1.6      # preview horizon [s]
    arm_roll: float = 1.5          # shoulder roll for arms down [rad]
    first_swing: str = 'l'
    stand_height: float = 0.315    # torso height with straight legs [m]
    extra: dict = field(default_factory=dict)


def preview_gains(dt, zc, n):
    """Gains of the ZMP preview servo for the cart-table model."""
    a = np.array([[1.0, dt, dt * dt / 2], [0.0, 1.0, dt], [0.0, 0.0, 1.0]])
    b = np.array([[dt ** 3 / 6], [dt * dt / 2], [dt]])
    c = np.array([[1.0, 0.0, -zc / GRAVITY]])
    a1 = np.block([[np.eye(1), c @ a], [np.zeros((3, 1)), a]])
    b1 = np.vstack([c @ b, b])
    q = np.diag([1.0, 0.0, 0.0, 0.0])
    r = np.array([[1e-6]])
    p = solve_discrete_are(a1, b1, q, r)
    tmp = np.linalg.solve(r + b1.T @ p @ b1, b1.T)
    k = tmp @ p @ a1
    gi, gx = k[0, 0], k[0, 1:]
    ac = a1 - b1 @ k
    x = -ac.T @ p @ np.array([[1.0], [0.0], [0.0], [0.0]])
    gd = np.zeros(n)
    gd[0] = -gi
    for i in range(1, n):
        gd[i] = (tmp @ x)[0, 0]
        x = ac.T @ x
    return a, b, c, gi, gx, gd


def preview_track(zmp_ref, dt, zc, horizon):
    """COM trajectory (one axis) whose cart-table ZMP follows zmp_ref."""
    n = int(round(horizon / dt))
    a, b, c, gi, gx, gd = preview_gains(dt, zc, n)
    ref = np.concatenate([zmp_ref, np.full(n, zmp_ref[-1])])
    x = np.array([zmp_ref[0], 0.0, 0.0])
    err = 0.0
    com = np.zeros(len(zmp_ref))
    zmp = np.zeros(len(zmp_ref))
    for k in range(len(zmp_ref)):
        com[k] = x[0]
        zmp[k] = (c @ x)[0]
        err += zmp[k] - ref[k]
        u = -gi * err - gx @ x - gd @ ref[k + 1:k + 1 + n]
        x = a @ x + b[:, 0] * u
    return com, zmp


def _min_jerk(s):
    s = np.clip(s, 0.0, 1.0)
    return s ** 3 * (10 - 15 * s + 6 * s * s)


class WalkPattern:
    """Footsteps, ZMP, COM and foot trajectories, then joint angles."""

    def __init__(self, params=None, model=None):
        self.p = params or GaitParams()
        self.model = model or NinoModel()
        self._plan()

    # -------------------------------------------------------------- plan
    def _plan(self):
        p, m = self.p, self.model
        zero = m.fk({})
        self.foot_home = {s: zero[f'{s}_foot'][1].copy() for s in 'lr'}
        self.torso_z = p.stand_height - p.dip
        # Foot frames on the ground (world z of the ankle-roll frame).
        foot_z = p.stand_height + self.foot_home['l'][2]

        n_dsp = max(1, int(round(p.step_time * p.dsp_ratio / p.dt)))
        n_ssp = max(1, int(round(p.step_time * (1 - p.dsp_ratio) / p.dt)))
        n_start = int(round(p.t_start / p.dt))
        n_end = int(round(p.t_end / p.dt))

        feet = {s: np.array([self.foot_home[s][0], self.foot_home[s][1], foot_z]) for s in 'lr'}
        feet_start = {s: f.copy() for s, f in feet.items()}
        side_sign = {'l': 1.0, 'r': -1.0}

        def zmp_of(side):
            return np.array([feet[side][0] + p.zmp_x, side_sign[side] * p.zmp_y])

        mid = lambda: 0.5 * (zmp_of('l') + zmp_of('r'))  # noqa: E731

        zmp, lf, rf, phase = [], [], [], []

        def hold(n, z, ph):
            for _ in range(n):
                zmp.append(z.copy())
                lf.append(feet['l'].copy())
                rf.append(feet['r'].copy())
                phase.append(ph)

        def shift(n, z0, z1, ph):
            for i in range(n):
                s = _min_jerk((i + 1) / n)
                zmp.append(z0 + (z1 - z0) * s)
                lf.append(feet['l'].copy())
                rf.append(feet['r'].copy())
                phase.append(ph)

        hold(n_start, mid(), 'stand')
        swing = p.first_swing
        z_prev = mid()
        x_ahead = 0.0  # x of the most forward footprint relative to home
        for k in range(p.steps + 1):
            support = 'r' if swing == 'l' else 'l'
            last = k == p.steps
            # Footprint target: each step lands one step_length ahead of the
            # other foot; the closing step brings the feet side by side.
            target_x = self.foot_home[swing][0] + (x_ahead if last else x_ahead + p.step_length)
            shift(n_dsp, z_prev, zmp_of(support), 'dsp')
            start = feet[swing].copy()
            end = np.array([target_x, start[1], foot_z])
            for i in range(n_ssp):
                s = (i + 1) / n_ssp
                sx = _min_jerk((s - 0.1) / 0.8)
                feet[swing] = start + (end - start) * sx
                feet[swing][2] = foot_z + p.lift * 0.5 * (1 - np.cos(2 * np.pi * s))
                zmp.append(zmp_of(support))
                lf.append(feet['l'].copy())
                rf.append(feet['r'].copy())
                phase.append(f'ssp_{support}')
            feet[swing] = end
            if not last:
                x_ahead += p.step_length
            z_prev = zmp_of(support)
            swing = support
        shift(n_dsp, z_prev, mid(), 'dsp')
        hold(n_end, mid(), 'stand')

        self.zmp_ref = np.array(zmp)
        self.lfoot = np.array(lf)
        self.rfoot = np.array(rf)
        self.phase = phase
        self.t = np.arange(len(zmp)) * p.dt

        # COM height for the cart-table model, from the dipped stance.
        q0 = self._solve_pose(np.array([0.0, 0.0, self.torso_z]), feet_start)
        self.zc = self.torso_z + m.com(q0)[2]
        cx, zx = preview_track(self.zmp_ref[:, 0], p.dt, self.zc, p.preview_time)
        cy, zy = preview_track(self.zmp_ref[:, 1], p.dt, self.zc, p.preview_time)
        self.com_ref = np.column_stack([cx, cy])
        self.zmp_model = np.column_stack([zx, zy])

    # ---------------------------------------------------------------- IK
    def _solve_pose(self, torso, feet, guess=None):
        q = {}
        for s in 'lr':
            seed = KNEE_FORWARD_SEED if guess is None else guess[s]
            ang = self.model.leg_ik(s, feet[s] - torso, guess=seed)
            if ang[3] <= 0.0:  # slipped onto the knee-backward branch
                ang = self.model.leg_ik(s, feet[s] - torso, guess=KNEE_FORWARD_SEED)
            if ang[3] <= 0.0:
                raise RuntimeError(f'{s} leg IK has no knee-forward solution (foot too far?)')
            q.update(dict(zip(self.model.leg_joint_names(s), ang)))
        q['l_shoulder_roll'] = -self.p.arm_roll
        q['r_shoulder_roll'] = self.p.arm_roll
        return q

    def joint_trajectory(self, com_iters=3):
        """(N, 20) joint array in COMMAND_JOINTS order, plus torso path."""
        m = self.model
        out = np.zeros((len(self.t), len(COMMAND_JOINTS)))
        torso_path = np.zeros((len(self.t), 3))
        guess = None
        torso = np.array([0.0, 0.0, self.torso_z])
        for k in range(len(self.t)):
            feet = {'l': self.lfoot[k], 'r': self.rfoot[k]}
            for _ in range(com_iters):
                q = self._solve_pose(torso, feet, guess)
                c = m.com(q)
                torso[:2] = self.com_ref[k] - c[:2]
            q = self._solve_pose(torso, feet, guess)
            guess = {s: [q[n] for n in m.leg_joint_names(s)] for s in 'lr'}
            out[k] = [q.get(n, 0.0) for n in COMMAND_JOINTS]
            torso_path[k] = torso
        return out, torso_path
