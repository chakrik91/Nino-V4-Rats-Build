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
    knee: str = 'forward'          # IK branch: 'forward' (human) or 'backward'
    turn: float = 0.0              # heading change per step [rad], + = left
    stand_height: float = 0.315    # torso height with straight legs [m]
    # Extra hip roll on the standing leg during single support [rad], peaking
    # mid-swing (sin shape). It tilts the pelvis to lift the swinging side:
    # a common fix for servo sag on small humanoids. 0 = pure IK.
    hip_roll_comp: float = 0.0
    # Torso pitched back from upright [rad], + = lean back. Put into the IK, so
    # mostly hip pitch changes, and the COM still follows the planned path.
    # For a real robot that leans forward while walking (servo sag).
    torso_lean_back: float = 0.0
    # Static walking (sideways): the COM y follows the ZMP reference itself
    # (moved over the support foot during double support, held there while the
    # other foot is in the air) instead of the preview-control COM; x stays
    # preview-controlled. Set zmp_y to the foot
    # (0.040) so the body stands over the support foot, like a person
    # balancing on one leg. Needs long double support to shift slowly.
    static: bool = False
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


def _rot2(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def _rotz(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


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
        side_sign = {'l': 1.0, 'r': -1.0}
        # Foot offset from the centre track, and the ZMP target in foot frame.
        offset = {s: self.foot_home[s][:2].copy() for s in 'lr'}
        zmp_local = {s: np.array([p.zmp_x, side_sign[s] * p.zmp_y - self.foot_home[s][1]])
                     for s in 'lr'}

        def footprint(center, side):
            """Foot pose [x, y, z, yaw] for a centre-track pose (x, y, yaw)."""
            xy = center[:2] + _rot2(center[2]) @ offset[side]
            return np.array([xy[0], xy[1], foot_z, center[2]])

        center = np.zeros(3)  # x, y, heading of the track between the feet
        feet = {s: footprint(center, s) for s in 'lr'}
        feet_start = {s: f.copy() for s, f in feet.items()}

        def zmp_of(side):
            f = feet[side]
            return f[:2] + _rot2(f[3]) @ zmp_local[side]

        mid = lambda: 0.5 * (zmp_of('l') + zmp_of('r'))  # noqa: E731

        zmp, lf, rf, phase, progress = [], [], [], [], []

        def record(z, ph, prog=-1.0):
            zmp.append(np.array(z, dtype=float))
            lf.append(feet['l'].copy())
            rf.append(feet['r'].copy())
            phase.append(ph)
            progress.append(prog)

        def shift(n, z0, z1, ph):
            for i in range(n):
                record(z0 + (z1 - z0) * _min_jerk((i + 1) / n), ph)

        for _ in range(n_start):
            record(mid(), 'stand')
        swing = p.first_swing
        z_prev = mid()
        for k in range(p.steps + 1):
            support = 'r' if swing == 'l' else 'l'
            last = k == p.steps
            # Advance the centre track one step (turning first), then put the
            # swing foot beside it. The closing step only brings the feet together.
            if not last:
                center[2] += p.turn
                center[:2] += _rot2(center[2]) @ np.array([p.step_length, 0.0])
            shift(n_dsp, z_prev, zmp_of(support), 'dsp')
            start = feet[swing].copy()
            end = footprint(center, swing)
            for i in range(n_ssp):
                s = (i + 1) / n_ssp
                sx = _min_jerk((s - 0.1) / 0.8)
                feet[swing] = start + (end - start) * sx
                feet[swing][2] = foot_z + p.lift * 0.5 * (1 - np.cos(2 * np.pi * s))
                record(zmp_of(support), f'ssp_{support}', s)
            feet[swing] = end
            z_prev = zmp_of(support)
            swing = support
        shift(n_dsp, z_prev, mid(), 'dsp')
        for _ in range(n_end):
            record(mid(), 'stand')

        self.zmp_ref = np.array(zmp)
        self.lfoot = np.array(lf)   # x, y, z, yaw per sample
        self.rfoot = np.array(rf)
        # Torso faces the mean heading of the two feet.
        self.torso_yaw = 0.5 * (self.lfoot[:, 3] + self.rfoot[:, 3])
        self.phase = phase
        # Foot in the air per sample ('l', 'r' or '') and its swing progress 0..1.
        self.swing_side = [{'ssp_r': 'l', 'ssp_l': 'r'}.get(ph, '') for ph in phase]
        self.swing_progress = np.array(progress)
        self.t = np.arange(len(zmp)) * p.dt

        # COM height for the cart-table model, from the dipped stance.
        q0 = self._solve_pose(np.array([0.0, 0.0, self.torso_z]), 0.0, feet_start)
        self.zc = self.torso_z + m.com(q0)[2]
        cx, zx = preview_track(self.zmp_ref[:, 0], p.dt, self.zc, p.preview_time)
        cy, zy = preview_track(self.zmp_ref[:, 1], p.dt, self.zc, p.preview_time)
        if p.static:
            # Sideways only: forward motion stays smooth (preview), but the body
            # goes right over the support foot and stays there in single support.
            cy = self.zmp_ref[:, 1].copy()
            zy = cy - self.zc / 9.81 * np.gradient(np.gradient(cy, p.dt), p.dt)
        self.com_ref = np.column_stack([cx, cy])
        self.zmp_model = np.column_stack([zx, zy])

    # ---------------------------------------------------------------- IK
    def _torso_rot(self, torso_yaw):
        """Torso orientation: yaw, then pitched back by torso_lean_back."""
        a = -self.p.torso_lean_back           # rotation about +y; + leans forward
        roty = np.array([[np.cos(a), 0.0, np.sin(a)], [0.0, 1.0, 0.0], [-np.sin(a), 0.0, np.cos(a)]])
        return _rotz(torso_yaw) @ roty

    def _solve_pose(self, torso, torso_yaw, feet, guess=None):
        """Joint dict for a torso pose (xyz, yaw) and feet [x, y, z, yaw]."""
        r_t = self._torso_rot(torso_yaw)
        q = {}
        for s in 'lr':
            f = feet[s]
            target_p = r_t.T @ (np.asarray(f[:3]) - torso)
            target_r = r_t.T @ _rotz(f[3])
            ang = self.model.leg_ik_branch(s, target_p, knee=self.p.knee, target_r=target_r,
                                           guess=None if guess is None else guess[s])
            q.update(dict(zip(self.model.leg_joint_names(s), ang)))
        q['l_shoulder_roll'] = -self.p.arm_roll
        q['r_shoulder_roll'] = self.p.arm_roll
        return q

    def joint_trajectory(self, com_iters=3):
        """(N, 20) joint array in COMMAND_JOINTS order, plus torso path (x, y, z, yaw)."""
        m = self.model
        out = np.zeros((len(self.t), len(COMMAND_JOINTS)))
        torso_path = np.zeros((len(self.t), 4))
        guess = None
        torso = np.array([0.0, 0.0, self.torso_z])
        for k in range(len(self.t)):
            feet = {'l': self.lfoot[k], 'r': self.rfoot[k]}
            yaw = self.torso_yaw[k]
            for _ in range(com_iters):
                q = self._solve_pose(torso, yaw, feet, guess)
                c = self._torso_rot(yaw) @ m.com(q)
                torso[:2] = self.com_ref[k] - c[:2]
            q = self._solve_pose(torso, yaw, feet, guess)
            guess = {s: [q[n] for n in m.leg_joint_names(s)] for s in 'lr'}
            out[k] = [q.get(n, 0.0) for n in COMMAND_JOINTS]
            swing = self.swing_side[k]
            if self.p.hip_roll_comp and swing:
                # +x hip roll axes: stance l_hip_roll +, or r_hip_roll -, lifts the swing side.
                env = self.p.hip_roll_comp * np.sin(np.pi * self.swing_progress[k])
                if swing == 'r':
                    out[k, COMMAND_JOINTS.index('l_hip_roll')] += env
                else:
                    out[k, COMMAND_JOINTS.index('r_hip_roll')] -= env
            torso_path[k] = [torso[0], torso[1], torso[2], yaw]
        return out, torso_path
