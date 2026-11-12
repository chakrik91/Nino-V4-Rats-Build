"""Online ZMP walking for teleop.

The same gait as nino.gait.WalkPattern (footsteps -> ZMP -> preview-controlled
COM -> swing feet -> IK), generated as it goes instead of planned up front:

* a buffer of future samples is kept at least one preview horizon long;
* when it runs short, the next footstep is added from the latest command
  (step length, turn per step), or a closing step / standing if the command
  is zero;
* every tick one sample is taken from the front, the preview controller
  advances one step, and the legs are solved for that sample.

A command therefore takes effect about one preview horizon (plus the rest of
the current step) after it arrives.
"""

from collections import deque

import numpy as np

from nino.gait import GaitParams, _min_jerk, _rot2, _rotz, preview_gains
from nino.kinematics import COMMAND_JOINTS, NinoModel


class OnlineGait:
    """Step-by-step ZMP walking driven by a (step_length, turn) command."""

    def __init__(self, params=None, model=None):
        self.p = params or GaitParams()
        self.model = model or NinoModel()
        p, m = self.p, self.model
        zero = m.fk({})
        self.foot_home = {s: zero[f'{s}_foot'][1].copy() for s in 'lr'}
        self.torso_z = p.stand_height - p.dip
        self.foot_z = p.stand_height + self.foot_home['l'][2]
        self.n_dsp = max(1, int(round(p.step_time * p.dsp_ratio / p.dt)))
        self.n_ssp = max(1, int(round(p.step_time * (1 - p.dsp_ratio) / p.dt)))
        self.n_preview = int(round(p.preview_time / p.dt))
        sign = {'l': 1.0, 'r': -1.0}
        self.offset = {s: self.foot_home[s][:2].copy() for s in 'lr'}
        self.zmp_local = {s: np.array([p.zmp_x, sign[s] * p.zmp_y - self.foot_home[s][1]])
                          for s in 'lr'}

        # Planner state (where the buffer's last sample leaves the feet).
        self.center = np.zeros(3)  # x, y, heading of the track between the feet
        self.feet = {s: self._footprint(self.center, s) for s in 'lr'}
        self.next_swing = p.first_swing
        self.together = True       # feet side by side, ZMP between them
        self.zmp_last = self._mid()
        self.buffer = deque()
        self.command = (0.0, 0.0)  # step_length [m], turn [rad/step]

        # Preview controller, one per axis, starting at rest over the ZMP.
        torso = np.array([0.0, 0.0, self.torso_z])
        q0 = self._solve(torso, 0.0, self.feet, None)
        self.zc = self.torso_z + m.com(q0)[2]
        self.a, self.b, self.c, self.gi, self.gx, self.gd = preview_gains(p.dt, self.zc, self.n_preview)
        self.state = [np.array([self.zmp_last[i], 0.0, 0.0]) for i in range(2)]
        self.err = [0.0, 0.0]
        self.torso = torso
        self.guess = {s: [q0[n] for n in m.leg_joint_names(s)] for s in 'lr'}
        self._fill()

    # ----------------------------------------------------------- planner
    def _footprint(self, center, side):
        xy = center[:2] + _rot2(center[2]) @ self.offset[side]
        return np.array([xy[0], xy[1], self.foot_z, center[2]])

    def _zmp_of(self, side):
        f = self.feet[side]
        return f[:2] + _rot2(f[3]) @ self.zmp_local[side]

    def _mid(self):
        return 0.5 * (self._zmp_of('l') + self._zmp_of('r'))

    def _push(self, zmp, swing='', progress=-1.0):
        self.buffer.append({
            'zmp': np.array(zmp, dtype=float),
            'l': self.feet['l'].copy(),
            'r': self.feet['r'].copy(),
            'swing': swing,
            'progress': progress,
        })

    def _shift(self, n, z1):
        z0 = self.zmp_last
        for i in range(n):
            self._push(z0 + (z1 - z0) * _min_jerk((i + 1) / n))
        self.zmp_last = np.array(z1, dtype=float)

    def _add_step(self, step_length, turn, closing=False):
        p = self.p
        swing = self.next_swing
        support = 'r' if swing == 'l' else 'l'
        if not closing:
            self.center[2] += turn
            self.center[:2] += _rot2(self.center[2]) @ np.array([step_length, 0.0])
        self._shift(self.n_dsp, self._zmp_of(support))
        start = self.feet[swing].copy()
        end = self._footprint(self.center, swing)
        for i in range(self.n_ssp):
            s = (i + 1) / self.n_ssp
            f = start + (end - start) * _min_jerk((s - 0.1) / 0.8)
            f[2] = self.foot_z + p.lift * 0.5 * (1 - np.cos(2 * np.pi * s))
            self.feet[swing] = f
            self._push(self.zmp_last, swing, s)
        self.feet[swing] = end
        self.next_swing = support
        self.together = closing

    def _add_stand(self, n):
        if not self.together:
            return
        mid = self._mid()
        if np.linalg.norm(mid - self.zmp_last) > 1e-6:
            self._shift(self.n_dsp, mid)
        for _ in range(n):
            self._push(mid)

    def _fill(self):
        while len(self.buffer) <= self.n_preview + 1:
            step_length, turn = self.command
            moving = abs(step_length) > 1e-4 or abs(turn) > 1e-4
            if moving:
                self._add_step(step_length, turn)
            elif not self.together:
                self._add_step(0.0, 0.0, closing=True)
            else:
                self._add_stand(10)

    def set_command(self, step_length, turn):
        self.command = (float(step_length), float(turn))

    @property
    def walking(self):
        return not self.together or bool(self.buffer and self.buffer[0]['swing'])

    # ---------------------------------------------------------------- IK
    def _solve(self, torso, torso_yaw, feet, guess):
        r_t = _rotz(torso_yaw)
        q = {}
        for s in 'lr':
            f = feet[s]
            ang = self.model.leg_ik_branch(
                s, r_t.T @ (np.asarray(f[:3]) - torso), knee=self.p.knee,
                target_r=_rotz(f[3] - torso_yaw), guess=None if guess is None else guess[s])
            q.update(dict(zip(self.model.leg_joint_names(s), ang)))
        q['l_shoulder_roll'] = -self.p.arm_roll
        q['r_shoulder_roll'] = self.p.arm_roll
        return q

    # -------------------------------------------------------------- step
    def step(self, com_iters=2):
        """Advance one sample. Returns (joints in COMMAND_JOINTS order, sample)."""
        self._fill()
        ref = np.array([s['zmp'] for s in list(self.buffer)[:self.n_preview + 1]])
        sample = self.buffer.popleft()
        com = np.zeros(2)
        for i in range(2):
            x = self.state[i]
            com[i] = x[0]
            self.err[i] += (self.c @ x)[0] - ref[0, i]
            u = -self.gi * self.err[i] - self.gx @ x - self.gd @ ref[1:, i]
            self.state[i] = self.a @ x + self.b[:, 0] * u
        feet = {'l': sample['l'], 'r': sample['r']}
        yaw = 0.5 * (sample['l'][3] + sample['r'][3])
        sample['torso_yaw'] = yaw
        for _ in range(com_iters):
            q = self._solve(self.torso, yaw, feet, self.guess)
            self.torso[:2] = com - (_rotz(yaw) @ self.model.com(q))[:2]
        q = self._solve(self.torso, yaw, feet, self.guess)
        self.guess = {s: [q[n] for n in self.model.leg_joint_names(s)] for s in 'lr'}
        return np.array([q.get(n, 0.0) for n in COMMAND_JOINTS]), sample
