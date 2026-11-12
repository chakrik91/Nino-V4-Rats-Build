"""Kinematics of Nino V3 read straight from the URDF.

Every joint in nino_body.xacro has rpy = 0, so a link frame is its parent
frame translated by the joint origin and rotated about the joint axis.
"""

import os
import xml.etree.ElementTree as ET

import numpy as np

# IK seeds per knee branch: hip_yaw, hip_roll, hip_pitch, knee, ankle_pitch, ankle_roll.
KNEE_SEEDS = {
    'forward': (0.0, 0.0, -0.4, 0.8, -0.4, 0.0),
    'backward': (0.0, 0.0, 0.4, -0.8, 0.4, 0.0),
}

LEG_JOINTS = ('hip_yaw', 'hip_roll', 'hip_pitch', 'knee', 'ankle_pitch', 'ankle_roll')

# Order of /forward_position_controller/commands (config/controllers.yaml).
COMMAND_JOINTS = (
    'neck_yaw', 'head_pitch',
    'r_shoulder_pitch', 'r_shoulder_roll', 'r_elbow',
    'l_shoulder_pitch', 'l_shoulder_roll', 'l_elbow',
    'r_hip_yaw', 'r_hip_roll', 'r_hip_pitch', 'r_knee', 'r_ankle_pitch', 'r_ankle_roll',
    'l_hip_yaw', 'l_hip_roll', 'l_hip_pitch', 'l_knee', 'l_ankle_pitch', 'l_ankle_roll',
)


def default_urdf_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('nino'), 'urdf', 'nino_body.xacro')


def _vec(text):
    return np.array([float(v) for v in text.split()])


def _cross(a, b):
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def axis_angle(axis, angle):
    """Rotation matrix for a unit axis and an angle (Rodrigues)."""
    x, y, z = axis
    c, s = np.cos(angle), np.sin(angle)
    # Every Nino joint turns about a unit x, y or z axis: build those directly.
    if x == 1.0 and y == 0.0 and z == 0.0:
        return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
    if y == 1.0 and x == 0.0 and z == 0.0:
        return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    if z == 1.0 and x == 0.0 and y == 0.0:
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k)


class NinoModel:
    """Forward kinematics, centre of mass and leg inverse kinematics."""

    def __init__(self, urdf_path=None):
        root = ET.parse(urdf_path or default_urdf_path()).getroot()
        self.joints = {}       # child link -> joint data
        self.joint_child = {}  # joint name -> child link
        for j in root.findall('joint'):
            child = j.find('child').get('link')
            axis = _vec(j.find('axis').get('xyz'))
            self.joints[child] = {
                'name': j.get('name'),
                'parent': j.find('parent').get('link'),
                'xyz': _vec(j.find('origin').get('xyz')),
                'axis': axis / np.linalg.norm(axis),
            }
            self.joint_child[j.get('name')] = child
        self.masses = {}
        for link in root.findall('link'):
            inertial = link.find('inertial')
            if inertial is not None:
                self.masses[link.get('name')] = (
                    float(inertial.find('mass').get('value')),
                    _vec(inertial.find('origin').get('xyz')),
                )
        self.total_mass = sum(m for m, _ in self.masses.values())
        self.root = 'torso'

        # Leg chains: link names from the hip down to the foot.
        self.leg_links = {}
        for side in 'lr':
            chain, link = [], f'{side}_foot'
            while link != self.root:
                chain.append(link)
                link = self.joints[link]['parent']
            self.leg_links[side] = chain[::-1]

    # ------------------------------------------------------------------ FK
    def fk(self, q):
        """Pose (R, p) of every link in the torso frame for joint dict q."""
        poses = {self.root: (np.eye(3), np.zeros(3))}

        def pose(link):
            if link not in poses:
                j = self.joints[link]
                r_p, p_p = pose(j['parent'])
                poses[link] = (
                    r_p @ axis_angle(j['axis'], q.get(j['name'], 0.0)),
                    p_p + r_p @ j['xyz'],
                )
            return poses[link]

        for link in self.joints:
            pose(link)
        return poses

    def com(self, q):
        """Whole-body centre of mass in the torso frame."""
        poses = self.fk(q)
        c = np.zeros(3)
        for link, (m, p) in self.masses.items():
            r, o = poses[link]
            c += m * (o + r @ p)
        return c / self.total_mass

    def leg_fk(self, side, angles):
        """Foot pose and per-joint (origin, axis) for 6 leg angles."""
        r, p = np.eye(3), np.zeros(3)
        frames = []
        for link, a in zip(self.leg_links[side], angles):
            j = self.joints[link]
            p = p + r @ j['xyz']
            axis_world = r @ j['axis']
            frames.append((p.copy(), axis_world))
            r = r @ axis_angle(j['axis'], a)
        return r, p, frames

    # ------------------------------------------------------------------ IK
    def leg_ik(self, side, target_p, target_r=None, guess=None, iters=30, tol=1e-6):
        """Damped least-squares IK for one leg.

        target_p, target_r: foot link pose in the torso frame.
        Returns 6 angles (hip_yaw .. ankle_roll).
        """
        target_r = np.eye(3) if target_r is None else target_r
        q = np.zeros(6) if guess is None else np.array(guess, dtype=float)
        lam = 1e-4
        for _ in range(iters):
            r, p, frames = self.leg_fk(side, q)
            e_p = target_p - p
            e_r = 0.5 * (_cross(r[:, 0], target_r[:, 0]) + _cross(r[:, 1], target_r[:, 1])
                         + _cross(r[:, 2], target_r[:, 2]))
            err = np.concatenate([e_p, e_r])
            if np.dot(err, err) < tol * tol:
                break
            origins = np.array([o for o, _ in frames])
            axes = np.array([a for _, a in frames])
            jac = np.vstack([np.cross(axes, p - origins).T, axes.T])
            jjt = jac @ jac.T + lam * np.eye(6)
            q = q + jac.T @ np.linalg.solve(jjt, err)
        return q

    def leg_ik_branch(self, side, target_p, knee='forward', guess=None, target_r=None):
        """Leg IK on a chosen knee branch.

        The leg has two solutions for most foot poses:
          'forward'   human-like, knee bent forward: knee > 0,
                      hip_pitch and ankle_pitch < 0.
          'backward'  knee bent backward: knee < 0. The CAD zero pose already
                      sits on this side (knee axis 1.6 cm behind the hip-ankle
                      line), so it needs less bend and looks more upright.
        guess (previous sample) keeps the branch; if the solver still lands on
        the wrong side it restarts from the branch seed.
        """
        if knee not in KNEE_SEEDS:
            raise ValueError(f"knee must be one of {tuple(KNEE_SEEDS)}, got '{knee}'")
        seed = KNEE_SEEDS[knee]
        sign = 1.0 if knee == 'forward' else -1.0
        ang = self.leg_ik(side, target_p, target_r, guess=seed if guess is None else guess)
        if sign * ang[3] <= 0.0:
            ang = self.leg_ik(side, target_p, target_r, guess=seed)
        if sign * ang[3] <= 0.0:
            raise RuntimeError(f'{side} leg IK has no knee-{knee} solution (foot too far?)')
        return ang

    def leg_joint_names(self, side):
        return [f'{side}_{n}' for n in LEG_JOINTS]
