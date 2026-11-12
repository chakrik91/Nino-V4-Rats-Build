"""Record a walk and plot where the robot and its feet went.

Logs the ground-truth torso pose (/model/nino/pose) and /joint_states, then
rebuilds each foot's world pose with the URDF kinematics. On Ctrl+C (or after
`duration` s of sim time) it writes to walk_logs/<time>_<tag>/:

  record.npz   t, torso xyz + rpy, joint names + positions, foot xy + yaw
  path.png     torso and foot paths seen from above
  heading.png  torso yaw, foot yaws, roll and pitch over time
  summary.txt  distance, drift, final heading, yaw gained per stance foot

    ros2 run nino walk_recorder --ros-args -p tag:=backward
"""

import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

from nino.kinematics import NinoModel


def _rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def _rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


class WalkRecorder(Node):

    def __init__(self):
        super().__init__(
            'walk_recorder',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('tag', 'walk')
        self.declare_parameter('duration', 0.0)  # sim seconds; 0 = until Ctrl+C
        self.declare_parameter('out_dir', os.path.join(os.getcwd(), 'walk_logs'))
        self.duration = float(self.get_parameter('duration').value)
        self.joints = None
        self.rows = []
        self.t0 = None
        self.done = False
        self.create_subscription(JointState, '/joint_states', self._on_joints, 50)
        self.create_subscription(PoseStamped, '/model/nino/pose', self._on_pose, 50)
        self.get_logger().info('Recording; Ctrl+C to stop and plot.')

    def _on_joints(self, msg):
        self.joints = (list(msg.name), list(msg.position))

    def _on_pose(self, msg):
        if self.joints is None or self.done:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = t
        p = msg.pose.position
        self.rows.append((t - self.t0, (p.x, p.y, p.z), _rpy(msg.pose.orientation),
                          dict(zip(*self.joints))))
        if self.duration > 0 and t - self.t0 >= self.duration:
            self.done = True
            raise SystemExit

    # ------------------------------------------------------------- output
    def save(self):
        if len(self.rows) < 2:
            self.get_logger().warn('Nothing recorded.')
            return None
        model = NinoModel()
        names = sorted(self.rows[0][3])
        t = np.array([r[0] for r in self.rows])
        xyz = np.array([r[1] for r in self.rows])
        rpy = np.array([r[2] for r in self.rows])
        q = np.array([[r[3].get(n, 0.0) for n in names] for r in self.rows])
        feet = {s: np.zeros((len(t), 4)) for s in 'lr'}  # x, y, z, yaw
        for k, r in enumerate(self.rows):
            fk = model.fk(r[3])
            rt = _rot(*rpy[k])
            for s in 'lr':
                rf, pf = fk[f'{s}_foot']
                w = rt @ rf
                pw = xyz[k] + rt @ pf
                feet[s][k] = (pw[0], pw[1], pw[2], math.atan2(w[1, 0], w[0, 0]))

        stamp = time.strftime('%Y%m%d_%H%M%S')
        tag = str(self.get_parameter('tag').value)
        out = os.path.join(str(self.get_parameter('out_dir').value), f'{stamp}_{tag}')
        os.makedirs(out, exist_ok=True)
        np.savez(os.path.join(out, 'record.npz'), t=t, xyz=xyz, rpy=rpy, joint_names=names,
                 q=q, lfoot=feet['l'], rfoot=feet['r'])
        summary = self._summary(t, xyz, rpy, feet)
        with open(os.path.join(out, 'summary.txt'), 'w') as f:
            f.write(summary)
        self._plots(out, t, xyz, rpy, feet)
        self.get_logger().info(f'Saved {out}\n{summary}')
        return out

    @staticmethod
    def _stance(feet):
        """Which foot carries the robot per sample: the lower one, if clearly lower."""
        dz = feet['l'][:, 2] - feet['r'][:, 2]
        return np.where(dz < -0.004, 'l', np.where(dz > 0.004, 'r', 'b'))

    def _summary(self, t, xyz, rpy, feet):
        yaw = np.unwrap(rpy[:, 2])
        stance = self._stance(feet)
        dyaw = np.diff(yaw)
        lines = [
            f'duration        {t[-1]:.1f} s',
            f'forward (x)     {xyz[-1, 0] - xyz[0, 0]:+.3f} m',
            f'sideways (y)    {xyz[-1, 1] - xyz[0, 1]:+.3f} m (+ = left)',
            f'final yaw       {yaw[-1] - yaw[0]:+.3f} rad = {math.degrees(yaw[-1] - yaw[0]):+.1f} deg'
            ' (+ = turned left)',
            f'max |roll|      {np.abs(rpy[:, 0]).max():.3f} rad',
            f'max |pitch|     {np.abs(rpy[:, 1]).max():.3f} rad',
            'torso yaw gained while standing on:',
            f'  left foot     {dyaw[stance[1:] == "l"].sum():+.4f} rad',
            f'  right foot    {dyaw[stance[1:] == "r"].sum():+.4f} rad',
            f'  both feet     {dyaw[stance[1:] == "b"].sum():+.4f} rad',
            'foot yaw slip on the ground (yaw change while that foot is down):',
        ]
        for s in 'lr':
            down = (stance == s) | (stance == 'b')
            fy = np.unwrap(feet[s][:, 3])
            lines.append(f'  {s} foot        {np.diff(fy)[down[1:] & down[:-1]].sum():+.4f} rad')
        return '\n'.join(lines) + '\n'

    def _plots(self, out, t, xyz, rpy, feet):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(9, 5))
        ax.plot(xyz[:, 0], xyz[:, 1], label='torso', color='#333333')
        for s, c in (('l', '#1f77b4'), ('r', '#d62728')):
            ax.plot(feet[s][:, 0], feet[s][:, 1], color=c, lw=0.8, label=f'{s} foot')
        ax.axhline(0, color='#aaaaaa', lw=0.6, ls='--')
        ax.set_xlabel('x forward [m]')
        ax.set_ylabel('y left [m]')
        ax.set_aspect('equal', adjustable='datalim')
        ax.set_title('Path from above (straight line = dashed)')
        ax.legend()
        fig.tight_layout()
        fig.savefig(os.path.join(out, 'path.png'), dpi=120)
        plt.close(fig)

        fig, axs = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
        axs[0].plot(t, np.degrees(np.unwrap(rpy[:, 2])), color='#333333', label='torso yaw')
        for s, c in (('l', '#1f77b4'), ('r', '#d62728')):
            axs[0].plot(t, np.degrees(np.unwrap(feet[s][:, 3])), color=c, lw=0.8, label=f'{s} foot yaw')
        axs[0].set_ylabel('yaw [deg] (+ = left)')
        axs[0].legend()
        axs[0].grid(alpha=0.3)
        axs[1].plot(t, np.degrees(rpy[:, 0]), label='roll')
        axs[1].plot(t, np.degrees(rpy[:, 1]), label='pitch')
        axs[1].set_ylabel('[deg]')
        axs[1].set_xlabel('sim time [s]')
        axs[1].legend()
        axs[1].grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out, 'heading.png'), dpi=120)
        plt.close(fig)


def main(args=None):
    rclpy.init(args=args)
    node = WalkRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
