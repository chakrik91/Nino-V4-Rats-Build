"""Walk Nino forward in a straight line with the arms down.

Two gaits, chosen with the `gait` parameter:

  zmp         ZMP preview-control gait (nino.gait), planned for the V3 body.
  oscillator  the hardware gait: the MATLAB osc2.m / TEST0.m oscillator
              trajectory (nino.osc_gait), with the servo speed cap TEST0.m
              sends to the robot.
  teleop      the zmp gait generated online (nino.online_gait), driven by
              /cmd_vel: linear.x walks forward/back, angular.z turns.
              Stops (feet together) when /cmd_vel is zero or goes quiet.

Both precompute the motion, ease from the current pose into it, then stream
joint positions to /forward_position_controller. Balance is open loop; the zmp
gait holds its planned heading with the IMU yaw (heading_gain, 0 = off).

    ros2 run nino walker                                   # zmp
    ros2 run nino walker --ros-args -p gait:=oscillator
    ros2 run nino walker --ros-args -p gait:=oscillator -p osc_cycles:=20
    ros2 run nino walker --ros-args -p knee:=backward      # any gait
    ros2 run nino walker --ros-args -p gait:=teleop        # then: ros2 run nino teleop_keys
"""

import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray

from nino.gait import GaitParams, WalkPattern
from nino.kinematics import COMMAND_JOINTS, NinoModel
from nino.online_gait import OnlineGait
from nino.osc_gait import OscillatorGait, OscParams

GAITS = ('zmp', 'oscillator', 'teleop')

# ZMP gait parameters (SI units), named as in GaitParams.
ZMP_PARAMS = ('steps', 'step_length', 'step_time', 'dsp_ratio', 'lift', 'dip',
              'zmp_x', 'zmp_y', 'first_swing', 'turn')

# Oscillator gait parameters, in the units of osc2.m / TEST0.m (mm, s).
OSC_DEFAULTS = OscParams()
OSC_PARAMS = {
    'osc_cycles': 10,                         # cycles to walk (TEST0.m loops forever)
    'osc_cycle_time': OSC_DEFAULTS.cycle_time,  # T [s]
    'osc_dsp': OSC_DEFAULTS.dsp,              # double-support share
    'osc_stride': OSC_DEFAULTS.a_move[0],     # A_move x [mm]
    'osc_lift': OSC_DEFAULTS.a_move[2],       # A_move z [mm]
    'osc_sway': OSC_DEFAULTS.a_bal[1],        # A_bal y [mm]
    'osc_bob': OSC_DEFAULTS.a_bal[2],         # A_bal z [mm]
    'osc_dip': OSC_DEFAULTS.dip,              # DIP [mm]
}

# TEST0.m / SERVO_DATA_T3_1.m send moving speed 100 to every servo:
# 100 x 0.114 rpm (MX-28) = 11.4 rpm = 1.19 rad/s.
HARDWARE_SERVO_SPEED = 100 * 0.114 * 2 * np.pi / 60


def _ease(s):
    s = min(max(s, 0.0), 1.0)
    return s ** 3 * (10 - 15 * s + 6 * s * s)


class Walker(Node):

    def __init__(self):
        super().__init__(
            'nino_walker',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('gait', 'zmp')
        zmp_defaults = GaitParams()
        for name in ZMP_PARAMS:
            self.declare_parameter(name, getattr(zmp_defaults, name))
        for name, value in OSC_PARAMS.items():
            self.declare_parameter(name, value)
        self.declare_parameter('arm_roll', zmp_defaults.arm_roll)
        # Knee direction, both gaits: 'forward' (human) or 'backward'
        # (bird-like, closer to the straight CAD pose).
        self.declare_parameter('knee', 'forward')
        # Heading hold (zmp gait): IMU yaw vs the planned heading. Each swing foot
        # lands facing the planned heading (hip_yaw), then eases back in stance,
        # turning the torso into line. 0 = off (fully open loop).
        self.declare_parameter('heading_gain', 1.0)
        self.declare_parameter('heading_limit', 0.25)
        # Joint speed cap [rad/s]. -1: per gait (hardware cap for oscillator,
        # none for zmp); 0: no cap.
        self.declare_parameter('servo_speed', -1.0)
        self.declare_parameter('ramp_time', 2.0)
        self.declare_parameter('rate', 100.0)
        # Teleop: /cmd_vel limits and the silence after which the robot stops.
        self.declare_parameter('max_speed', 0.08)       # m/s (= step_length / step_time)
        self.declare_parameter('max_turn_rate', 0.4)    # rad/s
        self.declare_parameter('cmd_timeout', 0.5)      # s

        gait = str(self.get_parameter('gait').value)
        if gait not in GAITS:
            raise ValueError(f"gait must be one of {GAITS}, got '{gait}'")
        self.gait = gait
        self.pattern = None
        self.online = None
        t0 = time.time()
        if gait == 'zmp':
            self.traj, self.dt = self._plan_zmp()
        elif gait == 'oscillator':
            self.traj, self.dt = self._plan_oscillator()
        else:
            self._setup_teleop()
        if self.online is None:
            self.get_logger().info(
                f'{gait} gait ready: {len(self.traj) * self.dt:.1f} s of motion '
                f'(planned in {time.time() - t0:.1f} s).')

        speed = float(self.get_parameter('servo_speed').value)
        if speed < 0:
            speed = HARDWARE_SERVO_SPEED if gait == 'oscillator' else 0.0
        self.servo_speed = speed
        if speed > 0:
            self.get_logger().info(f'Joint speed capped at {speed:.2f} rad/s.')

        self.heading_gain = float(self.get_parameter('heading_gain').value)
        self.heading_limit = float(self.get_parameter('heading_limit').value)
        if self.pattern is None and self.online is None:
            self.heading_gain = 0.0  # oscillator: no swing phases to steer with
        self.hip_yaw_idx = {s: COMMAND_JOINTS.index(f'{s}_hip_yaw') for s in 'lr'}
        self.yaw_corr = {'l': 0.0, 'r': 0.0}
        self.yaw_from = {'l': 0.0, 'r': 0.0}
        self.prev_swing = ''
        self.yaw = None
        self.yaw0 = None
        if self.heading_gain:
            self.get_logger().info(f'IMU heading hold on (gain {self.heading_gain:.2f}).')

        self.ramp_time = float(self.get_parameter('ramp_time').value)
        self.start_pose = None
        self.t_start = None
        self.t_last = None
        self.last_cmd = None
        self.finished = False
        self.pub = self.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)
        self.create_subscription(Imu, '/imu', self._on_imu, 10)
        if self.online is not None:
            self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._tick)

    # ------------------------------------------------------------ planning
    def _plan_zmp(self):
        kwargs = {n: self.get_parameter(n).value for n in ZMP_PARAMS}
        kwargs['steps'] = int(kwargs['steps'])
        kwargs['arm_roll'] = float(self.get_parameter('arm_roll').value)
        kwargs['knee'] = str(self.get_parameter('knee').value)
        params = GaitParams(**kwargs)
        self.get_logger().info(
            f'Planning zmp gait: {params.steps} steps of {params.step_length:.3f} m, '
            f'{params.step_time:.2f} s each, turn {params.turn:+.3f} rad/step, '
            f'knees {params.knee} ...')
        pattern = WalkPattern(params, NinoModel())
        traj, _ = pattern.joint_trajectory()
        self.pattern = pattern
        return traj, params.dt

    def _setup_teleop(self):
        kwargs = {n: self.get_parameter(n).value for n in ZMP_PARAMS if n not in ('steps', 'turn')}
        kwargs['arm_roll'] = float(self.get_parameter('arm_roll').value)
        kwargs['knee'] = str(self.get_parameter('knee').value)
        kwargs['preview_time'] = 1.2  # shorter horizon: commands act sooner
        params = GaitParams(**kwargs)
        self.online = OnlineGait(params, NinoModel())
        self.dt = params.dt
        self.step_time = params.step_time
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.max_turn_rate = float(self.get_parameter('max_turn_rate').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.cmd_stamp = None
        self.cmd = (0.0, 0.0)
        self.samples_done = 0
        self.online_q, self.online_sample = self.online.step()
        self.traj = np.array([self.online_q])  # ramp target: the standing pose
        self.get_logger().info(
            f'teleop ready: knees {params.knee}, up to {self.max_speed:.2f} m/s and '
            f'{self.max_turn_rate:.2f} rad/s. Send /cmd_vel (ros2 run nino teleop_keys).')

    def _on_cmd_vel(self, msg):
        vx = float(np.clip(msg.linear.x, -self.max_speed, self.max_speed))
        wz = float(np.clip(msg.angular.z, -self.max_turn_rate, self.max_turn_rate))
        self.cmd = (vx * self.step_time, wz * self.step_time)
        self.cmd_stamp = self._now()

    def _teleop_target(self, t):
        if self.cmd_stamp is not None and self._now() - self.cmd_stamp > self.cmd_timeout:
            self.cmd = (0.0, 0.0)
        self.online.set_command(*self.cmd)
        due = int((t - self.ramp_time) / self.dt)
        for _ in range(min(due - self.samples_done, 5)):  # catch up at most 5 samples a tick
            self.online_q, self.online_sample = self.online.step()
            self.samples_done += 1
        self.samples_done = max(self.samples_done, due - 5)
        s = self.online_sample
        cmd = self.online_q.copy()
        if self.heading_gain:
            corr = self._heading_correction(s['swing'], s['progress'], s['torso_yaw'])
            for side in 'lr':
                cmd[self.hip_yaw_idx[side]] += corr[side]
        return cmd

    def _plan_oscillator(self):
        v = {n: float(self.get_parameter(n).value) for n in OSC_PARAMS}
        params = OscParams(
            cycle_time=v['osc_cycle_time'],
            dsp=v['osc_dsp'],
            a_move=(v['osc_stride'], 0.0, v['osc_lift']),
            a_bal=(0.0, v['osc_sway'], v['osc_bob']),
            dip=v['osc_dip'],
            arm_roll=float(self.get_parameter('arm_roll').value),
            knee=str(self.get_parameter('knee').value),
        )
        cycles = int(v['osc_cycles'])
        self.get_logger().info(
            f'Planning oscillator gait: {cycles} cycles of {params.cycle_time:.2f} s, '
            f'stride {params.a_move[0]:.0f} mm, lift {params.a_move[2]:.0f} mm, '
            f'sway {params.a_bal[1]:.1f} mm, DIP {params.dip:.0f} mm, knees {params.knee} ...')
        osc = OscillatorGait(params, NinoModel())
        cycle = osc.cycle()
        stance = osc.stance()
        # Walk: the cycle repeated (TEST0.m streams it in a loop), then ease
        # from wherever the cycle ends into the feet-down stance over 1 s.
        walk = np.tile(cycle, (cycles, 1))
        n_stop = max(1, int(round(1.0 / osc.dt)))
        stop = np.array([walk[-1] + (stance - walk[-1]) * _ease((k + 1) / n_stop)
                         for k in range(n_stop)])
        return np.vstack([walk, stop]), osc.dt

    # ------------------------------------------------------------- playback
    def _on_joint_state(self, msg):
        if self.start_pose is None:
            pos = dict(zip(msg.name, msg.position))
            if all(n in pos for n in COMMAND_JOINTS):
                self.start_pose = np.array([pos[n] for n in COMMAND_JOINTS])
                self.get_logger().info('Got joint states, easing into the walking pose.')

    def _on_imu(self, msg):
        q = msg.orientation
        self.yaw = float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def _heading_correction(self, swing, progress, planned_yaw):
        """Hip-yaw offsets from the heading error.

        swing: foot in the air ('l', 'r' or ''), progress: its swing 0..1,
        planned_yaw: heading the gait plans for this sample.
        """
        if not self.heading_gain or self.yaw is None:
            return self.yaw_corr
        if self.yaw0 is None:
            self.yaw0 = self.yaw  # heading at the first gait sample = plan's zero
        err = self.yaw - self.yaw0 - planned_yaw
        err = float(np.arctan2(np.sin(err), np.cos(err)))
        if swing != self.prev_swing:
            self.yaw_from = dict(self.yaw_corr)
            self.prev_swing = swing
        if swing:
            blend = _ease(progress)
            stance = 'r' if swing == 'l' else 'l'
            # World foot yaw = torso yaw + hip yaw: land the foot on the planned heading.
            target = float(np.clip(-self.heading_gain * err, -self.heading_limit, self.heading_limit))
            self.yaw_corr[swing] = self.yaw_from[swing] + (target - self.yaw_from[swing]) * blend
            self.yaw_corr[stance] = self.yaw_from[stance] * (1 - blend)
        return self.yaw_corr

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _target(self, t):
        if t < self.ramp_time:
            return self.start_pose + (self.traj[0] - self.start_pose) * _ease(t / self.ramp_time)
        if self.online is not None:
            return self._teleop_target(t)
        f = (t - self.ramp_time) / self.dt
        i = int(f)
        if i >= len(self.traj) - 1:
            if not self.finished:
                self.finished = True
                self.get_logger().info('Walk finished, holding the stance.')
            return self.traj[-1]
        a = f - i
        cmd = (1 - a) * self.traj[i] + a * self.traj[i + 1]
        if self.heading_gain:
            corr = self._heading_correction(self.pattern.swing_side[i], self.pattern.swing_progress[i],
                                            self.pattern.torso_yaw[i])
            for s in 'lr':
                cmd[self.hip_yaw_idx[s]] += corr[s]
        return cmd

    def _tick(self):
        if self.start_pose is None:
            return
        now = self._now()
        if self.t_start is None:
            self.t_start = now
            self.t_last = now
            self.last_cmd = self.start_pose.copy()
        cmd = self._target(now - self.t_start)
        if self.servo_speed > 0:
            # Like a Dynamixel with a moving-speed limit: head for the target
            # no faster than servo_speed.
            step = self.servo_speed * max(now - self.t_last, 0.0)
            cmd = self.last_cmd + np.clip(cmd - self.last_cmd, -step, step)
        self.t_last = now
        self.last_cmd = cmd
        self.pub.publish(Float64MultiArray(data=[float(v) for v in cmd]))


def main(args=None):
    rclpy.init(args=args)
    node = Walker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        # Ctrl+C can shut the context down mid-spin; only real errors propagate.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
