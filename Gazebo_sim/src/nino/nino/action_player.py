"""Play Nino action files (config/actions/knee_*/<action>.txt) in Gazebo.

The same files the hardware will play: rows are converted back to joint
angles with config/servo_map.yaml and streamed to the position controller,
evenly spaced over cycle_period, linearly interpolated between rows.

IMU heading correction (nino.heading_correction, the same rule the firmware
will run): rows play exactly as stored while the heading error is inside the
deadband; outside it, only the two hip_yaw joints get an offset so the next
foot lands on the planned heading. heading_gain:=0.0 plays the files open loop.

    ros2 run nino action_player --ros-args -p action:=front -p cycles:=10
    ros2 run nino action_player --ros-args -p action:=t_left -p knee:=backward
    ros2 run nino action_player --ros-args -p teleop:=true   # + ros2 run nino teleop_keys
    ros2 run nino action_player --ros-args -p heading_gain:=0.0   # open loop

Sequence: ease to neutral.txt (legs straight, 2 s), hold (1 s), ease to
stance.txt (knee bent, stance_time 1.5 s), hold (0.5 s), ease to row 1
(ease_time, 1 s), loop the action, ease back to stance (1 s), hold (0.5 s),
then ease up to neutral (stance_time) and hold. With teleop:=true the action is
chosen from /cmd_vel at every cycle boundary (forward -> front,
backward -> back, turn -> t_left / t_right, zero -> wait in the knee-bent
stance). Folders without neutral.txt use stance.txt for both.
"""

import math
import os

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray

from nino.actions import ServoMap, default_config_dir, read_action
from nino.heading_correction import HeadingCorrector, planned_heading
from nino.kinematics import COMMAND_JOINTS

ACTIONS = ('front', 'back', 't_left', 't_right')


def _ease(s):
    s = min(max(s, 0.0), 1.0)
    return s ** 3 * (10 - 15 * s + 6 * s * s)


class ActionPlayer(Node):

    def __init__(self):
        super().__init__(
            'nino_action_player',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('action', 'front')
        self.declare_parameter('knee', 'forward')
        self.declare_parameter('cycles', 10)
        self.declare_parameter('cycle_period', 0.0)   # 0 = from <actions_dir>/gait.yaml (else 1.0)
        self.declare_parameter('teleop', False)
        self.declare_parameter('actions_dir', '')
        self.declare_parameter('ease_time', 1.0)    # stance <-> row 1, and between actions
        self.declare_parameter('stance_time', 1.5)  # neutral <-> stance
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('rate', 100.0)
        # IMU heading correction (see nino/heading_correction.py).
        self.declare_parameter('heading_gain', 1.0)         # 0 = open loop
        self.declare_parameter('heading_deadband', 2.0)     # deg; inside it rows play as stored
        self.declare_parameter('heading_ki', 0.0)           # integral per step, cancels steady drift
        self.declare_parameter('heading_limit', 0.25)       # rad, largest hip_yaw offset
        self.declare_parameter('heading_max_change', 0.10)  # rad, largest offset change per step
        self.declare_parameter('dsp_ratio', 0.0)            # both-feet-down share; 0 = gait.yaml (else 0.35)
        self.declare_parameter('log_cycles', True)          # one log line per cycle
        # Actions that get the correction. back is left out: in Gazebo it held its
        # heading better open loop (mean error 1.6-2.1 deg) than corrected (3-12 deg).
        self.declare_parameter('heading_actions', ['front', 't_left', 't_right'])

        knee = str(self.get_parameter('knee').value)
        base = str(self.get_parameter('actions_dir').value) or os.path.join(default_config_dir(), 'actions')
        folder = os.path.join(base, f'knee_{knee}')
        servo_map = ServoMap()
        to_row = lambda pose: np.array([pose.get(n, 0.0) for n in COMMAND_JOINTS])  # noqa: E731
        self.files = {}
        for name in ACTIONS:
            path = os.path.join(folder, f'{name}.txt')
            if os.path.exists(path):
                self.files[name] = np.array([to_row(p) for p in read_action(path, servo_map)])
        self.stance = to_row(read_action(os.path.join(folder, 'stance.txt'), servo_map)[0])
        neutral_path = os.path.join(folder, 'neutral.txt')
        self.neutral = (to_row(read_action(neutral_path, servo_map)[0])
                        if os.path.exists(neutral_path) else self.stance.copy())
        self.stance_time = float(self.get_parameter('stance_time').value)
        gait = {}
        gait_yaml = os.path.join(base, 'gait.yaml')
        if os.path.exists(gait_yaml):
            import yaml
            with open(gait_yaml, encoding='utf-8') as f:
                gait = yaml.safe_load(f) or {}
        self.cycle_period = float(self.get_parameter('cycle_period').value)
        if self.cycle_period <= 0.0:
            self.cycle_period = float(gait.get('cycle_period', 1.0))
        self.gait_dsp = float(gait.get('dsp_ratio', 0.35))
        self.ease_time = float(self.get_parameter('ease_time').value)
        self.cycles = int(self.get_parameter('cycles').value)
        self.teleop = bool(self.get_parameter('teleop').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        action = str(self.get_parameter('action').value)
        if not self.teleop and action not in self.files:
            raise ValueError(f"action '{action}' not in {folder} (have {sorted(self.files)})")
        self.get_logger().info(
            f'Loaded {sorted(self.files)} from {folder} '
            f'({len(next(iter(self.files.values())))} rows, cycle {self.cycle_period:.2f} s).')

        dsp = float(self.get_parameter('dsp_ratio').value) or self.gait_dsp
        self.corrector = HeadingCorrector(
            gain=float(self.get_parameter('heading_gain').value),
            deadband=math.radians(float(self.get_parameter('heading_deadband').value)),
            ki=float(self.get_parameter('heading_ki').value),
            limit=float(self.get_parameter('heading_limit').value),
            dsp=dsp,
            max_change=float(self.get_parameter('heading_max_change').value))
        self.hip_yaw_idx = {s: COMMAND_JOINTS.index(f'{s}_hip_yaw') for s in 'lr'}
        # Planned heading per row and heading gained per cycle, from each file.
        self.heading = {}
        for name, rows in self.files.items():
            psi, turn = planned_heading(rows[:, self.hip_yaw_idx['l']], rows[:, self.hip_yaw_idx['r']], dsp)
            self.heading[name] = (psi, turn)
        if self.corrector.gain:
            self.get_logger().info(
                f'IMU heading correction on: gain {self.corrector.gain:.2f}, deadband '
                f'{math.degrees(self.corrector.deadband):.1f} deg, ki {self.corrector.ki:.2f}. '
                'Planned turn per cycle: ' + ', '.join(
                    f'{n} {math.degrees(t):+.1f} deg' for n, (_, t) in sorted(self.heading.items())))
        else:
            self.get_logger().info('IMU heading correction off: files play open loop.')
        self.log_cycles = bool(self.get_parameter('log_cycles').value)
        self.heading_actions = set(self.get_parameter('heading_actions').value)
        if self.corrector.gain:
            self.get_logger().info(f'Corrected actions: {sorted(self.heading_actions)}; others play as stored.')
        self.yaw = None
        self.active = None       # the segment the corrector is following
        self.prev_cycle = None   # action of the previous cycle segment
        self.t_prev = None
        self.cycle_count = 0
        self.max_err = 0.0
        self.max_corr = 0.0

        # Segment queue: each is ('ease', from, to, duration) or ('cycle', name).
        self.queue = [('ease', None, self.neutral, 2.0), ('hold', self.neutral, 1.0),
                      ('ease', self.neutral, self.stance, self.stance_time),
                      ('hold', self.stance, 0.5)]
        if not self.teleop:
            self.queue.append(('ease', self.stance, self.files[action][0], self.ease_time))
            self.queue += [('cycle', action)] * self.cycles
            self.queue += [('ease', self.files[action][0], self.stance, 1.0),
                           ('hold', self.stance, 0.5),
                           ('ease', self.stance, self.neutral, self.stance_time)]
        self.current = None    # running segment and its start time
        self.playing = 'stance'
        self.wanted = 'stance'
        self.cmd_stamp = None
        self.last = None
        self.done_logged = False

        self.pub = self.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)
        self.create_subscription(Imu, '/imu', self._on_imu, 10)
        if self.teleop:
            self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
            self.get_logger().info('Teleop: send /cmd_vel (ros2 run nino teleop_keys).')
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._tick)

    def _on_joint_state(self, msg):
        if self.last is None:
            pos = dict(zip(msg.name, msg.position))
            if all(n in pos for n in COMMAND_JOINTS):
                self.last = np.array([pos[n] for n in COMMAND_JOINTS])

    def _on_imu(self, msg):
        q = msg.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def _segment_started(self, seg):
        """Tell the corrector about cycle boundaries."""
        if seg[0] != 'cycle':
            if self.prev_cycle is not None:
                self._log_cycle(self.prev_cycle)
            self.prev_cycle = None
            return
        name = seg[1]
        if self.prev_cycle == name:
            self._log_cycle(name)
            self.corrector.end_cycle(self.heading[name][1])
        else:
            if self.prev_cycle is not None:
                self._log_cycle(self.prev_cycle)
            self.corrector.start_action(self.yaw)
            self.cycle_count = 0
        self.prev_cycle = name

    def _log_cycle(self, name):
        self.cycle_count += 1
        if self.log_cycles and self.corrector.gain and name in self.heading_actions:
            self.get_logger().info(
                f'{name} cycle {self.cycle_count}: step-average heading error '
                f'{math.degrees(self.corrector.step_err):+.1f} deg '
                f'(max {math.degrees(self.max_err):.1f}), hip_yaw offset up to '
                f'{math.degrees(self.max_corr):.1f} deg')
        self.max_err = 0.0
        self.max_corr = 0.0

    def _on_cmd_vel(self, msg):
        if msg.linear.x > 1e-3:
            self.wanted = 'front'
        elif msg.linear.x < -1e-3:
            self.wanted = 'back'
        elif msg.angular.z > 1e-3:
            self.wanted = 't_left'
        elif msg.angular.z < -1e-3:
            self.wanted = 't_right'
        else:
            self.wanted = 'stance'
        if self.wanted != 'stance' and self.wanted not in self.files:
            self.wanted = 'stance'
        self.cmd_stamp = self._now()

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _plan_teleop(self):
        """Queue the next segment from the wanted action (at cycle boundaries)."""
        if self.cmd_stamp is not None and self._now() - self.cmd_stamp > self.cmd_timeout:
            self.wanted = 'stance'
        want = self.wanted
        if want == self.playing:
            self.queue.append(('cycle', want) if want != 'stance' else ('hold', self.stance, 0.1))
            return
        start = self.stance if self.playing == 'stance' else self.files[self.playing][0]
        end = self.stance if want == 'stance' else self.files[want][0]
        self.get_logger().info(f'{self.playing} -> {want}')
        self.queue.append(('ease', start, end, self.ease_time))
        self.queue.append(('cycle', want) if want != 'stance' else ('hold', self.stance, 0.1))
        self.playing = want

    def _pose(self, seg, t):
        kind = seg[0]
        if kind == 'ease':
            return seg[1] + (seg[2] - seg[1]) * _ease(t / seg[3]), t >= seg[3]
        if kind == 'hold':
            return seg[1], t >= seg[2]
        frames = self.files[seg[1]]
        f = t / self.cycle_period * len(frames)
        if f >= len(frames):
            return frames[0], True
        i = int(f)
        a = f - i
        return (1 - a) * frames[i] + a * frames[(i + 1) % len(frames)], False

    @staticmethod
    def _duration(seg, cycle_period):
        return {'ease': lambda: seg[3], 'hold': lambda: seg[2], 'cycle': lambda: cycle_period}[seg[0]]()

    def _next_segment(self):
        if not self.queue and self.teleop:
            self._plan_teleop()
        if not self.queue:
            return None
        seg = self.queue.pop(0)
        if seg[0] == 'ease' and seg[1] is None:
            seg = ('ease', self.last.copy(), seg[2], seg[3])
        return seg

    def _tick(self):
        if self.last is None:
            return
        now = self._now()
        if self.current is None:
            seg = self._next_segment()
            if seg is None:
                if not self.done_logged:
                    self.done_logged = True
                    self.get_logger().info('Walk finished, standing in neutral.')
                self.pub.publish(Float64MultiArray(data=[float(v) for v in self.neutral]))
                return
            self.current = (seg, now)
        while True:
            seg, t0 = self.current
            if self.active is not self.current:  # new segment (cycles repeat the same tuple)
                self.active = self.current
                self._segment_started(seg)
            pose, finished = self._pose(seg, now - t0)
            if not finished:
                break
            nxt = self._next_segment()
            if nxt is None:
                self.current = None
                break
            # Chain segments on their end times, so cycles stay evenly timed.
            self.current = (nxt, t0 + self._duration(seg, self.cycle_period))
        self.last = pose
        dt = 0.0 if self.t_prev is None else now - self.t_prev
        self.t_prev = now
        if seg[0] == 'cycle' and not finished and seg[1] in self.heading_actions:
            f = min(max((now - t0) / self.cycle_period, 0.0), 0.999999)
            psi = self.heading[seg[1]][0]
            psi_f = float(np.interp(f * len(psi), np.arange(len(psi) + 1),
                                    np.append(psi, self.heading[seg[1]][1])))
            corr = self.corrector.update(seg[1], f, psi_f, self.yaw)
            self.max_err = max(self.max_err, abs(self.corrector.err))
        else:
            self.corrector.decay(dt)
            corr = self.corrector.corr
        out = pose.copy()
        for s in 'lr':
            out[self.hip_yaw_idx[s]] += corr[s]
            self.max_corr = max(self.max_corr, abs(corr[s]))
        self.pub.publish(Float64MultiArray(data=[float(v) for v in out]))


def main(args=None):
    rclpy.init(args=args)
    node = ActionPlayer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
