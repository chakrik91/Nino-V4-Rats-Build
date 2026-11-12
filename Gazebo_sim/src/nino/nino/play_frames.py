"""Play a hardware keyframe sequence (old Nino frame format) in Gazebo.

File format (config/poses/forward_getup.txt):

    frame 1
    delay_ms,1000        time to move from the previous frame to this one
    pause_ms,1000        then hold this frame
    motor_id,position
    1,2058
    ...
    20,511

Ticks become joint angles with config/servo_map.yaml. Each frame is reached
by a linear move over delay_ms, then held for pause_ms. The robot starts from
wherever it is (e.g. lying down: sim.launch.py z:=0.12 pitch:=1.5708).

    ros2 launch nino sim.launch.py z:=0.12 pitch:=1.5708          # face down
    ros2 run nino play_frames src/nino/config/poses/forward_getup.txt
    ros2 run nino play_frames FILE --wait 3 --speed 0.5           # half speed
"""

import argparse
import sys

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from nino.actions import MODELS, ServoMap
from nino.kinematics import COMMAND_JOINTS


def read_frames(path, servo_map):
    """[(name, delay_s, pause_s, {joint: rad})] from the keyframe file."""
    by_id = {servo_map.joints[n]['id']: n for n in servo_map.order}
    frames = []
    with open(path, encoding='utf-8') as f:
        for number, raw in enumerate(f, start=1):
            line = raw.split('#')[0].strip()
            if not line or line.lower() == 'motor_id,position':
                continue
            where = f'{path}:{number}'
            if line.lower().startswith('frame'):
                frames.append([line, 0.0, 0.0, {}])
                continue
            if not frames:
                raise SystemExit(f'{where}: data before the first "frame" line')
            key, _, value = line.replace(' ', '').partition(',')
            try:
                value = int(value)
            except ValueError:
                raise SystemExit(f'{where}: cannot read "{line}"') from None
            if key.lower() == 'delay_ms':
                frames[-1][1] = value / 1000.0
            elif key.lower() == 'pause_ms':
                frames[-1][2] = value / 1000.0
            elif key.isdigit():
                servo_id = int(key)
                if servo_id not in by_id:
                    raise SystemExit(f'{where}: servo ID {servo_id} is not in {servo_map.path}')
                name = by_id[servo_id]
                j = servo_map.joints[name]
                model = MODELS[j['model']]
                if not 0 <= value <= model['max_tick']:
                    raise SystemExit(f'{where}: tick {value} outside 0..{model["max_tick"]}')
                frames[-1][3][name] = (value - j['zero_tick']) / (j['direction'] * model['ticks_per_rad'])
            else:
                raise SystemExit(f'{where}: cannot read "{line}"')
    if not frames:
        raise SystemExit(f'{path} has no frames')
    return [tuple(f) for f in frames]


class PlayFrames(Node):

    def __init__(self, frames, wait, speed):
        super().__init__('nino_play_frames', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])  # frame timing in sim time
        self.frames = frames
        self.wait = wait
        self.speed = speed
        self.segments = None
        self.pub = self.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)
        self.create_timer(0.01, self._tick)
        self.finished = False

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_joint_state(self, msg):
        if self.segments is not None:
            return
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in COMMAND_JOINTS):
            return
        # (start time, duration, from, to, label) moves; holds are moves to the same pose.
        pose = np.array([pos[n] for n in COMMAND_JOINTS])
        t = self._now() + self.wait
        self.segments = []
        for label, delay, pause, target in self.frames:
            goal = np.array([target.get(n, pose[i]) for i, n in enumerate(COMMAND_JOINTS)])
            self.segments.append((t, max(delay / self.speed, 0.01), pose, goal, label))
            t += delay / self.speed + pause / self.speed
            pose = goal
        self.start_pose = self.segments[0][2]
        self.end_time = t
        self.current = -1
        self.get_logger().info(f'{len(self.frames)} frames, {t - self._now():.1f} s'
                               + (f' (starting in {self.wait:.1f} s)' if self.wait else ''))

    def _tick(self):
        if self.segments is None:
            return
        now = self._now()
        cmd = self.start_pose
        for k, (t0, dur, a, b, label) in enumerate(self.segments):
            if now < t0:
                break
            s = min((now - t0) / dur, 1.0)
            cmd = a + s * (b - a)
            if k > self.current:
                self.current = k
                self.get_logger().info(f'{label}: move {dur:.2f} s')
        self.pub.publish(Float64MultiArray(data=list(cmd)))
        if now >= self.end_time and not self.finished:
            self.finished = True
            self.get_logger().info('Sequence done; holding the last frame.')


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('frames_file')
    parser.add_argument('--wait', type=float, default=2.0,
                        help='seconds before frame 1, to let the robot settle (default 2)')
    parser.add_argument('--speed', type=float, default=1.0,
                        help='time scale: 0.5 = half speed (default 1)')
    parser.add_argument('--servo-map', default=None, help='default: the installed servo_map.yaml')
    opt = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if opt.speed <= 0:
        parser.error('--speed must be positive')

    frames = read_frames(opt.frames_file, ServoMap(opt.servo_map))
    rclpy.init(args=args)
    node = PlayFrames(frames, max(opt.wait, 0.0), opt.speed)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
