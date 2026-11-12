"""Show a hardware servo pose in Gazebo.

The pose file lists servo ID and tick, one per line ("id,tick", as on the
robot), e.g. config/poses/old_neutral.txt:

    1,2047
    2,2047
    ...
    20,511

Ticks become joint angles with config/servo_map.yaml (the same map the action
files use). The robot eases from where it is to that pose over --seconds and
holds it; IDs missing from the file keep their position.

    ros2 launch nino sim.launch.py                       # first, in another terminal
    ros2 run nino show_pose src/nino/config/poses/old_neutral.txt
    ros2 run nino show_pose my_pose.txt --seconds 5
"""

import argparse
import math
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


def read_pose_file(path, servo_map):
    """{joint: rad} from an "id,tick" file."""
    by_id = {servo_map.joints[n]['id']: n for n in servo_map.order}
    pose = {}
    with open(path, encoding='utf-8') as f:
        for number, line in enumerate(f, start=1):
            line = line.split('#')[0].strip()
            if not line:
                continue
            try:
                servo_id, tick = (int(v) for v in line.replace(' ', '').split(','))
            except ValueError:
                raise SystemExit(f'{path}:{number}: expected "id,tick", got "{line}"') from None
            if servo_id not in by_id:
                raise SystemExit(f'{path}:{number}: servo ID {servo_id} is not in {servo_map.path}')
            name = by_id[servo_id]
            j = servo_map.joints[name]
            model = MODELS[j['model']]
            if not 0 <= tick <= model['max_tick']:
                raise SystemExit(f'{path}:{number}: tick {tick} outside 0..{model["max_tick"]}')
            pose[name] = (tick - j['zero_tick']) / (j['direction'] * model['ticks_per_rad'])
    return pose


class ShowPose(Node):

    def __init__(self, target, seconds):
        super().__init__('nino_show_pose', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.target = target
        self.seconds = seconds
        self.start = None
        self.t0 = None
        self.pub = self.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)
        self.create_timer(0.01, self._tick)
        self.done = False

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_joint_state(self, msg):
        if self.start is None:
            pos = dict(zip(msg.name, msg.position))
            if all(n in pos for n in COMMAND_JOINTS):
                self.start = np.array([pos[n] for n in COMMAND_JOINTS])
                self.goal = np.array([self.target.get(n, pos[n]) for n in COMMAND_JOINTS])
                self.t0 = self._now()
                self.get_logger().info(f'Easing to the pose over {self.seconds:.1f} s.')

    def _tick(self):
        if self.start is None:
            return
        s = min((self._now() - self.t0) / self.seconds, 1.0)
        s = s ** 3 * (10 - 15 * s + 6 * s * s)
        self.pub.publish(Float64MultiArray(data=list(self.start + s * (self.goal - self.start))))
        if s >= 1.0 and not self.done:
            self.done = True
            self.get_logger().info('Holding the pose (the controller keeps it after Ctrl+C).')


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('pose_file', help='"id,tick" lines, as on the robot')
    parser.add_argument('--seconds', type=float, default=3.0, help='ease time (default 3)')
    parser.add_argument('--servo-map', default=None, help='default: the installed servo_map.yaml')
    opt = parser.parse_args(remove_ros_args(sys.argv)[1:])

    servo_map = ServoMap(opt.servo_map)
    target = read_pose_file(opt.pose_file, servo_map)
    print(f'{opt.pose_file} with {servo_map.path}:')
    for name in servo_map.order:
        if name in target:
            print(f'  ID {servo_map.joints[name]["id"]:>2} {name:17} {math.degrees(target[name]):+7.1f} deg')

    rclpy.init(args=args)
    node = ShowPose(target, max(opt.seconds, 0.1))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
