"""Keyboard teleop for `walker --ros-args -p gait:=teleop`.

Publishes /cmd_vel at 10 Hz from the last key pressed:

    w  forward          s  backward
    a  turn left        d  turn right      (on the spot)
    q  forward + left   e  forward + right
    space / x  stop     Ctrl+C  stop and quit

    ros2 run nino teleop_keys
    ros2 run nino teleop_keys --ros-args -p speed:=0.06 -p turn_rate:=0.3
"""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

HELP = __doc__.split('\n\n')[1]

# key: (forward, turn) as fractions of speed / turn_rate
KEYS = {
    'w': (1.0, 0.0), 's': (-1.0, 0.0),
    'a': (0.0, 1.0), 'd': (0.0, -1.0),
    'q': (1.0, 1.0), 'e': (1.0, -1.0),
    ' ': (0.0, 0.0), 'x': (0.0, 0.0),
}


class TeleopKeys(Node):

    def __init__(self):
        super().__init__('nino_teleop_keys')
        self.declare_parameter('speed', 0.08)      # m/s
        self.declare_parameter('turn_rate', 0.3)   # rad/s
        self.speed = float(self.get_parameter('speed').value)
        self.turn_rate = float(self.get_parameter('turn_rate').value)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.motion = (0.0, 0.0)

    def publish(self):
        msg = Twist()
        msg.linear.x = self.motion[0] * self.speed
        msg.angular.z = self.motion[1] * self.turn_rate
        self.pub.publish(msg)


def _read_key(timeout):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if ready else None


def main(args=None):
    rclpy.init(args=args)
    node = TeleopKeys()
    if not sys.stdin.isatty():
        node.get_logger().error('teleop_keys needs a terminal (run it in its own terminal).')
        return
    settings = termios.tcgetattr(sys.stdin)
    print(HELP)
    labels = {(1.0, 0.0): 'forward', (-1.0, 0.0): 'backward', (0.0, 1.0): 'turn left',
              (0.0, -1.0): 'turn right', (1.0, 1.0): 'forward + left',
              (1.0, -1.0): 'forward + right', (0.0, 0.0): 'stop'}
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            key = _read_key(0.1)
            if key == '\x03':
                break
            if key is not None and key.lower() in KEYS:
                node.motion = KEYS[key.lower()]
                print(f'\r{labels[node.motion]:<16}', end='', flush=True)
            node.publish()
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        node.motion = (0.0, 0.0)
        node.publish()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
