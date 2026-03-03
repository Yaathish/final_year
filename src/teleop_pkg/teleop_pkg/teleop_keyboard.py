#!/usr/bin/env python3
"""
teleop_keyboard.py
------------------
Keyboard teleoperation node for 4-wheel skid steer robot.

Publishes geometry_msgs/Twist to /cmd_vel.

Key bindings:
  W - Move forward
  S - Move backward
  A - Strafe left  (skid steer: rotate left)
  D - Strafe right (skid steer: rotate right)
  Q - Rotate counter-clockwise
  E - Rotate clockwise
  Space - Stop
  Ctrl+C - Quit
"""

import sys
import select
import tty
import termios
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


# Speed settings
LINEAR_SPEED  = 0.3   # m/s
ANGULAR_SPEED = 1.5   # rad/s
PUBLISH_RATE  = 20.0  # Hz

KEY_BINDINGS = {
    'w': ( 1.0,  0.0),   # forward
    's': (-1.0,  0.0),   # backward
    'a': ( 0.0,  1.0),   # rotate left
    'd': ( 0.0, -1.0),   # rotate right
    'q': ( 0.0,  1.0),   # same as 'a' – CCW
    'e': ( 0.0, -1.0),   # same as 'd' – CW
    ' ': ( 0.0,  0.0),   # stop
}

INSTRUCTIONS = """
==============================================
  ROS 2 Jazzy – Keyboard Teleop
==============================================
  W : Forward          S : Backward
  A : Rotate Left      D : Rotate Right
  Q : Rotate CCW       E : Rotate CW
  SPACE : Stop
  Ctrl+C : Quit
==============================================
"""


def get_key(settings):
    """Read a single key press (non-blocking within select timeout)."""
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


class TeleopKeyboard(Node):
    """ROS 2 node that reads keyboard input and publishes Twist messages."""

    def __init__(self):
        super().__init__('teleop_keyboard')

        # Publisher
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Timer to publish at fixed rate
        self.timer = self.create_timer(1.0 / PUBLISH_RATE, self.timer_callback)

        # Current velocity state
        self.linear_x  = 0.0
        self.angular_z = 0.0

        # Save terminal settings for restore on exit
        self.settings = termios.tcgetattr(sys.stdin)

        self.get_logger().info('Teleop keyboard node started.')
        print(INSTRUCTIONS)

    def timer_callback(self):
        """Publish current velocity command."""
        key = get_key(self.settings)

        if key in KEY_BINDINGS:
            lin, ang = KEY_BINDINGS[key]
            self.linear_x  = lin * LINEAR_SPEED
            self.angular_z = ang * ANGULAR_SPEED
        elif key == '\x03':
            # Ctrl+C: stop and shutdown
            self.linear_x  = 0.0
            self.angular_z = 0.0
            self.publish_twist()
            rclpy.shutdown()
            return
        # No key pressed → keep last command (or stop with space)

        self.publish_twist()

    def publish_twist(self):
        msg = Twist()
        msg.linear.x  = self.linear_x
        msg.angular.z = self.angular_z
        self.pub.publish(msg)

    def restore_terminal(self):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopKeyboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.restore_terminal()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
