#!/usr/bin/env python3
"""Drive the TurtleBot3 Burger from the keyboard, to check that it works.

Run on the robot, with turtlebot3_bringup already running:
    python3 keyboard_drive.py

Hold a key to move, release it to stop.
"""
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions

LINEAR = 0.10   # m/s   (Burger maximum is 0.22)
ANGULAR = 0.8   # rad/s (Burger maximum is 2.84)

# Hard limits on anything this script sends, whatever the constants above say.
MAX_LINEAR = 0.15
MAX_ANGULAR = 1.0

# A terminal reports no key release, so stop when no key has arrived for this
# long. It must be longer than the keyboard's auto-repeat delay.
TIMEOUT = 0.6

KEYS = {
    'w': (LINEAR, 0.0),
    's': (-LINEAR, 0.0),
    'a': (0.0, ANGULAR),
    'd': (0.0, -ANGULAR),
}


def main():
    # Keep ROS from shutting down on Ctrl+C before the stop command is sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('keyboard_drive')
    pub = node.create_publisher(Twist, 'cmd_vel', 10)

    def send(linear, angular):
        msg = Twist()
        msg.linear.x = max(-MAX_LINEAR, min(MAX_LINEAR, linear))
        msg.angular.z = max(-MAX_ANGULAR, min(MAX_ANGULAR, angular))
        pub.publish(msg)

    # Exit through the "finally" block if the SSH session closes.
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, lambda *_: sys.exit(0))

    old_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        print('Hold W/S = forward/back, A/D = turn left/right. Space = stop, Q = quit.')
        # ROS takes a moment to find the robot, so wait before warning.
        for _ in range(30):
            if pub.get_subscription_count():
                break
            time.sleep(0.1)
        else:
            print('No robot found on cmd_vel. Is the sim or bringup running?')

        while rclpy.ok():
            if not select.select([sys.stdin], [], [], TIMEOUT)[0]:
                send(0.0, 0.0)
                continue
            key = sys.stdin.read(1).lower()
            if key == 'q':
                break
            send(*KEYS.get(key, (0.0, 0.0)))
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            send(0.0, 0.0)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
