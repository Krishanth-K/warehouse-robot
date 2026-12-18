#!/usr/bin/env python3
"""Drive the TurtleBot3 Burger from the keyboard, to check that it works.

Run on the robot, with turtlebot3_bringup already running:
    python3 keyboard_drive.py                          # straight to /cmd_vel
    python3 keyboard_drive.py --topic /cmd_vel_teleop  # through cmd_vel_filter_node

Hold a key to move, release it to stop.

With --topic /cmd_vel_teleop (what `make real-teleop`, `make map` and
`make navigate` use) the commands pass the velocity filter (speed limit,
ontology veto, LiDAR E-stop) and override Nav2 while a key is held. Nothing is
sent while no key is pressed, so Nav2 can drive.
"""
import argparse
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
    parser = argparse.ArgumentParser(description='Keyboard drive for the TurtleBot3.')
    parser.add_argument('--topic', default='cmd_vel', help='velocity topic (default: cmd_vel)')
    args = parser.parse_args()
    # On the filter's input, stay silent while idle so Nav2 is not blocked.
    quiet_idle = args.topic.lstrip('/') == 'cmd_vel_teleop'

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('keyboard_drive')
    pub = node.create_publisher(Twist, args.topic, 10)
    moving = False

    def send(linear, angular):
        nonlocal moving
        moving = bool(linear or angular)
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
            print(f'No robot found on {args.topic}. Is the bringup running?')

        while rclpy.ok():
            if not select.select([sys.stdin], [], [], TIMEOUT)[0]:
                if moving or not quiet_idle:
                    send(0.0, 0.0)  # one stop on release (always, when driving /cmd_vel directly)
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
