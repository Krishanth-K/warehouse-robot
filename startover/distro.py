"""The differences between ROS distros that the Python code has to know about.

The PC runs Jazzy (development and Gazebo); the real TurtleBot3 runs Humble.
"""

import os

# Jazzy's TurtleBot3 driver and teleop use TwistStamped; Humble's use Twist.
TURTLEBOT3_USES_STAMPED = os.environ.get('ROS_DISTRO') != 'humble'
