"""Teleop overrides Nav2 in the velocity filter."""
import time

import pytest
import rclpy
from geometry_msgs.msg import Twist

from startover.cmd_vel_filter_node import TELEOP_HOLD, CmdVelFilter


@pytest.fixture
def node():
    rclpy.init()
    n = CmdVelFilter()
    n.sent = []
    n._publish = lambda twist: n.sent.append(twist.linear.x)
    yield n
    n.destroy_node()
    rclpy.shutdown()


def twist(x):
    t = Twist()
    t.linear.x = x
    return t


def test_nav_drives_when_nobody_uses_teleop(node):
    node.nav_cb(twist(0.1))
    assert node.sent == [0.1]


def test_teleop_blocks_nav_then_nav_resumes(node):
    node.teleop_cb(twist(-0.05))
    node.nav_cb(twist(0.1))          # ignored: the human is driving
    assert node.sent == [-0.05]
    node.last_teleop = node.get_clock().now() - rclpy.duration.Duration(seconds=TELEOP_HOLD + 0.5)
    node.nav_cb(twist(0.1))          # hold expired: navigation resumes
    assert node.sent == [-0.05, 0.1]
