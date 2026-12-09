"""Tests for the dummy situation recognizer (situation_node)."""

import json
import os
import sys

import pytest
import rclpy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from startover.situation_node import SituationNode  # noqa: E402


@pytest.fixture
def node():
    rclpy.init()
    n = SituationNode()
    published = {"single": [], "list": []}
    n.situation_pub.publish = lambda m: published["single"].append(m.data)
    n.situations_pub.publish = lambda m: published["list"].append(json.loads(m.data))
    n.published = published
    try:
        yield n
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _at(n, x, y, facts=()):
    n.current_x, n.current_y = x, y
    n.asserted_facts = set(facts)


def test_mission_progression_follows_facts_and_position(node):
    c = node.coords
    base, shelf, line = c["base_station"], c["shelf"], c["assembly_line"]

    _at(node, base["x"], base["y"])
    assert node.mission_situation() == "Authorization_Required_Sit"

    _at(node, base["x"], base["y"], {"Authorized_Fact", "System_Healthy_Fact"})
    assert node.mission_situation() == "At_Base_Station_Sit"

    # Away from base but not yet at the shelf: still heading to the shelf
    _at(node, 2.0, 0.5, {"System_Healthy_Fact"})
    assert node.mission_situation() == "At_Base_Station_Sit"

    _at(node, shelf["x"], shelf["y"], {"System_Healthy_Fact"})
    assert node.mission_situation() == "Box_Lift_Ready_Sit"

    # Box held, still away from the line
    _at(node, shelf["x"], shelf["y"], {"System_Healthy_Fact", "Box_X_Is_Held_Fact"})
    assert node.mission_situation() == "Holding_Box_Sit"

    # At the line holding the box -> At_Assembly_Line_Sit, then dummy drop after dwell
    _at(node, line["x"], line["y"], {"System_Healthy_Fact", "Box_X_Is_Held_Fact"})
    assert node.mission_situation() == "At_Assembly_Line_Sit"
    node.drop_dwell_sec = 0.0
    assert node.mission_situation() == "Mission_Complete_Sit"
    assert node.mission_situation() == "Mission_Complete_Sit"


def test_obstacle_is_not_a_human_and_overlays_are_listed(node):
    _at(node, 0.0, 0.0, {"System_Healthy_Fact"})
    assert not hasattr(node, "obstacle_detected")

    node.determine_and_publish_situation()
    assert node.published["list"][-1] == ["At_Base_Station_Sit"]

    node.sim_event_callback(String(data="human_appears"))
    node.path_crosses_restricted = True
    node.last_plan_time = node.get_clock().now()
    node.determine_and_publish_situation()
    assert node.published["list"][-1] == [
        "At_Base_Station_Sit", "Human_Proximity_Sit", "Restricted_Zone_Path_Sit",
    ]
    assert node.published["single"][-1] == "At_Base_Station_Sit"

    node.sim_event_callback(String(data="human_leaves"))
    node.determine_and_publish_situation()
    assert "Human_Proximity_Sit" not in node.published["list"][-1]


def test_sim_events_and_telemetry_facts(node):
    node.sim_event_callback(String(data="maintenance_start"))
    assert node.maintenance_active is True
    node.determine_and_publish_situation()
    assert "Maintenance_In_Progress_Sit" in node.published["list"][-1]
    node.sim_event_callback(String(data="maintenance_end"))
    assert node.maintenance_active is False
    node.sim_event_callback(String(data="bogus"))  # ignored, no crash

    node.telemetry_callback(String(data=json.dumps({"asserted_facts": ["Authorized_Fact"]})))
    assert node.asserted_facts == {"Authorized_Fact"}
    node.telemetry_callback(String(data="not json"))  # ignored
    assert node.asserted_facts == {"Authorized_Fact"}


def test_position_prefers_amcl_map_frame_over_drifting_odom(node):
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry

    odom = Odometry()
    odom.pose.pose.position.x, odom.pose.pose.position.y = 1.0, 1.0
    node.odom_callback(odom)
    assert (node.current_x, node.current_y) == (1.0, 1.0)  # fallback before AMCL

    amcl = PoseWithCovarianceStamped()
    amcl.pose.pose.position.x, amcl.pose.pose.position.y = -1.85, -0.1
    node.amcl_callback(amcl)
    odom.pose.pose.position.x, odom.pose.pose.position.y = -1.6, 2.8
    node.odom_callback(odom)  # drifted odom must not override the map pose
    assert (node.current_x, node.current_y) == (-1.85, -0.1)
