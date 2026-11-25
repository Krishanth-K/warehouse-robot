"""Unit tests for runtime norm mutation and reactive enforcement in OntologyNode."""

import os
import sys

import pytest
import rclpy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from startover.ontology_node import OntologyNode  # noqa: E402
from startover.sparql_reasoner import get_norm_states_sparql, set_norm_state  # noqa: E402


@pytest.fixture
def ontology_node():
    rclpy.init()
    node = OntologyNode()
    published_limits = []
    published_vetos = []
    published_telemetry = []

    orig_speed_pub = node.speed_limit_pub.publish
    orig_veto_pub = node.veto_pub.publish
    orig_tel_pub = node.telemetry_pub.publish

    def capture_speed(msg):
        published_limits.append(round(float(msg.data), 3))
        orig_speed_pub(msg)

    def capture_veto(msg):
        published_vetos.append(bool(msg.data))
        orig_veto_pub(msg)

    def capture_telemetry(msg):
        published_telemetry.append(msg.data)
        orig_tel_pub(msg)

    node.speed_limit_pub.publish = capture_speed
    node.veto_pub.publish = capture_veto
    node.telemetry_pub.publish = capture_telemetry

    try:
        yield node, published_limits, published_vetos, published_telemetry
    finally:
        # Restore static OWL defaults in owlready2's shared default_world
        set_norm_state(node.world, "Yield_To_Human_Norm", "activated")
        set_norm_state(node.world, "Do_Not_Enter_Restricted_Area_Norm", "activated")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_option_a_startup_and_human_proximity_lifecycle(ontology_node):
    """Yield_To_Human_Norm starts not_applicable (1.5 m/s) and activates on Human_Proximity_Sit."""
    node, limits, _, _ = ontology_node
    assert get_norm_states_sparql(node.world)["Yield_To_Human_Norm"] == "not_applicable"

    # Normal navigation without human
    node.situation_callback(String(data="At_Base_Station_Sit"))
    node.reason_cycle()
    assert limits[-1] == 1.5

    # Human approaches -> norm activates -> speed capped at 0.5 m/s
    node.situation_callback(String(data="Human_Proximity_Sit"))
    node.reason_cycle()
    assert get_norm_states_sparql(node.world)["Yield_To_Human_Norm"] == "activated"
    assert limits[-1] == 0.5

    # Human leaves -> norm returns to not_applicable -> speed released to 1.5 m/s
    node.situation_callback(String(data="At_Base_Station_Sit"))
    node.reason_cycle()
    assert get_norm_states_sparql(node.world)["Yield_To_Human_Norm"] == "not_applicable"
    assert limits[-1] == 1.5


def test_set_norm_state_overrides_speed_immediately_during_human_proximity(ontology_node):
    """Suspending Yield_To_Human_Norm immediately releases speed cap even while Human_Proximity_Sit stays active."""
    node, limits, _, _ = ontology_node

    node.situation_callback(String(data="Human_Proximity_Sit"))
    node.reason_cycle()
    assert limits[-1] == 0.5

    # External suspension via /set_norm_state takes effect immediately without waiting for timer
    node.set_norm_state_callback(String(data="Yield_To_Human_Norm:suspended"))
    assert get_norm_states_sparql(node.world)["Yield_To_Human_Norm"] == "suspended"
    assert limits[-1] == 1.5

    # Subsequent reason_cycle does NOT revert manual suspension while situation persists
    node.reason_cycle()
    assert get_norm_states_sparql(node.world)["Yield_To_Human_Norm"] == "suspended"
    assert limits[-1] == 1.5


def test_set_norm_state_activates_speed_cap_without_dispatch(ontology_node):
    """Activating Yield_To_Human_Norm via /set_norm_state immediately caps speed even when no action dispatches."""
    import json
    node, limits, _, telemetry = ontology_node

    node.situation_callback(String(data="At_Base_Station_Sit"))
    node.reason_cycle()
    assert limits[-1] == 1.5

    node.set_norm_state_callback(String(data="Yield_To_Human_Norm:activated"))
    assert limits[-1] == 0.5

    # Subsequent reason_cycle under At_Base_Station_Sit (no maintains_speed_cap)
    # must NOT reset speed limit to 1.5 m/s while Yield_To_Human_Norm is activated.
    node.reason_cycle()
    assert limits[-1] == 0.5
    tel_payload = json.loads(telemetry[-1])
    assert tel_payload["norm_states"]["Yield_To_Human_Norm"] == "activated"

    # Invalid payloads do not crash or mutate state
    node.set_norm_state_callback(String(data="malformed_payload"))
    node.set_norm_state_callback(String(data="Yield_To_Human_Norm:invalid_state"))
    assert get_norm_states_sparql(node.world)["Yield_To_Human_Norm"] == "activated"
