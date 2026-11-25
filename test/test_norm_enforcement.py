"""Unit tests for runtime norm mutation and reactive enforcement in OntologyNode."""

import os
import sys

import pytest
import rclpy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from startover.ontology_node import OntologyNode  # noqa: E402
from startover.sparql_reasoner import (  # noqa: E402
    DEFAULT_NORM_PRIORITIES,
    clear_in_memory_derogation,
    get_norm_priorities_sparql,
    get_norm_states_sparql,
    set_norm_conflict,
    set_norm_priority,
    set_norm_state,
)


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
        for norm_name in list(node._active_derogations.keys()):
            clear_in_memory_derogation(node.world, norm_name)
        for norm_name, weight in DEFAULT_NORM_PRIORITIES.items():
            set_norm_priority(node.world, norm_name, weight)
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


def test_restricted_zone_veto_matrix_and_norm_toggle(ontology_node):
    """Veto fires iff Restricted_Zone_Path_Sit is active AND Do_Not_Enter_Restricted_Area_Norm is activated."""
    node, _, vetos, _ = ontology_node

    # 1. Non-restricted situation + norm activated -> no veto
    node.situation_callback(String(data="At_Base_Station_Sit"))
    node.reason_cycle()
    assert vetos[-1] is False

    # 2. Restricted_Zone_Path_Sit + norm activated -> veto True
    node.situation_callback(String(data="Restricted_Zone_Path_Sit"))
    node.reason_cycle()
    assert vetos[-1] is True

    # 3. Suspend Do_Not_Enter_Restricted_Area_Norm via /set_norm_state -> immediate veto False
    node.set_norm_state_callback(String(data="Do_Not_Enter_Restricted_Area_Norm:suspended"))
    assert vetos[-1] is False

    # 4. Re-activate Do_Not_Enter_Restricted_Area_Norm -> immediate veto True
    node.set_norm_state_callback(String(data="Do_Not_Enter_Restricted_Area_Norm:activated"))
    assert vetos[-1] is True

    # 5. Leave Restricted_Zone_Path_Sit -> veto False
    node.situation_callback(String(data="At_Base_Station_Sit"))
    node.reason_cycle()
    assert vetos[-1] is False


def test_escalated_restricted_zone_triggers_veto(ontology_node):
    """Timeout escalation from Human_Proximity_Sit -> Restricted_Zone_Path_Sit activates veto."""
    import time
    node, _, vetos, _ = ontology_node

    node.situation_callback(String(data="Human_Proximity_Sit"))
    # Simulate 10s+ elapsed in Human_Proximity_Sit to trigger OWL timeout_sec escalation
    node._situation_entry_times["Human_Proximity_Sit"] = time.time() - 15.0
    node.reason_cycle()
    assert node._last_resolved_sit.name == "Restricted_Zone_Path_Sit"
    assert vetos[-1] is True


def test_derogate_norm_timed_suspension_and_reinstatement(ontology_node):
    """Timed derogation suspends Yield_To_Human_Norm and reinstates after expiry."""
    import json
    import time

    node, limits, _, telemetry = ontology_node
    node.situation_callback(String(data="Human_Proximity_Sit"))
    node.reason_cycle()
    assert limits[-1] == 0.5

    # Derogate for 5s -> immediately releases speed cap and creates in-memory Derogation
    node.derogate_norm_callback(String(data="Yield_To_Human_Norm:5.0"))
    assert get_norm_states_sparql(node.world)["Yield_To_Human_Norm"] == "suspended"
    assert limits[-1] == 1.5
    assert node.world.search_one(iri="*#Runtime_Derogation_Yield_To_Human_Norm") is not None

    # Before expiry: reason_cycle keeps it suspended and telemetry reports active_derogations
    node.reason_cycle()
    assert get_norm_states_sparql(node.world)["Yield_To_Human_Norm"] == "suspended"
    assert limits[-1] == 1.5
    tel = json.loads(telemetry[-1])
    assert len(tel["active_derogations"]) == 1
    assert tel["active_derogations"][0]["norm"] == "Yield_To_Human_Norm"

    # Simulate expiry -> next reason_cycle reinstates Yield_To_Human_Norm to activated (0.5 m/s)
    node._active_derogations["Yield_To_Human_Norm"]["expires_at"] = time.time() - 0.1
    node.reason_cycle()
    assert get_norm_states_sparql(node.world)["Yield_To_Human_Norm"] == "activated"
    assert limits[-1] == 0.5
    assert node.world.search_one(iri="*#Runtime_Derogation_Yield_To_Human_Norm") is None


def test_derogate_restricted_zone_veto_and_invalid_payloads(ontology_node):
    """Timed derogation clears /ontology_veto during Restricted_Zone_Path_Sit until expiry."""
    import time

    node, _, vetos, _ = ontology_node
    node.situation_callback(String(data="Restricted_Zone_Path_Sit"))
    node.reason_cycle()
    assert vetos[-1] is True

    # Invalid payloads ignored cleanly
    node.derogate_norm_callback(String(data="bad_payload"))
    node.derogate_norm_callback(String(data="Do_Not_Enter_Restricted_Area_Norm:abc"))
    node.derogate_norm_callback(String(data="Do_Not_Enter_Restricted_Area_Norm:-2"))
    assert get_norm_states_sparql(node.world)["Do_Not_Enter_Restricted_Area_Norm"] == "activated"

    # Valid derogation clears veto immediately
    node.derogate_norm_callback(String(data="Do_Not_Enter_Restricted_Area_Norm:3.0"))
    assert get_norm_states_sparql(node.world)["Do_Not_Enter_Restricted_Area_Norm"] == "suspended"
    assert vetos[-1] is False

    # Expiry reinstates veto
    node._active_derogations["Do_Not_Enter_Restricted_Area_Norm"]["expires_at"] = time.time() - 0.1
    node.reason_cycle()
    assert get_norm_states_sparql(node.world)["Do_Not_Enter_Restricted_Area_Norm"] == "activated"
    assert vetos[-1] is True


def test_priority_conflict_resolution_and_derogation_interaction(ontology_node):
    """Higher-priority norm wins conflicts; /set_norm_priority and /derogate_norm dynamically shift outcome."""
    import json
    import time

    node, limits, vetos, telemetry = ontology_node

    # Verify runtime in-memory priority seeding
    priorities = get_norm_priorities_sparql(node.world)
    assert priorities["Do_Not_Enter_Restricted_Area_Norm"] == 100
    assert priorities["Yield_To_Human_Norm"] == 90

    yield_norm = node.world.search_one(iri="*#Yield_To_Human_Norm")
    zone_norm = node.world.search_one(iri="*#Do_Not_Enter_Restricted_Area_Norm")
    assert yield_norm is not None and zone_norm is not None

    try:
        # Add in-memory conflicts_with triple between Yield_To_Human_Norm and Do_Not_Enter_Restricted_Area_Norm
        assert set_norm_conflict(
            node.world, "Yield_To_Human_Norm", "Do_Not_Enter_Restricted_Area_Norm", active=True
        ) is True

        # Enter Human_Proximity_Sit -> Yield_To_Human_Norm activates, conflicts with Do_Not_Enter_Restricted_Area_Norm (100 > 90)
        node.situation_callback(String(data="Human_Proximity_Sit"))
        node.reason_cycle()
        assert "Yield_To_Human_Norm" in node._suppressed_norms
        assert limits[-1] == 1.5  # suppressed Yield_To_Human_Norm cannot apply speed cap
        tel = json.loads(telemetry[-1])
        assert tel["conflict_resolutions"][0]["winner"] == "Do_Not_Enter_Restricted_Area_Norm"

        # Raise Yield_To_Human_Norm priority above 100 -> immediately flips winner & applies 0.5 m/s
        node.set_norm_priority_callback(String(data="Yield_To_Human_Norm:120"))
        assert "Do_Not_Enter_Restricted_Area_Norm" in node._suppressed_norms
        assert limits[-1] == 0.5

        # Derogate winning Yield_To_Human_Norm for 3s -> conflict disappears, Do_Not_Enter_Restricted_Area_Norm unsuppressed
        node.derogate_norm_callback(String(data="Yield_To_Human_Norm:3.0"))
        assert node._suppressed_norms == set()
        assert limits[-1] == 1.5

        # Expire derogation -> Yield_To_Human_Norm reinstates at 120 priority and wins again
        node._active_derogations["Yield_To_Human_Norm"]["expires_at"] = time.time() - 0.1
        node.reason_cycle()
        assert "Do_Not_Enter_Restricted_Area_Norm" in node._suppressed_norms
        assert limits[-1] == 0.5
        assert vetos[-1] is False
    finally:
        set_norm_conflict(
            node.world, "Yield_To_Human_Norm", "Do_Not_Enter_Restricted_Area_Norm", active=False
        )


def test_multi_hop_startup_chaining_and_calculate_new_trajectory_dispatch(ontology_node):
    """Startup chain progresses Authorization_Required -> System_Startup -> At_Base_Station; Calculate_New_Trajectory is dispatched."""
    node, _, vetos, _ = ontology_node

    # Cycle 1: Authorization_Required_Sit asserts Authorized_Fact
    node.situation_callback(String(data="Authorization_Required_Sit"))
    node.reason_cycle()
    assert node._last_resolved_sit.name == "Authorization_Required_Sit"
    assert "Authorized_Fact" in node.asserted_facts

    # Cycle 2: Escalates to System_Startup_Sit and asserts System_Healthy_Fact
    node.reason_cycle()
    assert node._last_resolved_sit.name == "System_Startup_Sit"
    assert "System_Healthy_Fact" in node.asserted_facts

    # Cycle 3: Multi-hop chains Authorization_Required_Sit -> System_Startup_Sit -> At_Base_Station_Sit
    node.reason_cycle()
    assert node._last_resolved_sit.name == "At_Base_Station_Sit"

    # Restricted_Zone_Path_Sit dispatches Calculate_New_Trajectory cleanly and asserts veto
    node.situation_callback(String(data="Restricted_Zone_Path_Sit"))
    node.reason_cycle()
    assert "Clear_Path_Established_Fact" in node.asserted_facts
    assert vetos[-1] is True

    # Leaving Restricted_Zone_Path_Sit clears Clear_Path_Established_Fact for future encounters
    node.situation_callback(String(data="At_Base_Station_Sit"))
    node.reason_cycle()
    assert "Clear_Path_Established_Fact" not in node.asserted_facts
    assert vetos[-1] is False


def test_drive_to_shelf_waits_for_nav2_and_dispatches_async(ontology_node):
    """Drive_To_Shelf_Coordinates does not falsely assert Robot_At_Shelf_Fact before Nav2 is ready."""
    node, _, _, _ = ontology_node
    sent_goals = []

    node.nav_client.server_is_ready = lambda: False
    node.situation_callback(String(data="At_Base_Station_Sit"))
    node.reason_cycle()
    assert "Robot_At_Shelf_Fact" not in node.asserted_facts
    assert "Robot_At_Shelf_Fact" not in node.pending_facts
    assert node.nav2_available is False

    # Once Nav2 becomes ready, next cycle sends the goal as ASYNC_STARTED
    node.nav_client.server_is_ready = lambda: True

    class _DummyFuture:
        def add_done_callback(self, cb):
            pass

    node.nav_client.send_goal_async = lambda goal: sent_goals.append(goal) or _DummyFuture()
    node.reason_cycle()
    assert node.nav2_available is True
    assert node.is_navigating is True
    assert len(sent_goals) == 1
    assert "Robot_At_Shelf_Fact" in node.pending_facts
    assert "Robot_At_Shelf_Fact" not in node.asserted_facts
