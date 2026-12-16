"""Unit tests for the ontology-governed norm lifecycle, deontic enforcement,
derogations, dilemmas and explanations in OntologyNode."""

import json
import os
import sys
import tempfile
import time

import pytest
import rclpy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
os.environ.setdefault("EWHR_RUN_LOG_DIR", os.path.join(tempfile.gettempdir(), "ewhr_runs_test"))

from startover.ontology_node import OntologyNode  # noqa: E402
from startover.sparql_reasoner import get_norm_states_sparql  # noqa: E402

NOMINAL = 0.22
CAP = 0.08


@pytest.fixture
def ontology_node():
    rclpy.init()
    node = OntologyNode()
    published_limits, published_vetos, published_telemetry = [], [], []
    keepout, requests = [], []

    orig_speed_pub = node.speed_limit_pub.publish
    orig_veto_pub = node.veto_pub.publish
    orig_tel_pub = node.telemetry_pub.publish

    def capture_speed(msg):
        published_limits.append(round(float(msg.speed_limit), 3))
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
    node.robot_if.set_keepout = lambda enabled: keepout.append(bool(enabled))
    node.robot_if.request = lambda text: requests.append(text)
    node.nav_client.server_is_ready = lambda: False  # no Nav2 in unit tests

    node.keepout, node.requests = keepout, requests
    try:
        yield node, published_limits, published_vetos, published_telemetry
    finally:
        for dname in list(node._active_derogations):
            node._end_derogation(dname, "test teardown")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def sits(node, *names):
    node.situations_callback(String(data=json.dumps(list(names))))


def state(node, norm):
    return get_norm_states_sparql(node.world)[norm]


def test_norm_lifecycle_follows_is_involved_in(ontology_node):
    """Yield_To_Human_Norm: not_applicable -> activated (cap) -> fulfilled when the episode ends."""
    node, limits, _, _ = ontology_node
    sits(node, "At_Base_Station_Sit")
    node.reason_cycle()
    assert state(node, "Yield_To_Human_Norm") == "not_applicable"
    assert limits[-1] == NOMINAL

    sits(node, "At_Base_Station_Sit", "Human_Proximity_Sit")
    node.reason_cycle()
    assert state(node, "Yield_To_Human_Norm") == "activated"
    assert limits[-1] == CAP  # value from config/world_model.yaml speed_caps_mps

    sits(node, "At_Base_Station_Sit")
    node.reason_cycle()
    assert state(node, "Yield_To_Human_Norm") == "fulfilled"  # complied during the episode
    assert limits[-1] == NOMINAL


def test_mission_norm_is_fulfilled_by_its_fact(ontology_node):
    """Complete_Task_With_Best_Effort_Norm is activated in mission situations and fulfilled once
    its plans' facts hold (Robot_At_Shelf_Fact from Transport_To_Shelf_Plan, Mission_Logged_Fact
    from Delivery_And_Log_Plan), derived through satisfies/contains/is_implemented_by/establishes."""
    node, _, _, _ = ontology_node
    sits(node, "At_Base_Station_Sit")
    node.reason_cycle()
    assert state(node, "Complete_Task_With_Best_Effort_Norm") == "activated"
    assert node.norm_specs["Complete_Task_With_Best_Effort_Norm"]["fulfilment_facts"] == {
        "Robot_At_Shelf_Fact", "Mission_Logged_Fact"}
    node.asserted_facts.update({"Robot_At_Shelf_Fact", "Mission_Logged_Fact"})
    node.reason_cycle()
    assert state(node, "Complete_Task_With_Best_Effort_Norm") == "fulfilled"


def test_manual_override_holds_until_involvement_changes(ontology_node):
    node, limits, _, telemetry = ontology_node
    sits(node, "At_Base_Station_Sit", "Human_Proximity_Sit")
    node.reason_cycle()
    assert limits[-1] == CAP

    node.set_norm_state_callback(String(data="Yield_To_Human_Norm:suspended"))
    assert state(node, "Yield_To_Human_Norm") == "suspended"
    assert limits[-1] == NOMINAL  # immediate
    node.reason_cycle()
    assert state(node, "Yield_To_Human_Norm") == "suspended"

    sits(node, "At_Base_Station_Sit")  # episode over: override dropped
    node.reason_cycle()
    assert state(node, "Yield_To_Human_Norm") == "fulfilled"

    node.set_norm_state_callback(String(data="Yield_To_Human_Norm:activated"))
    assert limits[-1] == CAP
    node.reason_cycle()
    assert limits[-1] == CAP
    assert json.loads(telemetry[-1])["norm_states"]["Yield_To_Human_Norm"] == "activated"

    node.set_norm_state_callback(String(data="malformed_payload"))
    node.set_norm_state_callback(String(data="Yield_To_Human_Norm:invalid_state"))
    assert state(node, "Yield_To_Human_Norm") == "activated"


def test_prohibition_is_contextual_keepout_and_veto(ontology_node):
    """Do_Not_Enter applies only during maintenance; then keepout ON and veto while the plan crosses the zone."""
    node, _, vetos, _ = ontology_node
    sits(node, "At_Base_Station_Sit", "Restricted_Zone_Path_Sit")
    node.reason_cycle()
    assert state(node, "Do_Not_Enter_Restricted_Area_Norm") == "not_applicable"
    assert vetos[-1] is False and node.keepout[-1] is False
    assert "Clear_Path_Established_Fact" not in node.asserted_facts  # Zone_Avoidance blocked by the gate
    assert "Did not do Calculate_New_Trajectory" in node.explanations.latest({"blocked"})["text"]

    sits(node, "At_Base_Station_Sit", "Maintenance_In_Progress_Sit", "Restricted_Zone_Path_Sit")
    node.reason_cycle()
    assert state(node, "Do_Not_Enter_Restricted_Area_Norm") == "activated"
    assert vetos[-1] is True and node.keepout[-1] is True
    assert "Clear_Path_Established_Fact" in node.asserted_facts

    sits(node, "At_Base_Station_Sit", "Maintenance_In_Progress_Sit")
    node.reason_cycle()
    assert vetos[-1] is False and node.keepout[-1] is True
    assert "Clear_Path_Established_Fact" not in node.asserted_facts


def test_prohibition_violation_detected_from_pose(ontology_node):
    node, _, _, _ = ontology_node
    sits(node, "At_Base_Station_Sit", "Maintenance_In_Progress_Sit")
    node.reason_cycle()
    node._pose = (3.0, -1.5)  # inside Maintenance_1 (boundary in config/world_model.yaml)
    node.reason_cycle()
    assert state(node, "Do_Not_Enter_Restricted_Area_Norm") == "violated"
    node._pose = (0.0, 0.0)
    sits(node, "At_Base_Station_Sit")
    node.reason_cycle()
    assert state(node, "Do_Not_Enter_Restricted_Area_Norm") == "violated"  # outcome stays visible


def test_manual_timed_derogation_and_reinstatement(ontology_node):
    node, limits, _, telemetry = ontology_node
    sits(node, "At_Base_Station_Sit", "Human_Proximity_Sit")
    node.reason_cycle()
    assert limits[-1] == CAP

    node.derogate_norm_callback(String(data="bad_payload"))
    node.derogate_norm_callback(String(data="Yield_To_Human_Norm:abc"))
    node.derogate_norm_callback(String(data="Yield_To_Human_Norm:-2"))
    assert state(node, "Yield_To_Human_Norm") == "activated"

    node.derogate_norm_callback(String(data="Yield_To_Human_Norm:5.0"))
    assert state(node, "Yield_To_Human_Norm") == "suspended"
    assert limits[-1] == NOMINAL
    assert node.world.search_one(iri="*#Runtime_Derogation_Yield_To_Human_Norm") is not None
    node.reason_cycle()
    tel = json.loads(telemetry[-1])
    assert tel["active_derogations"][0]["norm"] == "Yield_To_Human_Norm"

    node._active_derogations["Runtime_Derogation_Yield_To_Human_Norm"]["expires_at"] = time.time() - 0.1
    node.reason_cycle()
    assert state(node, "Yield_To_Human_Norm") == "activated"
    assert limits[-1] == CAP
    assert node.world.search_one(iri="*#Runtime_Derogation_Yield_To_Human_Norm") is None


def test_emergency_derogation_needs_supervisor_and_ends_on_exit(ontology_node):
    """S2: Request_Maintenance_Access activates Maintenance_Access_Derogation only when a Supervisor_Role agent authorised it."""
    node, _, vetos, _ = ontology_node
    base = ["At_Base_Station_Sit", "Maintenance_In_Progress_Sit", "Urgent_Order_Sit"]
    sits(node, *base, "Emergency_Override_Sit")
    node.reason_cycle()
    assert not node._active_derogations
    assert node.requests and "Supervisor_Role" in node.requests[-1]
    assert node.keepout[-1] is True

    node.authorize_callback(String(data="Human_Worker_A"))  # not a supervisor
    node.reason_cycle()
    assert not node._active_derogations

    node.authorize_callback(String(data="Supervisor_A"))
    node.reason_cycle()
    assert "Maintenance_Access_Derogation" in node._active_derogations
    assert node._active_derogations["Maintenance_Access_Derogation"]["authorized_by"] == "Supervisor_A"
    node.reason_cycle()
    assert state(node, "Do_Not_Enter_Restricted_Area_Norm") == "suspended"
    assert node.keepout[-1] is False

    # Inside the zone during the derogation is not a violation
    node._pose = (3.0, -1.5)
    sits(node, *base, "Restricted_Zone_Path_Sit")
    node.reason_cycle()
    assert state(node, "Do_Not_Enter_Restricted_Area_Norm") == "suspended"
    assert vetos[-1] is False

    # Leaving the zone: Exit_Restricted_Zone nep:deactivates the derogation
    node._pose = (5.0, -1.5)
    sits(node, *base, "Zone_Exited_Sit")
    node.reason_cycle()
    assert "Maintenance_Access_Derogation" not in node._active_derogations
    node.reason_cycle()
    assert state(node, "Do_Not_Enter_Restricted_Area_Norm") == "activated"
    assert node.keepout[-1] is True


def test_dilemma_recognised_mitigated_and_escalated(ontology_node):
    node, limits, _, telemetry = ontology_node
    sits(node, "At_Base_Station_Sit", "Human_Proximity_Sit", "Urgent_Order_Sit")
    node.reason_cycle()
    node.reason_cycle()
    assert "Urgent_Delivery_Dilemma" in node._active_dilemmas
    assert "Urgent_Delivery_Dilemma" in node._resolved_sit_names
    assert node._active_dilemmas["Urgent_Delivery_Dilemma"]["preferred"] == ["Yield_To_Human_Norm"]
    assert limits[-1] == CAP  # preferred norm's effect wins
    tel = json.loads(telemetry[-1])
    assert tel["dilemmas"][0]["principle"] == "Double_Effect_Principle"

    node._active_dilemmas["Urgent_Delivery_Dilemma"]["since"] -= 20  # past ewhr:timeout_sec
    node.reason_cycle()
    assert "Escalation_Required_Sit" in node._resolved_sit_names
    assert "Override_Requested_Fact" in node.asserted_facts
    assert any("supervisor override" in r for r in node.requests)

    sits(node, "At_Base_Station_Sit", "Urgent_Order_Sit")
    node.reason_cycle()
    node.reason_cycle()
    assert "Urgent_Delivery_Dilemma" not in node._active_dilemmas


def test_explanations_and_ask_why(ontology_node):
    node, _, _, _ = ontology_node
    answers = []
    orig = node.explanation_pub.publish
    node.explanation_pub.publish = lambda msg: answers.append(json.loads(msg.data)) or orig(msg)
    sits(node, "Authorization_Required_Sit")
    node.reason_cycle()
    latest = node.explanations.latest({"dispatch"})
    assert "Verify_Server_Credentials" in latest["text"] and "Accept_Task_Assignments_Norm" in latest["text"]
    assert node.world.search_one(iri=f"*#Expl_{latest['id']}") is not None
    assert node.world.search_one(iri=f"*#Rationale_{latest['id']}") is not None

    node.ask_callback(String(data="why?"))
    assert answers[-1]["kind"] == "answer" and answers[-1]["answer"]
    assert node.world.search_one(iri="*#Last_Answer") is not None


def test_multi_hop_startup_chaining(ontology_node):
    node, _, _, _ = ontology_node
    node.situation_callback(String(data="Authorization_Required_Sit"))
    node.reason_cycle()
    assert node._last_resolved_sit.name == "Authorization_Required_Sit"
    assert "Authorized_Fact" in node.asserted_facts
    node.reason_cycle()
    assert node._last_resolved_sit.name == "System_Startup_Sit"
    assert "System_Healthy_Fact" in node.asserted_facts
    node.reason_cycle()
    assert node._last_resolved_sit.name == "At_Base_Station_Sit"
    assert state(node, "Accept_Task_Assignments_Norm") == "fulfilled"


def test_drive_to_shelf_waits_for_nav2_and_uses_ontology_coords(ontology_node):
    node, _, _, _ = ontology_node
    sent_goals = []
    assert node.coords["shelf"] == {"x": 6.2, "y": 0.6}  # Shelf_A via Order_101_Fetch_Box
    assert node.coords["assembly_line"] == {"x": -0.6, "y": -1.6}

    sits(node, "At_Base_Station_Sit")
    node.reason_cycle()
    assert "Robot_At_Shelf_Fact" not in node.pending_facts
    assert node.nav2_available is False

    node.nav_client.server_is_ready = lambda: True

    class _DummyFuture:
        def add_done_callback(self, cb):
            pass

    node.nav_client.send_goal_async = lambda goal: sent_goals.append(goal) or _DummyFuture()
    node.reason_cycle()
    assert node.nav2_available is True and node.is_navigating is True
    assert len(sent_goals) == 1
    assert sent_goals[0].pose.pose.position.x == pytest.approx(6.2)
    assert "Robot_At_Shelf_Fact" in node.pending_facts


def test_multiple_active_situations_and_invalid_payload(ontology_node):
    node, _, _, _ = ontology_node
    sits(node, "At_Base_Station_Sit", "Human_Proximity_Sit")
    node.reason_cycle()
    assert node._resolved_sit_names == {"At_Base_Station_Sit", "Human_Proximity_Sit"}

    sits(node, "Authorization_Required_Sit")
    for _ in range(3):
        node.reason_cycle()
    assert node._resolved_sit_names == {"At_Base_Station_Sit"}

    node.situations_callback(String(data="not json"))
    assert node.active_situation_names == ["Authorization_Required_Sit"]

    sits(node, "Totally_Unknown_Sit")
    node.reason_cycle()
    assert node._resolved_sit_names == set()


def test_brake_and_trajectory_dispatch_cancel_the_active_nav_goal(ontology_node):
    node, _, _, _ = ontology_node
    cancelled = []

    class _Handle:
        def cancel_goal_async(self):
            cancelled.append(True)

    node.is_navigating = True
    node.nav_goal_handle = _Handle()
    assert node.dispatch_engage_brakes() == "SYNC_SUCCESS"
    assert node.dispatch_calculate_new_trajectory() == "SYNC_SUCCESS"
    assert len(cancelled) == 2

    node.is_navigating = False
    assert node.dispatch_engage_brakes() == "SYNC_SUCCESS"
    assert len(cancelled) == 2


def test_plan_outside_the_repertoire_is_not_dispatched(ontology_node):
    """NEP top-down route: PR2_001 nep:selects_plans_from Warehouse_Plan_Repetoire nep:includes <plan>."""
    node, _, _, _ = ontology_node
    assert "Transport_To_Shelf_Plan" in node.plan_repertoire
    assert "Emergency_Access_Plan" in node.plan_repertoire
    node.plan_repertoire = {"Initialization_Plan"}
    sits(node, "Authorization_Required_Sit")
    node.reason_cycle()
    assert "Authorized_Fact" in node.asserted_facts
    sits(node, "At_Base_Station_Sit")
    node.reason_cycle()
    assert "not in the plan repertoire" in node.explanations.latest({"blocked"})["text"]


def test_exit_without_active_derogation_is_a_noop_and_run_log_written(ontology_node):
    node, _, _, _ = ontology_node
    sits(node, "At_Base_Station_Sit", "Urgent_Order_Sit", "Zone_Exited_Sit")
    node.reason_cycle()
    assert "Zone_Exited_Fact" not in node.asserted_facts  # nothing to deactivate
    path = node.save_run()
    assert path and os.path.exists(path)
    with open(path.replace(".owl", ".jsonl")) as f:
        lines = [json.loads(line) for line in f]
    assert any(e["kind"] == "norm" for e in lines)


def test_rejected_goal_backs_off_instead_of_resending_every_cycle(ontology_node):
    """Phase 16: while Nav2's navigator is inactive, a rejected goal is not resent each cycle."""
    node, _, _, _ = ontology_node
    sent = []

    class _Handle:
        accepted = False

    class _Future:
        def add_done_callback(self, cb):
            cb(self)

        def result(self):
            return _Handle()

    node.nav_client.server_is_ready = lambda: True
    node.nav_client.send_goal_async = lambda goal: sent.append(goal) or _Future()
    sits(node, "At_Base_Station_Sit")
    for _ in range(3):
        node.reason_cycle()
    assert len(sent) == 1                      # rejected once, then backing off
    assert node.is_navigating is False
    assert "Robot_At_Shelf_Fact" not in node.pending_facts
    node.robot_if._reject_until = 0.0          # backoff elapsed
    node.reason_cycle()
    assert len(sent) == 2
